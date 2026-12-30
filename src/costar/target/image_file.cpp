#include "costar/target/image_file.hpp"

#include <algorithm>
#include <array>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <set>
#include <span>
#include <stdexcept>
#include <utility>

namespace costar::target {

namespace fs = std::filesystem;

namespace {

using Bytes = std::vector<uint8_t>;
using Segment = ElfImage::Segment;

[[noreturn]] void fail(const std::string& name, const std::string& why) { throw std::runtime_error(name + ": " + why); }

Bytes read_file(const fs::path& file) {
  std::error_code error;
  const uintmax_t size = fs::file_size(file, error);
  Bytes bytes(error ? 0 : size);
  std::ifstream in(file, std::ios::binary);
  const bool read = in && in.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
  if (error || !read) fail(file.string(), "can't be read");
  return bytes;
}

// CRC-32 (IEEE 802.3), of uImages and of files with debug information.
uint32_t crc32(std::span<const uint8_t> bytes) {
  static const std::array<uint32_t, 256> table = [] {
    std::array<uint32_t, 256> all{};
    for (uint32_t i = 0; i < all.size(); ++i) {
      all[i] = i;
      for (int bit = 0; bit < 8; ++bit) all[i] = all[i] >> 1 ^ (all[i] & 1 ? 0xedb88320u : 0);
    }
    return all;
  }();
  uint32_t crc = ~0u;
  for (const uint8_t byte : bytes) crc = crc >> 8 ^ table[(crc ^ byte) & 0xff];
  return ~crc;
}

uint32_t little_endian(std::span<const uint8_t> bytes, size_t at) {
  return bytes[at] | bytes[at + 1] << 8 | bytes[at + 2] << 16 | static_cast<uint32_t>(bytes[at + 3]) << 24;
}

uint32_t big_endian(std::span<const uint8_t> bytes, size_t at) {
  return static_cast<uint32_t>(bytes[at]) << 24 | bytes[at + 1] << 16 | bytes[at + 2] << 8 | bytes[at + 3];
}

// ── What a file holds ─────────────────────────────────────────────────

struct Contents {
  std::vector<Segment> segments = {};
  std::optional<uint32_t> entry = {};
  std::optional<uint16_t> machine = {};  // ElfImage::machine, where the format says
  uint8_t arm_profile = 0;
};

// Gathers the pieces of a file, in any order, into segments.
class Pieces {
 public:
  // `unit`: what a piece is called in messages, with its number: "line".
  Pieces(const std::string& name, std::string_view unit) : name_(name), unit_(unit) {}

  void add(uint32_t address, std::span<const uint8_t> bytes, size_t number) {
    if (bytes.empty()) return;
    if (bytes.size() - 1 > UINT32_MAX - address) fail(name_, std::format("{} {} goes beyond the last address", unit_, number));
    pieces_.push_back({address, {bytes.begin(), bytes.end()}, number});
  }

  std::vector<Segment> take() {
    std::ranges::stable_sort(pieces_, {}, &Piece::address);
    std::vector<Segment> all;
    for (const Piece& piece : pieces_) {
      const uint64_t end = all.empty() ? 0 : uint64_t{all.back().address} + all.back().bytes.size();
      if (all.empty() || piece.address > end) {
        all.push_back({.address = piece.address, .bytes = piece.bytes, .executable = true});
        continue;
      }
      Segment& segment = all.back();
      for (size_t i = 0; i < piece.bytes.size(); ++i) {
        const size_t at = piece.address - segment.address + i;
        if (at == segment.bytes.size()) segment.bytes.push_back(piece.bytes[i]);
        if (segment.bytes[at] == piece.bytes[i]) continue;
        fail(name_, std::format("has both 0x{:02x} and 0x{:02x} for 0x{:08x} ({} {})", segment.bytes[at], piece.bytes[i],
                                segment.address + at, unit_, piece.number));
      }
    }
    return all;
  }

 private:
  struct Piece {
    uint32_t address;
    Bytes bytes;
    size_t number;
  };
  const std::string& name_;
  std::string_view unit_;
  std::vector<Piece> pieces_;
};

// Runs `f(line, number)` for each line that isn't blank.
void for_each_line(std::span<const uint8_t> text, const std::function<bool(std::string_view, size_t)>& f) {
  const std::string_view all(reinterpret_cast<const char*>(text.data()), text.size());
  size_t number = 0;
  for (size_t at = 0; at < all.size();) {
    const size_t end = std::min(all.find('\n', at), all.size());
    std::string_view line = all.substr(at, end - at);
    at = end + 1;
    ++number;
    while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t' || line.back() == '\x1a')) {
      line.remove_suffix(1);
    }
    if (!line.empty() && !f(line, number)) return;
  }
}

// nullopt: not pairs of hexadecimal digits.
std::optional<Bytes> hex_bytes(std::string_view digits) {
  const auto digit = [](char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  };
  if (digits.size() % 2 != 0) return std::nullopt;
  Bytes bytes;
  bytes.reserve(digits.size() / 2);
  for (size_t i = 0; i < digits.size(); i += 2) {
    const int high = digit(digits[i]), low = digit(digits[i + 1]);
    if (high < 0 || low < 0) return std::nullopt;
    bytes.push_back(static_cast<uint8_t>(high << 4 | low));
  }
  return bytes;
}

uint8_t sum(std::span<const uint8_t> bytes) {
  uint8_t all = 0;
  for (const uint8_t byte : bytes) all = static_cast<uint8_t>(all + byte);
  return all;
}

// ":", then the count, a 16-bit address, the type, the data and a checksum.
std::optional<Bytes> hex_record(std::string_view line) {
  if (line.front() != ':') return std::nullopt;
  std::optional<Bytes> record = hex_bytes(line.substr(1));
  return record && record->size() >= 5 && record->size() == record->front() + 5u ? record : std::nullopt;
}

Contents read_hex(std::span<const uint8_t> file, const std::string& name) {
  enum Type : uint8_t { Data, End, SegmentBase, SegmentStart, LinearBase, LinearStart };
  Contents contents;
  Pieces pieces(name, "line");
  uint32_t base = 0;
  bool wraps = false;  // offsets wrap within a segment of 64 KiB
  bool ended = false;
  for_each_line(file, [&](std::string_view line, size_t number) {
    const std::string where = std::format("line {}", number);
    const std::optional<Bytes> record = hex_record(line);
    if (!record) fail(name, where + " is not an Intel HEX record");
    if (sum(*record) != 0) fail(name, where + " has a wrong checksum: the file is damaged");
    const std::span<const uint8_t> data = std::span(*record).subspan(4, record->front());
    const uint32_t offset = (*record)[1] << 8 | (*record)[2];
    const uint8_t type = (*record)[3];
    const size_t sizes[] = {data.size(), 0, 2, 4, 2, 4};
    if (type > LinearStart) fail(name, std::format("{} has the unknown record type 0x{:02x}", where, type));
    if (data.size() != sizes[type]) fail(name, where + " has a wrong length");
    switch (static_cast<Type>(type)) {
      case Data: {
        const size_t to_end = wraps ? std::min<size_t>(data.size(), 0x10000 - offset) : data.size();
        pieces.add(base + offset, data.first(to_end), number);
        pieces.add(base, data.subspan(to_end), number);
        break;
      }
      case End: ended = true; break;
      case SegmentBase: base = static_cast<uint32_t>(data[0] << 8 | data[1]) << 4, wraps = true; break;
      case LinearBase: base = static_cast<uint32_t>(data[0] << 8 | data[1]) << 16, wraps = false; break;
      case SegmentStart: contents.entry = (static_cast<uint32_t>(data[0] << 8 | data[1]) << 4) + (data[2] << 8 | data[3]); break;
      case LinearStart: contents.entry = big_endian(data, 0); break;
    }
    return !ended;
  });
  if (!ended) fail(name, "has no end record: the file is cut short");
  contents.segments = pieces.take();
  return contents;
}

// "S" and a type, then the count, the address, the data and a checksum.
std::optional<Bytes> srec_record(std::string_view line) {
  if (line.size() < 2 || line[0] != 'S' || line[1] < '0' || line[1] > '9') return std::nullopt;
  std::optional<Bytes> record = hex_bytes(line.substr(2));
  return record && record->size() >= 4 && record->size() == record->front() + 1u ? record : std::nullopt;
}

Contents read_srec(std::span<const uint8_t> file, const std::string& name) {
  Contents contents;
  Pieces pieces(name, "line");
  uint32_t records = 0;
  bool ended = false;
  for_each_line(file, [&](std::string_view line, size_t number) {
    const std::string where = std::format("line {}", number);
    const std::optional<Bytes> record = srec_record(line);
    if (!record) fail(name, where + " is not an S-record");
    if (sum(*record) != 0xff) fail(name, where + " has a wrong checksum: the file is damaged");
    const char type = line[1];
    if (type == '4') fail(name, where + " has the unknown record type S4");
    //                        S0 S1 S2 S3 S4 S5 S6 S7 S8 S9
    const size_t widths[] = {2, 2, 3, 4, 0, 2, 3, 4, 3, 2};
    const size_t width = widths[type - '0'];
    if (record->size() < width + 2) fail(name, where + " has a wrong length");
    uint32_t address = 0;
    for (size_t i = 0; i < width; ++i) address = address << 8 | (*record)[1 + i];
    if (type >= '1' && type <= '3') {
      ++records;
      pieces.add(address, std::span(*record).subspan(1 + width, record->size() - width - 2), number);
    } else if (type == '5' || type == '6') {
      if (address != (records & (type == '5' ? 0xffff : 0xff'ffff))) {
        fail(name, std::format("{} counts {} records, and there are {}: the file is damaged", where, address, records));
      }
    } else if (type >= '7') {
      contents.entry = address;
      ended = true;
    }
    return !ended;
  });
  if (!ended) fail(name, "has no end record (S7, S8 or S9): the file is cut short");
  contents.segments = pieces.take();
  return contents;
}

constexpr size_t kUf2Block = 512, kUf2Data = 476;

bool is_uf2_block(std::span<const uint8_t> block) {
  return little_endian(block, 0) == 0x0a32'4655 && little_endian(block, 4) == 0x9e5d'5157 &&
         little_endian(block, 508) == 0x0ab1'6f30;
}

Contents read_uf2(std::span<const uint8_t> file, const std::string& name, std::optional<uint32_t> family) {
  constexpr uint32_t kNotMainFlash = 1, kFileContainer = 0x1000, kHasFamily = 0x2000;
  if (file.size() % kUf2Block != 0) fail(name, "is not a whole number of UF2 blocks: the file is cut short");
  struct Part {
    Pieces pieces;
    std::set<uint32_t> blocks = {};
    uint32_t count = 0;
  };
  std::map<uint32_t, Part> families;  // 0: blocks that don't say
  // Comments and the like, which are for no memory, but count among the blocks.
  std::map<uint32_t, Part> others;
  for (size_t at = 0; at < file.size(); at += kUf2Block) {
    const std::span<const uint8_t> block = file.subspan(at, kUf2Block);
    const std::string where = std::format("block {}", at / kUf2Block);
    if (!is_uf2_block(block)) fail(name, where + " is not a UF2 block");
    const uint32_t flags = little_endian(block, 8), size = little_endian(block, 16);
    const bool is_other = (flags & kNotMainFlash) != 0;
    if (!is_other && (flags & kFileContainer) != 0) fail(name, "holds files, not the contents of a memory");
    if (!is_other && size > kUf2Data) {
      fail(name, std::format("{} says that it has {} bytes, and has no room for them", where, size));
    }
    const uint32_t whose = flags & kHasFamily ? little_endian(block, 28) : 0;
    Part& part = (is_other ? others : families).try_emplace(whose, Part{.pieces = Pieces(name, "block")}).first->second;
    if (!is_other) part.pieces.add(little_endian(block, 12), block.subspan(32, size), at / kUf2Block);
    part.blocks.insert(little_endian(block, 20));
    part.count = std::max(part.count, little_endian(block, 24));
  }
  if (families.empty()) fail(name, "has nothing for a flash memory");
  if (family && !families.contains(*family)) fail(name, std::format("has no blocks of family 0x{:08x}", *family));
  if (!family && families.size() > 1) {
    std::string names;
    for (const auto& [id, part] : families) names += std::format("{}0x{:08x}", names.empty() ? "" : ", ", id);
    fail(name, "is for several families of chips: say which with family = (" + names + ")");
  }
  const uint32_t id = family.value_or(families.begin()->first);
  Part& part = families.at(id);
  for (const auto& [whose, other] : others) {
    const bool one_says_nothing = (whose == 0 || id == 0) && families.size() == 1;
    if (whose != id && !one_says_nothing) continue;
    part.blocks.insert(other.blocks.begin(), other.blocks.end());
    part.count = std::max(part.count, other.count);
  }
  if (part.blocks.size() < part.count) {
    fail(name, std::format("has {} of {} blocks: the file is cut short", part.blocks.size(), part.count));
  }
  return {.segments = part.pieces.take()};
}

constexpr uint32_t kUimageMagic = 0x2705'1956;
constexpr size_t kUimageHeader = 64;

// What `mkimage` makes for U-Boot's bootm, as it is once U-Boot has loaded it.
Contents read_uimage(std::span<const uint8_t> file, const std::string& name) {
  constexpr uint8_t kArm = 2, kRiscv = 26, kMultiFile = 4;
  if (file.size() < kUimageHeader) fail(name, "is not a uImage");
  Bytes header(file.begin(), file.begin() + kUimageHeader);
  const uint32_t crc = big_endian(header, 4);
  std::fill_n(header.begin() + 4, 4, uint8_t{0});  // as it was when the CRC was made
  if (big_endian(header, 0) != kUimageMagic || crc32(header) != crc) fail(name, "has a damaged uImage header");
  const uint32_t size = big_endian(header, 12);
  if (size > file.size() - kUimageHeader) fail(name, "is cut short");
  const std::span<const uint8_t> data = file.subspan(kUimageHeader, size);
  if (crc32(data) != big_endian(header, 24)) fail(name, "has a wrong checksum: the file is damaged");
  const uint8_t architecture = header[29], type = header[30], compression = header[31];
  if (type == kMultiFile) fail(name, "is a uImage of several files, which costar doesn't take apart");
  if (compression != 0) {
    constexpr const char* kNames[] = {"", "gzip", "bzip2", "lzma", "lzo", "lz4", "zstd"};
    fail(name, std::format("is compressed{}, and costar doesn't decompress it: make it with mkimage -C none",
                           compression < std::size(kNames) ? std::string(" with ") + kNames[compression] : ""));
  }
  if (architecture != kArm && architecture != kRiscv) fail(name, "is a uImage for neither 32-bit Arm nor RISC-V");
  return {.segments = {{.address = big_endian(header, 16), .bytes = {data.begin(), data.end()}, .executable = true}},
          .entry = big_endian(header, 20),
          .machine = architecture == kArm ? ElfImage::kArm : ElfImage::kRiscv};
}

std::optional<ImageFormat> format_of(std::span<const uint8_t> start) {
  if (start.size() >= kUf2Block && is_uf2_block(start.first(kUf2Block))) return ImageFormat::Uf2;
  if (start.size() >= kUimageHeader && big_endian(start, 0) == kUimageMagic) return ImageFormat::Uimage;
  std::optional<ImageFormat> format;
  for_each_line(start, [&](std::string_view line, size_t) {
    if (hex_record(line)) format = ImageFormat::Hex;
    if (srec_record(line)) format = ImageFormat::Srec;
    return false;  // the first says it
  });
  return format;
}

// ── Several files on one machine ──────────────────────────────────────

struct Loaded {
  std::string name;
  std::vector<Segment> segments;
};

std::string range_text(uint64_t from, uint64_t to) { return std::format("0x{:08x}..0x{:08x}", from, to - 1); }

uint64_t end_of(const Segment& segment) { return uint64_t{segment.address} + segment.bytes.size(); }

void check_machine(uint16_t machine, const std::string& name, const BoardSpec& board, uint8_t profile) {
  const bool arm = machine == ElfImage::kArm;
  const auto check = [&](const std::string& core) {
    if (arm && core.starts_with("cortex-m") && (profile == 'A' || profile == 'R' || profile == 'S')) {
      const char* target = profile == 'R' ? "Cortex-R" : profile == 'A' ? "Cortex-A" : "Cortex-A or Cortex-R";
      throw std::invalid_argument(std::format("{} is for {}, and board {} has a {}", name, target, board.name, core));
    }
    if ((!core.starts_with("cortex") || arm) && (!core.starts_with("rv") || !arm)) return;
    throw std::invalid_argument(
        std::format("{} is for {}, and board {} has a {}", name, arm ? "Arm" : "RISC-V", board.name, core));
  };
  check(board.core.type);
  for (const CoreSpec& core : board.other_cores) check(core.type);
}

void check_inside(const Loaded& file, const BoardSpec& board) {
  for (const Segment& segment : file.segments) {
    const auto holds = [&](uint64_t base, uint64_t size) {
      return segment.address >= base && end_of(segment) <= base + size;
    };
    const bool inside =
        std::ranges::any_of(board.memories, [&](const MemorySpec& m) { return holds(m.base, m.size); }) ||
        std::ranges::any_of(board.aliases, [&](const AliasSpec& a) { return holds(a.base, a.size); });
    if (inside) continue;
    std::string memories;
    for (const MemorySpec& m : board.memories) {
      memories += std::format("{}{} {}", memories.empty() ? "" : ", ", m.name, range_text(m.base, uint64_t{m.base} + m.size));
    }
    fail(file.name, std::format("{} bytes at 0x{:08x} are outside {}'s memory ({})", segment.bytes.size(), segment.address,
                                board.name, memories));
  }
}

void check_apart(const Loaded& file, const std::vector<Loaded>& others) {
  for (const Loaded& other : others) {
    for (const Segment& a : other.segments) {
      for (const Segment& b : file.segments) {
        const uint64_t from = std::max(a.address, b.address), to = std::min(end_of(a), end_of(b));
        if (from >= to) continue;
        fail(file.name, std::format("overlaps {} at {}: an ELF that is only there for its symbols goes in symbols = [...]",
                                    other.name, range_text(from, to)));
      }
    }
  }
}

// The byte of `segments` at `address`, if there is one.
std::optional<uint8_t> byte_at(const std::vector<Segment>& segments, uint32_t address) {
  for (const Segment& segment : segments) {
    const uint32_t offset = address - segment.address;
    if (offset < segment.bytes.size()) return segment.bytes[offset];
  }
  return std::nullopt;
}

// That `elf` was built with what is loaded, all of it, or its symbols mislead.
// Only its functions: a signed image has a header where the ELF has nothing yet.
void check_symbols(const ElfImage& elf, const std::string& name, const std::vector<Loaded>& images) {
  constexpr const char* kOtherwise = "(to use its symbols anyway: { file = \"...\", check = false })";
  const ElfImage::Symbol* missing = nullptr;
  bool compared = false;
  for (const ElfImage::Symbol& function : elf.symbols) {
    if (function.kind != ElfImage::Symbol::Kind::Function) continue;
    for (uint32_t at = function.address; at - function.address < function.size; ++at) {
      const std::optional<uint8_t> mine = byte_at(elf.segments, at);
      if (!mine) break;  // it runs elsewhere than where it is loaded
      bool is_there = false;
      for (const Loaded& image : images) {
        const std::optional<uint8_t> theirs = byte_at(image.segments, at);
        if (!theirs) continue;
        compared = is_there = true;
        if (*mine == *theirs) continue;
        fail(name, std::format("is of another build than {}: {}, at 0x{:08x}, differs {}", image.name, function.name,
                               function.address, kOtherwise));
      }
      if (is_there) continue;
      if (missing == nullptr) missing = &function;
      break;
    }
  }
  if (!compared) fail(name, std::format("has symbols for code that no image has {}", kOtherwise));
  if (missing == nullptr) return;
  fail(name, std::format("has {} at 0x{:08x}, which no image has in full: one is cut short or missing {}", missing->name,
                         missing->address, kOtherwise));
}

// Where a stripped `elf` says its symbols are, as GDB looks for them.
std::optional<fs::path> separate_symbols(const fs::path& elf) {
  const std::optional<DebugLink> link = debug_link(read_file(elf), elf.string());
  if (!link) return std::nullopt;
  for (const fs::path& file : {elf.parent_path() / link->file, elf.parent_path() / ".debug" / link->file}) {
    std::error_code error;
    if (!fs::is_regular_file(file, error) || fs::equivalent(file, elf, error)) continue;
    if (crc32(read_file(file)) != link->crc) {
      fail(file.string(), "does not go with " + elf.string() + ", as its checksum says: one of them was built again");
    }
    return file;
  }
  return std::nullopt;
}

}  // namespace

std::optional<ImageFormat> parse_image_format(std::string_view name) {
  if (name == "elf") return ImageFormat::Elf;
  if (name == "hex") return ImageFormat::Hex;
  if (name == "srec") return ImageFormat::Srec;
  if (name == "uf2") return ImageFormat::Uf2;
  if (name == "uimage") return ImageFormat::Uimage;
  if (name == "binary") return ImageFormat::Binary;
  return std::nullopt;
}

std::optional<ImageFormat> image_format(const fs::path& file) {
  if (is_target_elf(file)) return ImageFormat::Elf;
  constexpr size_t kEnough = 4096;  // the longest record is shorter
  Bytes start(kEnough);
  std::ifstream in(file, std::ios::binary);
  in.read(reinterpret_cast<char*>(start.data()), static_cast<std::streamsize>(start.size()));
  start.resize(static_cast<size_t>(in.gcount()));
  return format_of(start);
}

Firmware load_firmware(const std::vector<ImageFile>& images, const std::vector<SymbolFile>& symbols,
                       const BoardSpec& board) {
  Firmware firmware;
  ElfImage& all = firmware.image;
  std::vector<Loaded> loaded;
  std::optional<uint32_t> entry;

  const auto add_symbols = [&](const fs::path& file, const std::string& module, ElfImage elf) {
    for (ElfImage::Symbol& symbol : elf.symbols) {
      symbol.module = static_cast<uint16_t>(firmware.elfs.size());
      all.symbols.push_back(std::move(symbol));
    }
    firmware.elfs.push_back(file);
    all.modules.push_back(module.empty() ? file.stem().string() : module);
  };

  for (const ImageFile& image : images) {
    const std::string name = image.file.string();
    const std::optional<ImageFormat> format = image.format ? image.format : image_format(image.file);
    if (!format && !image.address) {
      fail(name, "is not an ELF for Arm or RISC-V, Intel HEX, S-record, UF2 or uImage file.  A raw binary needs its "
                 "address: { file = \"...\", address = 0x... }");
    }
    if (image.address && format && *format != ImageFormat::Binary) {
      fail(name, "says itself where it goes: address is for raw binaries (format = \"binary\", if it is to be there as it is)");
    }
    if (image.family && format != ImageFormat::Uf2) fail(name, "is not a UF2 file, so it has no family");
    // Most of an ELF is debugging information, which nobody needs here.
    const Bytes bytes = format == ImageFormat::Elf ? Bytes() : read_file(image.file);
    Contents contents;
    switch (format.value_or(ImageFormat::Binary)) {
      case ImageFormat::Elf: {
        ElfImage elf = load_elf(image.file);
        contents = {.segments = std::move(elf.segments), .entry = elf.entry, .machine = elf.machine,
                    .arm_profile = elf.arm_profile};
        std::optional<fs::path> separate;
        if (elf.symbols.empty()) separate = separate_symbols(image.file);
        const std::string module = image.module.empty() ? image.file.stem().string() : image.module;
        separate ? add_symbols(*separate, module, load_elf(*separate)) : add_symbols(image.file, module, std::move(elf));
        break;
      }
      case ImageFormat::Hex: contents = read_hex(bytes, name); break;
      case ImageFormat::Srec: contents = read_srec(bytes, name); break;
      case ImageFormat::Uf2: contents = read_uf2(bytes, name, image.family); break;
      case ImageFormat::Uimage: contents = read_uimage(bytes, name); break;
      case ImageFormat::Binary:
        if (!image.address) fail(name, "is a raw binary, which needs an address");
        if (bytes.empty()) fail(name, "is empty");
        contents = {.segments = {{.address = *image.address, .bytes = bytes, .executable = true}}};
        break;
    }
    if (contents.machine) {
      check_machine(*contents.machine, name, board, contents.arm_profile);
      if (contents.arm_profile) all.arm_profile = contents.arm_profile;
      all.machine = *contents.machine;
    }
    if (!entry) entry = contents.entry;
    Loaded file{name, std::move(contents.segments)};
    check_inside(file, board);
    check_apart(file, loaded);
    loaded.push_back(std::move(file));
  }

  for (const SymbolFile& symbol_file : symbols) {
    const std::string name = symbol_file.file.string();
    ElfImage elf = load_elf(symbol_file.file);
    check_machine(elf.machine, name, board, elf.arm_profile);
    if (elf.symbols.empty()) fail(name, "has no symbols");
    if (symbol_file.check) check_symbols(elf, name, loaded);
    if (all.machine == 0) all.machine = elf.machine;
    add_symbols(symbol_file.file, symbol_file.module, std::move(elf));
  }

  if (all.machine == 0) all.machine = board.core.type.starts_with("rv") ? ElfImage::kRiscv : ElfImage::kArm;
  if (firmware.elfs.size() > 1) {
    std::ranges::stable_sort(all.symbols, {}, &ElfImage::Symbol::address);
    std::set<std::string_view> modules;
    for (const std::string& module : all.modules) {
      if (modules.insert(module).second) continue;
      throw std::runtime_error("two ELF files of a machine are named " + module + ": give one a name of its own, "
                               "{ file = \"...\", name = \"...\" }, to tell their symbols apart");
    }
  }
  all.entry = entry.value_or(0);
  for (Loaded& file : loaded) std::ranges::move(file.segments, std::back_inserter(all.segments));
  if (loaded.size() > 1) std::ranges::stable_sort(all.segments, {}, &Segment::address);
  return firmware;
}

}  // namespace costar::target
