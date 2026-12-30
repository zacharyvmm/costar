#include "costar/target/elf.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <istream>
#include <memory>
#include <stdexcept>
#include <string>

namespace costar::target {

namespace {

constexpr uint16_t kRelocatable = 1;    // ET_REL
constexpr uint16_t kExecutable = 2;     // ET_EXEC
constexpr uint32_t kLoad = 1;           // PT_LOAD
constexpr uint32_t kContents = 1;       // SHT_PROGBITS
constexpr uint32_t kSymbolTable = 2;    // SHT_SYMTAB
constexpr uint32_t kStrings = 3;        // SHT_STRTAB
constexpr uint32_t kRelocationsA = 4;   // SHT_RELA
constexpr uint32_t kRelocations = 9;    // SHT_REL
constexpr uint32_t kFlagExecute = 1;    // PF_X
constexpr uint32_t kSectionLoaded = 2;  // SHF_ALLOC
constexpr uint32_t kSectionCode = 4;    // SHF_EXECINSTR
constexpr size_t kHeaderSize = 52;
constexpr size_t kSegmentHeaderSize = 32;
constexpr size_t kSectionHeaderSize = 40;
constexpr size_t kSymbolSize = 16;

// Bounds-checked little-endian reads from the file.
class Reader {
 public:
  Reader(std::span<const uint8_t> bytes, const std::string& name) : bytes_(bytes.data()), size_(bytes.size()), name_(name) {}
  // Reads what is asked for: most of a file is debug information, usually.
  Reader(std::istream& file, uint64_t size, const std::string& name)
      : bytes_(nullptr), size_(size), name_(name), file_(&file),
        buffer_(std::make_unique_for_overwrite<uint8_t[]>(size)), blocks_(size / kBlock + 1) {
    bytes_ = buffer_.get();
  }

  std::span<const uint8_t> range(uint64_t offset, uint64_t size) const {
    if (offset > size_ || size > size_ - offset) fail("is truncated or malformed");
    if (file_ != nullptr && size != 0) {
      for (uint64_t block = offset / kBlock; block <= (offset + size - 1) / kBlock; ++block) {
        if (!blocks_[block]) read(block);
      }
    }
    return {bytes_ + offset, static_cast<size_t>(size)};
  }
  uint32_t word(uint64_t offset) const { return word_in(range(offset, 4), 0); }
  static uint32_t word_in(std::span<const uint8_t> b, size_t at) {
    return b[at] | b[at + 1] << 8 | b[at + 2] << 16 | static_cast<uint32_t>(b[at + 3]) << 24;
  }
  uint16_t half(uint64_t offset) const {
    const auto b = range(offset, 2);
    return static_cast<uint16_t>(b[0] | b[1] << 8);
  }
  // The NUL-terminated string at `offset` of `table`.
  static std::string text(std::span<const uint8_t> table, uint32_t offset) {
    if (offset >= table.size()) return {};
    const auto from = table.begin() + offset;
    const auto* end = static_cast<const uint8_t*>(std::memchr(&*from, 0, table.size() - offset));
    return {from, end == nullptr ? table.end() : from + (end - &*from)};
  }
  [[noreturn]] void fail(const std::string& why) const { throw std::runtime_error(name_ + ": " + why); }

 private:
  static constexpr uint64_t kBlock = 16 * 1024;

  void read(uint64_t block) const {
    const uint64_t from = block * kBlock, size = std::min(kBlock, size_ - from);
    file_->seekg(static_cast<std::streamoff>(from));
    if (!file_->read(reinterpret_cast<char*>(buffer_.get() + from), static_cast<std::streamsize>(size))) {
      fail("can't be read");
    }
    blocks_[block] = true;
  }

  const uint8_t* bytes_;
  uint64_t size_;
  const std::string& name_;
  std::istream* file_ = nullptr;
  std::unique_ptr<uint8_t[]> buffer_;
  mutable std::vector<bool> blocks_;  // that have been read
};

bool has_target_header(std::span<const uint8_t> b) {
  static constexpr uint8_t kMagic[] = {0x7f, 'E', 'L', 'F', 1 /* 32-bit */, 1 /* little-endian */};
  if (b.size() < kHeaderSize || std::memcmp(b.data(), kMagic, sizeof kMagic) != 0) return false;
  const int type = b[16] | b[17] << 8;
  const int machine = b[18] | b[19] << 8;
  // An object file has no program headers.  A flattened image does, and
  // check_flattened() looks at the rest of it.
  const int segments = b[44] | b[45] << 8;
  return (type == kExecutable && (machine == ElfImage::kArm || machine == ElfImage::kRiscv)) ||
         (type == kRelocatable && machine == ElfImage::kArm && segments != 0);
}

// Flattened Arm firmware such as Hubris can have the type of an object file
// even though its bytes are at their final addresses. Require fixed load
// addresses, no relocations or symbols, and agreement between the section
// and program headers.
void check_flattened(const Reader& file) {
  const auto fail = [&](const std::string& why) {
    file.fail("is a relocatable ELF, not an executable, and " + why);
  };
  const uint32_t segment_table = file.word(28), section_table = file.word(32), entry = file.word(24);
  const uint16_t segment_count = file.half(44), section_count = file.half(48);
  if (file.range(6, 1)[0] != 1 || file.word(20) != 1 || file.half(40) != kHeaderSize ||
      segment_table < kHeaderSize || file.half(42) != kSegmentHeaderSize) fail("its header is malformed");
  // Without sections, there is no telling whether it has relocations.
  if (section_table == 0 || section_count == 0) fail("has no sections to say that it is linked");
  if (section_table < kHeaderSize || file.half(46) != kSectionHeaderSize) fail("its header is malformed");
  file.range(segment_table, uint64_t{segment_count} * kSegmentHeaderSize);
  file.range(section_table, uint64_t{section_count} * kSectionHeaderSize);
  if (file.word(uint64_t{section_table} + 4) != 0) fail("section zero must be null");

  struct Loaded {
    uint32_t address, offset, size;
  };
  std::vector<Loaded> segments;
  for (uint16_t i = 0; i < segment_count; ++i) {
    const uint64_t header = uint64_t{segment_table} + uint64_t{i} * kSegmentHeaderSize;
    const Loaded segment{.address = file.word(header + 12), .offset = file.word(header + 4), .size = file.word(header + 16)};
    if (file.word(header) != kLoad) fail("has a segment that is not to be loaded");
    if (file.word(header + 8) != segment.address) fail("has a segment that runs elsewhere than where it is loaded");
    if (file.word(header + 20) != segment.size) fail("has a segment that is not all in the file");
    if (segment.size == 0) continue;
    file.range(segment.offset, segment.size);
    if (segment.size - 1 > UINT32_MAX - segment.address) fail("has a segment that goes beyond the last address");
    segments.push_back(segment);
  }
  std::ranges::sort(segments, {}, &Loaded::address);
  for (size_t i = 1; i < segments.size(); ++i) {
    if (segments[i].address - segments[i - 1].address < segments[i - 1].size) fail("has segments that overlap");
  }
  // The segment that has all of `size` bytes at `address`, else nullptr.
  const auto segment_with = [&](uint32_t address, uint32_t size) -> const Loaded* {
    const auto after = std::ranges::upper_bound(segments, address, {}, &Loaded::address);
    if (after == segments.begin()) return nullptr;
    const Loaded& segment = *(after - 1);
    const uint32_t offset = address - segment.address;
    return offset < segment.size && size <= segment.size - offset ? &segment : nullptr;
  };

  bool any_loaded = false;
  for (uint16_t i = 1; i < section_count; ++i) {  // section 0 is always null
    const uint64_t header = uint64_t{section_table} + uint64_t{i} * kSectionHeaderSize;
    const uint32_t type = file.word(header + 4), address = file.word(header + 12);
    const uint32_t offset = file.word(header + 16), size = file.word(header + 20);
    if (type == 0) continue;
    if (type == kRelocations || type == kRelocationsA) fail("has relocations: it has yet to be linked");
    if (type == kSymbolTable) fail("has symbols with section-relative values");
    if (type != kContents && type != kStrings) {
      fail("has a section of type " + std::to_string(type) + " unsupported in flattened images");
    }
    file.range(offset, size);
    if ((file.word(header + 8) & kSectionLoaded) == 0 || size == 0) continue;
    if (type != kContents) fail("has a loadable string table");
    const Loaded* segment = segment_with(address, size);
    if (segment == nullptr || offset < segment->offset || offset - segment->offset != address - segment->address) {
      fail("has a section that no segment loads at its address: it has yet to be linked");
    }
    any_loaded = true;
  }
  if (!any_loaded) fail("has no section that is loaded");
  if ((entry & 1) == 0 || segment_with(entry & ~1u, 2) == nullptr) fail("its entry point is not Thumb code that it loads");
}

void read_segments(const Reader& file, ElfImage& image) {
  // Flattening loses which segments have code: as in a HEX file, any may.
  const bool flattened = file.half(16) == kRelocatable;
  const uint32_t table = file.word(28);
  const uint16_t size = file.half(42), count = file.half(44);
  for (uint16_t i = 0; i < count; ++i) {
    const uint64_t header = uint64_t{table} + uint64_t{i} * size;
    const uint32_t bytes = file.word(header + 16);
    if (file.word(header) != kLoad || bytes == 0) continue;
    const auto data = file.range(file.word(header + 4), bytes);
    image.segments.push_back({.address = file.word(header + 12),
                              .bytes = {data.begin(), data.end()},
                              .executable = flattened || (file.word(header + 24) & kFlagExecute) != 0});
  }
}

// Arm ABI addenda32, build attributes. Only the aeabi file scope describes
// the whole image. Vendor data and section or symbol overrides can contain
// arbitrary bytes, so skip them by their declared lengths.
uint8_t arm_profile(const Reader& file, std::span<const uint8_t> section) {
  using Bytes = std::span<const uint8_t>;
  if (section.empty() || section.front() != 'A') return 0;
  section = section.subspan(1);
  const auto malformed = [&] { file.fail("has malformed Arm build attributes"); };
  const auto uleb = [&](Bytes& bytes) -> uint32_t {
    uint32_t value = 0;
    for (unsigned shift = 0;; shift += 7) {
      if (bytes.empty() || (shift == 28 && bytes.front() > 15)) malformed();
      const uint8_t byte = bytes.front();
      bytes = bytes.subspan(1);
      value |= static_cast<uint32_t>(byte & 127) << shift;
      if (byte < 128) return value;
    }
  };
  const auto string = [&](Bytes& bytes) {
    const auto end = std::ranges::find(bytes, 0);
    if (end == bytes.end()) malformed();
    const std::string_view value(reinterpret_cast<const char*>(bytes.data()), end - bytes.begin());
    bytes = bytes.subspan(value.size() + 1);
    return value;
  };
  // Length includes the tag (if any) and the length field itself.
  const auto record = [&](Bytes& bytes, size_t tag_bytes) {
    if (bytes.size() < 4) malformed();
    const uint32_t size = Reader::word_in(bytes, 0);
    if (size < tag_bytes + 4 || size - tag_bytes > bytes.size()) malformed();
    const Bytes payload = bytes.subspan(4, size - tag_bytes - 4);
    bytes = bytes.subspan(size - tag_bytes);
    return payload;
  };
  uint8_t profile = 0;
  while (!section.empty()) {
    Bytes vendor = record(section, 0);
    if (string(vendor) != "aeabi") continue;
    while (!vendor.empty()) {
      const size_t before = vendor.size();
      const uint32_t scope = uleb(vendor);
      Bytes attributes = record(vendor, before - vendor.size());
      if (scope != 1) continue;  // Tag_File
      while (!attributes.empty()) {
        const uint32_t tag = uleb(attributes);
        if (tag == 4 || tag == 5 || (tag >= 32 && tag % 2 != 0)) {
          string(attributes);
          continue;
        }
        const uint32_t value = uleb(attributes);
        if (tag == 32) string(attributes);  // Tag_compatibility has both
        if (tag == 7 && (value == 'A' || value == 'R' || value == 'S' || value == 'M')) {
          profile = static_cast<uint8_t>(value);
        }
        // From Armv8 onward Tag_CPU_arch can imply the profile by itself.
        if (tag == 6) {
          if (value == 14 || (value >= 18 && value <= 20) || value == 22) profile = 'A';
          if (value == 15) profile = 'R';
        }
      }
    }
  }
  return profile;
}

void read_symbols(const Reader& file, ElfImage& image) {
  const uint32_t sections = file.word(32);
  const uint16_t size = file.half(46), count = file.half(48);
  std::vector<uint32_t> code_ends(count);  // by section, 0: it has no code
  for (uint16_t i = 0; i < count; ++i) {
    const uint64_t header = uint64_t{sections} + uint64_t{i} * size;
    constexpr uint32_t kArmAttributes = 0x7000'0003;  // SHT_ARM_ATTRIBUTES
    if (image.machine == ElfImage::kArm && file.word(header + 4) == kArmAttributes) {
      image.arm_profile = arm_profile(file, file.range(file.word(header + 16), file.word(header + 20)));
    }
    if ((file.word(header + 8) & kSectionCode) != 0) code_ends[i] = file.word(header + 12) + file.word(header + 20);
  }
  for (uint16_t i = 0; i < count; ++i) {
    const uint64_t header = uint64_t{sections} + uint64_t{i} * size;
    if (file.word(header + 4) != kSymbolTable) continue;
    const uint32_t from = file.word(header + 16), bytes = file.word(header + 20), link = file.word(header + 24);
    if (link >= count) file.fail("has a symbol table without strings");
    const uint64_t strings = uint64_t{sections} + uint64_t{link} * size;
    const auto names = file.range(file.word(strings + 16), file.word(strings + 20));
    const uint32_t entries = bytes / kSymbolSize;
    const auto symbols = file.range(from, uint64_t{entries} * kSymbolSize);
    image.symbols.reserve(image.symbols.size() + entries);
    for (uint32_t n = 0; n < entries; ++n) {
      const auto symbol = symbols.subspan(n * kSymbolSize, kSymbolSize);
      std::string name = Reader::text(names, Reader::word_in(symbol, 0));
      if (name.empty()) continue;
      const uint8_t type = symbol[12] & 0xf;
      const auto kind = type == 2   ? ElfImage::Symbol::Kind::Function
                        : type == 1 ? ElfImage::Symbol::Kind::Object
                                    : ElfImage::Symbol::Kind::Other;
      uint32_t address = Reader::word_in(symbol, 4);
      if (kind == ElfImage::Symbol::Kind::Function && image.machine == ElfImage::kArm) address &= ~1u;
      const auto section = static_cast<uint16_t>(symbol[14] | symbol[15] << 8);
      const bool global = symbol[12] >> 4 != 0;
      const uint32_t code_end = global && section < count ? code_ends[section] : 0;
      image.symbols.push_back({std::move(name), address, Reader::word_in(symbol, 8), kind, 0, code_end});
    }
  }
  std::ranges::stable_sort(image.symbols, {}, &ElfImage::Symbol::address);
}

ElfImage parse(const Reader& file, uint64_t size) {
  if (size < kHeaderSize || !has_target_header(file.range(0, kHeaderSize))) {
    file.fail("is not a 32-bit little-endian Arm or RISC-V executable");
  }
  if (file.half(16) == kRelocatable) check_flattened(file);
  ElfImage image;
  image.machine = file.half(18);
  image.entry = file.word(24);
  read_segments(file, image);
  read_symbols(file, image);
  return image;
}

}  // namespace

const ElfImage::Symbol* ElfImage::find(std::string_view name) const {
  const auto it = std::ranges::find(symbols, name, &Symbol::name);
  return it == symbols.end() ? nullptr : &*it;
}

ElfImage::Qualified ElfImage::qualified(std::string_view name) const {
  const size_t colon = name.find(':');
  const auto module = colon == std::string_view::npos ? modules.end() : std::ranges::find(modules, name.substr(0, colon));
  if (module == modules.end()) return {std::nullopt, name};
  return {static_cast<uint16_t>(module - modules.begin()), name.substr(colon + 1)};
}

const ElfImage::Symbol* ElfImage::at(uint32_t address) const {
  auto it = std::ranges::upper_bound(symbols, address, {}, &Symbol::address);
  while (it != symbols.begin()) {
    --it;
    if (it->kind != Symbol::Kind::Other && address - it->address < it->size) return &*it;
  }
  return nullptr;
}

bool is_target_elf(const std::filesystem::path& file) {
  std::ifstream in(file, std::ios::binary);
  std::vector<uint8_t> header(kHeaderSize);
  in.read(reinterpret_cast<char*>(header.data()), static_cast<std::streamsize>(header.size()));
  return in.gcount() == static_cast<std::streamsize>(kHeaderSize) && has_target_header(header);
}

ElfImage load_elf(const std::filesystem::path& file) {
  std::error_code error;
  const uintmax_t size = std::filesystem::file_size(file, error);
  std::ifstream in(file, std::ios::binary);
  const std::string name = file.string();
  if (error || !in) throw std::runtime_error(name + ": can't be read");
  return parse(Reader(in, size, name), size);
}

ElfImage parse_elf(std::span<const uint8_t> bytes, const std::string& name) {
  return parse(Reader(bytes, name), bytes.size());
}

std::optional<DebugLink> debug_link(std::span<const uint8_t> elf, const std::string& name) {
  const Reader file(elf, name);
  const uint32_t sections = file.word(32);
  const uint16_t size = file.half(46), count = file.half(48), names_section = file.half(50);
  if (names_section >= count) return std::nullopt;
  const uint64_t names_header = uint64_t{sections} + uint64_t{names_section} * size;
  const auto names = file.range(file.word(names_header + 16), file.word(names_header + 20));
  for (uint16_t i = 0; i < count; ++i) {
    const uint64_t header = uint64_t{sections} + uint64_t{i} * size;
    if (Reader::text(names, file.word(header)) != ".gnu_debuglink") continue;
    // The name, padded to 4 bytes, and the CRC.
    const uint32_t from = file.word(header + 16), bytes = file.word(header + 20);
    std::string linked = Reader::text(file.range(from, bytes), 0);
    const uint64_t crc = (linked.size() + 4) / 4 * 4;
    if (linked.empty() || crc + 4 > bytes) file.fail("has a malformed .gnu_debuglink");
    return DebugLink{std::move(linked), file.word(from + crc)};
  }
  return std::nullopt;
}

}  // namespace costar::target
