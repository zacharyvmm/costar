#include "costar/target/elf.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace costar::target {

namespace {

constexpr uint16_t kExecutable = 2;     // ET_EXEC
constexpr uint32_t kLoad = 1;           // PT_LOAD
constexpr uint32_t kSymbolTable = 2;    // SHT_SYMTAB
constexpr uint32_t kFlagExecute = 1;    // PF_X
constexpr uint32_t kSectionCode = 4;    // SHF_EXECINSTR
constexpr size_t kHeaderSize = 52;
constexpr size_t kSymbolSize = 16;

// Bounds-checked little-endian reads from the file.
class Reader {
 public:
  Reader(std::span<const uint8_t> bytes, const std::string& name) : bytes_(bytes), name_(name) {}

  std::span<const uint8_t> range(uint64_t offset, uint64_t size) const {
    if (offset > bytes_.size() || size > bytes_.size() - offset) fail("is truncated or malformed");
    return bytes_.subspan(offset, size);
  }
  uint32_t word(uint64_t offset) const {
    const auto b = range(offset, 4);
    return b[0] | b[1] << 8 | b[2] << 16 | static_cast<uint32_t>(b[3]) << 24;
  }
  uint16_t half(uint64_t offset) const {
    const auto b = range(offset, 2);
    return static_cast<uint16_t>(b[0] | b[1] << 8);
  }
  uint8_t byte(uint64_t offset) const { return range(offset, 1)[0]; }
  // The NUL-terminated string at `offset` of `table`.
  static std::string text(std::span<const uint8_t> table, uint32_t offset) {
    if (offset >= table.size()) return {};
    const auto from = table.begin() + offset;
    return {from, std::find(from, table.end(), uint8_t{0})};
  }
  [[noreturn]] void fail(const std::string& why) const { throw std::runtime_error(name_ + ": " + why); }

 private:
  std::span<const uint8_t> bytes_;
  const std::string& name_;
};

bool has_target_header(std::span<const uint8_t> b) {
  static constexpr uint8_t kMagic[] = {0x7f, 'E', 'L', 'F', 1 /* 32-bit */, 1 /* little-endian */};
  if (b.size() < kHeaderSize || std::memcmp(b.data(), kMagic, sizeof kMagic) != 0) return false;
  const int type = b[16] | b[17] << 8;
  const int machine = b[18] | b[19] << 8;
  return type == kExecutable && (machine == ElfImage::kArm || machine == ElfImage::kRiscv);
}

void read_segments(const Reader& file, ElfImage& image) {
  const uint32_t table = file.word(28);
  const uint16_t size = file.half(42), count = file.half(44);
  for (uint16_t i = 0; i < count; ++i) {
    const uint64_t header = uint64_t{table} + uint64_t{i} * size;
    const uint32_t bytes = file.word(header + 16);
    if (file.word(header) != kLoad || bytes == 0) continue;
    const auto data = file.range(file.word(header + 4), bytes);
    image.segments.push_back({.address = file.word(header + 12),
                              .bytes = {data.begin(), data.end()},
                              .executable = (file.word(header + 24) & kFlagExecute) != 0});
  }
}

void read_symbols(const Reader& file, ElfImage& image) {
  const uint32_t sections = file.word(32);
  const uint16_t size = file.half(46), count = file.half(48);
  for (uint16_t i = 0; i < count; ++i) {
    const uint64_t header = uint64_t{sections} + uint64_t{i} * size;
    if (file.word(header + 4) != kSymbolTable) continue;
    const uint32_t from = file.word(header + 16), bytes = file.word(header + 20), link = file.word(header + 24);
    if (link >= count) file.fail("has a symbol table without strings");
    const uint64_t strings = uint64_t{sections} + uint64_t{link} * size;
    const auto names = file.range(file.word(strings + 16), file.word(strings + 20));
    for (uint32_t at = 0; at + kSymbolSize <= bytes; at += kSymbolSize) {
      const uint64_t symbol = uint64_t{from} + at;
      std::string name = Reader::text(names, file.word(symbol));
      if (name.empty()) continue;
      const uint8_t type = file.byte(symbol + 12) & 0xf;
      const auto kind = type == 2   ? ElfImage::Symbol::Kind::Function
                        : type == 1 ? ElfImage::Symbol::Kind::Object
                                    : ElfImage::Symbol::Kind::Other;
      uint32_t address = file.word(symbol + 4);
      if (kind == ElfImage::Symbol::Kind::Function && image.machine == ElfImage::kArm) address &= ~1u;
      uint32_t code_end = 0;
      const uint16_t section = file.half(symbol + 14);
      if (const bool global = file.byte(symbol + 12) >> 4 != 0; global && section < count) {
        const uint64_t its = uint64_t{sections} + uint64_t{section} * size;
        if ((file.word(its + 8) & kSectionCode) != 0) code_end = file.word(its + 12) + file.word(its + 20);
      }
      image.symbols.push_back({std::move(name), address, file.word(symbol + 8), kind, 0, code_end});
    }
  }
  std::ranges::stable_sort(image.symbols, {}, &ElfImage::Symbol::address);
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
  std::vector<uint8_t> bytes(error ? 0 : size);
  std::ifstream in(file, std::ios::binary);
  const bool read = in && in.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
  if (error || !read) throw std::runtime_error(file.string() + ": can't be read");
  return parse_elf(bytes, file.string());
}

ElfImage parse_elf(std::span<const uint8_t> bytes, const std::string& name) {
  const Reader file(bytes, name);
  if (!has_target_header(bytes)) file.fail("is not a 32-bit little-endian Arm or RISC-V executable");
  ElfImage image;
  image.machine = file.half(18);
  image.entry = file.word(24);
  read_segments(file, image);
  read_symbols(file, image);
  return image;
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
