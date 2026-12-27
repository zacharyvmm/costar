#include "costar/target/elf.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <istream>
#include <memory>
#include <stdexcept>

namespace costar::target {

namespace {

constexpr uint16_t kExecutable = 2;     // ET_EXEC
constexpr uint32_t kLoad = 1;           // PT_LOAD
constexpr uint32_t kSymbolTable = 2;    // SHT_SYMTAB
constexpr uint32_t kFlagExecute = 1;    // PF_X
constexpr size_t kHeaderSize = 52;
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
    return {bytes_ + offset, size};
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
      image.symbols.push_back({std::move(name), address, Reader::word_in(symbol, 8), kind});
    }
  }
  std::ranges::stable_sort(image.symbols, {}, &ElfImage::Symbol::address);
}

ElfImage parse(const Reader& file, uint64_t size) {
  if (size < kHeaderSize || !has_target_header(file.range(0, kHeaderSize))) {
    file.fail("is not a 32-bit little-endian Arm or RISC-V executable");
  }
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

}  // namespace costar::target
