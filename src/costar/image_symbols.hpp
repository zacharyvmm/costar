#pragma once

#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "costar/cpu.hpp"

namespace costar {

// The variables of a loaded firmware image (a shared object), by the names in
// its file's symbol table: statics too, unless the file is stripped.  The
// table is in the system's own format (image_symbols_<os>.cpp).
class ImageSymbols final : public CpuMemory {
 public:
  // `inside` points to a function of the loaded copy of `file`.
  ImageSymbols(const std::filesystem::path& file, const void* inside);

  Symbol symbol(std::string_view name) const override;
  bool read(uint64_t address, std::span<uint8_t> to) const override;
  bool write(uint64_t address, std::span<const uint8_t> from) override;
  bool can_write(uint64_t address, size_t size) const override;
  bool fixed_addresses() const override { return false; }

 private:
  struct Range {
    uint64_t begin;
    uint64_t end;
    bool writable;
  };
  void add(std::string_view name, Symbol symbol);
  const Range* find(uint64_t address, size_t size) const;

  std::string file_;
  std::vector<Range> loaded_;
  std::unordered_map<std::string, std::vector<Symbol>> symbols_;
};

}  // namespace costar
