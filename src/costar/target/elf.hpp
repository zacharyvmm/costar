#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace costar::target {

// A 32-bit little-endian ELF executable for a microcontroller.
struct ElfImage {
  static constexpr uint16_t kArm = 40;
  static constexpr uint16_t kRiscv = 243;

  struct Segment {
    uint32_t address;  // where it is loaded (its physical address: flash, for .data)
    std::vector<uint8_t> bytes;
    bool executable;
  };
  struct Symbol {
    enum class Kind { Function, Object, Other };
    std::string name;
    uint32_t address;  // without the Thumb bit
    uint32_t size;
    Kind kind;
  };

  uint16_t machine = 0;
  uint32_t entry = 0;
  std::vector<Segment> segments;  // only those with bytes in the file
  std::vector<Symbol> symbols;    // by address; empty if stripped

  const Symbol* find(std::string_view name) const;
  // The function or object that contains `address`, else nullptr.
  const Symbol* at(uint32_t address) const;
};

// Whether `file` starts as an ELF for a microcontroller: 32-bit, little-endian,
// EM_ARM or EM_RISCV, and an executable (not a host shared object).
bool is_target_elf(const std::filesystem::path& file);
// Throws std::runtime_error naming the file if it isn't one or is malformed.
ElfImage load_elf(const std::filesystem::path& file);
ElfImage parse_elf(std::span<const uint8_t> bytes, const std::string& name);

}  // namespace costar::target
