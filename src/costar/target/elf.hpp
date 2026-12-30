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
    uint16_t module = 0;  // which of `modules` it is from
    // A global name in a section of code: where that ends.  Assembly may not say
    // that its functions are functions.
    uint32_t code_end = 0;
  };

  uint16_t machine = 0;
  uint8_t arm_profile = 0;  // Tag_CPU_arch_profile, zero if unknown
  uint32_t entry = 0;
  std::vector<Segment> segments;  // only those with bytes in the file
  std::vector<Symbol> symbols;    // by address; empty if stripped
  // Names for the ELF files that the symbols are from (load_firmware()):
  // "mcuboot:main" is main in the one named mcuboot.
  std::vector<std::string> modules = {};

  const Symbol* find(std::string_view name) const;
  // `name` without the module it starts with, if it starts with one's name and
  // a colon.
  struct Qualified {
    std::optional<uint16_t> module;
    std::string_view name;
  };
  Qualified qualified(std::string_view name) const;
  // The function or object that contains `address`, else nullptr.
  const Symbol* at(uint32_t address) const;
};

// Whether `file` starts as an ELF for a microcontroller: 32-bit, little-endian,
// EM_ARM or EM_RISCV, and an executable (not a host shared object).  Also an Arm
// ET_REL file with program headers, which object files don't have: load_elf()
// takes it if it is a linked image that was flattened (Hubris's are), and says
// why if not.
bool is_target_elf(const std::filesystem::path& file);
// Throws std::runtime_error naming the file if it isn't one or is malformed.
ElfImage load_elf(const std::filesystem::path& file);
ElfImage parse_elf(std::span<const uint8_t> bytes, const std::string& name);

// The separate file that has the symbols of an ELF that was stripped with
// objcopy --add-gnu-debuglink, and the CRC-32 of its contents.
struct DebugLink {
  std::string file;
  uint32_t crc;
};
std::optional<DebugLink> debug_link(std::span<const uint8_t> elf, const std::string& name);

}  // namespace costar::target
