#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace costar::target {

// The registers of a chip, from its vendor's CMSIS-SVD file.
class Svd {
 public:
  struct Field {
    std::string name;
    unsigned bit, width;
    std::vector<std::pair<uint32_t, std::string>> values = {};  // names for some
  };
  struct Register {
    std::string peripheral;
    std::string name;  // "CR1"; within clusters "CH[0].CONFIG"
    uint32_t address;
    unsigned width;  // in bytes: 1, 2 or 4
    uint32_t reset;
    // What a write does to each bit: nothing if it isn't writable, else it
    // takes the bit, or a 1 in it clears, sets or toggles.
    uint32_t writable = 0, clears = 0, sets = 0, toggles = 0;
    std::vector<Field> fields = {};  // by bit

    std::string full_name() const { return peripheral + "." + name; }
  };
  struct Block {
    std::string peripheral;
    uint32_t address, size;
  };

  // By address.  Where several descriptions share one (a register with two
  // modes), those after the file's first are left out.
  const std::vector<Register>& registers() const { return registers_; }
  // The addresses that peripherals have, registers or not.
  const std::vector<Block>& blocks() const { return blocks_; }

  // The register that contains `address`, else nullptr.
  const Register* at(uint32_t address) const;
  // The first register in [address, address + 4), else nullptr.
  const Register* in_word(uint32_t address) const;
  // The name of the peripheral that has `address`, else "".
  std::string_view peripheral_at(uint32_t address) const;

 private:
  friend Svd parse_svd(std::string_view xml, const std::string& name);
  std::vector<Register> registers_;
  std::vector<Block> blocks_;
};

// "EN=1 MODE=2 (Master)": the fields of `value` that aren't 0.
std::string describe_fields(const Svd::Register& reg, uint32_t value);

// Throws std::runtime_error naming the file if it isn't one.
Svd load_svd(const std::filesystem::path& file);
Svd parse_svd(std::string_view xml, const std::string& name);
// load_svd(), once for all boards that have the same file at a time.
std::shared_ptr<const Svd> shared_svd(const std::filesystem::path& file);

}  // namespace costar::target
