#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "costar/target/state_io.hpp"

namespace costar::target::riscv {

enum class Privilege : uint8_t { User = 0, Machine = 3 };

// What an access does; also a permission, as pmpcfg orders them.
enum Access : uint8_t { kRead = 1, kWrite = 2, kExecute = 4, kAll = 7 };

// Physical memory protection: pmpcfg and pmpaddr, and what they allow.
class Pmp {
 public:
  // `granule` is the smallest region the core can protect: a power of two, at
  // least 4 bytes.
  Pmp(unsigned regions, uint32_t granule);

  void reset();
  unsigned regions() const { return static_cast<unsigned>(regions_.size()); }

  uint32_t read_config(unsigned word) const;  // pmpcfg0, 1, ...
  uint32_t read_address(unsigned region) const;
  void write_config(unsigned word, uint32_t value);
  void write_address(unsigned region, uint32_t value);

  bool allows(uint32_t address, uint32_t size, Access access, Privilege mode) const;
  // What `mode` may do in all of [address, address + size) with accesses that
  // are aligned and at most 4 bytes; nullopt if it differs from place to place.
  std::optional<uint8_t> uniform_permissions(uint32_t address, uint32_t size, Privilege mode) const;

  void state(StateIo& io);

 private:
  struct Region {
    uint8_t config = 0;
    uint32_t address = 0;  // pmpaddr as written: bits 33 to 2
    // The bytes it covers: [begin, end), empty if off.
    uint64_t begin = 0;
    uint64_t end = 0;
  };
  bool locked(unsigned region) const;
  void find_bounds();

  std::vector<Region> regions_;
  uint32_t granule_;
};

}  // namespace costar::target::riscv
