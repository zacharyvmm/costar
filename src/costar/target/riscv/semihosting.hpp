#pragma once

#include <cstdint>
#include <string>

#include "costar/target/bus.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/state_io.hpp"

namespace costar::target::riscv {

// The host side of Arm's semihosting interface, which RISC-V shares: console
// output, exit and clocks.  Nothing of the host itself shows: its files don't
// exist here, and its clocks read virtual time.
class Semihosting {
 public:
  Semihosting(Chip& chip, Bus& bus) : chip_(chip), bus_(bus) {}

  void reset() { line_.clear(); }
  // Operation number and parameter as the firmware passed them; what it gets back.
  uint32_t call(uint32_t operation, uint32_t parameter);
  void state(StateIo& io) { io(line_, errno_); }

 private:
  uint32_t argument(uint32_t block, unsigned index) const;
  std::string text(uint32_t address) const;
  std::string text(uint32_t address, uint32_t size) const;
  uint32_t open(uint32_t block);
  void print(std::string_view text);
  void exit(int status);

  Chip& chip_;
  Bus& bus_;
  std::string line_;  // printed so far, logged when it ends
  uint32_t errno_ = 0;
};

}  // namespace costar::target::riscv
