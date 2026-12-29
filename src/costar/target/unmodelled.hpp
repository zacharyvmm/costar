#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "costar/target/board.hpp"
#include "costar/target/bus.hpp"
#include "costar/target/elf.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/state_io.hpp"

namespace costar::target {

// The registers of a chip that no model has.  What an access to one does is the
// board's choice (BoardSpec::unmodelled): with Warn and Svd a register reads its
// reset value from the SVD file, or 0, until it is written, and then what was
// written to its writable bits.  The first read and the first write of each are
// in the trace, as "unmodelled".
class UnmodelledRegisters final : public Bus::Elsewhere {
 public:
  // `pc` tells the instruction that is being executed.
  UnmodelledRegisters(Chip& chip, const BoardSpec& board, const ElfImage& firmware, std::function<uint32_t()> pc);

  bool read(uint32_t address, unsigned width, uint32_t& value) override;
  bool write(uint32_t address, unsigned width, uint32_t value) override;
  std::optional<uint32_t> peek(uint32_t address, unsigned width) const override;

  void reset() { words_.clear(); }
  void state(StateIo& io) { io(words_, said_); }

 private:
  // What the SVD file says of the registers in four bytes.
  struct Word {
    uint32_t reset = 0, writable = UINT32_MAX, clears = 0, sets = 0, toggles = 0;
  };
  Word word_at(uint32_t address) const;
  // Whether firmware may use it; if not, false for a bus error, or the machine stops.
  bool goes_on(uint32_t address, unsigned width, const char* does);
  void say_once(uint32_t address, bool writes, uint32_t value);
  // "I2S1.CR1 (0x40013000)", and "in i2s_init"
  std::string name_of(uint32_t address) const;
  std::string where() const;

  Chip& chip_;
  const Unmodelled mode_;
  const std::shared_ptr<const Svd> svd_;
  const ElfImage& firmware_;
  const std::function<uint32_t()> pc_;
  uint32_t first_, last_;  // where a chip of this kind has its peripherals
  std::map<uint32_t, uint32_t> words_;  // those that were written, by address
  std::map<uint32_t, uint8_t> said_;    // what the trace has, by address: 1 a read, 2 a write
};

}  // namespace costar::target
