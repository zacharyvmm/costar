#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/riscv/interrupts.hpp"

namespace costar::target::riscv {

// The core-local interrupt controller (CLIC) of the RISC-V fast interrupts
// draft 0.9, for machine mode: extensions Smclic, Smclicconfig and, with
// `vectoring`, Smclicshv.  It chooses the interrupt; the hart, which finds it
// under the name "clic", has its CSRs and takes the traps.  In CLIC mode the
// board's interrupt line n is interrupt n, and the CLINT's are 3 and 7.
//
// The registers are memory-mapped as in the drafts before March 2024 (and most
// chips), and reached through miselect and mireg as in those after.
//
// Parameters:
//   interrupts    how many (64)
//   ctl_bits      implemented bits of clicintctl (8)
//   vectoring     whether interrupts can be hardware-vectored (true)
//   cfg_from_bit  where cliccfg's nlbits are: 1 in the drafts before March
//                 2023, 0 after (0)
class Clic final : public Peripheral, public InterruptController {
 public:
  Clic(Chip& chip, const PeripheralSpec& spec);

  // Pending, enabled and more urgent than all others.  Level 0: there is none.
  struct Choice {
    uint32_t interrupt = 0;
    uint8_t level = 0;
    bool vectored = false;
  };
  const Choice& choice() const { return choice_; }
  // The core serves it: an edge is no longer pending.
  void claim(uint32_t interrupt);
  bool vectoring() const { return vectoring_; }

  // Registers `mireg` (1) and `mireg2` (2) for this miselect.
  std::optional<uint32_t> read_indirect(uint32_t select, unsigned mireg) const;
  void write_indirect(uint32_t select, unsigned mireg, uint32_t value);

  void set_source(unsigned interrupt, bool level) override;

  uint32_t read(uint32_t offset, unsigned width) override;
  void write(uint32_t offset, uint32_t value, unsigned width) override;
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override;
  void reset() override;
  void state(StateIo& io) override;

 private:
  // The bytes of an interrupt's word in memory.
  enum Field : uint32_t { kPending = 0, kEnabled = 1, kAttributes = 2, kControl = 3 };
  struct Interrupt {
    uint8_t attributes, control;
    bool enabled, edge_pending, line;
  };

  bool pending(const Interrupt& interrupt) const;
  uint8_t field(uint32_t interrupt, Field field) const;
  void set_field(uint32_t interrupt, Field field, uint8_t value);
  std::optional<uint8_t> byte(uint32_t offset) const;
  uint32_t config() const;
  void set_config(uint32_t value);
  void update();

  uint32_t ctl_bits_, cfg_from_bit_;
  bool vectoring_;
  std::vector<Interrupt> interrupts_;
  uint32_t level_bits_ = 0;
  Choice choice_;  // follows from the rest
};

std::unique_ptr<Peripheral> make_clic(Chip& chip, const PeripheralSpec& spec);

}  // namespace costar::target::riscv
