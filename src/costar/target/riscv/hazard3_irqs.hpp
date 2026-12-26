#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "costar/target/riscv/ops.hpp"
#include "costar/target/state_io.hpp"

namespace costar::target::riscv {

// The interrupt controller inside the Hazard3 core (extension Xh3irq), as in
// the RP2350: up to 512 level-sensitive interrupts with priorities, behind the
// machine external interrupt.  It is only reached through CSRs, most of them
// windows into arrays, whose index is in the value that the instruction
// writes.  From the Hazard3 manual, "Custom Interrupt Handling CSRs".
class Hazard3Irqs {
 public:
  Hazard3Irqs(uint32_t interrupts, uint32_t priority_bits);

  void reset();
  void state(StateIo& io);

  uint32_t size() const { return static_cast<uint32_t>(interrupts_.size()); }
  void set_line(uint32_t interrupt, bool level) { interrupts_.at(interrupt).line = level; }
  // mip.MEIP
  bool pending() const;

  // A trap is taken: for the external interrupt, or something else.  And MRET.
  void enter(bool external_interrupt);
  void leave();

  static bool has(uint32_t csr) { return csr >= 0xBE0 && csr <= 0xBE5; }
  // One CSR instruction.  Returns what it reads.  `mie` can change too.
  uint32_t access(uint32_t csr, uint32_t operand, CsrOp op, bool writes, uint32_t& mie);

 private:
  struct Interrupt {
    uint8_t priority;  // 0 to 15
    bool enabled, forced, line;
    bool pending() const { return line || forced; }
  };

  // The most urgent interrupt that may interrupt what was interrupted before.
  std::optional<uint32_t> next() const;
  uint8_t level_above(std::optional<uint32_t> interrupt) const;
  uint32_t window(uint32_t csr, uint32_t index) const;
  void set_window(uint32_t csr, uint32_t index, uint32_t value);
  uint32_t context(uint32_t shown_enables) const;

  uint8_t priority_mask_;
  std::vector<Interrupt> interrupts_;
  // meicontext: the stack of the least priority that may interrupt.
  uint8_t preempt_ = 0, previous_preempt_ = 0, third_preempt_ = 0;
  bool idle_ = true;
  uint32_t current_ = 0;
  bool restores_ = false;  // MRET pops the stack
};

}  // namespace costar::target::riscv
