#pragma once

#include <cstdint>

#include "costar/time.hpp"

namespace costar::target::riscv {

// How the parts of a RISC-V chip reach each other.  Every interrupt goes
// through Chip::set_irq.  Lines below kHartLines are the board's interrupt
// sources: the hart hands them to the board's interrupt controller.  Line
// kHartLines + n is bit n of the hart's mip: what the CLINT and the interrupt
// controller drive.
inline constexpr unsigned kHartLines = 1024;

inline constexpr unsigned kSoftwareInterrupt = 3, kTimerInterrupt = 7, kExternalInterrupt = 11;
// Interrupt n of a hart without an interrupt controller is bit 16 + n.
inline constexpr unsigned kFirstLocalInterrupt = 16;
// Line kHartLines + kClicChanged: the CLIC may have chosen another interrupt.
inline constexpr unsigned kClicChanged = 32;

// A peripheral that takes the board's interrupt sources (PLIC, CLIC).
class InterruptController {
 public:
  virtual void set_source(unsigned source, bool level) = 0;

 protected:
  ~InterruptController() = default;
};

// The peripheral with mtime, for the time CSR.
class Timer {
 public:
  virtual uint64_t time() const = 0;
  virtual Time next_tick() const = 0;  // when time() changes

 protected:
  ~Timer() = default;
};

}  // namespace costar::target::riscv
