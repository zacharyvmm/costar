#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "costar/target/bus.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/state_io.hpp"

namespace costar::target {

// A processor core that runs target instructions, with the parts that belong
// to it: interrupt controller, system timer, memory protection.
//
// Time is counted in cycles, one per instruction, so it is an exact function
// of what was executed.  It must not depend on how: an interpreter and
// translated code stop at the same instruction, with the same state.
class Core {
 public:
  virtual ~Core() = default;

  // Power-on or chip reset.  Reads the reset vector, if the core has one,
  // from memory; else starts at `entry` (the ELF's).
  virtual void reset(uint32_t entry) = 0;

  // Execute until cycles() has grown by `budget`, or return early because the
  // core went to sleep, request_stop() was called, or a breakpoint is next.
  virtual void run(uint64_t budget) = 0;
  // Return from run() after the current instruction: the chip calls this when
  // an access changed what should happen next.  Outside run() it does nothing.
  virtual void request_stop() = 0;
  // Cycles since reset.  Inside a bus access: those before this instruction.
  virtual uint64_t cycles() const = 0;

  // Asleep (waiting for an interrupt or event): cycles until the core's own
  // timer wakes it, UINT64_MAX if nothing of its own will.  Awake: 0.
  virtual uint64_t idle_cycles() const = 0;
  // Let `count` <= idle_cycles() cycles pass asleep, its timers running.
  virtual void skip(uint64_t count) = 0;

  // An external interrupt line changed; also callable from inside a bus
  // access, where it takes effect before the next instruction.
  virtual void set_irq(unsigned line, bool level) = 0;

  // ── Debugging ───────────────────────────────────────────────────────
  struct Register {
    std::string name;  // as GDB names it for this architecture
    unsigned bits;
  };
  // In GDB's order for this architecture.
  virtual const std::vector<Register>& registers() const = 0;
  virtual uint64_t read_register(size_t index) const = 0;
  virtual void write_register(size_t index, uint64_t value) = 0;
  virtual uint32_t pc() const = 0;
  // run() returns before the instruction at `address`, with at_breakpoint()
  // true.  The next run() executes that instruction and goes on.
  virtual void set_breakpoint(uint32_t address, bool on) = 0;
  virtual bool at_breakpoint() const = 0;

  virtual void state(StateIo& io) = 0;
};

}  // namespace costar::target
