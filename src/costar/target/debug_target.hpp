#pragma once

#include "costar/target/system.hpp"

namespace costar::target {

// What a debugger drives: a system, and whatever makes its time pass.  This
// one runs the system alone; a machine in a scenario overrides run() to take
// the rest of its world along.
class DebugTarget {
 public:
  explicit DebugTarget(System& system) : system_(&system) {}
  virtual ~DebugTarget() = default;

  // The system now: another one after run() or a step back, if its machine was
  // reset or restored meanwhile.
  System& system() const { return *system_; }
  // Its time, which goes on while its machine is off.
  virtual Time now() const { return system_->now(); }

  // As System::run().
  virtual System::Stop run(Time horizon) { return system_->run(horizon); }
  // As System::next_event(), for everything that run() runs.
  virtual Time next_event() const { return system_->next_event(); }
  // The debugger wrote registers or memory.
  virtual void changed() {}
  // As Core's, for this system and those that replace it.
  virtual void set_breakpoint(uint32_t address, bool on) { system_->core().set_breakpoint(address, on); }
  virtual bool set_watchpoint(uint32_t address, uint32_t size, Core::Watch kind, bool on) {
    return system_->core().set_watchpoint(address, size, kind, on);
  }

  // ── Backwards, if it can (see history.hpp) ──────────────────────────
  virtual bool reversible() const { return false; }
  // To before the last instruction.  False: nothing came before.
  virtual bool step_back() { return false; }
  // To the last breakpoint or watchpoint before now(): Stop::Breakpoint; or
  // to where the past begins, if there is none: Stop::Horizon.
  virtual System::Stop run_back() { return System::Stop::Horizon; }

 protected:
  DebugTarget() = default;
  void attach(System& system) { system_ = &system; }

 private:
  System* system_ = nullptr;
};

}  // namespace costar::target
