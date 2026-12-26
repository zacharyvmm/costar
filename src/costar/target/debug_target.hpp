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

  System& system() const { return *system_; }

  // As System::run().
  virtual System::Stop run(Time horizon) { return system_->run(horizon); }
  // As System::next_event(), for everything that run() runs.
  virtual Time next_event() const { return system_->next_event(); }
  // The debugger wrote registers or memory.
  virtual void changed() {}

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
