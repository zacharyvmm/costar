#pragma once

#include "costar/target/system.hpp"

namespace costar::target {

// What a debugger drives: a system, and whatever makes its time pass.  This
// one runs the system alone; a machine in a scenario overrides go() to take
// the rest of its world along.
class DebugTarget {
 public:
  explicit DebugTarget(System& system) { attach(system); }
  virtual ~DebugTarget() = default;

  // The system now: another one after run() or a step back, if its machine was
  // reset or restored meanwhile.
  System& system() const { return *system_; }
  // Its time, which goes on while its machine is off.
  virtual Time now() const { return system_->now(); }
  // The system's, and those of the systems before it.
  virtual uint64_t cycles() const { return system_->cycles(); }

  // As System::run().
  System::Stop run(Time horizon) { return go(horizon, System::kNoPause); }
  // One cycle: an instruction, if the core is awake.  It may stop before that,
  // as run() does.
  System::Stop step() { return go(time_add(now(), 1), cycles() + 1); }
  // As System::next_event(), for everything that run() runs.
  virtual Time next_event() const { return system_->next_event(); }
  // The debugger wrote registers or memory.
  virtual void changed() {}
  // As Core's, for this system and those that replace it.
  virtual void set_breakpoint(uint32_t address, bool on) { system_->set_breakpoint(address, on); }
  virtual bool set_watchpoint(uint32_t address, uint32_t size, Core::Watch kind, bool on) {
    return system_->set_watchpoint(address, size, kind, on);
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
  // Until `horizon`, or until cycles() is `pause`: Stop::Paused.
  virtual System::Stop go(Time horizon, uint64_t pause) {
    system_->pause_at(pause);
    const System::Stop stop = system_->run(horizon);
    system_->pause_at(System::kNoPause);
    return stop;
  }
  void attach(System& system) {
    system_ = &system;
    system.keep_together(true);
  }

 private:
  System* system_ = nullptr;
};

}  // namespace costar::target
