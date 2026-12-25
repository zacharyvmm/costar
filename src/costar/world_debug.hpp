#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <tuple>
#include <vector>

#include "costar/target/history.hpp"
#include "costar/target/target_cpu.hpp"
#include "costar/time.hpp"
#include "costar/trace.hpp"
#include "costar/world.hpp"

namespace costar {

// One machine of a world, for a debugger (target/gdb.hpp).  The whole world
// runs with it and stops with it: when the machine stops at a breakpoint or
// after one instruction, no other has gone further than that time, and virtual
// time stands still until the debugger goes on.  Stopping changes nothing in the
// run.
//
// It can go backwards if the world can be saved (World::can_save()): nothing in
// it is an image built for the host, and nothing is bridged to it.
//
// The machine's System is replaced when it is reset or its power is cycled; the
// debugger's breakpoints move on to the next one.  While it is off, the debugger
// sees the last one as it was.
class WorldDebugTarget final : public target::ReversibleTarget, private target::SystemWatcher {
 public:
  struct Options {
    Time end = kNever;  // of the run: the machine's program ends there too
    // Keep pace with the wall clock while running, and serve host bridges.
    bool realtime = false;
    // Asked every millisecond in real time: whether the run is over.
    std::function<bool()> stop = {};
  };
  // `machine` runs a target binary.  Throws if it doesn't.
  WorldDebugTarget(World& world, uint32_t machine, Options options);
  WorldDebugTarget(World& world, uint32_t machine) : WorldDebugTarget(world, machine, Options{}) {}
  ~WorldDebugTarget();
  WorldDebugTarget(const WorldDebugTarget&) = delete;
  WorldDebugTarget& operator=(const WorldDebugTarget&) = delete;

  // `sink`, for World::on_record(): it gets each record once, though the
  // debugger goes through the past again.
  Trace::Sink once(Trace::Sink sink);

  // ── DebugTarget ─────────────────────────────────────────────────────
  Time now() const override;
  uint64_t cycles() const override;
  Time next_event() const override;
  void changed() override;
  bool reversible() const override { return reversible_; }
  void set_breakpoint(uint32_t address, bool on) override;
  bool set_watchpoint(uint32_t address, uint32_t size, target::Core::Watch kind, bool on) override;

 private:
  void started(target::System& system) override;
  void ended(std::unique_ptr<target::System> system) override;

  std::vector<uint8_t> save() override;
  void restore(std::span<const uint8_t> saved) override;
  target::System::Stop go(Time horizon, uint64_t pause) override;
  target::System::Stop advance(Time horizon, uint64_t pause) override;
  void forget_future() override;
  bool executes() const override { return cpu_.system() != nullptr && ReversibleTarget::executes(); }

  target::System::Stop run_realtime(Time horizon, uint64_t pause);

  World& world_;
  const uint32_t machine_;
  target::TargetCpu& cpu_;
  const Options options_;
  bool reversible_ = false;
  Time reached_ = 0;  // everything before this has happened
  uint64_t cycles_before_ = 0;  // of the systems that the machine had before this one
  std::unique_ptr<target::System> last_;  // the machine's, while it is off
  std::set<uint32_t> breakpoints_;
  std::set<std::tuple<uint32_t, uint32_t, target::Core::Watch>> watchpoints_;
  size_t shown_ = 0;  // trace records that the sink of once() got
};

}  // namespace costar
