#include "costar/world_debug.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>

namespace costar {

using target::System;

namespace {

target::TargetCpu& target_cpu(World& world, uint32_t machine) {
  auto* cpu = dynamic_cast<target::TargetCpu*>(&world.machine(machine).cpu());
  if (cpu == nullptr) {
    throw std::invalid_argument("machine " + std::to_string(machine) + " runs no target binary: there is no CPU to debug");
  }
  return *cpu;
}

}  // namespace

WorldDebugTarget::WorldDebugTarget(World& world, uint32_t machine, Options options)
    : ReversibleTarget(Limits{}), world_(world), machine_(machine), cpu_(target_cpu(world, machine)),
      options_(std::move(options)), reversible_(world.can_save() && !options_.realtime), reached_(world.now()),
      shown_(world.trace().records().size()) {
  cpu_.watch(this);
  if (!reversible_) return;
  world_.remember_actions();
  begin();
}

WorldDebugTarget::~WorldDebugTarget() {
  cpu_.watch(nullptr);
  if (cpu_.system() != nullptr) cpu_.system()->keep_together(false);
}

// ── The machine's System ──────────────────────────────────────────────

void WorldDebugTarget::started(System& system) {
  attach(system);
  last_.reset();
  for (const uint32_t address : breakpoints_) system.set_breakpoint(address, true);
  for (const auto& [address, size, kind] : watchpoints_) system.set_watchpoint(address, size, kind, true);
}

void WorldDebugTarget::ended(std::unique_ptr<System> system) {
  cycles_before_ += system->cycles();
  last_ = std::move(system);
}

void WorldDebugTarget::set_breakpoint(uint32_t address, bool on) {
  if (on) breakpoints_.insert(address);
  if (!on) breakpoints_.erase(address);
  system().set_breakpoint(address, on);
}

bool WorldDebugTarget::set_watchpoint(uint32_t address, uint32_t size, target::Core::Watch kind, bool on) {
  if (!system().set_watchpoint(address, size, kind, on)) return false;
  if (on) watchpoints_.insert({address, size, kind});
  if (!on) watchpoints_.erase({address, size, kind});
  return true;
}

void WorldDebugTarget::changed() {
  world_.touched(machine_);
  if (reversible_) ReversibleTarget::changed();
}

// ── Running ───────────────────────────────────────────────────────────

Time WorldDebugTarget::now() const { return cpu_.system() != nullptr ? system().now() : reached_; }

uint64_t WorldDebugTarget::cycles() const {
  return cycles_before_ + (cpu_.system() != nullptr ? system().cycles() : 0);
}

Time WorldDebugTarget::next_event() const {
  // From the host, something can come at any time.
  constexpr Time kLook = milliseconds(1);
  const Time next = world_.next_event_time().value_or(options_.end);
  return options_.realtime ? std::min(next, time_add(now(), kLook)) : next;
}

System::Stop WorldDebugTarget::go(Time horizon, uint64_t pause) {
  if (options_.realtime) return run_realtime(horizon, pause);
  return reversible_ ? ReversibleTarget::go(horizon, pause) : advance(horizon, pause);
}

System::Stop WorldDebugTarget::advance(Time horizon, uint64_t pause) {
  const Time limit = std::min(horizon, time_add(options_.end, 1));
  const auto pause_system = [&](uint64_t cycle) {
    if (cpu_.system() != nullptr) system().pause_at(cycle);
  };
  pause_system(pause == System::kNoPause ? pause : pause - cycles_before_);
  reached_ = std::max(reached_, world_.run_led_by(machine_, limit));
  pause_system(System::kNoPause);
  if (reached_ < limit) {
    if (!cpu_.at_breakpoint()) return System::Stop::Stopped;
    return system().at_breakpoint() ? System::Stop::Breakpoint : System::Stop::Paused;
  }
  // The world has nothing more for a machine that sleeps, but its time passes too.
  if (limit != kNever) cpu_.advance_to(limit);
  const bool over = limit != horizon;
  return over || (cpu_.system() != nullptr && system().stopped()) ? System::Stop::Stopped : System::Stop::Horizon;
}

// Virtual time stood still before this, however long that took, and passes at
// the wall clock's pace from here.
System::Stop WorldDebugTarget::run_realtime(Time horizon, uint64_t pause) {
  using Clock = std::chrono::steady_clock;
  const Clock::time_point started = Clock::now();
  const Time from = reached_;
  for (;;) {
    if (options_.stop && options_.stop()) return System::Stop::Stopped;
    world_.poll_host();
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - started);
    const Time due = time_add(from, static_cast<Time>(elapsed.count()));
    const System::Stop stop = advance(std::min(horizon, std::max(due, reached_ + 1)), pause);
    if (stop != System::Stop::Horizon || now() >= horizon) return stop;
    if (due < horizon) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

// ── The past ──────────────────────────────────────────────────────────

std::vector<uint8_t> WorldDebugTarget::save() {
  World::Saved parts = world_.save();
  uint64_t records = world_.trace().records().size(), count = parts.size();
  target::StateIo io;
  io(reached_, cycles_before_, records, count);
  for (std::vector<uint8_t>& part : parts) io(part);
  return io.take();
}

void WorldDebugTarget::restore(std::span<const uint8_t> saved) {
  Time reached = 0;
  uint64_t cycles_before = 0, records = 0, count = 0;
  target::StateIo io(saved);
  io(reached, cycles_before, records, count);
  World::Saved parts(count);
  for (std::vector<uint8_t>& part : parts) io(part);
  world_.rewind(parts, records);  // which ends the machine's system, and starts another
  reached_ = reached;
  cycles_before_ = cycles_before;
}

void WorldDebugTarget::forget_future() { shown_ = world_.trace().records().size(); }

Trace::Sink WorldDebugTarget::once(Trace::Sink sink) {
  return [this, sink = std::move(sink)](const TraceRecord& record) {
    const size_t made = world_.trace().records().size();
    if (made <= shown_) return;
    shown_ = made;
    if (sink) sink(record);
  };
}

}  // namespace costar
