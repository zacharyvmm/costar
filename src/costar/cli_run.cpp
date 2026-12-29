#include "costar/cli_run.hpp"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>

#include "costar/debug.hpp"
#include "costar/target/gdb.hpp"
#include "costar/terminal.hpp"
#include "costar/world_debug.hpp"

namespace costar::cli {

namespace {

// Ctrl-]: ends a console run typed on a terminal (as in telnet).
constexpr uint8_t kConsoleEscape = 0x1d;
// After standard input ends, a console run goes on until the firmware has
// been quiet this long, so the answer to the last command gets out.
constexpr Time kConsoleLinger = milliseconds(1000);

// Standard input and output attached to a channel, for the length of a run.
class ConsoleSession {
 public:
  explicit ConsoleSession(const std::string& name) {
    if (input_.terminal()) std::cerr << "costar: " << name << " is on this terminal; Ctrl-] ends the run\n";
  }

  std::unique_ptr<StreamLink> link() const {
    constexpr int kStandardInput = 0, kStandardOutput = 1;
    return std::make_unique<StreamLink>(kStandardInput, kStandardOutput,
                                        input_.terminal() ? std::optional(kConsoleEscape) : std::nullopt,
                                        StopSignals::raised);
  }

 private:
  RawInput input_;
};

// The settings' sink, then a debugger break at each record --break-on matches.
Trace::Sink sink_with_breaks(World& world, const RunSettings& settings) {
  if (settings.break_on.empty()) return settings.sink;
  return [&world, &settings](const TraceRecord& r) {
    if (settings.sink) settings.sink(r);
    if (std::ranges::none_of(settings.break_on, [&](const TraceMatch& m) { return m.matches(r); })) return;
    if (settings.before_break) settings.before_break();
    const std::string why = "on " + format(r);
    FiberCpu* fibers = world.machine(r.machine).fibers();
    if (fibers == nullptr || !fibers->break_in_call(why)) debug_break(why);
  };
}

// Scheduled before the world is built, the break is the first of the events
// at its instant, which run in the order they were scheduled, and so comes
// before the CPUs, which come after events in a step.
void schedule_break(World& world, Time at, const std::function<void()>& before_break) {
  world.break_at(at, [&before_break, at] {
    if (before_break) before_break();
    debug_break("at " + std::to_string(at) + " ns");
  });
}

// Say where the host can reach bridges that listen.
void announce_bridges(const Scenario& scenario, const World& world) {
  for (const auto& [endpoint, address] : world.bridge_addresses()) {
    if (!address.empty()) {
      std::cerr << "costar: " << scenario.machines.at(endpoint.machine).name << '.' << endpoint.device
                << " is bridged at " << address << '\n';
    }
  }
}

// Let GDB run the world, until it leaves.  False: it ended the run.
bool debug(World& world, const RunSettings& settings, WorldDebugTarget::Options options) {
  if (!settings.gdb) return true;
  target::GdbServer server(settings.gdb->port);
  WorldDebugTarget target(world, settings.gdb->machine, std::move(options));
  world.on_record(target.once(sink_with_breaks(world, settings)));
  settings.gdb->waiting(server.port());
  const target::GdbSession::End end = server.serve(target);
  world.on_record(sink_with_breaks(world, settings));
  return end != target::GdbSession::End::Killed;
}

// In real time, until `end` or a signal.  False: GDB ended it.
bool run_until_signal(World& world, Time end, const RunSettings& settings) {
  const StopSignals signals;
  if (!debug(world, settings, {.end = end, .realtime = true, .stop = StopSignals::raised})) return false;
  world.run_realtime(end, StopSignals::raised);
  return true;
}

// In real time, with standard input and output on the console's channel,
// until `end`, a signal, Ctrl-], standard output closing, or kConsoleLinger
// of quiet after standard input ends.  False: GDB ended it.
bool run_console(World& world, Time end, const RunSettings& settings) {
  const Console& console = *settings.console;
  const StopSignals signals;
  const ConsoleSession session(console.name);
  auto owned = session.link();
  const StreamLink& link = *owned;
  world.bridge(console.endpoint, std::move(owned));
  const auto left = [&link] { return StopSignals::raised() || link.escaped() || link.closed(); };  // closed: nobody reads
  if (!debug(world, settings, {.end = end, .realtime = true, .stop = left})) return false;
  uint64_t written = 0;
  Time quiet_since = 0;
  world.run_realtime(end, [&] {
    if (left()) return true;
    if (!link.ended() || link.written() != written) {
      written = link.written();
      quiet_since = world.now();
      return false;
    }
    return world.now() - quiet_since >= kConsoleLinger;
  });
  return true;
}

Run results_of(World& world) {
  Run run{.trace = world.trace(), .stalls = world.stalls(), .overruns = world.stack_overruns(),
          .cpu_failures = world.failures(), .end = world.now()};
  for (uint32_t id = 0; id < world.machine_count(); ++id) {
    const FiberCpu* fibers = world.machine(id).fibers();
    if (fibers == nullptr) continue;
    for (ThreadStack& thread : fibers->stacks()) run.stacks.emplace_back(id, std::move(thread));
  }
  return run;
}

void add_log(World& world, const LogOption& log) {
  std::map<uint32_t, target::Hook> hooks;
  for (const LogOption::Pattern& pattern : log.patterns) {
    target::Hook alone = log.kind;
    alone.what = {pattern.text};
    std::string why;
    bool matches = false;
    for (const uint32_t machine : log.machines) {
      if (pattern.machine && machine != *pattern.machine) continue;
      try {
        world.machine(machine).target_cpu().check_hook(alone);
      } catch (const std::invalid_argument& problem) {
        why = problem.what();
        continue;
      }
      hooks.try_emplace(machine, log.kind).first->second.what.push_back(pattern.text);
      matches = true;
    }
    if (!matches) throw std::runtime_error(std::string(log.option) + ": " + why);
  }
  for (const auto& [machine, hook] : hooks) world.machine(machine).target_cpu().add_first_hook(hook);
}

}  // namespace

Run run_scenario(const Scenario& scenario, const PlantFactories& plants, const RunSettings& settings) {
  const Time end = settings.until.value_or(scenario.duration.value_or(kNever));
  const bool realtime = settings.realtime || !scenario.bridges.empty() || settings.console;
  if (end == kNever && !scenario.plants.empty() && !realtime) {
    throw std::runtime_error(scenario.name + ": a scenario with a plant needs a duration");
  }
  World world;
  const DebugEntry listed(&world);
  world.on_record(sink_with_breaks(world, settings));
  const bool from_state = settings.from_state != nullptr;
  if (settings.break_at && !from_state) schedule_break(world, *settings.break_at, settings.before_break);
  build_world(scenario, world, plants);
  if (from_state) {
    go_to_state(world, scenario, *settings.from_state);
    if (settings.break_at) schedule_break(world, std::max(*settings.break_at, world.now()), settings.before_break);
  }
  for (const LogOption& log : settings.logs) add_log(world, log);
  if (settings.host_sink) world.record_host(settings.host_sink);
  FirmwareObservers observers(scenario, world, settings.observe);
  announce_bridges(scenario, world);
  bool whole = true;  // the run was, not killed
  if (settings.console) {
    whole = run_console(world, end, settings);
  } else if (realtime) {
    whole = run_until_signal(world, end, settings);
  } else {
    whole = debug(world, settings, {.end = end});
    if (whole) world.run_until(end);
  }
  world.check_stacks();
  Run run = results_of(world);
  run.killed = !whole;
  run.coverage = observers.finish();
  if (settings.at_end) settings.at_end(world, run);
  return run;
}

Watchdog::Watchdog(std::optional<std::chrono::seconds> budget, std::function<void(const std::string&)> expire)
    : budget_(budget), expire_(std::move(expire)) {
  if (!budget_) return;
  reporter_ = std::thread([this] { report(); });
  try {
    watcher_ = std::thread([this] { watch(); });
  } catch (...) {
    stop();
    throw;
  }
}

Watchdog::~Watchdog() { stop(); }

void Watchdog::stop() {
  {
    const std::lock_guard lock(mutex_);
    done_ = true;
  }
  wake_.notify_all();
  for (std::thread* thread : {&watcher_, &reporter_}) {
    if (thread->joinable()) thread->join();
  }
}

void Watchdog::start(const std::string& scenario) {
  if (!budget_) return;
  {
    const std::lock_guard lock(mutex_);
    scenario_ = scenario;
    deadline_ = Clock::now() + *budget_;
  }
  wake_.notify_all();
}

void Watchdog::watch() {
  std::unique_lock lock(mutex_);
  while (!done_) {
    const Clock::time_point deadline = deadline_;
    if (wake_.wait_until(lock, deadline) == std::cv_status::timeout && deadline == deadline_ && !done_) {
      expired_ = true;
      wake_.notify_all();
      wake_.wait_for(lock, kGrace, [this] { return reported_; });
      std::_Exit(1);
    }
  }
}

void Watchdog::report() {
  std::unique_lock lock(mutex_);
  wake_.wait(lock, [this] { return expired_ || done_; });
  if (!expired_) return;
  lock.unlock();
  expire_(scenario_);  // it no longer changes: watch() ends the process
  lock.lock();
  reported_ = true;
  wake_.notify_all();
}

}  // namespace costar::cli
