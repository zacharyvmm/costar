#include "costar/cli_run.hpp"

#include <algorithm>
#include <cstdlib>
#include <future>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "costar/debug.hpp"
#include "costar/terminal.hpp"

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
  world.at(at, [&before_break, at] {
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

// In real time, until `end` or a signal.
void run_until_signal(World& world, Time end) {
  const StopSignals signals;
  world.run_realtime(end, StopSignals::raised);
}

// In real time, with standard input and output on the console's channel,
// until `end`, a signal, Ctrl-], standard output closing, or kConsoleLinger
// of quiet after standard input ends.
void run_console(World& world, Time end, const Console& console) {
  const StopSignals signals;
  const ConsoleSession session(console.name);
  auto owned = session.link();
  const StreamLink& link = *owned;
  world.bridge(console.endpoint, std::move(owned));
  uint64_t written = 0;
  Time quiet_since = 0;
  world.run_realtime(end, [&] {
    if (StopSignals::raised() || link.escaped() || link.closed()) return true;  // closed: nobody reads
    if (!link.ended() || link.written() != written) {
      written = link.written();
      quiet_since = world.now();
      return false;
    }
    return world.now() - quiet_since >= kConsoleLinger;
  });
}

Run results_of(World& world) {
  Run run{world.trace(), world.stalls(), world.stack_overruns(), world.failures(), {}, world.now()};
  for (uint32_t id = 0; id < world.machine_count(); ++id) {
    const FiberCpu* fibers = world.machine(id).fibers();
    if (fibers == nullptr) continue;
    for (ThreadStack& thread : fibers->stacks()) run.stacks.emplace_back(id, std::move(thread));
  }
  return run;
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
  if (settings.break_at) schedule_break(world, *settings.break_at, settings.before_break);
  build_world(scenario, world, plants);
  announce_bridges(scenario, world);
  if (settings.console) {
    run_console(world, end, *settings.console);
  } else if (realtime) {
    run_until_signal(world, end);
  } else {
    world.run_until(end);
  }
  world.check_stacks();
  return results_of(world);
}

Watchdog::Watchdog(std::optional<std::chrono::seconds> budget, std::function<void(const std::string&)> expire)
    : budget_(budget), expire_(std::move(expire)) {
  if (budget_) thread_ = std::thread([this] { watch(); });
}

Watchdog::~Watchdog() {
  {
    const std::lock_guard lock(mutex_);
    done_ = true;
  }
  wake_.notify_all();
  if (thread_.joinable()) thread_.join();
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
      auto said = std::make_shared<std::promise<void>>();
      std::future<void> done = said->get_future();
      std::thread([expire = expire_, name = scenario_, said] {
        expire(name);
        said->set_value();
      }).detach();
      done.wait_for(kGrace);
      std::_Exit(1);
    }
  }
}

}  // namespace costar::cli
