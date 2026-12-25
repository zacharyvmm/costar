#include "costar/session.hpp"

#include <algorithm>
#include <exception>
#include <memory>
#include <stdexcept>
#include <tuple>

#include "costar/debug.hpp"
#include "costar/world.hpp"

namespace costar {

namespace {

// How far a running session simulates before it looks at its commands.
constexpr Time kSlice = milliseconds(1);

const char* cpu_state_name(const Machine& machine) {
  switch (machine.cpu().state()) {
    case Cpu::State::Awake: return "awake";
    case Cpu::State::Halted: return "halted";
    case Cpu::State::Busy: return "busy";
    case Cpu::State::Exited: return machine.powered() && machine.has_image() ? "stopped" : "off";
  }
  return "?";
}

// Fail early, on the caller's request, rather than inside the simulation.
void check_input(World& world, const Input& input) {
  if (input.target.machine >= world.machine_count()) throw std::invalid_argument("no such machine");
  Devices& devices = world.machine(input.target.machine).devices();
  const std::string& device = input.target.device;
  switch (input.kind) {
    case Input::Kind::Deliver:
    case Input::Kind::Send: devices.get<Channel>(device); break;
    case Input::Kind::SetRegister: devices.get<Registers>(device); break;
    case Input::Kind::WriteMemory:
      if (input.offset + input.data.size() > devices.get<Memory>(device).bytes.size()) {
        throw std::invalid_argument("write past the end of memory device " + device);
      }
      break;
    case Input::Kind::Power: break;
  }
}

// Run every event up to `until`, as World::run_events_until() does.  With
// `stop_on`, take one step at a time and stop after a step that records a
// match.  `checked` is how many trace records have been checked already:
// records made since, outside any step (by World::poll_host(), say), stop
// it before it takes a step.  Returns true if it stopped at a match.
bool run_events_until(World& world, Time until, const std::optional<TraceMatch>& stop_on, size_t& checked) {
  if (!stop_on) {
    world.run_events_until(until);
    return false;
  }
  const auto matched = [&] {
    const auto& records = world.trace().records();
    while (checked < records.size()) {
      if (stop_on->matches(records[checked++])) return true;
    }
    return false;
  };
  if (matched()) return true;
  while (const std::optional<Time> next = world.next_event_time()) {
    if (*next > until) break;
    world.run_steps(world.steps() + 1);
    if (matched()) return true;
  }
  return false;
}

}  // namespace

bool TraceMatch::matches(const TraceRecord& record) const {
  return (!machine || *machine == record.machine) && (!label || *label == record.label) &&
         (!value || *value == record.value);
}

// Everything below is owned by the session's thread.
// An input, and the point in the run it was submitted at: the number of
// world steps taken by then.  Time alone is not enough: steps at one instant
// can come before and after a submission.
struct Session::RecordedInput {
  Input input;
  uint64_t submitted_after_steps;
};

struct Session::State {
  std::unique_ptr<World> world;
  std::optional<DebugEntry> listed;  // the world, for debuggers (debuggable_); after it: unlisted first
  std::vector<RecordedInput> inputs;  // in submission order
  bool running = false;
  Time target = 0;
  std::optional<TraceMatch> stop_on;
  size_t stop_checked = 0;  // trace records checked against stop_on, from the run's start
  std::vector<std::promise<SessionStatus>> waiters;  // stopped() callers, until the run stops
  // Real time: virtual time `virtual_start` corresponds to `wall_start`.
  bool realtime = false;
  std::chrono::steady_clock::time_point wall_start;
  Time virtual_start = 0;
  std::string error;  // set if the simulation failed
};

Session::Session(Scenario scenario, PlantFactories plants, bool debuggable)
    : scenario_(std::move(scenario)), plants_(std::move(plants)), debuggable_(debuggable) {
  std::promise<void> built;
  std::future<void> ready = built.get_future();
  thread_ = std::thread(&Session::loop, this, std::move(built));
  try {
    ready.get();
  } catch (...) {
    thread_.join();
    throw;
  }
}

Session::~Session() { close(); }

void Session::close() {
  {
    std::lock_guard lock(mutex_);
    closing_ = true;
  }
  commands_ready_.notify_all();
  trace_grew_.notify_all();
  std::lock_guard join_lock(join_mutex_);
  if (thread_.joinable()) thread_.join();
}

// ── Commands ──────────────────────────────────────────────────────────

template <class F>
auto Session::call(F f) -> decltype(f(std::declval<State&>())) {
  using Result = decltype(f(std::declval<State&>()));
  std::packaged_task<Result(State&)> task(std::move(f));
  std::future<Result> result = task.get_future();
  {
    std::lock_guard lock(mutex_);
    if (closing_) throw std::runtime_error("session is closing");
    commands_.push_back([&task](State& state) { task(state); });
  }
  commands_ready_.notify_one();
  return result.get();
}

SessionStatus Session::run(Time until, bool realtime, std::optional<TraceMatch> stop_on) {
  return call([&](State& s) {
    s.running = until > s.world->now() && s.error.empty();
    s.target = until;
    s.stop_on = std::move(stop_on);
    s.stop_checked = s.world->trace().records().size();
    s.realtime = realtime;
    s.wall_start = std::chrono::steady_clock::now();
    s.virtual_start = s.world->now();
    return status_of(s);
  });
}

std::future<SessionStatus> Session::stopped() {
  return call([&](State& s) {
    std::promise<SessionStatus> promise;
    std::future<SessionStatus> result = promise.get_future();
    if (s.running) {
      s.waiters.push_back(std::move(promise));
    } else {
      promise.set_value(status_of(s));
    }
    return result;
  });
}

SessionStatus Session::pause() {
  return call([&](State& s) {
    s.running = false;
    return status_of(s);
  });
}

SessionStatus Session::input(Input input) {
  return call([&](State& s) {
    check_input(*s.world, input);
    input.at = std::max(input.at, s.world->now());
    s.inputs.push_back({input, s.world->steps()});
    schedule_input(*s.world, input);
    return status_of(s);
  });
}

SessionStatus Session::seek(Time time) {
  return call([&](State& s) {
    if (!scenario_.bridges.empty()) {
      throw std::invalid_argument("a session with host bridges cannot seek: host traffic is not recorded");
    }
    std::vector<RecordedInput> inputs = s.inputs;
    std::erase_if(inputs, [time](const RecordedInput& r) { return r.input.at > time; });
    replay(s, std::move(inputs), time);
    return status_of(s);
  });
}

std::unique_ptr<Session> Session::clone() {
  if (!scenario_.bridges.empty()) {
    throw std::invalid_argument("a session with host bridges cannot be cloned: host traffic is not recorded");
  }
  auto [inputs, now, steps] =
      call([](State& s) { return std::tuple{s.inputs, s.world->now(), s.world->steps()}; });
  auto copy = std::make_unique<Session>(scenario_, plants_, debuggable_);
  copy->call([&](State& s) { copy->replay(s, std::move(inputs), now, steps); });
  return copy;
}

void Session::replay(State& s, std::vector<RecordedInput> inputs, Time time, std::optional<uint64_t> steps) {
  // Build the replacement fully before touching the session's state, so a
  // failure leaves the world and its history as they were.
  auto world = std::make_unique<World>();
  build_world(scenario_, *world, plants_);
  for (const RecordedInput& r : inputs) {
    world->run_steps(r.submitted_after_steps);
    schedule_input(*world, r.input);
  }
  if (steps) {
    world->run_steps(*steps);
    world->idle_until(time);
  } else {
    world->run_until(time);
  }
  s.listed.reset();
  s.world = std::move(world);
  if (debuggable_) s.listed.emplace(s.world.get());
  s.inputs = std::move(inputs);
  s.running = false;
  s.error.clear();
  {
    std::lock_guard lock(mutex_);
    const auto& records = s.world->trace().records();
    published_.assign(records.begin(), records.end());  // the caller may read it as soon as this returns
    ++rewinds_;
  }
}

SessionStatus Session::status() {
  return call([&](State& s) { return status_of(s); });
}

Snapshot Session::inspect() {
  return call([&](State& s) {
    Snapshot snapshot{.now = s.world->now(), .machines = {}};
    for (uint32_t id = 0; id < s.world->machine_count(); ++id) {
      Machine& machine = s.world->machine(id);
      MachineSnapshot m{.id = id,
                        .name = scenario_.machines.at(id).name,
                        .cpu_state = cpu_state_name(machine),
                        .devices = {}};
      Devices& devices = machine.devices();
      for (int handle = 0; handle < static_cast<int>(devices.size()); ++handle) {
        const Device& device = *devices.at(handle);
        DeviceSnapshot d{.name = device.name,
                         .kind = std::holds_alternative<Channel>(device.state)     ? DeviceKind::Channel
                                 : std::holds_alternative<Registers>(device.state) ? DeviceKind::Registers
                                                                                   : DeviceKind::Memory,
                         .irq = device.irq == kNoIrq ? -1 : static_cast<int>(device.irq)};
        if (const auto* channel = std::get_if<Channel>(&device.state)) d.queued_frames = channel->received.size();
        if (const auto* registers = std::get_if<Registers>(&device.state)) d.registers = registers->values;
        if (const auto* memory = std::get_if<Memory>(&device.state)) d.memory = memory->bytes;
        m.devices.push_back(std::move(d));
      }
      m.threads = machine.cpu().stacks();
      snapshot.machines.push_back(std::move(m));
    }
    return snapshot;
  });
}

std::optional<std::vector<TraceRecord>> Session::wait_trace(TraceCursor& cursor, std::chrono::milliseconds timeout) {
  std::unique_lock lock(mutex_);
  if (!cursor.rewinds) cursor.rewinds = rewinds_;
  trace_grew_.wait_for(lock, timeout, [&] {
    return closing_ || rewinds_ != *cursor.rewinds || published_.size() > cursor.next;
  });
  if (closing_ || rewinds_ != *cursor.rewinds) return std::nullopt;
  std::vector<TraceRecord> records(published_.begin() + std::min(cursor.next, published_.size()), published_.end());
  cursor.next = std::max(cursor.next, published_.size());
  return records;
}

// ── The session's thread ──────────────────────────────────────────────

void Session::loop(std::promise<void> built) {
  State state;
  try {
    state.world = std::make_unique<World>();
    build_world(scenario_, *state.world, plants_);
    if (debuggable_) state.listed.emplace(state.world.get());
  } catch (...) {
    built.set_exception(std::current_exception());
    return;
  }
  built.set_value();

  std::chrono::nanoseconds wait{0};  // a real-time session waiting for the wall clock
  for (;;) {
    std::vector<Command> commands;
    bool closing;
    {
      std::unique_lock lock(mutex_);
      const auto ready = [&] {
        return closing_ || !commands_.empty() || (state.running && wait == std::chrono::nanoseconds::zero());
      };
      if (wait > std::chrono::nanoseconds::zero()) {
        // Once, and in whole milliseconds: Windows returns at once from a
        // shorter wait.  run_slice() looks at the clock again.
        if (!ready()) commands_ready_.wait_for(lock, std::chrono::ceil<std::chrono::milliseconds>(wait));
      } else {
        commands_ready_.wait(lock, ready);
      }
      commands.swap(commands_);
      closing = closing_;
    }
    for (Command& command : commands) {
      command(state);  // answers callers even when closing
      // A run can stop and start again in one batch (pause, then run):
      // stopped() callers see it stop.
      answer_waiters(state);
    }
    if (closing) {
      for (std::promise<SessionStatus>& waiter : state.waiters) {
        waiter.set_exception(std::make_exception_ptr(std::runtime_error("session is closing")));
      }
      return;
    }

    wait = std::chrono::nanoseconds::zero();
    if (state.running) {
      try {
        wait = run_slice(state);
      } catch (const std::exception& error) {
        state.error = error.what();
        state.running = false;
      }
    }
    publish(state);
    answer_waiters(state);
  }
}

void Session::answer_waiters(State& state) {
  if (state.running || state.waiters.empty()) return;
  publish(state);  // stopped() promises the trace by then
  for (std::promise<SessionStatus>& waiter : state.waiters) waiter.set_value(status_of(state));
  state.waiters.clear();
}

// Advance a running session by one slice.  A real-time slice is due once
// the wall clock reaches its end; until then this returns how long to wait.
std::chrono::nanoseconds Session::run_slice(State& state) {
  World& world = *state.world;
  const Time end = std::min(state.target, time_add(world.now(), kSlice));
  if (state.realtime) {
    const auto due = state.wall_start + std::chrono::nanoseconds(end - state.virtual_start);
    const auto now = std::chrono::steady_clock::now();
    if (now < due) return due - now;
    world.poll_host();
  } else if (world.quiescent()) {
    // Nothing will ever happen again: jump to the target, or stop.
    if (state.target != kNever) world.run_until(state.target);
    state.running = false;
    return std::chrono::nanoseconds::zero();
  } else if (state.target == kNever) {
    // Unbounded: leave time at the last event, as an uninterrupted
    // World::run() would, instead of at a slice boundary.
    const Time until = std::max(*world.next_event_time(), time_add(world.now(), kSlice));
    if (run_events_until(world, until, state.stop_on, state.stop_checked)) state.running = false;
    return std::chrono::nanoseconds::zero();
  }
  if (run_events_until(world, end, state.stop_on, state.stop_checked)) {
    state.running = false;  // at the matching record's instant
    return std::chrono::nanoseconds::zero();
  }
  world.run_until(end);
  state.running = world.now() < state.target;
  return std::chrono::nanoseconds::zero();
}

void Session::publish(const State& state) {
  const auto& records = state.world->trace().records();
  {
    std::lock_guard lock(mutex_);
    if (records.size() == published_.size()) return;
    published_.insert(published_.end(), records.begin() + published_.size(), records.end());
  }
  trace_grew_.notify_all();
}

SessionStatus Session::status_of(const State& state) const {
  return {.now = state.world->now(),
          .running = state.running,
          .realtime = state.realtime,
          .run_until = state.target,
          .trace_length = state.world->trace().records().size(),
          .error = state.error};
}

}  // namespace costar
