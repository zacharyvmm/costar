#include "costar/session.hpp"

#include <algorithm>
#include <cstring>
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

// Keyframes are this far apart at first.  Beyond this many, every other one
// goes, and they are twice as far apart from then on.
constexpr Time kKeyframeSpacing = milliseconds(10);
constexpr size_t kMaxKeyframes = 64;

const char* cpu_state_name(const Machine& machine) {
  switch (machine.cpu().state()) {
    case Cpu::State::Awake: return "awake";
    case Cpu::State::Halted: return "halted";
    case Cpu::State::Busy: return "busy";
    case Cpu::State::Exited: return machine.powered() && machine.has_firmware() ? "stopped" : "off";
  }
  return "?";
}

void check_machine(World& world, uint32_t machine) {
  if (machine >= world.machine_count()) throw std::invalid_argument("no such machine");
}

// Fail early, on the caller's request, rather than inside the simulation.
void check_input(World& world, const Input& input) {
  check_machine(world, input.target.machine);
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
    case Input::Kind::WriteVariable: {
      Machine& machine = world.machine(input.target.machine);
      if (machine.powered()) machine.check_variable(input.symbol, input.offset, input.data.size());
      break;
    }
  }
}

// Run every event up to `until`, as World::run_events_until() does.  With
// `stop_on`, take one step at a time and stop after a step that records a
// match.  `checked` is how many trace records have been checked already:
// records made since, outside any step (by World::poll_host(), say), stop
// it before it takes a step.  A world with machines that run ahead goes a
// quantum at a time instead.  Returns true if it stopped at a match.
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
    if (world.runs_ahead()) {
      world.run_until(std::min(until, world.quantum_end(*next)));
      if (matched()) return true;
      continue;
    }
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
// An input, and the point in the run it was submitted at.  Time alone is not
// enough: steps at one instant can come before and after a submission.
struct Session::RecordedInput {
  Input input;
  Position submitted_at;
  // A seek went back to before it took effect.  It keeps its place, because
  // keyframes know inputs by their number.
  bool dropped = false;
};

// The world at one point of the run.  Memories are most of it, and mostly the
// same from one to the next: they share the pieces that are.
struct Session::Keyframe {
  static constexpr size_t kPiece = 4096;
  using Piece = std::shared_ptr<const std::vector<uint8_t>>;

  Position position;
  size_t inputs;        // submitted by then
  size_t trace_length;  // recorded by then
  std::vector<std::vector<Piece>> parts;

  Keyframe(World& world, size_t inputs, const Keyframe* previous)
      : position(world.position()), inputs(inputs), trace_length(world.trace().records().size()) {
    const World::Saved saved = world.save();
    for (size_t p = 0; p < saved.size(); ++p) {
      const std::vector<Piece>* old = previous == nullptr ? nullptr : &previous->parts[p];
      std::vector<Piece>& pieces = parts.emplace_back();
      for (size_t at = 0; at < saved[p].size(); at += kPiece) {
        const uint8_t* bytes = saved[p].data() + at;
        const size_t size = std::min(kPiece, saved[p].size() - at);
        const Piece before = old != nullptr && pieces.size() < old->size() ? (*old)[pieces.size()] : nullptr;
        const bool same = before != nullptr && before->size() == size && std::memcmp(before->data(), bytes, size) == 0;
        pieces.push_back(same ? before : std::make_shared<const std::vector<uint8_t>>(bytes, bytes + size));
      }
    }
  }

  World::Saved saved() const {
    World::Saved out;
    for (const std::vector<Piece>& pieces : parts) {
      std::vector<uint8_t>& part = out.emplace_back();
      part.resize(pieces.empty() ? 0 : (pieces.size() - 1) * kPiece + pieces.back()->size());
      for (size_t i = 0; i < pieces.size(); ++i) std::memcpy(part.data() + i * kPiece, pieces[i]->data(), pieces[i]->size());
    }
    return out;
  }
};

// What a run can be repeated from.
struct Session::History {
  std::vector<RecordedInput> inputs;  // in submission order
  std::vector<Keyframe> keyframes;    // by time; none if the world can't be saved
  Time spacing = kKeyframeSpacing;    // between keyframes
  std::vector<TraceRecord> trace = {};  // for replay(): at least up to the last keyframe
};

struct Session::State {
  std::unique_ptr<World> world;
  std::optional<DebugEntry> listed;  // the world, for debuggers (debuggable_); after it: unlisted first
  History history;
  bool running = false;
  Time target = 0;
  std::optional<TraceMatch> stop_on;
  size_t stop_checked = 0;  // trace records checked against stop_on, from the run's start
  std::optional<std::pair<uint32_t, uint64_t>> stop_at;  // machine and address (run_to())
  bool at_symbol = false;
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
    s.stop_at.reset();
    if (s.running) s.at_symbol = false;
    s.stop_on = std::move(stop_on);
    s.stop_checked = s.world->trace().records().size();
    s.realtime = realtime;
    s.wall_start = std::chrono::steady_clock::now();
    s.virtual_start = s.world->now();
    return status_of(s);
  });
}

SessionStatus Session::run_to(uint32_t machine, const std::string& symbol, Time until) {
  return call([&](State& s) {
    World& world = *s.world;
    check_machine(world, machine);
    Cpu& cpu = world.machine(machine).cpu();
    const uint64_t address = world.machine(machine).find_variable(symbol).address;
    cpu.set_breakpoint(address, true);  // throws if it can't
    cpu.set_breakpoint(address, false);
    s.running = until > world.now() && s.error.empty();
    s.target = until;
    s.stop_on.reset();
    s.stop_at = {machine, address};
    if (s.running) s.at_symbol = false;
    s.realtime = false;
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
    s.history.inputs.push_back({input, s.world->position()});
    schedule_input(*s.world, input);
    return status_of(s);
  });
}

Frame Session::read_variable(uint32_t machine, const std::string& name, uint64_t offset, size_t size) {
  return call([&](State& s) {
    check_machine(*s.world, machine);
    Machine& m = s.world->machine(machine);
    const uint64_t whole = m.find_variable(name).size;
    if (size == 0 && offset >= whole) throw std::invalid_argument(name + ": say how many bytes to read");
    return m.read_variable(name, offset, size == 0 ? static_cast<size_t>(whole - offset) : size);
  });
}

SessionStatus Session::seek(Time time) {
  return call([&](State& s) {
    if (!scenario_.bridges.empty()) {
      throw std::invalid_argument("a session with host bridges cannot seek: host traffic is not recorded");
    }
    History history = s.history;
    for (RecordedInput& r : history.inputs) r.dropped |= r.input.at > time;
    std::erase_if(history.keyframes, [time](const Keyframe& k) { return k.position.now > time; });
    if (!history.keyframes.empty()) history.trace = s.world->trace().records();
    replay(s, std::move(history), time);
    return status_of(s);
  });
}

std::unique_ptr<Session> Session::clone() {
  if (!scenario_.bridges.empty()) {
    throw std::invalid_argument("a session with host bridges cannot be cloned: host traffic is not recorded");
  }
  auto [history, position, at_symbol] = call([](State& s) {
    History history = s.history;
    if (s.world->can_save()) {
      const Keyframe* last = history.keyframes.empty() ? nullptr : &history.keyframes.back();
      if (last == nullptr || last->position != s.world->position() || last->inputs != history.inputs.size()) {
        history.keyframes.push_back(Keyframe(*s.world, history.inputs.size(), last));
      }
    }
    history.trace = s.world->trace().records();
    return std::tuple{std::move(history), s.world->position(), s.at_symbol};
  });
  auto copy = std::make_unique<Session>(scenario_, plants_, debuggable_);
  copy->call([&](State& s) {
    copy->replay(s, std::move(history), position.now, position);
    s.at_symbol = at_symbol;
  });
  return copy;
}

void Session::replay(State& s, History history, Time time, std::optional<Position> position) {
  // Build the replacement fully before touching the session's state, so a
  // failure leaves the world and its history as they were.
  auto world = std::make_unique<World>();
  build_world(scenario_, *world, plants_);
  const Keyframe* start = history.keyframes.empty() ? nullptr : &history.keyframes.back();
  for (size_t i = 0; i < history.inputs.size(); ++i) {
    const RecordedInput& r = history.inputs[i];
    if (start != nullptr && i == start->inputs) break;
    if (start == nullptr && !r.dropped) world->run_to(r.submitted_at);
    r.dropped ? world->skip_action() : schedule_input(*world, r.input);
  }
  if (start != nullptr) {
    history.trace.resize(start->trace_length);
    world->restore(start->saved(), std::move(history.trace));
    for (size_t i = start->inputs; i < history.inputs.size(); ++i) {
      const RecordedInput& r = history.inputs[i];
      if (!r.dropped) world->run_to(r.submitted_at);
      r.dropped ? world->skip_action() : schedule_input(*world, r.input);
    }
  }
  position ? world->run_to(*position) : world->run_until(time);
  history.trace.clear();
  s.listed.reset();
  s.world = std::move(world);
  if (debuggable_) s.listed.emplace(s.world.get());
  s.history = std::move(history);
  s.running = false;
  s.at_symbol = false;
  s.error.clear();
  {
    std::lock_guard lock(mutex_);
    published_.clear();
    ++rewinds_;
  }
  publish(s);  // before the caller hears of it, and looks
}

// Between slices: note the world's state for later seeks, if it can be saved
// and it has been a while.
void Session::keep_keyframe(State& s) {
  History& history = s.history;
  std::vector<Keyframe>& keyframes = history.keyframes;
  const Time last = keyframes.empty() ? 0 : keyframes.back().position.now;
  if (s.world->now() < time_add(last, history.spacing) || !s.world->can_save()) return;
  keyframes.push_back(Keyframe(*s.world, history.inputs.size(), keyframes.empty() ? nullptr : &keyframes.back()));
  if (keyframes.size() <= kMaxKeyframes) return;
  std::vector<Keyframe> kept;
  for (size_t i = 1; i < keyframes.size(); i += 2) kept.push_back(std::move(keyframes[i]));
  keyframes = std::move(kept);
  history.spacing = time_add(history.spacing, history.spacing);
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
      if (const FiberCpu* fibers = machine.fibers()) m.threads = fibers->stacks();
      m.failure = machine.cpu().failure();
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
        if (wait == std::chrono::nanoseconds::zero()) keep_keyframe(state);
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
  } else if (state.stop_at) {
    const auto [machine, address] = *state.stop_at;
    state.at_symbol = world.run_to_breakpoint(machine, address, end);
    state.running = !state.at_symbol && world.now() < state.target;
    return std::chrono::nanoseconds::zero();
  } else if (state.target == kNever) {
    // Unbounded: leave time at the last event, as an uninterrupted
    // World::run() would, instead of at a slice boundary.
    const Time until = std::max(*world.next_event_time(), time_add(world.now(), kSlice));
    if (run_events_until(world, until, state.stop_on, state.stop_checked)) state.running = false;
    return std::chrono::nanoseconds::zero();
  }
  if (run_events_until(world, end, state.stop_on, state.stop_checked)) {
    // At the matching record's instant; or at the end of its quantum, which
    // may be in the next slice.
    if (world.runs_ahead()) world.run_until(std::max(world.now(), std::min(state.target, world.quantum_end(world.now()))));
    state.running = false;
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
          .error = state.error,
          .at_symbol = state.at_symbol};
}

}  // namespace costar
