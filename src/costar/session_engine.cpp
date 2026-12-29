#include "costar/session_engine.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <format>
#include <ranges>
#include <stdexcept>
#include <utility>

#include "costar/cli_firmware.hpp"
#include "costar/saved_state.hpp"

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
  Machine& machine = world.machine(input.target.machine);
  Devices& devices = machine.devices();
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
    case Input::Kind::WriteVariable:
      if (machine.powered()) machine.check_variable(input.symbol, input.offset, input.data.size());
      break;
    case Input::Kind::WriteCpuRegister:
      if (machine.powered()) machine.check_register(input.symbol);
      break;
    case Input::Kind::AddHook: machine.target_cpu().check_hook(*input.hook); break;
    case Input::Kind::RemoveHook: machine.target_cpu(); break;
    case Input::Kind::ReturnFromCall: machine.target_cpu().check_return(); break;
  }
}

uint64_t little_endian(const Frame& bytes) {
  uint64_t value = 0;
  for (size_t i = 0; i < bytes.size(); ++i) value |= uint64_t{bytes[i]} << 8 * i;
  return value;
}

}  // namespace

// ── History ───────────────────────────────────────────────────────────

// The world at one point of the run.  Memories are most of it, and mostly the
// same from one to the next: they share the pieces that are.
struct LocalEngine::Keyframe {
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
struct LocalEngine::History {
  std::vector<RecordedInput> inputs;  // in submission order
  std::vector<Keyframe> keyframes = {};  // by time; none if the world can't be saved
  Time spacing = kKeyframeSpacing;    // between keyframes
  std::vector<TraceRecord> trace = {};  // for replay(): at least up to the last keyframe
};

struct LocalEngine::Point {
  History history;
  Position position;
  bool at_symbol;
};

// ── Building ──────────────────────────────────────────────────────────

LocalEngine::LocalEngine(std::shared_ptr<const SessionSetup> setup)
    : setup_(std::move(setup)), world_(std::make_unique<World>()), history_(std::make_unique<History>()) {
  build_world(setup_->scenario, *world_, setup_->plants);
  if (setup_->state) {
    go_to_state(*world_, setup_->scenario, *setup_->state);
    history_->inputs = setup_->state->inputs;
    for (const RecordedInput& r : history_->inputs) next_input_ = std::max(next_input_, r.id + 1);
    history_->keyframes.push_back(Keyframe(*world_, history_->inputs.size(), nullptr));
    at_symbol_ = static_cast<bool>(world_->position().stop);
  }
  if (setup_->debuggable) listed_.emplace(world_.get());
}

LocalEngine::~LocalEngine() = default;

// ── Running ───────────────────────────────────────────────────────────

SessionStatus LocalEngine::status() {
  return {.now = world_->now(),
          .running = running_,
          .realtime = goal_.realtime,
          .run_until = goal_.until,
          .trace_length = world_->trace().records().size(),
          .error = error_,
          .at_symbol = at_symbol_,
          .symbol_hits = hits_,
          .inputs = next_input_};
}

void LocalEngine::start(const RunGoal& goal) {
  std::optional<uint64_t> address;
  if (goal.stop_at) {
    if (goal.realtime || !goal.stop_on.empty()) {
      throw std::invalid_argument("a run to a symbol goes neither with trace records to stop at nor with real time");
    }
    check_machine(*world_, goal.stop_at->machine);
    Machine& machine = world_->machine(goal.stop_at->machine);
    address = machine.find_variable(goal.stop_at->symbol).address;
    machine.cpu().set_breakpoint(*address, true);  // throws if it can't
    machine.cpu().set_breakpoint(*address, false);
  }
  goal_ = goal;
  stop_address_ = address;
  running_ = goal.until > world_->now() && error_.empty();
  if (running_) at_symbol_ = false;
  hits_ = 0;
  checked_ = world_->trace().records().size();
  wall_start_ = std::chrono::steady_clock::now();
  virtual_start_ = world_->now();
}

std::chrono::nanoseconds LocalEngine::run_slice() {
  try {
    const std::chrono::nanoseconds wait = advance();
    if (wait == std::chrono::nanoseconds::zero()) keep_keyframe();
    return wait;
  } catch (const std::exception& error) {
    error_ = error.what();
    running_ = false;
    return std::chrono::nanoseconds::zero();
  }
}

std::chrono::nanoseconds LocalEngine::advance() {
  constexpr std::chrono::nanoseconds kNow{0};
  World& world = *world_;
  const Time end = std::min(goal_.until, time_add(world.now(), kSlice));
  if (goal_.realtime) {
    const auto due = wall_start_ + std::chrono::nanoseconds(end - virtual_start_);
    const auto now = std::chrono::steady_clock::now();
    if (now < due) return due - now;
    world.poll_host();
  } else if (world.quiescent()) {
    // Nothing will ever happen again: jump to the target, or stop.
    if (goal_.until != kNever) world.run_until(goal_.until);
    running_ = false;
    return kNow;
  } else if (stop_address_) {
    if (world.run_to_breakpoint(goal_.stop_at->machine, *stop_address_, end)) {
      at_symbol_ = ++hits_ == goal_.stop_at->hits;
    }
    running_ = !at_symbol_ && world.now() < goal_.until;
    return kNow;
  } else if (goal_.until == kNever) {
    // Unbounded: leave time at the last event, as an uninterrupted
    // World::run() would, instead of at a slice boundary.
    const Time until = std::max(*world.next_event_time(), time_add(world.now(), kSlice));
    if (run_events_until(until)) running_ = false;
    return kNow;
  }
  if (run_events_until(end)) {
    // At the matching record's instant; or at the end of its quantum, which
    // may be in the next slice.
    if (world.runs_ahead()) world.run_until(std::max(world.now(), std::min(goal_.until, world.quantum_end(world.now()))));
    running_ = false;
    return kNow;
  }
  world.run_until(end);
  running_ = world.now() < goal_.until;
  return kNow;
}

bool LocalEngine::matched() {
  const TraceRecords& records = world_->trace().records();
  while (checked_ < records.size()) {
    const TraceRecord& record = records[checked_++];
    if (std::ranges::any_of(goal_.stop_on, [&](const TraceMatch& match) { return match.matches(record); })) return true;
  }
  return false;
}

// Run every event up to `until`, as World::run_events_until() does.  With
// records to stop at, take one step at a time and stop after a step that
// records a match.  Records made since the last look, outside any step (by
// World::poll_host(), say), stop it before it takes a step.  A world with
// machines that run ahead goes a quantum at a time instead.  Returns true if
// it stopped at a match.
bool LocalEngine::run_events_until(Time until) {
  World& world = *world_;
  if (goal_.stop_on.empty()) {
    world.run_events_until(until);
    return false;
  }
  if (matched()) return true;
  while (const std::optional<Time> next = world.next_event_time()) {
    if (*next > until) break;
    if (world.runs_ahead()) {
      world.run_until(std::min(until, world.quantum_end(*next)));
    } else {
      world.run_steps(world.steps() + 1);
    }
    if (matched()) return true;
  }
  return false;
}

bool LocalEngine::take_trace(std::vector<TraceRecord>& records) {
  const TraceRecords& made = world_->trace().records();
  const bool rewound = std::exchange(rewound_, false);
  if (rewound) taken_ = 0;
  records.insert(records.end(), made.begin() + static_cast<std::ptrdiff_t>(taken_), made.end());
  taken_ = made.size();
  return rewound;
}

// ── Inputs ────────────────────────────────────────────────────────────

void LocalEngine::input(Input input) {
  if (input.kind == Input::Kind::AddHook && input.hook->name.empty()) {
    // Not another's name: also not one's that came with a state or a clone.
    target::Hook named = *input.hook;
    named.name = std::format("hook {} of {}", next_input_ + 1, setup_->scenario.machines.at(input.target.machine).name);
    input.hook = std::make_shared<const target::Hook>(std::move(named));
  }
  check_input(*world_, input);
  input.at = std::max(input.at, world_->now());
  if (input.kind == Input::Kind::ReturnFromCall) check_still_there(input.target.machine);
  history_->inputs.push_back({input, world_->position(), next_input_++});
  schedule_input(*world_, input);
}

// An input that waits to be applied here may lead away from the call that another is to return from.
void LocalEngine::check_still_there(uint32_t machine) const {
  for (const RecordedInput& r : history_->inputs | std::views::reverse) {
    if (r.submitted_at != world_->position()) break;
    const Input& before = r.input;
    if (r.dropped || before.target.machine != machine || before.at > world_->now()) continue;
    const bool leaves = before.kind == Input::Kind::ReturnFromCall || before.kind == Input::Kind::Power ||
                        (before.kind == Input::Kind::WriteCpuRegister && (before.symbol == "pc" || before.symbol.ends_with(".pc")));
    if (leaves) throw std::invalid_argument("the machine has just been told to go on elsewhere: run to a function first");
  }
}

// ── Looking ───────────────────────────────────────────────────────────

Frame LocalEngine::read_variable(uint32_t machine, const std::string& name, uint64_t offset, size_t size) {
  check_machine(*world_, machine);
  Machine& m = world_->machine(machine);
  const uint64_t whole = m.find_variable(name).size;
  if (size == 0 && offset >= whole) throw std::invalid_argument(name + ": say how many bytes to read");
  return m.read_variable(name, offset, size == 0 ? static_cast<size_t>(whole - offset) : size);
}

std::optional<DebugTypes::Variable> LocalEngine::typed_variable(uint32_t machine, const std::string& name) {
  const auto types_of = [&](const std::filesystem::path& file) -> const DebugTypes& {
    std::unique_ptr<DebugTypes>& types = types_[file];
    if (!types) types = std::make_unique<DebugTypes>(file);
    return *types;
  };
  const MachineSpec& spec = setup_->scenario.machines.at(machine);
  if (!spec.image) throw std::invalid_argument("machine '" + spec.name + "' has no firmware");
  const auto* cpu = dynamic_cast<const target::TargetCpu*>(&world_->machine(machine).cpu());
  if (cpu == nullptr) return types_of(*spec.image).variable(name);

  const target::Firmware& firmware = cpu->firmware();
  const target::ElfImage::Qualified wanted = firmware.image.qualified(name);
  std::optional<DebugTypes::Variable> found;
  std::string found_in;
  for (size_t i = 0; i < firmware.elfs.size(); ++i) {
    if (wanted.module && *wanted.module != i) continue;
    std::optional<DebugTypes::Variable> variable = types_of(firmware.elfs[i]).variable(wanted.name);
    if (!variable) continue;
    if (found) {
      throw std::invalid_argument(std::format("several variables are named {0}: use {1}:{0} or {2}:{0}", name, found_in,
                                              firmware.image.modules[i]));
    }
    found = std::move(variable);
    found_in = firmware.image.modules[i];
  }
  return found;
}

FoundVariable LocalEngine::find_variable(uint32_t machine, const std::string& expression) {
  check_machine(*world_, machine);
  Machine& m = world_->machine(machine);
  const bool fixed = m.cpu().memory() == nullptr || m.cpu().memory()->fixed_addresses();
  if (!expression.empty() && std::isdigit(static_cast<unsigned char>(expression[0]))) {
    return {.name = expression, .address = m.find_variable(expression).address};
  }
  const DataPlace place = parse_place(expression);
  const std::optional<DebugTypes::Variable> variable = typed_variable(machine, place.variable);
  if (!variable) {
    const Symbol symbol = m.find_variable(place.variable);  // throws if there is none
    if (!place.steps.empty()) {
      throw std::invalid_argument(expression + ": the firmware has no debug information about " + place.variable +
                                  " (build it with -g)");
    }
    return {.name = expression, .address = fixed ? symbol.address : 0, .size = symbol.size};
  }

  // Addresses are the same in every run only in a target binary.  An image
  // built for the host has its variables' names instead.
  FoundVariable found{.name = fixed ? std::format("{:#x}", variable->address) : place.variable};
  const DataType* type = variable->type;
  unsigned bit_offset = 0, bit_size = 0;
  std::string so_far = place.variable;
  const auto fail = [&](const std::string& why) {
    throw std::invalid_argument(expression + ": " + so_far + " " + why + " (it is " +
                                (type->name.empty() ? "of an unnamed type" : "a " + type->name) + ")");
  };
  for (const DataPlace::Step& step : place.steps) {
    const DataType& real = type->real();
    if (step.kind == DataPlace::Step::Kind::Field) {
      const std::optional<DataType::Field> field = find_field(real, step.name);
      if (!field) fail("has no member " + step.name);
      found.offset += field->offset;
      bit_offset = field->bit_offset, bit_size = field->bit_size;
      type = field->type;
      so_far += "." + step.name;
      continue;
    }
    const uint64_t index = step.kind == DataPlace::Step::Kind::Index ? step.index : 0;
    if (real.element == nullptr || (real.kind != DataType::Kind::Array && real.kind != DataType::Kind::Pointer)) {
      fail("is neither an array nor a pointer");
    }
    if (real.kind == DataType::Kind::Array) {
      if (real.count != 0 && index >= real.count) fail("has " + std::to_string(real.count) + " elements");
    } else {
      if (!fixed) throw std::invalid_argument(expression + ": pointers are followed only in target binaries");
      found.name = std::format("{:#x}", little_endian(m.read_variable(found.name, found.offset, real.size)));
      found.offset = 0;
    }
    type = real.element;
    found.offset += index * type->size;
    so_far += step.kind == DataPlace::Step::Kind::Index ? std::format("[{}]", index) : "->";
  }
  found.address = fixed ? std::stoull(found.name, nullptr, 16) + found.offset : 0;
  // A bit field's own bytes: its type's could reach into what follows it.
  found.size = bit_size != 0 ? (bit_offset + bit_size + 7) / 8 : type->size;
  found.bit_offset = bit_offset;
  found.bit_size = bit_size;
  found.types = flatten(*type);
  return found;
}

std::vector<CpuRegister> LocalEngine::read_registers(uint32_t machine) {
  check_machine(*world_, machine);
  return world_->machine(machine).registers();
}

std::optional<target::TargetCpu::Call> LocalEngine::read_call(uint32_t machine) {
  check_machine(*world_, machine);
  return world_->machine(machine).target_cpu().call();
}

void LocalEngine::start_profile(const ProfileSpec& profile) {
  if (profile_) throw std::invalid_argument("a profile is being made already");
  if (profile.files.empty()) throw std::invalid_argument("a profile needs a file");
  profile_ = std::make_unique<cli::FirmwareObservers>(setup_->scenario, *world_, cli::FirmwareObservers::Options{.profile = profile});
}

void LocalEngine::stop_profile() {
  if (!profile_) throw std::invalid_argument("there is no profile to stop");
  std::exchange(profile_, nullptr)->finish();
}

Snapshot LocalEngine::inspect() {
  Snapshot snapshot{.now = world_->now(), .machines = {}};
  for (uint32_t id = 0; id < world_->machine_count(); ++id) {
    Machine& machine = world_->machine(id);
    MachineSnapshot m{.id = id,
                      .name = setup_->scenario.machines.at(id).name,
                      .firmware = !machine.has_firmware() ? "" : machine.fibers() != nullptr ? "host" : setup_->scenario.machines[id].qemu ? "qemu" : "target",
                      .cpu_state = cpu_state_name(machine),
                      .devices = {}};
    Devices& devices = machine.devices();
    for (int handle = 0; handle < static_cast<int>(devices.size()); ++handle) {
      const Device& device = *devices.at(handle);
      DeviceSnapshot d{.name = device.name,
                       .kind = std::holds_alternative<Channel>(device.state)     ? DeviceKind::Channel
                               : std::holds_alternative<Registers>(device.state) ? DeviceKind::Registers
                                                                                 : DeviceKind::Memory,
                       .irq = device.irq == kNoIrq ? -1 : static_cast<int>(device.irq),
                       .pins = device.pins,
                       .first_pin_register = device.first_pin_register};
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
}

// ── Going back, and branching ─────────────────────────────────────────

SavedState LocalEngine::saved_state() {
  if (const auto why = why_unsaved(setup_->scenario, *world_)) throw std::invalid_argument("no state to save: " + *why);
  return state_of(*world_, setup_->scenario, setup_->plants, history_->inputs);
}

void LocalEngine::seek(Time time) {
  if (setup_->state && time < setup_->state->at) {
    throw std::invalid_argument(std::format("this session started from a state at {} ns, and can't go back beyond it", setup_->state->at));
  }
  History history = *history_;
  for (RecordedInput& r : history.inputs) r.dropped |= r.input.at > time;
  const Target target = target_at(time);
  std::erase_if(history.keyframes, [&target](const Keyframe& k) { return !target.follows(k.position); });
  if (!history.keyframes.empty()) history.trace = world_->trace().records();
  replay(std::move(history), time, target.position);
  if (target.position) at_symbol_ = target.at_symbol;
}

LocalEngine::Point LocalEngine::here() {
  Point point{.history = *history_, .position = world_->position(), .at_symbol = at_symbol_};
  History& history = point.history;
  if (world_->can_save()) {
    const Keyframe* last = history.keyframes.empty() ? nullptr : &history.keyframes.back();
    if (last == nullptr || last->position != point.position || last->inputs != history.inputs.size()) {
      history.keyframes.push_back(Keyframe(*world_, history.inputs.size(), last));
    }
    history.trace = world_->trace().records();
  }
  return point;
}

void LocalEngine::go_to(const Point& point) {
  replay(point.history, point.position.now, point.position);
  for (const RecordedInput& r : history_->inputs) next_input_ = std::max(next_input_, r.id + 1);  // a clone's first
  at_symbol_ = point.at_symbol;
}

uint64_t LocalEngine::save_point() {
  points_.push_back(here());
  return points_.size();
}

void LocalEngine::restore_point(uint64_t point) {
  if (point == 0 || point > points_.size()) throw std::invalid_argument("no save point " + std::to_string(point));
  go_to(points_[point - 1]);
}

SessionEngine::Maker LocalEngine::clone() {
  return [setup = setup_, point = std::make_shared<const Point>(here())] {
    auto copy = std::make_unique<LocalEngine>(setup);
    copy->go_to(*point);
    return copy;
  };
}

// ── For engines in other processes ────────────────────────────────────

size_t LocalEngine::input_count() const { return history_->inputs.size(); }

LocalEngine::Past LocalEngine::past() const {
  Past past{.inputs = history_->inputs, .next_input = next_input_};
  for (const Point& point : points_) {
    past.points.push_back({point.history.inputs, {point.position.now, point.position, point.at_symbol}});
  }
  return past;
}

LocalEngine::Past LocalEngine::past_until(Time time) const {
  Past past = this->past();
  for (RecordedInput& r : past.inputs) r.dropped |= r.input.at > time;
  return past;
}

// Where a machine stopped at a symbol, staying in place leaves it at this stop.
// So does going back to the state that the session started from.
LocalEngine::Target LocalEngine::target_at(Time time) const {
  const Position here = world_->position();
  if (here.stop && here.now == time) return {.time = time, .position = here, .at_symbol = at_symbol_};
  if (setup_->state && setup_->state->at == time) {
    const Position& start = history_->keyframes.front().position;
    if (start.stop) return {.time = time, .position = start, .at_symbol = true};
  }
  return {.time = time};
}

LocalEngine::Past LocalEngine::past_of(uint64_t point, Target& target) const {
  if (point == 0 || point > points_.size()) throw std::invalid_argument("no save point " + std::to_string(point));
  Past past = this->past();
  past.inputs = past.points[point - 1].inputs;
  target = past.points[point - 1].target;
  return past;
}

void LocalEngine::submit(World& world, const RecordedInput& r) {
  if (!r.dropped) world.run_to(r.submitted_at);
  r.dropped ? world.skip_action() : schedule_input(world, r.input);
}

void LocalEngine::go_on(Past past, const Target& target) {
  for (size_t i = history_->inputs.size(); i < past.inputs.size(); ++i) submit(*world_, past.inputs[i]);
  target.position ? world_->run_to(*target.position) : world_->run_until(target.time);
  *history_ = {.inputs = past.inputs};
  arrived();
  set_past(std::move(past), target);
}

void LocalEngine::go_to(Past past, const Target& target) {
  replay({.inputs = past.inputs}, target.time, target.position);
  set_past(std::move(past), target);
}

void LocalEngine::set_past(Past past, const Target& target) {
  points_.clear();
  for (Past::Point& point : past.points) {
    points_.push_back({{.inputs = std::move(point.inputs)}, *point.target.position, point.target.at_symbol});
  }
  next_input_ = past.next_input;
  if (target.position) at_symbol_ = target.at_symbol;
}

void LocalEngine::branch() {
  points_.clear();
  running_ = false;
  hits_ = 0;
  rewound_ = true;
}

// This engine is at another point of the run now.
void LocalEngine::arrived() {
  running_ = false;
  at_symbol_ = static_cast<bool>(world_->position().stop);  // where it is by an input that was given there
  hits_ = 0;
  error_.clear();
  rewound_ = true;
}

void LocalEngine::replay(History history, Time time, std::optional<Position> position) {
  if (profile_) throw std::invalid_argument("stop the profile first: a run that goes back has none");
  // Build the replacement fully before touching this engine's state, so a
  // failure leaves the world and its history as they were.
  auto world = std::make_unique<World>();
  build_world(setup_->scenario, *world, setup_->plants);
  const Keyframe* start = history.keyframes.empty() ? nullptr : &history.keyframes.back();
  for (size_t i = 0; i < history.inputs.size(); ++i) {
    const RecordedInput& r = history.inputs[i];
    if (start != nullptr && i == start->inputs) break;
    if (start == nullptr) {
      submit(*world, r);
    } else {  // it takes effect after the keyframe, or is part of it
      r.dropped ? world->skip_action() : schedule_input(*world, r.input);
    }
  }
  if (start != nullptr) {
    history.trace.resize(start->trace_length);
    world->restore(start->saved(), std::move(history.trace));
    for (size_t i = start->inputs; i < history.inputs.size(); ++i) submit(*world, history.inputs[i]);
  }
  position ? world->run_to(*position) : world->run_until(time);
  history.trace.clear();
  listed_.reset();
  world_ = std::move(world);
  if (setup_->debuggable) listed_.emplace(world_.get());
  *history_ = std::move(history);
  arrived();
}

// Between slices: note the world's state for later seeks, if it can be saved
// and it has been a while.
void LocalEngine::keep_keyframe() {
  std::vector<Keyframe>& keyframes = history_->keyframes;
  const Time last = keyframes.empty() ? 0 : keyframes.back().position.now;
  if (world_->now() < time_add(last, history_->spacing) || !world_->can_save()) return;
  keyframes.push_back(Keyframe(*world_, history_->inputs.size(), keyframes.empty() ? nullptr : &keyframes.back()));
  if (keyframes.size() <= kMaxKeyframes) return;
  std::vector<Keyframe> kept;
  const size_t pinned = setup_->state ? 1 : 0;  // where the session starts: nothing else leads there
  for (size_t i = 0; i < keyframes.size(); ++i) {
    if (i < pinned || i % 2 == 1) kept.push_back(std::move(keyframes[i]));
  }
  keyframes = std::move(kept);
  history_->spacing = time_add(history_->spacing, history_->spacing);
}

}  // namespace costar
