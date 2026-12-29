#include "costar/world.hpp"

#include <algorithm>
#include <chrono>
#include <format>
#include <iterator>
#include <stdexcept>
#include <thread>

namespace costar {

namespace {

// Numbers of breaks, apart from those of actions.
constexpr uint64_t kFirstBreak = uint64_t{1} << 63;

// How far a machine may run ahead when nothing is in its way: the world's
// loop, and whoever slices a run, gets a turn this often.
constexpr Time kLongestSlice = milliseconds(1);

// Everything until `until` starts before this.
constexpr Time after(Time until) { return time_add(until, 1); }

}  // namespace

// ── Building ──────────────────────────────────────────────────────────

Machine& World::add(const std::optional<std::filesystem::path>& image, const std::vector<DeviceSpec>& devices,
                    std::optional<target::TargetSpec> target) {
  const auto id = static_cast<uint32_t>(machines_.size());
  return add(std::make_unique<Machine>(id, image, devices, std::move(target), now_, trace_, touched_));
}

Machine& World::add(std::unique_ptr<Machine> built) {
  const uint32_t id = built->id();
  Machine& machine = *machines_.emplace_back(std::move(built));
  machine.set_stall_limit(stall_limit_);
  if (machine.fibers() != nullptr) machine.set_stack_check(stack_check_);
  instants_.resize(machines_.size());
  ahead_times_.resize(machines_.size());
  ahead_sends_.resize(machines_.size());
  models_on_.resize(machines_.size());
  if (machine.cpu().runs_ahead()) {
    ahead_.push_back(id);
    trace_.hold_back();
  }
  if (runs_ahead()) events_.track(machines_.size());
  changed_wiring();
  return machine;
}

Machine& World::add_machine(const std::filesystem::path& image, const std::vector<DeviceSpec>& devices) {
  return add(image, devices, std::nullopt);
}

Machine& World::add_machine(const std::filesystem::path& firmware, target::TargetSpec target) {
  target.board.serial = machines_.size();
  return add(firmware, {}, std::move(target));
}

Machine& World::add_machine(const MakeCpu& make_cpu) {
  return add(std::make_unique<Machine>(static_cast<uint32_t>(machines_.size()), make_cpu, now_, trace_, touched_));
}

Machine& World::add_passive_machine(const std::vector<DeviceSpec>& devices) {
  return add(std::nullopt, devices, std::nullopt);
}

void World::set_stall_limit(uint64_t limit) {
  stall_limit_ = limit;
  for (const auto& machine : machines_) machine->set_stall_limit(limit);
}

void World::set_stack_check(const StackCheck& check) {
  stack_check_ = check;
  for (const auto& machine : machines_) {
    if (machine->fibers() != nullptr) machine->set_stack_check(check);
  }
}

void World::set_quantum(Time quantum) {
  if (quantum == 0) throw std::invalid_argument("the quantum must be positive");
  quantum_ = quantum;
}

void World::connect(Wire wire) {
  const size_t index = wires_.size();
  for (const Endpoint& endpoint : wire.endpoints) {
    if (endpoint.machine >= wires_on_.size()) wires_on_.resize(endpoint.machine + 1);
    std::vector<size_t>& wires = wires_on_[endpoint.machine];
    if (wires.empty() || wires.back() != index) wires.push_back(index);
  }
  wires_.push_back(std::move(wire));
  changed_wiring();
}

void World::add_model(Endpoint endpoint, std::unique_ptr<Model> model) {
  machine(endpoint.machine).devices().get<Channel>(endpoint.device);  // throws if it is not a channel
  for (const auto& [other, _] : models_) {
    if (other == endpoint) throw std::invalid_argument("two models answer channel " + endpoint.device);
  }
  std::vector<uint32_t> touched = model->touches();
  touched.push_back(endpoint.machine);
  for (const uint32_t id : touched) {
    if (machine(id).cpu().runs_ahead()) {
      throw std::invalid_argument("a device model can't be on machine " + std::to_string(id) +
                                  ", whose CPU keeps its own time (a target binary, or a QEMU machine): put it on a "
                                  "machine without an image, and wire its bus to this one's");
    }
    if (id != endpoint.machine) touches_.emplace_back(endpoint.machine, id);
  }
  for (const uint32_t id : model->drives()) {
    if (id != endpoint.machine) touches_.emplace_back(endpoint.machine, machine(id).id());
  }
  const auto self = static_cast<uint32_t>(models_.size());
  models_on_[endpoint.machine].push_back(self);
  touched_.add(endpoint.machine);
  models_.emplace_back(std::move(endpoint), std::move(model));
  changed_wiring();
  models_[self].second->begin(*this, self);
}

void World::start_model_timer(uint32_t model, uint32_t part, uint32_t timer, uint64_t start, Time at) {
  if (at == kNever) return;
  events_.schedule(at, models_[model].first.machine, HostEvent::ModelTimer{model, part, timer, start});
}

void World::change_register(const Endpoint& to, uint32_t reg, uint32_t mask, uint32_t value) {
  HostEvent::RegisterChange change{to, reg, mask, value & mask};
  if (!machine(to.machine).cpu().runs_ahead()) return apply(change);
  events_.schedule(next_quantum(now_), to.machine, std::move(change));
}

void World::apply(const HostEvent::RegisterChange& change) {
  Machine& machine = this->machine(change.to.machine);
  const auto& values = machine.devices().get<Registers>(change.to.device).values;
  const auto found = values.find(change.reg);
  const uint32_t now = found == values.end() ? 0 : found->second;
  const uint32_t then = (now & ~change.mask) | change.value;
  // A board that runs ahead tells a pin driven low from one that nothing drives.
  if (then == now && (found != values.end() || !machine.cpu().runs_ahead())) return;
  machine.set_register(change.to.device, change.reg, then);
}

void World::add_plant(std::unique_ptr<Plant> plant, Time period) {
  if (period == 0) throw std::invalid_argument("a plant's period must be positive");
  events_.schedule(now_, kEveryMachine, HostEvent::PlantStep{static_cast<uint32_t>(plants_.size())});
  plants_.push_back({std::move(plant), period});
}

void World::at(Time when, std::function<void()> action) {
  actions_nest_ |= in_step_;
  events_.schedule(when, kEveryMachine, remembered({std::move(action), actions_++}));
}

void World::at(Time when, uint32_t machine, std::function<void()> action) {
  actions_nest_ |= in_step_;
  events_.schedule(when, machines_.at(machine)->id(), remembered({std::move(action), actions_++}));
}

void World::break_at(Time when, std::function<void()> stop) {
  events_.schedule(when, kEveryMachine, remembered({std::move(stop), kFirstBreak + breaks_++}));
}

void World::skip_action() { skipped_.insert(actions_++); }

void World::bridge(Endpoint endpoint, std::unique_ptr<HostLink> link) {
  machine(endpoint.machine).devices().get<Channel>(endpoint.device);  // throws if it is not a channel
  bridges_.emplace_back(std::move(endpoint), std::move(link));
}

// ── Running ───────────────────────────────────────────────────────────

void World::run_until(Time until) {
  run_events_until(until);
  if (until != kNever) now_ = std::max(now_, until);
}

void World::run_events_until(Time until) {
  advance(after(until));
  if (!runs_ahead()) return;
  for (const uint32_t id : ahead_) now_ = std::max(now_, std::min(until, machines_[id]->cpu().clock()));
  ahead_to_ = std::max(ahead_to_, after(until));
  trace_.release(ahead_to_);
}

void World::run_steps(uint64_t count) {
  if (runs_ahead()) {
    throw std::logic_error("World::run_steps: with machines that run ahead, only run_to() goes to an exact point");
  }
  advance(kNever, count);
  if (steps_ < count) throw std::logic_error("World::run_steps: nothing left to happen");
}

void World::idle_until(Time until) {
  const std::optional<Time> next = next_event_time();
  if (next && *next < until) throw std::logic_error("World::idle_until: something is due before then");
  now_ = std::max(now_, until);
}

void World::run_to(const Position& position) {
  if (!runs_ahead()) {
    run_steps(position.steps);
    idle_until(position.now);
    return;
  }
  if (position.stop && position.stop != stop_) {
    const Position::Stop& stop = position.stop;
    const auto id = static_cast<uint32_t>(stop.machine);
    advance(stop.at, stop.steps);
    const Time reached = advance_to_breakpoint(id, stop.address, after(stop.at), stop.steps);
    if (reached != stop.at || steps_ != stop.steps) {
      throw std::logic_error(std::format("World::run_to: the run took another course: no stop at {:#x} at {} ns", stop.address, stop.at));
    }
    stop_ = stop;
  }
  // Not past `steps`: an input given at this very position is still to come.
  advance(position.ahead_to, position.steps);
  // Where a machine stopped at a breakpoint, steps may have been taken at
  // that very time, before the machines that run ahead got their turn.
  while (steps_ < position.steps && next_event_time() == position.ahead_to && step_due(position.ahead_to)) {
    take_step(position.ahead_to);
  }
  if (steps_ != position.steps) {
    throw std::logic_error("World::run_to: the run took another course: " + std::to_string(steps_) + " steps by " +
                           std::to_string(position.ahead_to) + " ns, not " + std::to_string(position.steps));
  }
  now_ = position.now;  // running a machine on from where another stopped sets it, too
  ahead_to_ = std::max(ahead_to_, position.ahead_to);
  trace_.release(ahead_to_);
}

bool World::run_to_breakpoint(uint32_t id, uint64_t address, Time until) {
  const Time limit = after(until);
  const Position::Stop from = position().stop;
  Time reached = advance_to_breakpoint(id, address, limit);
  // A machine from a snapshot doesn't know that it stopped here before.
  const bool same = from.machine == id && from.address == address && from.at == reached;
  if (same) reached = advance_to_breakpoint(id, address, limit);
  if (reached == limit) {
    run_until(until);  // time only
    return false;
  }
  if (reached > 0) now_ = std::max(now_, reached - 1);
  ahead_to_ = std::max(ahead_to_, reached);
  trace_.release(ahead_to_);
  stop_ = {.machine = id, .address = address, .steps = steps_, .at = reached};
  return true;
}

Time World::advance_to_breakpoint(uint32_t id, uint64_t address, Time limit, uint64_t count) {
  Cpu& cpu = machine(id).cpu();
  cpu.set_breakpoint(address, true);
  leader_ = id;
  const auto done = [&] {
    leader_.reset();
    cpu.set_breakpoint(address, false);
  };
  try {
    limit = advance(limit, count);
  } catch (...) {
    done();
    throw;
  }
  done();
  return limit;
}

Time World::run_led_by(uint32_t id, Time limit) {
  leader_ = id;
  ends_with_leader_ = true;
  Time reached = limit;
  try {
    reached = advance(limit);
  } catch (...) {
    leader_.reset();
    ends_with_leader_ = false;
    throw;
  }
  leader_.reset();
  ends_with_leader_ = false;
  if (reached == kNever) return reached;
  if (reached > 0) now_ = std::max(now_, reached - 1);
  ahead_to_ = std::max(ahead_to_, reached);
  trace_.release(ahead_to_);
  if (reached < limit) return reached;
  while (next_event_time() == limit && step_due(limit)) take_step(limit);
  return reached;
}

// Each round does what comes first.  At one instant: what the world does
// (host events, models, machines at its instants), then what machines that
// run ahead execute, then the frames these sent.  In that order each sees
// everything before it, however far any machine ran ahead.
Time World::advance(Time limit, uint64_t count) {
  while (const std::optional<Time> next = next_event_time()) {
    const Time at = *next;
    if (at >= limit) break;
    if (!step_due(at)) {
      run_ahead(at, limit);
      continue;
    }
    if (steps_ >= count) break;
    take_step(at);
  }
  return limit;
}

bool World::instant_due(Time at) const { return std::min(events_.next_time(), instants_.earliest()) <= at; }

bool World::step_due(Time at) const { return instant_due(at) || ahead_times_.earliest() > at; }

void World::take_step(Time at) {
  if (runs_ahead()) trace_.release(at);
  in_step_ = true;
  instant_due(at) ? step(at) : step_ahead(at);
  in_step_ = false;
  ++steps_;
}

// Everything that happens at `at`, but for machines that run ahead.
void World::step(Time at) {
  now_ = at;
  run_due_events();  // deliveries, plant steps, inputs: device state and IRQs
  settle();
  instants_.collect_due(now_, active_);
  for (const uint32_t id : active_) {
    machines_[id]->advance_to(now_);  // watchdogs and timers
  }
  if (!models_waiting_.empty()) {
    run_models();  // device models answer the frames delivered to them
    settle();
    instants_.collect_due(now_, active_);
  }
  // Each awake CPU runs until it halts or polls: in id order, so that runs
  // are deterministic.  Then the frames they sent go onto wires.
  //
  // When a machine runs next is noted as soon as it stops, not by touching it
  // and settling: with many machines, looking at each twice costs more than
  // running it.
  const bool many = many_of(active_.size());
  senders_.clear();
  for (const uint32_t id : active_) {
    Machine& machine = *machines_[id];
    if (machine.awake()) machine.run();
    if (machine.has_outbox()) senders_.push_back(id);
    const Time next = machine.next_event();
    many ? instants_.set_leaf(id, next) : instants_.set(id, next);
  }
  if (many) instants_.rebuild();
  // A model that had its turn may have been handed another frame by a later
  // one: it answers in another step, at this same time.
  for (const size_t index : models_waiting_) touched_.add(models_[index].first.machine);
  for (const uint32_t id : senders_) route_outputs(*machines_[id]);
}

void World::run_due_events() {
  while (events_.next_time() <= now_) {
    HostEvent event = events_.take_next();
    catch_up(event.machine);
    if (auto* action = std::get_if<HostEvent::Action>(&event.what)) {
      action->run();
    } else if (auto* delivery = std::get_if<Delivery>(&event.what)) {
      machine(delivery->to.machine).deliver(delivery->to.device, std::move(delivery->frame));
    } else if (const auto* timer = std::get_if<HostEvent::ModelTimer>(&event.what)) {
      models_[timer->model].second->wake(timer->part, timer->timer, timer->start, *this);
    } else if (const auto* change = std::get_if<HostEvent::RegisterChange>(&event.what)) {
      apply(*change);
    } else {
      const uint32_t index = std::get<HostEvent::PlantStep>(event.what).plant;
      plants_[index].plant->step(event.at, *this);
      const Time again = time_add(event.at, plants_[index].period);
      if (again != kNever) events_.schedule(again, kEveryMachine, HostEvent::PlantStep{index});
    }
  }
}

// `id` may be kEveryMachine.
void World::catch_up(uint32_t id) {
  if (id != kEveryMachine) return machine(id).catch_up();
  for (const uint32_t ahead : ahead_) machines_[ahead]->catch_up();
}

// In the order they were added.
void World::run_models() {
  for (auto next = models_waiting_.begin(); next != models_waiting_.end();) {
    const size_t index = *next;
    models_waiting_.erase(next);
    const auto& [endpoint, model] = models_[index];
    if (model->changed(*this)) model->look(*this);
    while (std::optional<Frame> frame = machine(endpoint.machine).receive(endpoint.device)) {
      model->receive(*frame, *this);
    }
    settle();
    next = models_waiting_.upper_bound(index);
  }
}

// The frames that machines running ahead sent at `at` go onto wires.
void World::step_ahead(Time at) {
  now_ = at;
  ahead_sends_.collect_due(now_, active_);
  for (const uint32_t id : active_) {
    touched_.add(id);
    route_outputs(*machines_[id]);
  }
}

void World::route_outputs(Machine& sender) {
  if (!sender.has_outbox()) return;
  for (auto& [sent, device, frame] : sender.take_outbox()) {
    const Endpoint from{sender.id(), device};
    for (auto& [endpoint, link] : bridges_) {
      if (endpoint == from) link->send(frame);
    }
    if (from.machine >= wires_on_.size()) continue;
    for (const size_t index : wires_on_[from.machine]) {
      Wire& wire = wires_[index];
      if (!wire.attaches(from)) continue;
      std::optional<std::vector<Delivery>> deliveries = wire.transmit(from, frame, sent);
      if (!deliveries) {
        trace_.record({sent, from.machine, "drop", static_cast<uint32_t>(frame.size()), device});
        continue;
      }
      const Time transit = wire.shortest_transit();
      for (Delivery& delivery : *deliveries) {
        const uint32_t to = delivery.to.machine;
        // Never before the horizons that count on this wire, whoever it goes
        // to (its answer may go on to a machine that runs ahead): an empty
        // frame is faster than one of a byte.
        if (runs_ahead()) delivery.at = std::max(delivery.at, time_add(sent, transit));
        if (transit == 0 && machine(to).cpu().runs_ahead()) delivery.at = std::max(delivery.at, next_quantum(sent));
        const Time at = delivery.at;
        events_.schedule(at, to, std::move(delivery));
      }
    }
  }
}

// ── Running ahead ─────────────────────────────────────────────────────

void World::run_ahead(Time at, Time& limit) {
  now_ = at;
  const auto run = [&](uint32_t id, Time horizon) {
    if (id == stop_.machine) stop_ = {};
    touched_.add(id);
    machines_[id]->run(horizon);
    settle();
  };
  Time others = limit;
  if (leader_) {
    // The others may not pass the time the leader stops at: it goes first,
    // and they follow no further than it got, or than something could still
    // wake it.
    if (ahead_times_.of(*leader_) <= at) {
      const Cpu& cpu = machines_[*leader_]->cpu();
      run(*leader_, horizon_of(*leader_, at, limit));
      const bool ended = ends_with_leader_ && cpu.state() == Cpu::State::Exited;
      if (cpu.at_breakpoint() || ended) limit = std::min(limit, cpu.clock());
    }
    others = std::min(ahead_times_.of(*leader_), horizon_of(*leader_, at, limit));
  }
  ahead_times_.collect_due(at, active_);
  for (const uint32_t id : active_) {
    if (id == leader_ || others <= at) continue;
    run(id, horizon_of(id, at, others));
  }
}

Time World::next_quantum(Time sent) const {
  const Time quanta = sent / quantum_ + 1;
  return quanta > kNever / quantum_ ? kNever : quanta * quantum_;
}

// Nothing outside `id` can reach it before this, so it can execute
// everything that starts earlier.  Later than `at`, before which nothing is
// left to happen.
Time World::horizon_of(uint32_t id, Time at, Time limit) {
  std::optional<std::vector<Influence>>& influences = influences_[id];
  if (!influences) influences = influences_on(id, machines_.size(), wires_, touches_);
  Time horizon = std::min({limit, time_add(at, kLongestSlice), events_.next_for_every(), events_.next_for(id)});
  for (const auto& [other, at_once, delay] : *influences) {
    // Its own acts come back only after it sent something, and it stops then.
    const bool answers_only = other == id && machines_[id]->cpu().stops_to_send();
    const Time act = answers_only ? ahead_sends_.of(id) : next_act(other);
    if (act == kNever) continue;
    const Time soonest = std::max(act, at);
    if (at_once) horizon = std::min(horizon, next_quantum(soonest));
    horizon = std::min(horizon, time_add(soonest, delay));
  }
  return horizon;
}

Time World::next_act(uint32_t id) const {
  return std::min({instants_.of(id), ahead_times_.of(id), ahead_sends_.of(id), events_.next_for(id)});
}

// ── What is next ──────────────────────────────────────────────────────

std::optional<Time> World::next_event_time() const {
  settle();
  const Time instant = std::min(events_.next_time(), instants_.earliest());
  const Time next = std::min(instant, std::min(ahead_times_.earliest(), ahead_sends_.earliest()));
  if (next == kNever) return std::nullopt;
  return std::max(next, now_);
}

void World::settle_touched() const {
  const bool many = many_of(touched_.size());
  touched_.take_each([this, many](uint32_t id) {
    if (id >= machines_.size()) return;  // it failed to start
    const Machine& machine = *machines_[id];
    if (machine.cpu().runs_ahead()) {
      ahead_times_.set(id, machine.next_event());
      ahead_sends_.set(id, machine.next_send());
      return;
    }
    // Frames to route (sent by the host between runs, say) or to answer
    // (from a host link) need a step now.
    bool frames_wait = machine.has_outbox();
    for (const size_t index : models_on_[id]) {
      const auto& [endpoint, model] = models_[index];
      if (!machine.has_received(endpoint.device) && !model->changed(*this)) continue;
      models_waiting_.insert(index);
      frames_wait = true;
    }
    const Time next = frames_wait ? 0 : machine.next_event();
    many ? instants_.set_leaf(id, next) : instants_.set(id, next);
  });
  if (many) instants_.rebuild();
}

// ── The host ──────────────────────────────────────────────────────────

void World::run_realtime(Time until, const std::function<bool()>& stop) {
  using Clock = std::chrono::steady_clock;
  const Clock::time_point wall_start = Clock::now();
  const Time virtual_start = now_;
  while (now_ < until && !(stop && stop())) {
    poll_host();
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - wall_start);
    run_until(std::min(until, virtual_start + static_cast<Time>(elapsed.count())));
    if (now_ < until) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

void World::poll_host() {
  for (auto& [endpoint, link] : bridges_) {
    for (Frame& frame : link->receive()) {
      if (host_sink_) {
        record_frame(endpoint, std::move(frame));
      } else {
        machine(endpoint.machine).deliver(endpoint.device, std::move(frame));
      }
    }
  }
}

// Everything until now() is done, so an event at the next nanosecond comes first
// there, unless others wait for that time already.  An input that was there from
// the start would come before those: so let them pass, for an instant of its own.
void World::record_frame(const Endpoint& endpoint, Frame frame) {
  while (events_.next_time() == after(now_)) run_until(after(now_));
  const Time arrives = after(now_);
  host_sink_(arrives, endpoint, frame);
  at(arrives, endpoint.machine, [this, endpoint, frame = std::move(frame)] {
    machine(endpoint.machine).deliver(endpoint.device, frame);
  });
  run_until(arrives);
}

std::vector<std::pair<Endpoint, std::string>> World::bridge_addresses() const {
  std::vector<std::pair<Endpoint, std::string>> out;
  for (const auto& [endpoint, link] : bridges_) out.emplace_back(endpoint, link->address());
  return out;
}

// ── What went wrong ───────────────────────────────────────────────────

std::vector<Stall> World::stalls() const {
  std::vector<Stall> out;
  for (const auto& machine : machines_) {
    for (const Time at : machine->stalls()) out.push_back({at, machine->id()});
  }
  std::ranges::stable_sort(out, {}, &Stall::at);
  return out;
}

std::vector<StackOverrun> World::stack_overruns() const {
  std::vector<StackOverrun> out;
  for (const auto& machine : machines_) std::ranges::copy(machine->overruns(), std::back_inserter(out));
  std::ranges::stable_sort(out, {}, &StackOverrun::at);
  return out;
}

std::vector<CpuFailure> World::failures() const {
  std::vector<CpuFailure> out;
  for (const auto& machine : machines_) std::ranges::copy(machine->failures(), std::back_inserter(out));
  std::ranges::stable_sort(out, {}, &CpuFailure::at);
  return out;
}

void World::check_stacks() {
  for (const auto& machine : machines_) machine->check_stacks();
}

// ── Snapshots ─────────────────────────────────────────────────────────

bool World::can_save() const {
  return bridges_.empty() && !actions_nest_ &&
         std::ranges::all_of(machines_, [](const auto& machine) { return machine->can_save(); }) &&
         std::ranges::all_of(models_, [](const auto& on) { return on.second->can_save(); }) &&
         std::ranges::all_of(plants_, [](const RunningPlant& running) { return running.plant->can_save(); });
}

World::Saved World::save() {
  if (!can_save()) throw std::logic_error("World::save: something in this world has no snapshots");
  target::StateIo io;
  state(io);
  Saved saved{io.take()};
  for (const auto& machine : machines_) saved.push_back(machine->save());
  return saved;
}

void World::restore(const Saved& saved, std::vector<TraceRecord> before) {
  restore_state(saved);
  trace_.restore(std::move(before));
}

void World::rewind(const Saved& saved, size_t records) {
  if (!remembers_actions_) throw std::logic_error("World::rewind: this world forgets its actions");
  restore_state(saved);
  trace_.rewind(records);
}

void World::restore_state(const Saved& saved) {
  if (saved.size() != machines_.size() + 1) throw std::logic_error("World::restore: of another world");
  target::StateIo io(saved[0]);
  state(io);
  for (const auto& machine : machines_) machine->restore(saved[machine->id() + 1]);
}

void World::remember_actions() {
  remembers_actions_ = true;
  for (const HostEvent& event : events_.waiting()) {
    if (const auto* action = std::get_if<HostEvent::Action>(&event.what)) remembered(*action);
  }
}

HostEvent::Action World::remembered(HostEvent::Action action) {
  if (remembers_actions_) past_actions_.emplace(action.number, action.run);
  return action;
}

void World::state(target::StateIo& io) {
  io(now_, steps_, ahead_to_, stop_);
  trace_.state(io);
  for (Wire& wire : wires_) {
    io(wire.medium_busy_until);
    const size_t senders = io.count(wire.sender_busy_until.size());
    if (io.restoring()) wire.sender_busy_until.resize(senders);
    for (auto& [sender, until] : wire.sender_busy_until) io(sender.machine, sender.device, until);
    if (wire.radio) io(wire.radio->sent);
  }
  for (const auto& [_, model] : models_) model->state(io);
  for (const RunningPlant& running : plants_) running.plant->state(io);

  // Host actions are code: a snapshot has their numbers, and the world it is
  // restored into the actions.
  std::map<uint64_t, std::function<void()>> actions = past_actions_;
  std::vector<HostEvent> events;
  if (io.restoring()) {
    for (const HostEvent& event : events_.waiting()) {
      if (const auto* action = std::get_if<HostEvent::Action>(&event.what)) actions[action->number] = action->run;
    }
  } else {
    events = events_.waiting();
  }
  const size_t count = io.count(events.size());
  uint64_t next_sequence = events_.next_sequence();
  io(next_sequence);
  if (io.restoring()) events.resize(count);
  for (HostEvent& event : events) {
    uint8_t kind = static_cast<uint8_t>(event.what.index());
    io(event.at, event.sequence, event.machine, kind);
    if (kind == 0) {
      if (io.restoring()) event.what = HostEvent::Action{};
      auto& action = std::get<HostEvent::Action>(event.what);
      io(action.number);
      if (io.restoring()) action.run = std::move(actions[action.number]);
    } else if (kind == 1) {
      if (io.restoring()) event.what = Delivery{};
      auto& delivery = std::get<Delivery>(event.what);
      io(delivery.at, delivery.to.machine, delivery.to.device, delivery.frame);
    } else if (kind == 2) {
      if (io.restoring()) event.what = HostEvent::PlantStep{};
      io(std::get<HostEvent::PlantStep>(event.what).plant);
    } else if (kind == 3) {
      if (io.restoring()) event.what = HostEvent::ModelTimer{};
      auto& timer = std::get<HostEvent::ModelTimer>(event.what);
      io(timer.model, timer.part, timer.timer, timer.start);
    } else {
      if (io.restoring()) event.what = HostEvent::RegisterChange{};
      auto& change = std::get<HostEvent::RegisterChange>(event.what);
      io(change.to.machine, change.to.device, change.reg, change.mask, change.value);
    }
  }
  if (!io.restoring()) return;
  std::erase_if(events, [this](const HostEvent& event) {
    const auto* action = std::get_if<HostEvent::Action>(&event.what);
    if (action == nullptr || action->run) return false;
    const bool may_be_missing = action->number >= kFirstBreak || skipped_.contains(action->number);
    if (!may_be_missing) {
      throw std::runtime_error(std::format("the saved state waits for an input at {} ns that this run wasn't given", event.at));
    }
    return true;
  });
  events_.restore(std::move(events), next_sequence);
}

}  // namespace costar
