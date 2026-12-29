#include "costar/world.hpp"

#include <algorithm>
#include <chrono>
#include <format>
#include <iterator>
#include <stdexcept>
#include <thread>

#include "costar/chance.hpp"
#include "costar.h"
#include "costar_gpio.h"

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
  changed_wiring();  // GPIO wires without a delay take one
}

void World::connect(Wire wire) {
  const size_t index = wires_.size();
  for (const Endpoint& endpoint : wire.endpoints) {
    if (endpoint.machine >= wires_on_.size()) wires_on_.resize(endpoint.machine + 1);
    std::vector<size_t>& wires = wires_on_[endpoint.machine];
    if (wires.empty() || wires.back() != index) wires.push_back(index);
  }
  for (const Endpoint& endpoint : wire.endpoints) {
    const Devices& devices = machine(endpoint.machine).devices();
    if (const int dev = devices.find(endpoint.device); dev >= 0) wire.quantum = std::min(wire.quantum, devices.at(dev).quantum);
  }
  if (wire.usb) {
    const Endpoint &device = wire.endpoints.at(0), &host = wire.endpoints.at(1);
    machine(device.machine).put_on(device.device, COSTAR_MEDIUM_USB, /*shows_packets=*/!machine(device.machine).has_firmware());
    machine(host.machine).put_on(host.device, COSTAR_MEDIUM_USB);
  }
  wires_.push_back(std::move(wire));
  changed_wiring();
}

void World::connect_pins(GpioWire wire) {
  const auto index = static_cast<uint32_t>(gpio_wires_.size());
  for (WiredPin& pin : wire.pins) {
    Machine& machine = this->machine(pin.device.machine);
    if (pin.kind == WiredPin::Kind::Reset) continue;
    if (pin.kind == WiredPin::Kind::Register) {
      if (pin.drives) machine.wire_register(pin.device.device, pin.number);
      continue;
    }
    const int dev = machine.devices().find(pin.device.device);
    const uint32_t mask = 1u << pin.number;
    machine.wire_pins(pin.device.device, mask, pin.drives && !pin.listens ? mask : 0);
    pin.adds_itself = machine.devices().at(dev)->pins != 0;
  }
  GpioNet& net = gpio_wires_.emplace_back(std::move(wire));
  for (const WiredPin& pin : net.wire().pins) {
    if (!pin.drives && pin.kind != WiredPin::Kind::Pin) continue;
    Machine& machine = this->machine(pin.device.machine);
    const Endpoint& device = pin.device;
    if (pin.kind == WiredPin::Kind::Pin) {
      net.drive(device.machine, device.device, machine.pin_drive(device.device));
      continue;
    }
    const auto& values = machine.devices().get<Registers>(device.device).values;
    if (values.contains(pin.number)) net.drive(device.machine, device.device, pin.number, values.at(pin.number));
  }
  for (uint32_t i = 0; i < net.told.size(); ++i) {
    if (!net.wire().pins[i].listens) continue;
    net.told[i].level = net.level_at(i);
    if (net.told[i].level == Level::Floating) continue;
    events_.schedule(now_, net.wire().pins[i].device.machine, HostEvent::PinLevel{index, i, net.told[i].level, false, 0});
  }
  changed_wiring();
}

void World::connect_can(CanWire wire) {
  CanBus& bus = can_buses_.emplace_back(std::move(wire));
  can_steps_.push_back(kNever);
  const auto index = static_cast<uint32_t>(can_buses_.size() - 1);
  for (size_t node = 0; node < bus.wire().endpoints.size(); ++node) {
    const Endpoint& endpoint = bus.wire().endpoints[node];
    if (endpoint.machine >= can_on_.size()) can_on_.resize(endpoint.machine + 1);
    can_on_[endpoint.machine].push_back(index);
    if (machine(endpoint.machine).put_on(endpoint.device, COSTAR_MEDIUM_CAN)) bus.expect_to_join(node);
  }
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
  events_.schedule(next_quantum(now_, quantum_), to.machine, std::move(change));
}

void World::apply(const HostEvent::RegisterChange& change) {
  Machine& machine = this->machine(change.to.machine);
  const auto& values = machine.devices().get<Registers>(change.to.device).values;
  const auto found = values.find(change.reg);
  const uint32_t now = found == values.end() ? 0 : found->second;
  machine.set_register(change.to.device, change.reg, (now & ~change.mask) | change.value);
}

// ── GPIO wires ────────────────────────────────────────────────────────

Time World::transit(const GpioWire& wire) const {
  if (wire.delay != 0) return wire.delay;
  const bool ahead = std::ranges::any_of(
      wire.pins, [this](const WiredPin& pin) { return machine(pin.device.machine).cpu().runs_ahead(); });
  return ahead ? quantum_ : 0;
}

void World::route_pins(Machine& sender) {
  for (const PinChange& change : sender.take_pin_changes()) {
    for (uint32_t index = 0; index < gpio_wires_.size(); ++index) {
      GpioNet& net = gpio_wires_[index];
      const auto shown = [&net] { return is_high(net.level()) ? 1u : is_low(net.level()) ? 0u : 2u; };
      const uint32_t before = shown();
      if (change.reg) {
        net.drive(sender.id(), change.device, *change.reg, change.value);
      } else {
        net.drive(sender.id(), change.device, change.drive);
      }
      gpio_changed_.push_back(index);
      const uint32_t level = shown();
      if (level != before && !net.wire().name.empty()) {
        trace_.record({change.at, sender.id(), "pin", level, std::format("{}={}", net.wire().name, "01z"[level])});
      }
      send_levels(index, change.at);
    }
  }
}

void World::send_levels(uint32_t index, Time at) {
  GpioNet& net = gpio_wires_[index];
  const GpioWire& wire = net.wire();
  const Time transit = this->transit(wire);
  const WiredPin& contacts = wire.pins[0];
  const uint64_t whose = hashed_name(machine(contacts.device.machine).name());
  for (uint32_t i = 0; i < net.told.size(); ++i) {
    const WiredPin& pin = wire.pins[i];
    if (!pin.listens) continue;
    GpioNet::Told& told = net.told[i];
    const Level level = net.level_at(i), before = told.level;
    // Only a chip's port cares whether it is a driver or a resistor.
    const bool flips = is_high(level) != is_high(before) || is_low(level) != is_low(before);
    if (level == before || (!pin.adds_itself && !flips)) continue;
    told.level = level;
    const uint64_t change = ++told.changes;
    const uint32_t to = pin.device.machine;
    const Time arrives = time_add(at, transit);
    if (arrives == kNever) continue;
    events_.schedule(arrives, to, HostEvent::PinLevel{index, i, level, false, change});

    std::vector<Time> edges(flips ? 2 * size_t{wire.bounce.edges} : 0);
    for (size_t edge = 0; edge < edges.size(); ++edge) {
      edges[edge] = 1 + hashed({wire.bounce.seed, whose, hashed_name(contacts.device.device), contacts.number, change, edge}) %
                            wire.bounce.time;
    }
    std::ranges::sort(edges);
    for (size_t edge = 0; edge < edges.size(); ++edge) {
      const Level contact = edge % 2 == 0 ? before : level;
      events_.schedule(time_add(arrives, edges[edge]), to, HostEvent::PinLevel{index, i, contact, true, change});
    }
  }
}

void World::apply(const HostEvent::PinLevel& event) {
  GpioNet& net = gpio_wires_[event.wire];
  const WiredPin& pin = net.wire().pins[event.pin];
  GpioNet::Told& told = net.told[event.pin];
  if (event.bounce && event.change < told.arrived) return;  // the contacts moved on
  told.arrived = std::max(told.arrived, event.change);
  Machine& machine = this->machine(pin.device.machine);
  const uint32_t high = is_high(event.level) ? 1 : 0;
  switch (pin.kind) {
    case WiredPin::Kind::Reset: return machine.set_reset_pin(is_low(event.level));
    case WiredPin::Kind::Register: return machine.set_register(pin.device.device, pin.number, high);
    case WiredPin::Kind::Pin: break;
  }
  const Device& port = *machine.devices().at(machine.devices().find(pin.device.device));
  if (port.pins != 0) {
    machine.set_register(port.name, port.first_pin_register + pin.number, static_cast<uint32_t>(event.level));
  } else {
    apply(HostEvent::RegisterChange{pin.device, COSTAR_GPIO_INPUTS, 1u << pin.number, high << pin.number});
  }
}

// Once all that happens at an instant did: a pin may hand its wire over to
// another then.
void World::record_contentions() {
  for (const uint32_t index : gpio_changed_) {
    GpioNet& net = gpio_wires_[index];
    std::optional<std::string> drivers =
        net.contention([this](uint32_t id) { return machine(id).name().empty() ? "m" + std::to_string(id) : machine(id).name(); });
    if (drivers && !net.contended) {
      const std::string& name = net.wire().name;
      trace_.record({now_, net.wire().pins[0].device.machine, "contention", 0,
                     (name.empty() ? "" : name + ": ") + std::move(*drivers)});
    }
    net.contended = drivers.has_value();
  }
  gpio_changed_.clear();
}

// ── CAN buses ─────────────────────────────────────────────────────────

void World::route_can(const Endpoint& from, const Frame& frame, uint32_t flags, Time sent) {
  for (uint32_t index = 0; index < can_buses_.size(); ++index) {
    CanBus& bus = can_buses_[index];
    const std::vector<Endpoint>& nodes = bus.wire().endpoints;
    const auto node = std::ranges::find(nodes, from);
    if (node == nodes.end()) continue;
    bus.hear(static_cast<size_t>(node - nodes.begin()), frame, flags, sent);
    follow_up(index);
  }
}

void World::follow_up(uint32_t index) {
  CanBus& bus = can_buses_[index];
  for (Delivery& delivery : bus.take_deliveries()) {
    const Time at = delivery.at;
    const uint32_t to = delivery.to.machine;
    events_.schedule(at, to, std::move(delivery));
  }
  const Time next = bus.next();
  if (next == can_steps_[index]) return;
  can_steps_[index] = next;
  // Not for every machine: one that has nothing to do with the bus, or heard of
  // nothing on it yet, may be further.
  if (next != kNever) events_.schedule(next, kNoMachine, HostEvent::CanStep{index});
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
    Time reached;
    do {
      reached = advance_to_breakpoint(id, stop.address, after(stop.at), stop.steps);
    } while (reached == stop.at && steps_ == stop.steps && machine(id).cpu().present_core() != stop.core);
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
  const Time reached = advance_to_breakpoint(id, address, limit);
  if (reached == limit) {
    run_until(until);  // time only
    return false;
  }
  if (reached > 0) now_ = std::max(now_, reached - 1);
  ahead_to_ = std::max(ahead_to_, reached);
  trace_.release(ahead_to_);
  stop_ = {.machine = id, .core = machine(id).cpu().present_core(), .address = address, .steps = steps_, .at = reached};
  return true;
}

Time World::advance_to_breakpoint(uint32_t id, uint64_t address, Time limit, uint64_t count) {
  Cpu& cpu = machine(id).cpu();
  cpu.set_breakpoint(address, true);
  cpu.pass_breakpoint();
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
    if (machine.has_outbox() || machine.has_pin_changes()) senders_.push_back(id);
    const Time next = machine.next_event();
    many ? instants_.set_leaf(id, next) : instants_.set(id, next);
  }
  if (many) instants_.rebuild();
  // A model that had its turn may have been handed another frame by a later
  // one: it answers in another step, at this same time.
  for (const size_t index : models_waiting_) touched_.add(models_[index].first.machine);
  for (const uint32_t id : senders_) route_outputs(*machines_[id]);
  if (!gpio_changed_.empty()) record_contentions();
}

void World::run_due_events() {
  while (events_.next_time() <= now_) {
    HostEvent event = events_.take_next();
    catch_up(event.machine);
    if (auto* action = std::get_if<HostEvent::Action>(&event.what)) {
      action->run();
    } else if (auto* delivery = std::get_if<Delivery>(&event.what)) {
      machine(delivery->to.machine).deliver(delivery->to.device, std::move(delivery->frame), delivery->flags);
    } else if (const auto* timer = std::get_if<HostEvent::ModelTimer>(&event.what)) {
      models_[timer->model].second->wake(timer->part, timer->timer, timer->start, *this);
    } else if (const auto* change = std::get_if<HostEvent::RegisterChange>(&event.what)) {
      apply(*change);
    } else if (const auto* level = std::get_if<HostEvent::PinLevel>(&event.what)) {
      apply(*level);
    } else if (const auto* turn = std::get_if<HostEvent::CanStep>(&event.what)) {
      if (can_steps_[turn->bus] != event.at) continue;  // its plans changed
      can_steps_[turn->bus] = kNever;
      can_buses_[turn->bus].step(event.at);
      follow_up(turn->bus);
    } else {
      const uint32_t index = std::get<HostEvent::PlantStep>(event.what).plant;
      plants_[index].plant->step(event.at, *this);
      const Time again = time_add(event.at, plants_[index].period);
      if (again != kNever) events_.schedule(again, kEveryMachine, HostEvent::PlantStep{index});
    }
  }
}

// `id` may be kEveryMachine, or kNoMachine.
void World::catch_up(uint32_t id) {
  if (id == kNoMachine) return;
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
    while (const std::optional<Arrived> arrived = machine(endpoint.machine).receive_flagged(endpoint.device)) {
      model->receive_flagged(arrived->frame, arrived->flags, *this);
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
  if (!gpio_changed_.empty()) record_contentions();
}

void World::route_outputs(Machine& sender) {
  if (sender.has_pin_changes()) route_pins(sender);
  if (!sender.has_outbox()) return;
  for (auto& [sent, device, frame, flags] : sender.take_outbox()) {
    const Endpoint from{sender.id(), device};
    for (auto& [endpoint, link] : bridges_) {
      if (endpoint == from) link->send(frame);
    }
    if (!can_buses_.empty()) route_can(from, frame, flags, sent);
    if (from.machine >= wires_on_.size()) continue;
    for (const size_t index : wires_on_[from.machine]) {
      Wire& wire = wires_[index];
      if (!wire.attaches(from)) continue;
      size_t lost = 0;
      std::optional<std::vector<Delivery>> deliveries = wire.transmit(from, frame, sent, flags, &lost);
      if (!deliveries) {
        trace_.record({sent, from.machine, "drop", static_cast<uint32_t>(frame.size()), device});
        continue;
      }
      if (lost > 0) trace_.record({sent, from.machine, "drop", static_cast<uint32_t>(lost), device});
      const Time transit = wire.shortest_transit();
      for (Delivery& delivery : *deliveries) {
        const uint32_t to = delivery.to.machine;
        // Never before the horizons that count on this wire, whoever it goes
        // to (its answer may go on to a machine that runs ahead): an empty
        // frame is faster than one of a byte.
        if (runs_ahead()) delivery.at = std::max(delivery.at, time_add(sent, transit));
        if (transit == 0 && machine(to).cpu().runs_ahead()) delivery.at = std::max(delivery.at, next_quantum(sent, wire.quantum));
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

Time World::next_quantum(Time sent, Time quantum) const {
  quantum = std::min(quantum, quantum_);
  const Time quanta = sent / quantum + 1;
  return quanta > kNever / quantum ? kNever : quanta * quantum;
}

Time World::first_quantum(uint32_t id, Time sent) const {
  Time first = next_quantum(sent, quantum_);
  if (id >= wires_on_.size()) return first;
  for (const size_t index : wires_on_[id]) {
    const Wire& wire = wires_[index];
    if (wire.quantum < quantum_ && wire.shortest_transit() == 0) first = std::min(first, next_quantum(sent, wire.quantum));
  }
  return first;
}

// Nothing outside `id` can reach it before this, so it can execute
// everything that starts earlier.  Later than `at`, before which nothing is
// left to happen.
Time World::horizon_of(uint32_t id, Time at, Time limit) {
  std::optional<std::vector<Influence>>& influences = influences_[id];
  if (!influences) {
    std::vector<Path> paths;
    for (const CanBus& bus : can_buses_) {
      for (const Endpoint& from : bus.wire().endpoints) {
        for (const Endpoint& to : bus.wire().endpoints) paths.push_back({from.machine, to.machine, bus.shortest_transit()});
      }
    }
    for (const GpioNet& net : gpio_wires_) {
      const std::vector<WiredPin>& pins = net.wire().pins;
      for (size_t from = 0; from < pins.size(); ++from) {
        for (size_t to = 0; to < pins.size(); ++to) {
          if (net.reaches(from, to)) paths.push_back({pins[from].device.machine, pins[to].device.machine, transit(net.wire())});
        }
      }
    }
    influences = influences_on(id, machines_.size(), wires_, touches_, paths);
  }
  Time horizon = std::min({limit, time_add(at, kLongestSlice), events_.next_for_every(), next_for(id)});
  for (const auto& [other, at_once, delay] : *influences) {
    // Its own acts come back only after it sent something, and it stops then.
    const bool answers_only = other == id && machines_[id]->cpu().stops_to_send();
    const Time act = answers_only ? ahead_sends_.of(id) : next_act(other);
    if (act == kNever) continue;
    const Time soonest = std::max(act, at);
    if (at_once) horizon = std::min(horizon, first_quantum(id, soonest));
    horizon = std::min(horizon, time_add(soonest, delay));
  }
  return horizon;
}

// What a bus tells its nodes, it does at a turn or later.
Time World::next_for(uint32_t id) const {
  Time next = events_.next_for(id);
  if (id >= can_on_.size()) return next;
  for (const uint32_t bus : can_on_[id]) next = std::min(next, can_steps_[bus]);
  return next;
}

Time World::next_act(uint32_t id) const {
  return std::min({instants_.of(id), ahead_times_.of(id), ahead_sends_.of(id), next_for(id)});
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
    bool frames_wait = machine.has_outbox() || machine.has_pin_changes();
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
    io(wire.sent_by);
  }
  for (GpioNet& net : gpio_wires_) net.state(io);
  for (CanBus& bus : can_buses_) bus.state(io);
  io(can_steps_);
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
      io(delivery.at, delivery.to.machine, delivery.to.device, delivery.frame, delivery.flags);
    } else if (kind == 2) {
      if (io.restoring()) event.what = HostEvent::PlantStep{};
      io(std::get<HostEvent::PlantStep>(event.what).plant);
    } else if (kind == 3) {
      if (io.restoring()) event.what = HostEvent::ModelTimer{};
      auto& timer = std::get<HostEvent::ModelTimer>(event.what);
      io(timer.model, timer.part, timer.timer, timer.start);
    } else if (kind == 5) {
      if (io.restoring()) event.what = HostEvent::PinLevel{};
      auto& level = std::get<HostEvent::PinLevel>(event.what);
      io(level.wire, level.pin, level.level, level.bounce, level.change);
    } else if (kind == 6) {
      if (io.restoring()) event.what = HostEvent::CanStep{};
      io(std::get<HostEvent::CanStep>(event.what).bus);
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
