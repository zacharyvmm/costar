#include "costar/target/system.hpp"

#include <algorithm>
#include <format>
#include <iterator>
#include <numeric>
#include <stdexcept>
#include <utility>

#include "costar/target/part_chip.hpp"

namespace costar::target {

namespace {

constexpr uint64_t kNsPerSecond = 1'000'000'000;

template <class Types>
const auto& factory(const Types& types, const std::string& type, std::string_view what) {
  const auto it = types.find(type);
  if (it == types.end()) throw std::invalid_argument(std::format("board: no {} type \"{}\"", what, type));
  return it->second;
}

}  // namespace

System::System(const BoardSpec& board, const ElfImage& firmware, Outside& outside, Time now,
               const Catalog& types, const Contents& kept)
    : outside_(outside), serial_(board.serial), several_(!board.other_cores.empty()), firmware_(firmware),
      unmodelled_(*this, board, firmware_, [this] { return core_->pc(); }),
      hz_(board.core.hz), base_time_(now), quantum_(board.quantum), reached_(now) {
  if (hz_ == 0 || hz_ > 10 * kNsPerSecond) throw std::invalid_argument("board: the core's clock must be 1 Hz to 10 GHz");
  if (!board.other_cores.empty()) sharing_ = std::make_unique<Sharing>(/*strict=*/quantum_ <= 1);
  add_core(board.core, bus_);
  for (const CoreSpec& spec : board.other_cores) add_core(spec, *other_buses_.emplace_back(std::make_unique<Bus>()));
  for (const MemorySpec& m : board.memories) {
    const std::vector<unsigned> viewers = all_or(m.cores);
    Bus& first = bus(viewers.front());
    first.add_memory(m.name, m.base, m.size, m.writable, m.writable ? 0 : m.erased);
    for (const unsigned other : std::span(viewers).subspan(1)) bus(other).add_memory(first.memories().back());
  }
  for (const AliasSpec& a : board.aliases) {
    for (const unsigned viewer : all_or(a.cores)) bus(viewer).map_alias(a.base, a.target, a.size);
  }
  for (const ElfImage::Segment& segment : firmware_.segments) {
    // Two cores may have different memories there: each gets it.
    bool loaded = false;
    for (Lane& lane : lanes_) {
      const bool fits = lane.bus->is_memory(segment.address, segment.bytes.size());
      loaded |= fits && lane.bus->load(segment.address, segment.bytes);
    }
    if (!loaded) {
      throw std::runtime_error(std::format("firmware: {} bytes at 0x{:08x} are outside {}'s memory",
                                           segment.bytes.size(), segment.address, board.name));
    }
  }
  for (const auto& [name, bytes] : kept) {
    Bus::Memory* const into = memory(name);
    if (into == nullptr || bytes.size() != into->bytes.size()) throw std::runtime_error("board: no memory like the \"" + name + "\" that was kept");
    std::ranges::copy(bytes, into->bytes.begin());
  }
  for (Lane& lane : lanes_) lane.core = factory(types.cores, lane.spec.type, "core")(*this, *lane.bus, lane.spec);
  core_ = lanes_.front().core.get();
  for (const PeripheralSpec& spec : board.peripherals) {
    if (find(spec.name) != nullptr) throw std::invalid_argument("board: two peripherals are named " + spec.name);
    Chip* chip = this;
    if (!spec.cores.empty() || !spec.irq_cores.empty()) {
      const std::vector<unsigned> irq_cores = all_or(spec.irq_cores.empty() ? spec.cores : spec.irq_cores);
      const unsigned owner = all_or(spec.cores).front();
      chip = part_chips_.emplace_back(std::make_unique<PartChip>(*this, owner, irq_cores)).get();
    }
    auto peripheral = factory(types.peripherals, spec.type, "peripheral")(*chip, spec);
    // These only say that nothing models them.
    const bool a_gap = spec.type.ends_with("-not-modelled") && board.unmodelled != Unmodelled::Stop;
    if (!a_gap) {
      for (const unsigned viewer : all_or(spec.cores)) bus(viewer).add_peripheral(spec.base, spec.size, *peripheral);
    }
    parts_.push_back({std::move(peripheral)});
  }
  if (board.svd != nullptr || board.unmodelled != Unmodelled::Stop) {
    for (Lane& lane : lanes_) lane.bus->set_elsewhere(&unmodelled_);
  }
  reset();
}

System::~System() = default;

System::Lane& System::add_core(const CoreSpec& spec, Bus& bus) {
  if (spec.hz == 0 || spec.hz > 10 * kNsPerSecond) throw std::invalid_argument("board: a core's clock must be 1 Hz to 10 GHz");
  const auto number = static_cast<unsigned>(lanes_.size());
  if (sharing_ != nullptr) bus.share(*sharing_, number);
  const std::string name = spec.name.empty() ? std::format("core{}", number) : spec.name;
  return lanes_.emplace_back(Lane{.core = nullptr, .bus = &bus, .name = name, .spec = spec,
                                  .clock = {.hz = spec.hz, .base_time = base_time_},
                                  .observers = std::make_unique<Observers>()});
}

Bus::Memory* System::memory(std::string_view name) const {
  for (const Lane& lane : lanes_) {
    if (Bus::Memory* const found = lane.bus->memory(name)) return found;
  }
  return nullptr;
}

std::vector<unsigned> System::all_or(const CoreList& cores) const {
  if (!cores.empty()) return cores;
  std::vector<unsigned> all(lanes_.size());
  std::iota(all.begin(), all.end(), 0u);
  return all;
}

void System::use(std::shared_ptr<translate::Translation> translation) {
  translation_ = lanes_.front().translation = std::move(translation);
  // It is made for one kind of core.
  const auto kind = [](const Lane& lane) {
    const auto translator = lane.core->translator();
    return translator == nullptr ? std::string() : translator->configuration();
  };
  for (Lane& lane : lanes_) {
    const bool same = &lane == &lanes_.front() || kind(lane) == kind(lanes_.front());
    lane.translation = same ? lanes_.front().translation : nullptr;
    lane.translations = 0;
  }
  translation_ = lanes_[present_].translation;
}

// ── Time ──────────────────────────────────────────────────────────────

Time System::time_at(const Clock& clock, uint64_t cycles) {
  const uint64_t passed = cycles - clock.base_cycles;
  const Time seconds = passed / clock.hz * kNsPerSecond;
  return clock.base_time + seconds + passed % clock.hz * kNsPerSecond / clock.hz;
}

uint64_t System::cycles_until(const Clock& clock, uint64_t cycles, Time at) {
  if (at == kNever) return UINT64_MAX;
  if (at <= clock.base_time) return 0;
  // The first cycle whose time, rounded down to a nanosecond, is `at` or later.
  const Time wait = at - clock.base_time;
  const uint64_t rest = wait % kNsPerSecond * clock.hz;
  const uint64_t target =
      clock.base_cycles + wait / kNsPerSecond * clock.hz + (rest + kNsPerSecond - 1) / kNsPerSecond;
  return target > cycles ? target - cycles : 0;
}

// Measure time from now(), as the clock is about to change.
void System::rebase() {
  base_time_ = now();
  base_cycles_ = core_->cycles();
}

Time System::now() const { return several() ? chip_time() : time_at(core_->cycles()); }

Time System::next_event() const {
  if (stopped()) return kNever;
  if (several()) return next_event_of_several();
  const uint64_t idle = idle_cycles();
  if (idle == 0 || reset_requested_) return now();
  const Time wakes = idle == UINT64_MAX ? kNever : time_at(core_->cycles() + idle);
  return std::max(now(), std::min(wakes, next_deadline_));
}

// ── Running ───────────────────────────────────────────────────────────

System::Stop System::run(Time horizon) {
  for (;;) {
    const Stop stop = run_awake(horizon);
    if (stop != Stop::Asleep) return stop;
    if (several()) {
      if (horizon != kNever) reached_ = std::max(reached_, horizon);
      return Stop::Horizon;
    }
    const uint64_t pause = pause_at_ == kNoPause ? kNoPause : pause_at_ - cycles();
    const uint64_t wait = std::min({idle_cycles(), cycles_until(horizon), pause});
    if (wait == UINT64_MAX) return Stop::Horizon;  // nothing will ever happen by itself
    core_->skip(wait);
  }
}

System::Stop System::run_awake(Time horizon) {
  horizon_ = horizon;
  stands();  // the outside may have started DMA
  if (several()) return run_several(horizon);
  sent_ = false;
  while (!stopped()) {
    if (reset_requested_) reset();
    follow_sleep();
    run_deadlines();
    follow_sleep();  // what was due may have woken it: its clock has to run before it does
    if (stopped()) break;
    if (reset_requested_) continue;  // by a watchdog: before the core does anything more, or sleeps on
    if (sent_) return Stop::Sent;
    if (now() >= horizon) return Stop::Horizon;
    const uint64_t cycle = cycles();
    if (cycle >= pause_at_) return Stop::Paused;
    if (!resumes()) {
      if (stopped()) break;
      return Stop::Breakpoint;
    }

    const uint64_t budget = std::min(cycles_until(std::min(horizon, next_deadline_)), pause_at_ - cycle);
    if (const uint64_t idle = idle_cycles(); idle > 0) {
      if (next_event() >= horizon) return Stop::Asleep;
      core_->skip(std::min(idle, budget));
      continue;
    }
    run_core(budget);
    if (stops_here()) return Stop::Breakpoint;
  }
  return Stop::Stopped;
}

// A piece at a time while there may be translated code soon, or more of it.
// None of this can be seen in what the core does.
void System::run_core(uint64_t budget) {
  if (translation_ == nullptr) return core_->run(budget);
  const bool pending = translation_->pending();  // before the next line: there may be a last one
  if (const unsigned made = translation_->made(); made != std::exchange(lanes_[present_].translations, made)) {
    core_->use(translation_->poll(0));
  }
  if (!pending) {
    translation_ = nullptr;
    return core_->run(budget);
  }

  const bool samples = translation_->wants_samples();
  const uint64_t piece = samples ? 9'973 : 200'000;  // a prime, so as not to be in step with a loop
  if (until_report_ == 0 || until_report_ > piece) until_report_ = piece;
  const auto executed = [&] { return core_->cycles() - core_->skipped(); };
  const uint64_t before = executed();
  // A core that is ahead has this one run until the epoch ends, however long:
  // finish_epoch() counts on it.
  core_->run(ahead_ ? budget : std::min(budget, until_report_));
  until_report_ -= std::min(until_report_, executed() - before);
  if (until_report_ != 0) return;
  if (samples) translation_->sample(core_->pc());
  translation_->poll(piece);
}

void System::run_deadlines() {
  while (next_deadline_ <= now()) {
    // Board order among peripherals due together.
    Part& due = *std::ranges::find(parts_, next_deadline_, &Part::deadline);
    due.deadline = kNever;
    find_next_deadline();
    due.peripheral->on_time();
    stands();
  }
}

void System::follow_sleep() {
  if (core_->sleeps_deeply() == deeply_asleep_) return;
  deeply_asleep_ = !deeply_asleep_;
  for (Part& part : parts_) part.peripheral->core_sleeps(deeply_asleep_);
}

void System::find_next_deadline() {
  next_deadline_ = kNever;
  for (const Part& part : parts_) next_deadline_ = std::min(next_deadline_, part.deadline);
}

void System::reset() {
  if (several()) return reset_several();
  reset_requested_ = lanes_[0].stands = false;
  rebase();
  for (Part& part : parts_) part.peripheral->before_chip_reset();
  for (Part& part : parts_) part.deadline = kNever;
  next_deadline_ = kNever;
  for (Part& part : parts_) part.peripheral->reset();
  unmodelled_.reset();
  // Last: it reads the reset vector through what the parts just put at address 0.
  cycles_before_reset_ += core_->cycles();
  core_->reset(firmware_.entry);
  cycles_before_reset_ -= core_->cycles();  // a core may go on counting
  base_cycles_ = core_->cycles();
  deeply_asleep_ = false;
}

// ── Stops and observers ───────────────────────────────────────────────

void System::set_breakpoint(uint32_t address, bool on, StopOf whose) {
  uint8_t& bits = breakpoints_[address];
  const uint8_t before = bits, bit = static_cast<uint8_t>(whose);
  bits = static_cast<uint8_t>(on ? bits | bit : bits & ~bit);
  const bool changes = (before != 0) != (bits != 0);
  for (Lane& lane : lanes_) {
    if (changes) lane.core->set_breakpoint(address, bits != 0);
  }
  if (bits == 0) breakpoints_.erase(address);
}

bool System::set_watchpoint(uint32_t address, uint32_t size, Core::Watch kind, bool on, StopOf whose) {
  const Watched watched{address, size, kind};
  const auto known = watches_.find(watched);
  const uint8_t before = known == watches_.end() ? 0 : known->second, bit = static_cast<uint8_t>(whose);
  const auto bits = static_cast<uint8_t>(on ? before | bit : before & ~bit);
  const bool changes = (before != 0) != (bits != 0);
  for (Lane& lane : lanes_) {
    if (changes && !lane.core->set_watchpoint(address, size, kind, on)) return false;
  }
  if (bits != 0) watches_[watched] = bits;
  if (bits == 0) watches_.erase(watched);
  return true;
}

bool System::debugger_stops(size_t index) const {
  const Core& core = *lanes_[index].core;
  if (!core.watched().empty()) {
    return std::ranges::any_of(watches_, [&](const auto& watch) {
      const auto& [w, owners] = watch;
      if ((owners & static_cast<uint8_t>(StopOf::Debugger)) == 0) return false;
      return std::ranges::any_of(core.watched(), [&w](const Core::Touch& a) { return a.touches(w.address, w.size, w.kind); });
    });
  }
  const auto found = breakpoints_.find(core.pc());
  return found != breakpoints_.end() && (found->second & static_cast<uint8_t>(StopOf::Debugger)) != 0;
}

bool System::comes_to_stop() {
  const bool stops = core_->at_breakpoint() && !stopped() && (stop_handler_ == nullptr || !stop_handler_->goes_on(present_));
  stands();
  lanes_[present_].stands = stops && core_->watched().empty();
  return stops;
}

bool System::leaves_stop() {
  bool& stands_there = lanes_[present_].stands;
  stands_there = false;
  if (stop_handler_ == nullptr) return true;
  const bool goes_on = stop_handler_->resumes(present_);
  stands();
  if (stopped()) return false;
  stands_there = !goes_on;
  return goes_on;
}

void System::pass_breakpoints() {
  for (Lane& lane : lanes_) {
    if (lane.stands) lane.core->pass_breakpoint();
  }
}

void System::observe_exceptions(ExceptionObserver& observer, bool on, size_t core) {
  Observers& observers = *lanes_[core].observers;
  std::erase(observers.all, &observer);
  if (on) observers.all.push_back(&observer);
  lanes_[core].core->observe_exceptions(observers.all.empty() ? nullptr : &observers);
}

void System::hold_in_reset(bool held) {
  if (held == held_) return;
  held_ = held;
  if (stopped()) return;
  if (!held) {
    if (several()) start_cores();
    return;
  }
  for (Part& part : parts_) part.peripheral->reset_pin_low();
  reset();
}

// ── The outside ───────────────────────────────────────────────────────

std::vector<DeviceSpec> System::devices() const {
  std::vector<DeviceSpec> all;
  for (const Part& part : parts_) std::ranges::move(part.peripheral->devices(), std::back_inserter(all));
  return all;
}

Peripheral& System::owner_of(std::string_view device) const {
  for (const Part& part : parts_) {
    for (const DeviceSpec& spec : part.peripheral->devices()) {
      if (spec.name == device) return *part.peripheral;
    }
  }
  throw std::invalid_argument("no peripheral has device " + std::string(device));
}

void System::receive(std::string_view device, Frame frame, uint32_t flags) {
  Peripheral& owner = owner_of(device);
  flags == 0 ? owner.receive(device, std::move(frame)) : owner.receive_flagged(device, std::move(frame), flags);
}

void System::input(std::string_view device, uint32_t reg, uint32_t value) { owner_of(device).input(device, reg, value); }

Peripheral* System::find(std::string_view name) {
  const auto it = std::ranges::find_if(parts_, [&](const Part& part) { return part.peripheral->name() == name; });
  return it == parts_.end() ? nullptr : it->peripheral.get();
}

// ── Chip ──────────────────────────────────────────────────────────────

void System::set_irq(unsigned line, bool level) {
  if (!several()) return core_->set_irq(line, level);
  for (unsigned core = 0; core < lanes_.size(); ++core) set_irq_of(core, line, level);
}

Time System::undisturbed_until() const {
  const Time now = this->now();
  if (sent_ || reset_requested_ || stopped() || pause_at_ != kNoPause) return now;
  Time until = std::min({horizon_, next_deadline_, epoch_ends_});
  if (several()) {
    until = std::min(until, due(first_due()));
  } else if (const uint64_t idle = idle_cycles(); idle != UINT64_MAX) {
    until = std::min(until, time_at(core_->cycles() + idle));
  }
  return std::max(until, now);
}

// Only for the one whose deadline is next, and only while the others do nothing: what
// it does early is then seen by nobody.
void System::work_beside(const Waiter& waiter) {
  if (next_deadline_ == kNever) return;  // as with no parts at all
  const Part& worker = parts_[last_scheduled_];
  if (worker.deadline != next_deadline_ || !worker.peripheral->works_ahead()) return;
  if (sent_ || reset_requested_ || stopped() || pause_at_ != kNoPause || epoch_ends_ != kNever) return;
  Time until = horizon_;
  for (const Part& part : parts_) {
    if (&part != &worker) until = std::min(until, part.deadline);
  }
  for (size_t lane = 0; lane < lanes_.size(); ++lane) {
    if (lane != present_) until = std::min(until, due(lane));
  }
  if (until <= next_deadline_) return;
  until = std::min(until, time_at(core_->cycles() + waiter.cycles()));
  if (until <= next_deadline_) return;

  Ahead ahead{.until = until, .registers = {}, .uses = {}};
  const Bus& bus = *lanes_[present_].bus;
  for (const uint32_t address : waiter.registers()) {
    if (const auto offset = bus.offset_in(*worker.peripheral, address)) ahead.registers.push_back(*offset);
  }
  ahead.uses = [&](uint32_t address, uint32_t size) {
    for (uint64_t at = address; at < uint64_t{address} + size; at = (at / Bus::kPageSize + 1) * Bus::kPageSize) {
      const auto part = static_cast<uint32_t>(std::min<uint64_t>(uint64_t{address} + size, (at / Bus::kPageSize + 1) * Bus::kPageSize) - at);
      const uint8_t* const memory = bus.fetch(static_cast<uint32_t>(at), part);
      if (memory == nullptr || waiter.uses(memory, part)) return true;
    }
    return false;
  };
  worker.peripheral->work_ahead(ahead);
}

void System::schedule(Peripheral& peripheral, Time at) {
  const Time before = std::exchange(part_of(peripheral).deadline, at);
  if (at == before) return;
  if (at < next_deadline_) {
    next_deadline_ = at;
    core_->request_stop();  // its budget reaches past the new deadline
  } else if (before == next_deadline_) {
    find_next_deadline();
  }
}

System::Part& System::part_of(const Peripheral& peripheral) {
  const auto is_it = [&](const Part& part) { return part.peripheral.get() == &peripheral; };
  if (last_scheduled_ >= parts_.size() || !is_it(parts_[last_scheduled_])) {
    const auto part = std::ranges::find_if(parts_, is_it);
    if (part == parts_.end()) throw std::logic_error(peripheral.name() + ": schedule() before the board is built");
    last_scheduled_ = static_cast<size_t>(part - parts_.begin());
  }
  return parts_[last_scheduled_];
}

void System::map_alias(uint32_t base, uint32_t target, uint32_t size) {
  for (uint32_t lane = 0; lane < lanes_.size(); ++lane) show_alias(lane, base, target, size);
}

const uint8_t* System::memory_for(size_t lane, uint32_t address, uint32_t size, bool write) const {
  const Bus& bus = *lanes_[lane].bus;
  return write ? bus.stored(address, size) : bus.fetch(address, size);
}

bool System::read_for_dma(size_t lane, uint32_t address, std::span<uint8_t> to) {
  Bus& bus = *lanes_[lane].bus;
  if (several() && !bus.free_for_dma(address, static_cast<uint32_t>(to.size()), /*write=*/false)) dma_race(address);
  tell_caches(bus, address, static_cast<uint32_t>(to.size()), /*write=*/false);
  if (bus.read_block(address, to)) {
    show_programmed(address, to);
    return true;
  }
  uint32_t value = 0;
  if (to.size() > 4) return false;
  in_dma_ = true;
  const bool answered = bus.read(address, static_cast<unsigned>(to.size()), value);
  in_dma_ = false;
  if (!answered) return false;
  for (size_t i = 0; i < to.size(); ++i) to[i] = static_cast<uint8_t>(value >> (8 * i));
  return true;
}

bool System::write_for_dma(size_t lane, uint32_t address, std::span<const uint8_t> from) {
  Bus& bus = *lanes_[lane].bus;
  if (several() && !bus.free_for_dma(address, static_cast<uint32_t>(from.size()), /*write=*/true)) dma_race(address);
  tell_caches(bus, address, static_cast<uint32_t>(from.size()), /*write=*/true);
  if (bus.write_block(address, from)) return true;
  if (from.size() > 4) return false;
  uint32_t value = 0;
  for (size_t i = 0; i < from.size(); ++i) value |= static_cast<uint32_t>(from[i]) << (8 * i);
  in_dma_ = true;
  const bool answered = bus.write(address, static_cast<unsigned>(from.size()), value);
  in_dma_ = false;
  return answered;
}

// Those cores that see the same memory there may have it in a cache.
void System::tell_caches(const Bus& bus, uint32_t address, uint32_t size, bool write) {
  for (Lane& lane : lanes_) {
    if (lane.bus == &bus || &bus == &bus_) lane.core->dma_accessed(address, size, write);
  }
}

void System::send_event() {
  if (!several()) return core_->receive_event();
  for (unsigned core = 0; core < lanes_.size(); ++core) influence({Influence::Kind::Event, core, 0, false});
}

void System::set_core_clock(uint64_t hz) {
  if (hz > 10 * kNsPerSecond || (hz == 0 && several())) return unsupported(std::format("a core clock of {} Hz", hz));
  if (several()) {
    for (unsigned core = 0; core < lanes_.size(); ++core) influence({Influence::Kind::Clock, core, hz, false});
    return;
  }
  if ((hz == 0) != clock_stopped_) {
    clock_stopped_ = !clock_stopped_;
    core_->stop_timers(clock_stopped_);
  }
  if (hz == hz_ || hz == 0) return;
  rebase();
  hz_ = hz;
  core_->request_stop();  // its budget was counted at the old speed
}

void System::request_reset() {
  if (put_off({.kind = Deed::Kind::Reset})) return;
  if (running_) lanes_[present_].waits_for_epoch = epoch_ends_ != kNever;
  reset_requested_ = true;
  core_->request_stop();
}

void System::send_flagged(std::string_view device, Frame frame, uint32_t flags) {
  outside_.send_flagged(now(), device, std::move(frame), flags);
  has_sent();
}

void System::has_sent() {
  if (!std::exchange(sent_, true)) sent_at_ = now();
  core_->request_stop();
}

void System::set_output(std::string_view device, uint32_t reg, uint32_t value) {
  outside_.set_output(now(), device, reg, value);
}

void System::drive_pins(std::string_view device, const PinDrive& drive) {
  outside_.drive_pins(now(), device, drive);
  if (!outside_.pins_wired(device)) return;
  has_sent();
}

void System::trace(std::string_view label, uint32_t value, std::string text) {
  if (put_off({.kind = Deed::Kind::Trace, .value = value, .label = std::string(label), .text = text})) return;
  outside_.trace(now(), label, value, std::move(text));
}

void System::log(std::string_view text) {
  if (put_off({.kind = Deed::Kind::Log, .text = std::string(text)})) return;
  outside_.log(now(), text);
}

void System::stop(int status) {
  if (put_off({.kind = Deed::Kind::Stop, .value = static_cast<uint32_t>(status)})) return;
  if (!stopped()) {
    status_ = status;
    stopped_at_ = now();
  }
  core_->request_stop();
}

void System::unsupported(std::string message) {
  if (stopped()) return;
  std::string failure = std::format("{} (pc 0x{:08x})", message, core_->pc());
  if (put_off({.kind = Deed::Kind::Unsupported, .value = core_->pc(), .text = failure})) return;
  fail(core_->pc(), std::move(failure));
}

void System::fail(uint32_t pc, std::string failure) {
  failure_ = std::move(failure);
  trace("unsupported", pc, failure_);
  stop(1);
}

// ── Snapshots ─────────────────────────────────────────────────────────

void System::state(StateIo& io) {
  uint64_t present = stopped() ? present_ : 0;  // else it says how the run was sliced, no more
  if (several()) {
    io(present);
    select(0);
  }
  for (Lane& lane : lanes_) {
    lane.bus->state(io);
    lane.core->state(io);
  }
  unmodelled_.state(io);
  for (Part& part : parts_) {
    io(part.deadline);
    part.peripheral->state(io);
  }
  io(hz_, base_cycles_, base_time_, cycles_before_reset_, next_deadline_, sent_, reset_requested_, held_, deeply_asleep_, clock_stopped_, status_,
     stopped_at_, failure_);
  for (Lane& lane : lanes_) io(lane.stands);
  if (several()) {
    state_of_several(io);
    select(static_cast<size_t>(present));
  }
  if (!io.restoring()) return;
  for (Part& part : parts_) part.peripheral->restored();
}

std::vector<uint8_t> System::save() {
  StateIo io;
  state(io);
  return io.take();
}

void System::restore(std::span<const uint8_t> snapshot) {
  StateIo io(snapshot);
  state(io);
}

// ── A board's devices ─────────────────────────────────────────────────

namespace {

// The chip of peripherals that are only asked what devices they have.
struct NoChip final : Chip {
  Time now() const override { return 0; }
  void set_irq(unsigned, bool) override {}
  void schedule(Peripheral&, Time) override {}
  bool dma_read(uint32_t, std::span<uint8_t>) override { return false; }
  bool dma_write(uint32_t, std::span<const uint8_t>) override { return false; }
  Peripheral* find(std::string_view) override { return nullptr; }
  void set_core_clock(uint64_t) override {}
  void request_reset() override {}
  void send(std::string_view, Frame) override {}
  void set_output(std::string_view, uint32_t, uint32_t) override {}
  void trace(std::string_view, uint32_t, std::string) override {}
  void log(std::string_view) override {}
  void stop(int) override {}
  void unsupported(std::string) override {}
};

}  // namespace

std::vector<DeviceSpec> board_devices(const BoardSpec& board, const Catalog& types) {
  factory(types.cores, board.core.type, "core");  // throws if there is no such core
  for (const CoreSpec& core : board.other_cores) factory(types.cores, core.type, "core");
  NoChip chip;
  std::vector<DeviceSpec> all;
  for (const PeripheralSpec& spec : board.peripherals) {
    const auto peripheral = factory(types.peripherals, spec.type, "peripheral")(chip, spec);
    for (DeviceSpec& device : peripheral->devices()) {
      if (device.kind == DeviceKind::Memory || device.watchdog) {
        throw std::invalid_argument(std::format("board {}: {} shows {}, and a peripheral's devices are channels and registers",
                                                board.name, spec.name, device.name));
      }
      all.push_back(std::move(device));
    }
  }
  return all;
}

}  // namespace costar::target
