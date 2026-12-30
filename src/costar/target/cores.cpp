// A System with several cores: which one runs when, and what they notice of
// each other.  With one core none of this is used.
//
// The loop always goes on with what comes first in virtual time: the core that
// is furthest behind, a peripheral's deadline, or the end of the epoch.  That
// core has its turn, and may do anything.  Past the next core's time it is
// ahead, and may only go on by itself: Bus::held() stops it before it uses
// what others use, and what it does to the outside is put off.
//
// An epoch lasts while cores may be ahead: up to the next multiple of the
// quantum, or to a deadline that is known when it begins.  No core is ahead
// across its end, so what must reach a core from outside waits for that.  All
// of this is decided by times in the guest: a horizon may cut a core's run
// anywhere, and the result is the same.
#include <algorithm>
#include <format>
#include <optional>
#include <stdexcept>
#include <utility>

#include "costar/target/system.hpp"

namespace costar::target {

// ── The present core ──────────────────────────────────────────────────

void System::select(size_t lane) {
  if (lane == present_) return;
  lanes_[present_].clock = {hz_, base_cycles_, base_time_};
  lanes_[present_].translation = std::move(translation_);
  present_ = lane;
  core_ = lanes_[lane].core.get();
  translation_ = lanes_[lane].translation;
  hz_ = lanes_[lane].clock.hz;
  base_cycles_ = lanes_[lane].clock.base_cycles;
  base_time_ = lanes_[lane].clock.base_time;
}

System::Clock System::clock_of(size_t lane) const {
  return lane == present_ ? Clock{hz_, base_cycles_, base_time_} : lanes_[lane].clock;
}

void System::set_clock(size_t lane, const Clock& clock) {
  lanes_[lane].clock = clock;
  if (lane != present_) return;
  hz_ = clock.hz;
  base_cycles_ = clock.base_cycles;
  base_time_ = clock.base_time;
}

Time System::core_time(size_t lane) const {
  return several() ? time_at(clock_of(lane), lanes_[lane].core->cycles()) : now();
}

size_t System::present_core() const {
  if (!several()) return 0;
  if (stopped()) return present_;
  std::optional<size_t> stands;
  for (size_t lane = 0; lane < lanes_.size(); ++lane) {
    if (lanes_[lane].stands && (!stands || due(lane) < due(*stands))) stands = lane;
  }
  if (stands) return *stands;
  for (size_t lane = 0; lane < lanes_.size(); ++lane) {
    if (broke(lane)) return lane;
  }
  return first_due();
}

// ── What comes next ───────────────────────────────────────────────────

// When the core has something to do: kNever if only others can make it.
Time System::due(size_t number) const {
  const Lane& lane = lanes_[number];
  if (lane.in_reset) return kNever;
  const auto deed = std::ranges::find(deeds_, static_cast<uint32_t>(number), &Deed::core);
  if (deed != deeds_.end()) return deed->at;
  if (lane.waits_for_epoch) return epoch_ends_;
  const uint64_t idle = lane.core->idle_cycles();
  return idle == UINT64_MAX ? kNever : time_at(clock_of(number), lane.core->cycles() + idle);
}

size_t System::first_due() const {
  size_t first = 0;
  for (size_t lane = 1; lane < lanes_.size(); ++lane) {
    if (due(lane) < due(first)) first = lane;
  }
  return first;
}

Time System::next_event_of_several() const {
  if (reset_requested_) return reached_;
  const Time delivery = put_off_.empty() ? kNever : epoch_ends_;
  return std::max(reached_, std::min({due(first_due()), next_deadline_, delivery}));
}

bool System::awake() const {
  for (size_t lane = 0; lane < lanes_.size(); ++lane) {
    if (awake(lane)) return true;
  }
  return false;
}

// Whether nothing happens but by a timer, a peripheral's deadline or the outside.
bool System::all_asleep() const {
  return !reset_requested_ && deeds_.empty() && put_off_.empty() && !awake();
}

bool System::executes() const {
  if (!several()) return core_->idle_cycles() == 0;
  for (size_t lane = 0; lane < lanes_.size(); ++lane) {
    if (awake(lane) && !lanes_[lane].waits_for_epoch && core_time(lane) <= reached_) return true;
  }
  return false;
}

// ── Running ───────────────────────────────────────────────────────────

System::Stop System::run_several(Time horizon) {
  sent_ = false;
  while (!stopped()) {
    const bool may_reset = epoch_ends_ == kNever;
    if (reset_requested_ && may_reset) reset();
    const size_t first = first_due();
    const Time next = std::min({due(first), next_deadline_, epoch_ends_});
    if (next >= horizon) {
      const bool asleep = all_asleep();
      reached_ = std::max(reached_, asleep ? std::min(next, ran_until_) : horizon);
      return asleep ? Stop::Asleep : Stop::Horizon;
    }
    // The end of an epoch in which all went to sleep isn't an event: it may have
    // begun or not, and time stays where they did.
    if (epoch_ends_ > next || !all_asleep()) reached_ = std::max(reached_, next);
    if (epoch_ends_ <= next) {
      end_epoch();
    } else if (next_deadline_ <= next) {
      run_deadlines();
    } else {
      select(first);
      if (cycles() >= pause_at_) return Stop::Paused;
      if (!resumes()) {
        if (stopped()) break;
        return Stop::Breakpoint;
      }
      if (run_first(horizon) && stops_here()) return Stop::Breakpoint;
    }
    if (sent_ && !stopped()) return Stop::Sent;
  }
  finish_epoch();
  return Stop::Stopped;
}

// The present core has its turn: everything before its time has happened.
// Whether it has executed anything.
bool System::run_first(Time horizon) {
  const bool has_deed = std::ranges::find(deeds_, static_cast<uint32_t>(present_), &Deed::core) != deeds_.end();
  if (has_deed) return do_deed(), false;
  if (const uint64_t idle = core_->idle_cycles(); idle > 0) return core_->skip(idle), false;  // its own timer wakes it

  Time next_core = kNever;
  bool others_awake = false;
  for (size_t lane = 0; lane < lanes_.size(); ++lane) {
    if (lane == present_) continue;
    others_awake |= awake(lane);
    const Time its = due(lane);
    // At the same time, the first in board order goes first.
    next_core = std::min(next_core, present_ < lane ? time_add(its, 1) : its);
  }
  if (others_awake && quantum_ > 1 && epoch_ends_ == kNever) begin_epoch(reached_);

  const Time turn_ends = std::min({next_core, next_deadline_, epoch_ends_, horizon});
  const bool may_go_on = run_present(turn_ends, /*in_turn=*/true);
  const bool looked_at = !breakpoints_.empty() || !watches_.empty() || stop_handler_ != nullptr;
  const bool together = together_ || looked_at || pause_at_ != kNoPause;
  if (may_go_on && epoch_ends_ != kNever && !together) run_present(std::min(epoch_ends_, horizon), /*in_turn=*/false);
  return true;
}

// False: the core has stopped before, and may not go on until others have run.
bool System::run_present(Time until, bool in_turn) {
  Lane& lane = lanes_[present_];
  const uint64_t budget = std::min(cycles_until(until), pause_at_ - cycles());
  if (budget == 0) return true;
  const uint64_t before = core_->cycles();
  // A core may have run ahead privately before another core reset it. Let it
  // reach the same point in every slicing, but give it no more turns on the
  // shared bus before the reset takes effect at the end of the epoch.
  const bool resetting = in_turn && !put_off_.empty() && std::ranges::any_of(put_off_, [&](const Influence& i) {
    return i.core == present_ && i.kind == Influence::Kind::Hold;
  });
  lane.bus->start_run(in_turn && !resetting);
  running_ = true;
  ahead_ = !in_turn;
  run_core(budget);
  running_ = ahead_ = false;
  ran_until_ = std::max(ran_until_, time_at(core_->cycles()));
  const bool ended_itself = stopped() || reset_requested_ || sent_ || core_->at_breakpoint();
  if (in_turn && ended_itself) end_turn();
  const uint64_t passed = core_->cycles() - before;
  executed_ += passed;
  lane.executed += passed;
  if (lane.bus->held() == Bus::Held::Epoch || (resetting && lane.bus->held() == Bus::Held::Turn)) {
    lane.waits_for_epoch = true;
  }
  lane.bus->start_run(/*has_turn=*/true);  // for whoever uses it between runs: a debugger
  const bool changed_itself = !own_.empty();
  for (const Influence& influence : std::exchange(own_, {})) apply(influence);
  return passed == budget && !changed_itself && !sent_ && !stopped() && !reset_requested_ && awake(present_);
}

// Time goes on to where the core ended its turn itself, for whoever asks from now
// on: the reset that comes next, a hook, a debugger, the outside.  To the
// instruction that stopped the machine or sent something, as an answer may come
// before that instruction ends; else to its end, whatever the horizon.  But not
// past what others still have to do.  (A turn that only ran out needs none of
// this: the loop goes on to what comes next.)
void System::end_turn() {
  const Time ended = stopped() ? stopped_at_ : sent_ ? sent_at_ : time_at(core_->cycles());
  reached_ = std::max(reached_, std::min({ended, due(first_due()), next_deadline_, epoch_ends_}));
}

// The firmware ended while some cores may have been ahead: how far depends on
// the slices it was run in.  That mustn't show in what it leaves in memory, so
// all go on to the epoch's end, or to where they would have waited.
void System::finish_epoch() {
  if (epoch_ends_ == kNever) return;
  const size_t ended_by = present_;
  for (size_t lane = 0; lane < lanes_.size(); ++lane) {
    if (lane == ended_by || !awake(lane) || lanes_[lane].waits_for_epoch) continue;
    select(lane);
    const bool has_deed = std::ranges::find(deeds_, static_cast<uint32_t>(lane), &Deed::core) != deeds_.end();
    if (has_deed) continue;
    for (uint64_t before = UINT64_MAX; core_->cycles() != before && awake(lane) && !lanes_[lane].waits_for_epoch;) {
      before = core_->cycles();
      const size_t deeds = deeds_.size();
      run_present(epoch_ends_, /*in_turn=*/false);
      if (deeds_.size() != deeds) break;
    }
  }
  select(ended_by);
  store_programmed();
  epoch_ends_ = kNever;
  deeds_.clear();
}

// ── Epochs ────────────────────────────────────────────────────────────

void System::begin_epoch(Time from) {
  const Time quantum_ends = time_add(from - from % quantum_, quantum_);
  epoch_ends_ = std::min(quantum_ends, next_deadline_);
  sharing_->begin_epoch();
}

void System::end_epoch() {
  const Time ended = std::exchange(epoch_ends_, kNever);
  sharing_->end_epoch();
  for (size_t number = 0; number < lanes_.size(); ++number) {
    if (std::exchange(lanes_[number].waits_for_epoch, false)) stall(number, ended);
  }
  store_programmed();
  for (const Influence& influence : std::exchange(put_off_, {})) apply(influence);
}

// The core stood still, as on a bus that others use: its clock and its timers went on.
void System::stall(size_t number, Time until) {
  Core& core = *lanes_[number].core;
  const uint64_t count = cycles_until(clock_of(number), core.cycles(), until);
  bool& stalls = lanes_[number].observers->stalls;
  stalls = true;
  core.skip(count);
  stalls = false;
  executed_ += count;
}

// ── What reaches a core from outside ──────────────────────────────────

void System::set_irq_of(unsigned core, unsigned line, bool level) {
  if (!several()) return core_->set_irq(line, level);
  influence({Influence::Kind::Irq, core, line, level});
}

void System::hold_in_reset(unsigned core, bool on) {
  if (core >= lanes_.size()) throw std::logic_error("hold_in_reset: there is no such core");
  influence({on ? Influence::Kind::Hold : Influence::Kind::Release, core, 0, false});
}

void System::signal_event() {
  if (!several() || put_off({.kind = Deed::Kind::Event})) return;
  for (unsigned core = 0; core < lanes_.size(); ++core) {
    if (core != present_) influence({Influence::Kind::Event, core, 0, false});
  }
}

void System::influence(const Influence& influence) {
  const size_t core = influence.core;
  const bool itself = running_ && core == present_;
  const bool resets = influence.kind == Influence::Kind::Hold || influence.kind == Influence::Kind::Release;
  // One that sleeps isn't ahead, unless it did something in between.
  const bool was_asleep = !lanes_[core].in_reset && !awake(core) && core_time(core) <= chip_time();
  const bool may_be_ahead = epoch_ends_ != kNever && !itself && !lanes_[core].in_reset && !was_asleep;
  if (may_be_ahead) {
    put_off_.push_back(influence);
  } else if (itself && resets) {
    own_.push_back(influence);
    core_->request_stop();
  } else {
    apply(influence);
    if (running_ && !itself) core_->request_stop();  // it may have woken: whose turn is it?
  }
}

void System::apply(const Influence& influence) {
  // A core that starts reads its vectors, which may be in memory that another
  // one has for itself until the epoch ends.  What comes after that waits, too.
  const bool starts = influence.kind == Influence::Kind::Release && epoch_ends_ != kNever;
  const bool others_wait = std::ranges::find(put_off_, influence.core, &Influence::core) != put_off_.end();
  if (starts || others_wait) return put_off_.push_back(influence);

  Lane& lane = lanes_[influence.core];
  const Time now = chip_time();
  if (!lane.in_reset) bring_up(influence.core, now);
  switch (influence.kind) {
    case Influence::Kind::Irq: return lane.core->set_irq(static_cast<unsigned>(influence.value), influence.level);
    case Influence::Kind::Event:
      if (!lane.in_reset) lane.core->receive_event();
      return;
    case Influence::Kind::Clock:
      if (influence.value == clock_of(influence.core).hz) return;
      set_clock(influence.core, {influence.value, lane.core->cycles(), core_time(influence.core)});
      lane.core->request_stop();  // its budget was counted at the old speed
      return;
    case Influence::Kind::Alias:
      return lane.bus->map_alias(influence.base, static_cast<uint32_t>(influence.value), influence.size);
    case Influence::Kind::Hold: return hold(influence.core);
    case Influence::Kind::Release: {
      if (!lane.in_reset) return;
      lane.in_reset = lane.waits_for_epoch = false;
      lane.core->reset(firmware_.entry);
      set_clock(influence.core, {clock_of(influence.core).hz, lane.core->cycles(), now});
      lane.observers->released();
    }
  }
}

void System::hold(size_t number) {
  lanes_[number].stands = false;
  if (!std::exchange(lanes_[number].in_reset, true)) lanes_[number].observers->held();
}

// A core that slept until `at`: its clock went on.
void System::bring_up(size_t number, Time at) {
  Core& core = *lanes_[number].core;
  const uint64_t idle = core.idle_cycles();
  if (idle != 0) core.skip(std::min(idle, cycles_until(clock_of(number), core.cycles(), at)));
}

// ── What a core did while it was ahead ────────────────────────────────

bool System::put_off(Deed deed) {
  if (!ahead_) return false;
  deed.core = static_cast<uint32_t>(present_);
  deed.at = chip_time();
  deeds_.push_back(std::move(deed));
  core_->request_stop();
  return true;
}

void System::do_deed() {
  const auto next = std::ranges::find(deeds_, static_cast<uint32_t>(present_), &Deed::core);
  Deed deed = std::move(*next);
  deeds_.erase(next);
  switch (deed.kind) {
    case Deed::Kind::Trace: return trace(deed.label, deed.value, std::move(deed.text));
    case Deed::Kind::Log: return log(deed.text);
    case Deed::Kind::Stop: return stop(static_cast<int>(deed.value));
    case Deed::Kind::Unsupported: return fail(deed.value, std::move(deed.text));
    case Deed::Kind::Event: return signal_event();
    case Deed::Kind::Reset:
      reset_requested_ = true;
      lanes_[present_].waits_for_epoch = epoch_ends_ != kNever;
      return;
  }
}

// ── DMA ───────────────────────────────────────────────────────────────

Time System::dma_waits_until_for(size_t lane, uint32_t address, uint32_t size, bool write) {
  return epoch_ends_ == kNever || lanes_[lane].bus->free_for_dma(address, size, write) ? 0 : epoch_ends_;
}

void System::dma_race(uint32_t address) {
  unsupported(std::format("DMA at 0x{:08x}, in memory that a core which runs ahead of it may have used already: this "
                          "peripheral's model needs quantum_ns = 1",
                          address));
}

// ── Memory that a peripheral changes under the cores ──────────────────

// Reading flash needs no turn, so a core that is ahead may have read what is
// replaced now.  All of them see the new contents from the epoch's end on.
std::optional<Time> System::program_for(size_t lane, uint32_t address, std::span<const uint8_t> bytes) {
  Bus& bus = *lanes_[lane].bus;
  if (epoch_ends_ == kNever) return bus.load(address, bytes) ? std::optional(now()) : std::nullopt;
  if (!bus.is_memory(address, bytes.size())) return std::nullopt;
  programmed_.push_back({static_cast<uint32_t>(lane), address, {bytes.begin(), bytes.end()}});
  return epoch_ends_;
}

void System::store_programmed() {
  for (const Programmed& item : std::exchange(programmed_, {})) lanes_[item.lane].bus->load(item.address, item.bytes);
}

// In what was read from there.
void System::show_programmed(uint32_t address, std::span<uint8_t> in) const {
  for (const Programmed& item : programmed_) {
    for (size_t i = 0; i < in.size(); ++i) {
      const auto at = static_cast<uint32_t>(address + i - item.address);
      if (at < item.bytes.size()) in[i] = item.bytes[at];
    }
  }
}

bool System::read_memory(uint32_t address, std::span<uint8_t> to) const {
  if (!bus_.read_block(address, to)) return false;
  show_programmed(address, to);
  return true;
}

// The core that asked for it sees it at once, the others as they see an interrupt.
void System::show_alias(uint32_t lane, uint32_t base, uint32_t target, uint32_t size) {
  influence({.kind = Influence::Kind::Alias, .core = lane, .value = target, .base = base, .size = size});
}

// ── Reset, debugging and snapshots ────────────────────────────────────

void System::reset_several() {
  reset_requested_ = running_ = ahead_ = false;
  for (Lane& lane : lanes_) lane.waits_for_epoch = false;
  end_epoch();
  put_off_.clear();
  own_.clear();
  deeds_.clear();
  for (Part& part : parts_) part.peripheral->before_chip_reset();
  for (Part& part : parts_) part.deadline = kNever;
  next_deadline_ = kNever;
  for (size_t core = 0; core < lanes_.size(); ++core) hold(core);
  for (Part& part : parts_) part.peripheral->reset();
  unmodelled_.reset();
  if (!held_) start_cores();
}

// Last in a reset: they read the reset vector through what the parts have put
// at address 0.
void System::start_cores() {
  for (unsigned core = 0; core < lanes_.size(); ++core) {
    if (!lanes_[core].spec.held_in_reset) apply({Influence::Kind::Release, core, 0, false});
  }
}

// Whether it has stopped, and not only for a StopHandler, which has dealt with that.
bool System::broke(size_t lane) const {
  return lanes_[lane].core->at_breakpoint() && (stop_handler_ == nullptr || debugger_stops(lane));
}

bool System::at_breakpoint() const {
  for (size_t lane = 0; lane < lanes_.size(); ++lane) {
    if (broke(lane)) return true;
  }
  return false;
}

void System::state_of_several(StateIo& io) {
  if (!io.restoring()) lanes_[present_].clock = clock_of(present_);
  for (Lane& lane : lanes_) io(lane.clock, lane.executed, lane.in_reset, lane.waits_for_epoch);
  sharing_->state(io);
  io(executed_, reached_, ran_until_, epoch_ends_);
  put_off_.resize(io.count(put_off_.size()));
  deeds_.resize(io.count(deeds_.size()));
  programmed_.resize(io.count(programmed_.size()));
  for (Influence& item : put_off_) io(item.kind, item.core, item.value, item.level, item.base, item.size);
  for (Programmed& item : programmed_) io(item.lane, item.address, item.bytes);
  for (Deed& deed : deeds_) io(deed.kind, deed.core, deed.at, deed.value, deed.label, deed.text);
}

}  // namespace costar::target
