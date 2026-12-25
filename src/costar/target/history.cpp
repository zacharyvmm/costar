#include "costar/target/history.hpp"

#include <algorithm>

namespace costar::target {

// ── Forwards ──────────────────────────────────────────────────────────

void ReversibleTarget::begin() {
  snapshots_.clear();
  bytes_ = 0;
  take_snapshot(false);
}

System::Stop ReversibleTarget::run(Time horizon) {
  for (;;) {
    const bool due = now() >= time_add(snapshots_[snapshot_before(kNever)].at, interval_);
    if (due) take_snapshot(false);
    const Time next = std::max(now(), next_event());
    const Time stage = std::min(horizon, time_add(next, interval_));
    const System::Stop stop = advance(stage);
    if (stop != System::Stop::Horizon || now() >= horizon || stage == kNever) return stop;
  }
}

// ── Snapshots ─────────────────────────────────────────────────────────

void ReversibleTarget::take_snapshot(bool keep) {
  const auto place = std::ranges::upper_bound(snapshots_, now(), {}, &Snapshot::at);
  const auto taken = snapshots_.insert(place, {.at = now(), .keep = keep, .state = save()});
  bytes_ += taken->state.size();
  if (bytes_ > limits_.bytes) thin_out();
}

void ReversibleTarget::thin_out() {
  interval_ = time_add(interval_, interval_);
  std::vector<Snapshot> rest;
  bool drop = false;
  bytes_ = 0;
  for (Snapshot& snapshot : snapshots_) {
    const bool wanted = rest.empty() || snapshot.keep || !drop;
    drop = !drop;
    if (!wanted) continue;
    bytes_ += snapshot.state.size();
    rest.push_back(std::move(snapshot));
  }
  snapshots_ = std::move(rest);
}

// The last one taken at `at` or before.
size_t ReversibleTarget::snapshot_before(Time at) const {
  const auto after = std::ranges::upper_bound(snapshots_, at, {}, &Snapshot::at);
  return static_cast<size_t>(std::max(after - snapshots_.begin(), std::ptrdiff_t{1}) - 1);
}

void ReversibleTarget::changed() {
  forget_future();
  std::erase_if(snapshots_, [end = now()](const Snapshot& snapshot) { return snapshot.at > end; });
  bytes_ = 0;
  for (const Snapshot& snapshot : snapshots_) bytes_ += snapshot.state.size();
  take_snapshot(true);
}

// ── Backwards ─────────────────────────────────────────────────────────

bool ReversibleTarget::step_back() {
  const Time end = now();
  for (size_t index = end == 0 ? 0 : snapshot_before(end - 1);; --index) {
    if (snapshots_[index].at >= end) return false;
    index = come_closer(index, end);
    const Time from = snapshots_[index].at;
    // Look among the last instructions, then among more: one of a sleeping
    // core may be long ago.
    for (Time window = microseconds(10);; window = time_add(window, 15 * window)) {
      go_to(index);
      const bool everything = window >= end - from;
      const std::optional<Time> last = last_instruction_before(end, everything ? from : end - window);
      if (last) {
        go_to(index);
        while (now() < *last) advance(*last);
        return true;
      }
      if (everything) break;
    }
    if (index == 0) {
      go_to(0);
      return true;
    }
  }
}

// Stepping back is seldom done once: leave a snapshot not far before `end`, if
// there is room for it, for the next time.  The snapshot to start from.
size_t ReversibleTarget::come_closer(size_t index, Time end) {
  const Snapshot& snapshot = snapshots_[index];
  const bool far = end - snapshot.at > 2 * limits_.interval;
  const bool room = bytes_ + snapshot.state.size() <= limits_.bytes;
  if (!far || !room) return index;
  go_to(index);
  const Time near = end - limits_.interval;
  while (now() < near) advance(near);
  if (now() >= end) return index;
  take_snapshot(false);
  return snapshot_before(end - 1);
}

// When the last instruction before `end` began, if that was at `from` or later.
std::optional<Time> ReversibleTarget::last_instruction_before(Time end, Time from) {
  while (now() < from) advance(from);
  std::optional<Time> last;
  while (now() < end) {
    const bool awake = executes();
    if (awake) last = now();
    const Time next = awake ? now() + 1 : std::clamp(next_event(), now() + 1, end);
    while (now() < next) advance(next);
  }
  return last;
}

System::Stop ReversibleTarget::run_back() {
  Time end = now();
  for (size_t index = end == 0 ? 0 : snapshot_before(end - 1);; --index) {
    const Time from = snapshots_[index].at;
    go_to(index);
    unsigned stops = 0;
    const auto run_to_a_stop = [&] {
      while (now() < end) {
        if (advance(end) == System::Stop::Breakpoint) return now() < end;
      }
      return false;
    };
    while (run_to_a_stop()) ++stops;
    if (stops > 0) {
      go_to(index);
      while (stops-- > 0) run_to_a_stop();
      return System::Stop::Breakpoint;
    }
    if (index == 0) {
      go_to(0);
      return System::Stop::Horizon;
    }
    end = std::min(end, from + 1);  // a stop where the snapshot was taken is among the earlier ones
  }
}

// ── A system that runs alone ──────────────────────────────────────────

void History::start(System& system) {
  attach(system);
  arrivals_.clear();
  next_arrival_ = 0;
  begin();
}

std::vector<uint8_t> History::save() {
  StateIo io;
  std::vector<uint8_t> system = this->system().save();
  io(next_arrival_, effects_, system);
  return io.take();
}

void History::restore(std::span<const uint8_t> saved) {
  StateIo io(saved);
  std::vector<uint8_t> system;
  io(next_arrival_, effects_, system);
  this->system().restore(system);
}

void History::forget_future() {
  arrivals_.resize(next_arrival_);
  effects_shown_ = effects_;
}

System::Stop History::advance(Time horizon) {
  System& s = system();
  for (;;) {
    const bool more = next_arrival_ < arrivals_.size();
    const Time arrives = more ? arrivals_[next_arrival_].at : kNever;
    const System::Stop stop = s.run(std::min(horizon, arrives));
    const bool arrived = more && stop == System::Stop::Horizon && s.now() >= arrives;
    if (!arrived) return stop;
    const Arrival& arrival = arrivals_[next_arrival_++];
    if (arrival.frame) {
      s.receive(arrival.device, *arrival.frame);
    } else {
      s.input(arrival.device, arrival.reg, arrival.value);
    }
  }
}

void History::receive(std::string_view device, Frame frame) {
  arrive({.at = system().now(), .device = std::string(device), .frame = std::move(frame)});
}

void History::input(std::string_view device, uint32_t reg, uint32_t value) {
  arrive({.at = system().now(), .device = std::string(device), .frame = std::nullopt, .reg = reg, .value = value});
}

void History::arrive(Arrival arrival) {
  if (next_arrival_ < arrivals_.size()) changed();  // a different future from here on
  arrivals_.push_back(std::move(arrival));
  settle();
}

// Deliver what arrives now, after what the system does now by itself: the
// order that running through here again has.
void History::settle() {
  const Time now = system().now();
  while (next_arrival_ < arrivals_.size() && !system().stopped()) {
    if (advance(now) == System::Stop::Horizon) break;
  }
}

// ── Effects ───────────────────────────────────────────────────────────

bool History::is_new_effect() {
  if (++effects_ <= effects_shown_) return false;
  effects_shown_ = effects_;
  return true;
}

void History::send(Time at, std::string_view device, Frame frame) {
  if (is_new_effect()) outside_.send(at, device, std::move(frame));
}
void History::set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) {
  if (is_new_effect()) outside_.set_output(at, device, reg, value);
}
void History::trace(Time at, std::string_view label, uint32_t value, std::string text) {
  if (is_new_effect()) outside_.trace(at, label, value, std::move(text));
}
void History::log(Time at, std::string_view text) {
  if (is_new_effect()) outside_.log(at, text);
}

}  // namespace costar::target
