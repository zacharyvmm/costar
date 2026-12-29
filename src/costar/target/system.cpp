#include "costar/target/system.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <utility>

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
               const Catalog& types)
    : outside_(outside), serial_(board.serial), firmware_(firmware), unmodelled_(*this, board, firmware_, [this] { return core_->pc(); }),
      hz_(board.core.hz), base_time_(now) {
  if (hz_ == 0 || hz_ > 10 * kNsPerSecond) throw std::invalid_argument("board: the core's clock must be 1 Hz to 10 GHz");
  for (const MemorySpec& m : board.memories) bus_.add_memory(m.name, m.base, m.size, m.writable, m.writable ? 0 : 0xFF);
  for (const AliasSpec& a : board.aliases) bus_.map_alias(a.base, a.target, a.size);
  for (const ElfImage::Segment& segment : firmware_.segments) {
    if (!bus_.load(segment.address, segment.bytes)) {
      throw std::runtime_error(std::format("firmware: {} bytes at 0x{:08x} are outside {}'s memory",
                                           segment.bytes.size(), segment.address, board.name));
    }
  }
  core_ = factory(types.cores, board.core.type, "core")(*this, bus_, board.core);
  for (const PeripheralSpec& spec : board.peripherals) {
    if (find(spec.name) != nullptr) throw std::invalid_argument("board: two peripherals are named " + spec.name);
    auto peripheral = factory(types.peripherals, spec.type, "peripheral")(*this, spec);
    // These only say that nothing models them.
    const bool a_gap = spec.type.ends_with("-not-modelled") && board.unmodelled != Unmodelled::Stop;
    if (!a_gap) bus_.add_peripheral(spec.base, spec.size, *peripheral);
    parts_.push_back({std::move(peripheral)});
  }
  if (board.svd != nullptr || board.unmodelled != Unmodelled::Stop) bus_.set_elsewhere(&unmodelled_);
  reset();
}

System::~System() = default;

// ── Time ──────────────────────────────────────────────────────────────

Time System::time_at(uint64_t cycles) const {
  const uint64_t passed = cycles - base_cycles_;
  const Time seconds = passed / hz_ * kNsPerSecond;
  return base_time_ + seconds + passed % hz_ * kNsPerSecond / hz_;
}

uint64_t System::cycles_until(Time at) const {
  const uint64_t cycles = core_->cycles();
  if (at == kNever) return UINT64_MAX;
  if (at <= base_time_) return 0;
  // The first cycle whose time, rounded down to a nanosecond, is `at` or later.
  const Time wait = at - base_time_;
  const uint64_t rest = wait % kNsPerSecond * hz_;
  const uint64_t target = base_cycles_ + wait / kNsPerSecond * hz_ + (rest + kNsPerSecond - 1) / kNsPerSecond;
  return target > cycles ? target - cycles : 0;
}

// Measure time from now(), as the clock is about to change.
void System::rebase() {
  base_time_ = now();
  base_cycles_ = core_->cycles();
}

Time System::now() const { return time_at(core_->cycles()); }

Time System::next_event() const {
  if (stopped()) return kNever;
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
    const uint64_t pause = pause_at_ == kNoPause ? kNoPause : pause_at_ - cycles();
    const uint64_t wait = std::min({idle_cycles(), cycles_until(horizon), pause});
    if (wait == UINT64_MAX) return Stop::Horizon;  // nothing will ever happen by itself
    core_->skip(wait);
  }
}

System::Stop System::run_awake(Time horizon) {
  sent_ = false;
  while (!stopped()) {
    if (reset_requested_) reset();
    run_deadlines();
    if (stopped()) break;
    if (reset_requested_) continue;  // by a watchdog: before the core does anything more, or sleeps on
    if (sent_) return Stop::Sent;
    if (now() >= horizon) return Stop::Horizon;
    const uint64_t cycle = cycles();
    if (cycle >= pause_at_) return Stop::Paused;
    if (std::exchange(stands_, false) && stop_handler_ != nullptr) {
      const bool goes_on = stop_handler_->resumes();
      stop_handler_->stands();
      if (stopped()) break;
      stands_ = !goes_on;
      if (stands_) return Stop::Breakpoint;
    }

    const uint64_t budget = std::min(cycles_until(std::min(horizon, next_deadline_)), pause_at_ - cycle);
    if (const uint64_t idle = idle_cycles(); idle > 0) {
      if (next_event() >= horizon) return Stop::Asleep;
      core_->skip(std::min(idle, budget));
      continue;
    }
    run_core(budget);
    const bool stops = core_->at_breakpoint() && !stopped() && (stop_handler_ == nullptr || !stop_handler_->goes_on());
    if (stop_handler_ != nullptr) stop_handler_->stands();
    stands_ = stops && core_->watched().empty();
    if (stops) return Stop::Breakpoint;
  }
  return Stop::Stopped;
}

// Without translated code, a piece at a time while there may be some soon.
void System::run_core(uint64_t budget) {
  constexpr uint64_t kPiece = 10'000'000;
  if (translation_ != nullptr) {
    if (auto library = translation_->poll(0)) core_->use(std::move(library));
    else if (translation_->pending()) budget = std::min(budget, kPiece);
  }
  const uint64_t before = core_->cycles();
  core_->run(budget);
  if (translation_ == nullptr) return;
  translation_->poll(core_->cycles() - before);
  if (!translation_->pending()) translation_ = nullptr;
}

void System::run_deadlines() {
  while (next_deadline_ <= now()) {
    // Board order among peripherals due together.
    Part& due = *std::ranges::find(parts_, next_deadline_, &Part::deadline);
    due.deadline = kNever;
    find_next_deadline();
    due.peripheral->on_time();
  }
}

void System::find_next_deadline() {
  next_deadline_ = kNever;
  for (const Part& part : parts_) next_deadline_ = std::min(next_deadline_, part.deadline);
}

void System::reset() {
  reset_requested_ = stands_ = false;
  rebase();
  for (Part& part : parts_) part.deadline = kNever;
  next_deadline_ = kNever;
  for (Part& part : parts_) part.peripheral->reset();
  unmodelled_.reset();
  // Last: it reads the reset vector through what the parts just put at address 0.
  cycles_before_reset_ += core_->cycles();
  core_->reset(firmware_.entry);
  cycles_before_reset_ -= core_->cycles();  // a core may go on counting
  base_cycles_ = core_->cycles();
}

// ── Stops and observers ───────────────────────────────────────────────

void System::set_breakpoint(uint32_t address, bool on, StopOf whose) {
  uint8_t& bits = breakpoints_[address];
  const uint8_t before = bits, bit = static_cast<uint8_t>(whose);
  bits = static_cast<uint8_t>(on ? bits | bit : bits & ~bit);
  if ((before != 0) != (bits != 0)) core_->set_breakpoint(address, bits != 0);
  if (bits == 0) breakpoints_.erase(address);
}

bool System::set_watchpoint(uint32_t address, uint32_t size, Core::Watch kind, bool on, StopOf whose) {
  const Watched watched{address, size, kind};
  const auto known = watches_.find(watched);
  const uint8_t before = known == watches_.end() ? 0 : known->second, bit = static_cast<uint8_t>(whose);
  const auto bits = static_cast<uint8_t>(on ? before | bit : before & ~bit);
  if ((before != 0) != (bits != 0) && !core_->set_watchpoint(address, size, kind, on)) return false;
  if (bits != 0) watches_[watched] = bits;
  if (bits == 0) watches_.erase(watched);
  return true;
}

bool System::debugger_stops() const {
  if (!core_->watched().empty()) {
    return std::ranges::any_of(watches_, [&](const auto& watch) {
      const auto& [w, owners] = watch;
      if ((owners & static_cast<uint8_t>(StopOf::Debugger)) == 0) return false;
      return std::ranges::any_of(core_->watched(), [&w](const Core::Touch& a) { return a.touches(w.address, w.size, w.kind); });
    });
  }
  const auto found = breakpoints_.find(core_->pc());
  return found != breakpoints_.end() && (found->second & static_cast<uint8_t>(StopOf::Debugger)) != 0;
}

void System::observe_exceptions(ExceptionObserver& observer, bool on) {
  std::erase(exception_observers_, &observer);
  if (on) exception_observers_.push_back(&observer);
  core_->observe_exceptions(exception_observers_.empty() ? nullptr : this);
}

void System::pended(uint32_t number) {
  for (ExceptionObserver* observer : exception_observers_) observer->pended(number);
}
void System::entered(uint32_t number, uint32_t handler) {
  for (ExceptionObserver* observer : exception_observers_) observer->entered(number, handler);
}
void System::returned() {
  for (ExceptionObserver* observer : exception_observers_) observer->returned();
}
void System::slept(uint64_t cycles) {
  for (ExceptionObserver* observer : exception_observers_) observer->slept(cycles);
}

void System::hold_in_reset(bool held) {
  if (held == held_) return;
  held_ = held;
  if (!held || stopped()) return;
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

void System::schedule(Peripheral& peripheral, Time at) {
  const auto part = std::ranges::find_if(parts_, [&](const Part& p) { return p.peripheral.get() == &peripheral; });
  if (part == parts_.end()) throw std::logic_error(peripheral.name() + ": schedule() before the board is built");
  part->deadline = at;
  const Time before = next_deadline_;
  find_next_deadline();
  if (next_deadline_ < before) core_->request_stop();  // its budget reaches past the new deadline
}

bool System::dma_read(uint32_t address, std::span<uint8_t> to) {
  if (bus_.read_block(address, to)) return true;
  uint32_t value = 0;
  if (to.size() > 4) return false;
  in_dma_ = true;
  const bool answered = bus_.read(address, static_cast<unsigned>(to.size()), value);
  in_dma_ = false;
  if (!answered) return false;
  for (size_t i = 0; i < to.size(); ++i) to[i] = static_cast<uint8_t>(value >> (8 * i));
  return true;
}

bool System::dma_write(uint32_t address, std::span<const uint8_t> from) {
  if (bus_.write_block(address, from)) return true;
  if (from.size() > 4) return false;
  uint32_t value = 0;
  for (size_t i = 0; i < from.size(); ++i) value |= static_cast<uint32_t>(from[i]) << (8 * i);
  in_dma_ = true;
  const bool answered = bus_.write(address, static_cast<unsigned>(from.size()), value);
  in_dma_ = false;
  return answered;
}

void System::set_core_clock(uint64_t hz) {
  if (hz == hz_) return;
  if (hz == 0 || hz > 10 * kNsPerSecond) return unsupported(std::format("a core clock of {} Hz", hz));
  rebase();
  hz_ = hz;
  core_->request_stop();  // its budget was counted at the old speed
}

void System::request_reset() {
  reset_requested_ = true;
  core_->request_stop();
}

void System::send_flagged(std::string_view device, Frame frame, uint32_t flags) {
  outside_.send_flagged(now(), device, std::move(frame), flags);
  sent_ = true;
  core_->request_stop();
}

void System::set_output(std::string_view device, uint32_t reg, uint32_t value) {
  outside_.set_output(now(), device, reg, value);
}

void System::drive_pins(std::string_view device, const PinDrive& drive) {
  outside_.drive_pins(now(), device, drive);
  if (!outside_.pins_wired(device)) return;
  sent_ = true;
  core_->request_stop();
}

void System::trace(std::string_view label, uint32_t value, std::string text) {
  outside_.trace(now(), label, value, std::move(text));
}

void System::log(std::string_view text) { outside_.log(now(), text); }

void System::stop(int status) {
  if (!stopped()) {
    status_ = status;
    stopped_at_ = now();
  }
  core_->request_stop();
}

void System::unsupported(std::string message) {
  if (stopped()) return;
  failure_ = std::format("{} (pc 0x{:08x})", message, core_->pc());
  trace("unsupported", core_->pc(), failure_);
  stop(1);
}

// ── Snapshots ─────────────────────────────────────────────────────────

void System::state(StateIo& io) {
  bus_.state(io);
  core_->state(io);
  unmodelled_.state(io);
  for (Part& part : parts_) {
    io(part.deadline);
    part.peripheral->state(io);
  }
  io(hz_, base_cycles_, base_time_, cycles_before_reset_, next_deadline_, sent_, stands_, reset_requested_, held_, status_, stopped_at_, failure_);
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
