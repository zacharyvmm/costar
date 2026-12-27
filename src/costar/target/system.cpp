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
    : outside_(outside), serial_(board.serial), firmware_(firmware), hz_(board.core.hz), base_time_(now) {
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
    bus_.add_peripheral(spec.base, spec.size, *peripheral);
    parts_.push_back({std::move(peripheral)});
  }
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
  const uint64_t idle = core_->idle_cycles();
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
    const uint64_t wait = std::min({core_->idle_cycles(), cycles_until(horizon), pause});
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

    const uint64_t budget = std::min(cycles_until(std::min(horizon, next_deadline_)), pause_at_ - cycle);
    if (const uint64_t idle = core_->idle_cycles(); idle > 0) {
      if (next_event() >= horizon) return Stop::Asleep;
      core_->skip(std::min(idle, budget));
      continue;
    }
    run_core(budget);
    if (core_->at_breakpoint() && !stopped()) return Stop::Breakpoint;
  }
  return Stop::Stopped;
}

// A piece at a time while there may be translated code soon, or more of it.
// None of this can be seen in what the core does.
void System::run_core(uint64_t budget) {
  if (translation_ == nullptr) return core_->run(budget);
  const bool pending = translation_->pending();  // before the next line: there may be a last one
  if (const unsigned made = translation_->made(); made != std::exchange(translations_, made)) {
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
  core_->run(std::min(budget, until_report_));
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
  }
}

void System::find_next_deadline() {
  next_deadline_ = kNever;
  for (const Part& part : parts_) next_deadline_ = std::min(next_deadline_, part.deadline);
}

void System::reset() {
  reset_requested_ = false;
  rebase();
  for (Part& part : parts_) part.deadline = kNever;
  next_deadline_ = kNever;
  for (Part& part : parts_) part.peripheral->reset();
  // Last: it reads the reset vector through what the parts just put at address 0.
  cycles_before_reset_ += core_->cycles();
  core_->reset(firmware_.entry);
  cycles_before_reset_ -= core_->cycles();  // a core may go on counting
  base_cycles_ = core_->cycles();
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

void System::receive(std::string_view device, Frame frame) { owner_of(device).receive(device, std::move(frame)); }

void System::input(std::string_view device, uint32_t reg, uint32_t value) { owner_of(device).input(device, reg, value); }

Peripheral* System::find(std::string_view name) {
  const auto it = std::ranges::find_if(parts_, [&](const Part& part) { return part.peripheral->name() == name; });
  return it == parts_.end() ? nullptr : it->peripheral.get();
}

// ── Chip ──────────────────────────────────────────────────────────────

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

bool System::dma_read(uint32_t address, std::span<uint8_t> to) {
  if (bus_.read_block(address, to)) return true;
  uint32_t value = 0;
  if (to.size() > 4 || !bus_.read(address, static_cast<unsigned>(to.size()), value)) return false;
  for (size_t i = 0; i < to.size(); ++i) to[i] = static_cast<uint8_t>(value >> (8 * i));
  return true;
}

bool System::dma_write(uint32_t address, std::span<const uint8_t> from) {
  if (bus_.write_block(address, from)) return true;
  if (from.size() > 4) return false;
  uint32_t value = 0;
  for (size_t i = 0; i < from.size(); ++i) value |= static_cast<uint32_t>(from[i]) << (8 * i);
  return bus_.write(address, static_cast<unsigned>(from.size()), value);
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

void System::send(std::string_view device, Frame frame) {
  outside_.send(now(), device, std::move(frame));
  sent_ = true;
  core_->request_stop();
}

void System::set_output(std::string_view device, uint32_t reg, uint32_t value) {
  outside_.set_output(now(), device, reg, value);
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
  for (Part& part : parts_) {
    io(part.deadline);
    part.peripheral->state(io);
  }
  io(hz_, base_cycles_, base_time_, cycles_before_reset_, next_deadline_, sent_, reset_requested_, status_, stopped_at_, failure_);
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
