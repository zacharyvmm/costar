// TIMER: a counter of the 16 MHz clock, or of COUNT tasks, with capture and
// compare.  Its value is worked out when needed.
//
// Parameter: channels, how many CC registers it has (4).
#include <algorithm>
#include <array>
#include <stdexcept>

#include "costar/target/nrf/types.hpp"

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  START = 0x000, STOP = 0x004, COUNT = 0x008, CLEAR = 0x00C, SHUTDOWN = 0x010, CAPTURE = 0x040, COMPARE = 0x140,
  MODE = 0x504, BITMODE = 0x508, PRESCALER = 0x510, CC = 0x540,
};
constexpr unsigned kMaxChannels = 6;

Shorts shorts(unsigned channels) {
  Shorts all;
  for (unsigned n = 0; n < channels; ++n) {
    all.push_back({n, COMPARE + 4 * n, CLEAR});
    all.push_back({8 + n, COMPARE + 4 * n, STOP});
  }
  return all;
}

unsigned channels_of(const PeripheralSpec& spec) {
  const auto channels = ParamReader(spec.params, spec.name).number("channels", 4);
  if (channels < 1 || channels > kMaxChannels) throw std::invalid_argument(spec.name + ": channels must be from 1 to 6");
  return channels;
}

class Timer final : public Model {
 public:
  Timer(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{START, "TASKS_START"}, {STOP, "TASKS_STOP"}, {COUNT, "TASKS_COUNT"}, {CLEAR, "TASKS_CLEAR"},
               {SHUTDOWN, "TASKS_SHUTDOWN"}, {CAPTURE, "TASKS_CAPTURE", 0, channels_of(spec)},
               {COMPARE, "EVENTS_COMPARE", 0, channels_of(spec)}, {MODE, "MODE"}, {BITMODE, "BITMODE"},
               {PRESCALER, "PRESCALER", 4}, {CC, "CC", 0, channels_of(spec)}},
              shorts(channels_of(spec))),
        channels_(static_cast<unsigned>(param<int64_t>("channels", 4))) {}

 private:
  bool counts_tasks() const { return bits(reg_(MODE), 0, 2) != 0; }

  uint32_t mask() const {
    static constexpr uint32_t kMasks[] = {0xFFFF, 0xFF, 0xFF'FFFF, 0xFFFF'FFFF};
    return kMasks[bits(reg_(BITMODE), 0, 2)];
  }

  uint32_t counter() const {
    const uint64_t ticks = running_ && !counts_tasks() ? clock_.ticks(chip_.now()) : 0;
    return static_cast<uint32_t>(at_start_ + ticks) & mask();
  }

  void on_task(uint32_t task) override {
    switch (task) {
      case START:
        if (running_) return;
        running_ = true;
        clock_ = {chip_.now(), kClockHz >> std::min(bits(reg_(PRESCALER), 0, 4), 9u)};
        break;
      case STOP:
        at_start_ = counter();
        running_ = false;
        break;
      case SHUTDOWN:
        // Turns the timer off, so it starts from 0 again.
        at_start_ = 0;
        running_ = false;
        break;
      case CLEAR:
        // The prescaler runs on, so the first tick after this may be short.
        at_start_ = running_ && !counts_tasks() ? 0 - clock_.ticks(chip_.now()) : 0;
        break;
      case COUNT:
        if (!running_ || !counts_tasks()) return;
        at_start_ = (at_start_ + 1) & mask();
        for (unsigned n = 0; n < channels_; ++n) {
          if ((reg_(CC + 4 * n) & mask()) == at_start_) event(COMPARE + 4 * n);
        }
        return;
      default: reg_(CC + (task - CAPTURE)) = counter();
    }
    plan();
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (running_ && reg < CC) warn_once(reg | 1, register_name(reg) + " is written while the timer runs");
    if (reg < CC) at_start_ = counter();
    if (reg < CC && running_) clock_.start = chip_.now();
    reg_(reg) = value;
    if (reg == PRESCALER && running_) clock_.hz = kClockHz >> std::min(bits(value, 0, 4), 9u);
    plan();
  }

  // When each channel's compare event comes next: when the counter becomes
  // equal to CC, not while it is.  One that is already due stays due: PPI can get
  // here in the same cycle, before on_time() does.
  void plan() {
    const uint64_t cycle = uint64_t{mask()} + 1;
    const uint64_t passed = clock_.ticks(chip_.now());
    for (unsigned n = 0; n < channels_; ++n) {
      if (due_[n] <= chip_.now()) continue;
      due_[n] = kNever;
      if (!running_ || counts_tasks()) continue;
      const uint64_t distance = (uint64_t{reg_(CC + 4 * n)} - counter()) & mask();
      due_[n] = clock_.at(passed + (distance == 0 ? cycle : distance));
    }
    chip_.schedule(*this, *std::ranges::min_element(due_));
  }

  void on_time() override {
    const std::array<Time, kMaxChannels> due = due_;
    const Time now = chip_.now();
    due_.fill(kNever);
    for (unsigned n = 0; n < channels_; ++n) {
      if (due[n] <= now) event(COMPARE + 4 * n);
    }
    plan();
  }

  void on_reset() override {
    running_ = false;
    at_start_ = 0;
    clock_ = {};
    due_.fill(kNever);
  }

  void on_state(StateIo& io) override { io(running_, at_start_, clock_, due_); }

  const unsigned channels_;
  bool running_ = false;
  uint64_t at_start_ = 0;  // the counter when clock_ started, modulo 2^64
  TickClock clock_;
  std::array<Time, kMaxChannels> due_{};
};

}  // namespace

std::unique_ptr<Model> make_timer(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Timer>(chip, spec); }

}  // namespace costar::target::nrf
