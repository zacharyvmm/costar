// RTC: a 24-bit counter of the 32.768 kHz clock, which must have been started,
// with a prescaler and compare.  An event is only generated while INTEN or EVTEN
// asks for it, and reaches PPI only by EVTEN.
//
// Parameter: channels, how many CC registers it has (4).
#include <algorithm>
#include <array>
#include <stdexcept>

#include "costar/target/nrf/clock.hpp"
#include "costar/target/nrf/types.hpp"

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  START = 0x000, STOP = 0x004, CLEAR = 0x008, TRIGOVRFLW = 0x00C, TICK = 0x100, OVRFLW = 0x104, COMPARE = 0x140,
  EVTEN = 0x340, EVTENSET = 0x344, EVTENCLR = 0x348, COUNTER = 0x504, PRESCALER = 0x508, CC = 0x540,
};
constexpr uint32_t kMask = 0xFF'FFFF;
constexpr unsigned kChannels = 4;

class Rtc final : public Model, private LfclkUser {
 public:
  Rtc(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{START, "TASKS_START"}, {STOP, "TASKS_STOP"}, {CLEAR, "TASKS_CLEAR"}, {TRIGOVRFLW, "TASKS_TRIGOVRFLW"},
               {TICK, "EVENTS_TICK"}, {OVRFLW, "EVENTS_OVRFLW"}, {COMPARE, "EVENTS_COMPARE", 0, kChannels},
               {EVTEN, "EVTEN"}, {EVTENSET, "EVTENSET"}, {EVTENCLR, "EVTENCLR"}, {COUNTER, "COUNTER"},
               {PRESCALER, "PRESCALER"}, {CC, "CC", 0, kChannels}}),
        channels_(static_cast<unsigned>(param<int64_t>("channels", kChannels))) {
    if (channels_ < 1 || channels_ > kChannels) throw std::invalid_argument(name() + ": channels must be from 1 to 4");
  }

 private:
  void connect() override {
    clock_ = part<Clock>("clock");
    if (clock_ == nullptr) throw std::invalid_argument(name() + ": the board has no part named clock");
    clock_->add_lfclk_user(*this);
  }

  // ── Counting ────────────────────────────────────────────────────────

  uint64_t divisor() const { return uint64_t{bits(reg_(PRESCALER), 0, 12)} + 1; }
  bool counting() const { return running_ && clock_->lfclk().hz != 0; }
  uint64_t passed() const { return counting() ? (clock_->lfclk().ticks(chip_.now()) - first_tick_) / divisor() : 0; }
  uint32_t counter() const { return static_cast<uint32_t>(at_start_ + passed()) & kMask; }
  Time time_of(uint64_t count) const { return clock_->lfclk().at(first_tick_ + count * divisor()); }

  void count_from(uint32_t value) {
    at_start_ = value;
    first_tick_ = clock_->lfclk().ticks(chip_.now());
  }

  void lfclk_started() override {
    first_tick_ = 0;
    plan();
  }
  void lfclk_stops() override {
    at_start_ = counter();
    due_.fill(kNever);
    chip_.schedule(*this, kNever);
  }

  void on_task(uint32_t task) override {
    switch (task) {
      case START:
        if (running_) return;
        count_from(at_start_);
        running_ = true;
        break;
      case STOP:
        at_start_ = counter();
        running_ = false;
        break;
      case CLEAR: count_from(0); break;
      default: count_from(0xFF'FFF0);
    }
    plan();
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    if (reg == COUNTER) return counter();
    return reg == EVTENSET || reg == EVTENCLR ? reg_(EVTEN) : reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case COUNTER: return;
      case EVTENSET: reg_(EVTEN) |= value; break;
      case EVTENCLR: reg_(EVTEN) &= ~value; break;
      case PRESCALER:
        if (running_) return warn_once(reg | 1, "PRESCALER is written while the RTC runs: ignored");
        reg_(PRESCALER) = value & 0xFFF;
        break;
      default: reg_(reg) = reg >= CC ? value & kMask : value;
    }
    plan();
  }

  void on_control() override { plan(); }

  // ── Events ──────────────────────────────────────────────────────────

  bool is_generated(uint32_t event) const { return ((reg_(INTEN) | reg_(EVTEN)) & event_bit(event)) != 0; }
  bool is_routed(uint32_t event) const override { return (reg_(EVTEN) & event_bit(event)) != 0; }

  // Slots of due_: the compare channels, then these.
  static constexpr unsigned kTickSlot = kChannels, kOverflowSlot = kChannels + 1;
  static constexpr uint32_t event_of(unsigned slot) {
    return slot == kTickSlot ? TICK : slot == kOverflowSlot ? OVRFLW : COMPARE + 4 * slot;
  }

  // What is already due stays due: PPI can get here in the same cycle, before
  // on_time() does.
  void plan() {
    const auto before = due_;
    due_.fill(kNever);
    if (counting()) {
      const uint64_t now = passed();
      const uint32_t count = counter();
      const auto when = [&](uint32_t value) {
        const uint32_t distance = (value - count) & kMask;
        return time_of(now + (distance == 0 ? uint64_t{kMask} + 1 : distance));
      };
      for (unsigned n = 0; n < channels_; ++n) {
        if (is_generated(COMPARE + 4 * n)) due_[n] = when(reg_(CC + 4 * n));
      }
      if (is_generated(TICK)) due_[kTickSlot] = time_of(now + 1);
      if (is_generated(OVRFLW)) due_[kOverflowSlot] = when(0);
    }
    for (unsigned slot = 0; slot < due_.size(); ++slot) {
      if (before[slot] <= chip_.now()) due_[slot] = before[slot];
    }
    chip_.schedule(*this, *std::ranges::min_element(due_));
  }

  void on_time() override {
    const auto due = due_;
    const Time now = chip_.now();
    due_.fill(kNever);
    for (unsigned slot = 0; slot < due.size(); ++slot) {
      if (due[slot] <= now) event(event_of(slot));
    }
    plan();
  }

  void on_reset() override {
    running_ = false;
    at_start_ = 0;
    first_tick_ = 0;
    due_.fill(kNever);
  }

  void on_state(StateIo& io) override { io(running_, at_start_, first_tick_, due_); }

  const unsigned channels_;
  Clock* clock_ = nullptr;
  bool running_ = false;
  uint32_t at_start_ = 0;    // the counter at first_tick_
  uint64_t first_tick_ = 0;  // of the 32.768 kHz clock, from which it counts
  std::array<Time, kChannels + 2> due_{};
};

}  // namespace

std::unique_ptr<Model> make_rtc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Rtc>(chip, spec); }

}  // namespace costar::target::nrf
