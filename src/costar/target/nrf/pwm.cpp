// PWM: four outputs whose duty cycles EasyDMA takes from sequences in RAM.
//
// Outside, it is the registers device `<name>`: registers 3c, 3c+1 and 3c+2 are
// channel c's (0-3), as costar's Zephyr PWM driver has them: period and pulse in
// nanoseconds, and 1 if it is active low.  0, 0, 0 while the PWM is stopped, or
// PSEL.OUT is not connected.  The GPIO port doesn't show the pulses.
//
// A period in which nothing changes and that nobody waits for costs nothing.
#include <algorithm>
#include <array>
#include <optional>

#include "costar/target/nrf/types.hpp"

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  STOP = 0x004, SEQSTART = 0x008, NEXTSTEP = 0x010, STOPPED = 0x104, SEQSTARTED = 0x108, SEQEND = 0x110, PWMPERIODEND = 0x118,
  LOOPSDONE = 0x11C, MODE = 0x504, COUNTERTOP = 0x508, PRESCALER = 0x50C, DECODER = 0x510, LOOP = 0x514, SEQ_PTR = 0x520,
  SEQ_CNT = 0x524, SEQ_REFRESH = 0x528, SEQ_ENDDELAY = 0x52C, PSEL_OUT = 0x560,
};
constexpr uint32_t kSequence = 0x20;  // from one's registers to the other's
constexpr unsigned kChannels = 4;
enum Load : uint32_t { Common, Grouped, Individual, WaveForm };

class Pwm final : public Model {
 public:
  Pwm(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{STOP, "TASKS_STOP"}, {SEQSTART, "TASKS_SEQSTART", 0, 2}, {NEXTSTEP, "TASKS_NEXTSTEP"},
               {STOPPED, "EVENTS_STOPPED"}, {SEQSTARTED, "EVENTS_SEQSTARTED", 0, 2}, {SEQEND, "EVENTS_SEQEND", 0, 2},
               {PWMPERIODEND, "EVENTS_PWMPERIODEND"}, {LOOPSDONE, "EVENTS_LOOPSDONE"}, {ENABLE, "ENABLE"}, {MODE, "MODE"},
               {COUNTERTOP, "COUNTERTOP", 0x3FF}, {PRESCALER, "PRESCALER"}, {DECODER, "DECODER"}, {LOOP, "LOOP"},
               {SEQ_PTR, "SEQ.PTR", 0, 2, kSequence}, {SEQ_CNT, "SEQ.CNT", 0, 2, kSequence},
               {SEQ_REFRESH, "SEQ.REFRESH", 1, 2, kSequence}, {SEQ_ENDDELAY, "SEQ.ENDDELAY", 0, 2, kSequence},
               {PSEL_OUT, "PSEL.OUT", ~0u, kChannels}},
              {{0, SEQEND, STOP}, {1, SEQEND + 4, STOP}, {2, LOOPSDONE, SEQSTART}, {3, LOOPSDONE, SEQSTART + 4},
               {4, LOOPSDONE, STOP}}) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }

 private:
  struct Output {
    uint32_t period = 0, pulse = 0, flags = 0;
    bool operator==(const Output&) const = default;
  };

  Load load() const { return static_cast<Load>(bits(reg_(DECODER), 0, 2)); }
  bool steps_by_task() const { return (reg_(DECODER) & bit(8)) != 0; }
  uint32_t values_per_step() const { return load() == Common ? 1 : load() == Grouped ? 2 : 4; }
  uint32_t top() const { return load() == WaveForm ? wave_top_ : reg_(COUNTERTOP) & 0x7FFF; }
  bool up_and_down() const { return (reg_(MODE) & 1) != 0; }

  Time counts(uint64_t n) const { return ticks_to_ns(n << (reg_(PRESCALER) & 7), kClockHz); }
  Time period() const { return std::max<Time>(counts(uint64_t{top()} * (up_and_down() ? 2 : 1)), 1); }

  void on_task(uint32_t task) override {
    if (reg_(ENABLE) == 0) return warn_once(task | 2, register_name(task) + " while ENABLE is 0 does nothing");
    if (task == STOP) {
      if (!running_) return event(STOPPED);
      stopping_ = true;
      return schedule_next();
    }
    if (task == NEXTSTEP) {
      if (running_ && steps_by_task()) step_at_ = end_of_period();
      return schedule_next();
    }
    next_sequence_ = (task - SEQSTART) / 4;
    loops_left_ = reg_(LOOP) & 0xFFFF;
    stopping_ = false;
    if (running_) {
      step_at_ = end_of_period();
      return schedule_next();
    }
    running_ = true;
    period_start_ = chip_.now();
    take_step();
    schedule_next();
  }

  // ── Sequences ───────────────────────────────────────────────────────

  uint32_t sequence_register(uint32_t reg) const { return reg_(reg + kSequence * sequence_); }

  // A period starts, and it is time for the next value.
  void take_step() {
    step_at_ = kNever;
    if (next_sequence_) {
      sequence_ = *next_sequence_;
      next_sequence_.reset();
      position_ = 0;
      playing_ = true;
      ended_ = false;
      event(SEQSTARTED + 4 * sequence_);
    }
    if (!playing_) return;
    if (ended_) return sequence_over();
    if (position_ < sequence_register(SEQ_CNT)) {
      load_values();
      position_ += values_per_step();
    }
    const bool last = position_ >= sequence_register(SEQ_CNT);
    const uint64_t repeats = steps_by_task() ? 0 : sequence_register(SEQ_REFRESH) & 0xFF'FFFF;
    const uint64_t delay = last ? sequence_register(SEQ_ENDDELAY) & 0xFF'FFFF : 0;
    show_outputs();
    if (last) {
      ended_ = true;
      const unsigned number = sequence_;
      step_at_ = period_start_ + (repeats + 1 + delay) * period();
      event(SEQEND + 4 * number);
    } else if (!steps_by_task()) {
      step_at_ = period_start_ + (repeats + 1) * period();
    }
  }

  // Sequences 0 and 1 follow each other LOOP times; without LOOP, the last value
  // stays.
  void sequence_over() {
    playing_ = false;
    if (loops_left_ == 0) return;
    if (sequence_ == 1 && --loops_left_ == 0) {
      event(LOOPSDONE);
      if (!next_sequence_) return;
    } else {
      next_sequence_ = sequence_ ^ 1;
    }
    take_step();
  }

  void load_values() {
    std::array<uint8_t, 2 * kChannels> bytes{};
    const uint32_t count = std::min(values_per_step(), sequence_register(SEQ_CNT) - position_);
    if (!dma_read(sequence_register(SEQ_PTR) + 2 * position_, std::span(bytes).first(2 * count))) return;
    const auto value = [&](unsigned n) { return static_cast<uint16_t>(bytes[2 * n] | bytes[2 * n + 1] << 8); };
    for (unsigned c = 0; c < kChannels; ++c) {
      const bool is_top = load() == WaveForm && c == 3;
      if (is_top) wave_top_ = value(3) & 0x7FFF; else compare_[c] = value(load() == Common ? 0 : load() == Grouped ? c / 2 : c);
    }
  }

  // ── Outputs ─────────────────────────────────────────────────────────

  void show_outputs() {
    for (unsigned c = 0; c < kChannels; ++c) {
      Output now{};
      const bool connected = (reg_(PSEL_OUT + 4 * c) & bit(31)) == 0;
      const bool used = load() != WaveForm || c < 3;
      if (running_ && connected && used) {
        const uint64_t high_first = std::min<uint32_t>(compare_[c] & 0x7FFF, top());
        const uint64_t both_ways = up_and_down() ? 2 : 1;
        const bool active_low = (compare_[c] & 0x8000) == 0;  // the first edge is rising
        now = {static_cast<uint32_t>(period()), static_cast<uint32_t>(counts(high_first * both_ways)), active_low ? 1u : 0u};
      }
      Output& shown = shown_[c];
      if (now.period != shown.period) chip_.set_output(name(), 3 * c, now.period);
      if (now.pulse != shown.pulse) chip_.set_output(name(), 3 * c + 1, now.pulse);
      if (now.flags != shown.flags) chip_.set_output(name(), 3 * c + 2, now.flags);
      shown = now;
    }
  }

  // ── Time ────────────────────────────────────────────────────────────

  Time end_of_period() const {
    const Time passed = chip_.now() - period_start_;
    return period_start_ + (passed / period() + 1) * period();
  }

  void schedule_next() {
    if (!running_) return chip_.schedule(*this, kNever);
    const bool every_period = stopping_ || is_awaited(PWMPERIODEND) || !has_happened(PWMPERIODEND);
    chip_.schedule(*this, every_period ? std::min(step_at_, end_of_period()) : step_at_);
  }

  void on_control() override { schedule_next(); }

  void on_time() override {
    const Time now = chip_.now();
    period_start_ += (now - period_start_) / period() * period();
    event(PWMPERIODEND);
    if (stopping_) {
      stop();
      return event(STOPPED);
    }
    if (step_at_ <= now) take_step();
    schedule_next();
  }

  void stop() {
    running_ = playing_ = stopping_ = ended_ = false;
    next_sequence_.reset();
    step_at_ = kNever;
    show_outputs();
    chip_.schedule(*this, kNever);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (running_ && (reg == COUNTERTOP || reg == PRESCALER || reg == MODE)) {
      period_start_ = chip_.now();  // the new period counts from here
    }
    reg_(reg) = value;
    if (reg == ENABLE && value == 0 && running_) return stop();
    if (running_ && (reg >= PSEL_OUT || reg == COUNTERTOP || reg == PRESCALER || reg == MODE)) show_outputs();
    if (running_) schedule_next();
  }

  void on_reset() override {
    compare_ = {};
    wave_top_ = 0;
    stop();
  }

  void on_state(StateIo& io) override {
    io(running_, stopping_, playing_, ended_, sequence_, next_sequence_, position_, loops_left_, compare_, wave_top_, period_start_,
       step_at_, shown_);
  }

  bool running_ = false;
  bool stopping_ = false;  // at the end of the period
  bool playing_ = false;   // a sequence
  bool ended_ = false;     // its last value is out
  unsigned sequence_ = 0;
  std::optional<unsigned> next_sequence_;
  uint32_t position_ = 0;
  uint32_t loops_left_ = 0;
  std::array<uint16_t, kChannels> compare_{};
  uint32_t wave_top_ = 0;
  Time period_start_ = 0;
  Time step_at_ = kNever;
  std::array<Output, kChannels> shown_{};
};

}  // namespace

std::unique_ptr<Model> make_pwm(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Pwm>(chip, spec); }

}  // namespace costar::target::nrf
