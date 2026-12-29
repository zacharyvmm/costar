// The F1's real-time clock (RM0008 ch. 18): a 32-bit counter of prescaled RTCCLK ticks,
// with an alarm, that keeps running and keeps its value through resets.  The calendar is
// the firmware's work.  And the BKP (ch. 6) beside it: the backup registers, the clock's
// calibration and the tamper pin.
//
// The count is worked out from RTCCLK's ticks since it was set, so it costs nothing until
// firmware wants an interrupt.
//
// Board: `irqs` of the RTC = seconds, alarm and overflow together; the alarm is also
// `exti_alarm` (EXTI line 17).  Parameters of the BKP, whose interrupt is the tamper one:
//   registers   backup registers (10, or 42)
//   tamper      the pin (gpioc.13)
#include <algorithm>
#include <format>

#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/pwr.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

class RtcF1 final : public Model {
 public:
  RtcF1(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{CRH, "CRH"}, {CRL, "CRL", kWritten}, {PRLH, "PRLH"}, {PRLL, "PRLL", 0x8000}, {DIVH, "DIVH"}, {DIVL, "DIVL", 0x8000},
               {CNTH, "CNTH"}, {CNTL, "CNTL"}, {ALRH, "ALRH", 0xFFFF}, {ALRL, "ALRL", 0xFFFF}}),
        alarm_line_(static_cast<unsigned>(int_param(spec, "exti_alarm", 17))) {}

  void clocks_changed() override {
    const uint64_t hz = rcc()->rtc_clock();
    if (hz == clock_.hz) return;
    rebase();
    clock_.hz = hz;
    schedule_next();
  }

  void backup_domain_reset() override {
    start_over();
    schedule_next();
    update();
  }

  // Of every 2^20 ticks, this many are left out.
  void calibrate(uint32_t left_out) {
    if (left_out == left_out_) return;
    rebase();
    left_out_ = left_out;
    schedule_next();
  }

 private:
  enum : uint32_t {
    CRH = 0x00, CRL = 0x04, PRLH = 0x08, PRLL = 0x0C, DIVH = 0x10, DIVL = 0x14, CNTH = 0x18, CNTL = 0x1C, ALRH = 0x20, ALRL = 0x24,
  };
  // CRL; CRH enables the interrupts of the first three.
  static constexpr uint32_t kSecond = bit(0), kAlarm = bit(1), kOverflow = bit(2), kSynchronised = bit(3), kConfiguring = bit(4),
                            kWritten = bit(5), kEvents = kSecond | kAlarm | kOverflow;
  static constexpr uint64_t kCounts = uint64_t{1} << 32;

  void connect() override {
    pwr_ = part<Pwr>("pwr");
    exti_ = part<Exti>("exti");
  }

  // The counter, its prescaler and the alarm are in the backup domain.
  bool in_backup_domain(uint32_t reg) const override { return reg != CRH && reg != CRL; }

  void on_reset() override {
    if (power_on()) start_over();
    events_ = 0;
    second_seen_ = count(chip_.now());
    synchronised_at_ = written_at_ = 0;
    schedule_next();
    update();
  }

  void start_over() {
    clock_.start = chip_.now();
    base_ticks_ = 0;
    base_count_ = 0;
    second_seen_ = 0;
    prescaler_ = 0x8000;
    alarm_ = 0xFFFF'FFFF;
  }

  void on_state(StateIo& io) override {
    io(clock_, base_ticks_, base_count_, second_seen_, prescaler_, alarm_, left_out_, events_, written_, synchronised_at_, written_at_);
  }

  // ── Time ────────────────────────────────────────────────────────────

  uint64_t ticks(Time at) const {
    const uint64_t all = clock_.ticks(at);
    return base_ticks_ + all - (all * left_out_ >> 20);
  }
  // Counts since the base, which began at a multiple of 2^32.
  uint64_t count(Time at) const { return base_count_ + ticks(at) / (uint64_t{prescaler_} + 1); }

  Time time_of(uint64_t wanted) const {
    if (clock_.hz == 0) return kNever;
    const uint64_t needed = (wanted - base_count_) * (uint64_t{prescaler_} + 1);
    uint64_t all = needed <= base_ticks_ ? 0 : needed - base_ticks_;
    if (left_out_ != 0) {
      const uint64_t kept = (uint64_t{1} << 20) - left_out_;  // of every 2^20; all * 2^20 may be too large
      all = all / kept * (uint64_t{1} << 20) + all % kept * (uint64_t{1} << 20) / kept;
      while (all > 0 && base_ticks_ + all - (all * left_out_ >> 20) >= needed) --all;
      while (base_ticks_ + all - (all * left_out_ >> 20) < needed) ++all;
    }
    return clock_.at(all);
  }

  // Count from now, before something the calculation depends on changes.
  void rebase() {
    catch_up();
    const uint64_t now_count = count(chip_.now());
    const uint64_t period = uint64_t{prescaler_} + 1;
    base_ticks_ = ticks(chip_.now()) % period;
    base_count_ = now_count % kCounts;
    second_seen_ = base_count_;
    clock_.start = chip_.now();
  }

  // The flags, with what happened since the last look.
  uint32_t events_at(uint64_t now_count) const {
    uint32_t events = events_;
    if (now_count != second_seen_) events |= kSecond;
    if (now_count / kCounts != second_seen_ / kCounts) events |= kOverflow;
    if (next_alarm(second_seen_) <= now_count) events |= kAlarm;
    return events;
  }

  void catch_up() {
    const uint64_t now_count = count(chip_.now());
    events_ = events_at(now_count);
    second_seen_ = now_count;
  }

  // The first count after this one that equals the alarm.
  uint64_t next_alarm(uint64_t after) const {
    const uint64_t same_turn = after / kCounts * kCounts + alarm_;
    return same_turn > after ? same_turn : same_turn + kCounts;
  }

  // ── Registers ───────────────────────────────────────────────────────

  std::optional<Time> steady_until(uint32_t reg) const override {
    const Time now = chip_.now();
    if (reg == DIVH || reg == DIVL) return std::nullopt;
    if (reg != CRL && reg != CNTH && reg != CNTL) return kNever;
    Time until = time_of(count(now) + 1);
    if (reg != CRL) return until;
    if (now < synchronised_at_) until = std::min(until, synchronised_at_);
    if (now < written_at_) until = std::min(until, written_at_);
    return until;
  }

  uint32_t value(uint32_t reg) const override {
    const Time now = chip_.now();
    const auto counted = static_cast<uint32_t>(count(now) % kCounts);
    const auto left = static_cast<uint32_t>(prescaler_ - ticks(now) % (uint64_t{prescaler_} + 1));
    switch (reg) {
      case CRL: return (reg_(CRL) & kConfiguring) | events_at(count(now)) | (now >= synchronised_at_ ? kSynchronised : 0) | (now >= written_at_ ? kWritten : 0);
      case PRLH: case PRLL: case ALRH: case ALRL: return 0;  // write-only
      case DIVH: return left >> 16;
      case DIVL: return left & 0xFFFF;
      case CNTH: return counted >> 16;
      case CNTL: return counted & 0xFFFF;
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CRH) {
      reg_(CRH) = value & kEvents;
    } else if (reg == CRL) {
      catch_up();
      events_ &= value;
      if ((value & kSynchronised) == 0) synchronised_at_ = cycles_from_now(1);
      const bool ends = (reg_(CRL) & kConfiguring) != 0 && (value & kConfiguring) == 0;
      reg_(CRL) = value & kConfiguring;
      if (ends) take_settings();
    } else {
      write_setting(reg, value & 0xFFFF);
    }
    schedule_next();
    update();
  }

  void write_setting(uint32_t reg, uint32_t value) {
    if (pwr_ != nullptr && !pwr_->backup_writable()) {
      return warn_once(reg | 1, std::format("{} is written while PWR_CR.DBP protects it: ignored", register_name(reg)));
    }
    if ((reg_(CRL) & kConfiguring) == 0) {
      return warn_once(reg | 2, std::format("{} is written while CRL.CNF is 0: ignored", register_name(reg)));
    }
    if (chip_.now() < written_at_) warn_once(reg | 3, std::format("{} is written before the last write ended (CRL.RTOFF)", register_name(reg)));
    reg_(reg) = value;
    written_ |= bit(reg / 4);
  }

  // CNF returns to 0: what was written goes to the counter, in three of its cycles.
  void take_settings() {
    const auto merged = [&](uint32_t high, uint32_t low, uint32_t now) {
      const uint32_t top = (written_ & bit(high / 4)) != 0 ? reg_(high) << 16 : now & 0xFFFF'0000;
      return top | ((written_ & bit(low / 4)) != 0 ? reg_(low) : now & 0xFFFF);
    };
    const bool restarts = (written_ & (bit(PRLH / 4) | bit(PRLL / 4) | bit(CNTH / 4) | bit(CNTL / 4))) != 0;
    rebase();
    const uint32_t counted = merged(CNTH, CNTL, static_cast<uint32_t>(base_count_));
    prescaler_ = merged(PRLH, PRLL, prescaler_) & 0xF'FFFF;
    alarm_ = merged(ALRH, ALRL, alarm_);
    base_count_ = second_seen_ = counted;
    if (restarts) base_ticks_ = 0;
    written_ = 0;
    written_at_ = cycles_from_now(3);
  }

  Time cycles_from_now(uint64_t cycles) const { return clock_.hz == 0 ? kNever : time_add(chip_.now(), ticks_to_ns(cycles, clock_.hz)); }

  // ── Events ──────────────────────────────────────────────────────────

  void schedule_next() {
    const uint32_t wanted = reg_(CRH);
    const uint64_t alarm = next_alarm(second_seen_);
    Time next = kNever;
    if ((events_ & kAlarm) == 0) next = time_of(alarm);  // EXTI's line, which CRH does not mask
    if ((wanted & kSecond) != 0 && (events_ & kSecond) == 0) next = std::min(next, time_of(second_seen_ + 1));
    if ((wanted & kOverflow) != 0 && (events_ & kOverflow) == 0) next = std::min(next, time_of((second_seen_ / kCounts + 1) * kCounts));
    chip_.schedule(*this, next);
  }

  void on_time() override {
    catch_up();
    schedule_next();
    update();
  }

  void update() {
    set_irq(0, (events_ & reg_(CRH)) != 0);
    const bool alarm = (events_ & kAlarm) != 0;
    if (exti_ != nullptr) exti_->set_line(alarm_line_, alarm);
    if (pwr_ != nullptr) pwr_->rtc_event(alarm);
  }

  const unsigned alarm_line_;
  Pwr* pwr_ = nullptr;
  Exti* exti_ = nullptr;

  TickClock clock_;
  uint64_t base_ticks_ = 0;   // of the prescaler when clock_ started
  uint64_t base_count_ = 0;   // the counter then
  uint64_t second_seen_ = 0;  // the count that events_ is up to date with
  uint32_t prescaler_ = 0x8000;
  uint32_t alarm_ = 0xFFFF'FFFF;
  uint32_t left_out_ = 0;
  uint32_t events_ = 0;
  uint32_t written_ = 0;  // settings that wait for the end of configuration
  Time synchronised_at_ = 0, written_at_ = 0;
};

class Bkp final : public Model, public PinListener {
 public:
  Bkp(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(static_cast<uint32_t>(int_param(spec, "registers", 10)))),
        registers_(static_cast<uint32_t>(int_param(spec, "registers", 10))),
        pin_(parse_pin(text_param(spec, "tamper", "gpioc.13"), spec.name + ": tamper")) {}

  void backup_domain_reset() override {
    clear_data();
    reg_(RTCCR) = reg_(CR) = reg_(CSR) = 0;
    calibrate();
    update();
  }

  void pin_changed(const Gpio&, unsigned, bool) override { look_at_pin(); }

 private:
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  enum : uint32_t { RTCCR = 0x2C, CR = 0x30, CSR = 0x34 };
  // CR
  static constexpr uint32_t kTamperOn = bit(0), kActiveLow = bit(1);
  // CSR
  static constexpr uint32_t kClearEvent = bit(0), kClearInterrupt = bit(1), kInterruptOn = bit(2), kEvent = bit(8), kInterrupt = bit(9);

  static uint32_t data(uint32_t n) { return n < 10 ? 0x04 + 4 * n : 0x40 + 4 * (n - 10); }
  static Registers table(uint32_t count) {
    Registers all = {{RTCCR, "RTCCR"}, {CR, "CR"}, {CSR, "CSR"}};
    for (uint32_t n = 0; n < std::min(count, 42u); ++n) all.push_back({data(n), std::format("DR{}", n + 1)});
    return all;
  }

  void connect() override {
    pwr_ = part<Pwr>("pwr");
    rtc_ = part<RtcF1>("rtc");
    port_ = part<Gpio>(pin_.port);
    if (port_ != nullptr) port_->add_listener(pin_.pin, *this);
  }

  bool in_backup_domain(uint32_t) const override { return true; }

  void on_reset() override {
    if (power_on()) reg_(RTCCR) = reg_(CR) = reg_(CSR) = 0;
    reg_(CSR) &= ~kInterruptOn;
    update();
  }

  void on_state(StateIo& io) override { io(active_); }

  void on_write(uint32_t reg, uint32_t value) override {
    if (pwr_ != nullptr && !pwr_->backup_writable()) {
      return warn_once(reg | 1, std::format("{} is written while PWR_CR.DBP protects it: ignored", register_name(reg)));
    }
    switch (reg) {
      case RTCCR:
        if ((value & (bit(7) | bit(8))) != 0) return unsupported("the RTC's output on the tamper pin (RTCCR.CCO, ASOE)");
        reg_(RTCCR) = value & 0x3FF;
        return calibrate();
      case CR:
        reg_(CR) = value & 3;
        active_ = false;
        return look_at_pin();
      case CSR:
        if ((value & kClearEvent) != 0) reg_(CSR) &= ~kEvent;
        if ((value & kClearInterrupt) != 0) reg_(CSR) &= ~kInterrupt;
        reg_(CSR) = (reg_(CSR) & ~kInterruptOn) | (value & kInterruptOn);
        return update();
      default: reg_(reg) = value & 0xFFFF;
    }
  }

  void look_at_pin() {
    const bool on = (reg_(CR) & kTamperOn) != 0 && port_ != nullptr;
    const bool active = on && port_->level(pin_.pin) == ((reg_(CR) & kActiveLow) == 0);
    const bool tampers = active && !active_;
    active_ = active;
    if (!tampers) return;
    clear_data();
    reg_(CSR) |= kEvent;
    if ((reg_(CSR) & kInterruptOn) != 0) reg_(CSR) |= kInterrupt;
    update();
  }

  void clear_data() {
    for (uint32_t n = 0; n < std::min(registers_, 42u); ++n) reg_(data(n)) = 0;
  }
  void calibrate() {
    if (rtc_ != nullptr) rtc_->calibrate(bits(reg_(RTCCR), 0, 7));
  }
  void update() { set_irq(0, (reg_(CSR) & kInterrupt) != 0 && (reg_(CSR) & kInterruptOn) != 0); }

  const uint32_t registers_;
  const PinName pin_;
  Pwr* pwr_ = nullptr;
  RtcF1* rtc_ = nullptr;
  Gpio* port_ = nullptr;
  bool active_ = false;
};

}  // namespace

std::unique_ptr<Peripheral> make_rtc_f1(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<RtcF1>(chip, spec); }
std::unique_ptr<Peripheral> make_bkp(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Bkp>(chip, spec); }

}  // namespace costar::target::stm32
