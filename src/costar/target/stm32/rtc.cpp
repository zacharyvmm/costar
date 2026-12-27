// The real-time clock of the F4 (RM0090 ch. 26): calendar, sub-seconds,
// alarms, periodic wake-up, smooth calibration, write protection and the
// backup registers.  It keeps running and keeps its registers through resets.
//
// The calendar is worked out from RTCCLK's ticks since it was set, so it costs
// nothing until an alarm or wake-up is due.  A chip's RTC holds whatever the
// battery kept; this one starts at 2000-01-01 00:00:00.
//
// Tampering and time stamps look at the pins themselves: PC13 (RTC_AF1), and
// PI8 or PA0 (RTC_AF2, the board parameter `af2`).
//
// Its interrupts go through EXTI lines 17 (alarms), 21 (tampering and time
// stamps) and 22 (wake-up).  Coarse calibration is unsupported.
#include <algorithm>
#include <array>
#include <format>
#include <optional>

#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/pwr.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  TR = 0x00, DR = 0x04, CR = 0x08, ISR = 0x0C, PRER = 0x10, WUTR = 0x14, CALIBR = 0x18, ALRMAR = 0x1C, ALRMBR = 0x20,
  WPR = 0x24, SSR = 0x28, SHIFTR = 0x2C, TSTR = 0x30, TSDR = 0x34, TSSSR = 0x38, CALR = 0x3C, TAFCR = 0x40,
  ALRMASSR = 0x44, ALRMBSSR = 0x48, BKP0R = 0x50,
};
// CR
constexpr uint32_t kTimestampFalling = bit(3), kBypassShadow = bit(5), k12Hours = bit(6), kCoarseCalibration = bit(7), kAlarmAOn = bit(8), kAlarmBOn = bit(9),
                   kWakeupOn = bit(10), kTimestampOn = bit(11), kAlarmAIe = bit(12), kAlarmBIe = bit(13), kWakeupIe = bit(14),
                   kTimestampIe = bit(15), kAddHour = bit(16), kSubtractHour = bit(17);
// ISR
constexpr uint32_t kAlarmAWritable = bit(0), kAlarmBWritable = bit(1), kWakeupWritable = bit(2), kCalendarSet = bit(4),
                   kSynchronised = bit(5), kInitialising = bit(6), kInitialise = bit(7), kAlarmA = bit(8), kAlarmB = bit(9),
                   kWakeup = bit(10), kTimestamp = bit(11), kTimestampMissed = bit(12);
constexpr uint32_t tamper_flag(unsigned input) { return bit(13 + input); }
constexpr uint32_t kEvents = 0x7F00;
// TAFCR
constexpr uint32_t kTamperIe = bit(2), kTamperStamps = bit(7);
constexpr uint32_t tamper_enable(unsigned input) { return bit(3 * input); }
constexpr uint32_t tamper_active(unsigned input) { return bit(3 * input + 1); }  // falling edge, or high level
constexpr unsigned kTamper1Pin = 16, kTimestampPin = 17;  // whether it is on RTC_AF2

constexpr uint64_t kSecondsPerDay = 86'400;
constexpr uint64_t kDaysPerCentury = 36'525;
constexpr uint64_t kNoDay = UINT64_MAX;

uint32_t to_bcd(uint32_t value) { return value / 10 << 4 | value % 10; }
uint32_t from_bcd(uint32_t value) { return (value >> 4) * 10 + (value & 0xF); }

struct Date {
  uint32_t year = 0;  // since 2000
  uint32_t month = 1;
  uint32_t day = 1;
};

uint32_t days_in_month(uint32_t year, uint32_t month) {
  static constexpr uint32_t kDays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return month == 2 && year % 4 == 0 ? 29 : kDays[(month - 1) % 12];
}

uint64_t days_since_2000(const Date& date) {
  uint64_t days = uint64_t{date.year} * 365 + (date.year + 3) / 4;
  for (uint32_t month = 1; month < date.month; ++month) days += days_in_month(date.year, month);
  return days + date.day - 1;
}

// The calendar has two digits for the year.
Date date_of(uint64_t days) {
  days %= kDaysPerCentury;
  Date date;
  const uint64_t in_leap_cycle = days % 1461;
  date.year = static_cast<uint32_t>(days / 1461 * 4 + (in_leap_cycle < 366 ? 0 : (in_leap_cycle - 1) / 365));
  auto left = static_cast<uint32_t>(days - days_since_2000({date.year, 1, 1}));
  while (left >= days_in_month(date.year, date.month)) left -= days_in_month(date.year, date.month++);
  date.day = left + 1;
  return date;
}

class Rtc final : public Model, public PinListener {
 public:
  Rtc(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table()),
        pins_{parse_pin("gpioc.13", "RTC_AF1"), parse_pin(text_param(spec, "af2", "gpioi.8"), name() + ": af2")} {}

  void pin_changed(const Gpio&, unsigned, bool) override {
    look_at_pins();
    schedule_next();
    update();
  }

  void clocks_changed() override {
    const uint64_t hz = rcc()->rtc_clock();
    if (hz == clock_.hz) return;
    rebase();
    clock_.hz = hz;
    schedule_next();
  }

  void backup_domain_reset() override {
    for (const Register& r : registers()) reg_(r.offset) = r.reset;
    start_over();
    update();
  }

 private:
  static Registers table() {
    Registers all = {{TR, "TR"}, {DR, "DR", 0x2101}, {CR, "CR"}, {ISR, "ISR", 7}, {PRER, "PRER", 0x007F'00FF},
                     {WUTR, "WUTR", 0xFFFF}, {CALIBR, "CALIBR"}, {ALRMAR, "ALRMAR"}, {ALRMBR, "ALRMBR"}, {WPR, "WPR"},
                     {SSR, "SSR"}, {SHIFTR, "SHIFTR"}, {TSTR, "TSTR"}, {TSDR, "TSDR"}, {TSSSR, "TSSSR"}, {CALR, "CALR"},
                     {TAFCR, "TAFCR"}, {ALRMASSR, "ALRMASSR"}, {ALRMBSSR, "ALRMBSSR"}};
    for (uint32_t i = 0; i < 20; ++i) all.push_back({BKP0R + 4 * i, std::format("BKP{}R", i)});
    return all;
  }

  void connect() override {
    exti_ = part<Exti>("exti");
    pwr_ = part<Pwr>("pwr");
    for (size_t i = 0; i < pins_.size(); ++i) {
      ports_[i] = part<Gpio>(pins_[i].port);
      if (ports_[i] != nullptr) ports_[i]->add_listener(pins_[i].pin, *this);
    }
  }

  bool in_backup_domain(uint32_t) const override { return true; }

  void on_reset() override {
    if (power_on()) start_over();
    unlock_step_ = 0;
    read_at_.reset();
    schedule_next();
    update();
  }

  void start_over() {
    clock_ = {chip_.now(), rcc() != nullptr ? rcc()->rtc_clock() : 32'768};
    base_seconds_ = 0;
    weekday_ = 1;  // as DR's reset value says
    base_ticks_ = 0;
    odd_date_ = 0;
    odd_day_ = kNoDay;
    ready_at_ = 0;
    wakeup_from_ = 0;
    tampered_ = {};
    tamper_at_ = {kNever, kNever};
    stamp_level_ = false;
    unlock_step_ = 0;
    read_at_.reset();
    chip_.schedule(*this, kNever);
  }

  void on_state(StateIo& io) override {
    io(clock_, base_seconds_, base_ticks_, weekday_, odd_date_, odd_day_, ready_at_, wakeup_from_, unlock_step_, read_at_, next_alarm_, next_wakeup_, tampered_,
       tamper_at_, stamp_level_);
  }

  // ── Time ────────────────────────────────────────────────────────────

  uint32_t async_divider() const { return bits(reg_(PRER), 16, 7) + 1; }
  uint32_t sync_divider() const { return bits(reg_(PRER), 0, 15) + 1; }
  uint64_t ticks_per_second() const { return uint64_t{async_divider()} * sync_divider(); }
  bool initialising() const { return (reg_(ISR) & kInitialise) != 0; }

  // RTCCLK ticks since clock_ started, as the smooth calibration has them:
  // some are left out or added in every 2^20.
  uint64_t calibrated(uint64_t ticks) const {
    const int64_t added = (bits(reg_(CALR), 15, 1) != 0 ? 512 : 0) - int64_t{bits(reg_(CALR), 0, 9)};
    const auto cycles = static_cast<int64_t>(ticks >> 20), rest = static_cast<int64_t>(ticks & 0xF'FFFF);
    return static_cast<uint64_t>(static_cast<int64_t>(ticks) + cycles * added + (rest * added >> 20));
  }
  Time time_of(uint64_t counted) const {
    if (clock_.hz == 0) return kNever;
    uint64_t ticks = counted;
    while (calibrated(ticks) < counted) ticks += std::max<uint64_t>(counted - calibrated(ticks), 1);
    while (ticks > 0 && calibrated(ticks - 1) >= counted) --ticks;
    return clock_.at(ticks);
  }

  // Ticks of the calendar since base_seconds_.
  uint64_t elapsed(Time at) const { return initialising() ? base_ticks_ : base_ticks_ + calibrated(clock_.ticks(at)); }

  // Count from now, before something the calculation depends on changes.
  void rebase() {
    const uint64_t passed = elapsed(chip_.now());
    const uint64_t seconds = passed / ticks_per_second();
    const uint64_t days_before = base_seconds_ / kSecondsPerDay;
    base_seconds_ += seconds;
    weekday_ = static_cast<uint32_t>((weekday_ - 1 + base_seconds_ / kSecondsPerDay - days_before) % 7 + 1);
    base_ticks_ = passed % ticks_per_second();
    const uint64_t wakeup_passed = calibrated(clock_.ticks(chip_.now()));
    wakeup_from_ -= static_cast<int64_t>(wakeup_passed);
    clock_.start = chip_.now();
  }

  uint32_t time_register(uint64_t seconds) const {
    const auto of_day = static_cast<uint32_t>(seconds % kSecondsPerDay);
    uint32_t hours = of_day / 3600;
    uint32_t afternoon = 0;
    if ((reg_(CR) & k12Hours) != 0) {
      afternoon = hours >= 12 ? 1 : 0;
      hours = hours % 12 == 0 ? 12 : hours % 12;
    }
    return afternoon << 22 | to_bcd(hours) << 16 | to_bcd(of_day / 60 % 60) << 8 | to_bcd(of_day % 60);
  }

  uint32_t date_register(uint64_t seconds) const {
    const uint64_t days = seconds / kSecondsPerDay;
    const auto weekday = static_cast<uint32_t>((weekday_ - 1 + days - base_seconds_ / kSecondsPerDay) % 7 + 1);
    if (days == odd_day_) return odd_date_ | weekday << 13;
    const Date date = date_of(days);
    return to_bcd(date.year) << 16 | weekday << 13 | to_bcd(date.month) << 8 | to_bcd(date.day);
  }

  uint32_t hours_of(uint32_t reg) const {
    const uint32_t hours = from_bcd(bits(reg, 16, 6));
    if ((reg_(CR) & k12Hours) == 0) return hours;
    return hours % 12 + (bits(reg, 22, 1) != 0 ? 12 : 0);
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    const Time at = read_at_.value_or(chip_.now());
    switch (reg) {
      case TR: return time_register(base_seconds_ + elapsed(at) / ticks_per_second());
      case DR: return date_register(base_seconds_ + elapsed(at) / ticks_per_second());
      case SSR: return sync_divider() - 1 - static_cast<uint32_t>(elapsed(at) % ticks_per_second() / async_divider());
      case ISR: {
        uint32_t status = reg_(ISR) & (kEvents | kInitialise);
        const bool ready = chip_.now() >= ready_at_ && clock_.hz != 0;
        if ((reg_(CR) & kAlarmAOn) == 0) status |= kAlarmAWritable;
        if ((reg_(CR) & kAlarmBOn) == 0) status |= kAlarmBWritable;
        if ((reg_(CR) & kWakeupOn) == 0) status |= kWakeupWritable;
        if (bits(date_register(base_seconds_), 16, 8) != 0) status |= kCalendarSet;
        if (ready) status |= initialising() ? kInitialising : kSynchronised;
        return status;
      }
      case WPR:
      case SHIFTR: return 0;
      default: return reg_(reg);
    }
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    if (reg != ISR) return std::nullopt;
    return chip_.now() < ready_at_ ? ready_at_ : kNever;
  }

  // Reading the time (or sub-seconds) holds all three until the date is read.
  uint32_t on_read(uint32_t reg) override {
    if ((reg_(CR) & kBypassShadow) == 0) {
      if ((reg == TR || reg == SSR) && !read_at_) read_at_ = chip_.now();
      if (reg == DR) {
        const uint32_t result = value(DR);
        read_at_.reset();
        return result;
      }
    }
    return value(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (pwr_ != nullptr && !pwr_->backup_writable()) {
      return warn_once(reg | 1, register_name(reg) + " is written while the backup domain is protected (PWR_CR.DBP): ignored");
    }
    if (reg >= BKP0R) {
      reg_(reg) = value;
      return;
    }
    if (reg == WPR) return unlock(value & 0xFF);
    if (reg == TAFCR) {
      reg_(TAFCR) = value & 0x7'FF9F;
      look_at_pins();
      schedule_next();
      return update();
    }
    // ISR's flags can be cleared without the key.
    if (reg == ISR) clear_events(~value & kEvents);
    if (unlock_step_ != 2) {
      if (reg == ISR) schedule_next();
      if (reg != ISR) warn_once(reg | 2, register_name(reg) + " is written while it is protected (RTC_WPR): ignored");
      return update();
    }
    write_unlocked(reg, value);
    schedule_next();
    update();
  }

  void unlock(uint32_t key) {
    if (unlock_step_ == 0 && key == 0xCA) {
      unlock_step_ = 1;
    } else if (unlock_step_ == 1 && key == 0x53) {
      unlock_step_ = 2;
    } else {
      unlock_step_ = key == 0xCA ? 1 : 0;
    }
  }

  void write_unlocked(uint32_t reg, uint32_t value) {
    switch (reg) {
      case TR: case DR: case PRER:
        if (!initialising()) return warn_once(reg | 3, register_name(reg) + " is written outside initialisation mode: ignored");
        return reg == TR ? set_time(value) : reg == DR ? set_date(value) : set_prescaler(value);
      case ISR: return write_status(value);
      case CR: return write_control(value);
      case CALR:
        rebase();
        reg_(CALR) = value & 0xE1FF;
        return;
      case SHIFTR: return shift(value);
      case WUTR: reg_(WUTR) = value & 0xFFFF; return;
      case SSR: case TSTR: case TSDR: case TSSSR: return;
      default: reg_(reg) = value;
    }
  }

  // Two RTCCLK cycles of synchronisation.
  void synchronise() { ready_at_ = clock_.hz == 0 ? 0 : chip_.now() + ticks_to_ns(2, clock_.hz); }

  void write_status(uint32_t value) {
    const bool enter = (value & kInitialise) != 0;
    if (enter != initialising()) {
      rebase();
      if (enter) base_ticks_ = 0;
      reg_(ISR) = (reg_(ISR) & ~kInitialise) | (enter ? kInitialise : 0);
      synchronise();
    } else if ((value & kSynchronised) == 0 && !enter) {
      synchronise();
    }
    read_at_.reset();
  }

  void write_control(uint32_t value) {
    if ((value & kCoarseCalibration) != 0) return unsupported("coarse calibration (RTC_CR.DCE)");
    const uint32_t before = reg_(CR);
    reg_(CR) = value & ~(kAddHour | kSubtractHour) & 0xFF'FFFF;
    if ((value & (kAddHour | kSubtractHour)) != 0) {
      rebase();
      const uint64_t day = base_seconds_ / kSecondsPerDay;
      base_seconds_ += (value & kAddHour) != 0 ? 3600 : -3600ull;
      if (static_cast<int64_t>(base_seconds_) < 0) base_seconds_ += kSecondsPerDay;
      weekday_ = static_cast<uint32_t>((weekday_ + 6 + base_seconds_ / kSecondsPerDay - day + 7) % 7 + 1);
    }
    if ((value & kWakeupOn) != 0 && (before & kWakeupOn) == 0) {
      wakeup_from_ = static_cast<int64_t>(calibrated(clock_.ticks(chip_.now())));
    }
    // Selecting another edge, or switching it on, is no edge.
    stamp_level_ = stamp_pin();
  }

  void clear_events(uint32_t flags) {
    reg_(ISR) &= ~flags;
    if ((flags & kTimestamp) != 0) reg_(TSTR) = reg_(TSDR) = reg_(TSSSR) = 0;
  }

  void set_time(uint32_t value) {
    const uint32_t of_day = hours_of(value) * 3600 + from_bcd(bits(value, 8, 7)) * 60 + from_bcd(bits(value, 0, 7));
    base_seconds_ = base_seconds_ / kSecondsPerDay * kSecondsPerDay + of_day;
    base_ticks_ = 0;
  }

  void set_date(uint32_t value) {
    const Date date{from_bcd(bits(value, 16, 8)), from_bcd(bits(value, 8, 5)), from_bcd(bits(value, 0, 6))};
    const uint32_t month = std::clamp(date.month, 1u, 12u);
    const bool exists = date.month == month && date.day >= 1 && date.day <= days_in_month(date.year, month);
    // The calendar keeps a date like 0000-00-00 (ST's HAL sets it) until
    // midnight; the first of the month follows the 0th.
    const uint64_t day = (days_since_2000({date.year, month, 1}) + kDaysPerCentury + date.day - 1) % kDaysPerCentury;
    odd_date_ = exists ? 0 : value & 0xFF'1F3F;
    odd_day_ = exists ? kNoDay : day;
    if (!exists) warn_once(DR | 1, std::format("sets a date that does not exist (0x{:06x})", value));
    base_seconds_ = day * kSecondsPerDay + base_seconds_ % kSecondsPerDay;
    weekday_ = std::max(1u, bits(value, 13, 3));
    base_ticks_ = 0;
  }

  void set_prescaler(uint32_t value) {
    reg_(PRER) = value & 0x7F'7FFF;
    base_ticks_ = 0;
  }

  // Add a second (or not) and take off a fraction of one.
  void shift(uint32_t value) {
    rebase();
    const uint64_t back = uint64_t{bits(value, 0, 15)} * async_divider();
    base_ticks_ += bits(value, 31, 1) != 0 ? ticks_per_second() : 0;
    if (base_ticks_ < back) {
      base_seconds_ -= 1;
      base_ticks_ += ticks_per_second();
    }
    base_ticks_ -= back;
    synchronise();
  }

  // ── Tampering and time stamps ───────────────────────────────────────

  bool pin(size_t function) const { return ports_[function] != nullptr && ports_[function]->level(pins_[function].pin); }
  bool stamp_pin() const { return pin(bits(reg_(TAFCR), kTimestampPin, 1)); }

  // Without a filter, tampering is an edge, and also being at the level after
  // it when detection is switched on.  With one it is a level that 2, 4 or 8
  // samples find.
  void look_at_pins() {
    const uint32_t control = reg_(TAFCR);
    const uint32_t filter = bits(control, 11, 2);
    for (unsigned i = 0; i < 2; ++i) {
      const bool level = pin(i == 0 ? bits(control, kTamper1Pin, 1) : 1);
      const bool active_level = ((control & tamper_active(i)) != 0) == (filter != 0);
      const bool active = (control & tamper_enable(i)) != 0 && level == active_level;
      if (active && !tampered_[i]) {
        if (filter == 0) tamper(i); else tamper_at_[i] = sampled(filter);
      }
      if (!active) tamper_at_[i] = kNever;
      tampered_[i] = active;
    }
    const bool stamp_level = stamp_pin();
    const bool stamp_edge = stamp_level != stamp_level_ && stamp_level == ((reg_(CR) & kTimestampFalling) == 0);
    stamp_level_ = stamp_level;
    if (stamp_edge && (reg_(CR) & kTimestampOn) != 0) stamp();
  }

  // When a level that begins now has been sampled often enough.
  Time sampled(uint32_t filter) const {
    if (clock_.hz == 0) return kNever;
    const uint64_t ticks_per_sample = 32'768u >> bits(reg_(TAFCR), 8, 3);
    return chip_.now() + ticks_to_ns(ticks_per_sample << filter, clock_.hz);
  }

  void tamper(unsigned input) {
    reg_(ISR) |= tamper_flag(input);
    for (uint32_t i = 0; i < 20; ++i) reg_(BKP0R + 4 * i) = 0;
    if ((reg_(TAFCR) & kTamperStamps) != 0) stamp();
  }

  void stamp() {
    if ((reg_(ISR) & kTimestamp) != 0) {
      reg_(ISR) |= kTimestampMissed;
      return;
    }
    reg_(ISR) |= kTimestamp;
    const uint64_t passed = elapsed(chip_.now());
    const uint64_t seconds = base_seconds_ + passed / ticks_per_second();
    constexpr uint32_t kWithoutYear = 0xFFFF;
    reg_(TSTR) = time_register(seconds);
    reg_(TSDR) = date_register(seconds) & kWithoutYear;
    reg_(TSSSR) = sync_divider() - 1 - static_cast<uint32_t>(passed % ticks_per_second() / async_divider());
  }

  // ── Alarms and wake-up ──────────────────────────────────────────────

  bool day_matches(uint32_t alarm, uint64_t day) const {
    if (bits(alarm, 31, 1) != 0) return true;
    const uint32_t wanted = bits(alarm, 24, 6);
    if (bits(alarm, 30, 1) == 0) return bits(date_register(day * kSecondsPerDay), 0, 6) == wanted;
    return (weekday_ - 1 + day - base_seconds_ / kSecondsPerDay) % 7 + 1 == (wanted & 0xF);
  }

  // The first second of the day, from `from` on, that an alarm matches.
  std::optional<uint32_t> second_matching(uint32_t alarm, uint32_t from) const {
    const bool any_hour = bits(alarm, 23, 1) != 0, any_minute = bits(alarm, 15, 1) != 0, any_second = bits(alarm, 7, 1) != 0;
    const uint32_t hour = hours_of(alarm), minute = from_bcd(bits(alarm, 8, 7)), second = from_bcd(bits(alarm, 0, 7));
    for (uint32_t h = from / 3600; h < 24; ++h) {
      if (!any_hour && h != hour) continue;
      for (uint32_t m = 0; m < 60; ++m) {
        if ((!any_minute && m != minute) || h * 3600 + m * 60 + 59 < from) continue;
        for (uint32_t s = 0; s < 60; ++s) {
          const uint32_t at = h * 3600 + m * 60 + s;
          if ((any_second || s == second) && at >= from) return at;
        }
      }
    }
    return std::nullopt;
  }

  // The first tick after `after` (both since base_seconds_) at which an alarm
  // goes off.
  uint64_t next_alarm(uint32_t alarm, uint32_t sub_seconds, uint64_t after) const {
    const uint32_t mask = (1u << std::min(bits(sub_seconds, 24, 4), 15u)) - 1;
    const uint32_t steps = sync_divider();
    // SSR counts down, so step e of a second has SSR = steps - 1 - e.
    const uint32_t first_step = mask == 0 ? 0 : (steps - 1 - bits(sub_seconds, 0, 15)) & mask;
    if (first_step >= steps) return UINT64_MAX;
    uint64_t second = base_seconds_ + after / ticks_per_second();
    const auto step_now = static_cast<uint32_t>(after % ticks_per_second() / async_divider());
    // Within the second that is running, only later steps count.
    uint32_t from_step = step_now + 1;
    const uint32_t kLookAhead = 366 * 8;  // 29 February comes every 4 years, or 8
    for (uint64_t day = second / kSecondsPerDay; day <= base_seconds_ / kSecondsPerDay + kLookAhead; ++day) {
      if (day_matches(alarm, day)) {
        auto from = static_cast<uint32_t>(second > day * kSecondsPerDay ? second - day * kSecondsPerDay : 0);
        while (const auto at = second_matching(alarm, from)) {
          const uint64_t found = day * kSecondsPerDay + *at;
          uint32_t step = first_step;
          if (found == second) {
            const uint32_t stride = mask + 1;
            if (mask == 0) step = steps;  // it went off when the second began
            while (step < from_step && step < steps) step += stride;
          }
          if (step < steps) return (found - base_seconds_) * ticks_per_second() + uint64_t{step} * async_divider();
          from = *at + 1;
          if (from >= kSecondsPerDay) break;
        }
      }
    }
    return UINT64_MAX;
  }

  uint64_t wakeup_period() const {
    const uint64_t count = uint64_t{reg_(WUTR)} + 1;
    const uint32_t selection = bits(reg_(CR), 0, 3);
    if (selection < 4) return count * (16u >> selection);
    return (count + (selection >= 6 ? 0x10000 : 0)) * ticks_per_second();
  }

  Time alarm_time(uint32_t enable, uint32_t alarm, uint32_t sub_seconds) const {
    if ((reg_(CR) & enable) == 0) return kNever;
    const uint64_t ticks = next_alarm(reg_(alarm), reg_(sub_seconds), elapsed(chip_.now()));
    return ticks == UINT64_MAX ? kNever : time_of(ticks - base_ticks_);
  }

  void schedule_next() {
    next_alarm_ = {kNever, kNever};
    next_wakeup_ = kNever;
    if (clock_.hz != 0 && !initialising()) {
      next_alarm_ = {alarm_time(kAlarmAOn, ALRMAR, ALRMASSR), alarm_time(kAlarmBOn, ALRMBR, ALRMBSSR)};
    }
    if (clock_.hz != 0 && (reg_(CR) & kWakeupOn) != 0) {
      const auto now = static_cast<int64_t>(calibrated(clock_.ticks(chip_.now())));
      const uint64_t period = wakeup_period();
      const uint64_t passed = static_cast<uint64_t>(now - wakeup_from_) / period;
      next_wakeup_ = time_of(static_cast<uint64_t>(wakeup_from_ + static_cast<int64_t>((passed + 1) * period)));
    }
    chip_.schedule(*this, std::min({next_alarm_[0], next_alarm_[1], next_wakeup_, tamper_at_[0], tamper_at_[1]}));
  }

  void on_time() override {
    const Time now = chip_.now();
    if (next_alarm_[0] <= now) reg_(ISR) |= kAlarmA;
    if (next_alarm_[1] <= now) reg_(ISR) |= kAlarmB;
    if (next_wakeup_ <= now) reg_(ISR) |= kWakeup;
    for (unsigned i = 0; i < 2; ++i) {
      if (tamper_at_[i] > now) continue;
      tamper(i);
      tamper_at_[i] = sampled(bits(reg_(TAFCR), 11, 2));  // it goes on sampling
    }
    schedule_next();
    update();
  }

  void update() {
    if (exti_ == nullptr) return;
    const auto active = [&](uint32_t flag, uint32_t enable) { return (reg_(ISR) & flag) != 0 && (reg_(CR) & enable) != 0; };
    exti_->set_line(17, active(kAlarmA, kAlarmAIe) || active(kAlarmB, kAlarmBIe));
    const bool tampered = (reg_(ISR) & (tamper_flag(0) | tamper_flag(1))) != 0 && (reg_(TAFCR) & kTamperIe) != 0;
    exti_->set_line(21, tampered || active(kTimestamp, kTimestampIe));
    exti_->set_line(22, active(kWakeup, kWakeupIe));
  }

  const std::array<PinName, 2> pins_;  // RTC_AF1 and RTC_AF2
  std::array<Gpio*, 2> ports_{};
  Exti* exti_ = nullptr;
  Pwr* pwr_ = nullptr;

  // The calendar was at base_seconds_ since 2000 and base_ticks_ when clock_
  // started; that day was weekday_ (1 is Monday).
  TickClock clock_;
  uint64_t base_seconds_ = 0;
  uint64_t base_ticks_ = 0;
  uint32_t weekday_ = 1;
  // Firmware set a date that does not exist, on this day.
  uint32_t odd_date_ = 0;
  uint64_t odd_day_ = kNoDay;
  int64_t wakeup_from_ = 0;  // in ticks since clock_ started
  Time ready_at_ = 0;        // for INITF and RSF
  uint32_t unlock_step_ = 0;
  std::optional<Time> read_at_;
  std::array<Time, 2> next_alarm_{kNever, kNever};
  Time next_wakeup_ = kNever;
  std::array<bool, 2> tampered_{};                 // the pins are at their active levels
  std::array<Time, 2> tamper_at_{kNever, kNever};  // when the filter has seen enough
  bool stamp_level_ = false;
};

}  // namespace

std::unique_ptr<Peripheral> make_rtc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Rtc>(chip, spec); }

}  // namespace costar::target::stm32
