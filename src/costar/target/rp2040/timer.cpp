// TIMER, the 64-bit microsecond counter, and RTC, the calendar.
#include <algorithm>
#include <array>
#include <memory>
#include <optional>

#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/resets.hpp"
#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

namespace {

// TIMER (datasheet 4.6).  It counts the watchdog's tick, which firmware sets to
// 1 MHz.  An alarm fires when the low 32 bits come to its value.  The pauses
// under a debugger do nothing.
//
// Board: `irqs` = the four alarms'.
class Timer final : public Model {
 public:
  enum : uint32_t {
    TIMEHW = 0x00, TIMELW = 0x04, TIMEHR = 0x08, TIMELR = 0x0C, ALARM = 0x10, ARMED = 0x20, TIMERAWH = 0x24,
    TIMERAWL = 0x28, DBGPAUSE = 0x2C, PAUSE = 0x30, INTR = 0x34, INTE = 0x38, INTF = 0x3C,
    INTS = 0x40,
  };
  static constexpr unsigned kAlarms = 4;

  Timer(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table()) {}

 private:
  static Registers table() {
    Registers all = {{TIMEHW, "TIMEHW"}, {TIMELW, "TIMELW"}, {TIMEHR, "TIMEHR", 0, 0}, {TIMELR, "TIMELR", 0, 0}};
    add_registers(all, kAlarms, 4, {{ALARM, "ALARM"}});
    const Registers more = {{ARMED, "ARMED", 0, 0, 0xF}, {TIMERAWH, "TIMERAWH", 0, 0}, {TIMERAWL, "TIMERAWL", 0, 0},
                            {DBGPAUSE, "DBGPAUSE", 7, 7}, {PAUSE, "PAUSE", 0, 1}, {INTR, "INTR", 0, 0, 0xF},
                            {INTE, "INTE", 0, 0xF}, {INTF, "INTF", 0, 0xF}, {INTS, "INTS", 0, 0}};
    all.insert(all.end(), more.begin(), more.end());
    return all;
  }

  void connect() override { watchdog_ = &part<Watchdog>("watchdog"); }
  void on_reset() override {
    count_ = 0;
    latched_high_ = 0;
    counting_ = {.start = chip_.now(), .hz = watchdog_->tick_hz()};
  }
  void on_state(StateIo& io) override { io(count_, latched_high_, counting_.start, counting_.hz); }

  uint64_t count() const { return count_ + counting_.ticks(chip_.now()); }

  void restart_from(uint64_t count) {
    count_ = count;
    const bool paused = (reg_(PAUSE) & 1) != 0;
    counting_ = {.start = chip_.now(), .hz = paused ? 0 : watchdog_->tick_hz()};
    plan();
  }
  void clocks_changed() override {
    if (!held_in_reset() && counting_.hz != ((reg_(PAUSE) & 1) != 0 ? 0 : watchdog_->tick_hz())) restart_from(count());
  }

  // The next alarm to come.
  void plan() {
    Time next = kNever;
    const uint64_t now = count();
    for (unsigned n = 0; n < kAlarms; ++n) {
      if ((reg_(ARMED) & bit(n)) == 0) continue;
      const uint32_t ahead = reg_(ALARM + 4 * n) - static_cast<uint32_t>(now);
      const uint64_t wait = ahead == 0 ? uint64_t{1} << 32 : ahead;
      next = std::min(next, counting_.at(now - count_ + wait));
    }
    chip_.schedule(*this, next);
  }
  void on_time() override {
    const auto now = static_cast<uint32_t>(count());
    for (unsigned n = 0; n < kAlarms; ++n) {
      if ((reg_(ARMED) & bit(n)) == 0 || reg_(ALARM + 4 * n) != now) continue;
      reg_(ARMED) &= ~bit(n);
      reg_(INTR) |= bit(n);
    }
    update_irqs();
    plan();
  }
  uint32_t pending() const { return (reg_(INTR) & reg_(INTE)) | reg_(INTF); }
  void update_irqs() {
    for (unsigned n = 0; n < kAlarms; ++n) set_irq(n, (pending() & bit(n)) != 0);
  }

  uint32_t on_read(uint32_t reg) override {
    if (reg == TIMELR) latched_high_ = static_cast<uint32_t>(count() >> 32);
    return value(reg);
  }
  std::optional<Time> steady_until(uint32_t reg) const override {
    const uint64_t now = count(), high = now >> 32;
    const auto until = [&](uint64_t next) { return counting_.at(next - count_); };
    switch (reg) {
      case TIMELR: return latched_high_ == high ? std::optional(until(now + 1)) : std::nullopt;
      case TIMERAWL: return until(now + 1);
      case TIMERAWH: return until((high + 1) << 32);
      default: return kNever;
    }
  }
  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case TIMEHW:
      case TIMELW: return 0;
      case TIMEHR: return latched_high_;
      case TIMELR:
      case TIMERAWL: return static_cast<uint32_t>(count());
      case TIMERAWH: return static_cast<uint32_t>(count() >> 32);
      case INTS: return pending();
      default: return reg_(reg);
    }
  }
  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case TIMEHW: return restart_from(uint64_t{value} << 32 | reg_(TIMELW));
      case ARMED:
        reg_(ARMED) &= ~value;
        return plan();
      case PAUSE: {
        const uint64_t reached = count();
        reg_(PAUSE) = value;
        return restart_from(reached);
      }
      case INTR: reg_(INTR) &= ~value; return update_irqs();
      case INTE:
      case INTF: reg_(reg) = value; return update_irqs();
      default: reg_(reg) = value;
    }
    if (reg >= ALARM && reg < ARMED) {
      reg_(ARMED) |= bit((reg - ALARM) / 4);
      plan();
    }
  }

  Watchdog* watchdog_ = nullptr;
  uint64_t count_ = 0;  // at counting_.start
  uint32_t latched_high_ = 0;
  TickClock counting_;
};

// RTC (datasheet 4.8).  It starts when firmware loads a date.
class Rtc final : public Model {
 public:
  enum : uint32_t {
    CLKDIV_M1 = 0x00, SETUP_0 = 0x04, SETUP_1 = 0x08, CTRL = 0x0C, IRQ_SETUP_0 = 0x10, IRQ_SETUP_1 = 0x14,
    RTC_1 = 0x18, RTC_0 = 0x1C, INTR = 0x20, INTE = 0x24, INTF = 0x28,
    INTS = 0x2C,
  };
  Rtc(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{CLKDIV_M1, "CLKDIV_M1", 0, 0xFFFF}, {SETUP_0, "SETUP_0", 0, kDateBits},
               {SETUP_1, "SETUP_1", 0, kTimeBits}, {CTRL, "CTRL", 0, 0x111},
               {IRQ_SETUP_0, "IRQ_SETUP_0", 0, 0x17FF'FF1F}, {IRQ_SETUP_1, "IRQ_SETUP_1", 0, 0xF71F'3F3F},
               {RTC_1, "RTC_1", 0, 0}, {RTC_0, "RTC_0", 0, 0}, {INTR, "INTR", 0, 0}, {INTE, "INTE", 0, 1},
               {INTF, "INTF", 0, 1}, {INTS, "INTS", 0, 0}}) {}

 private:
  static constexpr uint32_t kDateBits = 0xFF'FF1F, kTimeBits = 0x71F'3F3F;
  static constexpr uint32_t kEnable = bit(0), kActive = bit(1), kLoad = bit(4), kNoLeapYear = bit(8);
  static constexpr uint32_t kMatchEnable = bit(28), kMatchActive = bit(29);

  struct Date {
    uint32_t year = 0, month = 0, day = 0, weekday = 0, second = 0;  // second: of the day
    uint32_t date_register() const { return year << 12 | month << 8 | day; }
    uint32_t time_register() const {
      return weekday << 24 | second / 3600 << 16 | second / 60 % 60 << 8 | second % 60;
    }
  };

  void on_reset() override {
    date_ = {};
    counting_ = {};
    latched_ = 0;
  }
  void on_state(StateIo& io) override {
    io(date_.year, date_.month, date_.day, date_.weekday, date_.second, counting_.start, counting_.hz,
       counting_from_, latched_);
  }
  bool active() const { return (reg_(CTRL) & kEnable) != 0; }
  uint64_t divider() const { return uint64_t{reg_(CLKDIV_M1)} + 1; }

  unsigned days_in_month(const Date& date) const {
    static constexpr std::array<uint8_t, 13> kDays = {31, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    const bool leap = date.year % 4 == 0 && (reg_(CTRL) & kNoLeapYear) == 0;
    return date.month == 2 && leap ? 29 : date.month < kDays.size() ? kDays[date.month] : 31;
  }
  Date present() const {
    Date date = date_;
    const uint64_t passed = (counting_from_ + counting_.ticks(chip_.now())) / divider();
    const uint64_t seconds = date.second + passed;
    date.second = static_cast<uint32_t>(seconds % 86400);
    for (uint64_t days = seconds / 86400; days > 0; --days) {
      date.weekday = (date.weekday + 1) % 7;
      if (++date.day <= days_in_month(date)) continue;
      date.day = 1;
      if (++date.month <= 12) continue;
      date.month = 1;
      date.year = (date.year + 1) & 0xFFF;
    }
    return date;
  }
  void rebase() {
    const uint64_t counted = counting_from_ + counting_.ticks(chip_.now());
    date_ = present();
    counting_from_ = counted % divider();
    counting_ = {.start = chip_.now(), .hz = active() ? clocks().hz(Clocks::kRtc) : 0};
    plan();
  }
  void clocks_changed() override {
    if (!held_in_reset() && active() && counting_.hz != clocks().hz(Clocks::kRtc)) rebase();
  }

  // Look at the alarm every second while it is on.
  void plan() {
    const uint64_t counted = counting_from_ + counting_.ticks(chip_.now());
    const bool looks = active() && (reg_(IRQ_SETUP_0) & kMatchEnable) != 0;
    chip_.schedule(*this, looks ? counting_.at((counted / divider() + 1) * divider() - counting_from_) : kNever);
    set_irq(0, ((matches() ? 1 : 0) & reg_(INTE)) != 0 || reg_(INTF) != 0);
  }
  void on_time() override { rebase(); }

  bool matches() const {
    const uint32_t date_wanted = reg_(IRQ_SETUP_0), time_wanted = reg_(IRQ_SETUP_1);
    if (!active() || (date_wanted & kMatchEnable) == 0) return false;
    const Date now = present();
    const uint32_t date = now.date_register(), time = now.time_register();
    const auto differs = [](uint32_t is, uint32_t wanted, unsigned enable, unsigned low, unsigned count) {
      return (wanted & bit(enable)) != 0 && bits(is, low, count) != bits(wanted, low, count);
    };
    return !differs(date, date_wanted, 26, 12, 12) && !differs(date, date_wanted, 25, 8, 4) &&
           !differs(date, date_wanted, 24, 0, 5) && !differs(time, time_wanted, 31, 24, 3) &&
           !differs(time, time_wanted, 30, 16, 5) && !differs(time, time_wanted, 29, 8, 6) &&
           !differs(time, time_wanted, 28, 0, 6);
  }

  uint32_t on_read(uint32_t reg) override {
    if (reg == RTC_0) latched_ = present().date_register();
    return value(reg);
  }
  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case CTRL: return reg_(CTRL) | (active() ? kActive : 0);
      case IRQ_SETUP_0: return reg_(reg) | ((reg_(reg) & kMatchEnable) != 0 ? kMatchActive : 0);
      case RTC_0: return present().time_register();
      case RTC_1: return latched_;
      case INTR: return matches() ? 1 : 0;
      case INTS: return ((matches() ? 1 : 0) & reg_(INTE)) | reg_(INTF);
      default: return reg_(reg);
    }
  }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CLKDIV_M1 && active()) rebase();
    if (reg == CTRL) {
      rebase();
      reg_(CTRL) = value & ~kLoad;
      if ((value & kLoad) != 0) load();
      return rebase();
    }
    reg_(reg) = value;
    if (reg >= IRQ_SETUP_0) plan();
  }
  void load() {
    const uint32_t date = reg_(SETUP_0), time = reg_(SETUP_1);
    date_ = {.year = bits(date, 12, 12), .month = bits(date, 8, 4), .day = bits(date, 0, 5), .weekday = bits(time, 24, 3),
             .second = bits(time, 16, 5) * 3600 + bits(time, 8, 6) * 60 + bits(time, 0, 6)};
    counting_from_ = 0;
    counting_.start = chip_.now();
  }

  Date date_;  // at counting_.start
  uint64_t counting_from_ = 0;  // periods of clk_rtc into its second
  TickClock counting_;
  uint32_t latched_ = 0;
};

}  // namespace

std::unique_ptr<Model> make_timer(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Timer>(chip, spec); }
std::unique_ptr<Model> make_rtc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Rtc>(chip, spec); }

}  // namespace costar::target::rp2040
