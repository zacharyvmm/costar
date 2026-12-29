#include "costar/target/stm32/rtc.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <utility>

#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/pwr.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

// CR
constexpr uint32_t kTimestampFalling = bit(3), kBypassShadow = bit(5), k12Hours = bit(6), kCoarseCalibration = bit(7), kAlarmAOn = bit(8), kAlarmBOn = bit(9),
                   kWakeupOn = bit(10), kTimestampOn = bit(11), kAlarmAIe = bit(12), kAlarmBIe = bit(13), kWakeupIe = bit(14),
                   kTimestampIe = bit(15), kAddHour = bit(16), kSubtractHour = bit(17);
// ISR
constexpr uint32_t kAlarmAWritable = bit(0), kAlarmBWritable = bit(1), kWakeupWritable = bit(2), kCalendarSet = bit(4),
                   kSynchronised = bit(5), kInitialising = bit(6), kInitialise = bit(7), kAlarmA = bit(8), kAlarmB = bit(9),
                   kWakeup = bit(10), kTimestamp = bit(11), kTimestampMissed = bit(12);
constexpr uint32_t tamper_flag(unsigned input) { return bit(13 + input); }
constexpr uint32_t kEvents = 0xFF00;  // also TAMP3F, where there is one
constexpr uint32_t kTampers = 0xE000;
// TAFCR
constexpr uint32_t kTamperIe = bit(2);
constexpr unsigned kTamperFields[] = {0, 3, 5};
constexpr uint32_t tamper_enable(unsigned input) { return bit(kTamperFields[input]); }
constexpr uint32_t tamper_active(unsigned input) { return bit(kTamperFields[input] + 1); }  // falling edge, or high level
constexpr uint32_t tamper_own_ie(unsigned input) { return bit(16 + 3 * input); }  // not on the F4
constexpr uint32_t kTamperExceptions = 0x01B6'0000;  // TAMPxNOERASE, TAMPxMF: not on the F4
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

}  // namespace

void Rtc::pin_changed(const Gpio&, unsigned, bool) {
  look_at_pins();
  schedule_next();
  update();
}

void Rtc::clocks_changed() {
  const uint64_t hz = rcc()->rtc_clock();
  if (hz == clock_.hz) return;
  rebase();
  clock_.hz = hz;
  schedule_next();
}

void Rtc::backup_domain_reset() {
  start_over();
  schedule_next();
  update();
}

Registers Rtc::table(const PeripheralSpec& spec) {
  Registers all = {{TR, "TR"}, {DR, "DR", 0x2101}, {CR, "CR"}, {ISR, "ISR", 7}, {PRER, "PRER", 0x007F'00FF},
                   {WUTR, "WUTR", 0xFFFF}, {ALRMAR, "ALRMAR"}, {ALRMBR, "ALRMBR"}, {WPR, "WPR"},
                   {SSR, "SSR"}, {SHIFTR, "SHIFTR"}, {TSTR, "TSTR"}, {TSDR, "TSDR"}, {TSSSR, "TSSSR"}, {CALR, "CALR"},
                   {ALRMASSR, "ALRMASSR"}, {ALRMBSSR, "ALRMBSSR"}};
  const bool is_f4 = text_param(spec, "tampers", "").empty();
  all.push_back({TAFCR, is_f4 ? "TAFCR" : "TAMPCR"});
  all.push_back(is_f4 ? Register{CALIBR, "CALIBR"} : Register{OR, "OR"});
  for (uint32_t i = 0; i < int_param(spec, "backups", 20); ++i) all.push_back({BKP0R + 4 * i, std::format("BKP{}R", i)});
  return all;
}

namespace {

std::vector<PinName> tamper_pins(const PeripheralSpec& spec) {
  const std::string tampers = text_param(spec, "tampers", "");
  if (tampers.empty()) return {parse_pin("gpioc.13", "RTC_AF1"), parse_pin(text_param(spec, "af2", "gpioi.8"), spec.name + ": af2")};
  std::vector<PinName> pins;
  for (const std::string& pin : words(tampers)) pins.push_back(parse_pin(pin, spec.name + ": tampers"));
  if (pins.size() > 3) throw std::invalid_argument(spec.name + ": at most 3 tamper inputs");
  return pins;
}

}  // namespace

Rtc::Rtc(Chip& chip, const PeripheralSpec& spec) : Rtc(chip, spec, table(spec)) {}

Rtc::Rtc(Chip& chip, const PeripheralSpec& spec, Registers shown)
    : Model(chip, spec, std::move(shown)),
      names_(table(spec)),
      chooses_pins_(text_param(spec, "tampers", "").empty()),
      pins_(tamper_pins(spec)),
      backups_(static_cast<unsigned>(int_param(spec, "backups", 20))),
      alarm_line_(static_cast<unsigned>(int_param(spec, "exti_alarm", 17))),
      tamper_line_(static_cast<unsigned>(int_param(spec, "exti_tamper", 21))),
      wakeup_line_(static_cast<unsigned>(int_param(spec, "exti_wakeup", 22))) {
  if (backups_ > (kEnd - BKP0R) / 4) throw std::invalid_argument(name() + ": at most 32 backup registers");
}

std::string Rtc::title(uint32_t reg) const {
  const auto known = std::ranges::find(names_, reg, &Register::offset);
  return known == names_.end() ? std::format("offset 0x{:02x}", reg) : known->name;
}

void Rtc::connect() {
  exti_ = part<Exti>("exti");
  pwr_ = part<Pwr>("pwr");
  for (size_t i = 0; i < pins_.size(); ++i) {
    ports_[i] = part<Gpio>(pins_[i].port);
    if (ports_[i] != nullptr) ports_[i]->add_listener(pins_[i].pin, *this);
  }
}

void Rtc::on_reset() {
  if (power_on()) start_over();
  unlock_step_ = 0;
  read_at_.reset();
  schedule_next();
  update();
}

void Rtc::start_over() {
  held_.fill(0);
  for (const Register& r : names_) held(r.offset) = r.reset;
  clock_ = {chip_.now(), rcc() != nullptr ? rcc()->rtc_clock() : 32'768};
  base_seconds_ = 0;
  weekday_ = 1;  // as DR's reset value says
  base_ticks_ = 0;
  odd_date_ = 0;
  odd_day_ = kNoDay;
  ready_at_ = 0;
  wakeup_from_ = 0;
  tampered_ = {};
  tamper_at_.fill(kNever);
  stamp_level_ = false;
  unlock_step_ = 0;
  read_at_.reset();
  chip_.schedule(*this, kNever);
}

void Rtc::on_state(StateIo& io) {
  io(held_, clock_, base_seconds_, base_ticks_, weekday_, odd_date_, odd_day_, ready_at_, wakeup_from_, unlock_step_, read_at_, next_alarm_, next_wakeup_, tampered_,
     tamper_at_, stamp_level_);
}

// ── Time ───────────────────────────────────────────────────────────

uint64_t Rtc::calibrated(uint64_t ticks) const {
  const int64_t added = (bits(held(CALR), 15, 1) != 0 ? 512 : 0) - int64_t{bits(held(CALR), 0, 9)};
  const auto cycles = static_cast<int64_t>(ticks >> 20), rest = static_cast<int64_t>(ticks & 0xF'FFFF);
  return static_cast<uint64_t>(static_cast<int64_t>(ticks) + cycles * added + (rest * added >> 20));
}

Time Rtc::time_of(uint64_t counted) const {
  if (clock_.hz == 0) return kNever;
  uint64_t ticks = counted;
  while (calibrated(ticks) < counted) ticks += std::max<uint64_t>(counted - calibrated(ticks), 1);
  while (ticks > 0 && calibrated(ticks - 1) >= counted) --ticks;
  return clock_.at(ticks);
}

void Rtc::rebase() {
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

uint32_t Rtc::time_register(uint64_t seconds) const {
  const auto of_day = static_cast<uint32_t>(seconds % kSecondsPerDay);
  uint32_t hours = of_day / 3600;
  uint32_t afternoon = 0;
  if ((held(CR) & k12Hours) != 0) {
    afternoon = hours >= 12 ? 1 : 0;
    hours = hours % 12 == 0 ? 12 : hours % 12;
  }
  return afternoon << 22 | to_bcd(hours) << 16 | to_bcd(of_day / 60 % 60) << 8 | to_bcd(of_day % 60);
}

uint32_t Rtc::date_register(uint64_t seconds) const {
  const uint64_t days = seconds / kSecondsPerDay;
  const auto weekday = static_cast<uint32_t>((weekday_ - 1 + days - base_seconds_ / kSecondsPerDay) % 7 + 1);
  if (days == odd_day_) return odd_date_ | weekday << 13;
  const Date date = date_of(days);
  return to_bcd(date.year) << 16 | weekday << 13 | to_bcd(date.month) << 8 | to_bcd(date.day);
}

uint32_t Rtc::hours_of(uint32_t reg) const {
  const uint32_t hours = from_bcd(bits(reg, 16, 6));
  if ((held(CR) & k12Hours) == 0) return hours;
  return hours % 12 + (bits(reg, 22, 1) != 0 ? 12 : 0);
}

// ── Registers ──────────────────────────────────────────────────────

uint32_t Rtc::value(uint32_t reg) const {
  const Time at = read_at_.value_or(chip_.now());
  switch (reg) {
    case TR: return time_register(base_seconds_ + elapsed(at) / ticks_per_second());
    case DR: return date_register(base_seconds_ + elapsed(at) / ticks_per_second());
    case SSR: return sync_divider() - 1 - static_cast<uint32_t>(elapsed(at) % ticks_per_second() / async_divider());
    case ISR: {
      uint32_t status = held(ISR) & (kEvents | kInitialise);
      const bool ready = chip_.now() >= ready_at_ && clock_.hz != 0;
      if ((held(CR) & kAlarmAOn) == 0) status |= kAlarmAWritable;
      if ((held(CR) & kAlarmBOn) == 0) status |= kAlarmBWritable;
      if ((held(CR) & kWakeupOn) == 0) status |= kWakeupWritable;
      if (bits(date_register(base_seconds_), 16, 8) != 0) status |= kCalendarSet;
      if (ready) status |= initialising() ? kInitialising : kSynchronised;
      return status;
    }
    case WPR:
    case SHIFTR: return 0;
    default: return held(reg);
  }
}

std::optional<Time> Rtc::steady_until(uint32_t reg) const {
  if (reg != ISR) return std::nullopt;
  return clock_.hz != 0 && chip_.now() < ready_at_ ? ready_at_ : kNever;
}

uint32_t Rtc::on_read(uint32_t reg) {
  if ((held(CR) & kBypassShadow) == 0) {
    if ((reg == TR || reg == SSR) && !read_at_) read_at_ = chip_.now();
    if (reg == DR) {
      const uint32_t result = Rtc::value(DR);
      read_at_.reset();
      return result;
    }
  }
  return Rtc::value(reg);
}

void Rtc::on_write(uint32_t reg, uint32_t value) {
  if (pwr_ != nullptr && !pwr_->backup_writable()) {
    return warn_once(reg | 1, title(reg) + " is written while the backup domain is protected (PWR_CR.DBP): ignored");
  }
  if (reg >= BKP0R) {
    held(reg) = value;
    return;
  }
  if (reg == WPR) return unlock(value & 0xFF);
  if (reg == OR) {
    held(OR) = value;
    return;
  }
  if (reg == TAFCR) {
    return write_tamper_control(value);
  }
  // ISR's flags can be cleared without the key.
  if (reg == ISR) clear_events(~value & kEvents);
  if (unlock_step_ != 2) {
    if (reg == ISR) schedule_next();
    if (reg != ISR) warn_once(reg | 2, title(reg) + " is written while it is protected (RTC_WPR): ignored");
    return update();
  }
  write_unlocked(reg, value);
  schedule_next();
  update();
}

void Rtc::unlock(uint32_t key) {
  if (unlock_step_ == 0 && key == 0xCA) {
    unlock_step_ = 1;
  } else if (unlock_step_ == 1 && key == 0x53) {
    unlock_step_ = 2;
  } else {
    unlock_step_ = key == 0xCA ? 1 : 0;
  }
}

void Rtc::write_unlocked(uint32_t reg, uint32_t value) {
  switch (reg) {
    case TR: case DR: case PRER:
      if (!initialising()) return warn_once(reg | 3, title(reg) + " is written outside initialisation mode: ignored");
      return reg == TR ? set_time(value) : reg == DR ? set_date(value) : set_prescaler(value);
    case ISR: return write_status(value);
    case CR: return write_control(value);
    case CALR:
      rebase();
      held(CALR) = value & 0xE1FF;
      return;
    case SHIFTR: return shift(value);
    case WUTR: held(WUTR) = value & 0xFFFF; return;
    case SSR: case TSTR: case TSDR: case TSSSR: return;
    default: held(reg) = value;
  }
}

void Rtc::write_status(uint32_t value) {
  const bool enter = (value & kInitialise) != 0;
  if (enter != initialising()) {
    rebase();
    if (enter) base_ticks_ = 0;
    held(ISR) = (held(ISR) & ~kInitialise) | (enter ? kInitialise : 0);
    synchronise();
  } else if ((value & kSynchronised) == 0 && !enter) {
    synchronise();
  }
  read_at_.reset();
}

void Rtc::write_control(uint32_t value) {
  if (chooses_pins_ && (value & kCoarseCalibration) != 0) return unsupported("coarse calibration (RTC_CR.DCE)");
  const uint32_t before = held(CR);
  held(CR) = value & ~(kAddHour | kSubtractHour) & (chooses_pins_ ? 0xFF'FFFF : ~0u);  // the later ones have more bits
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

void Rtc::clear_events(uint32_t flags) {
  held(ISR) &= ~flags;
  if ((flags & kTimestamp) != 0) held(TSTR) = held(TSDR) = held(TSSSR) = 0;
}

void Rtc::set_time(uint32_t value) {
  const uint32_t of_day = hours_of(value) * 3600 + from_bcd(bits(value, 8, 7)) * 60 + from_bcd(bits(value, 0, 7));
  base_seconds_ = base_seconds_ / kSecondsPerDay * kSecondsPerDay + of_day;
  base_ticks_ = 0;
}

void Rtc::set_date(uint32_t value) {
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

void Rtc::set_prescaler(uint32_t value) {
  held(PRER) = value & 0x7F'7FFF;
  base_ticks_ = 0;
}

void Rtc::shift(uint32_t value) {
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

// ── Tampering and time stamps ──────────────────────────────────────

bool Rtc::stamp_pin() const { return pin(chooses_pins_ ? bits(held(TAFCR), kTimestampPin, 1) : 0); }

bool Rtc::tamper_pin(unsigned input) const {
  const bool first_moves = chooses_pins_ && input == 0;
  return pin(first_moves ? bits(held(TAFCR), kTamper1Pin, 1) : input);
}

uint32_t Rtc::tamper_control() const { return held(TAFCR); }

void Rtc::write_tamper_control(uint32_t value) {
  if (!chooses_pins_ && (value & kTamperExceptions) != 0) {
    return unsupported("a tamper input that leaves the backup registers or its flag alone (TAMPxNOERASE, TAMPxMF)");
  }
  held(TAFCR) = value & (chooses_pins_ ? 0x7'FF9F : 0x1FF'FFFF);
  look_at_pins();
  schedule_next();
  update();
}

uint32_t Rtc::tamper_flags() const { return bits(held(ISR), 13, 3); }

void Rtc::clear_tamper_flags(uint32_t inputs) {
  held(ISR) &= ~(inputs << 13 & kTampers);
  update();
}

uint32_t Rtc::backup(unsigned n) const { return held(BKP0R + 4 * n); }
void Rtc::write_backup(unsigned n, uint32_t value) { held(BKP0R + 4 * n) = value; }

void Rtc::look_at_pins() {
  const uint32_t control = held(TAFCR);
  const uint32_t filter = bits(control, 11, 2);
  for (unsigned i = 0; i < pins_.size(); ++i) {
    const bool level = tamper_pin(i);
    const bool active_level = ((control & tamper_active(i)) != 0) == (filter != 0);
    const bool active = (control & tamper_enable(i)) != 0 && level == active_level;
    if (active && !tampered_[i]) {
      if (filter == 0) tamper(i); else tamper_at_[i] = sampled(filter);
    }
    if (!active) tamper_at_[i] = kNever;
    tampered_[i] = active;
  }
  const bool stamp_level = stamp_pin();
  const bool stamp_edge = stamp_level != stamp_level_ && stamp_level == ((held(CR) & kTimestampFalling) == 0);
  stamp_level_ = stamp_level;
  if (stamp_edge && (held(CR) & kTimestampOn) != 0) stamp();
}

Time Rtc::sampled(uint32_t filter) const {
  if (clock_.hz == 0) return kNever;
  const uint64_t ticks_per_sample = 32'768u >> bits(held(TAFCR), 8, 3);
  return time_add(chip_.now(), ticks_to_ns(ticks_per_sample << filter, clock_.hz));
}

void Rtc::tamper(unsigned input) {
  held(ISR) |= tamper_flag(input);
  for (unsigned i = 0; i < backups_; ++i) held(BKP0R + 4 * i) = 0;
  if (stamps_tampers()) stamp();
}

void Rtc::stamp() {
  if ((held(ISR) & kTimestamp) != 0) {
    held(ISR) |= kTimestampMissed;
    return;
  }
  held(ISR) |= kTimestamp;
  const uint64_t passed = elapsed(chip_.now());
  const uint64_t seconds = base_seconds_ + passed / ticks_per_second();
  constexpr uint32_t kWithoutYear = 0xFFFF;
  held(TSTR) = time_register(seconds);
  held(TSDR) = date_register(seconds) & kWithoutYear;
  held(TSSSR) = sync_divider() - 1 - static_cast<uint32_t>(passed % ticks_per_second() / async_divider());
}

// ── Alarms and wake-up ─────────────────────────────────────────────

bool Rtc::day_matches(uint32_t alarm, uint64_t day) const {
  if (bits(alarm, 31, 1) != 0) return true;
  const uint32_t wanted = bits(alarm, 24, 6);
  if (bits(alarm, 30, 1) == 0) return bits(date_register(day * kSecondsPerDay), 0, 6) == wanted;
  return (weekday_ - 1 + day - base_seconds_ / kSecondsPerDay) % 7 + 1 == (wanted & 0xF);
}

std::optional<uint32_t> Rtc::second_matching(uint32_t alarm, uint32_t from) const {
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

uint64_t Rtc::next_alarm(uint32_t alarm, uint32_t sub_seconds, uint64_t after) const {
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

uint64_t Rtc::wakeup_period() const {
  const uint64_t count = uint64_t{held(WUTR)} + 1;
  const uint32_t selection = bits(held(CR), 0, 3);
  if (selection < 4) return count * (16u >> selection);
  return (count + (selection >= 6 ? 0x10000 : 0)) * ticks_per_second();
}

Time Rtc::alarm_time(uint32_t enable, uint32_t alarm, uint32_t sub_seconds) const {
  if ((held(CR) & enable) == 0) return kNever;
  const uint64_t ticks = next_alarm(held(alarm), held(sub_seconds), elapsed(chip_.now()));
  return ticks == UINT64_MAX ? kNever : time_of(ticks - base_ticks_);
}

void Rtc::schedule_next() {
  next_alarm_ = {kNever, kNever};
  next_wakeup_ = kNever;
  if (clock_.hz != 0 && !initialising()) {
    next_alarm_ = {alarm_time(kAlarmAOn, ALRMAR, ALRMASSR), alarm_time(kAlarmBOn, ALRMBR, ALRMBSSR)};
  }
  if (clock_.hz != 0 && (held(CR) & kWakeupOn) != 0) {
    const auto now = static_cast<int64_t>(calibrated(clock_.ticks(chip_.now())));
    const uint64_t period = wakeup_period();
    const uint64_t passed = static_cast<uint64_t>(now - wakeup_from_) / period;
    next_wakeup_ = time_of(static_cast<uint64_t>(wakeup_from_ + static_cast<int64_t>((passed + 1) * period)));
  }
  chip_.schedule(*this, std::min({next_alarm_[0], next_alarm_[1], next_wakeup_, tamper_at_[0], tamper_at_[1], tamper_at_[2]}));
}

void Rtc::on_time() {
  const Time now = chip_.now();
  if (next_alarm_[0] <= now) held(ISR) |= kAlarmA;
  if (next_alarm_[1] <= now) held(ISR) |= kAlarmB;
  if (next_wakeup_ <= now) held(ISR) |= kWakeup;
  for (unsigned i = 0; i < pins_.size(); ++i) {
    if (tamper_at_[i] > now) continue;
    tamper(i);
    tamper_at_[i] = sampled(bits(held(TAFCR), 11, 2));  // it goes on sampling
  }
  schedule_next();
  update();
}

void Rtc::update() {
  const auto active = [&](uint32_t flag, uint32_t enable) { return (held(ISR) & flag) != 0 && (held(CR) & enable) != 0; };
  const bool alarm = active(kAlarmA, kAlarmAIe) || active(kAlarmB, kAlarmBIe);
  const bool wakeup = active(kWakeup, kWakeupIe);
  bool tampered = active(kTimestamp, kTimestampIe);
  for (unsigned i = 0; i < pins_.size(); ++i) {
    const uint32_t enables = kTamperIe | (chooses_pins_ ? 0 : tamper_own_ie(i));
    tampered |= (held(ISR) & tamper_flag(i)) != 0 && (held(TAFCR) & enables) != 0;
  }
  if (irq_lines().size() == 1) {
    set_irq(0, tampered || wakeup || alarm);
  } else {
    set_irq(0, tampered);
    set_irq(1, wakeup);
    set_irq(2, alarm);
  }
  if (pwr_ != nullptr) pwr_->rtc_event(alarm || wakeup || tampered);
  if (exti_ == nullptr) return;
  exti_->set_line(alarm_line_, alarm);
  exti_->set_line(tamper_line_, tampered);
  exti_->set_line(wakeup_line_, wakeup);
}

std::unique_ptr<Peripheral> make_rtc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Rtc>(chip, spec); }

}  // namespace costar::target::stm32
