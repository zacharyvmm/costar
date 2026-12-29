#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

class Exti;
class Pwr;

// The real-time clock of all families but the F1 (RM0090 ch. 26, RM0351 ch. 38):
// calendar, sub-seconds, alarms, periodic wake-up, smooth calibration, tampering,
// time stamps, write protection and the backup registers.  It keeps running and keeps
// its registers through resets.
//
// The calendar is worked out from RTCCLK's ticks since it was set, so it costs
// nothing until an alarm or wake-up is due.  A chip's RTC holds whatever the
// battery kept; this one starts at 2000-01-01 00:00:00.
//
// This is the F4's, and with other parameters that of the F0, F3, F7, H7, L0, L4 and
// WB.  Later ones moved the registers: they are views of this (rtc_v3.cpp).
//
// Tampering and time stamps look at the pins themselves.  Interrupts go through EXTI
// lines, or straight to the core if the board gives `irqs`: one for everything, or
// tampering and time stamps, wake-up, alarms.
//
// Unsupported: coarse calibration, tamper inputs that leave the backup registers or
// the flag alone (TAMPxNOERASE, TAMPxMF).
//
// Board parameters:
//   tampers       the pins of the tamper inputs, the first of which is the time stamp's
//                 too: "gpioc.13 gpioa.0 gpioe.6".  Without it, they are the F4's
//                 RTC_AF1 (PC13) and RTC_AF2, between which firmware chooses
//   af2           RTC_AF2: PI8 or PA0
//   backups       backup registers (20)
//   exti_alarm, exti_tamper, exti_wakeup   EXTI lines (17, 21, 22)
class Rtc : public Model, public PinListener {
 public:
  Rtc(Chip& chip, const PeripheralSpec& spec);

  void pin_changed(const Gpio& port, unsigned pin, bool level) override;
  void clocks_changed() override;
  void backup_domain_reset() override;

  // ── For the TAMP of later chips, which has these registers ──────────
  uint32_t tamper_control() const;
  void write_tamper_control(uint32_t value);
  uint32_t tamper_flags() const;  // one bit for each input
  void clear_tamper_flags(uint32_t inputs);
  uint32_t backup(unsigned n) const;
  void write_backup(unsigned n, uint32_t value);

 protected:
  // The registers, by their offsets in the F4's.
  enum : uint32_t {
    TR = 0x00, DR = 0x04, CR = 0x08, ISR = 0x0C, PRER = 0x10, WUTR = 0x14, CALIBR = 0x18, ALRMAR = 0x1C, ALRMBR = 0x20,
    WPR = 0x24, SSR = 0x28, SHIFTR = 0x2C, TSTR = 0x30, TSDR = 0x34, TSSSR = 0x38, CALR = 0x3C, TAFCR = 0x40,
    ALRMASSR = 0x44, ALRMBSSR = 0x48, OR = 0x4C, BKP0R = 0x50, kEnd = 0xD0,
  };
  // For a view that has them elsewhere.
  Rtc(Chip& chip, const PeripheralSpec& spec, Registers shown);

  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t reg) const override;
  // Reading the time (or sub-seconds) holds all three until the date is read.
  uint32_t on_read(uint32_t reg) override;
  void on_write(uint32_t reg, uint32_t value) override;
  // Tampering stamps the time too.
  virtual bool stamps_tampers() const { return (tamper_control() & bit(7)) != 0; }

 private:
  static Registers table(const PeripheralSpec& spec);
  uint32_t& held(uint32_t reg) { return held_[reg / 4]; }
  uint32_t held(uint32_t reg) const { return held_[reg / 4]; }
  std::string title(uint32_t reg) const;

  void connect() override;
  bool in_backup_domain(uint32_t) const override { return true; }
  void on_reset() override;
  void on_state(StateIo& io) override;
  void on_time() override;
  void start_over();

  // ── Time ────────────────────────────────────────────────────────────

  uint32_t async_divider() const { return bits(held(PRER), 16, 7) + 1; }
  uint32_t sync_divider() const { return bits(held(PRER), 0, 15) + 1; }
  uint64_t ticks_per_second() const { return uint64_t{async_divider()} * sync_divider(); }
  bool initialising() const { return (held(ISR) & bit(7)) != 0; }

  // RTCCLK ticks since clock_ started, as the smooth calibration has them:
  // some are left out or added in every 2^20.
  uint64_t calibrated(uint64_t ticks) const;
  Time time_of(uint64_t counted) const;

  // Ticks of the calendar since base_seconds_.
  uint64_t elapsed(Time at) const { return initialising() ? base_ticks_ : base_ticks_ + calibrated(clock_.ticks(at)); }

  // Count from now, before something the calculation depends on changes.
  void rebase();
  uint32_t time_register(uint64_t seconds) const;
  uint32_t date_register(uint64_t seconds) const;
  uint32_t hours_of(uint32_t reg) const;

  // ── Registers ───────────────────────────────────────────────────────

  void unlock(uint32_t key);
  void write_unlocked(uint32_t reg, uint32_t value);

  // Two RTCCLK cycles of synchronisation.
  void synchronise() { ready_at_ = clock_.hz == 0 ? 0 : time_add(chip_.now(), ticks_to_ns(2, clock_.hz)); }

  void write_status(uint32_t value);
  void write_control(uint32_t value);
  void clear_events(uint32_t flags);
  void set_time(uint32_t value);
  void set_date(uint32_t value);
  void set_prescaler(uint32_t value);

  // Add a second (or not) and take off a fraction of one.
  void shift(uint32_t value);

  // ── Tampering and time stamps ───────────────────────────────────────

  bool pin(size_t function) const { return ports_[function] != nullptr && ports_[function]->level(pins_[function].pin); }
  bool stamp_pin() const;
  bool tamper_pin(unsigned input) const;

  // Without a filter, tampering is an edge, and also being at the level after
  // it when detection is switched on.  With one it is a level that 2, 4 or 8
  // samples find.
  void look_at_pins();

  // When a level that begins now has been sampled often enough.
  Time sampled(uint32_t filter) const;
  void tamper(unsigned input);
  void stamp();

  // ── Alarms and wake-up ──────────────────────────────────────────────

  bool day_matches(uint32_t alarm, uint64_t day) const;

  // The first second of the day, from `from` on, that an alarm matches.
  std::optional<uint32_t> second_matching(uint32_t alarm, uint32_t from) const;

  // The first tick after `after` (both since base_seconds_) at which an alarm
  // goes off.
  uint64_t next_alarm(uint32_t alarm, uint32_t sub_seconds, uint64_t after) const;
  uint64_t wakeup_period() const;
  Time alarm_time(uint32_t enable, uint32_t alarm, uint32_t sub_seconds) const;
  void schedule_next();
  void update();

  const Registers names_;  // the F4's, for messages and reset values
  const bool chooses_pins_;  // TAFCR says which of two pins an input has
  const std::vector<PinName> pins_;
  const unsigned backups_;
  const unsigned alarm_line_, tamper_line_, wakeup_line_;
  std::array<Gpio*, 3> ports_{};
  Exti* exti_ = nullptr;
  Pwr* pwr_ = nullptr;

  std::array<uint32_t, kEnd / 4> held_{};
  // The calendar was at base_seconds_ since 2000 and base_ticks_ when clock_
  // started; that day was weekday_ (1 is Monday).
  TickClock clock_;
  uint64_t base_seconds_ = 0;
  uint64_t base_ticks_ = 0;
  uint32_t weekday_ = 1;
  // Firmware set a date that does not exist, on this day.
  uint32_t odd_date_ = 0;
  uint64_t odd_day_ = UINT64_MAX;
  int64_t wakeup_from_ = 0;  // in ticks since clock_ started
  Time ready_at_ = 0;        // for INITF and RSF
  uint32_t unlock_step_ = 0;
  std::optional<Time> read_at_;
  std::array<Time, 2> next_alarm_{kNever, kNever};
  Time next_wakeup_ = kNever;
  std::array<bool, 3> tampered_{};                         // the pins are at their active levels
  std::array<Time, 3> tamper_at_{kNever, kNever, kNever};  // when the filter has seen enough
  bool stamp_level_ = false;
};

}  // namespace costar::target::stm32
