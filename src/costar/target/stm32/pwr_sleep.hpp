#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/pwr.hpp"
#include "costar/target/stm32/rcc_base.hpp"

namespace costar::target::stm32 {

// Power control that puts the chip into stop mode, standby and shutdown.  A family's
// registers say which mode a deep sleep is, and keep the flags; what goes on in each mode
// is in RCC's table (modes.hpp).
//
// Stop: RCC stops the bus clocks; an interrupt or event wakes the core, on the clock
// RCC chose for that.  What waking costs in time isn't modelled: the core goes on at
// once.
//
// Standby and shutdown: every part but the backup domain and this one is reset, and memory
// is lost; a wake-up pin, the RTC or, in standby, the watchdog then resets the chip.
//
// An option byte may have the chip reset instead of entering a mode (Flash::low_power).
//
// Board parameters:
//   wakeup     the wake-up pins from 1 on, "-" for one the chip lacks: "gpioa.0 gpioc.13"
//   sram       memory that standby loses, as base:bytes: "0x20000000:0x18000" (the G0: unless
//              firmware asks to keep it)
//   sram2      memory that it loses unless firmware asks to keep it (L4, G4, WB)
class SleepingPwr : public Pwr, public PinListener {
 public:
  void core_sleeps(bool deeply) final;
  void pin_changed(const Gpio& port, unsigned pin, bool level) final;
  void rtc_event(bool active) final;

 protected:
  SleepingPwr(Chip& chip, const PeripheralSpec& spec, Registers registers);

  // ── What a family says ──────────────────────────────────────────────
  // The mode that a deep sleep is now.
  virtual Mode deep_sleep() const = 0;
  // Firmware asks to keep the memories that can be kept in standby.
  virtual bool asks_for_memory() const { return false; }
  // Whether this wake-up pin (from 0) is on, and which edge it is for.
  virtual bool pin_enabled(unsigned n) const = 0;
  virtual bool pin_falling(unsigned n) const { return (void)n, false; }
  virtual bool rtc_wakes() const { return true; }
  // A wake-up is flagged (and a chip whose flag nobody cleared can't go to standby).
  virtual void flag_pin(unsigned n) = 0;
  virtual void flag_rtc() {}
  virtual bool wakeup_flagged() const = 0;
  virtual void flag_stop() {}
  // Of the registers that standby keeps.
  virtual bool survives_standby(uint32_t reg) const = 0;

  bool in_backup_domain(uint32_t reg) const final { return mode_ == Mode::Standby && survives_standby(reg); }
  void on_reset() override;
  void on_state(StateIo& io) override { io(mode_, was_in_standby_, rtc_active_); }
  void connect() override;
  size_t wakeup_pins() const { return pins_.size(); }
  bool pin_high(unsigned n) const { return ports_[n] != nullptr && ports_[n]->level(pins_[n].pin); }
  // SBF: only firmware and the power clear it.
  bool was_in_standby() const { return was_in_standby_; }
  void clear_standby_flag() { was_in_standby_ = false; }
  // The RTC's line is high.
  bool rtc_active() const { return rtc_active_; }

 private:
  void lose(const std::vector<MemoryRange>& memories, InMode::Memory what_happens);
  void switch_off(const InMode& mode);
  void wake_by_reset();
  bool woken_by(InMode::Wakes source) const { return rcc_ != nullptr && in(rcc_->modes(), mode_).wakes_by(source); }

  const std::vector<std::string> pin_names_;
  std::vector<PinName> pins_;
  std::vector<const Gpio*> ports_;  // of pins_
  const std::vector<MemoryRange> sram_, sram2_;
  RccBase* rcc_ = nullptr;
  Flash* flash_ = nullptr;

  Mode mode_ = Mode::Run;  // where the chip is; sleep mode is none of its business
  bool was_in_standby_ = false;
  bool rtc_active_ = false;
};

}  // namespace costar::target::stm32
