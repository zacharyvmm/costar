#pragma once

#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

// Power control, as the chip's other parts see it.  Each family has its own
// (pwr.cpp has the F4's).
class Pwr : public Model {
 public:
  // The DBP bit: firmware may write RTC, backup registers and RCC_BDCR.
  virtual bool backup_writable() const = 0;
  // An alarm, wake-up, time stamp or tamper interrupt of the RTC is there, or not any
  // more: it can wake the chip from standby.
  virtual void rtc_event(bool active) { (void)active; }

 protected:
  using Model::Model;
  // Flags follow writes, wake-ups and RCC in every family; none counts.
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  // `field` asks for standby in the next deep sleep: a warning, where the chip only sleeps then.
  void ask_for_standby(uint32_t reg, const char* field);
};

}  // namespace costar::target::stm32
