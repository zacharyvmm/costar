#pragma once

#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

// Power control (RM0090 ch. 5).  Voltage scaling, over-drive and the backup
// regulator are ready at once.  The supply never drops, so the voltage
// detector stays quiet.  A chip that enters stop mode only sleeps here: its
// clocks keep running, so time and wake-up are right and the consumption
// (which costar doesn't model) isn't.  Standby, which ends in a reset, is
// reported when it is asked for.
//
// Board parameters: over_drive (F42x, F446).
class Pwr final : public Model {
 public:
  Pwr(Chip& chip, const PeripheralSpec& spec);
  // PWR_CR.DBP: firmware may write RTC, backup registers and RCC_BDCR.
  bool backup_writable() const;

 private:
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  const bool over_drive_;
};

}  // namespace costar::target::stm32
