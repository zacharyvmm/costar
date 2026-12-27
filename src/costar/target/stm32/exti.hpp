#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "costar/target/stm32/model.hpp"
#include "costar/target/stm32/trigger.hpp"

namespace costar::target::stm32 {

// The system configuration controller (RM0090 ch. 9): which port's pin feeds
// each EXTI line, and what is at address 0: the flash after every reset (the
// boot pins aren't modelled), or SRAM if firmware asks.
class Syscfg final : public Model {
 public:
  Syscfg(Chip& chip, const PeripheralSpec& spec);
  // The port ('a', 'b', ...) that EXTI line `line` looks at.
  char exti_port(unsigned line) const;

 private:
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void on_reset() override { show_at_0(0); }
  void show_at_0(uint32_t mode);
};

// External interrupts (RM0090 ch. 12): edges on pins and on the chip's own
// wake-up lines, latched until firmware clears them.
//
// Board: `irqs` are the lines for EXTI 0, 1, 2, 3, 4, 5-9, 10-15, then 16
// (PVD), 17 (RTC alarm), 18 (USB FS wake-up), 19 (Ethernet wake-up), 20 (USB HS
// wake-up), 21 (RTC tamper and time stamp), 22 (RTC wake-up).
class Exti final : public Model, public TriggerSource {
 public:
  static constexpr unsigned kLines = 23;

  Exti(Chip& chip, const PeripheralSpec& spec);

  // A pin's level changed.
  void pin_changed(char port, unsigned pin, bool level);
  // The level of an internal line changed.
  void set_line(unsigned line, bool level);
  // SYSCFG connects other ports: that is no edge.
  void ports_changed();

 private:
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void on_write(uint32_t reg, uint32_t value) override;
  void on_reset() override;
  void connect() override;
  void on_state(StateIo& io) override { io(levels_); }
  void update_interrupts();

  Syscfg* syscfg_ = nullptr;
  uint32_t levels_ = 0;
};

}  // namespace costar::target::stm32
