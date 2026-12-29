#pragma once

#include <cstdint>
#include <vector>

#include "costar/target/stm32/model.hpp"
#include "costar/target/stm32/modes.hpp"

namespace costar::target::stm32 {

// Reset and clock control, as the chip's other parts see it: each family has
// its own registers (rcc_f4.cpp, ...) and this in common.
//
// It is also where the chip's other parts meet: they attach themselves, and it
// tells them their clocks, resets them, and joins the interrupt lines that
// several of them share.
class Rcc : public Model {
 public:
  void attach(Model& client);
  // Whether any part drives this interrupt line of the core.
  bool any_drives(unsigned line) const;

  // What goes on in each of the chip's modes.
  virtual const ModeTable& modes() const = 0;

  virtual uint64_t bus_rate(Gate::Bus bus) const = 0;
  // The timers' clock on an APB bus: twice the bus's when that is divided.
  virtual uint64_t timer_rate(Gate::Bus bus) const = 0;
  // The clock that `part` works with, where RCC lets firmware choose (a USART's,
  // an I2C's); 0 while its source is off.  A part learns of a change by clocks_changed().
  // The choice goes by the part's name.  A name that no rule tells is a mistake of the
  // board, and refused when the part attaches itself: see Model::has_own_clock().
  virtual uint64_t kernel_rate(const Model& part) const = 0;
  // The same, and 0 while the part's enable bit is off.  It may run while the
  // bus is stopped: such a part goes on working through stop mode.
  virtual uint64_t running_kernel(const Model& part) const { return gate_open(part.clock_gate()) ? kernel_rate(part) : 0; }
  // What an ADC counts with its synchronous clock mode: its bus's clock, except on the H7.
  virtual uint64_t synchronous_adc_rate(const Model& part) const { return bus_rate(part.clock_gate().bus); }
  // Whether `part` could count a clock that comes from outside the chip: its enable bit is on,
  // and the chip's mode lets it work.
  virtual bool counts_outside(const Model& part) const { return gate_open(part.clock_gate()); }
  // The 48 MHz domain of USB, SDIO and RNG; 0 while its source is off.
  virtual uint64_t pll48() const = 0;
  virtual uint64_t rtc_clock() const = 0;
  // The independent watchdog's: the LSI, which it switches on, or 0 where that watchdog stands still.
  virtual uint64_t watchdog_clock() const = 0;
  // The rates that a timer can measure: 0 while the oscillator is off.
  virtual uint64_t running_lsi() const = 0;
  virtual uint64_t running_lse() const = 0;
  virtual uint64_t hse_rtc() const = 0;
  virtual uint64_t running_msi() const { return 0; }
  virtual uint64_t running_hsi48() const { return 0; }
  // A started independent watchdog keeps the LSI on.
  virtual void force_lsi() = 0;
  virtual bool pll_ready() const = 0;

  enum class ResetCause { Software, Pin, IndependentWatchdog, WindowWatchdog, LowPower /* an option byte forbids the mode */, Standby, Shutdown, OptionBytes };
  // Reset the chip, for the reason that RCC's status register then gives.
  virtual void reset_chip(ResetCause cause) = 0;

  // The parts are being told their clocks: requests wait for Model::clocks_settled().
  bool changes_clocks() const { return changes_clocks_; }

  // The flash's wait states changed.
  virtual void check_flash_speed() = 0;

 protected:
  using Model::Model;
  // An oscillator is ready by on_time(), in every family.
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  [[noreturn]] void unknown_clock(const Model& part) const;
  // Whether RCC's enable registers let this clock through.
  virtual bool gate_open(const Gate& gate) const = 0;
  void set_client_clocks();
  // Every client's clock may have changed.
  void tell_clients();
  void change_clocks(bool others_too);
  void reset_clients(Gate::Bus bus, uint32_t bits);
  const std::vector<Model*>& clients() const { return clients_; }

 private:
  uint64_t client_clock(const Model& client) const { return gate_open(client.clock_gate()) ? client.input_rate(*this) : 0; }

  bool changes_clocks_ = false;
  std::vector<Model*> clients_;
  std::vector<std::vector<Model*>> by_line_;  // the parts on each interrupt line
};

}  // namespace costar::target::stm32
