#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

class Flash;
class Pwr;

// Reset and clock control: the oscillators, the PLLs, the bus prescalers and
// every peripheral's clock and reset bits (RM0090 ch. 6-7, RM0368, RM0390).
//
// It is also where the chip's other parts meet: they attach themselves, and it
// tells them their clocks, resets them, and joins the interrupt lines that
// several of them share.
//
// Board parameters:
//   hse_hz, lse_hz, lsi_hz         oscillators (8 MHz, 32768 Hz, 32 kHz; 0: not fitted)
//   lse_startup_us                 2000; a real crystal takes up to 2 s
//   pllsai, plli2s, ahb3, dckcfgr  whether the chip has them
//   ck48_mux                       DCKCFGR2 and CKGATENR (F446)
//   vco_max_mhz, max_hclk_mhz      limits that are checked
//   mhz_per_wait_state             the flash's speed (30 at 2.7-3.6 V)
class Rcc final : public Model {
 public:
  Rcc(Chip& chip, const PeripheralSpec& spec);

  void attach(Model& client);

  uint64_t sysclk() const { return rates_.sysclk; }
  uint64_t hclk() const { return rates_.hclk; }
  uint64_t bus_rate(Gate::Bus bus) const;
  // The timers' clock on an APB bus: twice the bus's when that is divided.
  uint64_t timer_rate(Gate::Bus bus) const;
  // The 48 MHz domain of USB, SDIO and RNG; 0 while its PLL is off.
  uint64_t pll48() const { return rates_.pll48; }
  uint64_t rtc_clock() const { return rates_.rtc; }
  uint64_t lsi_hz() const { return lsi_hz_; }
  // What TIM5 and TIM11 can measure: 0 while the oscillator is off.
  uint64_t running_lsi() const { return oscillators_[Lsi].ready ? lsi_hz_ : 0; }
  uint64_t running_lse() const { return oscillators_[Lse].ready ? lse_hz_ : 0; }
  uint64_t hse_rtc() const;
  // A started independent watchdog keeps the LSI on.
  void force_lsi();
  bool pll_ready() const;

  enum class ResetCause { Software, Pin, IndependentWatchdog, WindowWatchdog, LowPower };
  // Reset the chip, for the reason that RCC_CSR then gives.
  void reset_chip(ResetCause cause);

  // Whether any part drives this interrupt line of the core.
  bool any_drives(unsigned line) const;
  // The flash's wait states changed.
  void check_flash_speed();

 private:
  enum Source : uint8_t { Hsi, Hse, Pll, PllI2s, PllSai, Lsi, Lse, kSources };
  struct Oscillator {
    bool on = false;
    bool ready = false;
    Time ready_at = kNever;
  };
  struct Rates {
    uint64_t sysclk = 0, hclk = 0, pclk1 = 0, pclk2 = 0, timer1 = 0, timer2 = 0, pll48 = 0, rtc = 0;
  };

  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void on_reset() override;
  void on_time() override;
  bool in_backup_domain(uint32_t reg) const override;
  void connect() override;
  void on_state(StateIo& io) override;

  void write_control(uint32_t value);
  void configure_pll(uint32_t reg, uint32_t value, bool running);
  void write_backup_domain(uint32_t value);
  void switch_on(Source source, bool on);
  void schedule_next();
  void update_interrupt();
  void update();
  Rates compute() const;
  uint64_t pll_input() const;
  uint64_t vco(uint32_t config) const;
  void check_pll(uint32_t config);
  void set_client_clock(Model& client);
  void reset_clients(Gate::Bus bus, uint32_t bits);
  uint32_t enable_register(Gate::Bus bus) const;

  const uint64_t hse_hz_, lse_hz_, lsi_hz_;
  const std::array<Time, kSources> startup_;
  const bool ck48_mux_;
  const uint64_t vco_max_, hclk_max_, hz_per_wait_state_;

  std::vector<Model*> clients_;
  std::vector<std::vector<Model*>> by_line_;  // the parts on each interrupt line
  Flash* flash_ = nullptr;
  Pwr* pwr_ = nullptr;

  std::array<Oscillator, kSources> oscillators_{};
  bool lsi_forced_ = false;
  Rates rates_;
  uint32_t cause_ = 0;  // RCC_CSR flags to set at the reset asked for
};

}  // namespace costar::target::stm32
