#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "costar/target/stm32/modes.hpp"
#include "costar/target/stm32/rcc.hpp"

namespace costar::target::stm32 {

class Flash;
class Pwr;

// What the RCCs of the families after the F4 have in common, and the F1's: the
// oscillators with their start-up times, clocks chosen for single parts, bus
// registers in a table, and the chip's mode with what goes on in it (modes.hpp).  A
// family adds its registers and its clock tree (rcc_f1.cpp, rcc_l0.cpp, rcc_l4.cpp,
// rcc_g0.cpp).
//
// In stop mode the bus clocks are off, and with them the parts that have no other
// clock.  A part whose own clock goes on may still wake the core.
//
// Board parameters of every family:
//   hse_hz, lse_hz, lsi_hz    oscillators (8 MHz, 32768 Hz, the family's; 0: not fitted)
//   lse_startup_us            2000; a real crystal takes up to 2 s
//   max_hclk_mhz              a limit that is checked
//   mhz_per_wait_state        the flash's speed
//   stop2                     the parts that go on in stop 2: "lptim1 lpuart1 i2c3"
//   reset_<register>          a reset value that differs
class RccBase : public Rcc {
 public:
  uint64_t bus_rate(Gate::Bus bus) const override;
  uint64_t timer_rate(Gate::Bus bus) const override { return bus == Gate::Bus::Apb2 ? rates_.timer2 : rates_.timer1; }
  uint64_t kernel_rate(const Model& part) const override;
  uint64_t running_kernel(const Model& part) const override { return kernel_rate(part); }  // also in stop mode
  bool counts_outside(const Model& part) const override;
  uint64_t pll48() const override { return awake() ? rates_.clk48 : 0; }
  uint64_t rtc_clock() const override { return rates_.rtc; }
  uint64_t watchdog_clock() const override;
  uint64_t running_lsi() const override { return running(Lsi, lsi_hz_); }
  uint64_t running_lse() const override { return running(Lse, lse_hz_); }
  uint64_t running_hsi48() const override { return awake() ? running(Hsi48, 48'000'000) : 0; }
  uint64_t hse_rtc() const override { return running(Hse, hse_hz_) / 32; }
  void force_lsi() override;
  bool pll_ready() const override { return ready(Pll); }
  void reset_chip(ResetCause cause) override;
  void reset_pin_low() override;
  void check_flash_speed() override;

  // ── For PWR ─────────────────────────────────────────────────────────
  const ModeTable& modes() const override { return family_.modes; }
  // The chip goes into stop mode, standby or shutdown: what doesn't go on in it is off.
  void enter(Mode mode);
  // The core woke: the clocks are those that a stop leaves.
  void resume();
  // Standby: every part but those in the backup domain loses its power.
  void power_off_parts();

 protected:
  enum Source : uint8_t { Hsi, Hse, Pll, PllSai1, PllSai2, Lsi, Lse, Msi, Hsi48, Hsi14, kSources };
  using StartupTimes = std::array<Time, kSources>;

  // The clocks that a part may choose from.  Bus is its own bus's.
  enum class Clock : uint8_t { None, Bus, Sysclk, Hclk, Hsi, Lse, Lsi, Hse, Clk48, Hsi14, Hsi48, PllP, PllQ, Sai1Q, Sai1R, Sai2R, TimesTwo };
  // A field of a register that chooses the clock of the part with this name.
  struct Choice {
    std::string part;
    uint32_t reg;
    unsigned low, width;
    std::array<Clock, 4> clocks;
  };
  // A bus's enable and reset registers.
  struct BusRegisters {
    Gate::Bus bus;
    uint32_t enable, reset;
  };
  struct Family {
    std::vector<BusRegisters> buses;
    std::vector<Choice> choices;
    std::vector<std::string> on_bus;  // parts that have a choice in other chips, and here their bus's clock
    StartupTimes startup;  // the LSE's comes from the board
    int64_t lsi_hz;
    int64_t max_hclk_mhz;
    int64_t mhz_per_wait_state;
    Source first;              // what the chip runs on after a reset
    ModeTable modes;
  };
  struct Rates {
    uint64_t sysclk = 0, hclk = 0, pclk1 = 0, pclk2 = 0, timer1 = 0, timer2 = 0, clk48 = 0, rtc = 0;
    uint64_t pll_p = 0, pll_q = 0, sai1_q = 0, sai1_r = 0, sai2_r = 0;
  };
  struct Oscillator {
    bool on = false;
    bool ready = false;
    Time ready_at = kNever;
  };
  RccBase(Chip& chip, const PeripheralSpec& spec, Registers registers, Family family);

  // ── What a family says ──────────────────────────────────────────────
  // SWS follows SW, once that source is ready.
  virtual void follow_switch() = 0;
  virtual Rates compute() const = 0;
  // An oscillator or PLL has started: flags and interrupts.
  virtual void became_ready(Source source) = 0;
  // The status flags that a reset for this reason sets.
  virtual uint32_t cause_flags(ResetCause cause) const = 0;
  // After a stop: the oscillator that the chip wakes on, chosen in CFGR.
  virtual void select_wakeup_clock() = 0;
  // A rate that `clock` alone does not tell.
  virtual uint64_t hsi_hz() const = 0;
  // LSION, and in some families the RTC, ask for the LSI.
  virtual bool wants_lsi() const = 0;
  // The rate of a part that is in neither of Family's lists; for one that is unknown here
  // too, unknown_clock().
  virtual uint64_t other_rate(const Model& part) const { unknown_clock(part); }

  // ── For the families ────────────────────────────────────────────────
  void connect() override;
  void on_state(StateIo& io) override;
  void on_time() override;
  // After a reset, when CSR has its new value: only the first source runs; the LSE goes
  // on, and the LSI if something still asks for it, unless it is the power that came on.
  void restart_oscillators();
  // The status register after a reset: of its bits `flags` stay, with those of this reset.  The
  // end of shutdown is a power-on reset, and clears them.
  uint32_t status_after_reset(uint32_t status, uint32_t flags);
  // Whether the reset that is happening is a wake-up from standby, which leaves some registers
  // as they are.  (The reset pin's isn't.)  To be asked before status_after_reset().
  bool leaves_standby() const { return mode_ == Mode::Standby && !(resetting_ && cause_ == cause_flags(ResetCause::Pin)); }

  void switch_on(Source source, bool on);
  // This oscillator runs at once: the start-up is a part of the wake-up time.
  void wake_on(Source source) { oscillators_[source] = {.on = true, .ready = true}; }
  // Whatever asks for the LSI has changed.
  void follow_lsi() { switch_on(Lsi, lsi_forced_ || wants_lsi()); }
  void switch_hse(bool on);
  void switch_lse(bool on);
  bool is_on(Source source) const { return oscillators_[source].on; }
  bool ready(Source source) const { return oscillators_[source].ready; }
  uint64_t running(Source source, uint64_t hz) const { return ready(source) ? hz : 0; }
  uint32_t ready_flag(Source source, unsigned n) const { return ready(source) ? bit(n) : 0; }
  // Whatever the clocks depend on has changed: work them out, and tell everybody.
  void update();
  // Take a write to a bus's enable or reset register, or to one that chooses
  // clocks.  False: it is another one.
  bool write_common_register(uint32_t reg, uint32_t value);
  void write_pll_setting(uint32_t reg, uint32_t value, bool running);
  uint64_t rate_of(Clock clock, const Model& part) const;
  bool gate_open(const Gate& gate) const override;
  bool gate_set(const Gate& gate) const;
  // Backup domain reset (BDRST) of the parts in it, apart from RCC's own register.
  void reset_backup_domain();
  // A register of the backup domain is written: false, with a warning, if PWR protects it.
  bool may_write_backup_domain(uint32_t reg);
  bool awake() const { return in_mode().has(InMode::kBuses); }
  const Rates& rates() const { return rates_; }

  const uint64_t hse_hz_, lse_hz_, lsi_hz_;

 private:
  void schedule_next();
  const InMode& in_mode() const { return in(family_.modes, mode_); }
  bool goes_on(Source source) const;
  WorksInStop works_in_stop(const Model& part) const;

  const Family family_;
  StartupTimes startup_;
  const uint64_t hclk_max_, hz_per_wait_state_;
  const std::vector<std::string> stop2_parts_;

  Flash* flash_ = nullptr;
  Pwr* pwr_ = nullptr;

  std::array<Oscillator, kSources> oscillators_{};
  bool lsi_forced_ = false;
  Rates rates_;
  uint32_t cause_ = 0;  // status flags to set at the reset asked for
  bool resetting_ = false;
  Mode mode_ = Mode::Run;
};

// The divisor an AHB prescaler field of 4 bits selects, and an APB one of 3.
unsigned ahb_divisor(uint32_t field);
unsigned apb_divisor(uint32_t field);
// `registers` with the reset values that the board gives as `reset_<name>`.
Registers with_board_resets(const PeripheralSpec& spec, Registers registers);

}  // namespace costar::target::stm32
