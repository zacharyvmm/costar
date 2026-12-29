#pragma once

#include <cstdint>
#include <vector>

#include "costar/target/nrf/model.hpp"

namespace costar::target::nrf {

// What runs from the 32.768 kHz clock: the RTCs and the watchdog.
class LfclkUser {
 public:
  virtual void lfclk_started() = 0;
  // Its ticks can still be read.
  virtual void lfclk_stops() = 0;

 protected:
  ~LfclkUser() = default;
};

// CLOCK and POWER, which share an address: the crystal oscillators with their
// start-up times, the reset reasons, the retained registers.
//
// The CPU and the timers always run at their nominal rates: which 64 MHz source
// is on matters to the radio only.  The 32.768 kHz clock runs from the RC
// oscillator until the crystal has started, as on the chip.  Oscillators have
// no error, so calibration only takes its time.
//
// Supply voltages don't change, so no power-fail warning ever comes.  System OFF
// sleeps, with the peripherals running on, until a pin's DETECT signal resets
// the chip.
//
// Registers device `<name>`: 0 says whether USB's VBUS is there.
//
// Parameters:
//   hfxo_startup_us   the 32 MHz crystal's start-up time (360)
//   lfxo_startup_us   the 32.768 kHz crystal's (250000)
class Clock final : public Model {
 public:
  Clock(Chip& chip, const PeripheralSpec& spec);

  bool hfxo_runs() const;
  // Its ticks; hz is 0 while it is stopped.
  const TickClock& lfclk() const { return lfclk_; }
  void add_lfclk_user(LfclkUser& user) { users_.push_back(&user); }

  // The next reset is this one's doing.
  enum class Cause : uint32_t { Pin = 1u << 0, Watchdog = 1u << 1, SystemOff = 1u << 16 };
  void reset_by(Cause cause);
  void reset_pin_low() override;
  // A port's DETECT signal went high.
  void pin_detected();

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }
  void input(std::string_view device, uint32_t reg, uint32_t value) override;

 private:
  void on_task(uint32_t task) override;
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void on_reset() override;
  bool is_retained(uint32_t reg) const override;
  void on_time() override;
  void on_state(StateIo& io) override;

  void start_lfclk();
  void run_lfclk(uint32_t source);
  void stop_lfclk();
  void schedule_next();

  const Time hfxo_startup_, lfxo_startup_;
  std::vector<LfclkUser*> users_;

  // When each of these is done (kNever: it isn't going on).
  Time hfxo_ready_ = kNever, lfrc_ready_ = kNever, lfclk_ready_ = kNever, calibrated_ = kNever, timer_out_ = kNever;
  bool hfxo_on_ = false;
  TickClock lfclk_;
  uint32_t lfclk_source_ = 0;
  bool system_off_ = false;
  bool vbus_ = false;
  uint32_t cause_ = 0;
};

}  // namespace costar::target::nrf
