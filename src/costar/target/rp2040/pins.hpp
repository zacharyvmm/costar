#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/target/pins.hpp"
#include "costar/target/rp2040/model.hpp"

namespace costar::target::rp2040 {

class IoBank;

// Learns when what peripherals see of the pins, what the chip drives them to, or
// how their outputs are overridden has changed.
class PinListener {
 public:
  virtual void pins_changed(uint32_t changed) = 0;
  // Which pins' every edge is told is about to change, or how they get their
  // levels: whoever needs the levels of IoBank::untold_pins() of late has to take
  // them in now.
  virtual void take_in_pins() {}

 protected:
  ~PinListener() = default;
};

// The PWM slices' outputs, bit 2n for slice n's A and 2n+1 for its B.
class PwmOutputs {
 public:
  // Now, or a few cycles of clk_sys ago.
  virtual uint32_t levels(Time at) const = 0;
  virtual uint32_t enabled(Time at) const = 0;
  // Which pins need every edge has changed.
  virtual void watched_pins_changed() = 0;

 protected:
  ~PwmOutputs() = default;
};

// PADS_BANK0 and PADS_QSPI (datasheet 2.19.6.3): pulls, input enable, output
// disable.  Drive strength, slew rate and hysteresis do nothing.
//
// Parameters:
//   bank   the IO bank it belongs to ("gpio")
class Pads final : public Model {
 public:
  Pads(Chip& chip, const PeripheralSpec& spec);

  // By number in the IO bank, which differs for the QSPI pins.
  uint32_t pad(unsigned pin) const;
  static constexpr uint32_t kOutputDisable = bit(7), kInputEnable = bit(6), kPullUp = bit(3), kPullDown = bit(2);

 private:
  void connect() override;
  void before_reset() override;
  void on_reset() override;
  void on_write(uint32_t reg, uint32_t value) override;

  const std::string bank_name_;
  const bool qspi_;
  IoBank* bank_ = nullptr;
};

// IO_BANK0 and IO_QSPI (datasheet 2.19): which peripheral each pin belongs to,
// and the pins' interrupts, for each core.  Shown to scenarios as registers
// device `gpio` (its name on the board):
//
//   register 0       levels driven onto the pins from outside, one bit each
//   register 1       levels of the pins that the chip drives
//   registers 16-45  what is done to one pin from outside, a Level: 0 or 1 drives
//                    it, 2 lets go of it, 3 pulls it low and 4 high
//
// SIO, PIO and PWM drive their pins.  PWM isn't in register 1, but on a device
// of its own (pwm.cpp), and on a wire such a pin looks undriven.  UART, SPI and I2C
// are on their own devices and leave the pins alone, and so do clock outputs: a pin
// of theirs has the level of its pulls, or the one from outside.
//
// Parameters:
//   pins        30, or 6 for IO_QSPI
//   pads        the name of its pads ("pads_bank0")
//   pulled_up   pins with a pull-up on the board, as a bit mask
//   jumpers     "0:1 2:5": pins wired to each other
class IoBank final : public Model {
 public:
  IoBank(Chip& chip, const PeripheralSpec& spec);

  std::vector<DeviceSpec> devices() const override {
    return {{.name = name(), .kind = DeviceKind::Registers, .pins = pins_, .first_pin_register = 16}};
  }
  void input(std::string_view device, uint32_t reg, uint32_t value) override;

  enum Source : unsigned { kSio, kPio0, kPio1, kSources };
  void drive(Source source, uint32_t levels, uint32_t enabled);
  uint32_t driven_levels(Source source) const { return drives_[source].levels; }
  // What peripherals see.
  uint32_t inputs() const { return inputs(chip_.now()); }
  // As it is wired now, with what PWM's outputs were at that time: a few cycles ago.
  uint32_t inputs(Time at) const;
  // The pins of PWM whose edges don't come as changes, as nobody wants them.
  uint32_t untold_pins() const { return pwm_pins() & ~pwm_pins_watched(); }
  void add_listener(PinListener& listener) { listeners_.push_back(&listener); }
  // The pins that the chip pulls low (chip selects).
  uint32_t driven_low() const { return driven_low_; }
  // `source` needs to know of every edge on these pins, those of PWM included.
  void watch(Source source, uint32_t pins);

  void attach_pwm(PwmOutputs& pwm) { pwm_ = &pwm; }
  uint32_t pwm_pins_watched() const;
  uint32_t pwm_pins() const { return of_function_[4]; }
  void pwm_changed() { refresh(); }

  // The override of a pin's output: 0 none, 1 inverted, 2 low, 3 high.
  uint32_t output_override(unsigned pin) const { return bits(reg_(8 * pin + 4), 8, 2); }

  // The pads or functions are about to change, and have changed.
  void reconfigures();
  void configure();

 private:
  static constexpr unsigned kInterruptTargets = 3;  // each core, and waking from dormant mode
  struct Drive {
    uint32_t levels = 0, enabled = 0;
  };
  // An override field of all pins' CTRL.
  struct Override {
    uint32_t inverted = 0, low = 0, high = 0;
    uint32_t over(uint32_t values) const { return ((values ^ inverted) & ~low) | high; }
  };
  // Every pin's own levels, before pulls and the outside.
  struct Outputs {
    Drive from_peripheral, to_pad;
  };

  void connect() override;
  void before_reset() override;
  void on_reset() override;
  uint32_t on_read(uint32_t reg) override;
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  void on_state(StateIo& io) override;
  std::optional<Time> steady_until(uint32_t reg) const override {
    return pwm_pins() != 0 || newly_polled(reg) != 0 ? std::nullopt : std::optional(kNever);
  }
  void restored() override;

  uint32_t interrupts() const { return 8 * pins_; }  // INTR0's offset
  uint32_t target_register(unsigned target, unsigned kind, unsigned word) const {
    return interrupts() + 4 * words_ * (1 + 3 * target + kind) + 4 * word;
  }
  uint32_t newly_polled(uint32_t reg) const;  // pins whose edges are to be told once it is read
  void decode();
  Outputs outputs(Time at) const;
  uint32_t levels(Time at) const;  // of the pads
  uint32_t joined(uint32_t pins) const;
  uint32_t resolve(const Drive& own) const;
  // Within configure(), `is_new_wiring`, any pin's level may change at this instant.
  // Otherwise PWM may have changed it at some time before, if nobody wanted to know.
  void refresh(uint32_t reconfigured = 0, bool is_new_wiring = false);
  uint32_t pins_with_edges() const;
  void raise_edges(uint32_t rose, uint32_t fell);
  uint32_t raw(unsigned word) const;
  // The board's pull-up is stronger than a pad's pull-down.
  uint32_t pulls_up() const { return (pull_up_ & ~pull_down_) | pulled_up_; }
  uint32_t pulls_down() const { return pull_down_ & ~pull_up_ & ~pulled_up_; }
  void update_irqs();

  const unsigned pins_;
  const uint32_t mask_;
  const unsigned words_;  // of eight pins' interrupts
  const std::string pads_name_;
  const uint32_t pulled_up_;
  std::vector<std::pair<unsigned, unsigned>> jumpers_;
  uint32_t jumpered_ = 0;
  Pads* pads_ = nullptr;
  PwmOutputs* pwm_ = nullptr;
  std::vector<PinListener*> listeners_;

  std::array<Drive, kSources> drives_{};
  std::array<uint32_t, kSources> watched_{};
  uint32_t polled_ = 0;  // pins whose INTR firmware reads
  PinsOutside outside_;
  uint32_t levels_ = 0;         // on the pads
  uint32_t driven_low_ = 0;     // by the chip itself
  uint32_t seen_ = 0;           // by peripherals
  uint32_t shown_ = 0;          // in register 1
  PinDrive drive_ = {};         // what drive_pins() last said
  std::array<uint32_t, 3> irqs_on_{};

  // From CTRL and the pads.
  std::array<uint32_t, 32> of_function_{};  // the pins with each function
  Override output_, enable_, input_, irq_;
  uint32_t output_disabled_ = 0, input_enabled_ = 0, pull_up_ = 0, pull_down_ = 0;
};

}  // namespace costar::target::rp2040
