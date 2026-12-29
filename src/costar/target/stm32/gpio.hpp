#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "costar/target/pins.hpp"
#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

class Exti;
class Gpio;

class PinListener {
 public:
  virtual void pin_changed(const Gpio& port, unsigned pin, bool level) = 0;

 protected:
  ~PinListener() = default;
};

// A GPIO port (RM0090 ch. 8), shown to scenarios as registers device `gpioX`,
// like costar's Zephyr GPIO driver:
//
//   register 0       levels driven onto the 16 pins from outside, one bit each
//   register 1       levels of the pins configured as outputs
//   registers 16-31  what is done to one pin from outside, a Level: 0 or 1 drives
//                    it, 2 lets go of it, 3 pulls it low and 4 high
//
// A pin that nothing drives has the level of its pull resistor, else of the
// board's (`pulled_up`), else 0.  Which alternate function a pin selects isn't
// checked: a UART is on its device whatever the pins say.
//
// The F1's registers are others (gpio_f1.cpp).
//
// Board parameters:
//   pulled_up   pins with a pull-up on the board, as a bit mask
//   jumpers     "1:gpiob.2 ...": this port's pin 1 is wired to PB2
//   brr         the port has BRR (not on the F2, F4, F7 and H7)
//   ascr        ... and ASCR (L47x)
class Gpio : public Model {
 public:
  Gpio(Chip& chip, const PeripheralSpec& spec);

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers, .pins = 16, .first_pin_register = 16}}; }
  void input(std::string_view device, uint32_t reg, uint32_t value) override;

  bool level(unsigned pin) const { return (levels_ & bit(pin)) != 0; }
  // The board has a pull-up on this pin.
  void pull_up(unsigned pin);
  void add_listener(unsigned pin, PinListener& listener) { listeners_[pin].push_back(&listener); }

 protected:
  static constexpr uint32_t kPins = 0xFFFF;
  // What the registers make of the pins, one bit each.
  struct Pins {
    uint32_t outputs = 0;      // general-purpose outputs
    uint32_t open_drain = 0;
    uint32_t analog = 0;       // the input buffer is off
    uint32_t pulled_up = 0, pulled_down = 0;
    uint32_t data = 0;         // ODR
  };

  // For a port with other registers.
  Gpio(Chip& chip, const PeripheralSpec& spec, Registers registers);
  virtual Pins pins() const;
  void on_reset() override;

  uint32_t levels() const { return levels_ & ~pins().analog; }
  // The pins' levels follow from the registers and what drives them.
  void refresh();
  // LCKR: the lock takes the key bit 1, 0, 1 with the same pins.
  void write_lock(uint32_t reg, uint32_t value);
  // `value` for a configuration register with `width` bits for each pin from
  // `first_pin` on, with the fields of locked pins as they are.
  uint32_t keep_locked(uint32_t lock_reg, uint32_t reg, uint32_t value, unsigned width, unsigned first_pin) const;

 private:
  struct Jumper {
    unsigned pin;
    PinName other;
  };

  uint32_t on_read(uint32_t reg) override { return value(reg); }
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void on_write(uint32_t reg, uint32_t value) override;
  void connect() override;
  void on_state(StateIo& io) override;

  void drive_from_jumper(unsigned pin, bool driven, bool level);

  uint32_t pulled_up_;
  std::vector<Jumper> jumpers_;
  std::array<std::vector<PinListener*>, 16> listeners_;
  Exti* exti_ = nullptr;

  PinsOutside outside_;
  uint32_t jumper_ = 0, jumper_driven_ = 0;    // by pins wired to these
  uint32_t levels_ = 0;
  uint32_t outputs_ = 0;  // what register 1 last said
  uint32_t own_driven_ = 0;
  PinDrive shown_ = {};  // what drive_pins() last said
  unsigned lock_step_ = 0;
};

}  // namespace costar::target::stm32
