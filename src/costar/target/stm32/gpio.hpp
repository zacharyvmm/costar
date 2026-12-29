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
// Board parameters:
//   pulled_up   pins with a pull-up on the board, as a bit mask
//   jumpers     "1:gpiob.2 ...": this port's pin 1 is wired to PB2
class Gpio final : public Model {
 public:
  Gpio(Chip& chip, const PeripheralSpec& spec);

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers, .pins = 16, .first_pin_register = 16}}; }
  void input(std::string_view device, uint32_t reg, uint32_t value) override;

  bool level(unsigned pin) const { return (levels_ & bit(pin)) != 0; }
  // The board has a pull-up on this pin.
  void pull_up(unsigned pin);
  void add_listener(unsigned pin, PinListener& listener) { listeners_[pin].push_back(&listener); }

 private:
  struct Jumper {
    unsigned pin;
    PinName other;
  };
  static constexpr uint32_t kPins = 0xFFFF;

  uint32_t on_read(uint32_t reg) override { return value(reg); }
  uint32_t value(uint32_t reg) const override;
  void on_write(uint32_t reg, uint32_t value) override;
  void on_reset() override;
  void connect() override;
  void on_state(StateIo& io) override;

  uint32_t pins_in_mode(uint32_t mode) const;
  uint32_t strongly_driven() const;
  // The pins' levels follow from the registers and what drives them.
  void refresh();
  void drive_from_jumper(unsigned pin, bool driven, bool level);
  void write_lock(uint32_t value);
  uint32_t keep_locked(uint32_t reg, uint32_t value) const;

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
