#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "costar/target/nrf/model.hpp"
#include "costar/target/pins.hpp"

namespace costar::target::nrf {

class Clock;
class Gpio;

class PinListener {
 public:
  virtual void pin_changed(const Gpio& port, unsigned pin, bool level) = 0;

 protected:
  ~PinListener() = default;
};

// "gpio0.13"
struct PinName {
  std::string port;
  unsigned pin;
};
PinName parse_pin(const std::string& text, const std::string& what);
std::vector<std::string> words(std::string_view text);

// A GPIO port, shown to scenarios as registers device `gpio0` or `gpio1`:
//
//   register 0       levels driven onto the pins from outside, one bit each
//   register 1       levels of the pins configured as outputs
//   registers 16-47  what is done to one pin from outside, a Level: 0 or 1 drives
//                    it, 2 lets go of it, 3 pulls it low and 4 high
//
// A pin that nothing drives has the level of its pull resistor, else of the
// board's (`pulled_up`), else 0.  Whether PSEL gives a pin to a peripheral isn't
// checked: a UART is on its device whatever the pins say.
//
// Parameters:
//   pins        how many it has (32)
//   first       the offset of what is at `base` in the product specification's
//               list of registers (0; 0x500 for port 1)
//   pulled_up   pins with a pull-up on the board, as a bit mask
//   jumpers     "1:gpio1.2 ...": this port's pin 1 is wired to P1.02
class Gpio final : public Model {
 public:
  Gpio(Chip& chip, const PeripheralSpec& spec);

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers, .pins = pins_, .first_pin_register = 16}}; }
  void input(std::string_view device, uint32_t reg, uint32_t value) override;

  unsigned pins() const { return pins_; }
  bool level(unsigned pin) const { return (levels_ & bit(pin)) != 0; }
  // The board has a pull-up on this pin.
  void pull_up(unsigned pin);
  void add_listener(PinListener& listener) { listeners_.push_back(&listener); }
  // GPIOTE drives the pin instead of OUT (nullopt: no longer).
  void drive_from_gpiote(unsigned pin, std::optional<bool> level);

 private:
  struct Jumper {
    unsigned pin;
    PinName other;
  };
  // Which way something other than the pin's own driver pulls each pin.
  struct Driven {
    uint32_t pins = 0;
    uint32_t high = 0;
    void set(unsigned pin, std::optional<bool> level);
    uint32_t over(uint32_t levels) const { return (levels & ~pins) | (high & pins); }
  };

  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void on_reset() override;
  void connect() override;
  void on_state(StateIo& io) override;

  // The pins' levels follow from the registers and what drives them.
  void refresh();
  Driven own_drive() const;
  void drive_from_jumper(unsigned pin, std::optional<bool> level);
  uint32_t sensed() const;
  void update_detect(bool latch_cleared);

  const unsigned pins_;
  const uint32_t mask_;
  uint32_t pulled_up_;
  std::vector<Jumper> jumpers_;
  std::vector<PinListener*> listeners_;
  Clock* clock_ = nullptr;
  class Gpiote* gpiote_ = nullptr;

  PinsOutside outside_;
  Driven jumper_, from_gpiote_, own_;
  uint32_t levels_ = 0;
  uint32_t outputs_ = 0;  // what register 1 last said
  PinDrive shown_ = {};   // what drive_pins() last said
  bool detect_ = false;
};

// GPIO tasks and events: eight channels that watch or drive a pin each, and
// EVENTS_PORT for the ports' DETECT signals.
class Gpiote final : public Model, private PinListener {
 public:
  Gpiote(Chip& chip, const PeripheralSpec& spec);

  // A port's DETECT signal went high.
  void port_detected();

 private:
  static constexpr unsigned kChannels = 8;

  void connect() override;
  void on_reset() override;
  void on_task(uint32_t task) override;
  void on_write(uint32_t reg, uint32_t value) override;
  void on_state(StateIo& io) override { io(out_); }
  void pin_changed(const Gpio& port, unsigned pin, bool level) override;
  void configure(unsigned channel, uint32_t value);
  void drive(unsigned channel, bool level);
  Gpio* port_of(uint32_t config) const { return ports_[bits(config, 13, 1)]; }

  std::array<Gpio*, 2> ports_{};
  std::array<bool, kChannels> out_{};
};

}  // namespace costar::target::nrf
