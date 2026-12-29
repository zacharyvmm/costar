#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "costar/time.hpp"

namespace costar {

using Frame = std::vector<uint8_t>;

inline constexpr unsigned kNoIrq = ~0u;

// A frame that arrived, and what its line or bus says about it (costar_uart.h,
// costar_can.h); 0: nothing.
struct Arrived {
  Frame frame;
  uint32_t flags = 0;
};

// Frames in and out (UART, CAN, Ethernet, SPI, I2C, ...).  Sent frames leave
// through the machine's outbox; received frames wait here.
struct Channel {
  std::deque<Arrived> received;
};

// 32-bit values by index (GPIO, ADC, sensors, ...).  A watchdog is a
// registers device whose machine resets itself unless firmware feeds it
// (COSTAR_WDT_* in costar.h).
struct Registers {
  std::map<uint32_t, uint32_t> values;
};

// Bytes (flash, EEPROM, block devices).  Erased bytes read 0xFF.
struct Memory {
  std::vector<uint8_t> bytes;
};

enum class DeviceKind { Channel, Registers, Memory };

// How the host describes one device of a board.
struct DeviceSpec {
  std::string name;
  DeviceKind kind;
  unsigned irq = kNoIrq;
  size_t size = 0;        // Memory: size in bytes
  bool watchdog = false;  // Registers: a watchdog
  // Registers: a chip's GPIO port of so many pins, where register
  // `first_pin_register` + n is what the outside does to pin n: a Level.  Its model
  // tells what it does to the pins itself with PinDrive.
  uint32_t pins = 0;
  uint32_t first_pin_register = 0;
  // Channel: a frame on a wire that takes no time reaches a machine that runs ahead at
  // the next multiple of this, if it is less than World::set_quantum()'s.  For a bus
  // whose answers can't wait.
  Time quantum = kNever;
};

// What is done to a pin, or to a wire between pins.  The numbers are those of a
// port's registers for its pins (DeviceSpec::first_pin_register).
enum class Level : uint8_t {
  Low = 0,  // by an output driver
  High = 1,
  Floating = 2,   // nothing
  PulledLow = 3,  // by a resistor
  PulledHigh = 4,
};
constexpr bool is_high(Level level) { return level == Level::High || level == Level::PulledHigh; }
constexpr bool is_low(Level level) { return level == Level::Low || level == Level::PulledLow; }
// What two of them make together.  Drivers beat resistors, and of two that disagree
// low wins.
constexpr Level stronger(Level a, Level b) {
  for (const Level level : {Level::Low, Level::High, Level::PulledLow, Level::PulledHigh}) {
    if (a == level || b == level) return level;
  }
  return Level::Floating;
}

// What a GPIO port does to its pins, one bit each.
struct PinDrive {
  uint32_t driven = 0;  // by its output drivers (an open-drain pin: while it is low)
  uint32_t high = 0;    // the level of those
  uint32_t pull_up = 0;
  uint32_t pull_down = 0;

  bool operator==(const PinDrive&) const = default;
};

struct Device {
  std::string name;
  unsigned irq;
  std::variant<Channel, Registers, Memory> state;
  bool watchdog = false;
  uint32_t pins = 0;  // as DeviceSpec's
  uint32_t first_pin_register = 0;
  Time quantum = kNever;
};

// The devices of one machine, addressed by handle (firmware) or name (host).
class Devices {
 public:
  explicit Devices(const std::vector<DeviceSpec>& specs);

  size_t size() const { return devices_.size(); }
  // Handle of the named device, or -1.
  int find(std::string_view name) const;
  Device* at(int handle) {
    return handle < 0 || static_cast<size_t>(handle) >= devices_.size() ? nullptr : &devices_[handle];
  }
  const Device& at(int handle) const { return devices_.at(handle); }

  // The device's state if `handle` names a device of shape T, else nullptr.
  template <class T>
  T* get(int handle) {
    Device* device = at(handle);
    return device == nullptr ? nullptr : std::get_if<T>(&device->state);
  }
  template <class T>
  const T* get(int handle) const {
    return handle < 0 || static_cast<size_t>(handle) >= devices_.size() ? nullptr
                                                                        : std::get_if<T>(&devices_[handle].state);
  }

  // Host-side access by name; throws if there is no such device of shape T.
  template <class T>
  T& get(std::string_view name) {
    T* state = get<T>(find(name));
    if (state == nullptr) throw_missing(name);
    return *state;
  }

 private:
  [[noreturn]] static void throw_missing(std::string_view name);

  std::vector<Device> devices_;
};

}  // namespace costar
