#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "costar/devices.hpp"
#include "costar/target/state_io.hpp"
#include "costar/time.hpp"
#include "costar/wires.hpp"

namespace costar {

// Something that a GPIO wire is on.
struct WiredPin {
  enum class Kind {
    Pin,       // pin `number` of a GPIO port
    Register,  // register `number` of a registers device: 1 or 0 is a level, 2 lets go
    Reset,     // the reset pin of a machine (the device is empty), active low
  };
  Kind kind = Kind::Pin;
  Endpoint device;
  uint32_t number = 0;
  bool drives = false;
  bool listens = false;
  // It only ever pulls the wire low: its high level lets go.
  bool open_drain = false;
  // Its chip adds what the pin does itself to what it is told of the others.
  bool adds_itself = false;
};

enum class Pull : uint8_t { None, Up, Down };

// The contacts of a button or relay: each new level comes and goes `edges`
// times during `time` before it stays.
struct ContactBounce {
  Time time = 0;
  uint32_t edges = 0;
  uint64_t seed = 0;
};

// Connects pins.  Its level is what they all do to it together (stronger()), the
// pull resistors in the chips included: those of pins that only listen, too, unless
// it inverts.
struct GpioWire {
  std::string name = {};  // its changes are `pin` records, if it has one
  std::vector<WiredPin> pins;
  bool invert = false;  // what listens gets the opposite level
  Pull pull = Pull::None;
  // From a change of level to its arrival (0: none, or the world's quantum if a
  // machine that runs ahead is on the wire).  The same for every change, so pulses
  // keep their widths.
  Time delay = 0;
  ContactBounce bounce = {};
};

// A GPIO wire at run time: what drives it, and what it told whom.
class GpioNet {
 public:
  explicit GpioNet(GpioWire wire);

  const GpioWire& wire() const { return wire_; }
  // A device's pins changed (at connecting, too).
  void drive(uint32_t machine, std::string_view device, const PinDrive& drive);
  void drive(uint32_t machine, std::string_view device, uint32_t reg, uint32_t value);

  Level level() const { return without(kNobody); }
  // What the pin at `index` is told: the wire's level, or what the others do to it if
  // its chip adds its own part.
  Level level_at(size_t index) const;
  // Whether what the pin at `from` does can change what the one at `to` is told.
  bool reaches(size_t from, size_t to) const;
  // Two drivers disagree: "a.gpioa.3=1 b.gpiob.4=0", with machines' names from
  // `name_of`.
  template <class NameOf>
  std::optional<std::string> contention(NameOf&& name_of) const {
    bool low = false, high = false;
    std::string who;
    for (size_t i = 0; i < wire_.pins.size(); ++i) {
      if (says_[i] != Level::Low && says_[i] != Level::High) continue;
      (says_[i] == Level::Low ? low : high) = true;
      const WiredPin& pin = wire_.pins[i];
      if (!who.empty()) who += ' ';
      who += name_of(pin.device.machine) + "." + pin.device.device;
      who += pin.kind == WiredPin::Kind::Pin ? "." + std::to_string(pin.number) : "[" + std::to_string(pin.number) + "]";
      who += says_[i] == Level::High ? "=1" : "=0";
    }
    return low && high ? std::optional(std::move(who)) : std::nullopt;
  }

  // What was last sent to the pin at `index`.
  struct Told {
    Level level = Level::Floating;
    uint64_t changes = 0;  // how many changes were sent to it
    uint64_t arrived = 0;  // how many of them have arrived
  };
  std::vector<Told> told;
  bool contended = false;

  void state(target::StateIo& io);

 private:
  static constexpr size_t kNobody = ~size_t{0};

  // What all pins but one do to the wire.
  Level without(size_t index) const;

  GpioWire wire_;
  std::vector<Level> says_;  // what each pin does to it
};

}  // namespace costar
