#pragma once

#include <cstdint>

#include "costar/devices.hpp"
#include "costar/target/state_io.hpp"

namespace costar::target {

// What the outside does to the pins of a GPIO port, as the registers of its
// device say it, and what the pins' levels are then.  Every port with
// DeviceSpec::pins has one of these: a wire tells it of the wire's other pins and
// resistors, never of what the port does itself, and here the two are put together
// by the same rule as on the wire (stronger()).
class PinsOutside {
 public:
  // Register 0: drivers on all pins.
  void drive_all(uint32_t levels, uint32_t pins) {
    outside_ = {.driven = pins, .high = levels & pins};
  }
  // The pin's own register (DeviceSpec::first_pin_register): a Level.
  void set(unsigned pin, uint32_t level) {
    const uint32_t mask = 1u << pin;
    const auto put = [&](uint32_t& pins, bool on) { pins = on ? pins | mask : pins & ~mask; };
    const auto is = [&](Level what) { return level == static_cast<uint32_t>(what); };
    put(outside_.driven, is(Level::Low) || is(Level::High));
    put(outside_.high, is(Level::High));
    put(outside_.pull_up, is(Level::PulledHigh));
    put(outside_.pull_down, is(Level::PulledLow));
  }
  // The same where jumpers make one wire of several pins: `joined` adds to a mask the
  // pins that are on a wire with one of them.
  template <class Joined>
  PinsOutside through(Joined joined) const {
    PinsOutside all;
    const uint32_t low = joined(outside_.driven & ~outside_.high);
    all.outside_ = {.driven = low | joined(outside_.driven & outside_.high), .high = 0,
                    .pull_up = joined(outside_.pull_up), .pull_down = joined(outside_.pull_down)};
    all.outside_.high = all.outside_.driven & ~low;
    return all;
  }
  // The pins' levels.  A port that drives a pin against an outside driver sees its
  // own level there (a wire reports the contention).
  uint32_t levels(const PinDrive& own) const {
    const uint32_t driven = own.driven | outside_.driven;
    const uint32_t high = (own.high & own.driven) | (outside_.high & outside_.driven & ~own.driven);
    const uint32_t pulled_high = (own.pull_up | outside_.pull_up) & ~(own.pull_down | outside_.pull_down);
    return high | (pulled_high & ~driven);
  }

  void state(StateIo& io) { io(outside_); }

 private:
  PinDrive outside_;
};

}  // namespace costar::target
