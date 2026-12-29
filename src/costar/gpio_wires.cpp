#include "costar/gpio_wires.hpp"

#include <utility>

namespace costar {

GpioNet::GpioNet(GpioWire wire) : told(wire.pins.size()), wire_(std::move(wire)), says_(wire_.pins.size(), Level::Floating) {}

void GpioNet::drive(uint32_t machine, std::string_view device, const PinDrive& drive) {
  for (size_t i = 0; i < wire_.pins.size(); ++i) {
    const WiredPin& pin = wire_.pins[i];
    if (pin.kind != WiredPin::Kind::Pin) continue;
    if (pin.device.machine != machine || pin.device.device != device) continue;
    const auto has = [&](uint32_t pins) { return (pins >> pin.number & 1) != 0; };
    const bool high = has(drive.high);
    const bool driven = pin.drives && has(drive.driven) && !(pin.open_drain && high);
    says_[i] = driven ? (high ? Level::High : Level::Low)
                      : stronger(has(drive.pull_up) ? Level::PulledHigh : Level::Floating,
                                 has(drive.pull_down) ? Level::PulledLow : Level::Floating);
  }
}

void GpioNet::drive(uint32_t machine, std::string_view device, uint32_t reg, uint32_t value) {
  for (size_t i = 0; i < wire_.pins.size(); ++i) {
    const WiredPin& pin = wire_.pins[i];
    if (!pin.drives || pin.kind != WiredPin::Kind::Register || pin.number != reg) continue;
    if (pin.device.machine != machine || pin.device.device != device) continue;
    says_[i] = value == 0 ? Level::Low : value == 1 && !pin.open_drain ? Level::High : Level::Floating;
  }
}

Level GpioNet::without(size_t index) const {
  Level level = wire_.pull == Pull::Up ? Level::PulledHigh : wire_.pull == Pull::Down ? Level::PulledLow : Level::Floating;
  for (size_t i = 0; i < says_.size(); ++i) {
    // What inverts stands between a listener's resistor and the wire.
    if (i != index && (wire_.pins[i].drives || !wire_.invert)) level = stronger(level, says_[i]);
  }
  return level;
}

Level GpioNet::level_at(size_t index) const {
  const WiredPin& pin = wire_.pins[index];
  if (!wire_.invert) return without(pin.adds_itself ? index : kNobody);
  const Level level = without(index);
  const Level inverted = is_low(level) ? Level::High : is_high(level) ? Level::Low : Level::Floating;
  return pin.adds_itself ? inverted : stronger(inverted, says_[index]);
}

bool GpioNet::reaches(size_t from, size_t to) const {
  const WiredPin &a = wire_.pins[from], &b = wire_.pins[to];
  if (!b.listens) return false;
  if (from == to) return !b.adds_itself;
  return a.drives || (a.kind == WiredPin::Kind::Pin && !wire_.invert);
}

void GpioNet::state(target::StateIo& io) {
  io(says_, contended);
  for (Told& t : told) io(t.level, t.changes, t.arrived);
}

}  // namespace costar
