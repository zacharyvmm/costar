#include "costar/target/stm32/gpio.hpp"

#include <algorithm>
#include <stdexcept>

#include "costar/target/stm32/exti.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  MODER = 0x00, OTYPER = 0x04, OSPEEDR = 0x08, PUPDR = 0x0C, IDR = 0x10, ODR = 0x14, BSRR = 0x18, LCKR = 0x1C,
  AFRL = 0x20, AFRH = 0x24,
};
constexpr uint32_t kInput = 0, kOutput = 1, kAnalog = 3;
constexpr uint32_t kLockKey = bit(16);

Registers table(const PeripheralSpec& spec) {
  // Port A and B come up with the debugger's pins configured.
  const auto reset = [&](std::string_view key) { return static_cast<uint32_t>(int_param(spec, key, 0)); };
  return {{MODER, "MODER", reset("reset_MODER")}, {OTYPER, "OTYPER"},
          {OSPEEDR, "OSPEEDR", reset("reset_OSPEEDR")}, {PUPDR, "PUPDR", reset("reset_PUPDR")},
          {IDR, "IDR"}, {ODR, "ODR"}, {BSRR, "BSRR"}, {LCKR, "LCKR"}, {AFRL, "AFRL"}, {AFRH, "AFRH"}};
}

// The pins whose 2-bit field in a register has this value.
uint32_t pins_with(uint32_t fields, uint32_t wanted) {
  uint32_t pins = 0;
  for (unsigned pin = 0; pin < 16; ++pin) {
    if (bits(fields, 2 * pin, 2) == wanted) pins |= bit(pin);
  }
  return pins;
}

}  // namespace

Gpio::Gpio(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec, table(spec)), pulled_up_(static_cast<uint32_t>(int_param(spec, "pulled_up", 0)) & kPins) {
  if (name().size() != 5 || !name().starts_with("gpio")) throw std::invalid_argument(name() + ": a port is named gpioa, gpiob, ...");
  for (const std::string& text : words(text_param(spec, "jumpers", ""))) {
    const size_t colon = text.find(':');
    if (colon == std::string::npos) throw std::invalid_argument(name() + ": a jumper is written \"1:gpiob.2\"");
    const PinName here = parse_pin(name() + "." + text.substr(0, colon), name() + ": jumpers");
    jumpers_.push_back({here.pin, parse_pin(text.substr(colon + 1), name() + ": jumpers")});
  }
}

void Gpio::connect() {
  exti_ = part<Exti>("exti");
  // The other end learns of the jumper, so that either may drive it.
  for (size_t i = 0; i < jumpers_.size(); ++i) {
    const Jumper jumper = jumpers_[i];
    Gpio* other = part<Gpio>(jumper.other.port);
    if (other == nullptr) throw std::invalid_argument(name() + ": a jumper to " + jumper.other.port + ", which the board lacks");
    const bool known = std::ranges::any_of(
        other->jumpers_, [&](const Jumper& j) { return j.pin == jumper.other.pin && j.other.port == name() && j.other.pin == jumper.pin; });
    if (!known) other->jumpers_.push_back({jumper.other.pin, {name(), jumper.pin}});
  }
}

void Gpio::pull_up(unsigned pin) {
  pulled_up_ |= bit(pin);
  refresh();
}

void Gpio::on_reset() {
  lock_step_ = 0;
  refresh();
}

uint32_t Gpio::value(uint32_t reg) const {
  switch (reg) {
    case IDR: return levels_ & ~pins_in_mode(kAnalog);  // an analog pin's input buffer is off
    case BSRR: return 0;
    default: return reg_(reg);
  }
}

void Gpio::on_write(uint32_t reg, uint32_t value) {
  switch (reg) {
    case IDR: return;
    case BSRR: reg_(ODR) = ((reg_(ODR) & ~(value >> 16)) | value) & kPins; break;
    case ODR: reg_(ODR) = value & kPins; break;
    case OTYPER: reg_(OTYPER) = keep_locked(OTYPER, value & kPins); break;
    case LCKR: return write_lock(value);
    default: reg_(reg) = keep_locked(reg, value);
  }
  refresh();
}

// `value` for a configuration register, with the fields of locked pins as
// they are.
uint32_t Gpio::keep_locked(uint32_t reg, uint32_t value) const {
  if ((reg_(LCKR) & kLockKey) == 0) return value;
  const unsigned width = reg == OTYPER ? 1 : reg == AFRL || reg == AFRH ? 4 : 2;
  const unsigned first_pin = reg == AFRH ? 8 : 0;
  uint32_t locked = 0;
  for (unsigned pin = first_pin; pin < first_pin + std::min(16u, 32 / width); ++pin) {
    if (pin < 16 && (reg_(LCKR) & bit(pin)) != 0) locked |= ((1u << width) - 1) << (pin - first_pin) * width;
  }
  return (value & ~locked) | (reg_(reg) & locked);
}

// The lock takes the key bit 1, 0, 1 with the same pins.
void Gpio::write_lock(uint32_t value) {
  if ((reg_(LCKR) & kLockKey) != 0) return;
  const bool key = (value & kLockKey) != 0;
  const bool same_pins = lock_step_ == 0 || (value & kPins) == (reg_(LCKR) & kPins);
  const bool expected = key == (lock_step_ != 1);
  lock_step_ = expected && same_pins ? lock_step_ + 1 : 0;
  reg_(LCKR) = value & kPins;
  if (lock_step_ == 3) reg_(LCKR) |= kLockKey;
}

uint32_t Gpio::pins_in_mode(uint32_t mode) const { return pins_with(reg_(MODER), mode); }

// Output pins, except open-drain ones that are released.
uint32_t Gpio::strongly_driven() const { return pins_in_mode(kOutput) & ~(reg_(OTYPER) & reg_(ODR)); }

void Gpio::refresh() {
  const uint32_t own = strongly_driven();
  const uint32_t down = pins_with(reg_(PUPDR), 2);
  const uint32_t up = pins_with(reg_(PUPDR), 1) | (pulled_up_ & ~down);
  // A jumper is as good as a driver of its own.
  const uint32_t levels = outside_.levels({.driven = own | jumper_driven_,
                                           .high = (reg_(ODR) & own) | (jumper_ & ~own),
                                           .pull_up = up,
                                           .pull_down = down});

  const uint32_t changed = levels ^ levels_;
  const uint32_t drive_changed = own ^ own_driven_;
  levels_ = levels;
  own_driven_ = own;

  const uint32_t outputs = pins_in_mode(kOutput) & levels;
  if (outputs != outputs_) {
    outputs_ = outputs;
    chip_.set_output(name(), 1, outputs);
  }
  const PinDrive drive{.driven = own, .high = reg_(ODR) & own, .pull_up = up & ~own, .pull_down = down & ~own};
  if (drive != shown_) {
    shown_ = drive;
    chip_.drive_pins(name(), drive);
  }
  for (const Jumper& jumper : jumpers_) {
    const uint32_t mask = bit(jumper.pin);
    if (((changed | drive_changed) & mask) == 0) continue;
    if (Gpio* other = part<Gpio>(jumper.other.port)) {
      other->drive_from_jumper(jumper.other.pin, (own & mask) != 0, (reg_(ODR) & mask) != 0);
    }
  }
  if (changed == 0) return;
  for (unsigned pin = 0; pin < 16; ++pin) {
    if ((changed & bit(pin)) == 0) continue;
    const bool level = (levels & bit(pin)) != 0;
    if (exti_ != nullptr) exti_->pin_changed(name().back(), pin, level);
    for (PinListener* listener : listeners_[pin]) listener->pin_changed(*this, pin, level);
  }
}

void Gpio::drive_from_jumper(unsigned pin, bool driven, bool level) {
  const uint32_t mask = bit(pin);
  const uint32_t before = (jumper_driven_ & mask) | (jumper_ & mask) << 16;
  jumper_driven_ = (jumper_driven_ & ~mask) | (driven ? mask : 0);
  jumper_ = (jumper_ & ~mask) | (driven && level ? mask : 0);
  if (before != ((jumper_driven_ & mask) | (jumper_ & mask) << 16)) refresh();
}

void Gpio::input(std::string_view, uint32_t reg, uint32_t value) {
  if (reg == 0) {
    outside_.drive_all(value, kPins);
  } else if (reg >= 16 && reg < 32) {
    outside_.set(reg - 16, value);
  } else {
    return;
  }
  refresh();
}

void Gpio::on_state(StateIo& io) {
  outside_.state(io);
  io(jumper_, jumper_driven_, levels_, outputs_, own_driven_, shown_, lock_step_);
}

}  // namespace costar::target::stm32
