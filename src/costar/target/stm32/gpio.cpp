#include "costar/target/stm32/gpio.hpp"

#include <algorithm>
#include <stdexcept>

#include "costar/target/stm32/exti.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  MODER = 0x00, OTYPER = 0x04, OSPEEDR = 0x08, PUPDR = 0x0C, IDR = 0x10, ODR = 0x14, BSRR = 0x18, LCKR = 0x1C,
  AFRL = 0x20, AFRH = 0x24, BRR = 0x28, ASCR = 0x2C,
};
constexpr uint32_t kOutput = 1, kAnalog = 3;
constexpr uint32_t kLockKey = bit(16);

Registers table(const PeripheralSpec& spec) {
  // Port A and B come up with the debugger's pins configured.
  const auto reset = [&](std::string_view key) { return static_cast<uint32_t>(int_param(spec, key, 0)); };
  Registers all = {{MODER, "MODER", reset("reset_MODER")}, {OTYPER, "OTYPER"},
                   {OSPEEDR, "OSPEEDR", reset("reset_OSPEEDR")}, {PUPDR, "PUPDR", reset("reset_PUPDR")},
                   {IDR, "IDR"}, {ODR, "ODR"}, {BSRR, "BSRR"}, {LCKR, "LCKR"}, {AFRL, "AFRL"}, {AFRH, "AFRH"}};
  if (flag_param(spec, "brr", false)) all.push_back({BRR, "BRR"});
  if (flag_param(spec, "ascr", false)) all.push_back({ASCR, "ASCR"});
  return all;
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

Gpio::Gpio(Chip& chip, const PeripheralSpec& spec) : Gpio(chip, spec, table(spec)) {}

Gpio::Gpio(Chip& chip, const PeripheralSpec& spec, Registers registers)
    : Model(chip, spec, std::move(registers)), pulled_up_(static_cast<uint32_t>(int_param(spec, "pulled_up", 0)) & kPins) {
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
    case IDR: return levels();
    case BSRR: case BRR: return 0;
    default: return reg_(reg);
  }
}

void Gpio::on_write(uint32_t reg, uint32_t value) {
  switch (reg) {
    case IDR: return;
    case BSRR: reg_(ODR) = ((reg_(ODR) & ~(value >> 16)) | value) & kPins; break;
    case BRR: reg_(ODR) &= ~value; break;
    case ODR: reg_(ODR) = value & kPins; break;
    case OTYPER: reg_(OTYPER) = keep_locked(LCKR, OTYPER, value & kPins, 1, 0); break;
    case LCKR: return write_lock(LCKR, value);
    case AFRL: reg_(AFRL) = keep_locked(LCKR, AFRL, value, 4, 0); break;
    case AFRH: reg_(AFRH) = keep_locked(LCKR, AFRH, value, 4, 8); break;
    case ASCR: reg_(ASCR) = value & kPins; break;
    default: reg_(reg) = keep_locked(LCKR, reg, value, 2, 0);
  }
  refresh();
}

uint32_t Gpio::keep_locked(uint32_t lock_reg, uint32_t reg, uint32_t value, unsigned width, unsigned first_pin) const {
  const uint32_t lock = reg_(lock_reg);
  if ((lock & kLockKey) == 0) return value;
  uint32_t locked = 0;
  for (unsigned pin = first_pin; pin < std::min(first_pin + 32 / width, 16u); ++pin) {
    if ((lock & bit(pin)) != 0) locked |= ((1u << width) - 1) << (pin - first_pin) * width;
  }
  return (value & ~locked) | (reg_(reg) & locked);
}

void Gpio::write_lock(uint32_t reg, uint32_t value) {
  if ((reg_(reg) & kLockKey) != 0) return;
  const bool key = (value & kLockKey) != 0;
  const bool same_pins = lock_step_ == 0 || (value & kPins) == (reg_(reg) & kPins);
  const bool expected = key == (lock_step_ != 1);
  lock_step_ = expected && same_pins ? lock_step_ + 1 : 0;
  reg_(reg) = value & kPins;
  if (lock_step_ == 3) reg_(reg) |= kLockKey;
}

Gpio::Pins Gpio::pins() const {
  return {.outputs = pins_with(reg_(MODER), kOutput), .open_drain = reg_(OTYPER), .analog = pins_with(reg_(MODER), kAnalog),
          .pulled_up = pins_with(reg_(PUPDR), 1), .pulled_down = pins_with(reg_(PUPDR), 2), .data = reg_(ODR)};
}

void Gpio::refresh() {
  const Pins pins = this->pins();
  // Output pins, except open-drain ones that are released.
  const uint32_t own = pins.outputs & ~(pins.open_drain & pins.data);
  const uint32_t down = pins.pulled_down;
  const uint32_t up = pins.pulled_up | (pulled_up_ & ~down);
  // A jumper is as good as a driver of its own.
  const uint32_t levels = outside_.levels({.driven = own | jumper_driven_,
                                           .high = (pins.data & own) | (jumper_ & ~own),
                                           .pull_up = up,
                                           .pull_down = down});

  const uint32_t changed = levels ^ levels_;
  const uint32_t drive_changed = own ^ own_driven_;
  levels_ = levels;
  own_driven_ = own;

  const uint32_t outputs = pins.outputs & levels;
  if (outputs != outputs_) {
    outputs_ = outputs;
    chip_.set_output(name(), 1, outputs);
  }
  const PinDrive drive{.driven = own, .high = pins.data & own, .pull_up = up & ~own, .pull_down = down & ~own};
  if (drive != shown_) {
    shown_ = drive;
    chip_.drive_pins(name(), drive);
  }
  for (const Jumper& jumper : jumpers_) {
    const uint32_t mask = bit(jumper.pin);
    if (((changed | drive_changed) & mask) == 0) continue;
    if (Gpio* other = part<Gpio>(jumper.other.port)) {
      other->drive_from_jumper(jumper.other.pin, (own & mask) != 0, (pins.data & mask) != 0);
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
