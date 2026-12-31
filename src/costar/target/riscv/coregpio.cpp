// Microchip's (Microsemi's) CoreGPIO 3, the GPIO port on the APB bus of Mi-V
// designs.  Sources: handbook HB0183 and the core's own Verilog.
#include <array>
#include <format>
#include <stdexcept>

#include "costar/target/params.hpp"
#include "costar/target/pins.hpp"
#include "costar/target/riscv/peripherals.hpp"

namespace costar::target::riscv {

namespace {

constexpr uint32_t bit(unsigned index) { return 1u << index; }

// Up to 32 pins, each with a configuration register of its own.  This is the core
// with a 32-bit APB (APB_WIDTH) whose pins are all configured by firmware: one
// whose pins the FPGA design fixes (FIXED_CONFIG) ignores the configuration
// registers, and isn't modelled.
//
// A pin's input is the level at the pin, also while it is an output, and a pin
// that nothing drives or pulls is low.  A pin is driven while both its output
// register and its output buffer are on; designs that leave GPIO_OE unconnected
// and drive a pin without its buffer aren't modelled.
//
// While a pin's interrupt is enabled it remembers rising and falling edges, whatever
// its type is: a change of type shows the ones that came before.  Disabling the
// interrupt forgets them.  Level interrupts follow the pin and can't be cleared.
//
// The three clocks from a pin to its input register are left out.
//
// A registers device like SiFive's GPIO (sifive.cpp): 0, the levels driven from
// outside; 1, the outputs' levels; 32-63, a Level for one pin.
//
// `irqs`: one for all pins (INT_OR), or one for each pin (INT); none: not connected.
// Parameters: pins (32); pulled_up, the mask of the pins with a resistor to the
// supply on the board (0).
class CoreGpio final : public Peripheral {
 public:
  CoreGpio(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    pins_ = params.number("pins", 32);
    pulled_up_ = params.number("pulled_up", 0);
    params.finish();
    if (pins_ == 0 || pins_ > 32) throw std::invalid_argument(spec.name + ": pins must be 1 to 32");
    mask_ = pins_ == 32 ? ~0u : bit(pins_) - 1;
    if ((pulled_up_ & ~mask_) != 0) throw std::invalid_argument(spec.name + ": pulled_up has pins that it doesn't have");
    if (irqs_.size() > 1 && irqs_.size() != pins_) {
      throw std::invalid_argument(spec.name + ": irqs needs one interrupt for all pins, or one for each");
    }
  }

  std::vector<DeviceSpec> devices() const override {
    return {{.name = name(), .kind = DeviceKind::Registers, .pins = pins_, .first_pin_register = 32}};
  }

  void reset() override {
    configs_ = {};
    output_ = rose_ = fell_ = 0;
    refresh();
  }
  void state(StateIo& io) override {
    outside_.state(io);
    io(configs_, output_, rose_, fell_, levels_, outputs_, shown_);
  }

  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg == 0) {
      outside_.drive_all(value, mask_);
    } else if (reg >= 32 && reg < 32 + pins_) {
      outside_.set(reg - 32, value);
    }
    refresh();
  }

  // The driver reads and writes configuration registers as bytes, too.  The bus has
  // no byte enables, so a narrow write to a register of more than 8 bits would also
  // write whatever is on its other lines.
  uint32_t read(uint32_t offset, unsigned width) override {
    if (const auto now = peek(offset, width); now && offset % 4 == 0) return *now;
    chip_.unsupported(std::format("{}: a {}-byte read at offset 0x{:x}", name(), width, offset));
    return 0;
  }
  void write(uint32_t offset, uint32_t value, unsigned width) override {
    const bool config = offset < 4 * pins_;
    if (offset % 4 != 0 || !this->value(offset) || (width != 4 && !config)) {
      return chip_.unsupported(std::format("{}: a {}-byte write of 0x{:x} at offset 0x{:x}", name(), width, value, offset));
    }
    if (config) {
      configs_[offset / 4] = static_cast<uint8_t>(value);
    } else if (offset == kInterrupts) {
      rose_ &= ~value;
      fell_ &= ~value;
    } else if (offset == kOutputs) {
      output_ = value & mask_;
    }
    refresh();
  }
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override {
    const std::optional<uint32_t> word = value(offset & ~3u);
    if (!word) return std::nullopt;
    const uint32_t shifted = *word >> 8 * (offset & 3);
    return width == 4 ? shifted : shifted & (bit(8 * width) - 1);
  }
  std::optional<Steady> steady(uint32_t offset, unsigned width) const override {
    const std::optional<uint32_t> now = offset % 4 == 0 ? peek(offset, width) : std::nullopt;
    if (!now) return std::nullopt;
    return Steady{*now, kNever};
  }

  std::string register_name(uint32_t offset) const override {
    if (offset % 4 == 0 && offset < 4 * pins_) return std::format("CONFIG_{}", offset / 4);
    switch (offset) {
      case kInterrupts: return "INTR";
      case kInputs: return "GPIN";
      case kOutputs: return "GPOUT";
      default: return "";
    }
  }

 private:
  static constexpr uint32_t kInterrupts = 0x80, kInputs = 0x90, kOutputs = 0xA0;
  // Of a configuration register.
  static constexpr uint32_t kOutputOn = bit(0), kInputOn = bit(1), kBufferOn = bit(2), kInterruptOn = bit(3);
  enum Type : uint32_t { kHigh, kLow, kRising, kFalling, kBoth };

  // The pins that have all of `bits` in their configuration.
  uint32_t pins_with(uint32_t bits) const {
    uint32_t pins = 0;
    for (unsigned pin = 0; pin < pins_; ++pin) {
      if ((configs_[pin] & bits) == bits) pins |= bit(pin);
    }
    return pins;
  }

  uint32_t interrupts() const {
    const uint32_t of_type[8] = {levels_, ~levels_, rose_, fell_, rose_ | fell_};  // the others are invalid: never
    uint32_t pins = 0;
    for (unsigned pin = 0; pin < pins_; ++pin) {
      if ((configs_[pin] & kInterruptOn) != 0) pins |= of_type[configs_[pin] >> 5] & bit(pin);
    }
    return pins;
  }

  std::optional<uint32_t> value(uint32_t offset) const {
    if (offset < 4 * pins_) return configs_[offset / 4];
    switch (offset) {
      case kInterrupts: return interrupts();
      case kInputs: return levels_ & pins_with(kInputOn);
      case kOutputs: return output_;
      default: return std::nullopt;
    }
  }

  void refresh() {
    const uint32_t driven = pins_with(kOutputOn | kBufferOn), outputs = output_ & driven;
    const PinDrive drive{.driven = driven, .high = outputs, .pull_up = pulled_up_ & ~driven};
    const uint32_t before = levels_, enabled = pins_with(kInterruptOn);
    levels_ = outside_.levels(drive) & mask_;
    rose_ = (rose_ | (levels_ & ~before)) & enabled;
    fell_ = (fell_ | (before & ~levels_)) & enabled;
    if (outputs != outputs_) {
      outputs_ = outputs;
      chip_.set_output(name(), 1, outputs);
    }
    if (drive != shown_) {
      shown_ = drive;
      chip_.drive_pins(name(), drive);
    }
    const uint32_t interrupts = this->interrupts();
    if (irqs_.size() == 1) {
      chip_.set_irq(irqs_[0], interrupts != 0);
    } else {
      for (unsigned pin = 0; pin < irqs_.size(); ++pin) chip_.set_irq(irqs_[pin], (interrupts & bit(pin)) != 0);
    }
  }

  const std::vector<unsigned> irqs_;
  uint32_t pins_, mask_, pulled_up_;
  PinsOutside outside_;
  std::array<uint8_t, 32> configs_{};
  uint32_t output_ = 0;           // the output register
  uint32_t rose_ = 0, fell_ = 0;  // since they were cleared, of the pins with their interrupt enabled
  uint32_t levels_ = 0;
  uint32_t outputs_ = 0;  // what register 1 last said
  PinDrive shown_ = {};   // what drive_pins() last said
};

}  // namespace

std::unique_ptr<Peripheral> make_coregpio(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<CoreGpio>(chip, spec);
}

}  // namespace costar::target::riscv
