// The F1's GPIO ports and AFIO (RM0008 ch. 9): four configuration bits for each pin,
// and pull resistors that ODR switches between up and down.  gpio.hpp has what a port
// shows to scenarios.
//
// AFIO chooses the ports of the EXTI lines.  Which pins its remap registers give a
// peripheral isn't checked: a UART is on its device whatever the pins say.
//
// Unsupported: the event output (EVCR.EVOE).
#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/syscfg.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

class GpioF1 final : public Gpio {
 public:
  GpioF1(Chip& chip, const PeripheralSpec& spec)
      : Gpio(chip, spec,
             {{CRL, "CRL", 0x4444'4444}, {CRH, "CRH", 0x4444'4444}, {IDR, "IDR"}, {ODR, "ODR"}, {BSRR, "BSRR"}, {BRR, "BRR"},
              {LCKR, "LCKR"}}) {}

 private:
  enum : uint32_t { CRL = 0x00, CRH = 0x04, IDR = 0x08, ODR = 0x0C, BSRR = 0x10, BRR = 0x14, LCKR = 0x18 };

  uint32_t on_read(uint32_t reg) override { return value(reg); }
  uint32_t value(uint32_t reg) const override {
    if (reg == IDR) return levels();
    return reg == BSRR || reg == BRR ? 0 : reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case IDR: return;
      case CRL: reg_(CRL) = keep_locked(LCKR, CRL, value, 4, 0); break;
      case CRH: reg_(CRH) = keep_locked(LCKR, CRH, value, 4, 8); break;
      case ODR: reg_(ODR) = value & kPins; break;
      case BSRR: reg_(ODR) = ((reg_(ODR) & ~(value >> 16)) | value) & kPins; break;
      case BRR: reg_(ODR) &= ~value; break;
      default: return write_lock(LCKR, value);
    }
    refresh();
  }

  Pins pins() const override {
    Pins all{.data = reg_(ODR)};
    // Both registers at once: GCC 13.3 for arm64 vectorises a loop that chooses one by
    // the pin, and then reads the word before CRL instead of CRH.
    const uint64_t fields = reg_(CRL) | uint64_t{reg_(CRH)} << 32;
    for (unsigned pin = 0; pin < 16; ++pin) {
      const uint32_t field = static_cast<uint32_t>(fields >> 4 * pin) & 0xF;
      const bool drives = bits(field, 0, 2) != 0;
      const uint32_t configuration = bits(field, 2, 2);
      const uint32_t mask = bit(pin);
      if (drives) {
        if (configuration < 2) all.outputs |= mask;
        if ((configuration & 1) != 0) all.open_drain |= mask;
      } else if (configuration == 0) {
        all.analog |= mask;
      } else if (configuration == 2) {
        ((reg_(ODR) & mask) != 0 ? all.pulled_up : all.pulled_down) |= mask;
      }
    }
    return all;
  }
};

class Afio final : public Model, public ExtiPorts {
 public:
  Afio(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{EVCR, "EVCR"}, {MAPR, "MAPR"}, {EXTICR1, "EXTICR1"}, {0x0C, "EXTICR2"}, {0x10, "EXTICR3"}, {EXTICR4, "EXTICR4"},
               {MAPR2, "MAPR2"}}) {}

  char exti_port(unsigned line) const override {
    return static_cast<char>('a' + bits(reg_(EXTICR1 + line / 4 * 4), line % 4 * 4, 4));
  }

 private:
  enum : uint32_t { EVCR = 0x00, MAPR = 0x04, EXTICR1 = 0x08, EXTICR4 = 0x14, MAPR2 = 0x1C };

  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  // RM0008 says of MAPR.SWJ_CFG that reads are undefined; ST's examples wait until it
  // reads as they wrote it.
  uint32_t value(uint32_t reg) const override { return reg_(reg); }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == EVCR && (value & bit(7)) != 0) return unsupported("the event output (EVCR.EVOE)");
    reg_(reg) = value;
    if (reg < EXTICR1 || reg > EXTICR4) return;
    reg_(reg) = value & 0xFFFF;
    if (Exti* exti = part<Exti>("exti")) exti->ports_changed();
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_gpio_f1(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<GpioF1>(chip, spec); }
std::unique_ptr<Peripheral> make_afio(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Afio>(chip, spec); }

}  // namespace costar::target::stm32
