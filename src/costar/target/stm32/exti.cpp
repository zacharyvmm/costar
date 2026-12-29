#include "costar/target/stm32/exti.hpp"

#include <format>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/syscfg.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

namespace syscfg {
enum : uint32_t { MEMRMP = 0x00, PMC = 0x04, EXTICR1 = 0x08, EXTICR4 = 0x14, CMPCR = 0x20, CFGR = 0x2C };
constexpr uint32_t kCompensation = bit(0), kCompensationReady = bit(8);

Registers table(const PeripheralSpec& spec) {
  Registers all = {{MEMRMP, "MEMRMP"}, {PMC, "PMC"}, {0x08, "EXTICR1"}, {0x0C, "EXTICR2"}, {0x10, "EXTICR3"},
                   {0x14, "EXTICR4"}, {CMPCR, "CMPCR"}};
  if (flag_param(spec, "fm_plus", false)) all.push_back({CFGR, "CFGR"});
  return all;
}
}  // namespace syscfg

enum : uint32_t { IMR = 0x00, EMR = 0x04, RTSR = 0x08, FTSR = 0x0C, SWIER = 0x10, PR = 0x14 };

// The system configuration controller of the F4 (RM0090 ch. 9): which port's
// pin feeds each EXTI line, and what is at address 0: the flash after every
// reset (the boot pins aren't modelled), or SRAM if firmware asks.
class SyscfgF4 final : public Model, public ExtiPorts {
 public:
  SyscfgF4(Chip& chip, const PeripheralSpec& spec);
  char exti_port(unsigned line) const override;

 private:
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void on_reset() override { show_at_0(0); }
  void show_at_0(uint32_t mode);
};

// External interrupts of the F2, F4 and F7 (RM0090 ch. 12): edges on pins and
// on the chip's own wake-up lines, latched until firmware clears them.
//
// Board: `irqs` are the lines for EXTI 0, 1, 2, 3, 4, 5-9, 10-15, then 16
// (PVD), 17 (RTC alarm), 18 (USB FS wake-up), 19 (Ethernet wake-up), 20 (USB HS
// wake-up), 21 (RTC tamper and time stamp), 22 (RTC wake-up).
class ExtiF4 final : public Exti {
 public:
  static constexpr unsigned kLines = 23;

  ExtiF4(Chip& chip, const PeripheralSpec& spec);

  void pin_changed(char port, unsigned pin, bool level) override;
  void set_line(unsigned line, bool level) override;
  void ports_changed() override;

 private:
  void on_write(uint32_t reg, uint32_t value) override;
  void on_reset() override;
  void connect() override;
  void on_state(StateIo& io) override { io(levels_); }
  void update_interrupts();

  SyscfgF4* syscfg_ = nullptr;
  uint32_t levels_ = 0;
};

constexpr uint32_t kAllLines = (1u << ExtiF4::kLines) - 1;

// The board's `irqs` index for an EXTI line.
size_t irq_index(unsigned line) { return line < 5 ? line : line < 10 ? 5 : line < 16 ? 6 : line - 9; }

// ── SYSCFG ────────────────────────────────────────────────────────────

SyscfgF4::SyscfgF4(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, syscfg::table(spec)) {}

char SyscfgF4::exti_port(unsigned line) const {
  return static_cast<char>('a' + bits(reg_(syscfg::EXTICR1 + line / 4 * 4), line % 4 * 4, 4));
}

uint32_t SyscfgF4::value(uint32_t reg) const {
  const uint32_t value = reg_(reg);
  const bool compensated = reg == syscfg::CMPCR && (value & syscfg::kCompensation) != 0;
  return compensated ? value | syscfg::kCompensationReady : value;
}

void SyscfgF4::on_write(uint32_t reg, uint32_t value) {
  using namespace syscfg;
  if (reg == MEMRMP) show_at_0(bits(value, 0, 3));
  reg_(reg) = value;
  if (reg >= EXTICR1 && reg <= EXTICR4) {
    reg_(reg) = value & 0xFFFF;
    if (Exti* exti = part<Exti>("exti")) exti->ports_changed();
  }
}

void SyscfgF4::show_at_0(uint32_t mode) {
  constexpr uint32_t kSram = 0x2000'0000, kLeastSram1 = 96 * 1024;
  switch (mode) {
    case 0:
      if (const Flash* flash = part<Flash>("flash")) chip_.map_alias(0, flash->base(), flash->size());
      break;
    case 3: chip_.map_alias(0, kSram, kLeastSram1); break;
    default: unsupported(std::format("memory remap mode {} (MEMRMP)", mode));
  }
}

// ── EXTI ──────────────────────────────────────────────────────────────

ExtiF4::ExtiF4(Chip& chip, const PeripheralSpec& spec)
    : Exti(chip, spec,
           {{IMR, "IMR"}, {EMR, "EMR"}, {RTSR, "RTSR"}, {FTSR, "FTSR"}, {SWIER, "SWIER"}, {PR, "PR", 0, kAllLines}}) {}

void ExtiF4::connect() { syscfg_ = part<SyscfgF4>("syscfg"); }

void ExtiF4::on_reset() { ports_changed(); }

void ExtiF4::pin_changed(char port, unsigned pin, bool level) {
  const char selected = syscfg_ == nullptr ? 'a' : syscfg_->exti_port(pin);
  if (selected == port) set_line(pin, level);
}

void ExtiF4::ports_changed() {
  for (unsigned line = 0; line < 16; ++line) {
    const char port = syscfg_ == nullptr ? 'a' : syscfg_->exti_port(line);
    const auto* gpio = part<Gpio>(std::string("gpio") + port);
    const bool level = gpio != nullptr && gpio->level(line);
    levels_ = (levels_ & ~bit(line)) | (level ? bit(line) : 0);
  }
}

void ExtiF4::set_line(unsigned line, bool level) {
  const uint32_t mask = bit(line);
  if (((levels_ & mask) != 0) == level) return;
  levels_ ^= mask;
  if ((reg_(level ? RTSR : FTSR) & mask) == 0) return;
  reg_(PR) |= mask;
  if ((reg_(EMR) & mask) != 0) chip_.send_event();
  update_interrupts();
  fire(Trigger::ExtiLine, kPulse, line);
}

void ExtiF4::on_write(uint32_t reg, uint32_t value) {
  value &= kAllLines;
  switch (reg) {
    case PR:
      reg_(PR) &= ~value;
      reg_(SWIER) &= ~value;
      break;
    case SWIER: {
      const uint32_t raised = value & ~reg_(SWIER);
      reg_(SWIER) = value;
      reg_(PR) |= raised & reg_(IMR);
      if ((raised & reg_(EMR)) != 0) chip_.send_event();
      for (unsigned line = 0; line < kLines; ++line) {
        if ((raised & bit(line)) != 0) fire(Trigger::ExtiLine, kPulse, line);
      }
      break;
    }
    default: reg_(reg) = value;
  }
  update_interrupts();
}

void ExtiF4::update_interrupts() {
  const uint32_t active = reg_(PR) & reg_(IMR);
  uint32_t levels = 0;
  for (unsigned line = 0; line < kLines; ++line) {
    if ((active & bit(line)) != 0) levels |= bit(static_cast<unsigned>(irq_index(line)));
  }
  for (size_t n = 0; n < irq_lines().size(); ++n) set_irq(n, (levels & bit(static_cast<unsigned>(n))) != 0);
}

}  // namespace

std::unique_ptr<Peripheral> make_syscfg_f4(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<SyscfgF4>(chip, spec); }
std::unique_ptr<Peripheral> make_exti_f4(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<ExtiF4>(chip, spec); }

}  // namespace costar::target::stm32
