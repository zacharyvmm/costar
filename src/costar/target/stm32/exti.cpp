#include "costar/target/stm32/exti.hpp"

#include <format>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/gpio.hpp"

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
constexpr uint32_t kAllLines = (1u << Exti::kLines) - 1;

// The board's `irqs` index for an EXTI line.
size_t irq_index(unsigned line) { return line < 5 ? line : line < 10 ? 5 : line < 16 ? 6 : line - 9; }

}  // namespace

// ── SYSCFG ────────────────────────────────────────────────────────────

Syscfg::Syscfg(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, syscfg::table(spec)) {}

char Syscfg::exti_port(unsigned line) const {
  return static_cast<char>('a' + bits(reg_(syscfg::EXTICR1 + line / 4 * 4), line % 4 * 4, 4));
}

uint32_t Syscfg::value(uint32_t reg) const {
  const uint32_t value = reg_(reg);
  const bool compensated = reg == syscfg::CMPCR && (value & syscfg::kCompensation) != 0;
  return compensated ? value | syscfg::kCompensationReady : value;
}

void Syscfg::on_write(uint32_t reg, uint32_t value) {
  using namespace syscfg;
  if (reg == MEMRMP) show_at_0(bits(value, 0, 3));
  reg_(reg) = value;
  if (reg >= EXTICR1 && reg <= EXTICR4) {
    reg_(reg) = value & 0xFFFF;
    if (Exti* exti = part<Exti>("exti")) exti->ports_changed();
  }
}

void Syscfg::show_at_0(uint32_t mode) {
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

Exti::Exti(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec,
            {{IMR, "IMR"}, {EMR, "EMR"}, {RTSR, "RTSR"}, {FTSR, "FTSR"}, {SWIER, "SWIER"}, {PR, "PR", 0, kAllLines}}) {}

void Exti::connect() { syscfg_ = part<Syscfg>("syscfg"); }

void Exti::on_reset() { ports_changed(); }

void Exti::pin_changed(char port, unsigned pin, bool level) {
  const char selected = syscfg_ == nullptr ? 'a' : syscfg_->exti_port(pin);
  if (selected == port) set_line(pin, level);
}

void Exti::ports_changed() {
  for (unsigned line = 0; line < 16; ++line) {
    const char port = syscfg_ == nullptr ? 'a' : syscfg_->exti_port(line);
    const auto* gpio = part<Gpio>(std::string("gpio") + port);
    const bool level = gpio != nullptr && gpio->level(line);
    levels_ = (levels_ & ~bit(line)) | (level ? bit(line) : 0);
  }
}

void Exti::set_line(unsigned line, bool level) {
  const uint32_t mask = bit(line);
  if (((levels_ & mask) != 0) == level) return;
  levels_ ^= mask;
  if ((reg_(level ? RTSR : FTSR) & mask) == 0) return;
  reg_(PR) |= mask;
  update_interrupts();
  fire(Trigger::ExtiLine, line);
}

void Exti::on_write(uint32_t reg, uint32_t value) {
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
      for (unsigned line = 0; line < kLines; ++line) {
        if ((raised & bit(line)) != 0) fire(Trigger::ExtiLine, line);
      }
      break;
    }
    case EMR:
      if (value != 0) warn_once(EMR | 1, "events (EMR) don't wake a core waiting in WFE: use an interrupt");
      reg_(EMR) = value;
      break;
    default: reg_(reg) = value;
  }
  update_interrupts();
}

void Exti::update_interrupts() {
  const uint32_t active = reg_(PR) & reg_(IMR);
  uint32_t levels = 0;
  for (unsigned line = 0; line < kLines; ++line) {
    if ((active & bit(line)) != 0) levels |= bit(static_cast<unsigned>(irq_index(line)));
  }
  for (size_t n = 0; n < irq_lines().size(); ++n) set_irq(n, (levels & bit(static_cast<unsigned>(n))) != 0);
}

}  // namespace costar::target::stm32
