// The system configuration controllers of the F7 (RM0385 ch. 7) and H7 (RM0433
// ch. 12): which port's pin feeds each EXTI line, and settings of the pads that have
// no effect here.  Address 0 is the ITCM memory on both; their option bytes, not
// SYSCFG, say where the core starts.
#include <format>
#include <utility>

#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/syscfg.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t { MEMRMP = 0x00, PMC = 0x04, EXTICR1 = 0x08, EXTICR4 = 0x14 };
constexpr uint32_t kCompensation = bit(0), kCompensationReady = bit(8);

Registers with_exti(Registers all) {
  for (uint32_t n = 0; n < 4; ++n) all.push_back({EXTICR1 + 4 * n, std::format("EXTICR{}", n + 1)});
  return all;
}

class SyscfgF7 : public Model, public ExtiPorts {
 public:
  // Board parameter: cbr (the F76x and F77x have CBR).
  SyscfgF7(Chip& chip, const PeripheralSpec& spec) : SyscfgF7(chip, spec, f7_registers(spec), 0x20) {}
  char exti_port(unsigned line) const override {
    return static_cast<char>('a' + bits(reg_(EXTICR1 + line / 4 * 4), line % 4 * 4, 4));
  }

 protected:
  SyscfgF7(Chip& chip, const PeripheralSpec& spec, Registers registers, uint32_t compensation)
      : Model(chip, spec, with_exti(std::move(registers))), compensation_(compensation) {}

  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  uint32_t value(uint32_t reg) const override {
    const bool compensated = reg == compensation_ && (reg_(reg) & kCompensation) != 0;
    return reg_(reg) | (compensated ? kCompensationReady : 0);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == MEMRMP) {
      if (bits(value, 8, 4) != 0) return unsupported("swapping the FMC's or the flash's banks (MEMRMP)");
      return;
    }
    if (reg < EXTICR1 || reg > EXTICR4) {
      reg_(reg) = value;
      return;
    }
    reg_(reg) = value & 0xFFFF;
    if (Exti* exti = part<Exti>("exti")) exti->ports_changed();
  }

 private:
  static Registers f7_registers(const PeripheralSpec& spec) {
    Registers all = {{MEMRMP, "MEMRMP"}, {PMC, "PMC"}, {0x20, "CMPCR"}};
    if (flag_param(spec, "cbr", false)) all.push_back({0x1C, "CBR"});
    return all;
  }

  const uint32_t compensation_;  // the register that switches the I/O compensation cell on
};

class SyscfgH7 final : public SyscfgF7 {
 public:
  SyscfgH7(Chip& chip, const PeripheralSpec& spec) : SyscfgF7(chip, spec, registers(), 0x20) {}

 private:
  static Registers registers() {
    Registers all = {{PMC, "PMCR", 0x0F00'0000}, {0x18, "CFGR"}, {0x20, "CCCSR"}, {0x24, "CCVR"}, {0x28, "CCCR"},
                     {0x2C, "PWRCR"}, {0x124, "PKGR"}};
    // The option bytes as the chip read them; reserved ones are 0.
    for (uint32_t n = 0; n < 18; ++n) {
      if (n != 1) all.push_back({0x300 + 4 * n, std::format("UR{}", n)});
    }
    return all;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg < 0x124) SyscfgF7::on_write(reg, value);
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_syscfg_f7(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<SyscfgF7>(chip, spec); }
std::unique_ptr<Peripheral> make_syscfg_h7(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<SyscfgH7>(chip, spec); }

}  // namespace costar::target::stm32
