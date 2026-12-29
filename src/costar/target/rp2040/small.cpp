// The parts with little to do: SYSCFG, SYSINFO, TBMAN, BUSCTRL, and USB, which
// has no model.
#include <format>
#include <memory>
#include <stdexcept>
#include <utility>

#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

namespace {

// SYSCFG (datasheet 2.21).  Routing interrupts to the NMI isn't supported; the
// other settings have no effect here.
class Syscfg final : public Model {
 public:
  enum : uint32_t { PROC0_NMI_MASK = 0x00, PROC1_NMI_MASK = 0x04 };
  Syscfg(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{PROC0_NMI_MASK, "PROC0_NMI_MASK"}, {PROC1_NMI_MASK, "PROC1_NMI_MASK"},
               {0x08, "PROC_CONFIG", 0x10000000, 0xFF000000}, {0x0C, "PROC_IN_SYNC_BYPASS", 0, 0x3FFFFFFF},
               {0x10, "PROC_IN_SYNC_BYPASS_HI", 0, 0x3F}, {0x14, "DBGFORCE", 0x66, 0xEE},
               {0x18, "MEMPOWERDOWN", 0, 0xFF}}) {}

 private:
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg <= PROC1_NMI_MASK && value != 0) return unsupported("interrupts as NMI (PROCn_NMI_MASK)");
    reg_(reg) = value;
  }
};

// Only registers that are read: SYSINFO says that this is an RP2040 B2.
class Constants final : public Model {
 public:
  Constants(Chip& chip, const PeripheralSpec& spec, Registers table) : Model(chip, spec, std::move(table)) {}
};

// BUSCTRL (datasheet 2.1.5).  No access ever waits for another, so priorities
// change nothing and the counters stay 0.
class Busctrl final : public Model {
 public:
  Busctrl(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table()) {}

 private:
  static Registers table() {
    Registers all = {{0x0, "BUS_PRIORITY", 0, 0x1111}, {0x4, "BUS_PRIORITY_ACK", 1, 0}};
    add_registers(all, 4, 8, {{0x8, "PERFCTR", 0, 0, 0xFFFFFF}, {0xC, "PERFSEL", 0x1F, 0x1F}});
    return all;
  }
  void on_write(uint32_t reg, uint32_t value) override {
    const bool counter = reg >= 0x8 && reg % 8 == 0;
    if (!counter) reg_(reg) = value;
  }
};

// The USB controller, off.  All that firmware can do with it is to leave it so:
// the Pico SDK powers its transceiver down when it starts.
class UsbOff final : public Model {
 public:
  UsbOff(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, {{MAIN_CTRL, "MAIN_CTRL", 0, 0x8000'0003}, {SIE_CTRL, "SIE_CTRL", 0, 0xFF07'FF5F}}) {}

 private:
  enum : uint32_t { MAIN_CTRL = 0x40, SIE_CTRL = 0x4C };
  static constexpr uint32_t kPullDowns = bit(15), kPowerDown = bit(18);

  void on_write(uint32_t reg, uint32_t value) override {
    const bool stays_off = (value & ~(reg == SIE_CTRL ? kPullDowns | kPowerDown : 0)) == 0;
    if (!stays_off) {
      return chip_.unsupported(name() + ": there is no model of USB, and firmware turns it on (with the Pico SDK, build "
                                        "with pico_enable_stdio_usb off)");
    }
    reg_(reg) = value;
  }
};

}  // namespace

std::unique_ptr<Model> make_usb(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<UsbOff>(chip, spec); }
std::unique_ptr<Model> make_syscfg(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Syscfg>(chip, spec); }
std::unique_ptr<Model> make_sysinfo(Chip& chip, const PeripheralSpec& spec) {
  const Registers table = {{0x00, "CHIP_ID", 0x20002927, 0}, {0x04, "PLATFORM", 2, 0}, {0x40, "GITREF_RP2040", 0, 0}};
  return std::make_unique<Constants>(chip, spec, table);
}
std::unique_ptr<Model> make_tbman(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Constants>(chip, spec, Registers{{0x0, "PLATFORM", 5, 0}});
}
std::unique_ptr<Model> make_busctrl(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Busctrl>(chip, spec); }

}  // namespace costar::target::rp2040
