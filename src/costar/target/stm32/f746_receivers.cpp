// REGISTERS ONLY: the F746's camera interface (RM0385 ch. 17) and S/PDIF receiver (ch. 35).
//
// Start-up code sets them up on boards with nothing connected.  They keep what is written, and
// never receive, raise a flag or interrupt.  Firmware that starts one (DCMI_CR.CAPTURE,
// SPDIFRX_CR.SPDIFRXEN) would wait for data that can't come: that stops the machine.
//
// Board: `irqs` = the interrupt, which is never raised.
#include <algorithm>
#include <string>
#include <utility>

#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

class Receiver final : public Model {
 public:
  // `keeps`: the offsets of the registers that hold what is written; the first one is CR.
  Receiver(Chip& chip, const PeripheralSpec& spec, Registers registers, std::vector<uint32_t> keeps, uint32_t starts, std::string what)
      : Model(chip, spec, std::move(registers)), keeps_(std::move(keeps)), starts_(starts), what_(std::move(what)) {}

 private:
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == keeps_.front() && (value & starts_) != 0) return unsupported(what_);
    if (std::ranges::find(keeps_, reg) != keeps_.end()) reg_(reg) = value;
  }
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  const std::vector<uint32_t> keeps_;
  const uint32_t starts_;
  const std::string what_;
};

}  // namespace

std::unique_ptr<Peripheral> make_f746_dcmi(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Receiver>(chip, spec,
                                    Registers{{0x00, "CR"}, {0x04, "SR"}, {0x08, "RISR"}, {0x0C, "IER"}, {0x10, "MISR"}, {0x14, "ICR"},
                                              {0x18, "ESCR"}, {0x1C, "ESUR"}, {0x20, "CWSTRTR"}, {0x24, "CWSIZER"}, {0x28, "DR"}},
                                    std::vector<uint32_t>{0x00, 0x0C, 0x18, 0x1C, 0x20, 0x24}, bit(0), "capturing from a camera (CR.CAPTURE)");
}

std::unique_ptr<Peripheral> make_f746_spdifrx(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Receiver>(chip, spec,
                                    Registers{{0x00, "CR"}, {0x04, "IMR"}, {0x08, "SR"}, {0x0C, "IFCR"}, {0x10, "DR"}, {0x14, "CSR"}, {0x18, "DIR"}},
                                    std::vector<uint32_t>{0x00, 0x04}, bit(0) | bit(1), "receiving S/PDIF (CR.SPDIFRXEN)");
}

}  // namespace costar::target::stm32
