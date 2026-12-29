// Power control of the H7 (RM0433 ch. 6).  Voltage scaling, the regulators and the
// backup supply are ready at once, and the supply never drops.  A chip that enters
// stop mode only sleeps here, as on the F4.
#include "costar/target/stm32/pwr.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

class PwrH7 final : public Pwr {
 public:
  PwrH7(Chip& chip, const PeripheralSpec& spec)
      : Pwr(chip, spec,
            {{CR1, "CR1", 0xF000'C000}, {CSR1, "CSR1", 0x4000}, {CR2, "CR2"}, {CR3, "CR3", 6}, {CPUCR, "CPUCR"},
             {D3CR, "D3CR", 0x4000}, {WKUPCR, "WKUPCR"}, {WKUPFR, "WKUPFR"}, {WKUPEPR, "WKUPEPR"}}) {}
  bool backup_writable() const override { return (reg_(CR1) & bit(8)) != 0; }

 private:
  enum : uint32_t {
    CR1 = 0x00, CSR1 = 0x04, CR2 = 0x08, CR3 = 0x0C, CPUCR = 0x10, D3CR = 0x18, WKUPCR = 0x20, WKUPFR = 0x24, WKUPEPR = 0x28,
  };
  static constexpr uint32_t kBackupRegulator = bit(0), kBackupRegulatorReady = bit(16);  // CR2
  static constexpr uint32_t kUsbRegulator = bit(24) | bit(25), kUsbReady = bit(26);      // CR3
  static constexpr uint32_t kStandby = 7, kClearFlags = bit(9);                          // CPUCR: PDDS_D1 to D3
  static constexpr uint32_t kScale = 3u << 14, kScaleReady = bit(13);                    // D3CR and, as they are now, CSR1

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case CSR1: return (reg_(D3CR) & kScale) | kScaleReady;
      case D3CR: return reg_(D3CR) | kScaleReady;
      case CR2: return reg_(CR2) | ((reg_(CR2) & kBackupRegulator) != 0 ? kBackupRegulatorReady : 0);
      case CR3: return reg_(CR3) | ((reg_(CR3) & kUsbRegulator) != 0 ? kUsbReady : 0);
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CSR1:
      case WKUPFR: return;
      case WKUPCR: reg_(WKUPFR) &= ~value; return;
      case CR2: reg_(CR2) = value & 0x11; return;  // BREN, MONEN
      case CR3:
        reg_(CR3) = value & 0x0300'0307;
        return;
      case CPUCR:
        if ((value & kStandby) == kStandby) {
          warn_once(CPUCR | 1, "standby mode (PWR_CPUCR.PDDS) is not modelled: the chip will only sleep");
        }
        reg_(CPUCR) = value & ~kClearFlags;
        return;
      case D3CR: reg_(D3CR) = value & kScale; return;
      default: reg_(reg) = value;
    }
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_pwr_h7(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<PwrH7>(chip, spec); }

}  // namespace costar::target::stm32
