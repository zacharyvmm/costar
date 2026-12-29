// Power control of the F0, F1, F3 and L0 (RM0091 ch. 5, RM0008 ch. 5, RM0316 ch. 7,
// RM0367 ch. 6): one control and one status register.  pwr_sleep.hpp has stop and
// standby.  The supply never drops, so the voltage detector stays quiet; a change of
// the core's voltage takes no time.
//
// Board parameters, besides those of pwr_sleep.hpp:
//   voltage_scaling   CR has VOS, and CSR its flags (L0)
//   reset_CR, reset_CSR
#include "costar/target/stm32/pwr_sleep.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t { CR = 0x00, CSR = 0x04 };
// CR
constexpr uint32_t kPowerDown = bit(1), kClearWakeup = bit(2), kClearStandby = bit(3), kBackupWritable = bit(8), kLowPowerRun = bit(14);
// CSR
constexpr uint32_t kWakeup = bit(0), kStandby = bit(1), kReferenceReady = bit(3), kLowPowerRegulator = bit(5), kWakeupPins = 0xFF00;

class PwrV1 final : public SleepingPwr {
 public:
  PwrV1(Chip& chip, const PeripheralSpec& spec)
      : SleepingPwr(chip, spec,
                    {{CR, "CR", static_cast<uint32_t>(int_param(spec, "reset_CR", 0))},
                     {CSR, "CSR", static_cast<uint32_t>(int_param(spec, "reset_CSR", 0))}}),
        scales_(flag_param(spec, "voltage_scaling", false)) {}

  bool backup_writable() const override { return (reg_(CR) & kBackupWritable) != 0; }

 private:
  uint32_t value(uint32_t reg) const override {
    if (reg == CR) return reg_(CR);
    const uint32_t status = reg_(CSR) | (was_in_standby() ? kStandby : 0);
    if (!scales_) return status;
    return status | kReferenceReady | ((reg_(CR) & kLowPowerRun) != 0 ? kLowPowerRegulator : 0);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CSR) return enable_pins(value);
    if ((value & kClearWakeup) != 0) reg_(CSR) &= ~kWakeup;
    if ((value & kClearStandby) != 0) clear_standby_flag();
    reg_(CR) = value & ~(kClearWakeup | kClearStandby);
  }

  // "An additional wakeup event is detected if the WKUP pin is enabled [...] when the WKUP pin level
  // is already high" (CSR.WUF, in all four manuals).
  void enable_pins(uint32_t value) {
    const uint32_t before = reg_(CSR);
    reg_(CSR) = (before & ~kWakeupPins) | (value & kWakeupPins & ((bit(static_cast<unsigned>(wakeup_pins())) - 1) << 8));
    for (unsigned n = 0; n < wakeup_pins(); ++n) {
      const bool was_enabled = (before & bit(8 + n)) != 0;
      if (!was_enabled && pin_enabled(n) && pin_high(n)) flag_pin(n);
    }
  }

  Mode deep_sleep() const override { return (reg_(CR) & kPowerDown) != 0 ? Mode::Standby : Mode::Stop0; }
  bool pin_enabled(unsigned n) const override { return (reg_(CSR) & bit(8 + n)) != 0; }
  void flag_pin(unsigned) override { reg_(CSR) |= kWakeup; }
  void flag_rtc() override { reg_(CSR) |= kWakeup; }
  bool wakeup_flagged() const override { return (reg_(CSR) & kWakeup) != 0; }
  bool survives_standby(uint32_t reg) const override { return reg == CSR; }

  const bool scales_;
};

}  // namespace

std::unique_ptr<Peripheral> make_pwr_v1(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<PwrV1>(chip, spec); }

}  // namespace costar::target::stm32
