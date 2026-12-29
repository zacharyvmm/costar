#include "costar/target/stm32/pwr.hpp"

#include <format>

#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

void Pwr::ask_for_standby(uint32_t reg, const char* field) {
  const bool only_sleeps = rcc() == nullptr || in(rcc()->modes(), Mode::Standby).has_power();
  if (only_sleeps) warn_once(reg | 1, std::format("standby mode ({}) is not modelled: the chip will only sleep", field));
}

namespace {
enum : uint32_t { CR = 0x00, CSR = 0x04 };
// CR
constexpr uint32_t kPowerDown = bit(1), kClearWakeup = bit(2), kClearStandby = bit(3), kBackupWritable = bit(8),
                   kOverDrive = bit(16), kOverDriveSwitch = bit(17);
// CSR
constexpr uint32_t kWakeup = bit(0), kStandby = bit(1), kBackupRegulatorReady = bit(3), kWakeupPin = bit(8),
                   kBackupRegulator = bit(9), kScalingReady = bit(14), kOverDriveReady = bit(16),
                   kOverDriveSwitchReady = bit(17);

// Power control of the F4 (RM0090 ch. 5).  Voltage scaling, over-drive and the backup
// regulator are ready at once.  The supply never drops, so the voltage
// detector stays quiet.  A chip that enters stop mode only sleeps here: its
// clocks keep running, so time and wake-up are right and the consumption
// (which costar doesn't model) isn't.  Standby, which ends in a reset, is
// reported when it is asked for.
//
// Board parameters: over_drive (F42x, F446).
class PwrF4 final : public Pwr {
 public:
  PwrF4(Chip& chip, const PeripheralSpec& spec);
  bool backup_writable() const override { return (reg_(CR) & kBackupWritable) != 0; }

 private:
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  const bool over_drive_;
};

PwrF4::PwrF4(Chip& chip, const PeripheralSpec& spec)
    : Pwr(chip, spec, {{CR, "CR", static_cast<uint32_t>(int_param(spec, "reset_CR", 0x4000))}, {CSR, "CSR"}}),
      over_drive_(flag_param(spec, "over_drive", false)) {}

uint32_t PwrF4::value(uint32_t reg) const {
  if (reg == CR) return reg_(CR);
  const uint32_t control = reg_(CR);
  uint32_t status = reg_(CSR);
  if ((status & kBackupRegulator) != 0) status |= kBackupRegulatorReady;
  if (rcc() != nullptr && rcc()->pll_ready()) status |= kScalingReady;
  if (over_drive_ && (control & kOverDrive) != 0) status |= kOverDriveReady;
  if (over_drive_ && (control & kOverDriveSwitch) != 0) status |= kOverDriveSwitchReady;
  return status;
}

void PwrF4::on_write(uint32_t reg, uint32_t value) {
  if (reg == CSR) {
    reg_(CSR) = (reg_(CSR) & (kWakeup | kStandby)) | (value & (kWakeupPin | kBackupRegulator));
    return;
  }
  if ((value & kClearWakeup) != 0) reg_(CSR) &= ~kWakeup;
  if ((value & kClearStandby) != 0) reg_(CSR) &= ~kStandby;
  if ((value & kPowerDown) != 0) ask_for_standby(CR, "PWR_CR.PDDS");
  reg_(CR) = value & ~(kClearWakeup | kClearStandby);
}

// The F7's (RM0385 ch. 4) has the same control bits, and flags for each of its
// six wake-up pins in two more registers.
class PwrF7 final : public Pwr {
 public:
  PwrF7(Chip& chip, const PeripheralSpec& spec)
      : Pwr(chip, spec, {{CR1, "CR1", 0xC000}, {CSR1, "CSR1"}, {CR2, "CR2"}, {CSR2, "CSR2"}}) {}
  bool backup_writable() const override { return (reg_(CR1) & kBackupWritable) != 0; }

 private:
  enum : uint32_t { CR1 = 0x00, CSR1 = 0x04, CR2 = 0x08, CSR2 = 0x0C };
  static constexpr uint32_t kPins = 0x3F;

  uint32_t value(uint32_t reg) const override {
    if (reg != CSR1) return reg_(reg);
    uint32_t status = reg_(CSR1);
    if ((status & kBackupRegulator) != 0) status |= kBackupRegulatorReady;
    if (rcc() != nullptr && rcc()->pll_ready()) status |= kScalingReady;
    if ((reg_(CR1) & kOverDrive) != 0) status |= kOverDriveReady;
    if ((reg_(CR1) & kOverDriveSwitch) != 0) status |= kOverDriveSwitchReady;
    return status;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CR1:
        if ((value & kPowerDown) != 0) ask_for_standby(CR1, "PWR_CR1.PDDS");
        reg_(CR1) = value & ~(kClearStandby | kClearWakeup);
        return;
      case CSR1: reg_(CSR1) = value & (kWakeupPin | kBackupRegulator); return;  // EIWUP, BRE
      case CR2: reg_(CR2) = value & kPins << 8; return;                         // the pins' polarity; CWUPFx read as 0
      default: reg_(CSR2) = value & kPins << 8; return;                         // the pins that are enabled
    }
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_pwr_f7(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<PwrF7>(chip, spec); }
std::unique_ptr<Peripheral> make_pwr_f4(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<PwrF4>(chip, spec); }

}  // namespace costar::target::stm32
