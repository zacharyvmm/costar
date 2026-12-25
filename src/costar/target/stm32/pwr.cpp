#include "costar/target/stm32/pwr.hpp"

#include "costar/target/stm32/rcc.hpp"

namespace costar::target::stm32 {

namespace {
enum : uint32_t { CR = 0x00, CSR = 0x04 };
// CR
constexpr uint32_t kPowerDown = bit(1), kClearWakeup = bit(2), kClearStandby = bit(3), kBackupWritable = bit(8),
                   kOverDrive = bit(16), kOverDriveSwitch = bit(17);
// CSR
constexpr uint32_t kWakeup = bit(0), kStandby = bit(1), kBackupRegulatorReady = bit(3), kWakeupPin = bit(8),
                   kBackupRegulator = bit(9), kScalingReady = bit(14), kOverDriveReady = bit(16),
                   kOverDriveSwitchReady = bit(17);
}  // namespace

Pwr::Pwr(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec, {{CR, "CR", static_cast<uint32_t>(int_param(spec, "reset_CR", 0x4000))}, {CSR, "CSR"}}),
      over_drive_(flag_param(spec, "over_drive", false)) {}

bool Pwr::backup_writable() const { return (reg_(CR) & kBackupWritable) != 0; }

uint32_t Pwr::value(uint32_t reg) const {
  if (reg == CR) return reg_(CR);
  const uint32_t control = reg_(CR);
  uint32_t status = reg_(CSR);
  if ((status & kBackupRegulator) != 0) status |= kBackupRegulatorReady;
  if (rcc() != nullptr && rcc()->pll_ready()) status |= kScalingReady;
  if (over_drive_ && (control & kOverDrive) != 0) status |= kOverDriveReady;
  if (over_drive_ && (control & kOverDriveSwitch) != 0) status |= kOverDriveSwitchReady;
  return status;
}

void Pwr::on_write(uint32_t reg, uint32_t value) {
  if (reg == CSR) {
    reg_(CSR) = (reg_(CSR) & (kWakeup | kStandby)) | (value & (kWakeupPin | kBackupRegulator));
    return;
  }
  if ((value & kClearWakeup) != 0) reg_(CSR) &= ~kWakeup;
  if ((value & kClearStandby) != 0) reg_(CSR) &= ~kStandby;
  if ((value & kPowerDown) != 0) {
    warn_once(CR | 1, "standby mode (PWR_CR.PDDS) is not modelled: the chip will only sleep");
  }
  reg_(CR) = value & ~(kClearWakeup | kClearStandby);
}

}  // namespace costar::target::stm32
