// Power control of the L4, G0, G4 and WB (RM0351 ch. 5, RM0444 ch. 4, RM0440 ch. 6,
// RM0434 ch. 6).  pwr_sleep.hpp has stop, standby and shutdown.  The supply never
// drops, so the voltage detectors stay quiet; a change of the core's voltage takes no
// time.
//
// Not modelled: the pull resistors that CR3.APC has on the pins in standby.
//
// Board parameters, besides those of pwr_sleep.hpp:
//   layout     "wb" for its second core's registers (which hold their values, and no more)
//   ports      how many GPIO ports have PUCRx and PDCRx (8)
//   cr5        CR5 is there (G4)
//   reset_CR1, reset_SR2
#include <format>

#include "costar/target/stm32/pwr_sleep.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR1 = 0x00, CR2 = 0x04, CR3 = 0x08, CR4 = 0x0C, SR1 = 0x10, SR2 = 0x14, SCR = 0x18, CR5 = 0x1C, PUCRA = 0x20, PDCRA = 0x24,
  kG4CR5 = 0x80, C2CR1 = 0x80, C2CR3 = 0x84, EXTSCR = 0x88,
};
// CR1
constexpr uint32_t kBackupWritable = bit(8), kLowPowerRun = bit(14), kMode = 7, kWbReset = 0x200;
// CR3
constexpr uint32_t kWakeupPins = 0x3F, kRetain = bit(8), kRetainWb = bit(9), kApplyPulls = bit(10), kInternalWakeup = bit(15);
// SR1, and SCR's bits that clear it
constexpr uint32_t kStandby = bit(8), kInternalWoke = bit(15);
constexpr uint32_t kLowPowerRegulator = bit(9);  // SR2
// EXTSCR
constexpr uint32_t kClearFlags = bit(0), kStandby1 = bit(8), kStop1 = bit(9);

class PwrL4 final : public SleepingPwr {
 public:
  PwrL4(Chip& chip, const PeripheralSpec& spec) : SleepingPwr(chip, spec, table(spec)) {}

  bool backup_writable() const override { return (reg_(CR1) & kBackupWritable) != 0; }

 private:
  static Registers table(const PeripheralSpec& spec) {
    const auto reset = [&](const char* key, int64_t otherwise) { return static_cast<uint32_t>(int_param(spec, key, otherwise)); };
    Registers all = {{CR1, "CR1", reset("reset_CR1", 0x200)}, {CR2, "CR2"}, {CR3, "CR3", 0x8000}, {CR4, "CR4"},
                     {SR1, "SR1"}, {SR2, "SR2", reset("reset_SR2", 0x100)}, {SCR, "SCR"}};
    for (uint32_t port = 0; port < int_param(spec, "ports", 8); ++port) {
      all.push_back({PUCRA + 8 * port, std::format("PUCR{}", static_cast<char>('A' + port))});
      all.push_back({PDCRA + 8 * port, std::format("PDCR{}", static_cast<char>('A' + port))});
    }
    if (flag_param(spec, "cr5", false)) all.push_back({kG4CR5, "CR5", 0x100});
    if (text_param(spec, "layout", "") == "wb") {
      all.push_back({CR5, "CR5", 0x4270});
      all.push_back({C2CR1, "C2CR1"});
      all.push_back({C2CR3, "C2CR3", 0x8000});
      all.push_back({EXTSCR, "EXTSCR"});
    }
    return all;
  }
  bool is_wb() const { return has(EXTSCR); }

  void on_reset() override {
    // The WB's LPMS stays through standby, unlike the rest of the register.
    if (is_wb() && !power_on()) reg_(CR1) = kWbReset | (reg_(CR1) & kMode);
    SleepingPwr::on_reset();
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == SCR) return 0;
    if (reg == SR1) return reg_(SR1) | (!is_wb() && was_in_standby() ? kStandby : 0) | (rtc_active() && rtc_wakes() ? kInternalWoke : 0);
    if (is_wb() && reg == EXTSCR) return reg_(EXTSCR) | (was_in_standby() ? kStandby1 : 0);
    if (reg == SR2) return reg_(SR2) | ((reg_(CR1) & kLowPowerRun) != 0 ? kLowPowerRegulator : 0);
    return reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case SR1: case SR2: return;
      case SCR:
        reg_(SR1) &= ~(value & kWakeupPins);
        if (!is_wb() && (value & kStandby) != 0) clear_standby_flag();
        return;
      case CR3:
        if ((value & kApplyPulls) != 0) warn_once(CR3 | 1, "the pull resistors of PUCRx and PDCRx (CR3.APC) are not modelled");
        reg_(CR3) = value;
        return;
      default: break;
    }
    if (is_wb() && reg == EXTSCR) {
      if ((value & kClearFlags) == 0) return;
      reg_(EXTSCR) &= ~kStop1;
      return clear_standby_flag();
    }
    reg_(reg) = value;
  }

  unsigned low_power_mode() const { return reg_(CR1) & kMode; }
  Mode deep_sleep() const override {
    static constexpr Mode kModes[] = {Mode::Stop0, Mode::Stop1, Mode::Stop2, Mode::Standby};
    const unsigned chosen = low_power_mode();
    if (chosen > 3) return Mode::Shutdown;
    if (chosen == 2 && (reg_(CR1) & kLowPowerRun) != 0) return Mode::Stop1;  // LPR rules stop 2 out
    return kModes[chosen];
  }
  bool asks_for_memory() const override { return (reg_(CR3) & (is_wb() ? kRetainWb : kRetain)) != 0; }
  bool pin_enabled(unsigned n) const override { return (reg_(CR3) & kWakeupPins & bit(n)) != 0; }
  bool pin_falling(unsigned n) const override { return (reg_(CR4) & bit(n)) != 0; }
  bool rtc_wakes() const override { return (reg_(CR3) & kInternalWakeup) != 0; }
  void flag_pin(unsigned n) override { reg_(SR1) |= bit(n); }
  bool wakeup_flagged() const override { return (value(SR1) & (kWakeupPins | kInternalWoke)) != 0; }
  void flag_stop() override {
    if (is_wb()) reg_(EXTSCR) |= kStop1;
  }
  bool survives_standby(uint32_t reg) const override {
    return reg == CR3 || reg == CR4 || reg == SR1 || (reg >= PUCRA && reg < kG4CR5) || (is_wb() && reg == CR1);
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_pwr_l4(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<PwrL4>(chip, spec); }

}  // namespace costar::target::stm32
