// Reset and clock control of the L0 (RM0367 ch. 7).  Its CSR has what other families
// have in BDCR.
//
// Board parameters, besides those of rcc_base.hpp:
//   msi_ppm   how much too fast the MSI is (0)
#include <algorithm>
#include <format>

#include "costar/target/stm32/rcc_base.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR = 0x00, ICSCR = 0x04, CRRCR = 0x08, CFGR = 0x0C, CIER = 0x10, CIFR = 0x14, CICR = 0x18, IOPRSTR = 0x1C, AHBRSTR = 0x20,
  APB2RSTR = 0x24, APB1RSTR = 0x28, IOPENR = 0x2C, AHBENR = 0x30, APB2ENR = 0x34, APB1ENR = 0x38, IOPSMENR = 0x3C,
  AHBSMENR = 0x40, APB2SMENR = 0x44, APB1SMENR = 0x48, CCIPR = 0x4C, CSR = 0x50,
};
constexpr uint64_t kHsiHz = 16'000'000;

// CR
constexpr uint32_t kHsiOn = bit(0), kHsiDivide = bit(3), kMsiOn = bit(8), kHseOn = bit(16), kPllOn = bit(24);
constexpr uint32_t kReadyFlags = bit(2) | bit(4) | bit(9) | bit(17) | bit(25);
// CFGR
constexpr uint32_t kSwitchStatus = 0xC, kWakeOnHsi = bit(15), kPllSettings = 0xFD'0000;
// CSR
constexpr uint32_t kLsiOn = bit(0), kLseOn = bit(8), kRtcOn = bit(18), kBackupReset = bit(19), kRemoveFlags = bit(23),
                   kResetFlags = 0xFF00'0000, kPinReset = bit(26);
constexpr uint32_t kBackupBits = 0x000F'FF00;

class RccL0 final : public RccBase {
 public:
  RccL0(Chip& chip, const PeripheralSpec& spec) : RccBase(chip, spec, table(), family()), msi_ppm_(int_param(spec, "msi_ppm", 0)) {}

  uint64_t hse_rtc() const override { return running(Hse, hse_hz_) / (2u << bits(reg_(CR), 20, 2)); }
  uint64_t running_msi() const override { return running(Msi, msi_hz()); }

 private:
  static Registers table() {
    return {{CR, "CR", 0x300}, {ICSCR, "ICSCR", 0xB000}, {CRRCR, "CRRCR"}, {CFGR, "CFGR"}, {CIER, "CIER"}, {CIFR, "CIFR"},
            {CICR, "CICR"}, {IOPRSTR, "IOPRSTR"}, {AHBRSTR, "AHBRSTR"}, {APB2RSTR, "APB2RSTR"}, {APB1RSTR, "APB1RSTR"},
            {IOPENR, "IOPENR"}, {AHBENR, "AHBENR", 0x100}, {APB2ENR, "APB2ENR"}, {APB1ENR, "APB1ENR"},
            {IOPSMENR, "IOPSMENR"}, {AHBSMENR, "AHBSMENR"}, {APB2SMENR, "APB2SMENR"}, {APB1SMENR, "APB1SMENR"},
            {CCIPR, "CCIPR"}, {CSR, "CSR", 0x0C00'0000}};
  }

  static Family family() {
    Family all;
    all.buses = {{Gate::Bus::Iop, IOPENR, IOPRSTR},
                 {Gate::Bus::Ahb1, AHBENR, AHBRSTR},
                 {Gate::Bus::Apb1, APB1ENR, APB1RSTR},
                 {Gate::Bus::Apb2, APB2ENR, APB2RSTR}};
    const auto choose = [&](const char* part, unsigned low, std::array<Clock, 4> clocks) { all.choices.push_back({part, CCIPR, low, 2, clocks}); };
    constexpr std::array<Clock, 4> kUart = {Clock::Bus, Clock::Sysclk, Clock::Hsi, Clock::Lse};
    constexpr std::array<Clock, 4> kI2c = {Clock::Bus, Clock::Sysclk, Clock::Hsi, Clock::None};
    choose("usart1", 0, kUart);
    choose("usart2", 2, kUart);
    choose("lpuart1", 10, kUart);
    choose("i2c1", 12, kI2c);
    choose("i2c3", 16, kI2c);
    choose("lptim1", 18, {Clock::Bus, Clock::Lsi, Clock::Hsi, Clock::Lse});
    all.on_bus = {"usart4", "usart5", "i2c2"};
    // Typical values of the datasheet.
    all.startup = {microseconds(4), milliseconds(2), microseconds(115), 0, 0, microseconds(200), 0, microseconds(5), microseconds(6), 0};
    all.lsi_hz = 37'000;
    all.max_hclk_mhz = 32;
    all.mhz_per_wait_state = 16;
    all.first = Msi;
    all.modes = mode_tables::kF0F3L0;
    return all;
  }

  bool in_backup_domain(uint32_t reg) const override { return reg == CSR; }

  void on_reset() override {
    // Standby leaves this register as it is (RM0367, "Exiting Standby mode").
    if (!power_on()) reg_(CSR) = status_after_reset(reg_(CSR), leaves_standby() ? ~0u : kResetFlags | kBackupBits);
    restart_oscillators();
    update();
  }

  uint32_t cause_flags(ResetCause cause) const override {
    switch (cause) {
      case ResetCause::Software: return kPinReset | bit(28);
      case ResetCause::Pin: return kPinReset;
      case ResetCause::IndependentWatchdog: return kPinReset | bit(29);
      case ResetCause::WindowWatchdog: return kPinReset | bit(30);
      case ResetCause::LowPower: return kPinReset | bit(31);
      case ResetCause::OptionBytes: return kPinReset | bit(25);
      case ResetCause::Standby: case ResetCause::Shutdown: return 0;
    }
    return 0;
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case CR: {
        const uint32_t divided = (reg_(CR) & kHsiDivide) != 0 && ready(Hsi) ? bit(4) : 0;
        return (reg_(CR) & ~kReadyFlags) | ready_flag(Hsi, 2) | divided | ready_flag(Msi, 9) | ready_flag(Hse, 17) | ready_flag(Pll, 25);
      }
      case CRRCR: return (reg_(CRRCR) & ~2u) | ready_flag(Hsi48, 1);
      case CICR: return 0;
      case CSR: return (reg_(CSR) & ~(bit(1) | bit(9))) | ready_flag(Lsi, 1) | ready_flag(Lse, 9);
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (write_common_register(reg, value)) return;
    switch (reg) {
      case CR: return write_control(value);
      case CFGR:
        if (is_on(Pll) && ((value ^ reg_(CFGR)) & kPllSettings) != 0) {
          warn_once(CFGR | 2, "CFGR's PLL settings are written while the PLL is on: ignored");
          value = (value & ~kPllSettings) | (reg_(CFGR) & kPllSettings);
        }
        reg_(CFGR) = (value & ~kSwitchStatus) | (reg_(CFGR) & kSwitchStatus);
        return update();
      case ICSCR:
        reg_(ICSCR) = value;
        return update();
      case CRRCR:
        reg_(CRRCR) = value;
        return switch_on(Hsi48, (value & 1) != 0);
      case CIER:
        reg_(CIER) = value;
        return update_interrupt();
      case CIFR: return;
      case CICR:
        reg_(CIFR) &= ~value;
        return update_interrupt();
      case CSR: return write_status(value);
      default: reg_(reg) = value;
    }
  }

  void write_control(uint32_t value) {
    static constexpr uint32_t kNeeded[] = {kMsiOn, kHsiOn, kHseOn, kPllOn};
    const uint32_t needed = kNeeded[bits(reg_(CFGR), 2, 2)];
    if ((needed & ~value) != 0) warn_once(CR | 2, "switches off the clock the system runs on: ignored");
    value |= needed;
    reg_(CR) = value & ~kReadyFlags;
    switch_on(Msi, (value & kMsiOn) != 0);
    switch_on(Hsi, (value & kHsiOn) != 0);
    switch_hse((value & kHseOn) != 0);
    if ((value & kPllOn) != 0 && !is_on(Pll) && !ready(bits(reg_(CFGR), 16, 1) != 0 ? Hse : Hsi)) {
      warn_once(CR | 1, "the PLL is switched on before its source is ready");
    }
    switch_on(Pll, (value & kPllOn) != 0);
    update();  // HSI16DIVEN
  }

  void write_status(uint32_t value) {
    if ((value & kRemoveFlags) != 0) reg_(CSR) &= ~kResetFlags;
    reg_(CSR) = (reg_(CSR) & ~kLsiOn) | (value & kLsiOn);
    if (((value ^ reg_(CSR)) & kBackupBits & ~bit(9)) != 0 && may_write_backup_domain(CSR)) write_backup_domain(value);
    follow_lsi();
    switch_lse((reg_(CSR) & kLseOn) != 0);
    update();
  }

  void write_backup_domain(uint32_t value) {
    if ((value & kBackupReset) != 0) {
      reg_(CSR) = (reg_(CSR) & ~kBackupBits) | kBackupReset;
      return reset_backup_domain();
    }
    const uint32_t selected = bits(reg_(CSR), 16, 2);
    if (selected != 0 && bits(value, 16, 2) != selected) {
      warn_once(CSR | 3, "RTCSEL changes without a reset of the RTC: ignored");
      value = (value & ~0x3'0000u) | selected << 16;
    }
    reg_(CSR) = (reg_(CSR) & ~kBackupBits) | (value & kBackupBits & ~bit(9));
  }

  void became_ready(Source source) override {
    static constexpr std::pair<Source, unsigned> kFlags[] = {{Lsi, 0}, {Lse, 1}, {Hsi, 2}, {Hse, 3}, {Pll, 4}, {Msi, 5}, {Hsi48, 6}};
    const unsigned flag = std::ranges::find(kFlags, source, &std::pair<Source, unsigned>::first)->second;
    if ((reg_(CIER) & bit(flag)) != 0) reg_(CIFR) |= bit(flag);
    update_interrupt();
  }

  void update_interrupt() { set_irq(0, (reg_(CIFR) & reg_(CIER)) != 0); }

  // ── The clock tree ──────────────────────────────────────────────────

  bool wants_lsi() const override { return (reg_(CSR) & kLsiOn) != 0; }
  uint64_t hsi_hz() const override { return (reg_(CR) & kHsiDivide) != 0 ? kHsiHz / 4 : kHsiHz; }

  uint64_t msi_hz() const {
    const uint64_t hz = uint64_t{65'536} << std::min(bits(reg_(ICSCR), 13, 3), 6u);
    return hz + static_cast<uint64_t>(static_cast<int64_t>(hz) * msi_ppm_ / 1'000'000);
  }

  uint64_t vco() const {
    static constexpr unsigned kFactors[] = {3, 4, 6, 8, 12, 16, 24, 32, 48};
    const uint32_t config = reg_(CFGR);
    return (bits(config, 16, 1) != 0 ? hse_hz_ : hsi_hz()) * kFactors[std::min(bits(config, 18, 4), 8u)];
  }

  void follow_switch() override {
    const uint32_t wanted = bits(reg_(CFGR), 0, 2);
    static constexpr Source kSources[] = {Msi, Hsi, Hse, Pll};
    if (ready(kSources[wanted])) reg_(CFGR) = (reg_(CFGR) & ~kSwitchStatus) | wanted << 2;
  }

  void select_wakeup_clock() override {
    const bool hsi = (reg_(CFGR) & kWakeOnHsi) != 0;
    reg_(CFGR) = (reg_(CFGR) & ~0xFu) | (hsi ? 5 : 0);
    reg_(CR) = (reg_(CR) & ~(kMsiOn | kHsiOn | kHseOn | kPllOn)) | (hsi ? kHsiOn : kMsiOn);
    reg_(CRRCR) &= ~1u;
    wake_on(hsi ? Hsi : Msi);
  }

  Rates compute() const override {
    Rates r;
    const uint32_t config = reg_(CFGR);
    const uint32_t divide = bits(config, 22, 2) + 1;  // PLLDIV of 0 isn't allowed
    const uint64_t sources[] = {msi_hz(), hsi_hz(), hse_hz_, vco() / divide};
    r.sysclk = sources[bits(config, 2, 2)];
    r.hclk = r.sysclk / ahb_divisor(bits(config, 4, 4));
    const unsigned divide1 = apb_divisor(bits(config, 8, 3)), divide2 = apb_divisor(bits(config, 11, 3));
    r.pclk1 = r.hclk / divide1;
    r.pclk2 = r.hclk / divide2;
    r.timer1 = divide1 == 1 ? r.pclk1 : 2 * r.pclk1;
    r.timer2 = divide2 == 1 ? r.pclk2 : 2 * r.pclk2;
    r.clk48 = bits(reg_(CCIPR), 26, 1) != 0 ? running(Hsi48, 48'000'000) : ready(Pll) ? vco() / 2 : 0;
    if ((reg_(CSR) & kRtcOn) != 0) {
      const uint64_t clocks[] = {0, running_lse(), running_lsi(), hse_rtc()};
      r.rtc = clocks[bits(reg_(CSR), 16, 2)];
    }
    return r;
  }

  // The ADC works on the HSI, unless it takes its bus's clock.
  uint64_t other_rate(const Model& part) const override {
    if (part.name() == "adc1") return running(Hsi, kHsiHz);
    return part.name() == "rng" ? pll48() : RccBase::other_rate(part);
  }

  const int64_t msi_ppm_;
};

}  // namespace

std::unique_ptr<Peripheral> make_rcc_l0(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<RccL0>(chip, spec); }

}  // namespace costar::target::stm32
