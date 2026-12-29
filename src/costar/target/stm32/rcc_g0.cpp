// Reset and clock control of the G0 (RM0444 ch. 5).
//
// Board parameters, besides those of rcc_base.hpp:
//   hsi48   whether there is an HSI48, and with it CCIPR2 (G0B1, G0C1)
#include <algorithm>
#include <format>

#include "costar/target/stm32/rcc_base.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR = 0x00, ICSCR = 0x04, CFGR = 0x08, PLLCFGR = 0x0C, CRRCR = 0x14, CIER = 0x18, CIFR = 0x1C, CICR = 0x20,
  IOPRSTR = 0x24, AHBRSTR = 0x28, APBRSTR1 = 0x2C, APBRSTR2 = 0x30, IOPENR = 0x34, AHBENR = 0x38, APBENR1 = 0x3C,
  APBENR2 = 0x40, IOPSMENR = 0x44, AHBSMENR = 0x48, APBSMENR1 = 0x4C, APBSMENR2 = 0x50, CCIPR = 0x54, CCIPR2 = 0x58,
  BDCR = 0x5C, CSR = 0x60,
};
constexpr uint64_t kHsiHz = 16'000'000;

// CR
constexpr uint32_t kHsiOn = bit(8), kHseOn = bit(16), kHsi48On = bit(22), kPllOn = bit(24);
constexpr uint32_t kReadyFlags = bit(10) | bit(17) | bit(23) | bit(25);
constexpr uint32_t kSwitchStatus = 7u << 3;  // CFGR
// CSR
constexpr uint32_t kLsiOn = bit(0), kLsiReady = bit(1), kRemoveFlags = bit(23), kResetFlags = 0xFE00'0000, kPinReset = bit(26),
                   kPowerOnReset = bit(27);
// BDCR
constexpr uint32_t kLseOn = bit(0), kLseReady = bit(1), kRtcOn = bit(15), kBackupReset = bit(16);

class RccG0 final : public RccBase {
 public:
  RccG0(Chip& chip, const PeripheralSpec& spec) : RccBase(chip, spec, table(spec), family(has_second_choices(spec))) {}

  uint64_t hse_rtc() const override { return running(Hse, hse_hz_) / 32; }

 private:
  // The G0B1 and G0C1, which have an HSI48, have CCIPR2 too, and more choices in CCIPR.
  static bool has_second_choices(const PeripheralSpec& spec) { return flag_param(spec, "hsi48", false); }

  static Registers table(const PeripheralSpec& spec) {
    Registers all = {
        {CR, "CR", 0x500}, {ICSCR, "ICSCR", 0x4000}, {CFGR, "CFGR"}, {PLLCFGR, "PLLCFGR", 0x1000}, {CIER, "CIER"},
        {CIFR, "CIFR"}, {CICR, "CICR"}, {IOPRSTR, "IOPRSTR"}, {AHBRSTR, "AHBRSTR"}, {APBRSTR1, "APBRSTR1"},
        {APBRSTR2, "APBRSTR2"}, {IOPENR, "IOPENR"}, {AHBENR, "AHBENR", 0x100}, {APBENR1, "APBENR1"},
        {APBENR2, "APBENR2"}, {IOPSMENR, "IOPSMENR"}, {AHBSMENR, "AHBSMENR"}, {APBSMENR1, "APBSMENR1"},
        {APBSMENR2, "APBSMENR2"}, {CCIPR, "CCIPR"}, {BDCR, "BDCR"}, {CSR, "CSR", kPowerOnReset | kPinReset},
    };
    if (has_second_choices(spec)) {
      all.push_back({CRRCR, "CRRCR"});
      all.push_back({CCIPR2, "CCIPR2"});
    }
    return all;
  }

  static Family family(bool second_choices) {
    Family all;
    // Both of APB's registers are of one bus: Apb2 is the second.
    all.buses = {{Gate::Bus::Iop, IOPENR, IOPRSTR},
                 {Gate::Bus::Ahb1, AHBENR, AHBRSTR},
                 {Gate::Bus::Apb1, APBENR1, APBRSTR1},
                 {Gate::Bus::Apb2, APBENR2, APBRSTR2}};
    const auto choose = [&](const char* part, unsigned low, std::array<Clock, 4> clocks, uint32_t reg = CCIPR) {
      all.choices.push_back({part, reg, low, 2, clocks});
    };
    constexpr std::array<Clock, 4> kUart = {Clock::Bus, Clock::Sysclk, Clock::Hsi, Clock::Lse};
    constexpr std::array<Clock, 4> kI2c = {Clock::Bus, Clock::Sysclk, Clock::Hsi, Clock::None};
    constexpr std::array<Clock, 4> kLptim = {Clock::Bus, Clock::Lsi, Clock::Hsi, Clock::Lse};
    choose("usart1", 0, kUart);
    choose("usart2", 2, kUart);
    choose("lpuart1", 10, kUart);
    choose("i2c1", 12, kI2c);
    choose("lptim1", 18, kLptim);
    choose("lptim2", 20, kLptim);
    choose("adc1", 30, {Clock::Sysclk, Clock::PllP, Clock::Hsi, Clock::None});
    all.on_bus = {"usart4", "usart5", "usart6", "i2c3"};
    if (second_choices) {
      choose("usart3", 4, kUart);
      choose("lpuart2", 8, kUart);
      choose("i2c2", 14, kI2c);
      for (const char* fdcan : {"fdcan1", "fdcan2"}) choose(fdcan, 8, {Clock::Bus, Clock::PllQ, Clock::Hse, Clock::None}, CCIPR2);
    } else {
      all.on_bus.insert(all.on_bus.end(), {"usart3", "i2c2"});  // CCIPR has the I2S1's clock where the G0B1 has the I2C2's
    }
    // Typical values of the datasheet.
    all.startup = {microseconds(1), milliseconds(2), microseconds(30), 0, 0, microseconds(130), 0, 0, microseconds(3), 0};
    all.lsi_hz = 32'000;
    all.max_hclk_mhz = 64;
    all.mhz_per_wait_state = 24;
    all.first = Hsi;
    all.modes = mode_tables::kG0;
    return all;
  }

  bool in_backup_domain(uint32_t reg) const override { return reg == BDCR || reg == CSR; }

  void on_reset() override {
    if (!power_on()) reg_(CSR) = status_after_reset(reg_(CSR), kResetFlags);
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
      case ResetCause::Standby: return 0;
      case ResetCause::Shutdown: return kPinReset | kPowerOnReset;
    }
    return 0;
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case CR:
        return (reg_(CR) & ~kReadyFlags) | ready_flag(Hsi, 10) | ready_flag(Hse, 17) | ready_flag(Hsi48, 23) | ready_flag(Pll, 25);
      case CICR: return 0;
      case BDCR: return (reg_(BDCR) & ~kLseReady) | ready_flag(Lse, 1);
      case CSR: return (reg_(CSR) & ~kLsiReady) | ready_flag(Lsi, 1);
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CCIPR && bits(value, 22, 1) + bits(value, 24, 1) != 0) return unsupported("a timer on the PLL's clock (CCIPR.TIM1SEL, TIM15SEL)");
    if (write_common_register(reg, value)) return;
    switch (reg) {
      case CR: return write_control(value);
      case CFGR:
        reg_(CFGR) = (value & ~kSwitchStatus) | (reg_(CFGR) & kSwitchStatus);
        return update();
      case PLLCFGR: {
        constexpr uint32_t kOutputs = bit(16) | bit(24) | bit(28);  // may change at any time
        reg_(reg) = (reg_(reg) & ~kOutputs) | (value & kOutputs);
        write_pll_setting(reg, value, is_on(Pll));
        return update();
      }
      case CIER:
        reg_(CIER) = value;
        return update_interrupt();
      case CIFR: case CRRCR: return;
      case CICR:
        reg_(CIFR) &= ~value;
        return update_interrupt();
      case BDCR: return write_backup_domain(value);
      case CSR:
        if ((value & kRemoveFlags) != 0) reg_(CSR) &= ~kResetFlags;
        reg_(CSR) = (reg_(CSR) & kResetFlags) | (value & kLsiOn);
        return follow_lsi();
      default: reg_(reg) = value;
    }
  }

  void write_control(uint32_t value) {
    static constexpr uint32_t kNeeded[] = {kHsiOn, kHseOn, kPllOn, 0, 0};
    const uint32_t needed = kNeeded[std::min(bits(reg_(CFGR), 3, 3), 4u)];
    if ((needed & ~value) != 0) warn_once(CR | 2, "switches off the clock the system runs on: ignored");
    value |= needed;
    reg_(CR) = value & ~kReadyFlags;
    switch_on(Hsi, (value & kHsiOn) != 0);
    switch_hse((value & kHseOn) != 0);
    if (has(CRRCR)) switch_on(Hsi48, (value & kHsi48On) != 0);
    if ((value & kPllOn) != 0 && !is_on(Pll)) check_pll();
    switch_on(Pll, (value & kPllOn) != 0);
    update();  // HSIDIV
  }

  void write_backup_domain(uint32_t value) {
    if (!may_write_backup_domain(BDCR)) return;
    if ((value & kBackupReset) != 0) {
      reg_(BDCR) = kBackupReset;
      switch_on(Lse, false);
      follow_lsi();
      reset_backup_domain();
      return update();
    }
    const uint32_t selected = bits(reg_(BDCR), 8, 2);
    if (selected != 0 && bits(value, 8, 2) != selected) {
      warn_once(BDCR | 3, "RTCSEL changes without a backup domain reset: ignored");
      value = (value & ~0x300u) | selected << 8;
    }
    reg_(BDCR) = value & ~kLseReady;
    switch_lse((value & kLseOn) != 0);
    follow_lsi();
    update();
  }

  void became_ready(Source source) override {
    static constexpr std::pair<Source, unsigned> kFlags[] = {{Lsi, 0}, {Lse, 1}, {Hsi48, 2}, {Hsi, 3}, {Hse, 4}, {Pll, 5}};
    const unsigned flag = std::ranges::find(kFlags, source, &std::pair<Source, unsigned>::first)->second;
    if ((reg_(CIER) & bit(flag)) != 0) reg_(CIFR) |= bit(flag);
    update_interrupt();
  }

  void update_interrupt() { set_irq(0, (reg_(CIFR) & reg_(CIER)) != 0); }

  // ── The clock tree ──────────────────────────────────────────────────

  uint64_t hsi_hz() const override { return kHsiHz; }
  uint64_t other_rate(const Model& part) const override { return part.name() == "rng" ? pll48() : RccBase::other_rate(part); }

  // The RTC keeps the LSI on by itself, through resets too: LSIRDY "can be set even if
  // LSION = 0 if the LSI is requested by [...] the RTC".
  bool wants_lsi() const override {
    const bool is_rtc_clock = (reg_(BDCR) & kRtcOn) != 0 && bits(reg_(BDCR), 8, 2) == 2;
    return (reg_(CSR) & kLsiOn) != 0 || is_rtc_clock;
  }

  uint64_t vco() const {
    const uint32_t config = reg_(PLLCFGR);
    const uint64_t sources[] = {0, 0, kHsiHz, hse_hz_};
    return sources[bits(config, 0, 2)] / (bits(config, 4, 3) + 1) * bits(config, 8, 7);
  }

  void check_pll() {
    if (vco() < 64'000'000 || vco() > 344'000'000) {
      warn_once(PLLCFGR | 3, std::format("the PLL's VCO is at {} Hz, outside 64 to 344 MHz (PLLM, PLLN)", vco()));
    }
    if (!ready(bits(reg_(PLLCFGR), 0, 2) == 3 ? Hse : Hsi)) warn_once(CR | 1, "the PLL is switched on before its source is ready");
  }

  void follow_switch() override {
    const uint32_t wanted = bits(reg_(CFGR), 0, 3);
    static constexpr Source kSources[] = {Hsi, Hse, Pll, Lsi, Lse};
    if (wanted < std::size(kSources) && ready(kSources[wanted])) reg_(CFGR) = (reg_(CFGR) & ~kSwitchStatus) | wanted << 3;
  }

  void select_wakeup_clock() override {
    reg_(CFGR) &= ~0x3Fu;
    reg_(CR) = (reg_(CR) & ~(kHseOn | kPllOn | kHsi48On)) | kHsiOn;
    wake_on(Hsi);
  }

  Rates compute() const override {
    Rates r;
    const uint32_t config = reg_(CFGR), pll = reg_(PLLCFGR);
    const uint64_t vco = ready(Pll) ? this->vco() : 0;
    const auto when = [pll, vco](unsigned enable, uint32_t divisor) { return bits(pll, enable, 1) != 0 ? vco / divisor : 0; };
    r.pll_p = when(16, bits(pll, 17, 5) + 1);
    r.pll_q = when(24, bits(pll, 25, 3) + 1);
    const uint64_t pll_r = when(28, bits(pll, 29, 3) + 1);
    const uint64_t sources[] = {kHsiHz >> bits(reg_(CR), 11, 3), hse_hz_, pll_r, lsi_hz_, lse_hz_};
    r.sysclk = sources[std::min(bits(config, 3, 3), 4u)];
    r.hclk = r.sysclk / ahb_divisor(bits(config, 8, 4));
    const unsigned divide = apb_divisor(bits(config, 12, 3));
    r.pclk1 = r.pclk2 = r.hclk / divide;
    r.timer1 = r.timer2 = divide == 1 ? r.pclk1 : 2 * r.pclk1;
    // The RNG's; the USB's has its own field.
    const uint64_t hsi = running(Hsi, kHsiHz);
    const uint64_t rng[] = {0, hsi, r.sysclk, r.pll_q};
    r.clk48 = rng[bits(reg_(CCIPR), 26, 2)] >> bits(reg_(CCIPR), 28, 2);
    if ((reg_(BDCR) & kRtcOn) != 0) {
      const uint64_t clocks[] = {0, running_lse(), running_lsi(), hse_rtc()};
      r.rtc = clocks[bits(reg_(BDCR), 8, 2)];
    }
    return r;
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_rcc_g0(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<RccG0>(chip, spec); }

}  // namespace costar::target::stm32
