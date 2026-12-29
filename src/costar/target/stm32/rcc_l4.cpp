// Reset and clock control of the L4, G4 and WB (RM0351 ch. 6, RM0394, RM0440 ch. 7,
// RM0434 ch. 8), whose registers are at the same places.
//
// The MSI is as exact as `msi_ppm` says.  With MSIPLLEN the LSE disciplines it: then it
// has the datasheet's multiples of 32768 Hz (3.998 MHz instead of 4).
//
// Board parameters, besides those of rcc_base.hpp:
//   family     "l4", "g4" or "wb"
//   pllsai     how many PLLSAI there are (L4: 2, WB: 1)
//   hsi48      whether there is an HSI48 (not on the L47x)
//   ccipr2     whether an L4 has CCIPR2, which chooses I2C4's clock (L45x, L46x, L49x, L4Ax)
//   pdiv       whether PLLPDIV is there (G4, L43x)
//   msi_ppm    how much too fast the MSI is (0)
#include <algorithm>
#include <format>

#include "costar/target/stm32/rcc_base.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR = 0x00, ICSCR = 0x04, CFGR = 0x08, PLLCFGR = 0x0C, PLLSAI1CFGR = 0x10, PLLSAI2CFGR = 0x14, CIER = 0x18, CIFR = 0x1C,
  CICR = 0x20, AHB1RSTR = 0x28, AHB2RSTR = 0x2C, AHB3RSTR = 0x30, APB1RSTR1 = 0x38, APB1RSTR2 = 0x3C, APB2RSTR = 0x40,
  AHB1ENR = 0x48, AHB2ENR = 0x4C, AHB3ENR = 0x50, APB1ENR1 = 0x58, APB1ENR2 = 0x5C, APB2ENR = 0x60, AHB1SMENR = 0x68,
  AHB2SMENR = 0x6C, AHB3SMENR = 0x70, APB1SMENR1 = 0x78, APB1SMENR2 = 0x7C, APB2SMENR = 0x80, CCIPR = 0x88, BDCR = 0x90,
  CSR = 0x94, CRRCR = 0x98, CCIPR2 = 0x9C, HSECR = 0x9C, EXTCFGR = 0x108,
};
constexpr uint64_t kHsiHz = 16'000'000;

// CR
constexpr uint32_t kMsiOn = bit(0), kMsiPll = bit(2), kMsiRangeHere = bit(3), kHsiOn = bit(8), kHseOn = bit(16), kPllOn = bit(24),
                   kPllSai1On = bit(26), kPllSai2On = bit(28);
constexpr uint32_t kReadyFlags = bit(1) | bit(10) | bit(12) | bit(17) | bit(25) | bit(27) | bit(29);
// CFGR
constexpr uint32_t kWakeOnHsi = bit(15);
constexpr uint32_t kSwitchStatus = 0xC;
// CSR
constexpr uint32_t kLsiOn = bit(0), kLsi2On = bit(2), kRemoveFlags = bit(23), kResetFlags = 0xFF00'0000, kPinReset = bit(26),
                   kPowerOnReset = bit(27);
constexpr uint32_t kWakeupRange = 0xF00, kWakeupRange4Mhz = 0x600;  // MSISRANGE, of the L4
// BDCR
constexpr uint32_t kLseOn = bit(0), kLseReady = bit(1), kRtcOn = bit(15), kBackupReset = bit(16);

struct MsiRange {
  uint64_t hz, disciplined_hz;
};
constexpr MsiRange kMsiRanges[] = {
    {100'000, 98'304},       {200'000, 196'608},      {400'000, 393'216},      {800'000, 786'432},
    {1'000'000, 1'015'808},  {2'000'000, 1'998'848},  {4'000'000, 3'997'696},  {8'000'000, 7'995'392},
    {16'000'000, 15'990'784}, {24'000'000, 23'986'176}, {32'000'000, 32'014'336}, {48'000'000, 48'005'120},
};

class RccL4 final : public RccBase {
 public:
  RccL4(Chip& chip, const PeripheralSpec& spec)
      : RccBase(chip, spec, table(spec), family(spec)),
        family_(family_of(spec)),
        has_pll_p_divider_(flag_param(spec, "pdiv", false)),
        msi_ppm_(int_param(spec, "msi_ppm", 0)) {}

  uint64_t running_msi() const override { return family_ == "g4" ? 0 : running(Msi, msi_hz()); }

 private:
  static std::string family_of(const PeripheralSpec& spec) {
    const std::string family = text_param(spec, "family", "l4");
    if (family != "l4" && family != "g4" && family != "wb") throw std::invalid_argument(spec.name + ": family must be l4, g4 or wb");
    return family;
  }

  static bool has_second_choices(const PeripheralSpec& spec) {
    const std::string family = family_of(spec);
    return family == "g4" || (family == "l4" && flag_param(spec, "ccipr2", false));
  }

  static Registers table(const PeripheralSpec& spec) {
    const std::string family = family_of(spec);
    const uint32_t pll_reset = family == "wb" ? 0x2204'0100 : 0x1000;
    Registers all = {
        {CR, "CR", family == "g4" ? 0x0500u : family == "wb" ? 0x0061u : 0x0063u}, {ICSCR, "ICSCR", 0x1000'0000},
        {CFGR, "CFGR", family == "g4" ? 5u : family == "wb" ? 0x7'0000u : 0u}, {PLLCFGR, "PLLCFGR", pll_reset},
        {CIER, "CIER"}, {CIFR, "CIFR"}, {CICR, "CICR"},
        {AHB1RSTR, "AHB1RSTR"}, {AHB2RSTR, "AHB2RSTR"}, {AHB3RSTR, "AHB3RSTR"},
        {APB1RSTR1, "APB1RSTR1"}, {APB1RSTR2, "APB1RSTR2"}, {APB2RSTR, "APB2RSTR"},
        {AHB1ENR, "AHB1ENR", 0x100}, {AHB2ENR, "AHB2ENR"}, {AHB3ENR, "AHB3ENR"},
        {APB1ENR1, "APB1ENR1"}, {APB1ENR2, "APB1ENR2"}, {APB2ENR, "APB2ENR"},
        // Which clocks go on in sleep mode: here all that are on.
        {AHB1SMENR, "AHB1SMENR"}, {AHB2SMENR, "AHB2SMENR"}, {AHB3SMENR, "AHB3SMENR"},
        {APB1SMENR1, "APB1SMENR1"}, {APB1SMENR2, "APB1SMENR2"}, {APB2SMENR, "APB2SMENR"},
        {CCIPR, "CCIPR"}, {BDCR, "BDCR"}, {CSR, "CSR", kPinReset | kPowerOnReset | (family == "l4" ? kWakeupRange4Mhz : 0)},
    };
    const int64_t pllsai = int_param(spec, "pllsai", 0);
    if (pllsai > 0) all.push_back({PLLSAI1CFGR, "PLLSAI1CFGR", pll_reset});
    if (pllsai > 1) all.push_back({PLLSAI2CFGR, "PLLSAI2CFGR", pll_reset});
    if (flag_param(spec, "hsi48", false)) all.push_back({CRRCR, "CRRCR"});
    if (has_second_choices(spec)) all.push_back({CCIPR2, "CCIPR2"});
    if (family == "wb") {
      all.push_back({HSECR, "HSECR", 0x30});
      all.push_back({EXTCFGR, "EXTCFGR", 0x3'0000});
    }
    return all;
  }

  static Family family(const PeripheralSpec& spec) {
    const std::string family = family_of(spec);
    Family all;
    all.buses = {{Gate::Bus::Ahb1, AHB1ENR, AHB1RSTR},   {Gate::Bus::Ahb2, AHB2ENR, AHB2RSTR},
                 {Gate::Bus::Ahb3, AHB3ENR, AHB3RSTR},   {Gate::Bus::Apb1, APB1ENR1, APB1RSTR1},
                 {Gate::Bus::Apb1High, APB1ENR2, APB1RSTR2}, {Gate::Bus::Apb2, APB2ENR, APB2RSTR}};
    const auto choose = [&](std::string part, unsigned low, std::array<Clock, 4> clocks, uint32_t reg = CCIPR) {
      all.choices.push_back({std::move(part), reg, low, 2, clocks});
    };
    constexpr std::array<Clock, 4> kUart = {Clock::Bus, Clock::Sysclk, Clock::Hsi, Clock::Lse};
    constexpr std::array<Clock, 4> kI2c = {Clock::Bus, Clock::Sysclk, Clock::Hsi, Clock::None};
    constexpr std::array<Clock, 4> kLptim = {Clock::Bus, Clock::Lsi, Clock::Hsi, Clock::Lse};
    choose("usart1", 0, kUart);
    choose("usart2", 2, kUart);
    choose("usart3", 4, kUart);
    choose("uart4", 6, kUart);
    choose("uart5", 8, kUart);
    choose("lpuart1", 10, kUart);
    choose("i2c1", 12, kI2c);
    choose("i2c2", 14, kI2c);
    choose("i2c3", 16, kI2c);
    choose("lptim1", 18, kLptim);
    if (has_second_choices(spec)) choose("i2c4", 0, kI2c, CCIPR2);
    if (family == "g4") {
      choose("quadspi", 20, {Clock::Sysclk, Clock::Hsi, Clock::PllQ, Clock::None}, CCIPR2);
      for (const char* fdcan : {"fdcan1", "fdcan2", "fdcan3"}) choose(fdcan, 24, {Clock::Hse, Clock::PllQ, Clock::Bus, Clock::None});
      for (const char* adc : {"adc1", "adc2"}) choose(adc, 28, {Clock::None, Clock::PllP, Clock::Sysclk, Clock::None});
      for (const char* adc : {"adc3", "adc4", "adc5"}) choose(adc, 30, {Clock::None, Clock::PllP, Clock::Sysclk, Clock::None});
    } else {
      choose("lptim2", 20, kLptim);
      const Clock third = family == "wb" ? Clock::PllP : Clock::Sai2R;
      for (const char* adc : {"adc1", "adc2", "adc3"}) choose(adc, 28, {Clock::None, Clock::Sai1R, third, Clock::Sysclk});
      if (family == "wb") choose("rng", 30, {Clock::Clk48, Clock::Lsi, Clock::Lse, Clock::None});
      all.on_bus = {"quadspi"};
    }
    // Typical values of the datasheets.
    all.startup = {microseconds(1), milliseconds(2), microseconds(30), microseconds(30), microseconds(30),
                   microseconds(130), 0, microseconds(3), microseconds(3), 0};
    all.lsi_hz = 32'000;
    all.max_hclk_mhz = family == "g4" ? 170 : family == "wb" ? 64 : 80;
    all.mhz_per_wait_state = family == "g4" ? 34 : family == "wb" ? 18 : 16;
    all.first = family == "g4" ? Hsi : Msi;
    all.modes = family == "g4" ? mode_tables::kG4 : mode_tables::kL4Wb;
    return all;
  }

  bool in_backup_domain(uint32_t reg) const override { return reg == BDCR || reg == CSR; }

  void on_reset() override {
    if (!power_on()) {
      // Standby leaves the WB's register as it is, and in the L4's the MSI's range for waking up.
      uint32_t settings = family_ == "l4" ? kWakeupRange4Mhz : 0;
      if (leaves_standby() && family_ == "l4") settings = reg_(CSR) & kWakeupRange;
      if (leaves_standby() && family_ == "wb") settings = reg_(CSR) & ~kResetFlags;
      reg_(CSR) = status_after_reset(reg_(CSR), kResetFlags) | settings;
    }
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
        return (reg_(CR) & ~kReadyFlags) | ready_flag(Msi, 1) | ready_flag(Hsi, 10) | ready_flag(Hse, 17) | ready_flag(Pll, 25) |
               ready_flag(PllSai1, 27) | ready_flag(PllSai2, 29) | (family_ == "wb" ? ready_flag(Hsi, 12) : 0);
      case CFGR: return reg_(CFGR) | (family_ == "wb" ? 0x7'0000 : 0);  // the prescalers are applied at once
      case EXTCFGR: return reg_(EXTCFGR) | 0x3'0000;
      case CICR: return 0;
      case BDCR: return (reg_(BDCR) & ~kLseReady) | ready_flag(Lse, 1);
      case CSR: {
        // The WB's second oscillator, and the first unless only the second was asked for.
        const uint32_t second = reg_(CSR) & kLsi2On;
        const uint32_t first = second == 0 ? kLsiOn : reg_(CSR) & kLsiOn;
        return (reg_(CSR) & ~(bit(1) | bit(3))) | (ready(Lsi) ? (first | second) << 1 : 0);
      }
      case CRRCR: return (reg_(CRRCR) & ~2u) | ready_flag(Hsi48, 1);
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (write_common_register(reg, value)) return;
    switch (reg) {
      case CR: return write_control(value);
      case CFGR:
        reg_(CFGR) = (value & ~kSwitchStatus) | (reg_(CFGR) & kSwitchStatus);
        return update();
      case PLLCFGR: return write_pll(reg, value, Pll);
      case PLLSAI1CFGR: return write_pll(reg, value, PllSai1);
      case PLLSAI2CFGR: return write_pll(reg, value, PllSai2);
      case ICSCR:
        reg_(ICSCR) = value;
        if (bits(value, 8, family_ == "g4" ? 0 : 8) != 0 && msi_ppm_ == 0) warn_once(ICSCR | 1, "MSITRIM has no effect: the MSI is exact");
        return;
      case CIER:
        reg_(CIER) = value;
        return update_interrupt();
      case CIFR: return;
      case CICR:
        reg_(CIFR) &= ~value;
        return update_interrupt();
      case BDCR: return write_backup_domain(value);
      case CSR: {
        if ((value & kRemoveFlags) != 0) reg_(CSR) &= ~kResetFlags;
        const uint32_t control = kLsiOn | 0xF00 | (family_ == "wb" ? kLsi2On | 0xC000 : 0);
        reg_(CSR) = (reg_(CSR) & kResetFlags) | (value & control);
        return follow_lsi();
      }
      case CRRCR:
        reg_(CRRCR) = value;
        return switch_on(Hsi48, (value & 1) != 0);
      default: reg_(reg) = value;
    }
  }

  void write_pll(uint32_t reg, uint32_t value, Source pll) {
    // The outputs' enable bits may change at any time.
    const uint32_t outputs = family_ == "wb" ? bit(16) | bit(24) | bit(28) : bit(16) | bit(20) | bit(24);
    reg_(reg) = (reg_(reg) & ~outputs) | (value & outputs);
    write_pll_setting(reg, value, is_on(pll));
    update();
  }

  void write_control(uint32_t value) {
    const auto needed = [this] {
      switch (system_source()) {
        case Msi: return kMsiOn;
        case Hsi: return kHsiOn;
        case Hse: return kHseOn;
        default: return kPllOn;
      }
    }();
    if ((needed & ~value) != 0) warn_once(CR | 2, "switches off the clock the system runs on: ignored");
    value |= needed;
    reg_(CR) = value & ~kReadyFlags;
    if (family_ != "g4") switch_on(Msi, (value & kMsiOn) != 0);
    switch_on(Hsi, (value & kHsiOn) != 0);
    switch_hse((value & kHseOn) != 0);
    const bool starts = ((value & kPllOn) != 0 && !is_on(Pll));
    if (starts) check_pll();
    switch_on(Pll, (value & kPllOn) != 0);
    if (has(PLLSAI1CFGR)) switch_on(PllSai1, (value & kPllSai1On) != 0);
    if (has(PLLSAI2CFGR)) switch_on(PllSai2, (value & kPllSai2On) != 0);
    update();  // the MSI's range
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
    static constexpr std::pair<Source, unsigned> kFlags[] = {{Lsi, 0}, {Lse, 1}, {Msi, 2}, {Hsi, 3}, {Hse, 4},
                                                              {Pll, 5}, {PllSai1, 6}, {PllSai2, 7}, {Hsi48, 10}};
    const unsigned flag = std::ranges::find(kFlags, source, &std::pair<Source, unsigned>::first)->second;
    if ((reg_(CIER) & bit(flag)) != 0) reg_(CIFR) |= bit(flag);
    update_interrupt();
  }

  void update_interrupt() { set_irq(0, (reg_(CIFR) & reg_(CIER)) != 0); }

  // ── The clock tree ──────────────────────────────────────────────────

  uint64_t hsi_hz() const override { return kHsiHz; }

  // The RTC keeps the LSI on by itself, through resets too: LSIRDY "can be set even if
  // LSION = 0 if the LSI is requested by [...] the RTC".
  bool wants_lsi() const override {
    const bool is_rtc_clock = (reg_(BDCR) & kRtcOn) != 0 && bits(reg_(BDCR), 8, 2) == 2;
    return (reg_(CSR) & (kLsiOn | kLsi2On)) != 0 || is_rtc_clock;
  }

  uint64_t msi_hz() const {
    const uint32_t control = reg_(CR);
    const bool here = (control & kMsiRangeHere) != 0 || family_ == "wb";
    const uint32_t range = here ? bits(control, 4, 4) : bits(reg_(CSR), 8, 4);
    if (range >= std::size(kMsiRanges)) return 0;
    const bool disciplined = (control & kMsiPll) != 0 && ready(Lse);
    if (disciplined) return kMsiRanges[range].disciplined_hz;
    const uint64_t hz = kMsiRanges[range].hz;
    return hz + static_cast<uint64_t>(static_cast<int64_t>(hz) * msi_ppm_ / 1'000'000);
  }

  Source system_source() const {
    static constexpr Source kSources[] = {Msi, Hsi, Hse, Pll};
    return kSources[bits(reg_(CFGR), 2, 2)];
  }

  uint64_t pll_input() const {
    const uint32_t config = reg_(PLLCFGR);
    const uint64_t sources[] = {0, family_ == "g4" ? 0 : msi_hz(), kHsiHz, hse_hz_};
    return sources[bits(config, 0, 2)] / (bits(config, 4, family_ == "g4" ? 4 : 3) + 1);
  }

  void check_pll() {
    const uint64_t input = pll_input();
    const uint64_t vco = input * bits(reg_(PLLCFGR), 8, 7);
    if (input < 2'000'000 || input > 16'100'000) {
      warn_once(PLLCFGR | 1, std::format("the PLL's input is {} Hz: it must be 2 to 16 MHz (PLLM)", input));
    }
    const uint64_t least = family_ == "l4" ? 64'000'000 : 96'000'000;
    if (vco < least || vco > 344'100'000) {
      warn_once(PLLCFGR | 3, std::format("the PLL's VCO is at {} Hz, outside {} to 344 MHz (PLLN)", vco, least / 1'000'000));
    }
    static constexpr Source kSources[] = {Msi, Msi, Hsi, Hse};
    if (!ready(kSources[bits(reg_(PLLCFGR), 0, 2)])) warn_once(CR | 1, "the PLL is switched on before its source is ready");
  }

  struct Outputs {
    uint64_t p = 0, q = 0, r = 0;
  };
  // Of a PLL that is on, its outputs that are.
  Outputs outputs(Source pll, uint32_t reg) const {
    if (!ready(pll) || !has(reg)) return {};
    const uint32_t config = reg_(reg);
    const uint64_t vco = pll_input() * bits(config, 8, 7);
    const auto when = [config, vco](unsigned enable, uint32_t divisor) { return bits(config, enable, 1) != 0 ? vco / divisor : 0; };
    if (family_ == "wb") return {when(16, bits(config, 17, 5) + 1), when(24, bits(config, 25, 3) + 1), when(28, bits(config, 29, 3) + 1)};
    const uint32_t p = has_pll_p_divider_ ? bits(config, 27, 5) : 0;
    return {when(16, p != 0 ? p : bits(config, 17, 1) != 0 ? 17 : 7), when(20, 2 * (bits(config, 21, 2) + 1)),
            when(24, 2 * (bits(config, 25, 2) + 1))};
  }

  void follow_switch() override {
    const uint32_t wanted = bits(reg_(CFGR), 0, 2);
    static constexpr Source kSources[] = {Msi, Hsi, Hse, Pll};
    if (ready(kSources[wanted])) reg_(CFGR) = (reg_(CFGR) & ~kSwitchStatus) | wanted << 2;
  }

  void select_wakeup_clock() override {
    const bool hsi = family_ == "g4" || (reg_(CFGR) & kWakeOnHsi) != 0;
    reg_(CFGR) = (reg_(CFGR) & ~0xFu) | (hsi ? 5 : 0);
    reg_(CR) = (reg_(CR) & ~(kMsiOn | kHsiOn | kHseOn | kPllOn | kPllSai1On | kPllSai2On)) | (hsi ? kHsiOn : kMsiOn);
    if (has(CRRCR)) reg_(CRRCR) &= ~1u;
    wake_on(hsi ? Hsi : Msi);
  }

  unsigned hclk_divisor(uint32_t field) const {
    if (family_ == "wb") {
      static constexpr unsigned kMore[] = {1, 3, 5, 1, 1, 6, 10, 32};
      if (field < 8) return kMore[field];
    }
    return ahb_divisor(field);
  }

  Rates compute() const override {
    Rates r;
    const uint32_t config = reg_(CFGR);
    const Outputs main = outputs(Pll, PLLCFGR), sai1 = outputs(PllSai1, PLLSAI1CFGR), sai2 = outputs(PllSai2, PLLSAI2CFGR);
    const uint64_t sources[] = {msi_hz(), kHsiHz, hse_hz_, main.r};
    r.sysclk = sources[bits(config, 2, 2)];
    r.hclk = r.sysclk / hclk_divisor(bits(config, 4, 4));
    const unsigned divide1 = apb_divisor(bits(config, 8, 3)), divide2 = apb_divisor(bits(config, 11, 3));
    r.pclk1 = r.hclk / divide1;
    r.pclk2 = r.hclk / divide2;
    r.timer1 = divide1 == 1 ? r.pclk1 : 2 * r.pclk1;
    r.timer2 = divide2 == 1 ? r.pclk2 : 2 * r.pclk2;
    r.pll_p = main.p;
    r.pll_q = main.q;
    r.sai1_q = sai1.q;
    r.sai1_r = sai1.r;
    r.sai2_r = sai2.r;
    const uint64_t clocks48[] = {running(Hsi48, 48'000'000), sai1.q, main.q, running(Msi, msi_hz())};
    r.clk48 = clocks48[bits(reg_(CCIPR), 26, 2)];
    if ((reg_(BDCR) & kRtcOn) != 0) {
      const uint64_t clocks[] = {0, running_lse(), running_lsi(), hse_rtc()};
      r.rtc = clocks[bits(reg_(BDCR), 8, 2)];
    }
    return r;
  }

  uint64_t other_rate(const Model& part) const override {
    return part.name() == "sdmmc1" || part.name() == "rng" ? pll48() : RccBase::other_rate(part);
  }

  const std::string family_;
  const bool has_pll_p_divider_;
  const int64_t msi_ppm_;
};

}  // namespace

std::unique_ptr<Peripheral> make_rcc_l4(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<RccL4>(chip, spec); }

}  // namespace costar::target::stm32
