// Reset and clock control of the F0, F1 and F3 (RM0091 ch. 6, RM0008 ch. 7, RM0316
// ch. 9), whose registers are at the same places.
//
// Board parameters, besides those of rcc_base.hpp:
//   family     "f0", "f1" or "f3"
//   predivider PLLSRC also has the HSI through PREDIV (F04x, F07x, F09x, F303xE): two
//              bits instead of one
#include <algorithm>
#include <format>
#include <string_view>

#include "costar/target/stm32/rcc_base.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR = 0x00, CFGR = 0x04, CIR = 0x08, APB2RSTR = 0x0C, APB1RSTR = 0x10, AHBENR = 0x14, APB2ENR = 0x18, APB1ENR = 0x1C,
  BDCR = 0x20, CSR = 0x24, AHBRSTR = 0x28, CFGR2 = 0x2C, CFGR3 = 0x30, CR2 = 0x34,
};
constexpr uint64_t kHsiHz = 8'000'000;

// CR
constexpr uint32_t kHsiOn = bit(0), kHseOn = bit(16), kPllOn = bit(24);
constexpr uint32_t kHsiTrim = 0x1Fu << 3, kHseBypass = bit(18), kCssOn = bit(19);
constexpr uint32_t kReadyFlags = bit(1) | bit(17) | bit(25);
// CSR
constexpr uint32_t kLsiOn = bit(0), kLsiReady = bit(1), kRemoveFlags = bit(24), kPinReset = bit(26), kPowerOnReset = bit(27),
                   kResetFlags = 0xFF80'0000 & ~kRemoveFlags;
// BDCR
constexpr uint32_t kLseOn = bit(0), kLseReady = bit(1), kRtcOn = bit(15), kBackupReset = bit(16);
// CR2, of the F0
constexpr uint32_t kHsi14On = bit(0), kHsi48On = bit(16);

class RccF1 final : public RccBase {
 public:
  RccF1(Chip& chip, const PeripheralSpec& spec)
      : RccBase(chip, spec, table(spec), family(spec)), family_(family_of(spec)), predivider_(flag_param(spec, "predivider", false)) {}

  uint64_t hse_rtc() const override { return running(Hse, hse_hz_) / (family_ == "f1" ? 128 : 32); }

 private:
  static std::string family_of(const PeripheralSpec& spec) {
    const std::string family = text_param(spec, "family", "f1");
    if (family != "f0" && family != "f1" && family != "f3") throw std::invalid_argument(spec.name + ": family must be f0, f1 or f3");
    return family;
  }

  static Registers table(const PeripheralSpec& spec) {
    const std::string family = family_of(spec);
    Registers all = {{CR, "CR", 0x83}, {CFGR, "CFGR"}, {CIR, "CIR"}, {APB2RSTR, "APB2RSTR"}, {APB1RSTR, "APB1RSTR"},
                     {AHBENR, "AHBENR", 0x14}, {APB2ENR, "APB2ENR"}, {APB1ENR, "APB1ENR"}, {BDCR, "BDCR"},
                     {CSR, "CSR", 0x0C00'0000}};
    if (family != "f1") {
      all.push_back({AHBRSTR, "AHBRSTR"});
      all.push_back({CFGR2, "CFGR2"});
      all.push_back({CFGR3, "CFGR3"});
    }
    if (family == "f0") all.push_back({CR2, "CR2", 0x80});
    return all;
  }

  static Family family(const PeripheralSpec& spec) {
    const std::string family = family_of(spec);
    Family all;
    all.buses = {{Gate::Bus::Ahb1, AHBENR, family == "f1" ? ~0u : uint32_t{AHBRSTR}},
                 {Gate::Bus::Apb1, APB1ENR, APB1RSTR},
                 {Gate::Bus::Apb2, APB2ENR, APB2RSTR}};
    if (family != "f1") {
      const auto usart = [&](const char* part, unsigned low) {
        all.choices.push_back({part, CFGR3, low, 2, {Clock::Bus, Clock::Sysclk, Clock::Lse, Clock::Hsi}});
      };
      usart("usart1", 0);
      usart("usart2", 16);
      usart("usart3", 18);
      usart("uart4", 20);
      usart("uart5", 22);
      if (family == "f0") {  // the others of an F0 have no choice
        std::erase_if(all.choices, [](const Choice& c) { return c.part.starts_with("uart"); });
        all.on_bus = {"usart4", "usart5", "usart6", "usart7", "usart8", "i2c2"};
      }
      const auto i2c = [&](const char* part, unsigned low) {
        all.choices.push_back({part, CFGR3, low, 1, {Clock::Hsi, Clock::Sysclk, Clock::None, Clock::None}});
      };
      i2c("i2c1", 4);
      if (family == "f3") {
        i2c("i2c2", 5);
        i2c("i2c3", 6);
      }
    }
    // Typical values of the datasheets.
    all.startup = {microseconds(2), milliseconds(2), microseconds(200), 0, 0, microseconds(85), 0, 0, microseconds(6), microseconds(2)};
    all.lsi_hz = 40'000;
    all.max_hclk_mhz = family == "f0" ? 48 : 72;
    all.mhz_per_wait_state = 24;
    all.first = Hsi;
    all.modes = family == "f1" ? mode_tables::kF1 : mode_tables::kF0F3L0;
    return all;
  }

  bool in_backup_domain(uint32_t reg) const override { return reg == BDCR || reg == CSR; }

  void on_reset() override {
    reg_(CSR) = power_on() ? kPinReset | kPowerOnReset : status_after_reset(reg_(CSR), kResetFlags);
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
      case CR: return (reg_(CR) & ~kReadyFlags) | ready_flag(Hsi, 1) | ready_flag(Hse, 17) | ready_flag(Pll, 25);
      case CR2: return (reg_(CR2) & ~(bit(1) | bit(17))) | ready_flag(Hsi14, 1) | ready_flag(Hsi48, 17);
      case BDCR: return (reg_(BDCR) & ~kLseReady) | ready_flag(Lse, 1);
      case CSR: return (reg_(CSR) & ~kLsiReady) | ready_flag(Lsi, 1);
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CFGR3) return write_choices(value);
    if (write_common_register(reg, value)) return;
    switch (reg) {
      case CR: return write_control(value);
      case CFGR: {
        // The PLL's source and factor stand still while it is on.
        const uint32_t pll = 0x3F'8000u & ~(family_ == "f1" ? 0xC000u : 0u);
        if (is_on(Pll) && ((value ^ reg_(CFGR)) & pll) != 0) {
          warn_once(CFGR | 2, "CFGR's PLL settings are written while the PLL is on: ignored");
          value = (value & ~pll) | (reg_(CFGR) & pll);
        }
        reg_(CFGR) = (value & ~0xCu) | (reg_(CFGR) & 0xC);
        return update();
      }
      case CFGR2:
        if (is_on(Pll) && ((value ^ reg_(CFGR2)) & 0xF) != 0) {
          warn_once(CFGR2 | 2, "CFGR2.PREDIV is written while the PLL is on: ignored");
          value = (value & ~0xFu) | (reg_(CFGR2) & 0xF);
        }
        reg_(CFGR2) = value;
        return update();
      case CR2:
        reg_(CR2) = value;
        switch_on(Hsi14, (value & kHsi14On) != 0);
        return switch_on(Hsi48, (value & kHsi48On) != 0);
      case CIR: {
        const uint32_t cleared = bits(value, 16, 8);
        reg_(CIR) = (value & 0x7F00) | (reg_(CIR) & 0xFF & ~cleared);
        return update_interrupt();
      }
      case BDCR: return write_backup_domain(value);
      case CSR:
        if ((value & kRemoveFlags) != 0) reg_(CSR) &= ~kResetFlags;
        reg_(CSR) = (reg_(CSR) & kResetFlags) | (value & kLsiOn);
        return follow_lsi();
      default: reg_(reg) = value;
    }
  }

  void write_choices(uint32_t value) {
    if (family_ == "f3" && (value & 0x0300'AF00) != 0) return unsupported("timers on the PLL's clock (CFGR3.TIMxSW)");
    if (!write_common_register(CFGR3, value)) reg_(CFGR3) = value;
  }

  void write_control(uint32_t value) {
    // Hardware keeps the clock the system runs on.
    const uint32_t source = bits(reg_(CFGR), 2, 2);
    const uint32_t needed = source == 0 ? kHsiOn : source == 1 ? kHseOn : source == 2 ? kPllOn | (pll_from() == Hse ? kHseOn : pll_from() == Hsi ? kHsiOn : 0) : 0;
    if ((needed & ~value) != 0) warn_once(CR | 2, "switches off the clock the system runs on: ignored");
    value |= needed;
    constexpr uint32_t kWritable = kHsiOn | kHsiTrim | kHseOn | kHseBypass | kCssOn | kPllOn;
    reg_(CR) = (value & kWritable) | (reg_(CR) & 0xFF00);  // keep HSICAL, leave reserved bits clear
    switch_on(Hsi, (value & kHsiOn) != 0);
    switch_hse((value & kHseOn) != 0);
    if ((value & kPllOn) != 0 && !is_on(Pll) && !ready(pll_from())) warn_once(CR | 1, "the PLL is switched on before its source is ready");
    switch_on(Pll, (value & kPllOn) != 0);
  }

  void write_backup_domain(uint32_t value) {
    if (!may_write_backup_domain(BDCR)) return;
    if ((value & kBackupReset) != 0) {
      reg_(BDCR) = kBackupReset;
      switch_on(Lse, false);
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
    update();
  }

  void became_ready(Source source) override {
    static constexpr std::pair<Source, unsigned> kFlags[] = {{Lsi, 0}, {Lse, 1}, {Hsi, 2}, {Hse, 3}, {Pll, 4}, {Hsi14, 5}, {Hsi48, 6}};
    const unsigned flag = std::ranges::find(kFlags, source, &std::pair<Source, unsigned>::first)->second;
    if ((reg_(CIR) & bit(flag + 8)) != 0) reg_(CIR) |= bit(flag);
    update_interrupt();
  }

  void update_interrupt() { set_irq(0, (reg_(CIR) & 0x7F & reg_(CIR) >> 8) != 0); }

  // ── The clock tree ──────────────────────────────────────────────────

  uint64_t hsi_hz() const override { return kHsiHz; }
  bool wants_lsi() const override { return (reg_(CSR) & kLsiOn) != 0; }

  Source pll_from() const {
    if (family_ == "f1" || !predivider_) return bits(reg_(CFGR), 16, 1) != 0 ? Hse : Hsi;
    static constexpr Source kSources[] = {Hsi, Hsi, Hse, Hsi48};
    return kSources[bits(reg_(CFGR), 15, 2)];
  }

  uint64_t pll_hz() const {
    const uint32_t config = reg_(CFGR);
    uint64_t input = kHsiHz / 2;
    if (family_ == "f1") {
      if (pll_from() == Hse) input = bits(config, 17, 1) != 0 ? hse_hz_ / 2 : hse_hz_;
    } else if (predivider_ ? bits(config, 15, 2) != 0 : pll_from() == Hse) {
      const Source from = pll_from();
      input = (from == Hse ? hse_hz_ : from == Hsi48 ? 48'000'000 : kHsiHz) / (bits(reg_(CFGR2), 0, 4) + 1);
    }
    return input * std::min(bits(config, 18, 4) + 2, 16u);
  }

  void follow_switch() override {
    const uint32_t wanted = bits(reg_(CFGR), 0, 2);
    if (wanted == 3 && family_ != "f0") return;
    static constexpr Source kSystemSources[] = {Hsi, Hse, Pll, Hsi48};
    if (ready(kSystemSources[wanted])) reg_(CFGR) = (reg_(CFGR) & ~0xCu) | wanted << 2;
  }

  void select_wakeup_clock() override {
    reg_(CFGR) &= ~0xFu;
    reg_(CR) = (reg_(CR) & ~(kHseOn | kPllOn)) | kHsiOn;
    wake_on(Hsi);
    if (has(CR2)) {  // hardware takes HSI48ON away, and leaves HSI14ON
      reg_(CR2) &= ~kHsi48On;
      switch_on(Hsi14, (reg_(CR2) & kHsi14On) != 0);
    }
  }

  Rates compute() const override {
    Rates r;
    const uint32_t config = reg_(CFGR);
    const uint64_t sources[] = {kHsiHz, hse_hz_, pll_hz(), 48'000'000};
    r.sysclk = sources[bits(config, 2, 2)];
    r.hclk = r.sysclk / ahb_divisor(bits(config, 4, 4));
    const unsigned divide1 = apb_divisor(bits(config, 8, 3));
    const unsigned divide2 = family_ == "f0" ? divide1 : apb_divisor(bits(config, 11, 3));
    r.pclk1 = r.hclk / divide1;
    r.pclk2 = r.hclk / divide2;
    r.timer1 = divide1 == 1 ? r.pclk1 : 2 * r.pclk1;
    r.timer2 = divide2 == 1 ? r.pclk2 : 2 * r.pclk2;

    const uint64_t pll = ready(Pll) ? pll_hz() : 0;
    if (family_ == "f0") {
      r.clk48 = bits(reg_(CFGR3), 7, 1) != 0 ? pll : running(Hsi48, 48'000'000);
    } else {
      r.clk48 = bits(config, 22, 1) != 0 ? pll : pll * 2 / 3;
    }
    r.pll_p = pll;
    if ((reg_(BDCR) & kRtcOn) != 0) {
      const uint64_t clocks[] = {0, running_lse(), running_lsi(), hse_rtc()};
      r.rtc = clocks[bits(reg_(BDCR), 8, 2)];
    }
    return r;
  }

  // The ADCs' clocks.
  uint64_t other_rate(const Model& part) const override {
    static constexpr std::string_view kConverters[] = {"adc1", "adc2", "adc3", "adc4"};
    const auto converter = std::ranges::find(kConverters, part.name());
    if (converter == std::end(kConverters)) return RccBase::other_rate(part);
    if (!awake()) return 0;
    if (family_ == "f1") return rates().pclk2 / (2 * (bits(reg_(CFGR), 14, 2) + 1));
    // The ADC switches the HSI14 on by itself, unless HSI14DIS.
    if (family_ == "f0") return ready(Hsi14) || (reg_(CR2) & bit(2)) == 0 ? 14'000'000 : 0;
    const bool is_first_pair = converter - std::begin(kConverters) < 2;
    const uint32_t field = bits(reg_(CFGR2), is_first_pair ? 4 : 9, 5);  // ADC12PRES, ADC34PRES
    static constexpr unsigned kDivisors[] = {1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256};
    return field < 16 ? 0 : rates().pll_p / kDivisors[std::min(field - 16, 11u)];
  }

  const std::string family_;
  const bool predivider_;
};

}  // namespace

std::unique_ptr<Peripheral> make_rcc_f1(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<RccF1>(chip, spec); }

}  // namespace costar::target::stm32
