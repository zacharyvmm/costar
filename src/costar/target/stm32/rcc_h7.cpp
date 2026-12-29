// Reset and clock control of the H742, H743, H750 and H753 (RM0433 ch. 8): the
// oscillators, the three PLLs, the prescalers of the three domains, the clock that
// each part works with, and every part's enable and reset bits.
//
// Board parameters:
//   hse_hz, lse_hz, lsi_hz    oscillators (8 MHz, 32768 Hz, 32 kHz; 0: not fitted)
//   lse_startup_us            2000; a real crystal takes up to 2 s
//   max_cpu_mhz               480
//
// Not modelled: the clock security systems, and the autonomous mode of the D3
// domain (D3AMR), whose bits are kept.
#include <algorithm>
#include <array>
#include <format>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/pwr.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR = 0x00, HSICFGR = 0x04, CRRCR = 0x08, CSICFGR = 0x0C, CFGR = 0x10, D1CFGR = 0x18, D2CFGR = 0x1C, D3CFGR = 0x20,
  PLLCKSELR = 0x28, PLLCFGR = 0x2C, PLL1DIVR = 0x30, PLL1FRACR = 0x34, PLL2DIVR = 0x38, PLL2FRACR = 0x3C,
  PLL3DIVR = 0x40, PLL3FRACR = 0x44, D1CCIPR = 0x4C, D2CCIP1R = 0x50, D2CCIP2R = 0x54, D3CCIPR = 0x58,
  CIER = 0x60, CIFR = 0x64, CICR = 0x68, BDCR = 0x70, CSR = 0x74, GCR = 0xA0, D3AMR = 0xA8, RSR = 0xD0,
  C1_RSR = 0x130, C1_FIRST = 0x130, C1_LAST = 0x17C,
};
constexpr uint32_t kC1Offset = 0x60;  // from a register to the same one of "CPU 1", the only one here

// The buses with their reset, enable and sleep-enable registers.
struct BusRegisters {
  const char* name;
  Gate::Bus bus;
  uint32_t reset, enable, sleep;
};
constexpr BusRegisters kBuses[] = {
    {"AHB3", Gate::Bus::Ahb3, 0x7C, 0xD4, 0xFC},       {"AHB1", Gate::Bus::Ahb1, 0x80, 0xD8, 0x100},
    {"AHB2", Gate::Bus::Ahb2, 0x84, 0xDC, 0x104},      {"AHB4", Gate::Bus::Ahb4, 0x88, 0xE0, 0x108},
    {"APB3", Gate::Bus::Apb3, 0x8C, 0xE4, 0x10C},      {"APB1L", Gate::Bus::Apb1, 0x90, 0xE8, 0x110},
    {"APB1H", Gate::Bus::Apb1High, 0x94, 0xEC, 0x114}, {"APB2", Gate::Bus::Apb2, 0x98, 0xF0, 0x118},
    {"APB4", Gate::Bus::Apb4, 0x9C, 0xF4, 0x11C},
};

constexpr uint64_t kHsiHz = 64'000'000, kCsiHz = 4'000'000, kHsi48Hz = 48'000'000;

// CR: enable bits, and where each source's ready flag is.
constexpr unsigned kHsiOn = 0, kHsiReady = 2, kCsiOn = 7, kCsiReady = 8, kHsi48On = 12, kHsi48Ready = 13, kHseOn = 16,
                   kHseReady = 17, kPll1On = 24, kPll1Ready = 25;
constexpr uint32_t kAlwaysReady = bit(5) | bit(14) | bit(15);  // HSIDIVF, D1CKRDY, D2CKRDY
constexpr uint32_t kReadyFlags = kAlwaysReady | bit(kHsiReady) | bit(kCsiReady) | bit(kHsi48Ready) | bit(kHseReady) |
                                 bit(25) | bit(27) | bit(29);
// CSR, BDCR
constexpr uint32_t kLsiOn = bit(0), kLsiReady = bit(1);
constexpr uint32_t kLseOn = bit(0), kLseReady = bit(1), kRtcOn = bit(15), kBackupReset = bit(16);
// RSR
constexpr uint32_t kRemoveFlags = bit(16), kCpuReset = bit(17), kPinReset = bit(22), kPowerOnReset = 0x00FA'0000,
                   kSoftwareReset = bit(24), kIwdgReset = bit(26), kWwdgReset = bit(28), kLowPowerReset = bit(30);

Registers table() {
  Registers all = {
      {CR, "CR", bit(kHsiOn)}, {HSICFGR, "HSICFGR", 0x4000'0000}, {CRRCR, "CRRCR"}, {CSICFGR, "CSICFGR", 0x2000'0000},
      {CFGR, "CFGR"}, {D1CFGR, "D1CFGR"}, {D2CFGR, "D2CFGR"}, {D3CFGR, "D3CFGR"},
      {PLLCKSELR, "PLLCKSELR", 0x0202'0200}, {PLLCFGR, "PLLCFGR", 0x01FF'0000},
      {PLL1DIVR, "PLL1DIVR", 0x0101'0280}, {PLL1FRACR, "PLL1FRACR"}, {PLL2DIVR, "PLL2DIVR", 0x0101'0280},
      {PLL2FRACR, "PLL2FRACR"}, {PLL3DIVR, "PLL3DIVR", 0x0101'0280}, {PLL3FRACR, "PLL3FRACR"},
      {D1CCIPR, "D1CCIPR"}, {D2CCIP1R, "D2CCIP1R"}, {D2CCIP2R, "D2CCIP2R"}, {D3CCIPR, "D3CCIPR"},
      {CIER, "CIER"}, {CIFR, "CIFR"}, {CICR, "CICR"}, {BDCR, "BDCR"}, {CSR, "CSR"}, {GCR, "GCR"}, {D3AMR, "D3AMR"},
      {RSR, "RSR"}, {C1_RSR, "C1_RSR"},
  };
  for (const BusRegisters& bus : kBuses) {
    const std::string name = bus.name;
    all.push_back({bus.reset, name + "RSTR"});
    all.push_back({bus.enable, name + "ENR"});
    all.push_back({bus.sleep, name + "LPENR"});
    all.push_back({bus.enable + kC1Offset, "C1_" + name + "ENR"});
    all.push_back({bus.sleep + kC1Offset, "C1_" + name + "LPENR"});
  }
  return all;
}

unsigned ahb_divisor(uint32_t field) {
  static constexpr unsigned kDivisors[] = {2, 4, 8, 16, 64, 128, 256, 512};
  return field < 8 ? 1 : kDivisors[field - 8];
}
unsigned apb_divisor(uint32_t field) { return field < 4 ? 1 : 2u << (field - 4); }

class RccH7 final : public Rcc {
 public:
  RccH7(Chip& chip, const PeripheralSpec& spec)
      : Rcc(chip, spec, table()),
        hse_hz_(static_cast<uint64_t>(int_param(spec, "hse_hz", 8'000'000))),
        lse_hz_(static_cast<uint64_t>(int_param(spec, "lse_hz", 32'768))),
        lsi_hz_(static_cast<uint64_t>(int_param(spec, "lsi_hz", 32'000))),
        // Typical values of the datasheet.
        startup_{microseconds(2), microseconds(2), microseconds(4), milliseconds(2), microseconds(100), microseconds(100),
                 microseconds(100), microseconds(120), microseconds(static_cast<uint64_t>(int_param(spec, "lse_startup_us", 2'000)))},
        cpu_max_(static_cast<uint64_t>(int_param(spec, "max_cpu_mhz", 480)) * 1'000'000) {}

  uint64_t bus_rate(Gate::Bus bus) const override {
    switch (bus) {
      case Gate::Bus::Apb1:
      case Gate::Bus::Apb1High: return rates_.pclk1;
      case Gate::Bus::Apb2: return rates_.pclk2;
      case Gate::Bus::Apb3: return rates_.pclk3;
      case Gate::Bus::Apb4: return rates_.pclk4;
      default: return rates_.hclk;
    }
  }
  uint64_t timer_rate(Gate::Bus bus) const override { return bus == Gate::Bus::Apb2 ? rates_.timer2 : rates_.timer1; }
  const ModeTable& modes() const override { return mode_tables::kOnlySleeps; }
  uint64_t kernel_rate(const Model& part) const override;
  // Of revision V: the system clock, or half of it if HPRE divides.
  uint64_t synchronous_adc_rate(const Model&) const override {
    return ahb_divisor(bits(reg_(D1CFGR), 0, 4)) == 1 ? rates_.system : rates_.system / 2;
  }
  // The random number generator's; USB and SDMMC choose for themselves.
  uint64_t pll48() const override {
    const std::array<uint64_t, 4> choices{ready_rate(Hsi48), rates_.pll[0].q, running_lse(), running_lsi()};
    return choices[bits(reg_(D2CCIP2R), 8, 2)];
  }
  uint64_t rtc_clock() const override { return rates_.rtc; }
  uint64_t watchdog_clock() const override { return lsi_hz_; }
  uint64_t running_lsi() const override { return ready_rate(Lsi); }
  uint64_t running_lse() const override { return ready_rate(Lse); }
  uint64_t hse_rtc() const override {
    const uint32_t prescaler = bits(reg_(CFGR), 8, 6);
    return prescaler > 1 ? ready_rate(Hse) / prescaler : 0;
  }
  void force_lsi() override {
    lsi_forced_ = true;
    switch_on(Lsi, true);
  }
  bool pll_ready() const override { return sources_[Pll1].ready; }
  void reset_chip(ResetCause cause) override {
    switch (cause) {
      case ResetCause::Software: cause_ = kSoftwareReset; break;
      case ResetCause::Pin: cause_ = kPinReset; break;
      case ResetCause::IndependentWatchdog: cause_ = kIwdgReset; break;
      case ResetCause::WindowWatchdog: cause_ = kWwdgReset; break;
      case ResetCause::LowPower: cause_ = kLowPowerReset; break;
      case ResetCause::Standby: case ResetCause::Shutdown: case ResetCause::OptionBytes: break;  // of other families
    }
    chip_.request_reset();
  }
  void reset_pin_low() override { cause_ = kPinReset; }
  void check_flash_speed() override;

 private:
  enum Source : uint8_t { Hsi, Csi, Hsi48, Hse, Pll1, Pll2, Pll3, Lsi, Lse, kSources };
  struct Oscillator {
    bool on = false;
    bool ready = false;
    Time ready_at = kNever;
  };
  struct Pll {
    uint64_t p = 0, q = 0, r = 0;
  };
  struct Rates {
    uint64_t system = 0, cpu = 0, hclk = 0, pclk1 = 0, pclk2 = 0, pclk3 = 0, pclk4 = 0, timer1 = 0, timer2 = 0, rtc = 0;
    std::array<Pll, 3> pll{};
  };

  bool in_backup_domain(uint32_t reg) const override { return reg == BDCR || reg == RSR; }

  void connect() override {
    flash_ = part<Flash>("flash");
    pwr_ = part<Pwr>("pwr");
  }

  void on_reset() override {
    const Oscillator lse = sources_[Lse];
    sources_ = {};
    sources_[Hsi] = {.on = true, .ready = true};
    lsi_forced_ = false;
    fractions_ = {};
    if (power_on()) {
      reg_(RSR) = kPowerOnReset;
    } else {
      sources_[Lse] = lse;
      reg_(RSR) |= kPinReset | kCpuReset | (cause_ != 0 ? cause_ : kSoftwareReset);
    }
    cause_ = 0;
    schedule_next();
    update();
  }

  void on_state(StateIo& io) override {
    for (Oscillator& o : sources_) io(o.on, o.ready, o.ready_at);
    io(lsi_forced_, rates_, fractions_, cause_);
  }

  // ── Registers ───────────────────────────────────────────────────────

  static uint32_t shared(uint32_t reg) { return reg >= C1_FIRST && reg <= C1_LAST ? reg - kC1Offset : reg; }

  uint32_t value(uint32_t which) const override {
    const uint32_t reg = shared(which);
    const auto flag = [this](Source source, unsigned at) { return sources_[source].ready ? bit(at) : 0u; };
    switch (reg) {
      case CR:
        return (reg_(CR) & ~kReadyFlags) | kAlwaysReady | flag(Hsi, kHsiReady) | flag(Csi, kCsiReady) | flag(Hsi48, kHsi48Ready) |
               flag(Hse, kHseReady) | flag(Pll1, kPll1Ready) | flag(Pll2, kPll1Ready + 2) | flag(Pll3, kPll1Ready + 4);
      case BDCR: return (reg_(BDCR) & ~kLseReady) | flag(Lse, 1);
      case CSR: return (reg_(CSR) & ~kLsiReady) | flag(Lsi, 1);
      case CRRCR: return 0x200;  // the trimming value of the HSI48
      case CICR: return 0;
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t which, uint32_t value) override {
    const uint32_t reg = shared(which);
    for (const BusRegisters& bus : kBuses) {
      if (reg == bus.reset) {
        const uint32_t rising = value & ~reg_(reg);
        reg_(reg) = value;
        return reset_clients(bus.bus, rising);
      }
      if (reg == bus.enable) {
        reg_(reg) = value;
        return set_client_clocks();
      }
    }
    switch (reg) {
      case CR: return write_control(value);
      case CFGR:
        reg_(CFGR) = (value & ~0x38u) | (reg_(CFGR) & 0x38);
        return update();
      case PLLCKSELR: {
        const bool running = sources_[Pll1].on || sources_[Pll2].on || sources_[Pll3].on;
        if (running && bits(value ^ reg_(reg), 0, 2) != 0) {
          return warn_once(reg | 1, "PLLSRC changes while a PLL is on: ignored");
        }
        for (unsigned n = 0; n < 3; ++n) value = keep_if_on(n, reg, value, 0x3Fu << (4 + 8 * n), "DIVM");
        reg_(reg) = value;
        return update();
      }
      case PLL1DIVR: case PLL2DIVR: case PLL3DIVR:
        reg_(reg) = keep_if_on((reg - PLL1DIVR) / 8, reg, value, ~0u, "DIVR");
        return update();
      case PLL1FRACR: case PLL2FRACR: case PLL3FRACR:
        reg_(reg) = value & 0xFFF8;
        return;
      case PLLCFGR: {
        const uint32_t before = reg_(PLLCFGR);
        reg_(PLLCFGR) = value;
        latch_fractions(before);
        return update();
      }
      case CIFR: return;
      case CICR:
        reg_(CIFR) &= ~value;
        return update_interrupt();
      case CIER:
        reg_(CIER) = value & 0x3FF;
        return update_interrupt();
      case BDCR: return write_backup_domain(value);
      case CSR:
        reg_(CSR) = value & kLsiOn;
        return switch_on(Lsi, (value & kLsiOn) != 0 || lsi_forced_);
      case RSR:
        if ((value & kRemoveFlags) != 0) reg_(RSR) = 0;
        return;
      case D1CFGR: case D2CFGR: case D3CFGR: case D1CCIPR: case D2CCIP1R: case D2CCIP2R: case D3CCIPR:
        reg_(reg) = value;
        return update();
      default: reg_(reg) = value;
    }
  }

  // A PLL's dividers can't be changed while it runs.  Drivers write the same
  // values again, which is harmless.
  uint32_t keep_if_on(unsigned pll, uint32_t reg, uint32_t value, uint32_t mask, const char* what) {
    if (!sources_[Pll1 + pll].on || ((value ^ reg_(reg)) & mask) == 0) return value;
    warn_once(reg | 1, std::format("{} of PLL{} changes while it is on: ignored", what, pll + 1));
    return (value & ~mask) | (reg_(reg) & mask);
  }

  // FRACN is taken over when PLLxFRACEN goes from 0 to 1.
  void latch_fractions(uint32_t config_before) {
    for (unsigned n = 0; n < 3; ++n) {
      const uint32_t enable = bit(4 * n);
      const bool enabled = (reg_(PLLCFGR) & enable) != 0;
      if (enabled && (config_before & enable) == 0) fractions_[n] = bits(reg_(PLL1FRACR + 8 * n), 3, 13);
      if (!enabled) fractions_[n] = 0;
    }
  }

  void write_control(uint32_t value) {
    // Hardware keeps the clocks that the system runs on.
    const uint32_t source = bits(reg_(CFGR), 3, 3);
    static constexpr unsigned kInput[] = {kHsiOn, kCsiOn, kHseOn};
    uint32_t needed = source < 3 ? bit(kInput[source]) : bit(kPll1On);
    if (source >= 3 && bits(reg_(PLLCKSELR), 0, 2) < 3) needed |= bit(kInput[bits(reg_(PLLCKSELR), 0, 2)]);
    if ((needed & ~value) != 0) warn_once(CR | 1, "switches off the clock the system runs on: ignored");
    value |= needed;
    reg_(CR) = value & ~kReadyFlags;
    if ((value & bit(kHseOn)) != 0 && hse_hz_ == 0) warn_once(CR | 2, "HSE is switched on, but the board has none");
    switch_on(Hsi, (value & bit(kHsiOn)) != 0);
    switch_on(Csi, (value & bit(kCsiOn)) != 0);
    switch_on(Hsi48, (value & bit(kHsi48On)) != 0);
    switch_on(Hse, (value & bit(kHseOn)) != 0 && hse_hz_ != 0);
    for (unsigned n = 0; n < 3; ++n) {
      const bool on = (value & bit(kPll1On + 2 * n)) != 0;
      if (on && !sources_[Pll1 + n].on) {
        fractions_[n] = (reg_(PLLCFGR) & bit(4 * n)) != 0 ? bits(reg_(PLL1FRACR + 8 * n), 3, 13) : 0;
        check_pll(n);
      }
      switch_on(static_cast<Source>(Pll1 + n), on);
    }
    update();  // HSIDIV
  }

  void write_backup_domain(uint32_t value) {
    if (pwr_ != nullptr && !pwr_->backup_writable()) {
      return warn_once(BDCR | 2, "BDCR is written while the backup domain is protected (PWR_CR1.DBP): ignored");
    }
    if ((value & kBackupReset) != 0) {
      reg_(BDCR) = kBackupReset;
      switch_on(Lse, false);
      if (auto* model = part<Model>("rtc")) model->backup_domain_reset();
      return update();
    }
    const uint32_t selected = bits(reg_(BDCR), 8, 2);
    if (selected != 0 && bits(value, 8, 2) != selected) {
      warn_once(BDCR | 3, "RTCSEL changes without a backup domain reset: ignored");
      value = (value & ~0x300u) | selected << 8;
    }
    reg_(BDCR) = value & ~kLseReady;
    if ((value & kLseOn) != 0 && lse_hz_ == 0) warn_once(BDCR | 1, "LSE is switched on, but the board has none");
    switch_on(Lse, (value & kLseOn) != 0 && lse_hz_ != 0);
    update();
  }

  // ── Oscillators ─────────────────────────────────────────────────────

  void switch_on(Source source, bool on) {
    Oscillator& o = sources_[source];
    if (o.on == on) return;
    o = {.on = on, .ready = false, .ready_at = on ? time_add(chip_.now(), startup_[source]) : kNever};
    schedule_next();
    update();
  }

  void schedule_next() {
    Time next = kNever;
    for (const Oscillator& o : sources_) next = std::min(next, o.ready_at);
    chip_.schedule(*this, next);
  }

  void on_time() override {
    // CIFR's ready flags, in the order of Source.
    static constexpr unsigned kFlags[kSources] = {2, 4, 5, 3, 6, 7, 8, 0, 1};
    for (size_t i = 0; i < kSources; ++i) {
      Oscillator& o = sources_[i];
      if (o.ready_at > chip_.now()) continue;
      o.ready_at = kNever;
      o.ready = true;
      if ((reg_(CIER) & bit(kFlags[i])) != 0) reg_(CIFR) |= bit(kFlags[i]);
    }
    schedule_next();
    update_interrupt();
    update();
  }

  void update_interrupt() { set_irq(0, (reg_(CIFR) & reg_(CIER)) != 0); }

  // ── The clock tree ──────────────────────────────────────────────────

  uint64_t ready_rate(Source source) const {
    if (!sources_[source].ready) return 0;
    switch (source) {
      case Hsi: return kHsiHz >> bits(reg_(CR), 3, 2);
      case Csi: return kCsiHz;
      case Hsi48: return kHsi48Hz;
      case Hse: return hse_hz_;
      case Lsi: return lsi_hz_;
      case Lse: return lse_hz_;
      default: return 0;
    }
  }

  uint64_t per_ck() const {
    static constexpr Source kChoices[] = {Hsi, Csi, Hse};
    const uint32_t choice = bits(reg_(D1CCIPR), 28, 2);
    return choice < 3 ? ready_rate(kChoices[choice]) : 0;
  }

  uint64_t pll_input(unsigned n) const {
    static constexpr Source kChoices[] = {Hsi, Csi, Hse};
    const uint32_t choice = bits(reg_(PLLCKSELR), 0, 2), divisor = bits(reg_(PLLCKSELR), 4 + 8 * n, 6);
    return choice == 3 || divisor == 0 ? 0 : ready_rate(kChoices[choice]) / divisor;
  }

  uint64_t vco(unsigned n) const {
    static constexpr Source kChoices[] = {Hsi, Csi, Hse};
    const uint32_t choice = bits(reg_(PLLCKSELR), 0, 2), divisor = bits(reg_(PLLCKSELR), 4 + 8 * n, 6);
    if (choice == 3 || divisor == 0) return 0;
    const uint64_t multiplier = uint64_t{bits(reg_(PLL1DIVR + 8 * n), 0, 9) + 1} * 8192 + fractions_[n];
    return ready_rate(kChoices[choice]) * multiplier / divisor / 8192;
  }

  void check_pll(unsigned n) {
    const uint32_t key = PLL1DIVR + 8 * n;
    const uint64_t input = pll_input(n), output = vco(n);
    if (input == 0) {
      return warn_once(key | 2, std::format("PLL{} is switched on before its source is ready, or without one", n + 1));
    }
    if (input < 1'000'000 || input > 16'000'000) {
      warn_once(key | 2, std::format("PLL{}'s input is {} Hz: it must be 1 to 16 MHz (DIVM{})", n + 1, input, n + 1));
    }
    const bool medium = (reg_(PLLCFGR) & bit(4 * n + 1)) != 0;
    const uint64_t low = medium ? 150'000'000 : 192'000'000, high = medium ? 420'000'000 : 960'000'000;
    if (output < low || output > high) {
      warn_once(key | 3, std::format("PLL{}'s VCO is at {} Hz, outside {} to {} MHz (DIVN{})", n + 1, output, low / 1'000'000,
                                     high / 1'000'000, n + 1));
    }
  }

  Rates compute() const {
    Rates r;
    for (unsigned n = 0; n < 3; ++n) {
      if (!sources_[Pll1 + n].ready) continue;
      const uint64_t frequency = vco(n);
      const uint32_t dividers = reg_(PLL1DIVR + 8 * n), enables = reg_(PLLCFGR) >> (16 + 3 * n);
      r.pll[n].p = (enables & 1) != 0 ? frequency / (bits(dividers, 9, 7) + 1) : 0;
      r.pll[n].q = (enables & 2) != 0 ? frequency / (bits(dividers, 16, 7) + 1) : 0;
      r.pll[n].r = (enables & 4) != 0 ? frequency / (bits(dividers, 24, 7) + 1) : 0;
    }
    const std::array<uint64_t, 4> system{ready_rate(Hsi), ready_rate(Csi), ready_rate(Hse), r.pll[0].p};
    r.system = system[bits(reg_(CFGR), 3, 2)];
    r.cpu = r.system / ahb_divisor(bits(reg_(D1CFGR), 8, 4));
    r.hclk = r.cpu / ahb_divisor(bits(reg_(D1CFGR), 0, 4));
    const unsigned divide1 = apb_divisor(bits(reg_(D2CFGR), 4, 3)), divide2 = apb_divisor(bits(reg_(D2CFGR), 8, 3));
    r.pclk1 = r.hclk / divide1;
    r.pclk2 = r.hclk / divide2;
    r.pclk3 = r.hclk / apb_divisor(bits(reg_(D1CFGR), 4, 3));
    r.pclk4 = r.hclk / apb_divisor(bits(reg_(D3CFGR), 4, 3));
    // Twice an APB clock that is divided by more than 2, or with TIMPRE four times one divided by more than 4.
    const unsigned free = (reg_(CFGR) & bit(15)) != 0 ? 4 : 2;
    r.timer1 = divide1 <= free ? r.hclk : r.pclk1 * free;
    r.timer2 = divide2 <= free ? r.hclk : r.pclk2 * free;

    if ((reg_(BDCR) & kRtcOn) != 0) {
      const std::array<uint64_t, 4> choices{0, running_lse(), running_lsi(), hse_rtc()};
      r.rtc = choices[bits(reg_(BDCR), 8, 2)];
    }
    return r;
  }

  // Follow SW, then tell everybody what changed.
  void update() {
    static constexpr Source kSystem[] = {Hsi, Csi, Hse, Pll1};
    const uint32_t wanted = bits(reg_(CFGR), 0, 3);
    if (wanted < 4 && sources_[kSystem[wanted]].ready) reg_(CFGR) = (reg_(CFGR) & ~0x38u) | wanted << 3;

    const uint64_t cpu_before = rates_.cpu, hclk_before = rates_.hclk;
    rates_ = compute();
    if (rates_.cpu == 0) {  // PLL1's P output is off
      warn_once(CFGR | 3, "the system runs on a clock that is off");
      rates_.system = rates_.cpu = rates_.hclk = kCsiHz;
    }
    if (rates_.cpu != cpu_before) {
      chip_.set_core_clock(rates_.cpu);
      if (rates_.cpu > cpu_max_) {
        warn_once(CFGR | 1, std::format("the core runs at {} Hz: at most {} MHz is allowed", rates_.cpu, cpu_max_ / 1'000'000));
      }
    }
    if (rates_.hclk != hclk_before) {
      if (rates_.hclk > cpu_max_ / 2) {
        warn_once(CFGR | 2, std::format("HCLK is {} Hz: at most {} MHz is allowed", rates_.hclk, cpu_max_ / 2'000'000));
      }
      check_flash_speed();
    }
    tell_clients();
  }

  bool gate_open(const Gate& gate) const override {
    if (gate.bit < 0) return true;
    for (const BusRegisters& bus : kBuses) {
      if (bus.bus == gate.bus) return (reg_(bus.enable) & bit(static_cast<unsigned>(gate.bit))) != 0;
    }
    return true;
  }

  const uint64_t hse_hz_, lse_hz_, lsi_hz_;
  const std::array<Time, kSources> startup_;
  const uint64_t cpu_max_;

  Flash* flash_ = nullptr;
  Pwr* pwr_ = nullptr;

  std::array<Oscillator, kSources> sources_{};
  bool lsi_forced_ = false;
  Rates rates_;
  std::array<uint32_t, 3> fractions_{};  // FRACN in use
  uint32_t cause_ = 0;                   // RSR flags to set at the reset asked for
};

// At the two highest voltages (RM0433 table 17).
void RccH7::check_flash_speed() {
  if (flash_ == nullptr) return;
  static constexpr uint64_t kMostMhz[] = {70, 140, 210, 225, 240};
  const uint64_t allowed = kMostMhz[std::min(flash_->wait_states(), 4u)] * 1'000'000;
  if (rates_.hclk > allowed) {
    warn_once(CFGR | 3, std::format("HCLK is {} Hz with {} flash wait states: too few for more than {} MHz", rates_.hclk,
                                    flash_->wait_states(), allowed / 1'000'000));
  }
}

uint64_t RccH7::kernel_rate(const Model& part) const {
  // What a selector's values stand for; Bus is the part's own.
  enum Clock : uint8_t { Off, Bus, HsiKer, CsiKer, HseCk, LseCk, LsiCk, Per, P1q, P2p, P2q, P2r, P3p, P3q, P3r, Hsi48Ck };
  struct Choice {
    std::string_view parts;  // by the beginning of their names
    uint32_t reg;
    unsigned at, width;
    std::array<Clock, 8> clocks;
  };
  static constexpr Choice kChoices[] = {
      {"usart1 usart6", D2CCIP2R, 3, 3, {Bus, P2q, P3q, HsiKer, CsiKer, LseCk}},
      {"usart2 usart3 uart4 uart5 uart7 uart8", D2CCIP2R, 0, 3, {Bus, P2q, P3q, HsiKer, CsiKer, LseCk}},
      {"lpuart1", D3CCIPR, 0, 3, {Bus, P2q, P3q, HsiKer, CsiKer, LseCk}},
      {"i2c1 i2c2 i2c3", D2CCIP2R, 12, 2, {Bus, P3r, HsiKer, CsiKer}},
      {"i2c4", D3CCIPR, 8, 2, {Bus, P3r, HsiKer, CsiKer}},
      {"spi1 spi2 spi3", D2CCIP1R, 12, 3, {P1q, P2p, P3p, Off, Per}},
      {"spi4 spi5", D2CCIP1R, 16, 3, {Bus, P2q, P3q, HsiKer, CsiKer, HseCk}},
      {"spi6", D3CCIPR, 28, 3, {Bus, P2q, P3q, HsiKer, CsiKer, HseCk}},
      {"lptim1", D2CCIP2R, 28, 3, {Bus, P2p, P3r, LseCk, LsiCk, Per}},
      {"lptim2", D3CCIPR, 10, 3, {Bus, P2p, P3r, LseCk, LsiCk, Per}},
      {"lptim3 lptim4 lptim5", D3CCIPR, 13, 3, {Bus, P2p, P3r, LseCk, LsiCk, Per}},
      {"adc1 adc2 adc3 adc_common adc3_common", D3CCIPR, 16, 2, {P2p, P3r, Per, Off}},
      {"fdcan1 fdcan2", D2CCIP1R, 28, 2, {HseCk, P1q, P2q, Off}},
      {"sdmmc1 sdmmc2", D1CCIPR, 16, 1, {P1q, P2r}},
      {"quadspi", D1CCIPR, 4, 2, {Bus, P1q, P2r, Per}},
      {"rng", D2CCIP2R, 8, 2, {Hsi48Ck, P1q, LseCk, LsiCk}},
  };
  const uint64_t bus = bus_rate(part.clock_gate().bus);
  const auto names = [&](std::string_view parts) {
    const size_t at = parts.find(part.name());
    const size_t end = at + part.name().size();
    return at != std::string_view::npos && (at == 0 || parts[at - 1] == ' ') && (end == parts.size() || parts[end] == ' ');
  };
  for (const Choice& choice : kChoices) {
    if (!names(choice.parts)) continue;
    switch (choice.clocks[bits(reg_(choice.reg), choice.at, choice.width)]) {
      case Off: return 0;
      case Bus: return bus;
      case HsiKer: return ready_rate(Hsi);
      case CsiKer: return ready_rate(Csi);
      case HseCk: return ready_rate(Hse);
      case LseCk: return ready_rate(Lse);
      case LsiCk: return ready_rate(Lsi);
      case Per: return per_ck();
      case P1q: return rates_.pll[0].q;
      case P2p: return rates_.pll[1].p;
      case P2q: return rates_.pll[1].q;
      case P2r: return rates_.pll[1].r;
      case P3p: return rates_.pll[2].p;
      case P3q: return rates_.pll[2].q;
      case P3r: return rates_.pll[2].r;
      case Hsi48Ck: return ready_rate(Hsi48);
    }
  }
  unknown_clock(part);
}

}  // namespace

std::unique_ptr<Peripheral> make_rcc_h7(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<RccH7>(chip, spec); }

}  // namespace costar::target::stm32
