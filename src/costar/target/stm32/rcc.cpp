#include "costar/target/stm32/rcc.hpp"

#include <algorithm>
#include <format>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/pwr.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR = 0x00, PLLCFGR = 0x04, CFGR = 0x08, CIR = 0x0C,
  AHB1RSTR = 0x10, AHB2RSTR = 0x14, AHB3RSTR = 0x18, APB1RSTR = 0x20, APB2RSTR = 0x24,
  AHB1ENR = 0x30, AHB2ENR = 0x34, AHB3ENR = 0x38, APB1ENR = 0x40, APB2ENR = 0x44,
  AHB1LPENR = 0x50, AHB2LPENR = 0x54, AHB3LPENR = 0x58, APB1LPENR = 0x60, APB2LPENR = 0x64,
  BDCR = 0x70, CSR = 0x74, SSCGR = 0x80, PLLI2SCFGR = 0x84, PLLSAICFGR = 0x88, DCKCFGR = 0x8C,
  CKGATENR = 0x90, DCKCFGR2 = 0x94,
};

constexpr uint64_t kHsiHz = 16'000'000;

// CR: each source's enable bit; its ready flag is the next one.
constexpr unsigned kHsiOn = 0, kHseOn = 16, kPllOn = 24, kPllI2sOn = 26, kPllSaiOn = 28;
constexpr uint32_t kReadyFlags = bit(1) | bit(17) | bit(25) | bit(27) | bit(29);
// CSR
constexpr uint32_t kLsiOn = bit(0), kLsiReady = bit(1), kRemoveFlags = bit(24), kPinReset = bit(26),
                   kPowerOnReset = bit(25) | bit(26) | bit(27), kSoftwareReset = bit(28),
                   kIwdgReset = bit(29), kWwdgReset = bit(30), kLowPowerReset = bit(31), kResetFlags = 0xFE00'0000;
// BDCR
constexpr uint32_t kLseOn = bit(0), kLseReady = bit(1), kRtcOn = bit(15), kBackupReset = bit(16);

Registers table(const PeripheralSpec& spec) {
  // The enable registers' reset values differ by chip only in the low-power
  // ones, which have no effect here: they come from the board.
  Registers all = {
      {CR, "CR", 0x0000'0083}, {PLLCFGR, "PLLCFGR", 0x2400'3010}, {CFGR, "CFGR"}, {CIR, "CIR"},
      {AHB1RSTR, "AHB1RSTR"}, {AHB2RSTR, "AHB2RSTR"},
      {APB1RSTR, "APB1RSTR"}, {APB2RSTR, "APB2RSTR"},
      {AHB1ENR, "AHB1ENR", 0x0010'0000}, {AHB2ENR, "AHB2ENR"},
      {APB1ENR, "APB1ENR"}, {APB2ENR, "APB2ENR"},
      {AHB1LPENR, "AHB1LPENR", 0x7E67'91FF}, {AHB2LPENR, "AHB2LPENR", 0x0000'00F1},
      {APB1LPENR, "APB1LPENR", 0x36FE'C9FF},
      {APB2LPENR, "APB2LPENR", 0x0007'5F33},
      {BDCR, "BDCR"}, {CSR, "CSR", 0x0E00'0000}, {SSCGR, "SSCGR"},
  };
  if (flag_param(spec, "ahb3", true)) {
    all.push_back({AHB3RSTR, "AHB3RSTR"});
    all.push_back({AHB3ENR, "AHB3ENR"});
    all.push_back({AHB3LPENR, "AHB3LPENR", 1});
  }
  if (flag_param(spec, "plli2s", true)) all.push_back({PLLI2SCFGR, "PLLI2SCFGR", 0x2000'3000});
  if (flag_param(spec, "pllsai", false)) all.push_back({PLLSAICFGR, "PLLSAICFGR", 0x2400'3000});
  if (flag_param(spec, "dckcfgr", false)) all.push_back({DCKCFGR, "DCKCFGR"});
  if (flag_param(spec, "ck48_mux", false)) {
    all.push_back({CKGATENR, "CKGATENR"});
    all.push_back({DCKCFGR2, "DCKCFGR2"});
  }
  for (Register& r : all) {
    if (const int64_t reset = int_param(spec, "reset_" + r.name, -1); reset >= 0) r.reset = static_cast<uint32_t>(reset);
  }
  return all;
}

// The divisor an AHB prescaler field selects.
unsigned ahb_divisor(uint32_t field) {
  static constexpr unsigned kDivisors[] = {2, 4, 8, 16, 64, 128, 256, 512};
  return field < 8 ? 1 : kDivisors[field - 8];
}

unsigned apb_divisor(uint32_t field) { return field < 4 ? 1 : 2u << (field - 4); }

}  // namespace

Rcc::Rcc(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec, table(spec)),
      hse_hz_(static_cast<uint64_t>(int_param(spec, "hse_hz", 8'000'000))),
      lse_hz_(static_cast<uint64_t>(int_param(spec, "lse_hz", 32'768))),
      lsi_hz_(static_cast<uint64_t>(int_param(spec, "lsi_hz", 32'000))),
      // Typical values of the datasheets.
      startup_{Time{2'200}, milliseconds(2), microseconds(200), microseconds(200), microseconds(200),
               microseconds(15), microseconds(static_cast<uint64_t>(int_param(spec, "lse_startup_us", 2'000)))},
      ck48_mux_(flag_param(spec, "ck48_mux", false)),
      vco_max_(static_cast<uint64_t>(int_param(spec, "vco_max_mhz", 432)) * 1'000'000),
      hclk_max_(static_cast<uint64_t>(int_param(spec, "max_hclk_mhz", 168)) * 1'000'000),
      hz_per_wait_state_(static_cast<uint64_t>(int_param(spec, "mhz_per_wait_state", 30)) * 1'000'000) {}

void Rcc::connect() {
  flash_ = part<Flash>("flash");
  pwr_ = part<Pwr>("pwr");
}

void Rcc::attach(Model& client) {
  clients_.push_back(&client);
  for (const unsigned line : client.irq_lines()) {
    if (line >= by_line_.size()) by_line_.resize(line + 1);
    by_line_[line].push_back(&client);
  }
  set_client_clock(client);
}

bool Rcc::any_drives(unsigned line) const {
  if (line >= by_line_.size()) return false;
  return std::ranges::any_of(by_line_[line], [line](const Model* m) { return m->drives(line); });
}

// ── Reset ─────────────────────────────────────────────────────────────

bool Rcc::in_backup_domain(uint32_t reg) const { return reg == BDCR || reg == CSR; }

void Rcc::on_reset() {
  const Oscillator lse = oscillators_[Lse];
  oscillators_ = {};
  oscillators_[Hsi] = {.on = true, .ready = true};
  lsi_forced_ = false;
  if (power_on()) {
    reg_(CSR) = kPowerOnReset;
  } else {
    oscillators_[Lse] = lse;
    const uint32_t cause = cause_ != 0 ? cause_ : kSoftwareReset;
    reg_(CSR) = (reg_(CSR) & kResetFlags) | kPinReset | cause;  // the chip pulls its own reset pin low
  }
  cause_ = 0;
  schedule_next();
  update();
}

void Rcc::reset_chip(ResetCause cause) {
  switch (cause) {
    case ResetCause::Software: cause_ = kSoftwareReset; break;
    case ResetCause::Pin: cause_ = kPinReset; break;
    case ResetCause::IndependentWatchdog: cause_ = kIwdgReset; break;
    case ResetCause::WindowWatchdog: cause_ = kWwdgReset; break;
    case ResetCause::LowPower: cause_ = kLowPowerReset; break;
  }
  chip_.request_reset();
}

void Rcc::reset_pin_low() { cause_ = kPinReset; }

// ── Registers ─────────────────────────────────────────────────────────

uint32_t Rcc::value(uint32_t reg) const {
  const auto flag = [this](Source source, uint32_t mask) { return oscillators_[source].ready ? mask : 0u; };
  switch (reg) {
    case CR:
      return (reg_(CR) & ~kReadyFlags) | flag(Hsi, bit(1)) | flag(Hse, bit(17)) | flag(Pll, bit(25)) |
             flag(PllI2s, bit(27)) | flag(PllSai, bit(29));
    case BDCR: return (reg_(BDCR) & ~kLseReady) | flag(Lse, kLseReady);
    case CSR: return (reg_(CSR) & ~kLsiReady) | flag(Lsi, kLsiReady);
    default: return reg_(reg);
  }
}

// Drivers write the same bits again while the PLL runs, which is harmless.
void Rcc::configure_pll(uint32_t reg, uint32_t value, bool running) {
  if (!running) {
    reg_(reg) = value;
  } else if (value != reg_(reg)) {
    warn_once(reg | 2, register_name(reg) + " is written while the PLL is on: ignored");
  }
}

void Rcc::on_write(uint32_t reg, uint32_t value) {
  switch (reg) {
    case CR: return write_control(value);
    case PLLCFGR:
      return configure_pll(reg, value, oscillators_[Pll].on);
    case PLLI2SCFGR:
      return configure_pll(reg, value, oscillators_[PllI2s].on);
    case PLLSAICFGR:
      return configure_pll(reg, value, oscillators_[PllSai].on);
    case CFGR:
      reg_(CFGR) = (value & ~0xCu) | (reg_(CFGR) & 0xC);
      return update();
    case CIR: {
      const uint32_t cleared = bits(value, 16, 8);
      reg_(CIR) = (value & 0x7F00) | (reg_(CIR) & 0xFF & ~cleared);
      return update_interrupt();
    }
    case AHB1RSTR: case AHB2RSTR: case AHB3RSTR: case APB1RSTR: case APB2RSTR: {
      static constexpr std::pair<uint32_t, Gate::Bus> kBuses[] = {{AHB1RSTR, Gate::Bus::Ahb1},
                                                                  {AHB2RSTR, Gate::Bus::Ahb2},
                                                                  {AHB3RSTR, Gate::Bus::Ahb3},
                                                                  {APB1RSTR, Gate::Bus::Apb1},
                                                                  {APB2RSTR, Gate::Bus::Apb2}};
      const uint32_t rising = value & ~reg_(reg);
      reg_(reg) = value;
      return reset_clients(std::ranges::find(kBuses, reg, &std::pair<uint32_t, Gate::Bus>::first)->second, rising);
    }
    case AHB1ENR: case AHB2ENR: case AHB3ENR: case APB1ENR: case APB2ENR:
      reg_(reg) = value;
      for (Model* client : clients_) set_client_clock(*client);
      return;
    case BDCR: return write_backup_domain(value);
    case CSR:
      if ((value & kRemoveFlags) != 0) reg_(CSR) &= ~kResetFlags;
      reg_(CSR) = (reg_(CSR) & kResetFlags) | (value & kLsiOn);
      return switch_on(Lsi, (value & kLsiOn) != 0 || lsi_forced_);
    case DCKCFGR: case DCKCFGR2:
      reg_(reg) = value;
      return update();
    default: reg_(reg) = value;
  }
}

void Rcc::write_control(uint32_t value) {
  // Hardware keeps the clock the system runs on.
  const uint32_t source = bits(reg_(CFGR), 2, 2);
  const uint32_t needed = source == 0 ? bit(kHsiOn)
                          : source == 1 ? bit(kHseOn)
                                        : bit(kPllOn) | (bits(reg_(PLLCFGR), 22, 1) != 0 ? bit(kHseOn) : bit(kHsiOn));
  if ((needed & ~value) != 0) warn_once(CR | 2, "switches off the clock the system runs on: ignored");
  value |= needed;
  reg_(CR) = (value & ~kReadyFlags & ~0xFF00u) | (reg_(CR) & 0xFF00);
  switch_on(Hsi, (value & bit(kHsiOn)) != 0);
  if ((value & bit(kHseOn)) != 0 && hse_hz_ == 0) warn_once(CR | 3, "HSE is switched on, but the board has none");
  switch_on(Hse, (value & bit(kHseOn)) != 0 && hse_hz_ != 0);
  if ((value & bit(kPllOn)) != 0 && !oscillators_[Pll].on) check_pll(reg_(PLLCFGR));
  switch_on(Pll, (value & bit(kPllOn)) != 0);
  if (has(PLLI2SCFGR)) switch_on(PllI2s, (value & bit(kPllI2sOn)) != 0);
  if (has(PLLSAICFGR)) switch_on(PllSai, (value & bit(kPllSaiOn)) != 0);
}

void Rcc::write_backup_domain(uint32_t value) {
  if (pwr_ != nullptr && !pwr_->backup_writable()) {
    return warn_once(BDCR | 2, "BDCR is written while the backup domain is protected (PWR_CR.DBP): ignored");
  }
  if ((value & kBackupReset) != 0) {
    reg_(BDCR) = kBackupReset;
    switch_on(Lse, false);
    if (Peripheral* rtc = chip_.find("rtc"); auto* model = dynamic_cast<Model*>(rtc)) model->backup_domain_reset();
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

// ── Oscillators ───────────────────────────────────────────────────────

void Rcc::force_lsi() {
  lsi_forced_ = true;
  switch_on(Lsi, true);
}

bool Rcc::pll_ready() const { return oscillators_[Pll].ready; }

void Rcc::switch_on(Source source, bool on) {
  Oscillator& o = oscillators_[source];
  if (o.on == on) return;
  o = {.on = on, .ready = false, .ready_at = on ? time_add(chip_.now(), startup_[source]) : kNever};
  schedule_next();
  update();
}

void Rcc::schedule_next() {
  Time next = kNever;
  for (const Oscillator& o : oscillators_) next = std::min(next, o.ready_at);
  chip_.schedule(*this, next);
}

void Rcc::on_time() {
  // CIR's ready flags, in the order of Source.
  static constexpr unsigned kFlags[kSources] = {2, 3, 4, 5, 6, 0, 1};
  for (size_t i = 0; i < kSources; ++i) {
    Oscillator& o = oscillators_[i];
    if (o.ready_at > chip_.now()) continue;
    o.ready_at = kNever;
    o.ready = true;
    if ((reg_(CIR) & bit(kFlags[i] + 8)) != 0) reg_(CIR) |= bit(kFlags[i]);
  }
  schedule_next();
  update_interrupt();
  update();
}

void Rcc::update_interrupt() { set_irq(0, (reg_(CIR) & 0x7F & reg_(CIR) >> 8) != 0); }

// ── The clock tree ────────────────────────────────────────────────────

uint64_t Rcc::pll_input() const {
  const bool from_hse = bits(reg_(PLLCFGR), 22, 1) != 0;
  const uint32_t m = bits(reg_(PLLCFGR), 0, 6);
  return m == 0 ? 0 : (from_hse ? hse_hz_ : kHsiHz) / m;
}

// N of any PLL's configuration register is in the same place.
uint64_t Rcc::vco(uint32_t config) const {
  const bool from_hse = bits(reg_(PLLCFGR), 22, 1) != 0;
  const uint32_t m = bits(reg_(PLLCFGR), 0, 6);
  return m == 0 ? 0 : (from_hse ? hse_hz_ : kHsiHz) * bits(config, 6, 9) / m;
}

void Rcc::check_pll(uint32_t config) {
  const uint64_t input = pll_input();
  // 0.95 to 2.1 MHz in the datasheets.
  if (input < 950'000 || input > 2'100'000) {
    warn_once(PLLCFGR | 1, std::format("the PLL's input is {} Hz: it must be 1 to 2 MHz (PLLM)", input));
  }
  const uint64_t output = vco(config);
  if (output < 100'000'000 || output > vco_max_) {
    warn_once(PLLCFGR | 3, std::format("the PLL's VCO is at {} Hz, outside 100 to {} MHz (PLLN)", output, vco_max_ / 1'000'000));
  }
  const bool from_hse = bits(config, 22, 1) != 0;
  if (!oscillators_[from_hse ? Hse : Hsi].ready) warn_once(CR | 1, "the PLL is switched on before its source is ready");
}

Rcc::Rates Rcc::compute() const {
  Rates r;
  const uint32_t pll = reg_(PLLCFGR);
  const uint32_t cfgr = reg_(CFGR);
  switch (bits(cfgr, 2, 2)) {
    case 0: r.sysclk = kHsiHz; break;
    case 1: r.sysclk = hse_hz_; break;
    case 2: r.sysclk = vco(pll) / (2 * (bits(pll, 16, 2) + 1)); break;
    default: r.sysclk = vco(pll) / std::max(1u, bits(pll, 28, 3)); break;  // PLL_R, on the F446
  }
  r.hclk = r.sysclk / ahb_divisor(bits(cfgr, 4, 4));
  const unsigned divide1 = apb_divisor(bits(cfgr, 10, 3));
  const unsigned divide2 = apb_divisor(bits(cfgr, 13, 3));
  r.pclk1 = r.hclk / divide1;
  r.pclk2 = r.hclk / divide2;
  // Timers run at twice an APB clock that is divided; with TIMPRE, at up to four times.
  const bool fast_timers = has(DCKCFGR) && bits(reg_(DCKCFGR), 24, 1) != 0;
  const auto timers = [&](uint64_t pclk, unsigned divide) {
    const unsigned free = fast_timers ? 4 : 2;
    return divide <= free ? r.hclk : pclk * free;
  };
  r.timer1 = timers(r.pclk1, divide1);
  r.timer2 = timers(r.pclk2, divide2);

  const uint32_t q = bits(pll, 24, 4);
  if (ck48_mux_ && bits(reg_(DCKCFGR2), 27, 1) != 0) {
    const uint32_t sai = reg_(PLLSAICFGR);
    const uint32_t m = bits(sai, 0, 6);  // the F446's PLLSAI has its own M
    const uint64_t source = bits(pll, 22, 1) != 0 ? hse_hz_ : kHsiHz;
    if (oscillators_[PllSai].ready && m != 0) r.pll48 = source * bits(sai, 6, 9) / m / (2 * (bits(sai, 16, 2) + 1));
  } else if (oscillators_[Pll].ready && q != 0) {
    r.pll48 = vco(pll) / q;
  }

  if ((reg_(BDCR) & kRtcOn) != 0) {
    switch (bits(reg_(BDCR), 8, 2)) {
      case 1: r.rtc = oscillators_[Lse].ready ? lse_hz_ : 0; break;
      case 2: r.rtc = oscillators_[Lsi].ready ? lsi_hz_ : 0; break;
      case 3: r.rtc = hse_rtc(); break;
      default: break;
    }
  }
  return r;
}

// HSE divided by RTCPRE.
uint64_t Rcc::hse_rtc() const {
  const uint32_t prescaler = bits(reg_(CFGR), 16, 5);
  return oscillators_[Hse].ready && prescaler > 1 ? hse_hz_ / prescaler : 0;
}

// Follow SW, then tell everybody what changed.
void Rcc::update() {
  const uint32_t wanted = bits(reg_(CFGR), 0, 2);
  static constexpr Source kSystemSources[] = {Hsi, Hse, Pll, Pll};
  if (oscillators_[kSystemSources[wanted]].ready) reg_(CFGR) = (reg_(CFGR) & ~0xCu) | wanted << 2;

  const uint64_t hclk_before = rates_.hclk;
  rates_ = compute();
  if (rates_.hclk != hclk_before) {
    chip_.set_core_clock(rates_.hclk);
    if (rates_.hclk > hclk_max_) {
      warn_once(CFGR | 1, std::format("HCLK is {} Hz: at most {} MHz is allowed", rates_.hclk, hclk_max_ / 1'000'000));
    }
    check_flash_speed();
  }
  for (Model* client : clients_) set_client_clock(*client);
  for (Model* client : clients_) client->clocks_changed();
}

void Rcc::check_flash_speed() {
  if (flash_ == nullptr) return;
  const uint64_t allowed = hz_per_wait_state_ * (flash_->wait_states() + 1);
  if (rates_.hclk > allowed) {
    warn_once(CFGR | 2, std::format("HCLK is {} Hz with {} flash wait states: too few for more than {} MHz", rates_.hclk,
                                    flash_->wait_states(), allowed / 1'000'000));
  }
}

uint64_t Rcc::bus_rate(Gate::Bus bus) const {
  switch (bus) {
    case Gate::Bus::Apb1: return rates_.pclk1;
    case Gate::Bus::Apb2: return rates_.pclk2;
    default: return rates_.hclk;
  }
}

uint64_t Rcc::timer_rate(Gate::Bus bus) const { return bus == Gate::Bus::Apb1 ? rates_.timer1 : rates_.timer2; }

// ── Clients ───────────────────────────────────────────────────────────

uint32_t Rcc::enable_register(Gate::Bus bus) const {
  switch (bus) {
    case Gate::Bus::Ahb1: return reg_(AHB1ENR);
    case Gate::Bus::Ahb2: return reg_(AHB2ENR);
    case Gate::Bus::Ahb3: return reg_(AHB3ENR);
    case Gate::Bus::Apb1: return reg_(APB1ENR);
    case Gate::Bus::Apb2: return reg_(APB2ENR);
    case Gate::Bus::None: break;
  }
  return ~0u;
}

void Rcc::set_client_clock(Model& client) {
  const Gate& gate = client.clock_gate();
  const bool on = gate.bit < 0 || (enable_register(gate.bus) & bit(static_cast<unsigned>(gate.bit))) != 0;
  client.set_clock(on ? client.input_rate(*this) : 0);
}

void Rcc::reset_clients(Gate::Bus bus, uint32_t rising) {
  for (Model* client : clients_) {
    const Gate& gate = client->reset_gate();
    if (gate.bus == bus && gate.bit >= 0 && (rising & bit(static_cast<unsigned>(gate.bit))) != 0) client->reset();
  }
}

void Rcc::on_state(StateIo& io) {
  for (Oscillator& o : oscillators_) io(o.on, o.ready, o.ready_at);
  io(lsi_forced_, rates_, cause_);
}

}  // namespace costar::target::stm32
