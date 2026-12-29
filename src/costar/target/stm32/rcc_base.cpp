#include "costar/target/stm32/rcc_base.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/pwr.hpp"

namespace costar::target::stm32 {

unsigned ahb_divisor(uint32_t field) {
  static constexpr unsigned kDivisors[] = {2, 4, 8, 16, 64, 128, 256, 512};
  return field < 8 ? 1 : kDivisors[field - 8];
}

unsigned apb_divisor(uint32_t field) { return field < 4 ? 1 : 2u << (field - 4); }

Registers with_board_resets(const PeripheralSpec& spec, Registers registers) {
  for (Register& r : registers) {
    if (const int64_t reset = int_param(spec, "reset_" + r.name, -1); reset >= 0) r.reset = static_cast<uint32_t>(reset);
  }
  return registers;
}

RccBase::RccBase(Chip& chip, const PeripheralSpec& spec, Registers registers, Family family)
    : Rcc(chip, spec, with_board_resets(spec, std::move(registers))),
      hse_hz_(static_cast<uint64_t>(int_param(spec, "hse_hz", 8'000'000))),
      lse_hz_(static_cast<uint64_t>(int_param(spec, "lse_hz", 32'768))),
      lsi_hz_(static_cast<uint64_t>(int_param(spec, "lsi_hz", family.lsi_hz))),
      family_(std::move(family)),
      startup_(family_.startup),
      hclk_max_(static_cast<uint64_t>(int_param(spec, "max_hclk_mhz", family_.max_hclk_mhz)) * 1'000'000),
      hz_per_wait_state_(static_cast<uint64_t>(int_param(spec, "mhz_per_wait_state", family_.mhz_per_wait_state)) * 1'000'000),
      stop2_parts_(words(text_param(spec, "stop2", ""))) {
  for (const Choice& choice : family_.choices) {
    if (!has(choice.reg)) throw std::logic_error(std::format("{}: no register at 0x{:x} for the clock of {}", name(), choice.reg, choice.part));
  }
  startup_[Lse] = microseconds(static_cast<uint64_t>(int_param(spec, "lse_startup_us", 2'000)));
}

void RccBase::connect() {
  flash_ = part<Flash>("flash");
  pwr_ = part<Pwr>("pwr");
}

void RccBase::on_state(StateIo& io) {
  for (Oscillator& o : oscillators_) io(o.on, o.ready, o.ready_at);
  io(lsi_forced_, rates_, cause_, resetting_, mode_);
}

// ── Gates and choices ─────────────────────────────────────────────────

bool RccBase::gate_set(const Gate& gate) const {
  if (gate.bit < 0) return true;
  const auto bus = std::ranges::find(family_.buses, gate.bus, &BusRegisters::bus);
  return bus == family_.buses.end() || (reg_(bus->enable) & bit(static_cast<unsigned>(gate.bit))) != 0;
}

bool RccBase::gate_open(const Gate& gate) const { return gate_set(gate) && (awake() || gate.bus == Gate::Bus::None); }

bool RccBase::write_common_register(uint32_t reg, uint32_t value) {
  for (const BusRegisters& bus : family_.buses) {
    if (reg == bus.enable) {
      reg_(reg) = value;
      tell_clients();
      return true;
    }
    if (reg == bus.reset) {
      const uint32_t rising = value & ~reg_(reg);
      reg_(reg) = value;
      reset_clients(bus.bus, rising);
      return true;
    }
  }
  // A register with other settings too is the family's.
  if (std::ranges::find(family_.choices, reg, &Choice::reg) == family_.choices.end()) return false;
  reg_(reg) = value;
  update();
  return true;
}

// What the chip's mode lets the part work with, while the buses stand still.
WorksInStop RccBase::works_in_stop(const Model& part) const {
  const InMode::Parts parts = in_mode().parts;
  const bool may = parts == InMode::Parts::All || (parts == InMode::Parts::Some && std::ranges::find(stop2_parts_, part.name()) != stop2_parts_.end());
  const auto kind = std::ranges::find_if(kWorkInStop, [&](const WorksInStop& one) { return part.name().starts_with(one.kind); });
  return may && kind != kWorkInStop.end() ? *kind : WorksInStop{};
}

bool RccBase::counts_outside(const Model& part) const {
  return gate_set(part.clock_gate()) && (awake() || works_in_stop(part).outside);
}

uint64_t RccBase::kernel_rate(const Model& part) const {
  const auto listed = [&part](const std::vector<std::string>& names) { return std::ranges::find(names, part.name()) != names.end(); };
  const auto choice = std::ranges::find(family_.choices, part.name(), &Choice::part);
  uint64_t rate = 0;
  if (choice != family_.choices.end()) {
    rate = rate_of(choice->clocks[bits(reg_(choice->reg), choice->low, choice->width)], part);
  } else if (listed(family_.on_bus)) {
    rate = rate_of(Clock::Bus, part);
  } else {
    rate = awake() ? other_rate(part) : 0;
  }
  return gate_set(part.clock_gate()) ? rate : 0;
}

uint64_t RccBase::rate_of(Clock clock, const Model& part) const {
  if (!awake()) {
    const uint8_t clocks = works_in_stop(part).clocks & in_mode().clocks;
    if (clock == Clock::Lse && (clocks & InMode::kLse) != 0) return running_lse();
    if (clock == Clock::Lsi && (clocks & InMode::kLsi) != 0) return running_lsi();
    if (clock == Clock::Hsi && (clocks & InMode::kHsiAsked) != 0) return hsi_hz();
    return 0;
  }
  switch (clock) {
    case Clock::Lse: return running_lse();
    case Clock::Lsi: return running_lsi();
    case Clock::Hsi: return running(Hsi, hsi_hz());
    case Clock::Bus: return bus_rate(part.clock_gate().bus);
    case Clock::TimesTwo: return timer_rate(part.clock_gate().bus);
    case Clock::Sysclk: return rates_.sysclk;
    case Clock::Hclk: return rates_.hclk;
    case Clock::Hse: return running(Hse, hse_hz_);
    case Clock::Clk48: return rates_.clk48;
    case Clock::Hsi14: return running(Hsi14, 14'000'000);
    case Clock::Hsi48: return running(Hsi48, 48'000'000);
    case Clock::PllP: return rates_.pll_p;
    case Clock::PllQ: return rates_.pll_q;
    case Clock::Sai1Q: return rates_.sai1_q;
    case Clock::Sai1R: return rates_.sai1_r;
    case Clock::Sai2R: return rates_.sai2_r;
    default: return 0;
  }
}

// Drivers write the same bits again while the PLL runs, which is harmless.
void RccBase::write_pll_setting(uint32_t reg, uint32_t value, bool running) {
  if (!running) {
    reg_(reg) = value;
  } else if (value != reg_(reg)) {
    warn_once(reg | 2, register_name(reg) + " is written while the PLL is on: ignored");
  }
}

// ── Resets ────────────────────────────────────────────────────────────

void RccBase::reset_chip(ResetCause cause) {
  cause_ = cause_flags(cause);
  resetting_ = true;
  chip_.request_reset();
}

void RccBase::reset_pin_low() {
  cause_ = cause_flags(ResetCause::Pin);
  resetting_ = true;
}

uint32_t RccBase::status_after_reset(uint32_t status, uint32_t flags) {
  const uint32_t cause = std::exchange(resetting_, false) ? std::exchange(cause_, 0) : cause_flags(ResetCause::Software);
  return mode_ == Mode::Shutdown ? cause : (status & flags) | cause;
}

bool RccBase::may_write_backup_domain(uint32_t reg) {
  if (pwr_ == nullptr || pwr_->backup_writable()) return true;
  warn_once(reg | 2, register_name(reg) + " is written while the backup domain is protected (PWR's DBP): ignored");
  return false;
}

void RccBase::reset_backup_domain() {
  for (const char* name : {"rtc", "tamp", "bkp"}) {
    if (auto* model = part<Model>(name)) model->backup_domain_reset();
  }
}

// ── Oscillators ───────────────────────────────────────────────────────

void RccBase::restart_oscillators() {
  const Oscillator lse = oscillators_[Lse], lsi = oscillators_[Lsi];
  oscillators_ = {};
  oscillators_[family_.first] = {.on = true, .ready = true};
  lsi_forced_ = false;
  if (!power_on()) {
    oscillators_[Lse] = lse;
    if (wants_lsi()) oscillators_[Lsi] = lsi.on ? lsi : Oscillator{.on = true, .ready_at = time_add(chip_.now(), startup_[Lsi])};
  }
  if (!awake()) rates_ = {};  // the core has to hear its clock again
  mode_ = Mode::Run;
  schedule_next();
}

void RccBase::force_lsi() {
  lsi_forced_ = true;
  follow_lsi();
}

void RccBase::switch_hse(bool on) {
  if (on && hse_hz_ == 0) warn_once(3, "HSE is switched on, but the board has none");
  switch_on(Hse, on && hse_hz_ != 0);
}

void RccBase::switch_lse(bool on) {
  if (on && lse_hz_ == 0) warn_once(4, "LSE is switched on, but the board has none");
  switch_on(Lse, on && lse_hz_ != 0);
}

void RccBase::switch_on(Source source, bool on) {
  Oscillator& o = oscillators_[source];
  if (o.on == on) return;
  o = {.on = on, .ready = false, .ready_at = on ? time_add(chip_.now(), startup_[source]) : kNever};
  schedule_next();
  update();
}

void RccBase::schedule_next() {
  Time next = kNever;
  for (const Oscillator& o : oscillators_) next = std::min(next, o.ready_at);
  chip_.schedule(*this, next);
}

void RccBase::on_time() {
  for (size_t i = 0; i < kSources; ++i) {
    Oscillator& o = oscillators_[i];
    if (o.ready_at > chip_.now()) continue;
    o.ready_at = kNever;
    o.ready = true;
    became_ready(static_cast<Source>(i));
  }
  schedule_next();
  update();
}

// ── Modes ─────────────────────────────────────────────────────────────

bool RccBase::goes_on(Source source) const {
  switch (source) {
    case Hsi: return in_mode().has(InMode::kHsi);
    case Hse: return in_mode().has(InMode::kHse);
    case Msi: return in_mode().has(InMode::kMsi);
    case Lsi: return in_mode().has(InMode::kLsi);
    case Lse: return in_mode().has(InMode::kLse);
    default: return in_mode().has(InMode::kPlls);
  }
}

void RccBase::enter(Mode mode) {
  mode_ = mode;
  for (size_t i = 0; i < kSources; ++i) {
    if (!goes_on(static_cast<Source>(i))) oscillators_[i] = {};
  }
  schedule_next();
  chip_.set_core_clock(0);
  update();
}

void RccBase::resume() {
  if (awake()) return;
  mode_ = Mode::Run;
  select_wakeup_clock();
  rates_ = {};  // so that update() tells the core its clock
  update();
}

void RccBase::power_off_parts() {
  // First EXTI: what the pins do as their ports lose their power is no edge.
  if (Exti* exti = part<Exti>("exti")) exti->reset();
  for (Model* client : clients()) {
    const bool goes_on = client == this || client == pwr_ || client == flash_ || (client->name() == "iwdg" && in_mode().wakes_by(InMode::kWatchdog));
    if (!goes_on) client->reset();
  }
  if (flash_ != nullptr) flash_->lose_power();
}

uint64_t RccBase::watchdog_clock() const {
  if (!in_mode().wakes_by(InMode::kWatchdog)) return 0;
  const bool is_frozen = flash_ != nullptr && !awake() && flash_->low_power().freezes_watchdog(mode_);
  return is_frozen ? 0 : lsi_hz_;
}

// ── Rates ─────────────────────────────────────────────────────────────

uint64_t RccBase::bus_rate(Gate::Bus bus) const {
  switch (bus) {
    case Gate::Bus::Apb1: case Gate::Bus::Apb1High: return rates_.pclk1;
    case Gate::Bus::Apb2: return rates_.pclk2;
    default: return rates_.hclk;
  }
}

void RccBase::update() {
  if (!awake()) {
    rates_.rtc = compute().rtc;
    return tell_clients();
  }
  follow_switch();
  const uint64_t hclk_before = rates_.hclk;
  rates_ = compute();
  if (rates_.hclk != hclk_before) {
    chip_.set_core_clock(rates_.hclk);
    if (rates_.hclk > hclk_max_) {
      warn_once(1, std::format("HCLK is {} Hz: at most {} MHz is allowed", rates_.hclk, hclk_max_ / 1'000'000));
    }
    check_flash_speed();
  }
  tell_clients();
}

void RccBase::check_flash_speed() {
  if (flash_ == nullptr) return;
  const uint64_t allowed = hz_per_wait_state_ * (flash_->wait_states() + 1);
  if (rates_.hclk > allowed) {
    warn_once(2, std::format("HCLK is {} Hz with {} flash wait states: too few for more than {} MHz", rates_.hclk,
                             flash_->wait_states(), allowed / 1'000'000));
  }
}

}  // namespace costar::target::stm32
