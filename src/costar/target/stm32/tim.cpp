#include "costar/target/stm32/tim.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <format>
#include <stdexcept>
#include <utility>

#include "costar/target/stm32/rcc.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR1 = 0x00, CR2 = 0x04, SMCR = 0x08, DIER = 0x0C, SR = 0x10, EGR = 0x14, CCMR1 = 0x18, CCMR2 = 0x1C, CCER = 0x20,
  CNT = 0x24, PSC = 0x28, ARR = 0x2C, RCR = 0x30, CCR1 = 0x34, CCR4 = 0x40, BDTR = 0x44, DCR = 0x48, DMAR = 0x4C, OR = 0x50, AF1 = 0x60, AF2 = 0x64,
};

// CR1
constexpr uint32_t kOn = bit(0), kNoUpdates = bit(1), kOnlyOverflows = bit(2), kOnePulse = bit(3), kDown = bit(4),
                   kReloadPreload = bit(7), kUpdateInCount = bit(11);
// CR2
constexpr uint32_t kCommutationPreload = bit(0), kTriggerCommutates = bit(2), kDmaOnUpdate = bit(3), kHallInput = bit(7);
// SMCR
constexpr uint32_t kExternalClock2 = bit(14), kExternalInverted = bit(15);
enum SlaveMode : uint32_t { kEncoder1 = 1, kEncoder2 = 2, kEncoder3 = 3, kReset = 4, kGated = 5, kStart = 6, kCount = 7, kResetStart = 8 };
// SR, and DIER's interrupt enables; its DMA enables are 8 bits higher.
constexpr uint32_t kUpdate = bit(0), kCommutation = bit(5), kTrigger = bit(6), kBreak = bit(7);
constexpr uint32_t kCaptures = 0x1E;
constexpr uint32_t flag_of(unsigned channel) { return bit(channel < 4 ? channel + 1 : channel + 12); }
constexpr uint32_t overcapture_of(unsigned channel) { return bit(channel + 9); }
// BDTR
constexpr uint32_t kBreakOn = bit(12), kBreakActiveHigh = bit(13), kAutomaticOutput = bit(14), kMainOutput = bit(15);
// Output compare modes
enum OutputMode : uint32_t { kFrozen, kSetOnMatch, kClearOnMatch, kToggle, kForceLow, kForceHigh, kPwm1, kPwm2 };
// DMA lines
constexpr unsigned kUpdateDma = 0, kCommutationDma = 5, kTriggerDma = 6;
constexpr std::array<Trigger, 2> kTriggerOutputs = {Trigger::Output, Trigger::Output2};

std::string layout_of(const PeripheralSpec& spec) {
  static constexpr std::string_view kLayouts[] = {"f4", "l0", "f3", "l4", "wb", "g0", "g4", "f746", "f767", "h7"};
  std::string layout = text_param(spec, "layout", "f4");
  if (std::ranges::find(kLayouts, layout) == std::end(kLayouts)) {
    throw std::invalid_argument(spec.name + ": layout must be f4, l0, f3, l4, wb, g0, g4, f746, f767 or h7");
  }
  return layout;
}

// Channels 5 and 6 of an advanced timer: they compare, but have no pin.
struct InnerChannels {
  uint32_t mode, compare5, compare6;  // CCMR3, CCR5, CCR6; CCMR3 is 0 without them
};
InnerChannels inner_channels(const PeripheralSpec& spec) {
  const std::string layout = layout_of(spec);
  const bool exist = flag_param(spec, "advanced", false) && int_param(spec, "channels", 4) == 4 && layout != "f4" && layout != "l0";
  if (!exist) return {};
  return layout == "g4" ? InnerChannels{0x50, 0x48, 0x4C} : InnerChannels{0x54, 0x58, 0x5C};
}

// The F7's timers have the later ones' channels and modes, but choose inputs as the F4's do.
bool is_f7(const std::string& layout) { return layout == "f746" || layout == "f767"; }

// The register that chooses what an input is connected to.
uint32_t selection_register(const std::string& layout) {
  return layout == "g4" ? 0x5Cu : layout == "g0" || layout == "h7" ? 0x68u : uint32_t{OR};
}

// The registers that the families after the F4 add.
void add_extensions(Registers& all, const PeripheralSpec& spec, int64_t channels, bool advanced) {
  const std::string layout = layout_of(spec);
  if (layout == "f4" || channels == 0) return;
  if (layout == "l0") {
    if (channels >= 2) all.push_back({OR, "OR"});
    return;
  }
  const bool is_g4 = layout == "g4";
  if (const InnerChannels inner = inner_channels(spec); inner.mode != 0) {
    all.push_back({inner.mode, "CCMR3"});
    all.push_back({inner.compare5, "CCR5"});
    all.push_back({inner.compare6, "CCR6"});
  }
  if (is_f7(layout)) {
    if (layout == "f767" && advanced) {
      all.push_back({AF1, "AF1", 1});
      all.push_back({AF2, "AF2", 1});
    }
    return;
  }
  // The F3's option register is for TIM16's input and the external triggers of the large ones.
  const bool has_selection = layout != "f3" || !text_param(spec, "clock_inputs", "").empty() || (advanced && channels == 4);
  if (has_selection) all.push_back({selection_register(layout), layout == "l4" ? "OR1" : selection_register(layout) == OR ? "OR" : "TISEL"});
  if (layout == "f3") return;
  const uint32_t break_input = advanced ? 1 : 0;
  if (advanced || channels == 4) all.push_back({AF1, layout == "l4" ? "OR2" : "AF1", break_input});
  if (advanced && channels == 4) all.push_back({AF2, layout == "l4" ? "OR3" : "AF2", break_input});
  if (is_g4) {
    if (advanced) all.push_back({0x54, "DTR2"});
    if (channels == 4) all.push_back({0x58, "ECR"});
    if (channels == 1) all.push_back({0x68, "OR"});
  } else if (layout == "g0" && channels == 4) {
    all.push_back({OR, "OR1"});
  }
}

Registers table(const PeripheralSpec& spec) {
  const auto channels = int_param(spec, "channels", 4);
  const bool wide = int_param(spec, "bits", 16) == 32;
  const bool advanced = flag_param(spec, "advanced", false);
  Registers all = {{CR1, "CR1"}, {DIER, "DIER"}, {SR, "SR"}, {EGR, "EGR"}, {CNT, "CNT"}, {PSC, "PSC"},
                   {ARR, "ARR", wide ? 0xFFFF'FFFFu : 0xFFFFu}};
  const bool has_control2 = advanced || channels == 0 || channels == 4 || (channels == 2 && !is_f7(layout_of(spec)));
  if (has_control2) all.push_back({CR2, "CR2"});
  if (channels >= 2) all.push_back({SMCR, "SMCR"});
  if (channels >= 1) {
    all.push_back({CCMR1, "CCMR1"});
    all.push_back({CCER, "CCER"});
    for (uint32_t c = 0; c < channels; ++c) all.push_back({CCR1 + 4 * c, std::format("CCR{}", c + 1)});
  }
  if (channels == 4) all.push_back({CCMR2, "CCMR2"});
  if (channels == 4 || advanced) {
    const bool is_g4 = layout_of(spec) == "g4";
    all.push_back({is_g4 ? 0x3DCu : DCR, "DCR"});
    all.push_back({is_g4 ? 0x3E0u : DMAR, "DMAR"});
  }
  if (advanced) {
    all.push_back({RCR, "RCR"});
    all.push_back({BDTR, "BDTR"});
  }
  if (!text_param(spec, "remap", "").empty()) all.push_back({OR, "OR"});
  add_extensions(all, spec, channels, advanced);
  return all;
}

}  // namespace

Timer::Timer(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec, table(spec)),
      channels_(static_cast<unsigned>(int_param(spec, "channels", 4))),
      compares_(inner_channels(spec).mode != 0 ? 6 : channels_),
      max_(int_param(spec, "bits", 16) == 32 ? 0xFFFF'FFFFu : 0xFFFFu),
      advanced_(flag_param(spec, "advanced", false)),
      remap_(text_param(spec, "remap", "")),
      selects_inputs_(layout_of(spec) != "f4" && !is_f7(layout_of(spec))),
      extended_(layout_of(spec) != "f4" && layout_of(spec) != "l0"),
      long_triggers_(layout_of(spec) == "g0" || layout_of(spec) == "g4" || layout_of(spec) == "h7"),
      ccmr3_(inner_channels(spec).mode),
      ccr_{CCR1, CCR1 + 4, CCR1 + 8, CCR4, inner_channels(spec).compare5, inner_channels(spec).compare6},
      dcr_(layout_of(spec) == "g4" ? 0x3DCu : uint32_t{DCR}),
      dmar_(layout_of(spec) == "g4" ? 0x3E0u : uint32_t{DMAR}),
      selection_(selection_register(layout_of(spec))),
      selection_bit_(static_cast<unsigned>(int_param(spec, "clock_input_bit", 0))),
      trigger_names_(words(text_param(spec, "triggers", ""))) {
  if (channels_ > 4 || channels_ == 3) throw std::invalid_argument(name() + ": channels must be 0, 1, 2 or 4");
  if (!remap_.empty() && remap_ != "itr1" && remap_ != "ti4" && remap_ != "ti1") {
    throw std::invalid_argument(name() + ": remap must be itr1, ti4 or ti1");
  }
  if (trigger_names_.size() > (long_triggers_ ? triggers_.size() : 4)) throw std::invalid_argument(name() + ": too many triggers");
  for (const std::string& input : words(text_param(spec, "clock_inputs", ""))) {
    static constexpr std::string_view kClocks[] = {"lsi", "lse", "msi", "hse"};
    const bool is_known = input.size() == 5 && input[0] >= '1' && input[0] <= '7' && input[1] == ':' &&
                          std::ranges::find(kClocks, std::string_view(input).substr(2)) != std::end(kClocks);
    if (!is_known) throw std::invalid_argument(name() + ": clock_inputs is written \"1:lsi 2:lse 4:msi 5:hse\"");
    clock_inputs_[static_cast<size_t>(input[0] - '0')] = input.substr(2);
  }
}

void Timer::connect() {
  static constexpr const char* kLines[] = {"up", "ch1", "ch2", "ch3", "ch4", "com", "trig"};
  for (size_t i = 0; i < dma_.size(); ++i) dma_[i].connect(chip_, name() + "_" + kLines[i]);
  for (size_t i = 0; i < trigger_names_.size(); ++i) {
    if (trigger_names_[i] != "-") triggers_[i] = part<Timer>(trigger_names_[i]);
    if (triggers_[i] != nullptr) triggers_[i]->add_listener(*this);
  }
}

uint64_t Timer::input_rate(const Rcc& rcc) const { return rcc.timer_rate(clock_gate().bus); }

std::vector<DeviceSpec> Timer::devices() const {
  if (channels_ == 0) return {};
  return {{.name = name(), .kind = DeviceKind::Registers}};
}

void Timer::on_reset() {
  count_ = 0;
  prescaler_ = 0;
  reload_ = max_;
  compare_ = {};
  repetitions_ = 0;
  references_ = followed_ = 0;
  commutated_enables_ = 0;
  commutated_modes_ = {};
  trigger_levels_ = {};
  gate_ = false;
  captures_ = {};
  burst_left_ = burst_index_ = 0;
  syncing_ = false;
  input_clock_ = {};
  input_due_ = kNever;
  restart_clock();
  ticks_ = 0;
  for (DmaRequest& line : dma_) line.reset();
  show_outputs();
}

// Its trigger outputs fall, for those that go on.
void Timer::before_reset_alone() {
  for (unsigned n = 0; n < kTriggerOutputs.size(); ++n) set_trigger_level(n, false);
}

void Timer::on_state(StateIo& io) {
  for (DmaRequest& line : dma_) line.state(io);
  io(clock_, ticks_, count_, prescaler_, reload_, compare_, repetitions_, references_, followed_, commutated_enables_,
     commutated_modes_, trigger_levels_, gate_, pins_, inputs_, etr_pin_, etr_, break_, captures_, position_, shown_, burst_line_, burst_left_, burst_index_, syncing_,
     input_clock_, input_due_);
}

// ── Registers ─────────────────────────────────────────────────────────

uint32_t Timer::shown_count(uint32_t count) const {
  if ((reg_(CR1) & kUpdateInCount) == 0) return count;
  return (count & ~bit(31)) | (reg_(SR) & kUpdate) << 31;
}

uint32_t Timer::value(uint32_t reg) const {
  // As of the last event; on_read() brings the counter up to date first.
  if (reg == CNT) return shown_count(count_);
  if (reg == EGR || reg == dmar_) return 0;
  return reg_(reg);
}

// The registers change at the counter's next event; the counter, at every count.
std::optional<Time> Timer::steady_until(uint32_t reg) const {
  const bool captured = reg >= CCR1 && reg <= CCR4 && capture_source((reg - CCR1) / 4) != 0;
  if (reg == dmar_ || captured) return std::nullopt;
  if (!counts_clock()) return kNever;
  const uint64_t counts = counts_since_sync(), to_event = counts_to(kAllEvents);
  if (counts >= to_event) return std::nullopt;  // it has come, but nobody has looked
  const uint64_t next = reg == CNT ? counts + 1 : to_event;
  return clock_.at(static_cast<uint64_t>(ticks_ + static_cast<int64_t>(next * (uint64_t{prescaler_} + 1))));
}

uint32_t Timer::steady_value(uint32_t reg) const {
  if (reg != CNT || !counts_clock()) return value(reg);
  const auto counts = static_cast<uint32_t>(counts_since_sync());
  return shown_count(down() ? count_ - counts : count_ + counts);
}

uint32_t Timer::on_read(uint32_t reg) {
  sync();
  if (reg == dmar_) {
    const uint32_t offset = 4 * (bits(reg_(dcr_), 0, 5) + burst_index_);
    const uint32_t result = has(offset) && offset != dmar_ ? on_read(offset) : 0;
    continue_burst();
    return result;
  }
  const uint32_t result = value(reg);
  if (reg >= CCR1 && reg <= CCR4) {
    const unsigned channel = (reg - CCR1) / 4;
    if (capture_source(channel) != 0) {
      reg_(SR) &= ~flag_of(channel);
      update_interrupts();
    }
  }
  return result;
}

void Timer::on_write(uint32_t reg, uint32_t value) {
  // These say which of its masters' triggers it listens to.
  const bool listens = reg == SMCR || reg == DIER || reg == CCMR1 || reg == CCMR2 || reg == dmar_;
  const auto masters = [&](void (Timer::*tell)()) {
    for (Timer* master : triggers_) {
      if (listens && master != nullptr) (master->*tell)();
    }
  };
  masters(&Timer::listeners_change);
  sync();
  write_register(reg, value);
  masters(&Timer::listeners_changed);
  show_outputs();
  update_interrupts();
  reschedule();
}

void Timer::write_register(uint32_t reg, uint32_t value) {
  switch (reg) {
    case CR1: return write_control(value);
    case CR2:
      if (!commutation_preloaded()) load_commutation();
      if (extended_ && bits(value, 20, 4) > 7) return unsupported("a second trigger output from channels 5, 6 or two channels (CR2.MMS2)");
      reg_(CR2) = value;
      return edge(0, ti1());
    case SMCR: return write_slave_mode(value);
    case SR: reg_(SR) &= value; return;
    case EGR: return write_events(value);
    case CCMR1: case CCMR2: {
      for (const uint32_t channel : {bits(value, 0, 8), bits(value, 8, 8)}) {
        const bool is_output = (channel & 3) == 0;
        if (is_output && (channel & 0x80) != 0) return unsupported("clearing OCxREF from ETRF (OCxCE)");
      }
      if (extended_ && (value & (bit(16) | bit(24))) != 0) return unsupported("output modes above PWM mode 2 (OCxM)");
      reg_(reg) = value;
      return;
    }
    case OR:
      if (remap_.empty()) break;
      if (remap_ == "itr1" && bits(value, 10, 2) != 0) return unsupported("a trigger from Ethernet or USB (OR.ITR1_RMP)");
      if (remap_ == "ti4" && bits(value, 6, 2) == 3) return unsupported("capturing the RTC's wake-up (OR.TI4_RMP)");
      reg_(OR) = value;
      return connect_input_clock();
    case CNT: count_ = value & max_; return;
    case PSC: reg_(PSC) = value & 0xFFFF; return;
    case ARR:
      reg_(ARR) = value & max_;
      if ((reg_(CR1) & kReloadPreload) == 0) reload_ = reg_(ARR);
      return;
    default: break;
  }
  if (reg == dmar_) {
    const uint32_t offset = 4 * (bits(reg_(dcr_), 0, 5) + burst_index_);
    if (has(offset) && offset != dmar_) write_register(offset, value);
    return continue_burst();
  }
  if (reg == selection_ && selects_inputs_) return select_inputs(value);
  for (unsigned c = 0; c < compares_; ++c) {
    if (reg != ccr_[c]) continue;
    if (capture_source(c) != 0) return;  // read-only
    if (c == 4 && bits(value, 29, 3) != 0) return unsupported("combining channel 5 with the outputs (CCR5.GC5C1 to GC5C3)");
    reg_(reg) = value & max_;
    if (!compare_preloaded(c)) compare_[c] = reg_(reg);
    return;
  }
  reg_(reg) = value;
}

// TISEL, or the OR of the families without: 0 connects every input to its pin.
void Timer::select_inputs(uint32_t value) {
  const uint32_t selected = bits(value, selection_bit_, 3);
  const uint32_t others = value & ~(7u << selection_bit_);
  if (others != 0 || (selected != 0 && clock_inputs_[selected].empty())) {
    return unsupported(std::format("connecting an input to another part ({} = {:#x})", register_name(selection_), value));
  }
  reg_(selection_) = value;
  connect_input_clock();
}

void Timer::write_control(uint32_t value) {
  const uint32_t before = reg_(CR1);
  reg_(CR1) = value & (extended_ ? 0x3FF | kUpdateInCount : 0x3FF);
  if (centre_aligned()) reg_(CR1) = (reg_(CR1) & ~kDown) | (before & kDown);  // the hardware's
  const bool on = (value & kOn) != 0;
  if (on == ((before & kOn) != 0)) return;
  reg_(CR1) = (reg_(CR1) & ~kOn) | (before & kOn);
  enable_counter(on);
}

void Timer::write_events(uint32_t value) {
  if ((value & kUpdate) != 0) start_again();
  for (unsigned c = 0; c < channels_; ++c) {
    if ((value & flag_of(c)) == 0) continue;
    if (capture_source(c) != 0) {
      capture(c);
    } else {
      drive_reference(c);
      compare_event(c);
    }
  }
  if ((value & kCommutation) != 0 && advanced_) commutate();
  if ((value & kTrigger) != 0) raise(kTrigger);
  if ((value & kBreak) != 0 && advanced_) break_outputs();
}

void Timer::write_slave_mode(uint32_t value) {
  restart_clock();
  reg_(SMCR) = value;
  if (slave_mode() > kResetStart) return unsupported(std::format("slave mode {} (SMCR.SMS)", slave_mode()));
  const uint32_t selected = selected_trigger();
  if (slave_mode() == kGated) {
    const Timer* leader = master(selected);
    gate_ = leader != nullptr ? leader->trigger_levels_[0] : selected == 5 ? active_level(0) : selected == 6 ? active_level(1)
            : selected == 7 ? etr_ != ((value & kExternalInverted) != 0) : false;
  }
  if (slave_mode() != 0 || (value & kExternalClock2) != 0) {
    const bool internal = selected < 4 || selected >= 8;
    if (internal && slave_mode() >= kReset && master(selected) == nullptr) {
      warn_once(SMCR | 1, std::format("follows ITR{}, which the board connects to nothing", selected < 4 ? selected : selected - 4));
    }
  }
}

// A DMA burst through DMAR visits the registers from DBA on, one request each.
void Timer::continue_burst() {
  if (burst_left_ == 0) {
    burst_index_ = 0;
    return;
  }
  --burst_left_;
  ++burst_index_;
  dma_[burst_line_].pulse();
}

// ── A clock at an input ───────────────────────────────────────────────

// OR can connect an oscillator to TI4 of TIM5 or TI1 of TIM11, so that firmware
// can measure it.
uint64_t Timer::input_clock_hz() const {
  if (rcc() == nullptr) return 0;
  if (selects_inputs_ && has(selection_)) {
    const std::string& clock = clock_inputs_[bits(reg_(selection_), selection_bit_, 3)];
    return clock == "lsi" ? rcc()->running_lsi() : clock == "lse" ? rcc()->running_lse()
           : clock == "msi" ? rcc()->running_msi() : clock == "hse" ? rcc()->hse_rtc() : 0;
  }
  if (!has(OR)) return 0;
  if (remap_ == "ti1") return bits(reg_(OR), 0, 2) == 2 ? rcc()->hse_rtc() : 0;
  if (remap_ != "ti4") return 0;
  switch (bits(reg_(OR), 6, 2)) {
    case 1: return rcc()->running_lsi();
    case 2: return rcc()->running_lse();
    default: return 0;
  }
}

void Timer::connect_input_clock() {
  const uint64_t hz = input_clock_hz();
  if (hz == input_clock_.hz) return;
  input_clock_ = {chip_.now(), hz};
  input_due_ = kNever;
}

// When the oscillator's next rising edge is captured, if it is.
Time Timer::next_input_edge() {
  const unsigned channel = clocked_input();
  const bool captured = works() && input_clock_.hz != 0 && capture_source(channel) == 1 && (reg_(CCER) >> 4 * channel & 1) != 0;
  if (!captured) return input_due_ = kNever;
  const bool is_known = input_due_ != kNever && input_due_ >= chip_.now();
  if (!is_known) input_due_ = input_clock_.at(input_clock_.ticks(chip_.now()) + 1);
  return input_due_;
}

unsigned Timer::clocked_input() const { return remap_ == "ti4" ? 3 : 0; }

void Timer::clocks_changed() {
  if (!has(OR) && !(selects_inputs_ && has(selection_))) return;
  connect_input_clock();
  reschedule();
}

// ── Counting ──────────────────────────────────────────────────────────

bool Timer::enabled() const { return (reg_(CR1) & kOn) != 0; }
bool Timer::down() const { return (reg_(CR1) & kDown) != 0; }
bool Timer::centre_aligned() const { return bits(reg_(CR1), 5, 2) != 0; }
uint32_t Timer::slave_mode() const {
  if (!has(SMCR)) return 0;
  return bits(reg_(SMCR), 0, 3) | (extended_ ? bits(reg_(SMCR), 16, 1) << 3 : 0);
}
// SMCR.TS: 0 to 3 and from 8 on are other timers.
uint32_t Timer::selected_trigger() const {
  return bits(reg_(SMCR), 4, 3) | (long_triggers_ ? bits(reg_(SMCR), 20, 2) << 3 : 0);
}
Timer* Timer::master(uint32_t selected) const {
  const uint32_t itr = selected < 4 ? selected : selected >= 8 ? selected - 4 : triggers_.size();
  return itr < triggers_.size() ? triggers_[itr] : nullptr;
}

// Whether time makes it count, rather than triggers or an encoder.
bool Timer::counts_clock() const {
  if (!enabled() || clock_.hz == 0 || reload_ == 0) return false;
  if (has(SMCR) && (reg_(SMCR) & kExternalClock2) != 0) return false;
  const uint32_t mode = slave_mode();
  return mode == 0 || mode == kReset || mode == kStart || mode == kResetStart || (mode == kGated && gate_);
}

uint64_t Timer::counts_since_sync() const {
  const auto now = static_cast<int64_t>(clock_.ticks(chip_.now()));
  return now <= ticks_ ? 0 : static_cast<uint64_t>(now - ticks_) / (uint64_t{prescaler_} + 1);
}

// Do everything that the time since the last call has caused.
void Timer::sync() {
  if (syncing_ || !counts_clock()) return;
  syncing_ = true;
  while (counts_clock()) {
    const uint64_t ticks_per_count = uint64_t{prescaler_} + 1;
    const uint64_t counts = counts_since_sync();
    if (counts == 0) break;
    // Nobody saw the periods in between, so only the last ones need their
    // events.  (Whole pairs, for channels that toggle, and whole repetitions.)
    const uint64_t unit = counts_per_period() * 2 * (has(RCR) ? reg_(RCR) + 1 : 1);
    const bool repeats = count_ <= reload_ && settled() && noticed() == 0 && (reg_(CR1) & kOnePulse) == 0;
    if (repeats && counts > 2 * unit) {
      ticks_ += static_cast<int64_t>((counts / unit - 1) * unit * ticks_per_count);
      continue;
    }
    const uint64_t taken = std::min(counts, counts_to(kAllEvents));
    ticks_ += static_cast<int64_t>(taken * ticks_per_count);
    step(taken);
  }
  syncing_ = false;
}

// Time counts from now on, with what the prescaler had already counted.
void Timer::restart_clock() {
  const int64_t rest = counts_clock() ? static_cast<int64_t>(clock_.ticks(chip_.now())) - ticks_ : -ticks_;
  const int64_t kept = std::clamp<int64_t>(rest, 0, prescaler_);
  clock_ = {chip_.now(), clock_hz()};
  ticks_ = -kept;
}

void Timer::on_clock() {
  sync();
  starts_ = clock_.hz == 0 && works();
  restart_clock();
  show_outputs();
  update_interrupts();
  reschedule();
}

void Timer::clocks_settled() {
  if (!std::exchange(starts_, false)) return;
  sync();
  see_inputs();
  show_outputs();
  update_interrupts();
  reschedule();
}

uint64_t Timer::counts_per_period() const { return centre_aligned() ? uint64_t{2} * reload_ : uint64_t{reload_} + 1; }

// Counts until the nearest of these events (the end of the count is always one).
uint64_t Timer::counts_to(uint32_t events) const {
  const bool beyond = count_ > reload_;  // ARR was lowered: on to the counter's maximum
  uint64_t nearest;
  if (down()) {
    nearest = centre_aligned() ? std::max<uint64_t>(count_, 1) : uint64_t{count_} + 1;
  } else if (beyond) {
    nearest = uint64_t{max_} - count_ + 1;
  } else {
    nearest = centre_aligned() ? std::max<uint64_t>(uint64_t{reload_} - count_, 1) : uint64_t{reload_} - count_ + 1;
  }
  for (unsigned c = 0; c < compares_; ++c) {
    if ((events & flag_of(c)) == 0 || capture_source(c) != 0) continue;
    const uint32_t target = compare_[c];
    if (!down() && target > count_) nearest = std::min(nearest, uint64_t{target} - count_);
    if (down() && target < count_) nearest = std::min(nearest, uint64_t{count_} - target);
  }
  return nearest;
}

// Which matches cause a channel's compare event, with its flag (RM0410 fig. 226, and the same in the other manuals):
//
//   CR1.CMS             CCR = 0   between   CCR = ARR   CCR > ARR
//   0 (edge-aligned)    once a period, there            at its end
//   1                   never     down      at the top  at the top
//   2                   bottom    up        never       at the top
//   3                   bottom    both      at the top  at the top
//
// So the top belongs to the way down, and the bottom to the way up: DIR has turned by then.
// CMS says nothing of OCxREF, which acts on every match (compare).
bool Timer::flags_matches() const {
  const uint32_t centre = bits(reg_(CR1), 5, 2);
  return centre == 0 || centre == 3 || (centre == 1) == down();
}

// Move the counter by at most counts_to(kAllEvents).
void Timer::step(uint64_t counts) {
  bool ended = false;
  if (centre_aligned()) {
    const uint64_t up = uint64_t{count_} + counts;
    count_ = static_cast<uint32_t>(down() ? count_ - std::min<uint64_t>(counts, count_) : std::min<uint64_t>(up, max_));
    ended = down() ? count_ == 0 : up == reload_ || up > max_;  // beyond a lowered ARR it turns at its maximum
  } else if (down()) {
    ended = counts > count_;
    count_ = ended ? reload_ : static_cast<uint32_t>(count_ - counts);
  } else {
    const uint64_t sum = uint64_t{count_} + counts;
    const bool wraps = count_ > reload_ ? sum > max_ : sum > reload_;
    ended = wraps && count_ <= reload_;
    count_ = wraps ? 0 : static_cast<uint32_t>(sum);
  }
  uint32_t overflown = 0;  // channels whose compare value the counter doesn't reach
  if (ended) {
    if (centre_aligned()) reg_(CR1) ^= kDown;
    const bool flags_unreached = !centre_aligned() || down();
    for (unsigned c = 0; c < compares_; ++c) overflown |= flags_unreached && compare_[c] > reload_ ? bit(c) : 0;
    end_of_count();
  }
  for (unsigned c = 0; c < compares_; ++c) {
    if (capture_source(c) == 0) compare(c, (overflown & bit(c)) != 0);
  }
  follow_trigger_levels();
}

void Timer::advance(uint64_t counts) {
  while (counts > 0) {
    const uint64_t taken = std::min(counts, counts_to(kAllEvents));
    counts -= taken;
    step(taken);
  }
}

// The events that something outside the counter reacts to.
uint32_t Timer::noticed() const {
  const uint32_t interrupts = reg_(DIER);
  uint32_t events = (interrupts | interrupts >> 8) & (kUpdate | kCaptures);
  for (unsigned n = 0; n < kTriggerOutputs.size(); ++n) {
    const uint32_t mode = master_mode(n);
    if (mode >= 2 && heard(kTriggerOutputs[n])) events |= mode == 2 ? kUpdate : kAllEvents;
  }
  for (unsigned c = 0; c < channels_; ++c) {
    if (heard(static_cast<Trigger>(static_cast<unsigned>(Trigger::Capture1) + c))) events |= flag_of(c);
    // An output that the next match turns on or off for good.
    const bool drives = capture_source(c) == 0 && (output_enables(c) & 5) != 0;
    const bool on = (references_ & bit(c)) != 0;
    if (drives && ((output_mode(c) == kSetOnMatch && !on) || (output_mode(c) == kClearOnMatch && on))) events |= flag_of(c);
  }
  if (drives_outputs() && !settled()) events |= kUpdate;  // the outputs will change
  return events;
}

void Timer::reschedule() {
  if (syncing_) return;  // sync()'s caller does it
  const uint32_t events = noticed();
  if (events == 0 || !counts_clock()) return chip_.schedule(*this, next_input_edge());
  const auto ticks = static_cast<int64_t>(counts_to(events) * (uint64_t{prescaler_} + 1)) + ticks_;
  chip_.schedule(*this, std::min(clock_.at(static_cast<uint64_t>(std::max<int64_t>(ticks, 0))), next_input_edge()));
}

void Timer::on_time() {
  sync();
  if (input_due_ <= chip_.now()) {
    input_due_ = kNever;
    edge(clocked_input(), true);
    edge(clocked_input(), false);
  }
  show_outputs();
  update_interrupts();
  reschedule();
}

void Timer::listeners_changed() {
  sync();
  reschedule();
}

// ── Events ────────────────────────────────────────────────────────────

void Timer::end_of_count() {
  if (repetitions_ > 0) {
    --repetitions_;
    return;
  }
  update_event(false);
}

void Timer::update_event(bool by_software) {
  if ((reg_(CR1) & kNoUpdates) != 0) return;
  prescaler_ = reg_(PSC);
  reload_ = reg_(ARR);
  for (unsigned c = 0; c < compares_; ++c) {
    if (capture_source(c) == 0) compare_[c] = reg_(ccr_[c]);
  }
  repetitions_ = has(RCR) ? bits(reg_(RCR), 0, extended_ && channels_ == 4 ? 16 : 8) : 0;
  if ((reg_(CR1) & kOnePulse) != 0 && !by_software) {
    enable_counter(false);
    ticks_ = 0;
  }
  if (advanced_ && (reg_(BDTR) & kAutomaticOutput) != 0 && !break_) reg_(BDTR) |= kMainOutput;
  if (by_software && (reg_(CR1) & kOnlyOverflows) != 0) return;
  raise(kUpdate);
  if (has(CR2) && (reg_(CR2) & kDmaOnUpdate) != 0) {
    for (unsigned c = 0; c < channels_; ++c) {
      if ((reg_(DIER) & flag_of(c) << 8) != 0) request_dma(c + 1);
    }
  }
  fire_outputs(2);
}

// EGR.UG, or a trigger in reset mode: the counter and prescaler begin again.
void Timer::start_again() {
  count_ = down() && !centre_aligned() ? reg_(ARR) : 0;
  ticks_ = static_cast<int64_t>(clock_.ticks(chip_.now()));
  update_event(true);
  fire_outputs(0);
}

// The counter has moved, or has ended without reaching the compare value.  Three things can
// come of it, each by a rule of its own:
//
//   OCxREF changes            at every match (OCxM)
//   the compare event: CCxIF  at the matches that CR1.CMS lets through, and at an end without one
//   its requests              with every such event, though CCxIF is still set (compare_event)
void Timer::compare(unsigned channel, bool unreached) {
  const bool matches = compare_[channel] == count_;
  if (matches && channel < channels_) drive_reference(channel);
  if (unreached || (matches && flags_matches())) compare_event(channel);
}

void Timer::drive_reference(unsigned channel) {
  const uint32_t mask = bit(channel);
  switch (output_mode(channel)) {
    case kSetOnMatch: references_ |= mask; break;
    case kClearOnMatch: references_ &= ~mask; break;
    case kToggle: references_ ^= mask; break;
    default: break;
  }
}

// DMA, the interrupt and the trigger outputs are requested by the event.
void Timer::compare_event(unsigned channel) {
  const uint32_t flag = flag_of(channel);
  reg_(SR) |= flag;
  if (channel >= channels_) return;  // 5 or 6, which cause no more than this
  const bool dma_with_update = has(CR2) && (reg_(CR2) & kDmaOnUpdate) != 0;
  if ((reg_(DIER) & flag << 8) != 0 && !dma_with_update) request_dma(channel + 1);
  update_interrupts();
  fire(static_cast<Trigger>(static_cast<unsigned>(Trigger::Capture1) + channel), kPulse);
  if (channel == 0) fire_outputs(3);
}

void Timer::raise(uint32_t flags) {
  reg_(SR) |= flags;
  const uint32_t dma = reg_(DIER) >> 8 & flags;
  if ((dma & kUpdate) != 0) request_dma(kUpdateDma);
  if ((dma & kCommutation) != 0) request_dma(kCommutationDma);
  if ((dma & kTrigger) != 0) request_dma(kTriggerDma);
  update_interrupts();
}

void Timer::request_dma(unsigned line) {
  burst_line_ = line;
  burst_left_ = has(dcr_) ? bits(reg_(dcr_), 8, 5) : 0;
  burst_index_ = 0;
  dma_[line].pulse();
}

void Timer::update_interrupts() {
  const uint32_t active = reg_(SR) & reg_(DIER) & 0xFF;
  if (irq_lines().size() == 2) set_irq(1, (active & kCaptures) != 0);
  if (irq_lines().size() < 4) return set_irq(0, (irq_lines().size() == 2 ? active & ~kCaptures : active) != 0);
  set_irq(0, (active & kBreak) != 0);
  set_irq(1, (active & kUpdate) != 0);
  set_irq(2, (active & (kTrigger | kCommutation)) != 0);
  set_irq(3, (active & kCaptures) != 0);
}

void Timer::enable_counter(bool on) {
  if (on == enabled()) return;
  restart_clock();
  reg_(CR1) ^= kOn;
  for (unsigned n = 0; n < kTriggerOutputs.size(); ++n) {
    if (master_mode(n) == 1) set_trigger_level(n, on);
  }
}

// CCxE, CCxNE and OCxM come into use, all at the same time.
void Timer::commutate() {
  load_commutation();
  raise(kCommutation);
}

void Timer::load_commutation() {
  commutated_enables_ = reg_(CCER);
  for (unsigned c = 0; c < channels_; ++c) commutated_modes_[c] = register_mode(c);
}

// A trigger output is a level when it is made from the counter's enable (1) or from OCxREF
// (4 on), whose changes are its edges.  The others are pulses (fire_outputs).
void Timer::follow_trigger_levels() {
  for (unsigned n = 0; n < kTriggerOutputs.size(); ++n) {
    const uint32_t mode = master_mode(n);
    const bool from_reference = mode >= 4 && mode - 4 < channels_;
    set_trigger_level(n, mode == 1 ? enabled() : from_reference && reference(mode - 4));
  }
}

void Timer::set_trigger_level(unsigned trigger_output, bool level) {
  if (level == trigger_levels_[trigger_output]) return;
  trigger_levels_[trigger_output] = level;
  fire(kTriggerOutputs[trigger_output], level ? kRisingEdge : kFallingEdge);
}

// What makes TRGO (CR2.MMS), or TRGO2 (MMS2).
uint32_t Timer::master_mode(unsigned trigger_output) const {
  if (!has(CR2)) return 0;
  if (trigger_output == 0) return bits(reg_(CR2), 4, 3);
  return extended_ && advanced_ && channels_ == 4 ? bits(reg_(CR2), 20, 4) : 0;
}

void Timer::fire_outputs(uint32_t mode) {
  if (!has(CR2)) return;
  for (unsigned n = 0; n < kTriggerOutputs.size(); ++n) {
    if (master_mode(n) == mode) fire(kTriggerOutputs[n], kPulse);
  }
}

// MOE goes also without a clock; the flag waits for it.
void Timer::break_outputs() {
  reg_(BDTR) &= ~kMainOutput;
  if (works()) raise(kBreak);
}

// ── Triggers ──────────────────────────────────────────────────────────

bool Timer::listens(const TriggerSource& source, Trigger what, unsigned) const {
  if (what != Trigger::Output || !has(SMCR)) return false;
  if (master(selected_trigger()) != &source) return false;
  bool captures = false;
  for (unsigned c = 0; c < channels_; ++c) captures |= capture_source(c) == 3;
  return slave_mode() >= kReset || captures || (reg_(DIER) & (kTrigger | kTrigger << 8)) != 0;
}

// The gate is open while the trigger is high; everything else happens as it rises.
void Timer::triggered(const TriggerSource&, Trigger, unsigned, Edges edges) {
  // Timers may trigger each other, which comes to an end if one of them needs no more.
  constexpr unsigned kMostNested = 8;
  if (nested_ == kMostNested) return unsupported("timers that trigger each other in a ring without end (SMCR.TS)");
  ++nested_;
  sync();
  const bool rises = (edges & kRisingEdge) != 0;
  if (slave_mode() == kGated) {
    if (rises) set_gate(true);
    if ((edges & kFallingEdge) != 0) set_gate(false);
  } else if (rises) {
    trigger_input();
  }
  show_outputs();
  reschedule();
  --nested_;
}

// A rising edge of the selected trigger.
void Timer::trigger_input() {
  for (unsigned c = 0; c < channels_; ++c) {
    if (capture_source(c) == 3) capture(c);
  }
  switch (slave_mode()) {
    case kReset: start_again(); break;
    case kStart: enable_counter(true); break;
    case kResetStart:
      start_again();
      enable_counter(true);
      break;
    case kCount:
      if (enabled() && reload_ != 0) advance(1);
      break;
    default: break;
  }
  if (commutation_preloaded() && (reg_(CR2) & kTriggerCommutates) != 0) commutate();
  raise(kTrigger);
}

void Timer::set_gate(bool open) {
  if (open == gate_) return;
  restart_clock();
  gate_ = open;
  raise(kTrigger);
}

// ── Inputs ────────────────────────────────────────────────────────────

void Timer::input(std::string_view, uint32_t reg, uint32_t value) {
  sync();
  const bool level = value != 0;
  if (reg >= 16 && reg < 16 + channels_) {
    const unsigned pin = reg - 16;
    pins_ = level ? pins_ | bit(pin) : pins_ & ~bit(pin);
    if (pin != 0) edge(pin, level);
    edge(0, ti1());
  } else if (reg == 20) {
    etr_pin_ = level;
    external_edge(level);
  } else if (reg == 21 && advanced_) {
    break_ = level == ((reg_(BDTR) & kBreakActiveHigh) != 0);
    if (break_ && (reg_(BDTR) & kBreakOn) != 0) break_outputs();
  } else if (reg == 22) {
    const auto turned = static_cast<int32_t>(value - position_);
    position_ = value;
    const uint32_t mode = slave_mode();
    if (works() && turned != 0 && mode >= kEncoder1 && mode <= kEncoder3 && enabled() && reload_ != 0) {
      reg_(CR1) = (reg_(CR1) & ~kDown) | (turned < 0 ? kDown : 0);
      advance(static_cast<uint64_t>(std::abs(int64_t{turned})));
    }
  }
  show_outputs();
  update_interrupts();
  reschedule();
}

void Timer::external_edge(bool level) {
  if (!works() || level == etr_ || !has(SMCR)) return;
  etr_ = level;
  const uint32_t control = reg_(SMCR);
  const bool active = level != ((control & kExternalInverted) != 0);
  if ((control & kExternalClock2) != 0 && active && enabled() && reload_ != 0) advance(1);
  if (selected_trigger() == 7) {
    if (slave_mode() == kGated) set_gate(active); else if (active) trigger_input();
  }
}

// The clock runs again, and samples the inputs: one that is at another level than the timer
// last saw makes an edge now.  What came and went is lost.
void Timer::see_inputs() {
  for (unsigned pin = 1; pin < channels_; ++pin) edge(pin, (pins_ & bit(pin)) != 0);
  edge(0, ti1());
  external_edge(etr_pin_);
  const Timer* leader = slave_mode() == kGated ? master(selected_trigger()) : nullptr;
  if (leader != nullptr) set_gate(leader->trigger_levels_[0]);
  if (advanced_ && break_ && (reg_(BDTR) & kBreakOn) != 0) raise(kBreak);
}

// TI1 is channel 1's pin, or the XOR of the first three, for hall sensors.
bool Timer::ti1() const {
  const bool hall = has(CR2) && (reg_(CR2) & kHallInput) != 0;
  return std::popcount(pins_ & (hall ? 7u : 1u)) % 2 != 0;
}

// The level of TI1 or TI2 after its polarity selection.
bool Timer::active_level(unsigned input) const {
  const bool level = (inputs_ & bit(input)) != 0;
  return level != (bits(reg_(CCER), 4 * input + 1, 1) != 0);
}

void Timer::edge(unsigned input, bool level) {
  if (!works() || ((inputs_ & bit(input)) != 0) == level) return;
  inputs_ ^= bit(input);
  // Captures come first: a counter that the same edge resets is captured before.
  for (unsigned c = 0; c < channels_; ++c) {
    const uint32_t source = capture_source(c);
    const bool is_source = (source == 1 && input == c) || (source == 2 && input == (c ^ 1));
    if (!is_source || !wants_edge(c, level)) continue;
    const uint32_t every = 1u << bits(mode_byte(c), 2, 2);
    if (++captures_[c] < every) continue;
    captures_[c] = 0;
    capture(c);
  }
  const uint32_t mode = slave_mode();
  if (mode >= kEncoder1 && mode <= kEncoder3) {
    if (input < 2) encoder_edge(input, active_level(input));
  } else if (mode != 0 || (has(SMCR) && (reg_(DIER) & (kTrigger | kTrigger << 8)) != 0)) {
    const uint32_t selected = selected_trigger();
    const bool is_trigger = (selected == 4 && input == 0) || (selected == 5 && input == 0) || (selected == 6 && input == 1);
    if (is_trigger) {
      const bool rises = selected == 4 || active_level(input);
      if (mode == kGated && selected != 4) set_gate(rises); else if (rises) trigger_input();
    }
  }
}

bool Timer::wants_edge(unsigned channel, bool level) const {
  const uint32_t enable = reg_(CCER) >> 4 * channel;
  if ((enable & 1) == 0) return false;
  const bool inverted = (enable & 2) != 0;
  const bool both = inverted && (enable & 8) != 0;
  return both || level != inverted;
}

void Timer::capture(unsigned channel) {
  const uint32_t flag = flag_of(channel);
  if ((reg_(SR) & flag) != 0) reg_(SR) |= overcapture_of(channel);
  reg_(CCR1 + 4 * channel) = count_;
  reg_(SR) |= flag;
  if ((reg_(DIER) & flag << 8) != 0) request_dma(channel + 1);
  update_interrupts();
  fire(static_cast<Trigger>(static_cast<unsigned>(Trigger::Capture1) + channel), kPulse);
}

// TI1 leading TI2 counts up.
void Timer::encoder_edge(unsigned input, bool level) {
  const uint32_t mode = slave_mode();
  const bool counts = mode == kEncoder3 || (mode == kEncoder1 && input == 1) || (mode == kEncoder2 && input == 0);
  if (!counts || !enabled() || reload_ == 0) return;
  const bool other = active_level(input ^ 1);
  const bool up = input == 0 ? level != other : level == other;
  reg_(CR1) = (reg_(CR1) & ~kDown) | (up ? 0 : kDown);
  advance(1);
}

// ── Channels ──────────────────────────────────────────────────────────

// CCxS: 0 for an output.
uint32_t Timer::capture_source(unsigned channel) const {
  if (channel >= channels_) return 0;
  return bits(mode_byte(channel), 0, 2);
}

// Channels 1 to 3 of an advanced timer can wait for a commutation event.
bool Timer::commutation_preloaded() const { return advanced_ && (reg_(CR2) & kCommutationPreload) != 0; }

// CCxE, CCxP, CCxNE and CCxNP, as they are in use.
uint32_t Timer::output_enables(unsigned channel) const {
  constexpr uint32_t kPreloaded = 5;  // CCxE and CCxNE
  const uint32_t now = bits(reg_(CCER), 4 * channel, 4);
  if (!commutation_preloaded() || channel == 3) return now;
  return (now & ~kPreloaded) | (bits(commutated_enables_, 4 * channel, 4) & kPreloaded);
}

uint32_t Timer::output_mode(unsigned channel) const {
  return commutation_preloaded() && channel != 3 ? commutated_modes_[channel] : register_mode(channel);
}

// The byte of CCMR1 to CCMR3 that is this channel's.
uint32_t Timer::mode_byte(unsigned channel) const {
  return bits(reg_(channel < 2 ? CCMR1 : channel < 4 ? uint32_t{CCMR2} : ccmr3_), 8 * (channel % 2), 8);
}

uint32_t Timer::register_mode(unsigned channel) const {
  return bits(mode_byte(channel), 4, 3);
}

bool Timer::compare_preloaded(unsigned channel) const {
  return bits(mode_byte(channel), 3, 1) != 0;
}

// The next update changes nothing.
bool Timer::settled() const {
  bool same = prescaler_ == reg_(PSC) && reload_ == reg_(ARR);
  for (unsigned c = 0; c < compares_; ++c) same &= capture_source(c) != 0 || compare_[c] == reg_(ccr_[c]);
  return same || (reg_(CR1) & kNoUpdates) != 0;
}

bool Timer::drives_outputs() const {
  for (unsigned c = 0; c < channels_; ++c) {
    if (capture_source(c) == 0 && (output_enables(c) & 5) != 0) return true;
  }
  return false;
}

bool Timer::reference(unsigned channel) const {
  const uint32_t mode = output_mode(channel);
  if (mode == kForceLow) return false;
  if (mode == kForceHigh) return true;
  if (mode < kForceLow) return (references_ & bit(channel)) != 0;
  const bool before_match = down() ? count_ <= compare_[channel] : count_ < compare_[channel];
  return before_match == (mode == kPwm1);
}

Timer::Output Timer::output(unsigned channel) const {
  const uint32_t enable = output_enables(channel);
  const bool connected = (enable & 5) != 0 && (!advanced_ || (reg_(BDTR) & kMainOutput) != 0);
  if (capture_source(channel) != 0 || !connected || !enabled() || clock_hz() == 0 || reload_ == 0) return {};
  const uint64_t period = counts_per_period();
  const uint64_t compare = compare_[channel];
  uint64_t active = 0, whole = period;
  switch (output_mode(channel)) {
    case kPwm1:
    case kPwm2: {
      active = centre_aligned() ? 2 * compare : down() ? compare + 1 : compare;
      active = std::min(active, period);
      if (output_mode(channel) == kPwm2) active = period - active;
      break;
    }
    case kToggle: {
      const bool reached = compare <= reload_;
      const bool once_a_period = !centre_aligned() || compare == 0 || compare == reload_;
      if (!reached) {
        active = reference(channel) ? period : 0;
      } else if (once_a_period) {
        whole = 2 * period;
        active = period;
      } else {  // on the way up, and back on the way down
        const bool above = down() ? count_ > compare : count_ >= compare;
        active = reference(channel) == above ? period - 2 * compare : 2 * compare;
      }
      break;
    }
    default: active = reference(channel) ? period : 0;
  }
  const auto nanoseconds = [&](uint64_t counts) {
    return static_cast<uint32_t>(std::min<uint64_t>(ticks_to_ns(counts * (uint64_t{prescaler_} + 1), clock_hz()), 0xFFFF'FFFF));
  };
  const bool active_low = (enable & 1) != 0 ? (enable & 2) != 0 : (enable & 8) != 0;
  return {nanoseconds(whole), nanoseconds(active), active_low ? 1u : 0u};
}

// Whatever has changed the counter, a compare value or a mode ends here: the trigger outputs go
// by the same levels as the pins.
void Timer::show_outputs() {
  follow_trigger_levels();
  for (unsigned c = 0; c < channels_; ++c) {
    const Output now = output(c);
    Output& shown = shown_[c];
    if (now.period != shown.period) chip_.set_output(name(), 3 * c, now.period);
    if (now.pulse != shown.pulse) chip_.set_output(name(), 3 * c + 1, now.pulse);
    if (now.flags != shown.flags) chip_.set_output(name(), 3 * c + 2, now.flags);
    shown = now;
  }
}

}  // namespace costar::target::stm32
