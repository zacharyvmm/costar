#include "costar/target/rp2040/pwm.hpp"

#include <algorithm>

#include "costar/target/rp2040/clocks.hpp"

namespace costar::target::rp2040 {

namespace {

enum : uint32_t { CSR = 0x00, DIV = 0x04, CTR = 0x08, CC = 0x0C, TOP = 0x10, SLICE_SIZE = 0x14 };
enum : uint32_t { EN = 0xA0, INTR = 0xA4, INTE = 0xA8, INTF = 0xAC, INTS = 0xB0 };
constexpr uint32_t kOn = bit(0), kPhaseCorrect = bit(1), kInvertA = bit(2), kInvertB = bit(3), kRetard = bit(6),
    kAdvance = bit(7);
constexpr unsigned kWrapRequest = 24;  // slice 0's DREQ
enum DivideMode : uint32_t { kFree, kLevel, kRise, kFall };

uint32_t divider_of(uint32_t field) { return field >> 4 == 0 ? 0x1000 + (field & 0xF) : field; }  // DIV: 0 means 256
uint32_t mode_of(uint32_t control) { return bits(control, 4, 2); }
// Up to TOP, and correct in phase down again.
uint32_t counter(uint32_t position, uint32_t top) { return position <= top ? position : 2 * top + 1 - position; }

int64_t divided(int64_t a, int64_t b) { return a / b - (a % b < 0 ? 1 : 0); }  // rounded down

Registers pwm_table() {
  Registers all;
  add_registers(all, 8, SLICE_SIZE,
                {{CSR, "CH#_CSR", 0, 0xFF}, {DIV, "CH#_DIV", 0x10, 0xFFF}, {CTR, "CH#_CTR", 0, 0xFFFF},
                 {CC, "CH#_CC"}, {TOP, "CH#_TOP", 0xFFFF, 0xFFFF}});
  const Registers more = {{EN, "EN", 0, 0xFF}, {INTR, "INTR", 0, 0, 0xFF}, {INTE, "INTE", 0, 0xFF},
                          {INTF, "INTF", 0, 0xFF}, {INTS, "INTS", 0, 0}};
  all.insert(all.end(), more.begin(), more.end());
  return all;
}

}  // namespace

Pwm::Pwm(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, pwm_table()) {}

void Pwm::connect() {
  gpio_ = &part<IoBank>("gpio");
  gpio_->attach_pwm(*this);
  gpio_->add_listener(*this);
  dma_ = &part<Dma>("dma");
  dma_->attach(*this);
}

void Pwm::before_reset() { gpio_->reconfigures(); }

void Pwm::on_reset() {
  clock_ = {.start = chip_.now(), .hz = clocks().sys_hz()};
  first_cycle_ = 0;
  slices_ = {};
  settings_before_ = {};
  wrapped_ = 0;
  refresh();
}

void Pwm::on_state(StateIo& io) {
  const auto slices = [&io](std::array<Slice, kSlices>& all) {
    for (Slice& s : all) io(s.compare, s.top, s.progress, s.from, s.runs, s.gate);
  };
  slices(slices_);
  for (Setting& before : settings_before_) {
    io(before.until, before.controls, before.dividers, before.clock.start, before.clock.hz, before.first_cycle);
    slices(before.slices);
  }
  io(clock_.start, clock_.hz, first_cycle_, wrapped_, watched_, shown_);
}

// ── The counters ──────────────────────────────────────────────────────

uint32_t Pwm::divider(unsigned n) const { return divider_of(slice_reg(n, DIV)); }
uint32_t Pwm::divide_mode(unsigned n) const { return mode_of(slice_reg(n, CSR)); }
bool Pwm::is_on(unsigned n) const { return (slice_reg(n, CSR) & kOn) != 0; }
bool Pwm::phase_correct(unsigned n) const { return (slice_reg(n, CSR) & kPhaseCorrect) != 0; }
uint32_t Pwm::period(unsigned n) const { return (slices_[n].top + 1) * (phase_correct(n) ? 2 : 1); }

// The divider lets the counter go on in whole cycles of clk_sys: it adds up the 1/16 cycles
// (delta-sigma, 4.5.2.4), and the enable that falls due within a cycle comes in that cycle,
// as for PIO's instructions.  These two say when; the counter as firmware reads it, the pins'
// edges, the wraps, their interrupts and requests all go by them.
Pwm::Reached Pwm::reached(const Slice& slice, uint32_t period, uint32_t divider, uint64_t cycle) {
  const int64_t whole = int64_t{period} * divider;
  // As many cycles as a period has sixteenths are 16 periods.  Those first: nobody may have
  // looked for so long that there are too many sixteenths to count.
  const int64_t cycles = slice.cycles_until(cycle), sixteens = divided(cycles, whole);
  const int64_t due = slice.progress + 16 * (cycles - sixteens * whole) + 15;  // before the next cycle
  const int64_t rest = divided(due, whole), wraps = 16 * sixteens + rest, in_period = due - rest * whole;
  return {.position = static_cast<uint32_t>(in_period / divider), .wraps = std::max<int64_t>(wraps, 0)};
}

Time Pwm::time_of(unsigned n, uint32_t count) const {
  const int64_t missing = int64_t{count} * divider(n) - slices_[n].progress;
  return clock_.at(slices_[n].from + static_cast<uint64_t>(missing) / 16 - first_cycle_);
}

void Pwm::run_from(unsigned n, int64_t progress) {
  Slice& slice = slices_[n];
  slice.progress = progress;
  slice.from = cycle_now();
  slice.runs = is_on(n) && (divide_mode(n) == kFree || (divide_mode(n) == kLevel && slice.gate));
}

// `whole`: a period's sixteenths.  `from` goes on by 16 periods, which are as many cycles as
// that, only once progress would be 16 periods short of nothing.  So the slice ends up the same
// whether its wraps are taken in one by one or all at once, and doesn't tell who has looked.
void Pwm::take_in(Slice& slice, int64_t wraps, int64_t whole) {
  const int64_t periods = -divided(-slice.progress, whole);  // rounded up
  const int64_t sixteens = std::max<int64_t>(-divided(periods + 15 - wraps, 16), 0);
  slice.progress += (16 * sixteens - wraps) * whole;
  slice.from += static_cast<uint64_t>(sixteens * whole);
}

// Once its wraps have been taken in.
int64_t Pwm::progress_now(unsigned n) const { return slices_[n].progress + 16 * slices_[n].cycles_until(cycle_now()); }

// Take in the wraps that have passed.  Each comes at its own time if anybody waits for it
// (next_event); so a channel gets no request for one from before it began to wait.
void Pwm::catch_up(unsigned n) {
  Slice& slice = slices_[n];
  const int64_t wraps = reached(n).wraps;
  if (wraps == 0) return;
  wrapped_ |= bit(n);
  if (slice.compare != slice_reg(n, CC) || slice.top != slice_reg(n, TOP)) remember();
  take_in(slice, wraps, int64_t{period(n)} * divider(n));
  latch(n);
  dma_->pulse_request(kWrapRequest + n);
}

Time Pwm::next_event(unsigned n) const {
  const Slice& slice = slices_[n];
  if (!slice.runs) return kNever;
  const uint32_t whole = period(n), position = reached(n).position;
  uint32_t next = ~0u;
  const auto consider = [&](uint32_t count) {
    if (count > position) next = std::min(next, count);
  };
  const bool latches = slice.compare != slice_reg(n, CC) || slice.top != slice_reg(n, TOP);
  const bool interrupts = (reg_(INTE) & ~wrapped_ & bit(n)) != 0;
  if (latches || interrupts || dma_->is_wanted(kWrapRequest + n)) consider(whole);
  for (const bool b : {false, true}) {
    if ((watched_ & bit(2 * n + (b ? 1 : 0))) == 0) continue;
    const uint32_t compare = b ? slice.compare >> 16 : slice.compare & 0xFFFF;
    if (compare <= slice.top) consider(compare);
    if (phase_correct(n) && compare <= slice.top) consider(whole - compare);
    consider(whole);
  }
  return next == ~0u ? kNever : time_of(n, next);
}

// Whatever has changed: tell it, and find out when something will next.  That counts from
// the present period, though wraps that nobody wanted to know of have passed.  And the edge
// that is due may be at this very instant: it would be forgotten.
void Pwm::refresh() {
  for (unsigned n = 0; n < kSlices; ++n) catch_up(n);
  show();
  update_irq();
  if (watched_ != 0) gpio_->pwm_changed();
  Time next = kNever;
  for (unsigned n = 0; n < kSlices; ++n) next = std::min(next, next_event(n));
  chip_.schedule(*this, next);
}

void Pwm::on_time() { refresh(); }

void Pwm::clocks_changed() {
  if (held_in_reset() || clock_.hz == clocks().sys_hz()) return;
  remember();
  for (unsigned n = 0; n < kSlices; ++n) catch_up(n);
  first_cycle_ = cycle_now();
  clock_ = {.start = chip_.now(), .hz = clocks().sys_hz()};
  refresh();
}

// ── Pins and requests ─────────────────────────────────────────────────

// The slices are about to change.
void Pwm::remember() {
  if (settings_before_[0].until == chip_.now()) return;
  std::shift_right(settings_before_.begin(), settings_before_.end(), 1);
  Setting& now = settings_before_[0];
  now.until = chip_.now();
  now.slices = slices_;
  now.clock = clock_;
  now.first_cycle = first_cycle_;
  for (unsigned n = 0; n < kSlices; ++n) {
    now.controls[n] = slice_reg(n, CSR);
    now.dividers[n] = slice_reg(n, DIV);
    take_in(now.slices[n], reached(n).wraps, int64_t{period(n)} * divider(n));  // as if somebody had looked
  }
}

// nullptr: the present one.
const Pwm::Setting* Pwm::setting_at(Time at) const {
  const Setting* found = nullptr;
  for (const Setting& before : settings_before_) {
    if (at >= before.until) break;
    found = &before;
  }
  return found;
}

uint32_t Pwm::levels(Time at) const {
  const Setting* const then = setting_at(at);
  const TickClock& clock = then != nullptr ? then->clock : clock_;
  const uint64_t cycle = (then != nullptr ? then->first_cycle : first_cycle_) + clock.ticks(at);
  uint32_t all = 0;
  for (unsigned n = 0; n < kSlices; ++n) {
    const Slice& slice = then != nullptr ? then->slices[n] : slices_[n];
    const uint32_t control = then != nullptr ? then->controls[n] : slice_reg(n, CSR);
    const uint32_t divider = divider_of(then != nullptr ? then->dividers[n] : slice_reg(n, DIV));
    const uint32_t period = (slice.top + 1) * ((control & kPhaseCorrect) != 0 ? 2 : 1);
    const uint32_t count = counter(reached(slice, period, divider, cycle).position, slice.top);
    if ((count < (slice.compare & 0xFFFF)) != ((control & kInvertA) != 0)) all |= bit(2 * n);
    if ((count < slice.compare >> 16) != ((control & kInvertB) != 0)) all |= bit(2 * n + 1);
  }
  return all;
}

uint32_t Pwm::enabled(Time at) const {
  const Setting* const then = setting_at(at);
  uint32_t all = 0x5555;
  for (unsigned n = 0; n < kSlices; ++n) {
    if (mode_of(then != nullptr ? then->controls[n] : slice_reg(n, CSR)) == kFree) all |= bit(2 * n + 1);
  }
  return all;
}

// The level that slice n's B pin gives its counter.
bool Pwm::b_input(unsigned n) const { return (gpio_->inputs() & gpio_->pwm_pins() & (0x2'0002u << 2 * n)) != 0; }

void Pwm::watched_pins_changed() {
  pins_changed(0);  // another pin may be an input now
  const uint32_t pins = gpio_->pwm_pins_watched();
  watched_ = (pins | pins >> 16) & 0xFFFF;
  refresh();
}

void Pwm::take_in_wraps() {
  for (unsigned n = 0; n < kSlices; ++n) catch_up(n);
}

void Pwm::requests_wanted() { refresh(); }

void Pwm::pins_changed(uint32_t) {
  bool any = false;
  for (unsigned n = 0; n < kSlices; ++n) {
    if (divide_mode(n) == kFree) continue;
    const bool gate = b_input(n);
    Slice& slice = slices_[n];
    if (gate == slice.gate) continue;
    remember();
    catch_up(n);
    const int64_t until_now = progress_now(n);
    slice.gate = gate;
    const bool counts = is_on(n) && divide_mode(n) == (gate ? kRise : kFall);
    run_from(n, until_now + (counts ? 16 : 0));
    catch_up(n);
    any = true;
  }
  if (any) refresh();
}

void Pwm::show() {
  const uint64_t hz = 16 * clocks().sys_hz();
  const uint32_t pins = gpio_->pwm_pins();
  const uint32_t used = (pins | pins >> 16) & 0xFFFF;
  for (unsigned channel = 0; channel < 2 * kSlices; ++channel) {
    const unsigned n = channel / 2;
    const bool b = channel % 2 != 0;
    std::array<uint32_t, 3> now{};
    if (is_on(n) && (used & bit(channel)) != 0 && !(b && divide_mode(n) != kFree)) {
      const uint32_t compare = b ? slices_[n].compare >> 16 : slices_[n].compare & 0xFFFF;
      const uint64_t half = std::min(compare, slices_[n].top + 1);
      now[0] = static_cast<uint32_t>(ticks_to_ns(uint64_t{period(n)} * divider(n), hz));
      now[1] = static_cast<uint32_t>(ticks_to_ns(half * (phase_correct(n) ? 2 : 1) * divider(n), hz));
      now[2] = (slice_reg(n, CSR) & (b ? kInvertB : kInvertA)) != 0 ? 1 : 0;
    }
    for (uint32_t i = 0; i < 3; ++i) {
      if (now[i] != shown_[channel][i]) chip_.set_output(name(), 3 * channel + i, now[i]);
    }
    shown_[channel] = now;
  }
}

// ── Registers ─────────────────────────────────────────────────────────

void Pwm::update_irq() { set_irq(0, ((wrapped_ & reg_(INTE)) | reg_(INTF)) != 0); }

uint32_t Pwm::on_read(uint32_t reg) {
  take_in_wraps();
  return value(reg);
}

uint32_t Pwm::value(uint32_t reg) const {
  if (reg < EN) {
    const unsigned n = reg / SLICE_SIZE;
    if (reg % SLICE_SIZE != CTR) return reg_(reg);
    return counter(reached(n).position, slices_[n].top);
  }
  const auto wrapped = [this] {
    uint32_t all = wrapped_;
    for (unsigned n = 0; n < kSlices; ++n) all |= reached(n).wraps != 0 ? bit(n) : 0;
    return all;
  };
  switch (reg) {
    case EN: {
      uint32_t all = 0;
      for (unsigned n = 0; n < kSlices; ++n) all |= is_on(n) ? bit(n) : 0;
      return all;
    }
    case INTR: return wrapped();
    case INTS: return (wrapped() & reg_(INTE)) | reg_(INTF);
    default: return reg_(reg);
  }
}

// CC and TOP are double-buffered only while the counter runs.
void Pwm::latch(unsigned n) {
  slices_[n].compare = slice_reg(n, CC);
  slices_[n].top = slice_reg(n, TOP);
}

// Through the slice's own CSR or through EN, which has every slice's enable.
void Pwm::set_control(unsigned n, uint32_t value) {
  const uint32_t position = reached(n).position;
  int64_t to = progress_now(n);
  if ((value & kAdvance) != 0) to += divider(n);
  if ((value & kRetard) != 0 && position != 0) to -= divider(n);
  slice_reg(n, CSR) = value & 0x3F;
  slices_[n].gate = b_input(n);  // nobody has followed it if B was an output
  run_from(n, to);
  catch_up(n);
  if (!is_on(n)) latch(n);
}

void Pwm::on_write(uint32_t reg, uint32_t value) {
  if (reg <= EN) remember();
  take_in_wraps();
  if (reg < EN) {
    const unsigned n = reg / SLICE_SIZE;
    const uint32_t position = reached(n).position;
    if (reg % SLICE_SIZE == CTR) {
      run_from(n, int64_t{value} * divider(n));
    } else if (reg % SLICE_SIZE == CSR) {
      set_control(n, value);
    } else {
      reg_(reg) = value;
      if (reg % SLICE_SIZE == DIV) run_from(n, int64_t{position} * divider(n));
      if (!is_on(n)) latch(n);
    }
  } else if (reg == EN) {
    for (unsigned n = 0; n < kSlices; ++n) {
      set_control(n, (slice_reg(n, CSR) & ~kOn) | (value >> n & 1));
    }
  } else if (reg == INTR) {
    wrapped_ &= ~value;
  } else {
    reg_(reg) = value;
  }
  refresh();
}

}  // namespace costar::target::rp2040
