// The low-power timers of the F4, F7, H7, L0, L4, G0 and G4 (RM0433 ch. 43, RM0385
// ch. 26): a 16-bit counter on a clock of its own, which goes on while the bus
// is stopped, with one compare channel.
//
// The counter is worked out from the time that has passed, so it costs nothing until
// a match that has an interrupt.  What firmware writes to ARR and CMP reaches the
// counter two periods of its clock later, as ARROK and CMPOK tell.
//
// Outside, a timer is the registers device of its name:
//
//   registers 0, 1, 2  the output, as costar's Zephyr PWM driver has it: period
//                      and pulse in nanoseconds, and 1 if it is active low
//   register 16        the level of input 1, whose edges can be counted
//   register 20        the level of ETR, whose edges can start the counter
//
// Input 1 may also be its only clock (CFGR.CKSEL = 1), which then counts in the stop modes that
// let the timer work, without any oscillator.  Of the edges that it loses at first (five after
// ENABLE is set), none is lost here.
//
// Unsupported: the encoder mode, and triggers other than ETR.
//
// Board: `irqs` = the interrupt.  Parameter `reset_counter`: CR has COUNTRST and
// RSTARE (all but the F4, F7, L0 and L4).  `options`: it has OR, which connects the
// input to a comparator, and not CFGR2 (L4, G4 and WB).
#include <algorithm>
#include <array>
#include <format>

#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

class Lptim final : public Model {
 public:
  Lptim(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(spec)), resets_counter_(flag_param(spec, "reset_counter", false)) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }

  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg == 16) pins_[0] = value != 0;
    if (reg == 20) pins_[1] = value != 0;
    if (works()) look_at_pins();
  }

  void clocks_changed() override {
    if (kernel_hz() != clock_.hz) {
      sync();
      clock_ = {chip_.now(), kernel_hz()};
      ticks_ = 0;
      for (const bool reload : {false, true}) loaded_at_[reload] = loading_[reload] ? clock_.at(2) : kNever;
      settle();
    }
  }
  void clocks_settled() override {
    if (works()) look_at_pins();
  }

 private:
  enum : uint32_t {
    ISR = 0x00, ICR = 0x04, IER = 0x08, CFGR = 0x0C, CR = 0x10, CMP = 0x14, ARR = 0x18, CNT = 0x1C, OR = 0x20, CFGR2 = 0x24,
  };
  // ISR
  static constexpr uint32_t kCompare = bit(0), kReloadMatch = bit(1), kTriggered = bit(2), kCompareOk = bit(3), kReloadOk = bit(4);
  static constexpr uint32_t kFlags = 0x7F;
  // CFGR
  static constexpr uint32_t kExternalClock = bit(0), kTimeout = bit(19), kWave = bit(20), kInverted = bit(21), kPreload = bit(22),
                            kCountsInput = bit(23), kEncoder = bit(24);
  // CR
  static constexpr uint32_t kOn = bit(0), kSingle = bit(1), kContinuous = bit(2), kResetCounter = bit(3), kResetByRead = bit(4);

  static Registers table(const PeripheralSpec& spec) {
    Registers all = {{ISR, "ISR"}, {ICR, "ICR"}, {IER, "IER"}, {CFGR, "CFGR"}, {CR, "CR"}, {CMP, "CMP"}, {ARR, "ARR", 1}, {CNT, "CNT"}};
    if (flag_param(spec, "options", false)) all.push_back({OR, "OR"});
    else if (flag_param(spec, "reset_counter", false)) all.push_back({CFGR2, "CFGR2"});
    return all;
  }

  uint64_t kernel_hz() const { return rcc() != nullptr ? rcc()->running_kernel(*this) : clock_hz(); }
  uint64_t prescaler() const { return uint64_t{1} << bits(reg_(CFGR), 9, 3); }
  bool on() const { return (reg_(CR) & kOn) != 0; }
  // CKSEL: input 1 is the clock, and nothing inside the chip has to run.  Both edges take a
  // clock that samples them all the same (RM0351, LPTIM reset and clocks).
  bool clocked_by_input() const { return (reg_(CFGR) & kExternalClock) != 0 && bits(reg_(CFGR), 1, 2) < 2; }
  bool has_clock() const override {
    return kernel_hz() != 0 || (clocked_by_input() && (rcc() == nullptr || rcc()->counts_outside(*this)));
  }
  bool counts_input() const { return (reg_(CFGR) & (kCountsInput | kExternalClock)) != 0; }
  // CKPOL and TRIGEN name edges alike, but for their zero.
  static bool edge_wanted(uint32_t which, bool level) { return which == 3 || (which == 1 && level) || (which == 2 && !level); }
  bool selects(bool level) const { return edge_wanted(bits(reg_(CFGR), 1, 2) + 1, level); }
  uint64_t period() const { return uint64_t{reload_} + 1; }

  void on_clock() override { clocks_changed(); }  // its enable bit is the bus's

  bool has_own_clock() const override { return true; }
  void on_reset() override {
    clock_ = {chip_.now(), kernel_hz()};
    ticks_ = 0;
    count_ = 0;
    reload_ = 1;
    compare_ = 0;
    running_ = armed_ = once_ = false;
    loading_ = {};
    loaded_at_ = {kNever, kNever};
    show_output();
  }

  void on_state(StateIo& io) override {
    io(clock_, ticks_, count_, input_count_, reload_, compare_, running_, armed_, once_, loading_, loaded_at_, pins_, seen_, shown_);
  }

  // ── Counting ────────────────────────────────────────────────────────

  // Counts that are over now, since the clock was set.
  uint64_t counts(Time now) const { return clock_.ticks(now) / prescaler(); }

  // Whether time makes it count, rather than an input.
  bool counts_clock() const { return running_ && !counts_input() && clock_.hz != 0; }

  // Bring the counter, and the flags of what it passed, up to now.
  void sync() {
    if (!counts_clock()) return;
    const uint64_t now = counts(chip_.now());
    uint64_t passed = now - ticks_;
    ticks_ = now;
    while (passed > 0 && running_) {
      const bool settled = count_ == 0 && reload_ == reg_(ARR) && compare_ == reg_(CMP) && !once_;
      if (settled && passed >= period()) {  // whole periods, all alike
        passed %= period();
        reg_(ISR) |= kReloadMatch | (compare_ <= reload_ ? kCompare : 0);
        continue;
      }
      const uint64_t step = std::min(passed, counts_to_event());
      advance(step);
      passed -= step;
    }
  }

  // To the next value that matters: a compare match, the reload value, and
  // the start of the next period.
  uint64_t counts_to_event() const {
    if (count_ >= reload_) return 1;
    if (count_ < compare_ && compare_ < reload_) return compare_ - count_;
    return reload_ - count_;
  }

  void advance(uint64_t step) {
    if (count_ >= reload_) {
      count_ = 0;
      load();
      if (compare_ == 0) reg_(ISR) |= kCompare;
      return;
    }
    count_ += static_cast<uint32_t>(step);
    if (count_ == compare_) reg_(ISR) |= kCompare;
    if (count_ == reload_) {
      reg_(ISR) |= kReloadMatch;
      if (once_) running_ = false;
    }
  }

  // Input 1 and ETR.  A level that changed while no clock sampled it is seen when one runs
  // again; as the clock itself, input 1 has done nothing then.
  void look_at_pins() {
    const std::array<bool, 2> changed{pins_[0] != seen_[0], pins_[1] != seen_[1]};
    seen_ = pins_;
    if (changed[0] && counts_input() && running_ && selects(pins_[0])) count_one();
    if (changed[1] && armed_ && edge_wanted(bits(reg_(CFGR), 17, 2), pins_[1])) trigger();
  }

  void count_one() {
    if (++input_count_ < prescaler()) return;
    input_count_ = 0;
    advance(1);
    settle();
  }

  // With PRELOAD, new values wait for the end of the period.
  void load() {
    reload_ = reg_(ARR);
    compare_ = reg_(CMP);
  }

  void start(bool once) {
    once_ = once;
    if (bits(reg_(CFGR), 17, 2) == 0) return trigger();
    armed_ = true;
  }

  void trigger() {
    if (bits(reg_(CFGR), 17, 2) != 0) reg_(ISR) |= kTriggered;
    if (running_ && (reg_(CFGR) & kTimeout) != 0) {
      sync();
      count_ = 0;
    } else if (!running_) {
      load();
      count_ = 0;
      input_count_ = 0;
      running_ = true;
      if ((reg_(CFGR) & kTimeout) == 0 && once_) armed_ = false;
    }
    ticks_ = counts(chip_.now());
    settle();
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t on_read(uint32_t reg) override {
    sync();
    const uint32_t result = value(reg);
    if (reg == CNT && (reg_(CR) & kResetByRead) != 0) {
      count_ = 0;
      ticks_ = counts(chip_.now());
      settle();
    }
    update_interrupt();
    return result;
  }

  // The counter changes at every count, the flags at some of them.
  std::optional<Time> steady_until(uint32_t reg) const override {
    if (reg == CNT && (reg_(CR) & kResetByRead) != 0) return std::nullopt;
    if (!counts_clock()) return kNever;
    const uint64_t passed = counts(chip_.now()) - ticks_, to_event = counts_to_event();
    if (passed >= to_event) return std::nullopt;  // it has come, but nobody has looked
    return clock_.at((ticks_ + (reg == CNT ? passed + 1 : to_event)) * prescaler());
  }
  uint32_t steady_value(uint32_t reg) const override {
    return reg == CNT && counts_clock() ? count_ + static_cast<uint32_t>(counts(chip_.now()) - ticks_) : value(reg);
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == CNT) return count_;
    if (reg == ICR) return 0;
    if (reg == CR) return reg_(CR) & (kOn | kResetByRead);
    return reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    sync();
    switch (reg) {
      case ICR: reg_(ISR) &= ~(value & kFlags); break;
      case IER:
        if (on()) warn_once(IER | 1, "IER is written while the timer is enabled: it must be off");
        reg_(IER) = value & kFlags;
        break;
      case CFGR: {
        if (on()) return warn_once(CFGR | 1, "CFGR is written while the timer is enabled: ignored");
        if ((value & kEncoder) != 0) return unsupported("the encoder mode");
        if (bits(value, 17, 2) != 0 && bits(value, 13, 3) != 0) {
          return unsupported(std::format("trigger {} (CFGR.TRIGSEL): only ETR", bits(value, 13, 3)));
        }
        reg_(CFGR) = value;
        follow_clock();
        break;
      }
      case CR: return write_control(value);
      case ARR:
      case CMP: {
        if (!on()) return warn_once(reg | 1, register_name(reg) + " is written while the timer is off: ignored");
        reg_(reg) = value & 0xFFFF;
        if ((reg_(CFGR) & kPreload) == 0 || !running_) load();
        if (reg == ARR && reg_(ARR) == 0) warn_once(ARR | 2, "ARR is 0: it must be at least 1");
        const uint64_t hz = clock_.hz;
        if (hz == 0) warn_once(reg | 3, register_name(reg) + " is written without the timer's clock: it arrives when that runs");
        loading_[reg == ARR] = true;
        loaded_at_[reg == ARR] = hz == 0 ? kNever : time_add(chip_.now(), ticks_to_ns(2, hz));
        break;
      }
      case OR:
        if (value != 0) return unsupported("a comparator as the low-power timer's input (OR)");
        break;
      case CFGR2: reg_(CFGR2) = value; break;
      default: return;
    }
    settle();
  }

  void write_control(uint32_t value) {
    if ((value & kOn) == 0) {
      reg_(CR) = 0;
      count_ = 0;
      running_ = armed_ = false;
      loading_ = {};
      loaded_at_ = {kNever, kNever};
      return settle();
    }
    const bool was_on = on();
    reg_(CR) = value & (kOn | (resets_counter_ ? kResetByRead : 0));
    if (resets_counter_ && (value & kResetCounter) != 0) {
      count_ = 0;
      ticks_ = counts(chip_.now());
    }
    if ((value & (kSingle | kContinuous)) != 0) {
      if (!was_on) return warn_once(CR | 1, "the timer is started in the write that enables it: only enabled");
      // Going on after a single period, or ending with this one.
      if (running_) once_ = (value & kSingle) != 0;
      else start((value & kSingle) != 0);
    }
    settle();
  }

  // ── What follows from a change ──────────────────────────────────────

  void on_time() override {
    for (const bool reload : {false, true}) {
      if (loaded_at_[reload] > chip_.now()) continue;
      loaded_at_[reload] = kNever;
      loading_[reload] = false;
      reg_(ISR) |= reload ? kReloadOk : kCompareOk;
    }
    sync();
    settle();
  }

  void settle() {
    update_interrupt();
    show_output();
    Time next = std::min(loaded_at_[0], loaded_at_[1]);
    const uint32_t wanted = reg_(IER) & ~reg_(ISR) & (kCompare | kReloadMatch);
    if (counts_clock() && (wanted != 0 || once_)) {
      next = std::min(next, clock_.at((ticks_ + counts_to_event()) * prescaler()));
    }
    chip_.schedule(*this, next);
  }

  void update_interrupt() { set_irq(0, (reg_(ISR) & reg_(IER)) != 0); }

  void show_output() {
    std::array<uint32_t, 3> output{};
    if (counts_clock() && compare_ < reload_) {
      const auto nanoseconds = [&](uint64_t count) {
        return static_cast<uint32_t>(std::min<Time>(ticks_to_ns(count * prescaler(), clock_.hz), UINT32_MAX));
      };
      // High from the compare match to the end of the period.
      output = {nanoseconds(period()), nanoseconds(reload_ - compare_), bits(reg_(CFGR), 21, 1)};
    }
    for (uint32_t n = 0; n < output.size(); ++n) {
      if (output[n] != shown_[n]) chip_.set_output(name(), n, output[n]);
    }
    shown_ = output;
  }

  const bool resets_counter_;

  TickClock clock_;        // the kernel clock
  uint64_t ticks_ = 0;     // counts when count_ was right
  uint32_t count_ = 0;
  uint32_t input_count_ = 0;  // edges since the last count
  uint32_t reload_ = 1, compare_ = 0;  // in use
  bool running_ = false;
  bool armed_ = false;     // the trigger input can start it
  bool once_ = false;
  std::array<bool, 2> loading_{};                  // CMP, ARR: on the way to the counter
  std::array<Time, 2> loaded_at_{kNever, kNever};
  std::array<bool, 2> pins_{}, seen_{};  // input 1 and ETR, as they are and as the timer knows
  std::array<uint32_t, 3> shown_{};
};

}  // namespace

std::unique_ptr<Peripheral> make_lptim(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Lptim>(chip, spec); }

}  // namespace costar::target::stm32
