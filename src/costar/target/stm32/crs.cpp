// The clock recovery system, which trims the 48 MHz oscillator (RM0444 ch. 7, RM0394
// ch. 7, RM0091 ch. 7).
//
// A counter of the HSI48 runs from RELOAD down to zero and up again.  A synchronisation
// pulse reads it, judges by FELIM how far the oscillator is off, and starts it again.
// The pulses come from the LSE, or from the start of a USB frame: USB is not modelled, so
// those never come, as without a cable.  Not modelled: the CRS_SYNC pin.
//
// costar's HSI48 is exact, and TRIM does not change its rate.  With a RELOAD that does not
// suit the pulses, TRIM therefore goes on to its limit.
//
// Pulses may be 30 us apart, for as long as the firmware runs.  They are worked out
// when somebody looks, or when an interrupt could come of them.
//
// Board parameter: trim_bits (6, or the 7 of the G4 and the G0B1).
#include <algorithm>
#include <array>
#include <stdexcept>

#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

class Crs final : public Model {
 public:
  Crs(Chip& chip, const PeripheralSpec& spec) : Crs(chip, spec, static_cast<unsigned>(int_param(spec, "trim_bits", 6))) {}

  void clocks_changed() override {
    const uint64_t hsi48 = counted_hz();
    const uint64_t lse = rcc() != nullptr ? rcc()->running_lse() : 0;
    if (hsi48 == hsi48_ && lse == lse_.hz) return;
    sync();
    if (hsi48 != hsi48_) counting_ = false;
    hsi48_ = hsi48;
    lse_ = {chip_.now(), lse};
    pulses_ = 0;
    settle();
  }

 private:
  enum : uint32_t { CR = 0x00, CFGR = 0x04, ISR = 0x08, ICR = 0x0C };
  // CR
  static constexpr uint32_t kOn = bit(5), kAutomatic = bit(6), kSoftwarePulse = bit(7), kInterrupts = 0xF;
  static constexpr unsigned kTrim = 8;
  // CFGR
  static constexpr unsigned kLse = 1, kUsb = 2;
  // ISR
  static constexpr uint32_t kGood = bit(0), kWarning = bit(1), kError = bit(2), kExpected = bit(3), kTooEarly = bit(8),
                            kMissed = bit(9), kTrimLimit = bit(10), kBelowTarget = bit(15), kFlags = 0x70F;

  // What a pulse, or its absence, does.
  struct Outcome {
    uint32_t flags = 0;
    uint32_t trim = 0;
  };

  Crs(Chip& chip, const PeripheralSpec& spec, unsigned trim_bits)
      : Model(chip, spec, {{CR, "CR", bit(kTrim + trim_bits - 1)}, {CFGR, "CFGR", 0x2022'BB7F}, {ISR, "ISR"}, {ICR, "ICR"}}),
        trim_max_(bit(trim_bits) - 1) {
    if (trim_bits != 6 && trim_bits != 7) throw std::invalid_argument(name() + ": trim_bits must be 6 or 7");
  }

  bool on() const { return (reg_(CR) & kOn) != 0 && hsi48_ != 0; }
  unsigned source() const { return bits(reg_(CFGR), 28, 2); }
  unsigned divider() const { return bits(reg_(CFGR), 24, 3); }
  uint64_t reload() const { return bits(reg_(CFGR), 0, 16); }
  uint64_t limit() const { return bits(reg_(CFGR), 16, 8); }
  uint64_t longest() const { return reload() + 128 * limit(); }  // then the counter gives up
  uint32_t trim() const { return reg_(CR) >> kTrim & trim_max_; }
  bool has_pulses() const { return on() && source() == kLse && lse_.hz != 0; }
  Time pulse_at(uint64_t n) const { return lse_.at(n << divider()); }

  // Of the 48 MHz oscillator, while CRSEN lets the counter have it.
  uint64_t counted_hz() const { return works() && rcc() != nullptr ? rcc()->running_hsi48() : 0; }
  void on_clock() override { clocks_changed(); }

  void on_reset() override {
    counting_ = false;
    pulses_ = 0;
    hsi48_ = counted_hz();
    lse_ = {chip_.now(), rcc() != nullptr ? rcc()->running_lse() : 0};
  }
  void on_state(StateIo& io) override { io(lse_, hsi48_, pulses_, started_, counting_, was_zero_); }

  // ── Counting ────────────────────────────────────────────────────────

  // A pulse after this many cycles.
  Outcome judge(uint64_t cycles) const {
    const uint64_t off = cycles < reload() ? reload() - cycles : cycles - reload();
    Outcome result{.flags = cycles >= reload() ? kExpected : 0, .trim = trim()};
    if (cycles >= longest() && cycles >= reload()) {
      result.flags |= kError | kMissed;
      return result;
    }
    if (off >= 128 * limit() && off != 0) {
      result.flags |= kError | kTooEarly;
      return result;
    }
    result.flags |= off < 3 * limit() || off == 0 ? kGood : kWarning;
    const uint32_t step = off < limit() || off == 0 ? 0 : off < 3 * limit() ? 1 : 2;
    if ((reg_(CR) & kAutomatic) == 0 || step == 0) return result;
    const int64_t wanted = int64_t{trim()} + (cycles < reload() ? int64_t{step} : -int64_t{step});
    result.trim = static_cast<uint32_t>(std::clamp<int64_t>(wanted, 0, trim_max_));
    if (wanted != result.trim) result.flags |= kError | kTrimLimit;
    return result;
  }

  void apply(Outcome outcome) {
    reg_(ISR) |= outcome.flags;
    reg_(CR) = (reg_(CR) & ~(trim_max_ << kTrim)) | outcome.trim << kTrim;
  }

  void pulse(Time at) {
    if (counting_) {
      const uint64_t cycles = ns_to_ticks(at - started_, hsi48_);
      const uint64_t off = cycles < reload() ? reload() - cycles : cycles - reload();
      apply(judge(cycles));
      reg_(ISR) = (reg_(ISR) & kFlags) | (cycles < reload() ? kBelowTarget : 0) | static_cast<uint32_t>(off) << 16;
    }
    counting_ = true;
    was_zero_ = false;
    started_ = at;
  }

  // Whether the pulses that are to come leave everything as it is, but for the captured
  // count.  They are the same number of cycles apart, give or take one.
  bool settled() const {
    const uint64_t apart = (hsi48_ << divider()) / lse_.hz;
    return std::ranges::all_of(std::array{apart - 1, apart, apart + 1}, [&](uint64_t cycles) {
      const Outcome outcome = judge(cycles);
      return (outcome.flags & ~reg_(ISR)) == 0 && outcome.trim == trim();
    });
  }

  Time next_zero() const { return counting_ && !was_zero_ ? time_add(started_, ticks_to_ns(reload(), hsi48_)) : kNever; }
  Time next_miss() const { return counting_ ? time_add(started_, ticks_to_ns(longest(), hsi48_)) : kNever; }
  Time next_pulse() const { return has_pulses() ? pulse_at(pulses_ + 1) : kNever; }

  // Everything that has happened by now.
  void sync() {
    if (!on()) return;
    const Time now = chip_.now();
    if (has_pulses()) {
      const uint64_t over = lse_.ticks(now) >> divider();
      if (over > pulses_ + 2 && settled()) {
        pulses_ = over - 1;
        started_ = pulse_at(pulses_);
        counting_ = true;
        was_zero_ = false;
      }
    }
    for (;;) {
      const Time zero = next_zero(), miss = next_miss(), at = next_pulse();
      if (std::min({zero, miss, at}) > now) return;
      if (zero <= std::min(miss, at)) {
        was_zero_ = true;
        reg_(ISR) |= kExpected;
      } else if (miss <= at) {
        counting_ = false;
        reg_(ISR) |= kError | kMissed;
      } else {
        ++pulses_;
        pulse(at);
      }
    }
  }

  // ── Registers ───────────────────────────────────────────────────────

  std::optional<Time> steady_until(uint32_t) const override {
    if (!on()) return kNever;
    const Time next = std::min({next_zero(), next_miss(), next_pulse()});
    return next > chip_.now() ? std::optional(next) : std::nullopt;  // else it has come, but nobody has looked
  }

  uint32_t on_read(uint32_t reg) override {
    sync();
    settle();
    return reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    sync();
    if (reg == ICR) {
      reg_(ISR) &= ~(value & kInterrupts);
      if ((value & kError) != 0) reg_(ISR) &= ~(kTooEarly | kMissed | kTrimLimit);
    } else if (reg == CFGR) {
      if ((reg_(CR) & kOn) != 0) return warn_once(CFGR | 1, "CFGR is written while the counter is enabled: ignored");
      reg_(CFGR) = value & 0xB7FF'FFFF;
    } else if (reg == CR) {
      write_control(value);
    }
    settle();
  }

  void write_control(uint32_t value) {
    const bool was_on = (reg_(CR) & kOn) != 0;
    const uint32_t trim_from = (reg_(CR) & kAutomatic) != 0 ? reg_(CR) : value;  // the hardware's own then
    reg_(CR) = (value & (kInterrupts | kOn | kAutomatic)) | (trim_from & trim_max_ << kTrim);
    const bool is_on = (reg_(CR) & kOn) != 0;
    if (!is_on) {
      counting_ = false;
      return;
    }
    if (!was_on) {
      if (source() != kLse && source() != kUsb) return unsupported("synchronisation by the CRS_SYNC pin (CFGR.SYNCSRC)");
      pulses_ = lse_.ticks(chip_.now()) >> divider();
    }
    if ((value & kSoftwarePulse) == 0) return;
    if (on()) pulse(chip_.now());
    else warn_once(CR | 1, "SWSYNC is set while the 48 MHz oscillator is off: there is nothing to count");
  }

  // ── What follows from a change ──────────────────────────────────────

  void on_time() override {
    sync();
    settle();
  }

  void settle() {
    const uint32_t enabled = reg_(CR) & kInterrupts;
    set_irq(0, (reg_(ISR) & enabled) != 0);
    const bool awaits = on() && (enabled & ~reg_(ISR)) != 0 && !(has_pulses() && settled());
    chip_.schedule(*this, awaits ? std::min({next_zero(), next_miss(), next_pulse()}) : kNever);
  }

  const uint32_t trim_max_;

  TickClock lse_;            // since it started
  uint64_t hsi48_ = 0;       // Hz; 0 while it is off
  uint64_t pulses_ = 0;      // of the LSE, that are over
  Time started_ = 0;         // the counter, by the last pulse
  bool counting_ = false;    // from the first pulse on, until one is missed
  bool was_zero_ = false;
};

}  // namespace

std::unique_ptr<Peripheral> make_crs(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Crs>(chip, spec); }

}  // namespace costar::target::stm32
