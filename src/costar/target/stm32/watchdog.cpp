// The two watchdogs (RM0090 ch. 21 and 22).  Both reset the chip through RCC,
// so that RCC_CSR tells firmware why, and trace `watchdog` with their name.
//
// IWDG runs on the LSI, by itself once started, but for the modes in which RCC says that it
// stands still.  Board parameter `window`: it has WINR, before which feeding it is as bad as
// after its time.
// WWDG runs on APB1; board: `irqs` = the early wake-up interrupt.
#include <algorithm>

#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

// ── Independent watchdog ──────────────────────────────────────────────

class Iwdg final : public Model {
 public:
  Iwdg(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(spec)) {}

 private:
  enum : uint32_t { KR = 0x00, PR = 0x04, RLR = 0x08, SR = 0x0C, WINR = 0x10 };
  static constexpr uint32_t kFeed = 0xAAAA, kUnlock = 0x5555, kStart = 0xCCCC;

  static Registers table(const PeripheralSpec& spec) {
    Registers all = {{KR, "KR"}, {PR, "PR"}, {RLR, "RLR", 0xFFF}, {SR, "SR"}};
    if (flag_param(spec, "window", false)) all.push_back({WINR, "WINR", 0xFFF});
    return all;
  }

  void on_reset() override {
    unlocked_ = started_ = false;
    updating_until_ = 0;
    counted_ = 0;
    clock_ = {};
  }
  void on_state(StateIo& io) override { io(unlocked_, started_, updating_until_, counted_, clock_); }

  void clocks_changed() override {
    if (!started_ || clock_hz_now() == clock_.hz) return;
    counted_ = ticks();
    run();
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == KR) return 0;
    if (reg == SR) return chip_.now() < updating_until_ ? reg_(SR) : 0;
    return reg_(reg);
  }
  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == SR && chip_.now() < updating_until_ ? updating_until_ : kNever;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == SR) return;
    if (reg == KR) {
      unlocked_ = value == kUnlock;
      if (value == kStart) {
        started_ = true;
        if (rcc() != nullptr) rcc()->force_lsi();
      }
      if (value == kFeed && too_early()) return on_time();
      if (value == kStart || value == kFeed) feed();
      return;
    }
    if (!unlocked_) return warn_once(reg | 1, register_name(reg) + " is written while it is protected (KR): ignored");
    reg_(reg) = value & (reg == PR ? 7 : 0xFFF);
    // The new value takes up to 5 LSI cycles to reach the counter.
    if (chip_.now() >= updating_until_) reg_(SR) = 0;
    reg_(SR) |= reg == PR ? 1 : reg == RLR ? 2 : 4;
    updating_until_ = time_add(chip_.now(), ticks_to_ns(5, std::max<uint64_t>(clock_hz_now(), 1)));
    if (reg == WINR) feed();  // which reloads the counter
  }

  uint64_t clock_hz_now() const { return rcc() != nullptr ? rcc()->watchdog_clock() : 32'000; }
  // Of its clock, since it was fed.
  uint64_t ticks() const { return counted_ + clock_.ticks(chip_.now()); }

  uint64_t divisor() const { return uint64_t{4} << std::min(reg_(PR), 6u); }

  // The counter is still above the window.
  bool too_early() const {
    if (!started_ || !has(WINR) || reg_(WINR) >= reg_(RLR)) return false;
    return ticks() / divisor() < reg_(RLR) - reg_(WINR);
  }

  void feed() {
    if (!started_) return;
    counted_ = 0;
    run();
  }

  // Goes on from `counted_`, at the clock there is now.
  void run() {
    clock_ = {chip_.now(), clock_hz_now()};
    const uint64_t all = divisor() * (reg_(RLR) + 1);
    chip_.schedule(*this, clock_.at(all - std::min(counted_, all)));
  }

  void on_time() override {
    chip_.trace("watchdog", 0, name());
    if (rcc() == nullptr) return chip_.request_reset();
    rcc()->reset_chip(Rcc::ResetCause::IndependentWatchdog);
  }

  bool unlocked_ = false;
  bool started_ = false;
  Time updating_until_ = 0;
  uint64_t counted_ = 0;  // cycles of its clock since it was fed, until clock_ started
  TickClock clock_;
};

// ── Window watchdog ───────────────────────────────────────────────────
//
// Board parameter `divides_by_128`: the prescaler has three bits (G0, G4, H7, WB), not two.

class Wwdg final : public Model {
 public:
  Wwdg(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, {{CR, "CR", 0x7F}, {CFR, "CFR", 0x7F}, {SR, "SR"}}), divides_by_128_(flag_param(spec, "divides_by_128", false)) {}

 private:
  enum : uint32_t { CR = 0x00, CFR = 0x04, SR = 0x08 };
  static constexpr uint32_t kOn = bit(7), kInterrupt = bit(9), kEarly = bit(0), kLastCount = 0x40;

  void on_reset() override {
    count_from_ = 0x7F;
    counted_ = 0;
    clock_ = {};
    warned_early_ = false;
  }
  void on_state(StateIo& io) override { io(clock_, counted_, count_from_, warned_early_); }

  bool on() const { return (reg_(CR) & kOn) != 0; }
  uint64_t clocks_per_count() const {
    return uint64_t{4096} << (divides_by_128_ ? bits(reg_(CFR), 11, 3) : bits(reg_(CFR), 7, 2));
  }

  // Of its clock, since it began to count from count_from_.
  uint64_t ticks() const { return counted_ + clock_.ticks(chip_.now()); }
  uint32_t count() const {
    const uint64_t passed = on() ? ticks() / clocks_per_count() : 0;
    return passed >= count_from_ ? 0 : static_cast<uint32_t>(count_from_ - passed);
  }

  uint32_t value(uint32_t reg) const override { return reg == CR ? (reg_(CR) & kOn) | count() : reg_(reg); }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CR) {
      const bool was_on = on();
      const uint32_t window = bits(reg_(CFR), 0, 7);
      if (was_on && count() > window) return expire();  // fed too early
      reg_(CR) |= value & kOn;  // only a reset stops it
      if (on() && (value & kLastCount) == 0) return expire();
      restart(value & 0x7F);
    } else if (reg == CFR) {
      const uint32_t now = count();
      reg_(CFR) = (value & (divides_by_128_ ? 0x3A7F : 0x3FF)) | (reg_(CFR) & kInterrupt);
      restart(now);
    } else {
      reg_(SR) &= value;
    }
    update();
  }

  // What is over of a count stays so.
  void on_clock() override {
    counted_ = ticks();
    clock_ = {chip_.now(), clock_hz()};
    schedule_next();
  }

  void restart(uint32_t from) {
    count_from_ = from;
    counted_ = 0;
    clock_ = {chip_.now(), clock_hz()};
    warned_early_ = from == kLastCount;
    schedule_next();
  }

  // At 0x40 it gives early warning; one count later it resets the chip.
  void schedule_next() {
    if (!on() || count_from_ < kLastCount) return chip_.schedule(*this, kNever);
    const uint64_t due = (count_from_ - kLastCount + (warned_early_ ? 1 : 0)) * clocks_per_count();
    chip_.schedule(*this, clock_.at(due - std::min(counted_, due)));
  }

  void on_time() override {
    if (warned_early_) return expire();
    warned_early_ = true;
    reg_(SR) |= kEarly;
    schedule_next();
    update();
  }

  void update() { set_irq(0, (reg_(SR) & kEarly) != 0 && (reg_(CFR) & kInterrupt) != 0); }

  void expire() {
    chip_.trace("watchdog", 0, name());
    if (rcc() == nullptr) return chip_.request_reset();
    rcc()->reset_chip(Rcc::ResetCause::WindowWatchdog);
  }

  const bool divides_by_128_;  // CFR.WDGTB is three bits, at another place
  uint64_t counted_ = 0;  // cycles of its clock since count_from_, until clock_ started
  TickClock clock_;
  uint32_t count_from_ = 0x7F;
  bool warned_early_ = false;
};

}  // namespace

std::unique_ptr<Peripheral> make_iwdg(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Iwdg>(chip, spec); }
std::unique_ptr<Peripheral> make_wwdg(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Wwdg>(chip, spec); }

}  // namespace costar::target::stm32
