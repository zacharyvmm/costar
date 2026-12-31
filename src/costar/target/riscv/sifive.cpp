// SiFive's peripherals besides the UART, as in the FE310-G002 manual, and the
// test finisher that QEMU's boards have.
#include <algorithm>
#include <array>
#include <format>

#include "costar/target/params.hpp"
#include "costar/target/pins.hpp"
#include "costar/target/riscv/peripherals.hpp"

namespace costar::target::riscv {

namespace {

constexpr uint32_t bit(unsigned index) { return 1u << index; }

// Firmware ends itself by writing here.
class SifiveTest final : public WordPeripheral {
 public:
  SifiveTest(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name) {}
  void reset() override {}
  void state(StateIo&) override {}

 private:
  std::optional<uint32_t> value(uint32_t offset) const override {
    return offset == 0 ? std::optional<uint32_t>(0) : std::nullopt;
  }
  void write_word(uint32_t, uint32_t value) override {
    constexpr uint32_t kFail = 0x3333, kPass = 0x5555, kReset = 0x7777;
    switch (value & 0xFFFF) {
      case kPass: return chip_.stop(0);
      case kFail: return chip_.stop(static_cast<int>(value >> 16));
      case kReset: return chip_.request_reset();
    }
  }
};

// ── PRCI: the clocks (ch. 6) ──────────────────────────────────────────

// Parameters: hfxosc_hz, the crystal (16000000); hfrosc_hz, the ring
// oscillator before its divider (72000000); peripherals, those that run at the
// core's speed: "uart0 uart1 pwm0".
class Prci final : public WordPeripheral {
 public:
  Prci(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name) {
    ParamReader params(spec.params, spec.name);
    crystal_hz_ = params.number("hfxosc_hz", 16'000'000);
    ring_hz_ = params.number("hfrosc_hz", 72'000'000);
    const std::string names = params.get<std::string>("peripherals", "");
    params.finish();
    for (size_t begin = 0; begin < names.size();) {
      const size_t end = std::min(names.find(' ', begin), names.size());
      if (end > begin) clocked_.push_back(names.substr(begin, end - begin));
      begin = end + 1;
    }
  }

  void reset() override {
    ring_ = kEnabled | 0x10 << 16 | 4;
    crystal_ = kEnabled;
    pll_ = kFromCrystal | kBypass | 3 << 10 | 31 << 4 | 1;
    pll_divider_ = kDivideBy1;
    process_monitor_ = 0;
    apply();
  }
  void state(StateIo& io) override { io(ring_, crystal_, pll_, pll_divider_, process_monitor_); }

 private:
  static constexpr uint32_t kEnabled = bit(30), kReady = bit(31);
  static constexpr uint32_t kUsePll = bit(16), kFromCrystal = bit(17), kBypass = bit(18);
  static constexpr uint32_t kDivideBy1 = bit(8);

  std::optional<uint32_t> value(uint32_t offset) const override {
    const auto with_ready = [](uint32_t config) { return config | ((config & kEnabled) != 0 ? kReady : 0); };
    switch (offset) {
      case 0x00: return with_ready(ring_);
      case 0x04: return with_ready(crystal_);
      case 0x08: return pll_ | kReady;
      case 0x0C: return pll_divider_;
      case 0xF0: return process_monitor_;
      default: return std::nullopt;
    }
  }

  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  void write_word(uint32_t offset, uint32_t value) override {
    switch (offset) {
      case 0x00: ring_ = value & (kEnabled | 0x1F'003F); break;
      case 0x04: crystal_ = value & kEnabled; break;
      case 0x08: pll_ = value & 0x7'0FF7; break;
      case 0x0C: pll_divider_ = value & 0x13F; break;
      case 0xF0: process_monitor_ = value; return;
    }
    apply();
  }

  uint64_t ring_rate() const { return ring_hz_ / ((ring_ & 0x3F) + 1); }

  uint64_t pll_rate() const {
    const uint64_t reference = (pll_ & kFromCrystal) != 0 ? crystal_hz_ : ring_rate();
    uint64_t rate = reference;
    if ((pll_ & kBypass) == 0) {
      const uint32_t r = (pll_ & 7) + 1, f = 2 * ((pll_ >> 4 & 0x3F) + 1), q = pll_ >> 10 & 3;
      rate = reference * f / r >> q;
    }
    const bool divided = (pll_divider_ & kDivideBy1) == 0;
    return divided ? rate / (2 * ((pll_divider_ & 0x3F) + 1)) : rate;
  }

  void apply() {
    const bool from_pll = (pll_ & kUsePll) != 0;
    const uint32_t source = !from_pll || (pll_ & kFromCrystal) == 0 ? ring_ : crystal_;
    if ((source & kEnabled) == 0) return unsupported("the oscillator that clocks the core is off");
    const uint64_t rate = from_pll ? pll_rate() : ring_rate();
    if (rate == 0) return unsupported("a core clock of 0 Hz");
    chip_.set_core_clock(rate);
    for (const std::string& name : clocked_) {
      if (Peripheral* peripheral = chip_.find(name)) peripheral->set_clock(rate);
    }
  }

  uint32_t crystal_hz_, ring_hz_;
  std::vector<std::string> clocked_;
  uint32_t ring_ = 0, crystal_ = 0, pll_ = 0, pll_divider_ = 0, process_monitor_ = 0;
};

// ── GPIO (ch. 17) ─────────────────────────────────────────────────────

// Shown to scenarios as a registers device of the same name:
//
//   register 0       levels driven onto the 32 pins from outside, one bit each
//   register 1       levels of the pins configured as outputs
//   registers 32-63  what is done to one pin from outside, a Level: 0 or 1 drives
//                    it, 2 lets go of it, 3 pulls it low and 4 high
//
// A pin that nothing drives has the level of its pull-up, else 0.  A pin given
// to another peripheral isn't an output here; that peripheral's own device
// shows what it does.
//
// `irqs`: one per pin, in order.
class SifiveGpio final : public WordPeripheral {
 public:
  SifiveGpio(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader(spec.params, spec.name).finish();
  }

  std::vector<DeviceSpec> devices() const override {
    return {{.name = name(), .kind = DeviceKind::Registers, .pins = 32, .first_pin_register = 32}};
  }

  void reset() override {
    registers_ = {};
    levels_ = outputs_ = 0;
    refresh();
  }
  void state(StateIo& io) override {
    outside_.state(io);
    io(registers_, levels_, outputs_, shown_);
  }

  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg == 0) {
      outside_.drive_all(value, ~0u);
    } else if (reg >= 32 && reg < 64) {
      outside_.set(reg - 32, value);
    }
    refresh();
  }

 private:
  enum Reg : uint32_t {
    kInputValue, kInputEnable, kOutputEnable, kOutputValue, kPullUp, kDriveStrength, kRiseEnable, kRisePending,
    kFallEnable, kFallPending, kHighEnable, kHighPending, kLowEnable, kLowPending, kFunctionEnable, kFunctionSelect,
    kOutputInvert, kRegisters,
  };

  std::optional<uint32_t> value(uint32_t offset) const override {
    const uint32_t reg = offset / 4;
    if (offset % 4 != 0 || reg >= kRegisters) return std::nullopt;
    return reg == kInputValue ? levels_ & registers_[kInputEnable] : registers_[reg];
  }

  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  void write_word(uint32_t offset, uint32_t value) override {
    const uint32_t reg = offset / 4;
    const bool pending = reg == kRisePending || reg == kFallPending || reg == kHighPending || reg == kLowPending;
    if (pending) {
      registers_[reg] &= ~value;
    } else if (reg != kInputValue) {
      registers_[reg] = value;
    }
    refresh();
  }

  void refresh() {
    const uint32_t driven = registers_[kOutputEnable] & ~registers_[kFunctionEnable];
    const uint32_t outputs = (registers_[kOutputValue] ^ registers_[kOutputInvert]) & driven;
    const uint32_t before = levels_ & registers_[kInputEnable];
    const PinDrive drive{.driven = driven, .high = outputs, .pull_up = registers_[kPullUp] & ~driven};
    levels_ = outside_.levels(drive);
    const uint32_t now = levels_ & registers_[kInputEnable];
    registers_[kRisePending] |= now & ~before;
    registers_[kFallPending] |= before & ~now;
    registers_[kHighPending] |= now;
    registers_[kLowPending] |= ~now;
    if (outputs != outputs_) {
      outputs_ = outputs;
      chip_.set_output(name(), 1, outputs);
    }
    if (drive != shown_) {
      shown_ = drive;
      chip_.drive_pins(name(), drive);
    }
    const uint32_t interrupts = (registers_[kRisePending] & registers_[kRiseEnable]) |
                                (registers_[kFallPending] & registers_[kFallEnable]) |
                                (registers_[kHighPending] & registers_[kHighEnable]) |
                                (registers_[kLowPending] & registers_[kLowEnable]);
    for (unsigned pin = 0; pin < 32 && pin < irqs_.size(); ++pin) {
      chip_.set_irq(irqs_[pin], (interrupts & bit(pin)) != 0);
    }
  }

  const std::vector<unsigned> irqs_;
  std::array<uint32_t, kRegisters> registers_{};
  PinsOutside outside_;
  uint32_t levels_ = 0;
  uint32_t outputs_ = 0;  // what register 1 last said
  PinDrive shown_ = {};   // what drive_pins() last said
};

// ── Counters that run off a clock ─────────────────────────────────────

// The scaled counter with comparators that the watchdog, the real-time clock
// and the PWMs are built from.
class ScaledCounter {
 public:
  void reset() { *this = {}; }
  void state(StateIo& io) { io(base_, since_, hz_, running_); }

  // Counting from `now` on; it keeps its count when stopped.
  void run(Time now, uint64_t hz, bool running) {
    base_ = count(now);
    since_ = now;
    hz_ = hz;
    running_ = running;
  }
  void set(Time now, uint64_t count) {
    base_ = count;
    since_ = now;
  }
  bool running() const { return running_; }
  uint64_t count(Time now) const {
    return running_ ? base_ + ticks_at(now, hz_) - ticks_at(since_, hz_) : base_;
  }
  // When the count gets to `target`; the past if it is there.
  Time reaches(uint64_t target) const {
    if (target <= base_) return since_;
    return running_ ? time_of_tick(ticks_at(since_, hz_) + target - base_, hz_) : kNever;
  }

 private:
  uint64_t base_ = 0;
  Time since_ = 0;
  uint64_t hz_ = 1;
  bool running_ = false;
};

// ── AON: watchdog, real-time clock, backup registers (ch. 12 to 16) ────

// The power management unit is unsupported: putting the chip to sleep stops
// the machine.
//
// `irqs`: watchdog, real-time clock.  Parameters: lfclk_hz (32768).
class SifiveAon final : public WordPeripheral {
 public:
  SifiveAon(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    hz_ = params.number("lfclk_hz", 32'768);
    params.finish();
    if (hz_ == 0) throw std::invalid_argument(spec.name + ": lfclk_hz must not be 0");
  }

  void reset() override {
    watchdog_ = {.compare_mask = 0xFFFF, .count_mask = 0x7FFF'FFFF};
    clock_ = {.compare_mask = 0xFFFF'FFFF, .count_mask = 0xFFFF'FFFF'FFFF};
    unlocked_ = false;
    other_ = {};
    other_[(kOscillator - kFirstOther) / 4] = bit(30) | bit(31) | 0x10 << 16 | 4;
    update();
  }

  void state(StateIo& io) override {
    for (Channel* channel : {&watchdog_, &clock_}) {
      channel->counter.state(io);
      io(channel->config, channel->compare);
    }
    io(unlocked_, other_);
  }

  void on_time() override {
    update();
    const bool bites = watchdog_.pending() && (watchdog_.config & kResets) != 0;
    if (bites) {
      chip_.trace("watchdog", 0, name() + ": the watchdog resets the chip");
      chip_.request_reset();
    }
  }

 private:
  static constexpr uint32_t kWatchdog = 0x000, kWatchdogFeed = 0x018, kWatchdogKey = 0x01C, kClock = 0x040,
                            kConfig = 0x00, kCount = 0x08, kCountHigh = 0x0C, kScaled = 0x10, kCompare = 0x20;
  static constexpr uint32_t kFirstOther = 0x070, kOscillator = 0x070, kBackup = 0x080, kPmu = 0x100, kPmuSleep = 0x148,
                            kPmuKey = 0x14C, kEnd = 0x150;
  static constexpr uint32_t kResets = bit(8), kClearsAtCompare = bit(9), kRuns = bit(12), kRunsAwake = bit(13),
                            kPendingBit = bit(28);

  struct Channel {
    uint32_t compare_mask = 0;
    uint64_t count_mask = 0;
    ScaledCounter counter = {};
    uint32_t config = 0;
    uint32_t compare = 0xFFFF'FFFF;

    bool pending() const { return (config & kPendingBit) != 0; }
    uint64_t threshold() const { return uint64_t{compare & compare_mask} << (config & 0xF); }
    uint32_t scaled(Time now) const { return static_cast<uint32_t>(count(now) >> (config & 0xF)) & compare_mask; }
    uint64_t count(Time now) const { return counter.count(now) & count_mask; }
  };

  std::optional<uint32_t> value(uint32_t offset) const override {
    const bool watchdog = offset < kClock;
    const Channel& channel = watchdog ? watchdog_ : clock_;
    const Time now = chip_.now();
    if (offset < kFirstOther) {
      switch (watchdog ? offset : offset - kClock) {
        case kConfig: return channel.config;
        case kCount: return static_cast<uint32_t>(channel.count(now));
        case kCountHigh: return watchdog ? std::nullopt : std::optional(static_cast<uint32_t>(channel.count(now) >> 32));
        case kScaled: return channel.scaled(now);
        case kCompare: return channel.compare & channel.compare_mask;
        case kWatchdogFeed: return watchdog ? std::optional(0) : std::nullopt;
        case kWatchdogKey: return watchdog ? std::optional<uint32_t>(unlocked_) : std::nullopt;
        default: return std::nullopt;
      }
    }
    if (offset == kPmuKey) return unlocked_;
    if (offset < kEnd && offset % 4 == 0) return other_[(offset - kFirstOther) / 4];
    return std::nullopt;
  }

  std::optional<Time> steady_until(uint32_t offset) const override {
    const Channel& channel = offset < kClock ? watchdog_ : clock_;
    const uint32_t reg = offset % kClock;
    const bool counts = offset < kFirstOther && (reg == kCount || reg == kCountHigh || reg == kScaled);
    return counts ? channel.counter.reaches(channel.counter.count(chip_.now()) + 1) : kNever;
  }

  void write_word(uint32_t offset, uint32_t value) override {
    constexpr uint32_t kKey = 0x51F15E, kFood = 0xD09F00D;
    if (offset == kWatchdogKey || offset == kPmuKey) {
      unlocked_ = value == kKey;
      return;
    }
    const bool needs_key = offset < kClock || offset >= kPmu;
    if (needs_key && !std::exchange(unlocked_, false)) return;
    if (offset == kPmuSleep) return unsupported("putting the chip to sleep (pmusleep)");
    if (offset >= kFirstOther) {
      other_[(offset - kFirstOther) / 4] = value;
      return;
    }
    const Time now = chip_.now();
    if (offset == kWatchdogFeed) {
      if (value == kFood) watchdog_.counter.set(now, 0);
      return update();
    }
    write_channel(offset < kClock ? watchdog_ : clock_, offset % kClock, value);
    update();
  }

  void write_channel(Channel& channel, uint32_t reg, uint32_t value) {
    const Time now = chip_.now();
    const uint64_t count = channel.count(now);
    switch (reg) {
      case kConfig:
        channel.config = value & (0xF | kResets | kClearsAtCompare | kRuns | kRunsAwake | kPendingBit);
        channel.counter.run(now, hz_, (value & (kRuns | kRunsAwake)) != 0);
        break;
      case kCount: channel.counter.set(now, ((count >> 32 << 32) | value) & channel.count_mask); break;
      case kCountHigh: channel.counter.set(now, ((count & 0xFFFF'FFFF) | uint64_t{value} << 32) & channel.count_mask); break;
      case kCompare: channel.compare = value; break;
    }
  }

  void update() {
    const Time now = chip_.now();
    Time next = kNever;
    unsigned irq = 0;
    for (Channel* channel : {&watchdog_, &clock_}) {
      const Time due = channel->counter.reaches(channel->threshold());
      const bool reached = channel->counter.running() && due <= now;
      if (reached) {
        channel->config |= kPendingBit;
        if (channel == &watchdog_ && (channel->config & kClearsAtCompare) != 0) channel->counter.set(now, 0);
      }
      const Time then = channel->counter.reaches(channel->threshold());
      if (channel->counter.running() && then > now) next = std::min(next, then);
      if (irq < irqs_.size()) chip_.set_irq(irqs_[irq], channel->pending());
      ++irq;
    }
    chip_.schedule(*this, next);
  }

  const std::vector<unsigned> irqs_;
  uint32_t hz_;
  Channel watchdog_, clock_;
  bool unlocked_ = false;
  std::array<uint32_t, (kEnd - kFirstOther) / 4> other_{};  // oscillator, backup and PMU registers
};

// ── PWM (ch. 20) ──────────────────────────────────────────────────────

// Shown as a registers device of the same name: 3n is output n's period and
// 3n + 1 its pulse, in nanoseconds (0: not running), written when they change.
// They are the comparators' own: on the chip an output also stays high while
// pwmsticky or pwmdeglitch holds its pending bit.
//
// `irqs`: one per comparator.  Parameters: compare_width (16), the comparators'
// bits; clock_hz (16000000), until the PRCI says otherwise.
class SifivePwm final : public WordPeripheral {
 public:
  SifivePwm(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    width_ = params.number("compare_width", 16);
    hz_ = params.number("clock_hz", 16'000'000);
    params.finish();
    if (width_ < 1 || width_ > 16) throw std::invalid_argument(spec.name + ": compare_width must be 1 to 16");
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }

  void set_clock(uint64_t hz) override {
    counter_.run(chip_.now(), hz, counter_.running());
    hz_ = hz;
    // Interrupts stay as they are, as the count does.  At a reset the PRCI
    // calls this before reset(): old comparators mustn't request any.
    schedule_change();
    show_outputs();
  }

  void reset() override {
    counter_.reset();
    config_ = held_ = 0;
    held_since_ = 0;
    compare_.fill(compare_mask());
    update();
  }

  void state(StateIo& io) override {
    counter_.state(io);
    io(hz_, config_, compare_, shown_, held_, held_since_);
  }

  void on_time() override { update(); }

 private:
  static constexpr uint32_t kConfig = 0x00, kCount = 0x08, kScaled = 0x10, kCompare0 = 0x20;
  static constexpr uint32_t kSticky = bit(8), kClearsAtCompare = bit(9), kDeglitch = bit(10), kRuns = bit(12),
                            kOneShot = bit(13), kCenterOrGang = 0x0F0F'0000;
  static constexpr unsigned kPendingShift = 28;

  uint32_t compare_mask() const { return bit(width_) - 1; }
  unsigned scale() const { return config_ & 0xF; }
  // The counter's length: until comparator 0 clears it, or until it wraps.
  uint64_t period() const {
    const bool cleared = (config_ & kClearsAtCompare) != 0;
    return cleared ? length_until(0) + 1 : uint64_t{1} << (width_ + scale());
  }
  // From the counter's start until comparator `n` is high.
  uint64_t length_until(unsigned n) const { return uint64_t{compare_[n]} << scale(); }
  uint64_t count() const { return counter_.count(chip_.now()) % period(); }
  uint32_t scaled() const { return static_cast<uint32_t>(count() >> scale()) & compare_mask(); }

  std::optional<uint32_t> value(uint32_t offset) const override {
    if (offset == kConfig) return config_ | pending() << kPendingShift;
    if (offset == kCount) return static_cast<uint32_t>(count());
    if (offset == kScaled) return scaled();
    const uint32_t comparator = (offset - kCompare0) / 4;
    return offset % 4 == 0 && comparator < compare_.size() ? std::optional(compare_[comparator]) : std::nullopt;
  }

  void write_word(uint32_t offset, uint32_t value) override {
    const Time now = chip_.now();
    if (offset == kConfig) {
      if ((value & kCenterOrGang) != 0) return unsupported("centred or ganged comparators (pwmcfg)");
      if ((value & kOneShot) != 0) return unsupported("one-shot mode (pwmcfg.pwmenoneshot)");
      const uint64_t kept = count();
      config_ = value & 0x0FFF'FFFF;
      counter_.run(now, hz_, (value & kRuns) != 0);
      go_on_from(kept, value >> kPendingShift);  // firmware clears the pending bits here, or sets them
    } else if (offset == kCount) {
      go_on_from(value & (bit(width_ + 15) - 1), pending());
    } else if (offset >= kCompare0) {
      const uint64_t kept = count();
      const uint32_t held = pending();
      compare_[(offset - kCompare0) / 4] = value & compare_mask();
      go_on_from(kept, held);
    }
    update();
  }

  // A count that is past a new end starts over, which is the end of a period too.
  void go_on_from(uint64_t count, uint32_t held) {
    const bool sticky = (config_ & kSticky) != 0;
    if (count >= period()) {
      const uint64_t scaled = count >> scale() & compare_mask();
      for (unsigned n = 0; n < compare_.size(); ++n) held |= uint32_t{scaled >= compare_[n]} << n;
      if (!sticky) held = 0;
      count = (config_ & kClearsAtCompare) != 0 ? 0 : count % period();
    }
    counter_.set(chip_.now(), count);
    held_ = held;
    held_since_ = count;
  }

  // An output, and its interrupt, is high while the scaled count is at least
  // its comparator.  With pwmdeglitch it then stays high until the counter
  // starts over, with pwmsticky until firmware clears it in pwmcfg.
  uint32_t pending() const {
    const uint64_t total = counter_.count(chip_.now()), begun = total - total % period();
    uint64_t since = total;
    uint32_t high = 0;
    const bool sticky = (config_ & kSticky) != 0, deglitch = (config_ & kDeglitch) != 0;
    if (sticky || (deglitch && held_since_ >= begun)) {
      since = held_since_;
      high = held_;
    } else if (deglitch) {
      since = begun;
    }
    for (unsigned n = 0; n < compare_.size(); ++n) high |= uint32_t{next_high(n, since) <= total} << n;
    return high;
  }
  // The first count from `since` on at which comparator `n` is high.
  uint64_t next_high(unsigned n, uint64_t since) const {
    const uint64_t length = period(), before = length_until(n);
    if (before >= length) return kNever;
    const uint64_t phase = since % length;
    return phase >= before ? since : since - phase + before;
  }

  void update() {
    const uint32_t high = pending();
    for (unsigned n = 0; n < irqs_.size() && n < compare_.size(); ++n) chip_.set_irq(irqs_[n], (high >> n & 1) != 0);
    schedule_change();
    show_outputs();
  }
  void schedule_change() { chip_.schedule(*this, irqs_.empty() ? kNever : next_change()); }

  // The next time a comparator's interrupt changes.
  Time next_change() const {
    if (!counter_.running()) return kNever;
    const uint64_t total = counter_.count(chip_.now()), length = period();
    const bool sticky = (config_ & kSticky) != 0;
    const uint32_t high = pending();
    // Sticky bits only ever rise; others also fall when the counter starts over.
    uint64_t next = sticky ? kNever : total - total % length + length;
    for (unsigned n = 0; n < compare_.size(); ++n) {
      if ((high >> n & 1) == 0) next = std::min(next, next_high(n, total));
    }
    if (next == kNever) return kNever;
    return std::max(counter_.reaches(next), chip_.now() + 1);
  }

  void show_outputs() {
    const uint64_t cycles = counter_.running() ? period() : 0;
    for (unsigned n = 0; n < compare_.size(); ++n) {
      const uint64_t before_high = std::min(length_until(n), cycles);
      show(3 * n, static_cast<uint32_t>(time_of_tick(cycles, hz_)));
      show(3 * n + 1, static_cast<uint32_t>(time_of_tick(cycles - before_high, hz_)));
    }
  }
  void show(unsigned reg, uint32_t value) {
    uint32_t& shown = shown_[reg / 3 * 2 + reg % 3];
    if (shown == value) return;
    shown = value;
    chip_.set_output(name(), reg, value);
  }

  const std::vector<unsigned> irqs_;
  uint32_t width_;
  uint64_t hz_;
  ScaledCounter counter_;
  uint32_t config_ = 0;
  std::array<uint32_t, 4> compare_{};
  uint32_t held_ = 0;        // the pending bits at count held_since_, for the modes that keep them
  uint64_t held_since_ = 0;
  std::array<uint32_t, 8> shown_{};  // the device's registers: period and pulse of each output
};

}  // namespace

std::unique_ptr<Peripheral> make_sifive_test(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SifiveTest>(chip, spec);
}
std::unique_ptr<Peripheral> make_sifive_prci(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Prci>(chip, spec);
}
std::unique_ptr<Peripheral> make_sifive_gpio(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SifiveGpio>(chip, spec);
}
std::unique_ptr<Peripheral> make_sifive_aon(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SifiveAon>(chip, spec);
}
std::unique_ptr<Peripheral> make_sifive_pwm(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SifivePwm>(chip, spec);
}

}  // namespace costar::target::riscv
