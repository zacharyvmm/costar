// The peripherals of Andes' platforms, as in the ATC* data sheets and the drivers
// for them, and the system controller of Egis' ET171, which has them.  The
// interrupt controllers are in interrupts.cpp.
#include <algorithm>
#include <array>
#include <format>
#include <sstream>
#include <utility>

#include "costar/target/params.hpp"
#include "costar/target/pins.hpp"
#include "costar/target/riscv/interrupts.hpp"
#include "costar/target/riscv/peripherals.hpp"

namespace costar::target::riscv {

namespace {

constexpr uint32_t bit(unsigned index) { return 1u << index; }

// The ticks of a clock whose rate may change.
class Ticks {
 public:
  void state(StateIo& io) { io(base_, since_, hz_); }

  uint64_t count(Time now) const { return base_ + ticks_at(now, hz_) - ticks_at(since_, hz_); }
  void set(Time now, uint64_t count) {
    base_ = count;
    since_ = now;
  }
  void run_at(Time now, uint64_t hz) {
    set(now, count(now));
    hz_ = hz;
  }
  // When `ticks` more than at `now` have passed.
  Time after(Time now, uint64_t ticks) const {
    const uint64_t passed = ticks_at(now, hz_);
    return ticks > UINT64_MAX - passed ? kNever : time_of_tick(passed + ticks, hz_);
  }

 private:
  uint64_t base_ = 0;
  Time since_ = 0;
  uint64_t hz_ = 0;
};

// ── PLMT: the machine timer ───────────────────────────────────────────

// mtime at 0 and the hart's mtimecmp at 8.  Parameters: clock_hz (32768), until a
// system controller says what the clock is.
class Plmt final : public WordPeripheral, public Timer {
 public:
  Plmt(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name) {
    ParamReader params(spec.params, spec.name);
    ticks_.run_at(0, params.number("clock_hz", 32'768));
    params.finish();
  }

  uint64_t time() const override { return ticks_.count(chip_.now()); }
  Time next_tick() const override { return ticks_.after(chip_.now(), 1); }

  void set_clock(uint64_t hz) override {
    ticks_.run_at(chip_.now(), hz);
    update();
  }
  void reset() override {
    ticks_.set(chip_.now(), 0);
    compare_ = UINT64_MAX;
    update();
  }
  void on_time() override { update(); }
  void state(StateIo& io) override {
    ticks_.state(io);
    io(compare_);
  }

 private:
  std::optional<uint32_t> value(uint32_t offset) const override {
    switch (offset) {
      case 0x0: return static_cast<uint32_t>(time());
      case 0x4: return static_cast<uint32_t>(time() >> 32);
      case 0x8: return static_cast<uint32_t>(compare_);
      case 0xC: return static_cast<uint32_t>(compare_ >> 32);
      default: return std::nullopt;
    }
  }
  std::optional<Time> steady_until(uint32_t offset) const override {
    if (offset >= 0x8) return kNever;
    const uint64_t to_carry = (uint64_t{1} << 32) - static_cast<uint32_t>(time());
    return ticks_.after(chip_.now(), offset == 0 ? 1 : to_carry);
  }

  void write_word(uint32_t offset, uint32_t value) override {
    const unsigned shift = offset % 8 * 8;
    const auto replace_half = [&](uint64_t whole) {
      return (whole & ~(uint64_t{0xFFFF'FFFF} << shift)) | uint64_t{value} << shift;
    };
    if (offset < 0x8) {
      ticks_.set(chip_.now(), replace_half(time()));
    } else {
      compare_ = replace_half(compare_);
    }
    update();
  }

  void update() {
    const uint64_t now = time();
    const bool due = now >= compare_;
    chip_.set_irq(kHartLines + kTimerInterrupt, due);
    chip_.schedule(*this, due ? kNever : ticks_.after(chip_.now(), compare_ - now));
  }

  Ticks ticks_;
  uint64_t compare_ = UINT64_MAX;
};

// ── ATCPIT100: timers ─────────────────────────────────────────────────

// Four channels, each one timer of 32 bits, two of 16 or four of 8, which count
// down from their reload value and start over.  A new reload value counts from the
// next start.  The PWM modes are unsupported.  Status bits are set whether or not
// the interrupt is enabled.
//
// `irqs`: the interrupt.  Parameters: clock_hz, the APB clock (60000000), until a
// system controller says what it is; ext_hz, the external clock (32768).
class AtcPit final : public WordPeripheral {
 public:
  AtcPit(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    clocks_[1].run_at(0, params.number("clock_hz", 60'000'000));
    clocks_[0].run_at(0, params.number("ext_hz", 32'768));
    params.finish();
  }

  void set_clock(uint64_t hz) override {
    settle();
    clocks_[1].run_at(chip_.now(), hz);
    update();
  }
  void reset() override {
    channels_ = {};
    interrupt_enable_ = status_ = enabled_ = 0;
    update();
  }
  void on_time() override {
    settle();
    update();
  }
  void state(StateIo& io) override {
    for (Ticks& clock : clocks_) clock.state(io);
    for (Channel& channel : channels_) {
      io(channel.control, channel.reload);
      for (Count& timer : channel.timers) io(timer.from, timer.left);
    }
    io(interrupt_enable_, status_, enabled_);
  }

 private:
  static constexpr uint32_t kId = 0x00, kConfig = 0x10, kInterruptEnable = 0x14, kStatus = 0x18, kEnable = 0x1C,
                            kChannels = 0x20, kEnd = 0x60, kControl = 0x0, kReload = 0x4, kCounter = 0x8;
  static constexpr uint32_t kFromApb = bit(3), kMode = 7;

  // `left` ticks before it starts over, at tick `from` of its clock.
  struct Count {
    uint64_t from = 0;
    uint64_t left = 1;
  };
  struct Channel {
    uint32_t control = 0;
    uint32_t reload = 0;
    std::array<Count, 4> timers{};

    // Of its timers, 0 in a mode without.
    unsigned bits() const {
      const uint32_t mode = control & kMode;
      return mode == 1 ? 32 : mode == 2 ? 16 : mode == 3 ? 8 : 0;
    }
    uint32_t mask() const { return bits() == 32 ? ~0u : bit(bits()) - 1; }
    uint64_t period(unsigned timer) const { return uint64_t{reload >> timer * bits() & mask()} + 1; }
  };

  uint64_t clock_of(const Channel& channel) const { return ticks_of(channel).count(chip_.now()); }
  const Ticks& ticks_of(const Channel& channel) const { return clocks_[(channel.control & kFromApb) != 0]; }

  template <class Do>
  void each_running(Do&& what) const {
    for (unsigned c = 0; c < channels_.size(); ++c) {
      const unsigned bits = channels_[c].bits();
      for (unsigned t = 0; bits != 0 && t < 32 / bits; ++t) {
        if ((enabled_ & bit(c * 4 + t)) != 0) what(c, t);
      }
    }
  }

  // The timers' starts up to now.
  void settle() {
    each_running([&](unsigned c, unsigned t) {
      Channel& channel = channels_[c];
      Count& timer = channel.timers[t];
      const uint64_t passed = clock_of(channel) - timer.from;
      if (passed < timer.left) return;
      status_ |= bit(c * 4 + t);
      const uint64_t period = channel.period(t);
      timer.from += timer.left + (passed - timer.left) / period * period;
      timer.left = period;
    });
  }

  uint32_t counter(unsigned c) const {
    const Channel& channel = channels_[c];
    uint32_t all = 0;
    for (unsigned t = 0; channel.bits() != 0 && t < 32 / channel.bits(); ++t) {
      const Count& timer = channel.timers[t];
      uint64_t left = timer.left;
      if ((enabled_ & bit(c * 4 + t)) != 0) {
        const uint64_t passed = clock_of(channel) - timer.from, period = channel.period(t);
        left = passed < left ? left - passed : period - (passed - left) % period;
      }
      all |= (static_cast<uint32_t>(left - 1) & channel.mask()) << t * channel.bits();
    }
    return all;
  }

  std::optional<uint32_t> value(uint32_t offset) const override {
    switch (offset) {
      case kId: return 0x0303'1000;
      case kConfig: return static_cast<uint32_t>(channels_.size());
      case kInterruptEnable: return interrupt_enable_;
      case kStatus: return status_;
      case kEnable: return enabled_;
    }
    if (offset < kChannels || offset >= kEnd) return std::nullopt;
    const unsigned c = (offset - kChannels) / 0x10;
    switch (offset % 0x10) {
      case kControl: return channels_[c].control;
      case kReload: return channels_[c].reload;
      case kCounter: return counter(c);
      default: return std::nullopt;
    }
  }

  std::optional<Time> steady_until(uint32_t offset) const override {
    if (offset < kChannels || offset % 0x10 != kCounter) return kNever;
    const unsigned c = (offset - kChannels) / 0x10;
    if ((enabled_ >> c * 4 & 0xF) == 0) return kNever;
    return ticks_of(channels_[c]).after(chip_.now(), 1);
  }

  void write_word(uint32_t offset, uint32_t value) override {
    settle();
    if (offset == kInterruptEnable) {
      interrupt_enable_ = value & 0xFFFF;
    } else if (offset == kStatus) {
      status_ &= ~value;
    } else if (offset == kEnable) {
      enable(value & 0xFFFF);
    } else if (offset >= kChannels) {
      const unsigned c = (offset - kChannels) / 0x10;
      if (offset % 0x10 == kReload) channels_[c].reload = value;
      if (offset % 0x10 == kControl) control(c, value & 0x1F);
    }
    update();
  }

  void control(unsigned c, uint32_t value) {
    if (value == channels_[c].control) return;
    if ((enabled_ >> c * 4 & 0xF) != 0) return unsupported(std::format("a new mode or clock for channel {} while it runs", c));
    channels_[c].control = value;
  }

  void enable(uint32_t value) {
    const uint32_t before = enabled_;
    for (unsigned index = 0; index < 16; ++index) {
      Channel& channel = channels_[index / 4];
      Count& timer = channel.timers[index % 4];
      const bool was = (before & bit(index)) != 0, on = (value & bit(index)) != 0;
      if (on && channel.bits() == 0) return unsupported(std::format("channel {} in mode {}", index / 4, channel.control & kMode));
      const bool exists = channel.bits() != 0 && index % 4 < 32 / channel.bits();
      if (!exists || on == was) continue;
      if (on) timer = {clock_of(channel), channel.period(index % 4)};
      if (!on) timer.left -= clock_of(channel) - timer.from;
    }
    enabled_ = value;
  }

  // A timer whose status is set changes nothing by starting over.
  void update() {
    if (!irqs_.empty()) chip_.set_irq(irqs_[0], (status_ & interrupt_enable_) != 0);
    Time next = kNever;
    each_running([&](unsigned c, unsigned t) {
      if ((status_ & bit(c * 4 + t)) != 0) return;
      const Count& timer = channels_[c].timers[t];
      next = std::min(next, ticks_of(channels_[c]).after(chip_.now(), timer.left - (clock_of(channels_[c]) - timer.from)));
    });
    chip_.schedule(*this, next);
  }

  const std::vector<unsigned> irqs_;
  std::array<Ticks, 2> clocks_;  // external, APB
  std::array<Channel, 4> channels_;
  uint32_t interrupt_enable_ = 0, status_ = 0, enabled_ = 0;
};

// ── AOSMU: the ET171's clocks and resets ──────────────────────────────

// Its registers' names and reset values are those of Egis' HAL.  The core runs at
// the root clock, and the APB at half of that over its own divider.
//
// The boot ROM, which a reset starts by default, isn't there: the image starts.
// Reset vectors other than that, the sleep modes, and peripherals without a clock or
// held in reset are unsupported.
//
// Parameters: osc_hz, the fast oscillator (205000000); osc_slow_hz, the slow one
// after its divider (34186); apb, the peripherals to tell of the APB clock:
// "mtimer pit0 wdt".
class Aosmu final : public WordPeripheral {
 public:
  Aosmu(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name) {
    ParamReader params(spec.params, spec.name);
    fast_hz_ = params.number("osc_hz", 205'000'000);
    slow_hz_ = params.number("osc_slow_hz", 34'186);
    const std::string names = params.get<std::string>("apb", "");
    params.finish();
    for (size_t begin = 0; begin < names.size();) {
      const size_t end = std::min(names.find(' ', begin), names.size());
      if (end > begin) clocked_.push_back(names.substr(begin, end - begin));
      begin = end + 1;
    }
  }

  void watchdog_reset() { cause_ = kByWatchdog; }
  void reset_pin_low() override { cause_ = kByPin; }

  void reset() override {
    registers_ = {};
    at(kClockSource) = 0x41;
    at(kSecureControl) = 0x40;
    at(kResetVector) = kRom;
    at(kClockEnable) = at(kSoftwareReset) = kAllParts;
    at(kStatus) = 0xFFFF'0000 | cause_;
    at(kPowerMode) = 0xD003'0008;
    at(kPowerMode2) = 0x0020'0000;
    at(kPowerWake) = 0x40;
    at(kPadInputEnable) = ~0u;
    at(kSlowOscillator) = 0x1700'0000;
    at(kFastOscillator) = 0x4070'0000;
    cause_ = 0;
    apply();
  }
  void state(StateIo& io) override { io(registers_, cause_); }

 private:
  static constexpr uint32_t kVersion = 0x00, kClockSource = 0x04, kStraps = 0x08, kSecureControl = 0x0C, kResetVector = 0x10,
                            kClockEnable = 0x14, kSoftwareReset = 0x18, kStatus = 0x1C, kPowerMode = 0x20, kPowerMode2 = 0x24,
                            kPowerWake = 0x28, kPowerPending = 0x2C, kPadInputEnable = 0x70, kLdo30 = 0x200,
                            kSlowOscillator = 0x20C, kFastOscillator = 0x210, kUsbPhy = 0x600;
  static constexpr uint32_t kRom = 0x7000'0000, kAllParts = 0x3F'FFFF;
  static constexpr uint32_t kByPin = bit(14), kByPower = bit(13), kByWatchdog = bit(12), kUsbPowered = bit(31);
  static constexpr uint32_t kResetNow = bit(1) | bit(2), kSleeps = 7;

  uint32_t& at(uint32_t offset) { return registers_[offset / 4]; }
  uint32_t at(uint32_t offset) const { return registers_[offset / 4]; }

  static bool exists(uint32_t offset) {
    return offset % 4 == 0 && (offset <= 0x30 || offset == 0x40 || offset == 0x50 || offset == 0x60 || offset == kPadInputEnable ||
                               (offset >= kLdo30 && offset <= kFastOscillator) || offset == kUsbPhy);
  }

  std::optional<uint32_t> value(uint32_t offset) const override {
    if (!exists(offset)) return std::nullopt;
    return offset == kVersion ? 1 : at(offset);
  }
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  void write_word(uint32_t offset, uint32_t value) override {
    switch (offset) {
      case kVersion:
      case kStraps: return;
      case kClockSource:
        at(offset) = value & 0x7F;
        return apply();
      case kSecureControl:
        at(offset) = value & ~(kResetNow | 1);
        if ((value & kResetNow) == 0) return;
        if (at(kResetVector) != kRom) return unsupported(std::format("a reset to 0x{:x}", at(kResetVector)));
        return chip_.request_reset();
      case kClockEnable:
      case kSoftwareReset:
        at(offset) = value & kAllParts;
        if (at(offset) != kAllParts) {
          unsupported(std::format("peripherals {} (0x{:x})", offset == kClockEnable ? "without a clock" : "held in reset", value));
        }
        return;
      case kStatus: at(offset) = value | kUsbPowered; return;
      case kPowerMode:
        at(offset) = value;
        if ((value & kSleeps) != 0) unsupported("its sleep modes");
        return;
      case kPowerPending: at(offset) &= ~value; return;
      default: at(offset) = value;
    }
  }

  void apply() {
    static constexpr std::array<uint32_t, 7> kDivisors = {1, 2, 3, 4, 6, 8, 16};
    const uint32_t source = at(kClockSource), root_divider = source >> 4 & 7, apb_divider = source >> 1 & 7;
    if (root_divider == 7 || apb_divider == 7) return unsupported("a reserved clock divider");
    const uint64_t root = ((source & 1) != 0 ? fast_hz_ : slow_hz_) / kDivisors[root_divider];
    const uint64_t apb = root / 2 / kDivisors[apb_divider];
    if (apb == 0) return unsupported("an APB clock of 0 Hz");
    chip_.set_core_clock(root);
    for (const std::string& name : clocked_) {
      if (Peripheral* peripheral = chip_.find(name)) peripheral->set_clock(apb);
    }
  }

  uint32_t fast_hz_, slow_hz_;
  std::vector<std::string> clocked_;
  std::array<uint32_t, kUsbPhy / 4 + 1> registers_{};
  uint32_t cause_ = kByPower;  // of the reset that comes next
};

// ── ATCWDT200: the watchdog ───────────────────────────────────────────

// It has two stages: after the first it requests an interrupt, and then, if it may,
// resets the chip after the second.  Feeding it goes back to the first.  Control and
// restart take one write each time the magic number has been written.
//
// `irqs`: the interrupt.  Parameters: clock_hz, the APB clock (60000000), until a
// system controller says what it is; ext_hz, the external clock (32768); smu, the
// system controller to tell of its resets.
class AtcWdt final : public WordPeripheral {
 public:
  AtcWdt(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    clocks_[1].run_at(0, params.number("clock_hz", 60'000'000));
    clocks_[0].run_at(0, params.number("ext_hz", 32'768));
    smu_ = params.get<std::string>("smu", "");
    params.finish();
  }

  void set_clock(uint64_t hz) override {
    clocks_[1].run_at(chip_.now(), hz);
    update();
  }
  void reset() override {
    control_ = 0;
    unlocked_ = expired_ = second_stage_ = false;
    from_ = 0;
    update();
  }
  void state(StateIo& io) override {
    for (Ticks& clock : clocks_) clock.state(io);
    io(control_, unlocked_, expired_, second_stage_, from_);
  }

  void on_time() override {
    if (!second_stage_) {
      expired_ = second_stage_ = true;
      from_ = clock().count(chip_.now());
      return update();
    }
    chip_.trace("watchdog", 0, name() + ": the watchdog resets the chip");
    if (auto* smu = dynamic_cast<Aosmu*>(chip_.find(smu_))) smu->watchdog_reset();
    chip_.request_reset();
  }

 private:
  static constexpr uint32_t kId = 0x00, kControl = 0x10, kRestart = 0x14, kUnlock = 0x18, kStatus = 0x1C;
  static constexpr uint32_t kEnabled = bit(0), kFromApb = bit(1), kInterrupts = bit(2), kResets = bit(3);

  const Ticks& clock() const { return clocks_[(control_ & kFromApb) != 0]; }

  std::optional<uint32_t> value(uint32_t offset) const override {
    switch (offset) {
      case kId: return 0x0300'2012;
      case kControl: return control_;
      case kRestart:
      case kUnlock: return 0;
      case kStatus: return expired_;
      default: return std::nullopt;
    }
  }
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  void write_word(uint32_t offset, uint32_t value) override {
    constexpr uint32_t kKey = 0x5AA5, kFood = 0xCAFE;
    if (offset == kUnlock) {
      unlocked_ = (value & 0xFFFF) == kKey;
    } else if (offset == kStatus) {
      if ((value & 1) != 0) expired_ = false;
    } else if ((offset == kControl || offset == kRestart) && std::exchange(unlocked_, false)) {
      if (offset == kControl) return control(value & 0x7FF);
      if ((value & 0xFFFF) == kFood) start_over();
    }
    update();
  }

  void control(uint32_t value) {
    if ((value & kInterrupts) != 0 && irqs_.empty()) return unsupported("its interrupt, which the board doesn't connect");
    const uint32_t changed = control_ ^ value;
    control_ = value;
    if ((changed & (kEnabled | kFromApb)) != 0) start_over();
    if (second_stage_ && (changed & value & kResets) != 0) from_ = clock().count(chip_.now());
    update();
  }

  void start_over() {
    second_stage_ = false;
    from_ = clock().count(chip_.now());
  }

  void update() {
    if (!irqs_.empty()) chip_.set_irq(irqs_[0], expired_ && (control_ & kInterrupts) != 0);
    const bool runs = (control_ & kEnabled) != 0 && (!second_stage_ || (control_ & kResets) != 0);
    if (!runs) return chip_.schedule(*this, kNever);
    static constexpr std::array<uint8_t, 16> kFirst = {6, 8, 10, 11, 12, 13, 14, 15, 17, 19, 21, 23, 25, 27, 29, 31};
    const unsigned power = second_stage_ ? 7 + (control_ >> 8 & 7) : kFirst[control_ >> 4 & 0xF];
    const uint64_t passed = clock().count(chip_.now()) - from_, all = uint64_t{1} << power;
    chip_.schedule(*this, passed >= all ? chip_.now() : clock().after(chip_.now(), all - passed));
  }

  const std::vector<unsigned> irqs_;
  std::string smu_;
  std::array<Ticks, 2> clocks_;  // external, APB
  uint32_t control_ = 0;
  bool unlocked_ = false, expired_ = false, second_stage_ = false;
  uint64_t from_ = 0;  // the tick at which the stage began
};

// ── ATCGPIO100 ────────────────────────────────────────────────────────

// A registers device like SiFive's GPIO (sifive.cpp): 0, the levels driven from
// outside; 1, the outputs' levels; 32-63, a Level for one pin.  A pin's input is
// its level, also while it is an output.  A pin's status bit is set only while its
// interrupt is enabled.  Debouncing is unsupported.
//
// `irqs`: the interrupt of all pins.  Parameters: pins (32); jumpers, the pairs of its
// pins that are joined on the board, which a [[gpio]] wire does only after a while:
// "4:5 6:7".
class AtcGpio final : public WordPeripheral {
 public:
  AtcGpio(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    pins_ = params.number("pins", 32);
    const std::string jumpers = params.get<std::string>("jumpers", "");
    params.finish();
    if (pins_ == 0 || pins_ > 32) throw std::invalid_argument(spec.name + ": 1 to 32 pins");
    mask_ = pins_ == 32 ? ~0u : bit(pins_) - 1;
    std::istringstream list(jumpers);
    for (std::string pair; list >> pair;) {
      unsigned from = 32, to = 32;
      char colon = 0, more = 0;
      std::istringstream text(pair);
      if (!(text >> from >> colon >> to) || colon != ':' || text >> more || from >= pins_ || to >= pins_) {
        throw std::invalid_argument(std::format("{}: jumpers needs pairs of pins, as \"4:5 6:7\", not \"{}\"", spec.name, pair));
      }
      jumpers_.push_back(bit(from) | bit(to));
    }
  }

  std::vector<DeviceSpec> devices() const override {
    return {{.name = name(), .kind = DeviceKind::Registers, .pins = pins_, .first_pin_register = 32}};
  }

  void reset() override {
    output_ = direction_ = pull_enable_ = pull_down_ = interrupt_enable_ = status_ = 0;
    modes_ = {};
    refresh();
  }
  void state(StateIo& io) override {
    outside_.state(io);
    io(output_, direction_, pull_enable_, pull_down_, interrupt_enable_, status_, modes_, levels_, outputs_, shown_);
  }

  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg == 0) {
      outside_.drive_all(value, mask_);
    } else if (reg >= 32 && reg < 32 + pins_) {
      outside_.set(reg - 32, value);
    }
    refresh();
  }

 private:
  static constexpr uint32_t kId = 0x00, kConfig = 0x10, kIn = 0x20, kOut = 0x24, kDirection = 0x28, kClear = 0x2C, kSet = 0x30,
                            kPullEnable = 0x40, kPullType = 0x44, kInterruptEnable = 0x50, kModes = 0x54, kStatus = 0x64,
                            kDebounceEnable = 0x70, kDebounceControl = 0x74;
  enum Mode : uint32_t { kHigh = 2, kLow = 3, kFalling = 5, kRising = 6, kBoth = 7 };

  std::optional<uint32_t> value(uint32_t offset) const override {
    if (offset >= kModes && offset < kStatus && offset % 4 == 0) return modes_[(offset - kModes) / 4];
    switch (offset) {
      case kId: return 0x0203'1000;
      case kConfig: return bit(31) | bit(30) | pins_;  // it has pulls and interrupts
      case kIn: return levels_;
      case kOut: return output_;
      case kDirection: return direction_;
      case kPullEnable: return pull_enable_;
      case kPullType: return pull_down_;
      case kInterruptEnable: return interrupt_enable_;
      case kStatus: return status_;
      case kClear:
      case kSet:
      case kDebounceEnable:
      case kDebounceControl: return 0;
      default: return std::nullopt;
    }
  }
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  void write_word(uint32_t offset, uint32_t value) override {
    if (offset >= kModes && offset < kStatus) {
      modes_[(offset - kModes) / 4] = value & 0x7777'7777;
      return refresh();
    }
    value &= mask_;
    switch (offset) {
      case kOut: output_ = value; break;
      case kClear: output_ &= ~value; break;
      case kSet: output_ |= value; break;
      case kDirection: direction_ = value; break;
      case kPullEnable: pull_enable_ = value; break;
      case kPullType: pull_down_ = value; break;
      case kInterruptEnable: interrupt_enable_ = value; break;
      case kStatus: status_ &= ~value; break;
      case kDebounceEnable:
        if (value != 0) return unsupported("debouncing");
        break;
    }
    refresh();
  }

  // Those pins, and the ones that jumpers join with them.
  uint32_t joined(uint32_t pins) const {
    for (size_t again = 0; again < jumpers_.size(); ++again) {  // as often as the longest chain needs
      for (const uint32_t pair : jumpers_) {
        if ((pins & pair) != 0) pins |= pair;
      }
    }
    return pins;
  }

  // Where jumpers join outputs that disagree, low wins, as on a wire.
  void refresh() {
    const auto join = [this](uint32_t pins) { return joined(pins); };
    const uint32_t outputs = output_ & direction_, pulled = pull_enable_ & ~direction_;
    const uint32_t low = joined(direction_ & ~output_), driven = low | joined(outputs);
    const PinDrive drive{.driven = driven, .high = driven & ~low, .pull_up = joined(pulled & ~pull_down_),
                         .pull_down = joined(pulled & pull_down_)};
    const uint32_t before = levels_;
    levels_ = outside_.through(join).levels(drive) & mask_;
    for (unsigned pin = 0; pin < pins_; ++pin) {
      const bool was = (before & bit(pin)) != 0, is = (levels_ & bit(pin)) != 0;
      const uint32_t mode = modes_[pin / 8] >> pin % 8 * 4 & 7;
      const bool wants = (mode == kHigh && is) || (mode == kLow && !is) || ((mode == kRising || mode == kBoth) && is && !was) ||
                         ((mode == kFalling || mode == kBoth) && was && !is);
      if (wants) status_ |= bit(pin) & interrupt_enable_;
    }
    if (outputs != outputs_) {
      outputs_ = outputs;
      chip_.set_output(name(), 1, outputs);
    }
    if (drive != shown_) {
      shown_ = drive;
      chip_.drive_pins(name(), drive);
    }
    if (!irqs_.empty()) chip_.set_irq(irqs_[0], (status_ & interrupt_enable_) != 0);
  }

  const std::vector<unsigned> irqs_;
  uint32_t pins_, mask_;
  std::vector<uint32_t> jumpers_;  // each its two pins
  PinsOutside outside_;
  uint32_t output_ = 0, direction_ = 0, pull_enable_ = 0, pull_down_ = 0, interrupt_enable_ = 0, status_ = 0;
  std::array<uint32_t, 4> modes_{};
  uint32_t levels_ = 0;
  uint32_t outputs_ = 0;  // what register 1 last said
  PinDrive shown_ = {};   // what drive_pins() last said
};

}  // namespace

std::unique_ptr<Peripheral> make_andes_plmt(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Plmt>(chip, spec); }
std::unique_ptr<Peripheral> make_andes_pit(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<AtcPit>(chip, spec); }
std::unique_ptr<Peripheral> make_andes_wdt(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<AtcWdt>(chip, spec); }
std::unique_ptr<Peripheral> make_andes_gpio(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<AtcGpio>(chip, spec); }
std::unique_ptr<Peripheral> make_egis_aosmu(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Aosmu>(chip, spec); }

}  // namespace costar::target::riscv
