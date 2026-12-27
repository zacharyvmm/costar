// The F4's analog-to-digital converters (RM0090 ch. 13): regular and injected
// sequences, continuous and discontinuous modes, triggers, DMA, the analog
// watchdog, with real conversion times.
//
// Each is the registers device `adcN`: register c is the voltage on its
// channel c in millivolts, set from outside, and sampled when a conversion of
// the channel starts.  Unless set, the internal channels read 1210 mV (VREFINT),
// 760 mV (the temperature sensor at 25 degrees) and 3300 mV over the VBAT
// divider.  Where the temperature sensor shares channel 18 with VBAT, its
// voltage is register 19.
//
// Unsupported: dual and triple modes (ADC_CCR.MULTI).
//
// Board: `irqs` = the interrupt (all converters share it).  Parameters:
//   vref_mv                 3300
//   temperature_channel     16 or 18
//   vbat_divider            2 or 4
// and of the common part:
//   single                  the chip has one converter, so no CDR
#include <algorithm>
#include <array>
#include <format>
#include <string>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/tim.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  SR = 0x00, CR1 = 0x04, CR2 = 0x08, SMPR1 = 0x0C, SMPR2 = 0x10, JOFR1 = 0x14, HTR = 0x24, LTR = 0x28, SQR1 = 0x2C,
  SQR2 = 0x30, SQR3 = 0x34, JSQR = 0x38, JDR1 = 0x3C, DR = 0x4C,
};
enum : uint32_t { CSR = 0x00, CCR = 0x04, CDR = 0x08 };

// SR
constexpr uint32_t kWatchdog = bit(0), kDone = bit(1), kInjectedDone = bit(2), kInjectedStarted = bit(3), kStarted = bit(4),
                   kOverrun = bit(5);
// CR1
constexpr uint32_t kDoneIe = bit(5), kWatchdogIe = bit(6), kInjectedDoneIe = bit(7), kScan = bit(8), kWatchOne = bit(9),
                   kInjectedAutomatic = bit(10), kDiscontinuous = bit(11), kInjectedDiscontinuous = bit(12),
                   kWatchInjected = bit(22), kWatchRegular = bit(23), kOverrunIe = bit(26);
// CR2
constexpr uint32_t kOn = bit(0), kContinuous = bit(1), kDmaOn = bit(8), kDmaGoesOn = bit(9), kEachDone = bit(10),
                   kLeftAligned = bit(11), kInjectedSoftwareStart = bit(22), kSoftwareStart = bit(30);
// CCR
constexpr uint32_t kVbatOn = bit(22), kInternalOn = bit(23);

constexpr unsigned kChannels = 19;
constexpr unsigned kSharedTemperature = 19;  // the input register, not a channel

// The settings that the converters share.
class AdcCommon final : public Model {
 public:
  AdcCommon(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(flag_param(spec, "single", false))) {}

  unsigned prescaler() const { return 2 * (bits(reg_(CCR), 16, 2) + 1); }
  bool vbat_on() const { return (reg_(CCR) & kVbatOn) != 0; }
  bool internal_on() const { return (reg_(CCR) & kInternalOn) != 0; }

 private:
  static Registers table(bool single) {
    Registers all{{CSR, "CSR"}, {CCR, "CCR"}};
    if (!single) all.push_back({CDR, "CDR"});
    return all;
  }

  uint32_t value(uint32_t reg) const override {
    if (reg != CSR) return reg_(reg);
    uint32_t all = 0;
    unsigned shift = 0;
    for (const char* name : {"adc1", "adc2", "adc3"}) {
      const Peripheral* adc = chip_.find(name);
      if (adc != nullptr) all |= (adc->peek(SR, 4).value_or(0) & 0x3F) << shift;
      shift += 8;
    }
    return all;
  }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg != CCR) return;
    if (bits(value, 0, 5) != 0) return unsupported("dual and triple modes (CCR.MULTI)");
    reg_(CCR) = value;
  }
};

class Adc final : public Model, public TriggerListener {
 public:
  Adc(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table()),
        vref_(static_cast<uint32_t>(std::max<int64_t>(int_param(spec, "vref_mv", 3300), 1))),
        temperature_channel_(static_cast<unsigned>(int_param(spec, "temperature_channel", 16))) {
    inputs_[17] = 1210;
    inputs_[18] = static_cast<uint32_t>(3300 / std::max<int64_t>(int_param(spec, "vbat_divider", 2), 1));
    inputs_[temperature_channel_ == 18 ? kSharedTemperature : 16] = 760;
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }
  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg < inputs_.size()) inputs_[reg] = value;
  }

  bool listens(const TriggerSource& source, Trigger what, unsigned line) const override {
    return regular_trigger_is(source, what, line) || injected_trigger_is(source, what, line);
  }

  void triggered(const TriggerSource& source, Trigger what, unsigned line) override {
    if ((reg_(CR2) & kOn) == 0) return;
    if (injected_trigger_is(source, what, line)) start_injected();
    if (regular_trigger_is(source, what, line)) start_regular();
    update();
  }

 private:
  struct Selection {
    const char* part;
    Trigger what;
    unsigned line = 0;
  };
  // A conversion that is running or waiting for the injected ones.
  struct Sequence {
    bool active = false;
    uint32_t position = 0;
  };

  static Registers table() {
    Registers all = {{SR, "SR"}, {CR1, "CR1"}, {CR2, "CR2"}, {SMPR1, "SMPR1"}, {SMPR2, "SMPR2"}, {HTR, "HTR", 0xFFF},
                     {LTR, "LTR"}, {SQR1, "SQR1"}, {SQR2, "SQR2"}, {SQR3, "SQR3"}, {JSQR, "JSQR"}, {DR, "DR"}};
    for (uint32_t i = 0; i < 4; ++i) {
      all.push_back({JOFR1 + 4 * i, std::format("JOFR{}", i + 1)});
      all.push_back({JDR1 + 4 * i, std::format("JDR{}", i + 1)});
    }
    return all;
  }

  void connect() override {
    common_ = part<AdcCommon>("adc_common");
    dma_.connect(chip_, name());
    for (const char* timer : {"tim1", "tim2", "tim3", "tim4", "tim5", "tim8"}) {
      if (Timer* t = part<Timer>(timer)) t->add_listener(*this);
    }
    if (Exti* exti = part<Exti>("exti")) exti->add_listener(*this);
  }

  void on_reset() override {
    regular_ = injected_ = {};
    converting_ = false;
    converting_injected_ = false;
    sample_ = 0;
    unread_ = false;
    dma_over_ = false;
    dma_.reset();
  }

  void on_state(StateIo& io) override {
    io(inputs_, regular_.active, regular_.position, injected_.active, injected_.position, converting_, converting_injected_, sample_, unread_, dma_over_, done_at_);
    dma_.state(io);
  }

  // ── Registers ───────────────────────────────────────────────────────

  std::optional<Time> steady_until(uint32_t reg) const override { return reg == DR ? std::nullopt : std::optional(kNever); }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = reg_(reg);
    if (reg == DR) {
      reg_(SR) &= ~kDone;
      unread_ = false;
      // The DMA's last item: no more requests, unless DDS says otherwise.
      const bool by_last_dma = (reg_(CR2) & (kDmaOn | kDmaGoesOn)) == kDmaOn && dma_.remaining() == 1;
      if (by_last_dma) dma_over_ = true;
      update();
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CR2) tell_timers(&Timer::listeners_change);
    switch (reg) {
      case SR: reg_(SR) &= value; break;
      case CR2: write_control(value); break;
      case DR: break;
      default:
        if (reg < JDR1) reg_(reg) = value;
    }
    if (reg == CR2) tell_timers(&Timer::listeners_changed);
    update();
  }

  void write_control(uint32_t value) {
    const uint32_t before = reg_(CR2);
    reg_(CR2) = value & ~(kSoftwareStart | kInjectedSoftwareStart);
    if ((value & kDmaOn) == 0) dma_over_ = false;
    if ((value & kOn) == 0) {
      stop();
      if ((value & (kSoftwareStart | kInjectedSoftwareStart)) != 0) warn_once(CR2 | 1, "a conversion is started while ADON is 0: ignored");
      return;
    }
    if ((before & kOn) == 0) check_clock();
    if ((value & kInjectedSoftwareStart) != 0) start_injected();
    if ((value & kSoftwareStart) != 0) start_regular();
  }

  void stop() {
    regular_ = injected_ = {};
    converting_ = false;
    done_at_ = kNever;
    chip_.schedule(*this, kNever);
  }

  unsigned prescaler() const { return common_ == nullptr ? 2 : common_->prescaler(); }

  void check_clock() {
    const uint64_t hz = clock_hz() / prescaler();
    if (hz > 36'000'000) warn_once(CR2 | 2, std::format("the ADC clock is {} Hz: at most 36 MHz is allowed (ADC_CCR.ADCPRE)", hz));
  }

  // ── Triggers ────────────────────────────────────────────────────────

  bool regular_trigger_is(const TriggerSource& source, Trigger what, unsigned line) const {
    static constexpr Selection kSources[16] = {
        {"tim1", Trigger::Capture1}, {"tim1", Trigger::Capture2}, {"tim1", Trigger::Capture3}, {"tim2", Trigger::Capture2},
        {"tim2", Trigger::Capture3}, {"tim2", Trigger::Capture4}, {"tim2", Trigger::Output},   {"tim3", Trigger::Capture1},
        {"tim3", Trigger::Output},   {"tim4", Trigger::Capture4}, {"tim5", Trigger::Capture1}, {"tim5", Trigger::Capture2},
        {"tim5", Trigger::Capture3}, {"tim8", Trigger::Capture1}, {"tim8", Trigger::Output},   {"exti", Trigger::ExtiLine, 11}};
    return bits(reg_(CR2), 28, 2) != 0 && is(source, what, line, kSources[bits(reg_(CR2), 24, 4)]);
  }

  bool injected_trigger_is(const TriggerSource& source, Trigger what, unsigned line) const {
    static constexpr Selection kSources[16] = {
        {"tim1", Trigger::Capture4}, {"tim1", Trigger::Output},   {"tim2", Trigger::Capture1}, {"tim2", Trigger::Output},
        {"tim3", Trigger::Capture2}, {"tim3", Trigger::Capture4}, {"tim4", Trigger::Capture1}, {"tim4", Trigger::Capture2},
        {"tim4", Trigger::Capture3}, {"tim4", Trigger::Output},   {"tim5", Trigger::Capture4}, {"tim5", Trigger::Output},
        {"tim8", Trigger::Capture2}, {"tim8", Trigger::Capture3}, {"tim8", Trigger::Capture4}, {"exti", Trigger::ExtiLine, 15}};
    return bits(reg_(CR2), 20, 2) != 0 && is(source, what, line, kSources[bits(reg_(CR2), 16, 4)]);
  }

  static bool is(const TriggerSource& source, Trigger what, unsigned line, const Selection& selection) {
    if (selection.what != what || selection.line != line) return false;
    return dynamic_cast<const Peripheral&>(source).name() == selection.part;
  }

  void tell_timers(void (Timer::*what)()) {
    for (const char* timer : {"tim1", "tim2", "tim3", "tim4", "tim5", "tim8"}) {
      if (Timer* t = part<Timer>(timer)) (t->*what)();
    }
  }

  // ── Sequences ───────────────────────────────────────────────────────

  uint32_t regular_length() const { return (reg_(CR1) & kScan) != 0 ? bits(reg_(SQR1), 20, 4) + 1 : 1; }
  uint32_t injected_length() const { return bits(reg_(JSQR), 20, 2) + 1; }

  unsigned regular_channel(uint32_t position) const {
    const uint32_t reg = position < 6 ? SQR3 : position < 12 ? SQR2 : SQR1;
    return bits(reg_(reg), 5 * (position % 6), 5);
  }
  // A short injected sequence uses the last places of JSQR.
  unsigned injected_channel(uint32_t position) const {
    return bits(reg_(JSQR), 5 * (4 - injected_length() + position), 5);
  }

  void start_regular() {
    if (regular_.active) return;
    if ((reg_(SR) & kOverrun) != 0) return;
    reg_(SR) |= kStarted;
    regular_.active = true;
    if ((reg_(CR1) & kDiscontinuous) == 0) regular_.position = 0;
    if (!converting_) convert_next(chip_.now());
  }

  void start_injected() {
    if (injected_.active) return;
    reg_(SR) |= kInjectedStarted;
    injected_.active = true;
    if ((reg_(CR1) & kInjectedDiscontinuous) == 0) injected_.position = 0;
    // A regular conversion that is running is given up, and done again after.
    if (!converting_ || !converting_injected_) convert_next(chip_.now());
  }

  void convert_next(Time at) {
    converting_ = injected_.active || regular_.active;
    converting_injected_ = injected_.active;
    if (!converting_) {
      done_at_ = kNever;
      return chip_.schedule(*this, kNever);
    }
    const unsigned channel = converting_injected_ ? injected_channel(injected_.position) : regular_channel(regular_.position);
    static constexpr unsigned kSampling[] = {3, 15, 28, 56, 84, 112, 144, 480};
    const uint32_t time = channel >= kChannels ? 0  // convert() warns
                          : channel >= 10 ? bits(reg_(SMPR1), 3 * (channel - 10), 3) : bits(reg_(SMPR2), 3 * channel, 3);
    const uint64_t cycles = kSampling[time] + resolution();
    sample_ = convert(channel);
    done_at_ = at + ticks_to_ns(cycles * prescaler(), std::max<uint64_t>(clock_hz(), 1));
    chip_.schedule(*this, done_at_);
  }

  unsigned resolution() const { return 12 - 2 * bits(reg_(CR1), 24, 2); }

  uint32_t convert(unsigned channel) {
    if (channel >= kChannels) {
      warn_once(SQR3 | 1, std::format("converts channel {}, which does not exist", channel));
      return 0;
    }
    uint32_t millivolts = inputs_[channel];
    const bool internal = channel >= 16 && name() == "adc1";
    if (internal && common_ != nullptr) {
      const bool vbat = channel == 18 && common_->vbat_on();
      if (channel == 18 && temperature_channel_ == 18 && !vbat) millivolts = inputs_[kSharedTemperature];
      if (!vbat && !common_->internal_on()) {
        warn_once(SQR3 | 2, std::format("converts internal channel {} without TSVREFE or VBATE (ADC_CCR)", channel));
        millivolts = 0;
      }
    }
    const uint64_t steps = uint64_t{1} << resolution();
    return static_cast<uint32_t>(std::min(millivolts * steps / vref_, steps - 1));
  }

  void on_time() override {
    const Time end = done_at_;
    if (converting_injected_) injected_done(); else regular_done();
    convert_next(end);
    update();
  }

  void regular_done() {
    const uint32_t control = reg_(CR2);
    const bool watched_for_overrun = (control & (kDmaOn | kEachDone)) != 0;
    if (watched_for_overrun && unread_) {
      reg_(SR) |= kOverrun;  // and no more conversions until it is cleared
      regular_ = {};
      return;
    }
    watch(regular_channel(regular_.position), kWatchRegular);
    reg_(DR) = aligned(sample_);
    unread_ = true;
    const bool last = ++regular_.position >= regular_length();
    if (last || (control & kEachDone) != 0) reg_(SR) |= kDone;
    if (last) {
      regular_.position = 0;
      if ((reg_(CR1) & kInjectedAutomatic) != 0) start_after_regular();
      regular_.active = (control & kContinuous) != 0;
    } else if ((reg_(CR1) & kDiscontinuous) != 0) {
      const uint32_t group = bits(reg_(CR1), 13, 3) + 1;
      regular_.active = regular_.position % group != 0;
    }
  }

  void start_after_regular() {
    injected_ = {.active = true, .position = 0};
    reg_(SR) |= kInjectedStarted;
  }

  void injected_done() {
    watch(injected_channel(injected_.position), kWatchInjected);
    const auto offset = static_cast<int32_t>(bits(reg_(JOFR1 + 4 * injected_.position), 0, 12));
    const int32_t result = static_cast<int32_t>(sample_) - offset;
    const bool left = (reg_(CR2) & kLeftAligned) != 0;
    reg_(JDR1 + 4 * injected_.position) = static_cast<uint32_t>(left ? result * 8 : result) & 0xFFFF;
    const bool last = ++injected_.position >= ((reg_(CR1) & kScan) != 0 ? injected_length() : 1);
    if (last) {
      reg_(SR) |= kInjectedDone;
      injected_ = {};
    } else if ((reg_(CR1) & kInjectedDiscontinuous) != 0) {
      injected_.active = false;
    }
  }

  uint32_t aligned(uint32_t sample) const {
    if ((reg_(CR2) & kLeftAligned) == 0) return sample;
    return resolution() == 6 ? sample << 2 : sample << (16 - resolution());
  }

  void watch(unsigned channel, uint32_t enable) {
    const uint32_t control = reg_(CR1);
    if ((control & enable) == 0) return;
    if ((control & kWatchOne) != 0 && bits(control, 0, 5) != channel) return;
    const uint32_t level = sample_ << (12 - resolution());
    if (level > bits(reg_(HTR), 0, 12) || level < bits(reg_(LTR), 0, 12)) reg_(SR) |= kWatchdog;
  }

  void on_clock() override {
    if (clock_hz() == 0) stop();
  }

  void update() {
    const uint32_t status = reg_(SR);
    const uint32_t control = reg_(CR1);
    const auto active = [&](uint32_t flag, uint32_t enable) { return (status & flag) != 0 && (control & enable) != 0; };
    set_irq(0, active(kDone, kDoneIe) || active(kInjectedDone, kInjectedDoneIe) || active(kWatchdog, kWatchdogIe) ||
                   active(kOverrun, kOverrunIe));
    dma_.set((reg_(CR2) & kDmaOn) != 0 && unread_ && !dma_over_ && (status & kOverrun) == 0);
  }

  const uint32_t vref_;
  const unsigned temperature_channel_;
  AdcCommon* common_ = nullptr;
  DmaRequest dma_;

  std::array<uint32_t, kChannels + 1> inputs_{};  // millivolts
  Sequence regular_, injected_;
  bool converting_ = false;
  bool converting_injected_ = false;
  uint32_t sample_ = 0;
  bool unread_ = false;    // DR holds a result nobody has read
  bool dma_over_ = false;
  Time done_at_ = kNever;
};

}  // namespace

std::unique_ptr<Peripheral> make_adc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Adc>(chip, spec); }
std::unique_ptr<Peripheral> make_adc_common(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<AdcCommon>(chip, spec);
}

}  // namespace costar::target::stm32
