// The F4's analog-to-digital converters (RM0090 ch. 13), and those of the F1 that they
// descend from (RM0008 ch. 11): regular and injected
// sequences, continuous and discontinuous modes, triggers, DMA, the analog
// watchdog, with real conversion times.
//
// Each is the registers device `adcN`: register c is the voltage on its
// channel c in millivolts, set from outside, and measured at the end of the sampling
// phase of a conversion.  Unless set, the internal channels read 1210 mV (VREFINT),
// 760 mV (the temperature sensor at 25 degrees) and 3300 mV over the VBAT
// divider.  Where the temperature sensor shares channel 18 with VBAT, its
// voltage is register 19.
//
// The F1's converters have no common part, a clock from RCC, other triggers and a
// calibration, which finds nothing to correct; they end a sequence with EOC, know no
// overrun, and read 1200 mV (VREFINT) and 1430 mV (the temperature sensor).
//
// Unsupported: dual and triple modes (ADC_CCR.MULTI; the F1's ADC_CR1.DUALMOD).
//
// Board: `irqs` = the interrupt (all converters share it).  Parameters:
//   vref_mv                 3300
//   temperature_channel     16 or 18
//   vbat_divider            2 or 4
//   f1                      it is the F1's
//   f7                      it is the F7's, with other triggers
// and of the common part:
//   single                  the chip has one converter, so no CDR
#include <algorithm>
#include <array>
#include <format>
#include <string>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/rcc.hpp"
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
// CR2 of the F1
constexpr uint32_t kCalibrate = bit(2), kResetCalibration = bit(3), kInjectedTriggerOn = bit(15), kTriggerOn = bit(20),
                   kF1InjectedSoftwareStart = bit(21), kF1SoftwareStart = bit(22), kF1InternalOn = bit(23);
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
  void on_write(uint32_t reg, uint32_t value) override;
};

class Adc final : public Model, public TriggerListener, public DmaUser {
 public:
  Adc(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table()),
        vref_(static_cast<uint32_t>(std::max<int64_t>(int_param(spec, "vref_mv", 3300), 1))),
        temperature_channel_(static_cast<unsigned>(int_param(spec, "temperature_channel", 16))),
        is_f1_(flag_param(spec, "f1", false)),
        is_f7_(flag_param(spec, "f7", false)) {
    inputs_[17] = is_f1_ ? 1200 : 1210;
    inputs_[18] = static_cast<uint32_t>(3300 / std::max<int64_t>(int_param(spec, "vbat_divider", 2), 1));
    inputs_[temperature_channel_ == 18 ? kSharedTemperature : 16] = is_f1_ ? 1430 : 760;
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }
  void input(std::string_view, uint32_t reg, uint32_t value) override {
    measure();
    if (reg < inputs_.size()) inputs_[reg] = value;
  }

  bool listens(const TriggerSource& source, Trigger what, unsigned line) const override {
    return regular_trigger_is(source, what, line) || injected_trigger_is(source, what, line);
  }

  void triggered(const TriggerSource& source, Trigger what, unsigned line, Edges edges) override {
    if ((reg_(CR2) & kOn) == 0) return;
    // EXTEN and JEXTEN.  The F1 knows rising edges alone.
    const uint32_t wanted = is_f1_ ? uint32_t{kRisingEdge} : bits(reg_(CR2), 28, 2);
    const uint32_t injected_wanted = is_f1_ ? uint32_t{kRisingEdge} : bits(reg_(CR2), 20, 2);
    if ((edges & injected_wanted) != 0 && injected_trigger_is(source, what, line)) start_injected();
    if ((edges & wanted) != 0 && regular_trigger_is(source, what, line)) start_regular();
    update();
  }

  // Measure the input, if the sampling phase is over: something is about to change it, or needs
  // the sample.
  void measure() {
    if (sampled_at_ > chip_.now()) return;
    sampled_at_ = kNever;
    sample_ = convert(channel_);
  }

  // The DMA's last item: no more requests, unless DDS says otherwise.
  void dma_done() override {
    if (!is_f1_ && (reg_(CR2) & (kDmaOn | kDmaGoesOn)) == kDmaOn) dma_over_ = true;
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
    dma_.connect(chip_, name(), this);
    for (const char* timer : {"tim1", "tim2", "tim3", "tim4", "tim5", "tim6", "tim8"}) {
      if (Timer* t = part<Timer>(timer)) t->add_listener(*this);
    }
    if (Exti* exti = part<Exti>("exti")) exti->add_listener(*this);
  }

  bool has_own_clock() const override { return true; }
  void on_reset() override {
    regular_ = injected_ = {};
    converting_ = false;
    converting_injected_ = false;
    channel_ = sample_ = 0;
    unread_ = false;
    dma_over_ = false;
    sampled_at_ = done_at_ = calibrated_at_ = kNever;
    dma_.reset();
  }

  void on_state(StateIo& io) override {
    io(inputs_, regular_.active, regular_.position, injected_.active, injected_.position, converting_, converting_injected_, channel_, sample_, unread_, dma_over_, sampled_at_, done_at_, calibrated_at_);
    dma_.state(io);
  }

  // ── Registers ───────────────────────────────────────────────────────

  std::optional<Time> steady_until(uint32_t reg) const override { return reg == DR ? std::nullopt : std::optional(kNever); }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = reg_(reg);
    if (reg == DR) {
      reg_(SR) &= ~kDone;
      unread_ = false;
      update();
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    measure();
    if (reg == CR2) tell_timers(&Timer::listeners_change);
    switch (reg) {
      case SR: reg_(SR) &= value; break;
      case CR1:
        if (is_f1_ && bits(value, 16, 4) != 0) return unsupported("dual modes (CR1.DUALMOD)");
        reg_(CR1) = is_f1_ ? value & 0x00CF'FFFF : value;
        break;
      case CR2:
        if (is_f1_) write_f1_control(value); else write_control(value);
        break;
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

  // The F1 also starts by a second 1 written to ADON.
  void write_f1_control(uint32_t value) {
    const uint32_t before = reg_(CR2);
    const bool was_on = (before & kOn) != 0;
    reg_(CR2) = (value & 0x009E'F903) | (before & kCalibrate);
    if ((value & kOn) == 0) return stop();
    if (!was_on) {
      const uint64_t hz = adc_hz();
      if (hz > 14'000'000) warn_once(CR2 | 2, std::format("the ADC clock is {} Hz: at most 14 MHz is allowed (RCC_CFGR.ADCPRE)", hz));
    }
    if ((value & kCalibrate) != 0 && (before & kCalibrate) == 0) {
      constexpr uint64_t kCycles = 83;
      reg_(CR2) |= kCalibrate;
      calibrated_at_ = time_add(chip_.now(), adc_time(2 * kCycles));
      schedule_next();
    }
    constexpr uint32_t kStarts = kF1SoftwareStart | kF1InjectedSoftwareStart | kCalibrate | kResetCalibration;
    const bool only_on = was_on && (value & kStarts) == 0 && value == before;
    const bool chosen = (value & kTriggerOn) != 0 && bits(value, 17, 3) == 7;
    const bool injected_chosen = (value & kInjectedTriggerOn) != 0 && bits(value, 12, 3) == 7;
    if ((value & kF1InjectedSoftwareStart) != 0) {
      if (injected_chosen) start_injected(); else warn_once(CR2 | 3, "JSWSTART is set, but JEXTSEL and JEXTTRIG do not choose it: ignored");
    }
    if ((value & kF1SoftwareStart) != 0 && !chosen) {
      warn_once(CR2 | 1 << 8, "SWSTART is set, but EXTSEL and EXTTRIG do not choose it: ignored");
    } else if ((value & kF1SoftwareStart) != 0 || only_on) {
      start_regular();
    }
  }

  void stop() {
    regular_ = injected_ = {};
    converting_ = false;
    sampled_at_ = done_at_ = kNever;
    schedule_next();
  }

  void schedule_next() { chip_.schedule(*this, std::min(done_at_, calibrated_at_)); }

  uint64_t adc_hz() const {
    if (!is_f1_) return clock_hz() / prescaler();
    return clock_hz() == 0 || rcc() == nullptr ? clock_hz() : rcc()->kernel_rate(*this);
  }
  Time adc_time(uint64_t half_cycles) const { return ticks_to_ns(half_cycles, 2 * std::max<uint64_t>(adc_hz(), 1)); }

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
    static constexpr Selection kF7Sources[16] = {
        {"tim1", Trigger::Capture1}, {"tim1", Trigger::Capture2}, {"tim1", Trigger::Capture3}, {"tim2", Trigger::Capture2},
        {"tim5", Trigger::Output},   {"tim4", Trigger::Capture4}, {"tim3", Trigger::Capture4}, {"tim8", Trigger::Output},
        {"tim8", Trigger::Output2},  {"tim1", Trigger::Output},   {"tim1", Trigger::Output2},  {"tim2", Trigger::Output},
        {"tim4", Trigger::Output},   {"tim6", Trigger::Output},   {"-", Trigger::Output},      {"exti", Trigger::ExtiLine, 11}};
    static constexpr Selection kF1Sources[7] = {
        {"tim1", Trigger::Capture1}, {"tim1", Trigger::Capture2}, {"tim1", Trigger::Capture3}, {"tim2", Trigger::Capture2},
        {"tim3", Trigger::Output},   {"tim4", Trigger::Capture4}, {"exti", Trigger::ExtiLine, 11}};
    if (is_f1_) {
      const uint32_t selected = bits(reg_(CR2), 17, 3);
      return (reg_(CR2) & kTriggerOn) != 0 && selected < 7 && is(source, what, line, kF1Sources[selected]);
    }
    const Selection* sources = is_f7_ ? kF7Sources : kSources;
    return bits(reg_(CR2), 28, 2) != 0 && is(source, what, line, sources[bits(reg_(CR2), 24, 4)]);
  }

  bool injected_trigger_is(const TriggerSource& source, Trigger what, unsigned line) const {
    static constexpr Selection kSources[16] = {
        {"tim1", Trigger::Capture4}, {"tim1", Trigger::Output},   {"tim2", Trigger::Capture1}, {"tim2", Trigger::Output},
        {"tim3", Trigger::Capture2}, {"tim3", Trigger::Capture4}, {"tim4", Trigger::Capture1}, {"tim4", Trigger::Capture2},
        {"tim4", Trigger::Capture3}, {"tim4", Trigger::Output},   {"tim5", Trigger::Capture4}, {"tim5", Trigger::Output},
        {"tim8", Trigger::Capture2}, {"tim8", Trigger::Capture3}, {"tim8", Trigger::Capture4}, {"exti", Trigger::ExtiLine, 15}};
    static constexpr Selection kF7Sources[16] = {
        {"tim1", Trigger::Output},   {"tim1", Trigger::Capture4}, {"tim2", Trigger::Output},   {"tim2", Trigger::Capture1},
        {"tim3", Trigger::Capture4}, {"tim4", Trigger::Output},   {"-", Trigger::Output},      {"tim8", Trigger::Capture4},
        {"tim1", Trigger::Output2},  {"tim8", Trigger::Output},   {"tim8", Trigger::Output2},  {"tim3", Trigger::Capture3},
        {"tim5", Trigger::Output},   {"tim3", Trigger::Capture1}, {"tim6", Trigger::Output},   {"-", Trigger::Output}};
    static constexpr Selection kF1Sources[7] = {
        {"tim1", Trigger::Output},   {"tim1", Trigger::Capture4}, {"tim2", Trigger::Output},   {"tim2", Trigger::Capture1},
        {"tim3", Trigger::Capture4}, {"tim4", Trigger::Output},   {"exti", Trigger::ExtiLine, 15}};
    if (is_f1_) {
      const uint32_t selected = bits(reg_(CR2), 12, 3);
      return (reg_(CR2) & kInjectedTriggerOn) != 0 && selected < 7 && is(source, what, line, kF1Sources[selected]);
    }
    const Selection* sources = is_f7_ ? kF7Sources : kSources;
    return bits(reg_(CR2), 20, 2) != 0 && is(source, what, line, sources[bits(reg_(CR2), 16, 4)]);
  }

  static bool is(const TriggerSource& source, Trigger what, unsigned line, const Selection& selection) {
    if (selection.what != what || selection.line != line) return false;
    return dynamic_cast<const Peripheral&>(source).name() == selection.part;
  }

  void tell_timers(void (Timer::*what)()) {
    for (const char* timer : {"tim1", "tim2", "tim3", "tim4", "tim5", "tim6", "tim8"}) {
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
    if (!is_f1_ && (reg_(SR) & kOverrun) != 0) return;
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
    if (converting_ && (converting_injected_ || done_at_ <= chip_.now())) return;
    convert_next(chip_.now());
  }

  void convert_next(Time at) {
    converting_ = injected_.active || regular_.active;
    converting_injected_ = injected_.active;
    if (!converting_) {
      sampled_at_ = done_at_ = kNever;
      return schedule_next();
    }
    const unsigned channel = converting_injected_ ? injected_channel(injected_.position) : regular_channel(regular_.position);
    channel_ = channel;
    static constexpr unsigned kSampling[] = {3, 15, 28, 56, 84, 112, 144, 480};
    const uint32_t time = channel >= kChannels ? 0  // convert() warns
                          : channel >= 10 ? bits(reg_(SMPR1), 3 * (channel - 10), 3) : bits(reg_(SMPR2), 3 * channel, 3);
    static constexpr unsigned kF1HalfCycles[] = {3, 15, 27, 57, 83, 111, 143, 479};
    const uint64_t sampling = is_f1_ ? kF1HalfCycles[time] : 2 * uint64_t{kSampling[time]};
    const auto after = [&](uint64_t half_cycles) {
      if (is_f1_) return time_add(at, adc_time(half_cycles));
      return time_add(at, ticks_to_ns(half_cycles * prescaler(), 2 * std::max<uint64_t>(clock_hz(), 1)));
    };
    sampled_at_ = after(sampling);
    done_at_ = after(sampling + (is_f1_ ? 25 : 2 * resolution()));
    schedule_next();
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
    } else if (is_f1_ && channel >= 16 && (channel == 18 || (reg_(CR2) & kF1InternalOn) == 0 || name() != "adc1")) {
      warn_once(SQR3 | 2, std::format("converts internal channel {}, which {} connects to nothing", channel, name()));
      millivolts = 0;
    }
    const uint64_t steps = uint64_t{1} << resolution();
    return static_cast<uint32_t>(std::min(millivolts * steps / vref_, steps - 1));
  }

  void on_time() override {
    if (calibrated_at_ <= chip_.now()) {
      calibrated_at_ = kNever;
      reg_(CR2) &= ~kCalibrate;
    }
    if (done_at_ > chip_.now()) return schedule_next();
    const Time end = done_at_;
    measure();
    if (converting_injected_) injected_done(); else regular_done();
    convert_next(end);
    update();
  }

  void regular_done() {
    const uint32_t control = reg_(CR2);
    const bool watched_for_overrun = !is_f1_ && (control & (kDmaOn | kEachDone)) != 0;
    if (watched_for_overrun && unread_) {
      reg_(SR) |= kOverrun;  // and no more conversions until it is cleared
      regular_ = {};
      return;
    }
    watch(regular_channel(regular_.position), kWatchRegular);
    reg_(DR) = aligned(sample_);
    unread_ = true;
    const bool last = ++regular_.position >= regular_length();
    if (last || (!is_f1_ && (control & kEachDone) != 0)) reg_(SR) |= kDone;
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
      reg_(SR) |= is_f1_ ? kInjectedDone | kDone : kInjectedDone;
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

  std::vector<Time*> deadlines() override {
    measure();  // a sampling phase that is over doesn't wait for the clock
    return {&sampled_at_, &done_at_, &calibrated_at_};
  }
  void deadlines_moved() override { schedule_next(); }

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
  const bool is_f1_, is_f7_;
  AdcCommon* common_ = nullptr;
  DmaRequest dma_;

  std::array<uint32_t, kChannels + 1> inputs_{};  // millivolts
  Sequence regular_, injected_;
  bool converting_ = false;
  bool converting_injected_ = false;
  unsigned channel_ = 0;  // the one being converted
  uint32_t sample_ = 0;
  bool unread_ = false;    // DR holds a result nobody has read
  bool dma_over_ = false;
  Time sampled_at_ = kNever;  // the end of the sampling phase, until sample_ is taken
  Time done_at_ = kNever, calibrated_at_ = kNever;
};

void AdcCommon::on_write(uint32_t reg, uint32_t value) {
  if (reg != CCR) return;
  if (bits(value, 0, 5) != 0) return unsupported("dual and triple modes (CCR.MULTI)");
  for (const char* name : {"adc1", "adc2", "adc3"}) {
    if (Adc* adc = part<Adc>(name)) adc->measure();
  }
  reg_(CCR) = value;
}

}  // namespace

std::unique_ptr<Peripheral> make_adc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Adc>(chip, spec); }
std::unique_ptr<Peripheral> make_adc_common(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<AdcCommon>(chip, spec);
}

}  // namespace costar::target::stm32
