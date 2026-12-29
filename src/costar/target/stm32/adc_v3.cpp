// The analog-to-digital converters of the families after the F4: those with a sequencer
// of ranks and injected conversions (F3, L4, G4, WB; RM0351 ch. 18, RM0440 ch. 21), and
// the smaller ones of the F0, L0 and G0, which convert a set of channels (RM0091 ch. 13,
// RM0444 ch. 15).
//
// Each is the registers device `adcN`: register c is the voltage on its channel c in
// millivolts, set from outside, and sampled when a conversion of the channel starts.
// Unless set, the internal channels read what the board's `internal` makes of them:
// 1212 mV (vrefint), 760 mV (temperature: 30 degrees) and a third of 3300 mV (vbat).
//
// Calibration takes its time and finds nothing to correct.
//
// Unsupported: dual modes (CCR.DUAL), triggered oversampling, the G4's gain
// compensation and its special sampling modes.
//
// Board: `irqs` = the interrupt (converters may share it).  Parameters:
//   layout              l4 (and WB), g4, f3; f0, l0, g0
//   triggers            what each value of EXTSEL is: "tim1_cc1 tim1_trgo exti11 -"
//   injected_triggers   ... and of JEXTSEL
//   internal            "0:vrefint 17:temperature 18:vbat"
//   vref_mv             3300
//   common              the part with CCR (adc_common)
// and of that part:
//   adcs                its converters: "adc1 adc2"
//   small               it has CCR alone (F0, L0, G0)
#include <algorithm>
#include <array>
#include <bit>
#include <format>
#include <stdexcept>
#include <string>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/tim.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  ISR = 0x00, IER = 0x04, CR = 0x08, CFGR = 0x0C, CFGR2 = 0x10, SMPR1 = 0x14, SMPR2 = 0x18, TR1 = 0x20, TR2 = 0x24,
  CHSELR = 0x28, TR3 = 0x28, SMALL_TR3 = 0x2C, SQR1 = 0x30, DR = 0x40, JSQR = 0x4C, OFR1 = 0x60, JDR1 = 0x80, AWD2CR = 0xA0,
  AWD3CR = 0xA4, DIFSEL = 0xB0, CALFACT = 0xB4, GCOMP = 0xC0,
};
enum : uint32_t { CSR = 0x00, CCR = 0x08, CDR = 0x0C };

// ISR, and IER's enables of the same flags
constexpr uint32_t kReady = bit(0), kSampled = bit(1), kDone = bit(2), kSequenceDone = bit(3), kOverrun = bit(4),
                   kInjectedDone = bit(5), kInjectedSequenceDone = bit(6), kWatchdog1 = bit(7), kCalibrated = bit(11),
                   kChannelsReady = bit(13);
// CR
constexpr uint32_t kOn = bit(0), kOff = bit(1), kStart = bit(2), kInjectedStart = bit(3), kStop = bit(4), kInjectedStop = bit(5),
                   kCalibrate = bit(31), kCrSettings = 0x7000'0000;
// CFGR
constexpr uint32_t kDmaOn = bit(0), kDmaGoesOn = bit(1), kBackwards = bit(2), kOverwrites = bit(12), kContinuous = bit(13),
                   kWaits = bit(14), kDiscontinuous = bit(16), kInjectedDiscontinuous = bit(20), kInOrder = bit(21),
                   kWatchOne = bit(22), kWatchRegular = bit(23), kWatchInjected = bit(24), kInjectedAutomatic = bit(25);
// CFGR2
constexpr uint32_t kOversample = bit(0), kOversampleInjected = bit(1), kTriggeredOversampling = bit(9);
// CCR
constexpr uint32_t kReferenceOn = bit(22), kTemperatureOn = bit(23), kBatteryOn = bit(24);

constexpr unsigned kChannels = 20;

enum class Internal : uint8_t { No, Reference, Temperature, Battery };

class AdcCommonV3 final : public Model {
 public:
  AdcCommonV3(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(flag_param(spec, "small", false))), adcs_(words(text_param(spec, "adcs", "adc1"))) {}

  uint32_t control() const { return reg_(CCR); }

 private:
  static Registers table(bool small) {
    if (small) return {{CCR, "CCR"}};
    return {{CSR, "CSR"}, {CCR, "CCR"}, {CDR, "CDR"}};
  }
  uint32_t value(uint32_t reg) const override {
    if (reg != CSR) return reg_(reg);
    uint32_t all = 0;
    for (size_t i = 0; i < std::min<size_t>(adcs_.size(), 2); ++i) {
      if (const Peripheral* adc = chip_.find(adcs_[i])) all |= (adc->peek(ISR, 4).value_or(0) & 0x7FF) << 16 * i;
    }
    return all;
  }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg != CCR) return;
    if (has(CSR) && bits(value, 0, 5) != 0) return unsupported("dual modes (CCR.DUAL)");
    reg_(CCR) = value;
  }

  const std::vector<std::string> adcs_;
};

// Where the families differ.
struct Layout {
  bool small = false;       // one sequence of channels, without injected conversions
  bool oversamples = true;
  bool prescales = true;    // CCR.PRESC
  bool has_order = false;   // CHSELR may list ranks, and CCRDY says when it is taken
  unsigned align_bit = 5;
  unsigned trigger_low = 6, trigger_width = 4;            // CFGR.EXTSEL
  unsigned injected_width = 4;                            // JSQR.JEXTSEL, before the fields that follow
  std::array<uint16_t, 8> sampling{};                     // in half cycles
  unsigned calibration_cycles = 116;
};

constexpr std::array<uint16_t, 8> kL4Sampling = {5, 13, 25, 49, 95, 185, 495, 1281}, kF3Sampling = {3, 5, 9, 15, 39, 123, 363, 1203},
                                  kG0Sampling = {3, 7, 15, 25, 39, 79, 159, 321}, kF0Sampling = {3, 15, 27, 57, 83, 111, 143, 479};

Layout layout_of(const PeripheralSpec& spec) {
  const std::string name = text_param(spec, "layout", "l4");
  if (name == "l4") return {.sampling = kL4Sampling};
  if (name == "g4") return {.align_bit = 15, .trigger_low = 5, .trigger_width = 5, .injected_width = 5, .sampling = kL4Sampling};
  if (name == "f3") return {.oversamples = false, .prescales = false, .sampling = kF3Sampling, .calibration_cycles = 112};
  if (name == "g0") return {.small = true, .has_order = true, .trigger_width = 3, .sampling = kG0Sampling, .calibration_cycles = 82};
  if (name == "l0") return {.small = true, .trigger_width = 3, .sampling = kG0Sampling, .calibration_cycles = 83};
  if (name == "f0") {
    return {.small = true, .oversamples = false, .prescales = false, .trigger_width = 3, .sampling = kF0Sampling, .calibration_cycles = 83};
  }
  throw std::invalid_argument(spec.name + ": layout must be l4, g4, f3, g0, l0 or f0");
}

Registers table(const PeripheralSpec& spec) {
  const Layout layout = layout_of(spec);
  const std::string name = text_param(spec, "layout", "l4");
  Registers all = {{ISR, "ISR", 0, ~0u}, {IER, "IER"}, {CR, "CR", layout.small ? 0 : 0x2000'0000u}, {DR, "DR"}};
  const auto add = [&](uint32_t offset, std::string text, uint32_t reset = 0) { all.push_back({offset, std::move(text), reset}); };
  if (layout.small) {
    add(CFGR, "CFGR1");
    add(CFGR2, "CFGR2");
    add(SMPR1, "SMPR");
    add(TR1, name == "g0" ? "AWD1TR" : "TR", 0x0FFF'0000);
    add(CHSELR, "CHSELR");
    if (name == "g0") {
      add(TR2, "AWD2TR", 0x0FFF'0000);
      add(SMALL_TR3, "AWD3TR", 0x0FFF'0000);
      add(AWD2CR, "AWD2CR");
      add(AWD3CR, "AWD3CR");
    }
    if (name != "f0") add(CALFACT, "CALFACT");
    return all;
  }
  add(CFGR, "CFGR", name == "f3" ? 0 : 0x8000'0000);
  if (layout.oversamples) add(CFGR2, "CFGR2");
  add(SMPR1, "SMPR1");
  add(SMPR2, "SMPR2");
  add(TR1, "TR1", 0x0FFF'0000);
  add(TR2, "TR2", 0x00FF'0000);
  add(TR3, "TR3", 0x00FF'0000);
  for (uint32_t i = 0; i < 4; ++i) {
    add(SQR1 + 4 * i, std::format("SQR{}", i + 1));
    add(OFR1 + 4 * i, std::format("OFR{}", i + 1));
    add(JDR1 + 4 * i, std::format("JDR{}", i + 1));
  }
  add(JSQR, "JSQR");
  add(AWD2CR, "AWD2CR");
  add(AWD3CR, "AWD3CR");
  add(DIFSEL, "DIFSEL");
  add(CALFACT, "CALFACT");
  if (name == "g4") add(GCOMP, "GCOMP");
  return all;
}

class AdcV3 final : public Model, public TriggerListener {
 public:
  AdcV3(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(spec)),
        layout_(layout_of(spec)),
        vref_(static_cast<uint32_t>(std::max<int64_t>(int_param(spec, "vref_mv", 3300), 1))),
        common_name_(text_param(spec, "common", "adc_common")),
        regular_triggers_(parse_triggers(text_param(spec, "triggers", ""))),
        injected_triggers_(parse_triggers(text_param(spec, "injected_triggers", ""))) {
    for (const std::string& text : words(text_param(spec, "internal", ""))) add_internal(text);
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }
  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg < inputs_.size()) inputs_[reg] = value;
  }

  bool listens(const TriggerSource& source, Trigger what, unsigned line) const override {
    return regular_trigger_is(source, what, line) || injected_trigger_is(source, what, line);
  }

  void triggered(const TriggerSource& source, Trigger what, unsigned line) override {
    if (injected_trigger_is(source, what, line)) start_injected();
    if (regular_trigger_is(source, what, line)) start_regular();
    update();
  }

  void clocks_changed() override {
    if (stopped_ && adc_hz() != 0) convert_next(chip_.now());
  }

 private:
  struct Selection {
    std::string part;  // empty: not modelled
    Trigger what = Trigger::Output;
    unsigned line = 0;
  };
  struct Sequence {
    bool active = false;  // converting, or waiting for the injected ones or for DR to be read
    uint32_t position = 0;
  };

  // ── The board ───────────────────────────────────────────────────────

  std::vector<Selection> parse_triggers(const std::string& text) const {
    std::vector<Selection> all;
    for (const std::string& word : words(text)) {
      if (word == "-") {
        all.push_back({});
      } else if (word.starts_with("exti")) {
        all.push_back({"exti", Trigger::ExtiLine, static_cast<unsigned>(std::stoul(word.substr(4)))});
      } else {
        const size_t mark = word.find('_');
        const std::string part = word.substr(0, mark), signal = mark == std::string::npos ? "" : word.substr(mark + 1);
        static constexpr std::pair<std::string_view, Trigger> kSignals[] = {{"trgo", Trigger::Output}, {"trgo2", Trigger::Output2}, {"cc1", Trigger::Capture1},
                                                                            {"cc2", Trigger::Capture2}, {"cc3", Trigger::Capture3},
                                                                            {"cc4", Trigger::Capture4}};
        const auto known = std::ranges::find(kSignals, signal, &std::pair<std::string_view, Trigger>::first);
        if (known == std::end(kSignals)) throw std::invalid_argument(name() + ": triggers are written \"tim1_cc1 tim2_trgo exti11 -\"");
        all.push_back({part, known->second});
      }
    }
    return all;
  }

  void add_internal(const std::string& text) {
    const size_t colon = text.find(':');
    const std::string what = colon == std::string::npos ? "" : text.substr(colon + 1);
    const Internal kind = what == "vrefint" ? Internal::Reference : what == "temperature" ? Internal::Temperature
                          : what == "vbat" ? Internal::Battery : Internal::No;
    const unsigned long channel = kind == Internal::No ? kChannels : std::stoul(text);
    if (channel >= kChannels) throw std::invalid_argument(name() + ": internal is written \"0:vrefint 17:temperature 18:vbat\"");
    internal_[channel] = kind;
    inputs_[channel] = kind == Internal::Reference ? 1212 : kind == Internal::Temperature ? 760 : 1100;
  }

  void connect() override {
    common_ = part<AdcCommonV3>(common_name_);
    dma_.connect(chip_, name());
    std::vector<std::string> parts;
    for (const auto* triggers : {&regular_triggers_, &injected_triggers_}) {
      for (const Selection& selection : *triggers) {
        if (!selection.part.empty() && std::ranges::find(parts, selection.part) == parts.end()) parts.push_back(selection.part);
      }
    }
    for (const std::string& name : parts) {
      if (Timer* timer = part<Timer>(name)) {
        timer->add_listener(*this);
        timers_.push_back(timer);
      }
      if (Exti* exti = part<Exti>(name)) exti->add_listener(*this);
    }
  }

  bool has_own_clock() const override { return true; }
  void on_reset() override {
    regular_ = injected_ = {};
    converting_ = converting_injected_ = stopped_ = unread_ = dma_over_ = false;
    sample_ = 0;
    done_at_ = ready_at_ = calibrated_at_ = kNever;
    dma_.reset();
  }

  void on_state(StateIo& io) override {
    io(inputs_, regular_.active, regular_.position, injected_.active, injected_.position, converting_, converting_injected_,
       stopped_, sample_, unread_, dma_over_, done_at_, ready_at_, calibrated_at_);
    dma_.state(io);
  }

  // A conversion begins again instead (on_clock).
  std::vector<Time*> deadlines() override { return {&ready_at_, &calibrated_at_}; }
  void deadlines_moved() override { schedule_next(); }

  void on_clock() override {
    if (clock_hz() == 0 && converting_) {  // goes on where it was, a conversion later
      stopped_ = true;
      done_at_ = kNever;
      schedule_next();
    } else if (stopped_ && clock_hz() != 0) {
      convert_next(chip_.now());
    }
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = reg_(reg);
    if (reg != DR) return result;
    // The DMA's last item: no more requests, unless DMACFG says otherwise.
    const bool by_last_dma = (reg_(CFGR) & (kDmaOn | kDmaGoesOn)) == kDmaOn && dma_.remaining() == 1;
    if (by_last_dma) dma_over_ = true;
    reg_(ISR) &= ~kDone;
    unread_ = false;
    if (regular_.active && !converting_) convert_next(chip_.now());  // WAIT, AUTDLY
    update();
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    const bool changes_triggers = reg == CFGR || reg == JSQR || reg == CR;
    if (changes_triggers) tell_timers(&Timer::listeners_change);
    switch (reg) {
      case ISR:
        reg_(ISR) &= ~value;
        if ((value & kDone) != 0) {
          unread_ = false;
          if (regular_.active && !converting_) convert_next(chip_.now());
        }
        break;
      case CR: write_control(value); break;
      case CFGR: write_configuration(value); break;
      case CFGR2:
        if ((value & kTriggeredOversampling) != 0) return unsupported("triggered oversampling (CFGR2.TROVS)");
        if (!layout_.small && (value & 0x0E01'0000) != 0) return unsupported("gain compensation or a special sampling mode (CFGR2)");
        reg_(CFGR2) = value;
        break;
      case CHSELR:
        if (layout_.small) {
          if ((reg_(CR) & kStart) != 0) {
            warn_once(CHSELR | 1, "CHSELR is written during conversions: ignored");
            break;
          }
          reg_(ISR) |= layout_.has_order ? kChannelsReady : 0;
        }
        reg_(reg) = value;
        break;
      case DR: break;
      default:
        if (reg < JDR1 || reg > JDR1 + 12) reg_(reg) = value;
    }
    if (changes_triggers) tell_timers(&Timer::listeners_changed);
    update();
  }

  void write_configuration(uint32_t value) {
    const uint32_t before = reg_(CFGR);
    reg_(CFGR) = value;
    if ((value & kDmaOn) == 0 || (before & kDmaOn) == 0) dma_over_ = false;
    if (layout_.has_order && ((before ^ value) & (kBackwards | kInOrder)) != 0) reg_(ISR) |= kChannelsReady;
  }

  // Bits that start something: writing 0 leaves them.
  void write_control(uint32_t value) {
    value &= ~(reg_(CR) & (kStart | kInjectedStart));  // a read and write of CR around ADSTP starts nothing
    reg_(CR) = (reg_(CR) & ~kCrSettings) | (value & kCrSettings);
    const bool on = (reg_(CR) & kOn) != 0;
    if ((value & kCalibrate) != 0 && (reg_(CR) & kCalibrate) == 0) {
      if (on) {
        warn_once(CR | 1, "a calibration is started while ADEN is 1: ignored");
      } else {
        reg_(CR) |= kCalibrate;
        calibrated_at_ = time_add(chip_.now(), adc_time(2 * layout_.calibration_cycles));
      }
    }
    if ((value & kOn) != 0 && !on) {
      if ((reg_(CR) & kCalibrate) != 0) {
        warn_once(CR | 2, "ADEN is set during the calibration: ignored");
      } else {
        reg_(CR) |= kOn;
        ready_at_ = time_add(chip_.now(), microseconds(1));
        check_clock();
      }
    }
    if ((value & kStop) != 0) {
      reg_(CR) &= ~kStart;
      regular_ = {};
    }
    if ((value & kInjectedStop) != 0) {
      reg_(CR) &= ~kInjectedStart;
      injected_ = {};
    }
    if ((value & (kStop | kInjectedStop)) != 0 && converting_ && !(converting_injected_ ? injected_ : regular_).active) convert_next(chip_.now());
    if ((value & kOff) != 0 && on) {
      reg_(CR) &= ~(kOn | kStart | kInjectedStart);
      reg_(ISR) &= ~kReady;
      regular_ = injected_ = {};
      converting_ = stopped_ = false;
      done_at_ = ready_at_ = kNever;
    }
    if ((value & (kStart | kInjectedStart)) != 0 && (reg_(CR) & kOn) == 0) {
      warn_once(CR | 3, "a conversion is started while ADEN is 0: ignored");
      value &= ~(kStart | kInjectedStart);
    }
    if ((value & kInjectedStart) != 0 && !layout_.small && (reg_(CR) & kInjectedStart) == 0) {
      reg_(CR) |= kInjectedStart;
      check_trigger(injected_triggers_, injected_edges(), injected_selection(), "JSQR.JEXTSEL");
      if (injected_edges() == 0) start_injected();
    }
    if ((value & kStart) != 0 && (reg_(CR) & kStart) == 0) {
      reg_(CR) |= kStart;
      regular_.position = 0;
      unread_ = false;
      check_trigger(regular_triggers_, regular_edges(), regular_selection(), "CFGR.EXTSEL");
      if (regular_edges() == 0) start_regular();
    }
    schedule_next();
  }

  // ── The clock ───────────────────────────────────────────────────────

  uint32_t common_control() const { return common_ == nullptr ? 0 : common_->control(); }

  uint64_t adc_hz() const {
    if (clock_hz() == 0) return 0;
    if (layout_.small) {
      static constexpr unsigned kDivisors[] = {1, 2, 4, 1};
      if (const uint32_t mode = bits(reg_(CFGR2), 30, 2); mode != 0) return clock_hz() / kDivisors[mode];
    } else if (const uint32_t mode = bits(common_control(), 16, 2); mode != 0) {
      return clock_hz() >> (mode - 1);
    }
    const uint64_t input = rcc() != nullptr ? rcc()->kernel_rate(*this) : clock_hz();
    static constexpr unsigned kPrescalers[] = {1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256};
    return layout_.prescales ? input / kPrescalers[std::min(bits(common_control(), 18, 4), 11u)] : input;
  }

  void check_clock() {
    if (adc_hz() == 0) warn_once(CR | 4 << 8, "the ADC is switched on, but the clock chosen for it is off");
  }

  Time adc_time(uint64_t half_cycles) const { return ticks_to_ns(half_cycles, 2 * std::max<uint64_t>(adc_hz(), 1)); }

  // ── Triggers ────────────────────────────────────────────────────────

  uint32_t regular_edges() const { return bits(reg_(CFGR), 10, 2); }
  uint32_t regular_selection() const { return bits(reg_(CFGR), layout_.trigger_low, layout_.trigger_width); }
  uint32_t injected_edges() const { return bits(reg_(JSQR), 2 + layout_.injected_width, 2); }
  uint32_t injected_selection() const { return bits(reg_(JSQR), 2, layout_.injected_width); }

  bool regular_trigger_is(const TriggerSource& source, Trigger what, unsigned line) const {
    return (reg_(CR) & kStart) != 0 && regular_edges() != 0 && is(source, what, line, regular_triggers_, regular_selection());
  }
  bool injected_trigger_is(const TriggerSource& source, Trigger what, unsigned line) const {
    return !layout_.small && (reg_(CR) & kInjectedStart) != 0 && injected_edges() != 0 &&
           is(source, what, line, injected_triggers_, injected_selection());
  }

  static bool is(const TriggerSource& source, Trigger what, unsigned line, const std::vector<Selection>& all, uint32_t selected) {
    if (selected >= all.size() || all[selected].what != what || all[selected].line != line) return false;
    return dynamic_cast<const Peripheral&>(source).name() == all[selected].part;
  }

  void check_trigger(const std::vector<Selection>& all, uint32_t edges, uint32_t selected, const char* field) {
    if (edges == 0 || (selected < all.size() && !all[selected].part.empty())) return;
    unsupported(std::format("trigger {} ({})", selected, field));
  }

  void tell_timers(void (Timer::*what)()) {
    for (Timer* timer : timers_) (timer->*what)();
  }

  // ── Sequences ───────────────────────────────────────────────────────

  uint32_t regular_length() const {
    if (!layout_.small) return bits(reg_(SQR1), 0, 4) + 1;
    if (!in_order()) return static_cast<uint32_t>(std::popcount(reg_(CHSELR) & 0xF'FFFF));
    for (unsigned n = 0; n < 8; ++n) {
      if (bits(reg_(CHSELR), 4 * n, 4) == 15) return n;
    }
    return 8;
  }
  bool in_order() const { return layout_.has_order && (reg_(CFGR) & kInOrder) != 0; }

  unsigned regular_channel(uint32_t position) const {
    if (!layout_.small) {
      const uint32_t place = position + 1;  // SQR1 has the length first
      return bits(reg_(SQR1 + place / 5 * 4), place % 5 * 6, 5);
    }
    if (in_order()) return bits(reg_(CHSELR), 4 * position, 4);
    uint32_t left = reg_(CHSELR) & 0xF'FFFF;
    const bool backwards = (reg_(CFGR) & kBackwards) != 0;
    const auto next = [&] { return static_cast<unsigned>(backwards ? 31 - std::countl_zero(left) : std::countr_zero(left)); };
    for (; position > 0 && left != 0; --position) left &= ~bit(next());
    return left == 0 ? kChannels : next();
  }

  uint32_t injected_length() const { return bits(reg_(JSQR), 0, 2) + 1; }
  unsigned injected_channel(uint32_t position) const { return bits(reg_(JSQR), 4 + layout_.injected_width + 6 * position, 5); }

  void start_regular() {
    if (regular_.active) return;
    if (regular_length() == 0) return warn_once(CR | 5 << 8, "a conversion is started without a channel: ignored");
    regular_.active = true;
    if ((reg_(CFGR) & kDiscontinuous) == 0) regular_.position = 0;
    if (!converting_) convert_next(chip_.now());
  }

  void start_injected() {
    if (injected_.active) return;
    injected_.active = true;
    if ((reg_(CFGR) & kInjectedDiscontinuous) == 0) injected_.position = 0;
    // A regular conversion that is running is given up, and done again after.
    if (!converting_ || !converting_injected_) convert_next(chip_.now());
  }

  void convert_next(Time at) {
    stopped_ = false;
    // With WAIT or AUTDLY, not before the last result was read.
    const bool may_go_on = (reg_(CFGR) & kWaits) == 0 || !unread_;
    converting_injected_ = injected_.active;
    converting_ = injected_.active || (regular_.active && may_go_on);
    done_at_ = kNever;
    if (converting_ && adc_hz() == 0) {
      stopped_ = true;
    } else if (converting_) {
      const unsigned channel = converting_injected_ ? injected_channel(injected_.position) : regular_channel(regular_.position);
      sample_ = convert(channel);
      done_at_ = time_add(at, adc_time(uint64_t{sampling(channel) + 2 * resolution() + 1} * oversampling().ratio));
    }
    schedule_next();
  }

  unsigned sampling(unsigned channel) const {
    uint32_t field = 0;
    if (!layout_.small) {
      field = channel < 10 ? bits(reg_(SMPR1), 3 * channel, 3) : channel < kChannels ? bits(reg_(SMPR2), 3 * (channel - 10), 3) : 0;
    } else {
      const bool second = layout_.has_order && channel < kChannels && bits(reg_(SMPR1), 8 + channel, 1) != 0;
      field = bits(reg_(SMPR1), second ? 4 : 0, 3);
    }
    return layout_.sampling[field];
  }

  unsigned resolution() const { return 12 - 2 * bits(reg_(CFGR), 3, 2); }

  struct Oversampling {
    uint32_t ratio = 1;
    unsigned shift = 0;
  };
  Oversampling oversampling() const {
    if (!layout_.oversamples) return {};
    const uint32_t control = reg_(CFGR2);
    if ((control & (converting_injected_ && !layout_.small ? kOversampleInjected : kOversample)) == 0) return {};
    return {2u << bits(control, 2, 3), std::min(bits(control, 5, 4), 8u)};
  }

  uint32_t convert(unsigned channel) {
    if (channel >= kChannels) {
      warn_once(CFGR | 1, std::format("converts channel {}, which does not exist", channel));
      return 0;
    }
    int64_t millivolts = inputs_[channel];
    static constexpr uint32_t kEnables[] = {0, kReferenceOn, kTemperatureOn, kBatteryOn};
    const uint32_t enable = kEnables[static_cast<size_t>(internal_[channel])];
    if (enable != 0 && (common_control() & enable) == 0) {
      warn_once(CFGR | 2, std::format("converts internal channel {}, which is off in the common CCR", channel));
      millivolts = 0;
    }
    const int64_t steps = int64_t{1} << resolution();
    int64_t result = millivolts * steps / vref_;
    if (!layout_.small && bits(reg_(DIFSEL), channel, 1) != 0 && channel + 1 < kChannels) {
      result = (millivolts - int64_t{inputs_[channel + 1]} + vref_) * steps / (2 * int64_t{vref_});
    }
    const Oversampling over = oversampling();
    const auto level = static_cast<uint32_t>(std::clamp<int64_t>(result, 0, steps - 1));
    return level * over.ratio >> over.shift & 0xFFFF;
  }

  // ── Results ─────────────────────────────────────────────────────────

  void schedule_next() { chip_.schedule(*this, std::min({done_at_, ready_at_, calibrated_at_})); }

  void on_time() override {
    const Time now = chip_.now();
    if (calibrated_at_ <= now) {
      calibrated_at_ = kNever;
      reg_(CR) &= ~kCalibrate;
      if (layout_.has_order) reg_(ISR) |= kCalibrated;
      if (has(CALFACT)) reg_(CALFACT) = 0x40;  // the middle of its range: nothing to correct
    }
    if (ready_at_ <= now) {
      ready_at_ = kNever;
      reg_(ISR) |= kReady;
    }
    if (done_at_ <= now) {
      const Time end = done_at_;
      reg_(ISR) |= kSampled;
      if (converting_injected_) injected_done(); else regular_done();
      convert_next(end);
    }
    schedule_next();
    update();
  }

  void regular_done() {
    const uint32_t control = reg_(CFGR);
    const unsigned channel = regular_channel(regular_.position);
    watch(channel, kWatchRegular);
    const bool overruns = unread_;
    if (overruns) reg_(ISR) |= kOverrun;
    if (!overruns || (control & kOverwrites) != 0) {
      reg_(DR) = aligned(corrected(channel));
      unread_ = true;
      reg_(ISR) |= kDone;
    }
    const bool software = regular_edges() == 0;
    if (++regular_.position >= regular_length()) {
      reg_(ISR) |= kSequenceDone;
      regular_.position = 0;
      if ((control & kInjectedAutomatic) != 0 && !layout_.small) injected_ = {.active = true, .position = 0};
      regular_.active = (control & kContinuous) != 0;
      if (!regular_.active && software) reg_(CR) &= ~kStart;
    } else if ((control & kDiscontinuous) != 0) {
      const uint32_t group = layout_.small ? 1 : bits(control, 17, 3) + 1;
      regular_.active = regular_.position % group != 0;
      if (!regular_.active && software) reg_(CR) &= ~kStart;
    }
  }

  void injected_done() {
    const unsigned channel = injected_channel(injected_.position);
    watch(channel, kWatchInjected);
    reg_(JDR1 + 4 * injected_.position) = aligned(corrected(channel));
    reg_(ISR) |= kInjectedDone;
    const bool software = injected_edges() == 0;
    if (++injected_.position >= injected_length()) {
      reg_(ISR) |= kInjectedSequenceDone;
      injected_ = {};
      if (software) reg_(CR) &= ~kInjectedStart;
    } else if ((reg_(CFGR) & kInjectedDiscontinuous) != 0) {
      injected_.active = false;
      if (software) reg_(CR) &= ~kInjectedStart;
    }
  }

  // Less the offset that OFRy has for the channel.
  int32_t corrected(unsigned channel) const {
    auto result = static_cast<int32_t>(sample_);
    if (layout_.small) return result;
    for (uint32_t i = 0; i < 4; ++i) {
      const uint32_t offset = reg_(OFR1 + 4 * i);
      if (bits(offset, 31, 1) != 0 && bits(offset, 26, 5) == channel) return result - static_cast<int32_t>(bits(offset, 0, 12));
    }
    return result;
  }

  uint32_t aligned(int32_t result) const {
    if ((reg_(CFGR) & bit(layout_.align_bit)) == 0 || oversampling().ratio > 1) return static_cast<uint32_t>(result) & 0xFFFF;
    return static_cast<uint32_t>(result * (resolution() == 6 ? 4 : 1 << (16 - resolution()))) & 0xFFFF;
  }

  void watch(unsigned channel, uint32_t enable) {
    const uint32_t control = reg_(CFGR);
    const uint32_t level = sample_ << (12 - resolution());
    const auto outside = [level](uint32_t thresholds, unsigned width) {
      const uint32_t seen = level >> (12 - width);
      return seen < bits(thresholds, 0, width) || seen > bits(thresholds, 16, width);
    };
    const bool watched = (control & enable) != 0 && ((control & kWatchOne) == 0 || bits(control, 26, 5) == channel);
    if (watched && outside(reg_(TR1), 12)) reg_(ISR) |= kWatchdog1;
    if (!has(AWD2CR) || channel >= kChannels) return;
    const unsigned width = layout_.small ? 12 : 8;
    if (bits(reg_(AWD2CR), channel, 1) != 0 && outside(reg_(TR2), width)) reg_(ISR) |= kWatchdog1 << 1;
    if (bits(reg_(AWD3CR), channel, 1) != 0 && outside(reg_(layout_.small ? SMALL_TR3 : TR3), width)) reg_(ISR) |= kWatchdog1 << 2;
  }

  void update() {
    set_irq(0, (reg_(ISR) & reg_(IER)) != 0);
    dma_.set((reg_(CFGR) & kDmaOn) != 0 && unread_ && !dma_over_);
  }

  const Layout layout_;
  const uint32_t vref_;
  const std::string common_name_;
  const std::vector<Selection> regular_triggers_, injected_triggers_;
  std::array<Internal, kChannels> internal_{};
  AdcCommonV3* common_ = nullptr;
  std::vector<Timer*> timers_;
  DmaRequest dma_;

  std::array<uint32_t, kChannels> inputs_{};  // millivolts
  Sequence regular_, injected_;
  bool converting_ = false;
  bool converting_injected_ = false;
  bool stopped_ = false;  // in the middle of a conversion, for want of a clock
  uint32_t sample_ = 0;
  bool unread_ = false;  // DR holds a result nobody has read
  bool dma_over_ = false;
  Time done_at_ = kNever, ready_at_ = kNever, calibrated_at_ = kNever;
};

}  // namespace

std::unique_ptr<Peripheral> make_adc_v3(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<AdcV3>(chip, spec); }
std::unique_ptr<Peripheral> make_adc_common_v3(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<AdcCommonV3>(chip, spec);
}

}  // namespace costar::target::stm32
