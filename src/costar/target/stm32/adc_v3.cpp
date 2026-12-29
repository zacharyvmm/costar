// The analog-to-digital converters of the families after the F4: those with a sequencer
// of ranks and injected conversions (F3, L4, G4, WB; RM0351 ch. 18, RM0440 ch. 21; the
// H7's of 16 bits, RM0433 ch. 25), and the smaller ones of the F0, L0 and G0, which convert
// a set of channels (RM0091 ch. 13, RM0444 ch. 15).
//
// Each is the registers device `adcN`: register c is the voltage on its channel c in
// millivolts, set from outside, and measured at the end of each sampling phase.
// Unless set, the internal channels read what the board's `internal` makes of them:
// 1212 mV (vrefint), 760 mV (temperature: 30 degrees) and a third of 3300 mV (vbat);
// on the H7 1216 mV, 620 mV and a quarter.
//
// Calibration takes its time and finds nothing to correct.
//
// The regular and the injected group are each stopped (ADSTART or JADSTART = 0), waiting for a
// trigger, or active.  One converter serves both, and convert_next() says what it does:
//
//   idle        no group is active
//   converting  a sample of one channel after another sampling phase, or several of the channel
//               in a row if it is oversampled, with the settings it had at the start (now_)
//   delayed     WAIT or AUTDLY: until the last result was read (may_convert_regular)
//   stopped     its clock is off: the samples in a row begin again with the clock
//
// What happens at each event.  A rank is a channel's place in its group's sequence.
//
//   a trigger       An edge that EXTEN or JEXTEN selects, or ADSTART or JADSTART if they are 0.  The
//                   group goes on at its rank, or at the first without discontinuous mode.  It does
//                   nothing for a group that is active, nor in the delay after its own results.
//                   An injected group interrupts a regular sample, which is lost.  Of an oversampled
//                   result, the samples that were complete are kept, or none if ROVSM, JOVSE
//                   or TROVS is set (start_regular, start_injected, keep_samples)
//   a sampling phase ends     The input is measured, and added to the sum if oversampled (measure).
//                   EOSMP is set, for a regular channel
//   a sample ends   With TROVS, the regular group waits for its next trigger, unless the result is
//                   complete (regular_done)
//   a result ends   That is each sample, or the last of an oversampled result.  The watchdogs
//                   compare; offset, rounding, shift and alignment are applied, in this order; DR and EOC, or
//                   JDRy and JEOC.  The rank moves on (regular_done, injected_done)
//   a subgroup ends           In discontinuous mode, after DISCNUM ranks, or one injected.  The group
//                   waits for the next trigger, and a software start (ADSTART, JADSTART) is over
//   the sequence ends         EOS or JEOS.  The rank is the first again.  With JAUTO the injected
//                   group follows.  With CONT, and without discontinuous mode, the regular group
//                   goes on; otherwise a software start is over
//   ADSTP, JADSTP, ADDIS      The sample is lost, and so are the rank and the kept samples
//   the DMA's last item       In one-shot mode, once it is in memory: as ADSTP, but ADSTART stays.
//                   JAUTO's injected conversions stop, too; DR and the requests stand still (dma_done)
//
// All but the ends of sampling phases are events of the scheduler.  Those are caught up with
// before anything can change what they measure (measure), so that oversampling costs no events.
// An input that changes at the very end of a phase is too late for it.
//
// Results go to DR, where an overrun loses them.  The H7 has a FIFO of eight there, if OVRMOD is 0.
// OVR holds up DMA requests, and further results if OVRMOD is 0, until firmware clears it.
//
// The H7's converters are those of revision V: a fixed divider by 2 comes after either of
// their clocks, and the synchronous one is made of the system clock.
//
// Unsupported: dual modes (CCR.DUAL), the G4's gain compensation and its special sampling
// modes.  The manuals don't say when a software start is over with TROVS: here after each sample,
// so that the next can be started.
//
// Board: `irqs` = the interrupt (converters may share it).  Parameters:
//   layout              l4 (and WB), g4, f3, h7; f0, l0, g0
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
#include <deque>
#include <format>
#include <stdexcept>
#include <string>
#include <tuple>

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
  // The H7's: channels to connect, and the watchdogs' thresholds in registers of their own
  PCSEL = 0x1C, LTR1 = 0x20, HTR1 = 0x24, LTR2 = 0xB0, HTR2 = 0xB4, LTR3 = 0xB8, HTR3 = 0xBC, H7_DIFSEL = 0xC0,
  H7_CALFACT = 0xC4, H7_CALFACT2 = 0xC8,
};
enum : uint32_t { CSR = 0x00, CCR = 0x08, CDR = 0x0C };

// ISR, and IER's enables of the same flags
constexpr uint32_t kReady = bit(0), kSampled = bit(1), kDone = bit(2), kSequenceDone = bit(3), kOverrun = bit(4),
                   kInjectedDone = bit(5), kInjectedSequenceDone = bit(6), kWatchdog1 = bit(7), kCalibrated = bit(11),
                   kRegulatorReady = bit(12), kChannelsReady = bit(13);
// CR
constexpr uint32_t kOn = bit(0), kOff = bit(1), kStart = bit(2), kInjectedStart = bit(3), kStop = bit(4), kInjectedStop = bit(5),
                   kCalibrate = bit(31), kCrSettings = 0x7000'0000;
// The H7's CR: BOOST, ADCALLIN, and LINCALRDYW1 to 6, by which firmware reads and writes the
// factors of a linearity calibration.
constexpr uint32_t kH7CrSettings = 0x7FC1'0300, kCalibratesLinearity = bit(16), kLinearityReady = 0x0FC0'0000,
                   kRegulatorOn = bit(28);
// CFGR
constexpr uint32_t kDmaOn = bit(0), kDmaGoesOn = bit(1), kBackwards = bit(2), kOverwrites = bit(12), kContinuous = bit(13),
                   kWaits = bit(14), kDiscontinuous = bit(16), kInjectedDiscontinuous = bit(20), kInOrder = bit(21),
                   kWatchOne = bit(22), kWatchRegular = bit(23), kWatchInjected = bit(24), kInjectedAutomatic = bit(25);
// CFGR2
constexpr uint32_t kOversample = bit(0), kOversampleInjected = bit(1), kTriggeredOversampling = bit(9), kStartsOver = bit(10);
// CCR
constexpr uint32_t kReferenceOn = bit(22), kTemperatureOn = bit(23), kBatteryOn = bit(24);

constexpr unsigned kChannels = 20;

enum class Internal : uint8_t { No, Reference, Temperature, Battery };

// A converter, for the common part.
class Sampler {
 public:
  // Measure the input for the sampling phases that are over: something is about to change it.
  virtual void measure() = 0;

 protected:
  ~Sampler() = default;
};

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
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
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
    for (const std::string& name : adcs_) {
      if (auto* adc = part<Sampler>(name)) adc->measure();
    }
    reg_(CCR) = value;
    tell_adcs();
  }
  void on_reset() override { tell_adcs(); }  // RCC may reset the converters before this part
  void tell_adcs() {
    for (const std::string& name : adcs_) {
      if (auto* adc = part<Model>(name)) {  // CKMODE and PRESC
        adc->follow_clock();
        adc->clocks_changed();
      }
    }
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
  bool h7 = false, g4 = false;
  std::array<uint16_t, 8> sampling{};                     // in half cycles
  unsigned calibration_cycles = 116;
};

constexpr std::array<uint16_t, 8> kL4Sampling = {5, 13, 25, 49, 95, 185, 495, 1281}, kF3Sampling = {3, 5, 9, 15, 39, 123, 363, 1203},
                                  kG0Sampling = {3, 7, 15, 25, 39, 79, 159, 321}, kF0Sampling = {3, 15, 27, 57, 83, 111, 143, 479},
                                  kH7Sampling = {3, 5, 17, 33, 65, 129, 775, 1621};

Layout layout_of(const PeripheralSpec& spec) {
  const std::string name = text_param(spec, "layout", "l4");
  if (name == "l4") return {.sampling = kL4Sampling};
  if (name == "g4") return {.align_bit = 15, .trigger_low = 5, .trigger_width = 5, .injected_width = 5, .g4 = true, .sampling = kL4Sampling};
  if (name == "h7") {
    return {.trigger_low = 5, .trigger_width = 5, .injected_width = 5, .h7 = true, .sampling = kH7Sampling, .calibration_cycles = 1280};
  }
  if (name == "f3") return {.oversamples = false, .prescales = false, .sampling = kF3Sampling, .calibration_cycles = 112};
  if (name == "g0") return {.small = true, .has_order = true, .trigger_width = 3, .sampling = kG0Sampling, .calibration_cycles = 82};
  if (name == "l0") return {.small = true, .trigger_width = 3, .sampling = kG0Sampling, .calibration_cycles = 83};
  if (name == "f0") {
    return {.small = true, .oversamples = false, .prescales = false, .trigger_width = 3, .sampling = kF0Sampling, .calibration_cycles = 83};
  }
  throw std::invalid_argument(spec.name + ": layout must be l4, g4, f3, h7, g0, l0 or f0");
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
  if (layout.h7) {
    add(PCSEL, "PCSEL");
    for (const auto& [low, high, number] : {std::tuple(LTR1, HTR1, 1), std::tuple(LTR2, HTR2, 2), std::tuple(LTR3, HTR3, 3)}) {
      add(low, std::format("LTR{}", number));
      add(high, std::format("HTR{}", number), 0x03FF'FFFF);
    }
  } else {
    add(TR1, "TR1", 0x0FFF'0000);
    add(TR2, "TR2", 0x00FF'0000);
    add(TR3, "TR3", 0x00FF'0000);
  }
  for (uint32_t i = 0; i < 4; ++i) {
    add(SQR1 + 4 * i, std::format("SQR{}", i + 1));
    add(OFR1 + 4 * i, std::format("OFR{}", i + 1));
    add(JDR1 + 4 * i, std::format("JDR{}", i + 1));
  }
  add(JSQR, "JSQR");
  add(AWD2CR, "AWD2CR");
  add(AWD3CR, "AWD3CR");
  add(layout.h7 ? H7_DIFSEL : DIFSEL, "DIFSEL");
  add(layout.h7 ? H7_CALFACT : CALFACT, "CALFACT");
  if (layout.h7) add(H7_CALFACT2, "CALFACT2");
  if (name == "g4") add(GCOMP, "GCOMP");
  return all;
}

class AdcV3 final : public Model, public TriggerListener, public DmaUser, public Sampler {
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
    measure();
    if (reg < inputs_.size()) inputs_[reg] = value;
  }

  bool listens(const TriggerSource& source, Trigger what, unsigned line) const override {
    return regular_trigger_is(source, what, line) || injected_trigger_is(source, what, line);
  }

  // With WAIT or AUTDLY, a trigger during the delay after its own group is ignored.
  void triggered(const TriggerSource& source, Trigger what, unsigned line, Edges edges) override {
    const bool waits = (reg_(CFGR) & kWaits) != 0;
    const bool starts_injected = injected_trigger_is(source, what, line) && (edges & injected_edges()) != 0;
    const bool starts_regular = regular_trigger_is(source, what, line) && (edges & regular_edges()) != 0;
    if (starts_injected && !(waits && injected_unread_)) start_injected();
    if (starts_regular && !(waits && unread_)) {
      if (waits && !regular_.active && (injected_.active || injected_unread_)) after_injected_ = true;
      start_regular();
    }
    update();
  }

  void clocks_changed() override { on_clock(); }

  void dma_done() override {
    const bool one_shot = (reg_(CFGR) & (kDmaOn | kDmaGoesOn)) == kDmaOn;
    if (one_shot) regular_over_by_dma();
    update();
  }

  void measure() override {
    if (!converting_ || stopped_) return;
    const uint32_t over = phases_over();
    if (over == now_.measured) return;
    now_.sample = convert(now_.channel);
    now_.sum += (over - now_.measured) * now_.sample;
    now_.measured = over;
  }

 private:
  struct Selection {
    std::string part;  // empty: not modelled
    Trigger what = Trigger::Output;
    unsigned line = 0;
  };
  struct Sequence {
    bool active = false;  // converting, or waiting for the injected ones or for DR to be read
    uint32_t position = 0;  // the rank
  };
  // The samples that are being taken in a row.  Writes to the registers don't change them any more.
  struct Conversion {
    bool injected = false;
    unsigned channel = 0;
    unsigned resolution = 12;
    bool oversampled = false;
    uint32_t ratio = 1;
    unsigned shift = 0;
    uint32_t kept = 0;      // samples of an oversampled result from before
    uint32_t samples = 1;   // in this row
    uint32_t measured = 0;  // of those, the ones whose sampling phase is over
    uint32_t sample = 0;    // the last of them
    uint32_t sum = 0;       // of the kept and the measured ones
    unsigned sampling = 0, cycles = 1;  // of one sample, in half cycles: the sampling phase, and all
    uint64_t hz = 1;
    Time start = 0;

    Time after(uint64_t half_cycles) const { return time_add(start, ticks_to_ns(half_cycles, 2 * hz)); }
    Time sampled(uint32_t n) const { return after(uint64_t{n} * cycles + sampling); }  // the end of phase n
    Time converted(uint32_t n) const { return after((uint64_t{n} + 1) * cycles); }     // and of sample n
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
    const bool h7 = layout_.h7;
    inputs_[channel] = kind == Internal::Reference ? (h7 ? 1216 : 1212) : kind == Internal::Temperature ? (h7 ? 620 : 760) : h7 ? 825 : 1100;
  }

  void connect() override {
    common_ = part<AdcCommonV3>(common_name_);
    dma_.connect(chip_, name(), this);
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
    now_ = {};
    results_.clear();
    forget_samples();
    converting_ = stopped_ = unread_ = injected_unread_ = after_injected_ = dma_over_ = dma_goes_round_ = false;
    done_at_ = sampled_at_ = ready_at_ = calibrated_at_ = kNever;
    dma_.reset();
  }

  void on_state(StateIo& io) override {
    io(inputs_, regular_.active, regular_.position, injected_.active, injected_.position, converting_, stopped_);
    io(now_.injected, now_.channel, now_.resolution, now_.oversampled, now_.ratio, now_.shift, now_.kept, now_.samples,
       now_.measured, now_.sample, now_.sum, now_.sampling, now_.cycles, now_.hz, now_.start);
    io(results_, kept_, kept_sum_, unread_, injected_unread_, after_injected_, dma_over_, dma_goes_round_);
    io(done_at_, sampled_at_, ready_at_, calibrated_at_);
    dma_.state(io);
  }

  bool has_clock() const override { return adc_hz() != 0; }  // of CKMODE's choice
  // A conversion begins again instead (on_clock).
  std::vector<Time*> deadlines() override { return {&ready_at_, &calibrated_at_}; }
  void deadlines_moved() override { schedule_next(); }

  void on_clock() override {
    if (!works() && converting_ && !stopped_) {  // begins again with the clock
      stopped_ = true;
      done_at_ = sampled_at_ = kNever;
      schedule_next();
    } else if (stopped_ && works()) {
      convert_next(chip_.now());
    }
    const bool calibration_waits = (reg_(CR) & kCalibrate) != 0 && calibrated_at_ == kNever;
    if (calibration_waits && works()) calibrate();
  }

  // ── Registers ───────────────────────────────────────────────────────

  bool is_injected_result(uint32_t reg) const { return !layout_.small && reg >= JDR1 && reg <= JDR1 + 12; }
  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == DR || is_injected_result(reg) ? std::nullopt : std::optional(kNever);  // reading them acts
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = reg_(reg);
    const bool injected = is_injected_result(reg);
    if (reg == DR) result_read();
    if (injected) reg_(ISR) &= ~kInjectedDone;
    if (reg == DR || injected) update();
    return result;
  }

  void result_read() {
    if (!results_.empty()) results_.pop_front();
    if (!results_.empty()) reg_(DR) = results_.front();
    reg_(ISR) = (reg_(ISR) & ~kDone) | (results_.empty() ? 0 : kDone);
    unread_ = false;
    if (!converting_) convert_next(chip_.now());  // WAIT, AUTDLY
  }

  // The DMA has taken its last item: no more requests or results, unless DMACFG says otherwise,
  // until firmware starts the DMA's channel again (regular_done()).  The injected conversions that
  // follow the regular ones by themselves stop, too.
  void regular_over_by_dma() {
    dma_over_ = true;
    dma_goes_round_ = dma_.repeats();
    results_.clear();
    reg_(ISR) &= ~kDone;
    regular_ = {};
    if (injects_automatically()) give_up_injected();
    give_up_regular();
  }

  void give_up_injected() {
    injected_ = {};
    if (!converting_ || now_.injected) convert_next(chip_.now());
  }

  void give_up_regular() {
    forget_samples();
    after_injected_ = false;
    if (converting_ && !now_.injected) convert_next(chip_.now());
  }

  void on_write(uint32_t reg, uint32_t value) override {
    measure();
    const bool changes_triggers = reg == CFGR || reg == JSQR || reg == CR;
    if (changes_triggers) tell_timers(&Timer::listeners_change);
    switch (reg) {
      case ISR: clear_flags(value); break;
      case CR: write_control(value); break;
      case CFGR: write_configuration(value); break;
      case CFGR2:
        if (layout_.h7 && bits(value, 11, 4) != 0) return unsupported("shifting single conversions right (CFGR2.RSHIFT1 to 4)");
        if (!layout_.small && !layout_.h7 && (value & 0x0E01'0000) != 0) return unsupported("gain compensation or a special sampling mode (CFGR2)");
        reg_(CFGR2) = value;
        if (layout_.small) {  // CKMODE
          follow_clock();
          on_clock();
        }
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

  void clear_flags(uint32_t value) {
    if (layout_.h7) value &= ~kRegulatorReady;  // LDORDY is the regulator's level
    reg_(ISR) &= ~value;
    if ((value & kDone) != 0) {
      unread_ = false;
      if (depth() == 1) results_.clear();
    }
    if ((value & kInjectedSequenceDone) != 0) injected_unread_ = false;
    if ((value & kSampled) != 0) sampled_at_ = next_sampled();
    if (!converting_) convert_next(chip_.now());  // what waited for one of the flags
    schedule_next();
  }

  void write_configuration(uint32_t value) {
    const uint32_t before = reg_(CFGR);
    if (layout_.h7 && (value & (kDmaOn | kDmaGoesOn)) == kDmaGoesOn) return unsupported("results that go to the DFSDM (CFGR.DMNGT)");
    reg_(CFGR) = value;
    if ((value & kDmaOn) == 0 || (before & kDmaOn) == 0) dma_over_ = false;
    if (layout_.has_order && ((before ^ value) & (kBackwards | kInOrder)) != 0) reg_(ISR) |= kChannelsReady;
  }

  // Bits that start something: writing 0 leaves them.
  void write_control(uint32_t value) {
    value &= ~(reg_(CR) & (kStart | kInjectedStart));  // a read and write of CR around ADSTP starts nothing
    const uint32_t settings = layout_.h7 ? kH7CrSettings : kCrSettings;
    reg_(CR) = (reg_(CR) & ~settings) | (value & settings);
    if (layout_.h7) reg_(ISR) = (reg_(ISR) & ~kRegulatorReady) | ((value & kRegulatorOn) != 0 ? kRegulatorReady : 0);
    const bool on = (reg_(CR) & kOn) != 0;
    if ((value & kCalibrate) != 0 && (reg_(CR) & kCalibrate) == 0) {
      if (on) {
        warn_once(CR | 1, "a calibration is started while ADEN is 1: ignored");
      } else {
        reg_(CR) |= kCalibrate;
        if (works()) calibrate();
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
    const bool stops_injected = (value & kInjectedStop) != 0 || ((value & kStop) != 0 && injects_automatically());
    if (stops_injected) {
      reg_(CR) &= ~kInjectedStart;
      injected_ = {};  // now, so that it doesn't begin as the regular ones end
    }
    if ((value & kStop) != 0) {
      reg_(CR) &= ~kStart;
      regular_ = {};
      give_up_regular();
    }
    if (stops_injected) give_up_injected();
    if ((value & kOff) != 0 && on) {
      reg_(CR) &= ~(kOn | kStart | kInjectedStart);
      reg_(ISR) &= ~kReady;
      regular_ = injected_ = {};
      converting_ = stopped_ = false;
      done_at_ = sampled_at_ = ready_at_ = kNever;
      give_up_regular();
    }
    if ((value & (kStart | kInjectedStart)) != 0 && (reg_(CR) & kOn) == 0) {
      warn_once(CR | 3, "a conversion is started while ADEN is 0: ignored");
      value &= ~(kStart | kInjectedStart);
    }
    if ((value & kInjectedStart) != 0 && !layout_.small && (reg_(CR) & kInjectedStart) == 0) {
      reg_(CR) |= kInjectedStart;
      injected_unread_ = false;
      check_trigger(injected_triggers_, injected_edges(), injected_selection(), "JSQR.JEXTSEL");
      if (injected_edges() == 0) start_injected();
    }
    if ((value & kStart) != 0 && (reg_(CR) & kStart) == 0) {
      reg_(CR) |= kStart;
      unread_ = injected_unread_ = false;
      if (begins_sequence()) results_.clear();  // those of the subgroups before stay
      check_trigger(regular_triggers_, regular_edges(), regular_selection(), "CFGR.EXTSEL");
      if (regular_edges() == 0) start_regular();
    }
    schedule_next();
  }

  void calibrate() {
    const bool linearity = layout_.h7 && (reg_(CR) & kCalibratesLinearity) != 0;
    calibrated_at_ = time_add(chip_.now(), adc_time(2 * (linearity ? 165'010 : layout_.calibration_cycles)));
    schedule_next();
  }

  // ── The clock ───────────────────────────────────────────────────────

  uint32_t common_control() const { return common_ == nullptr ? 0 : common_->control(); }

  uint64_t adc_hz() const {
    if (clock_hz() == 0) return 0;
    const unsigned fixed_divisor = layout_.h7 ? 2 : 1;
    if (layout_.small) {
      static constexpr unsigned kDivisors[] = {1, 2, 4, 1};
      if (const uint32_t mode = bits(reg_(CFGR2), 30, 2); mode != 0) return clock_hz() / kDivisors[mode];
    } else if (const uint32_t mode = bits(common_control(), 16, 2); mode != 0) {
      const uint64_t synchronous = rcc() != nullptr ? rcc()->synchronous_adc_rate(*this) : clock_hz();
      return (synchronous >> (mode - 1)) / fixed_divisor;
    }
    const uint64_t input = rcc() != nullptr ? rcc()->kernel_rate(*this) : clock_hz();
    static constexpr unsigned kPrescalers[] = {1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256};
    const uint64_t divided = layout_.prescales ? input / kPrescalers[std::min(bits(common_control(), 18, 4), 11u)] : input;
    return divided / fixed_divisor;
  }

  void check_clock() {
    if (!works()) warn_once(CR | 4 << 8, "the ADC is switched on, but the clock chosen for it is off");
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

  bool begins_sequence() const { return regular_.position == 0 && kept_ == 0; }
  // Each sample of the regular group's oversampled results needs a trigger.
  bool triggers_samples() const {
    return layout_.oversamples && (~reg_(CFGR2) & (kOversample | kTriggeredOversampling)) == 0;
  }
  bool discontinuous() const { return (reg_(CFGR) & kDiscontinuous) != 0 || triggers_samples(); }

  void start_regular() {
    if (regular_.active) return;
    if (regular_length() == 0) return warn_once(CR | 5 << 8, "a conversion is started without a channel: ignored");
    regular_.active = true;
    // A sequence that was made shorter between its subgroups begins again.
    if (!discontinuous() || regular_.position >= regular_length()) regular_.position = 0;
    if (!triggers_samples()) forget_samples();
    if (!converting_) convert_next(chip_.now());
  }

  void start_injected() {
    if (injected_.active) return;
    injected_.active = true;
    if ((reg_(CFGR) & kInjectedDiscontinuous) == 0 || injected_.position >= injected_length()) injected_.position = 0;
    if (converting_ && now_.injected) return;
    if (done_at_ <= chip_.now()) return;  // it interrupts nothing any more: on_time() goes on with it
    keep_samples();
    convert_next(chip_.now());
  }

  // As an injected sequence starts, for the regular oversampling to go on with after it.
  void keep_samples() {
    if (!layout_.oversamples) return;
    if ((reg_(CFGR2) & (kStartsOver | kOversampleInjected | kTriggeredOversampling)) != 0) return forget_samples();
    if (!converting_ || stopped_ || !now_.oversampled) return;
    measure();
    kept_ = now_.kept + now_.measured;
    kept_sum_ = now_.sum;
    const bool last_is_incomplete = now_.measured != 0 && now_.converted(now_.measured - 1) > chip_.now();
    if (last_is_incomplete) {
      --kept_;
      kept_sum_ -= now_.sample;
    }
  }
  void forget_samples() { kept_ = kept_sum_ = 0; }

  bool injects_automatically() const { return !layout_.small && (reg_(CFGR) & kInjectedAutomatic) != 0; }

  // With WAIT or AUTDLY, not before the last result was read; and with injected conversions that
  // follow by themselves, or that were there before the trigger, not before JEOS was cleared.
  // (A start by software doesn't wait: write_control().)
  bool may_convert_regular() {
    if ((reg_(CFGR) & kWaits) == 0) return true;
    if (!injected_unread_) after_injected_ = false;
    return !unread_ && !after_injected_ && !(begins_sequence() && injects_automatically() && injected_unread_);
  }

  void convert_next(Time at) {
    stopped_ = false;
    converting_ = injected_.active || (regular_.active && may_convert_regular());
    done_at_ = sampled_at_ = kNever;
    if (converting_ && !works()) {
      stopped_ = true;
      now_ = {.injected = injected_.active};
    } else if (converting_) {
      now_ = next_conversion(at);
      done_at_ = now_.converted(now_.samples - 1);
      sampled_at_ = next_sampled();
    }
    schedule_next();
  }

  Conversion next_conversion(Time at) {
    Conversion next{.injected = injected_.active, .resolution = resolution(), .hz = adc_hz(), .start = at};
    next.channel = next.injected ? injected_channel(injected_.position) : regular_channel(regular_.position);
    oversample(next);
    next.samples = next.ratio;
    if (!next.injected) {
      if (kept_ >= next.ratio) forget_samples();  // CFGR2 was written in between
      next.kept = kept_;
      next.sum = kept_sum_;
      next.samples = triggers_samples() ? 1 : next.ratio - kept_;
    }
    next.sampling = sampling(next.channel);
    next.cycles = next.sampling + approximation();
    return next;
  }

  // Sampling phases of the row that are over.
  uint32_t phases_over() const {
    if (done_at_ <= chip_.now()) return now_.samples;
    uint32_t n = now_.measured;
    while (n < now_.samples && now_.sampled(n) <= chip_.now()) ++n;
    return n;
  }

  // The end of the next sampling phase of regular channels, if that sets a flag.
  Time next_sampled() const {
    if (!converting_ || stopped_ || now_.injected || (reg_(ISR) & kSampled) != 0) return kNever;
    const uint32_t next = phases_over();
    return next < now_.samples ? now_.sampled(next) : kNever;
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

  unsigned resolution() const {
    if (!layout_.h7) return 12 - 2 * bits(reg_(CFGR), 3, 2);
    static constexpr unsigned kH7Bits[] = {16, 14, 12, 10, 8, 14, 12, 8};
    return kH7Bits[bits(reg_(CFGR), 2, 3)];
  }
  unsigned full_resolution() const { return layout_.h7 ? 16 : 12; }
  // The half cycles from a sample to its result.
  unsigned approximation() const { return (layout_.h7 ? 1 : 2) * resolution() + 1; }

  void oversample(Conversion& next) const {
    if (!layout_.oversamples) return;
    const uint32_t control = reg_(CFGR2);
    next.oversampled = (control & (next.injected ? kOversampleInjected : kOversample)) != 0;
    if (!next.oversampled) return;
    next.ratio = layout_.h7 ? bits(control, 16, 10) + 1 : 2u << bits(control, 2, 3);
    next.shift = std::min(bits(control, 5, 4), layout_.h7 ? 11u : 8u);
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
    if (layout_.h7 && enable == 0 && bits(reg_(PCSEL), channel, 1) == 0) {
      warn_once(PCSEL | 1, std::format("converts channel {}, whose pin PCSEL doesn't connect", channel));
      millivolts = 0;
    }
    const int64_t steps = int64_t{1} << now_.resolution;
    int64_t result = millivolts * steps / vref_;
    if (!layout_.small && bits(reg_(layout_.h7 ? H7_DIFSEL : DIFSEL), channel, 1) != 0 && channel + 1 < kChannels) {
      result = (millivolts - int64_t{inputs_[channel + 1]} + vref_) * steps / (2 * int64_t{vref_});
    }
    return static_cast<uint32_t>(std::clamp<int64_t>(result, 0, steps - 1));
  }

  // ── Results ─────────────────────────────────────────────────────────

  void schedule_next() { chip_.schedule(*this, std::min({done_at_, sampled_at_, ready_at_, calibrated_at_})); }

  void on_time() override {
    const Time now = chip_.now();
    if (calibrated_at_ <= now) {
      calibrated_at_ = kNever;
      reg_(CR) &= ~kCalibrate;
      if (layout_.has_order) reg_(ISR) |= kCalibrated;
      const uint32_t factor = layout_.h7 ? H7_CALFACT : CALFACT;
      if (has(factor)) reg_(factor) = layout_.h7 ? 0x400 : 0x40;  // the middle of its range: nothing to correct
      if (layout_.h7 && (reg_(CR) & kCalibratesLinearity) != 0) reg_(CR) |= kLinearityReady;
    }
    if (ready_at_ <= now) {
      ready_at_ = kNever;
      reg_(ISR) |= kReady;
    }
    if (sampled_at_ <= now) {
      sampled_at_ = kNever;
      reg_(ISR) |= kSampled;
    }
    if (done_at_ <= now) {
      const Time end = done_at_;
      measure();
      if (now_.injected) injected_done(); else regular_done();
      convert_next(end);
    }
    schedule_next();
    update();
  }

  // The row of samples is over, and the result with it unless TROVS lets it wait for more.
  void regular_done() {
    const uint32_t control = reg_(CFGR);
    const bool software = regular_edges() == 0;
    if (now_.kept + now_.samples < now_.ratio) {
      kept_ = now_.kept + now_.samples;
      kept_sum_ = now_.sum;
      regular_.active = false;
      if (software) reg_(CR) &= ~kStart;
      return;
    }
    forget_samples();
    watch(kWatchRegular);
    const bool dma_starts_again = dma_over_ && !dma_goes_round_ && dma_.remaining() != 0;
    if (dma_starts_again) dma_over_ = false;
    if (!dma_over_) take_result();
    if (++regular_.position >= regular_length()) {
      reg_(ISR) |= kSequenceDone;
      regular_.position = 0;
      if (injects_automatically() && !dma_over_) injected_ = {.active = true, .position = 0};
      regular_.active = (control & kContinuous) != 0 && !discontinuous();
      if (!regular_.active && software) reg_(CR) &= ~kStart;
    } else if (discontinuous()) {
      const uint32_t group = layout_.small || triggers_samples() ? 1 : bits(control, 17, 3) + 1;
      regular_.active = regular_.position % group != 0;
      if (!regular_.active && software) reg_(CR) &= ~kStart;
    }
  }

  // Results that wait to be read.
  size_t depth() const { return layout_.h7 && (reg_(CFGR) & kOverwrites) == 0 ? 8 : 1; }

  void take_result() {
    const bool overwrites = (reg_(CFGR) & kOverwrites) != 0;
    if (results_.size() >= depth()) reg_(ISR) |= kOverrun;
    if (overwrites) results_.clear();
    if (!overwrites && (reg_(ISR) & kOverrun) != 0) return;
    results_.push_back(aligned(corrected()));
    reg_(DR) = results_.front();
    unread_ = true;
    reg_(ISR) |= kDone;
  }

  void injected_done() {
    watch(kWatchInjected);
    reg_(JDR1 + 4 * injected_.position) = aligned(corrected());
    reg_(ISR) |= kInjectedDone;
    const bool software = injected_edges() == 0;
    if (++injected_.position >= injected_length()) {
      reg_(ISR) |= kInjectedSequenceDone;
      injected_unread_ = true;
      injected_ = {};
      if (software) reg_(CR) &= ~kInjectedStart;
    } else if ((reg_(CFGR) & kInjectedDiscontinuous) != 0) {
      injected_.active = false;
      if (software) reg_(CR) &= ~kInjectedStart;
    }
  }

  // Shifted right by OVSS and rounded to the nearest, if it is oversampled.
  int32_t shifted(int32_t sum) const {
    const int32_t half = now_.shift == 0 ? 0 : 1 << (now_.shift - 1);
    return (sum + half) >> now_.shift;
  }

  // The OFRy that is in force for the channel, or 0.  But for the H7, oversampling switches them off.
  uint32_t offset_register() const {
    if (layout_.small) return 0;
    if (!layout_.h7 && layout_.oversamples && (reg_(CFGR2) & (kOversample | kOversampleInjected)) != 0) return 0;
    for (uint32_t i = 0; i < 4; ++i) {
      const uint32_t offset = reg_(OFR1 + 4 * i);
      const bool is_on = layout_.h7 ? bits(offset, 0, 26) != 0 : bits(offset, 31, 1) != 0;
      if (is_on && bits(offset, 26, 5) == now_.channel) return offset;
    }
    return 0;
  }

  // The result with its offset, which is written as for a left-aligned sample of full resolution.
  // The H7 takes it from the sum, before the shift (RM0433 25.4.27).
  int32_t corrected() const {
    const auto sum = static_cast<int32_t>(now_.sum);
    const uint32_t offset = offset_register();
    const unsigned unused = full_resolution() - now_.resolution;
    if (!layout_.h7) {
      const auto amount = static_cast<int32_t>(bits(offset, 0, 12) >> unused);
      const bool adds = layout_.g4 && bits(offset, 24, 1) != 0, saturates = layout_.g4 && bits(offset, 25, 1) != 0;  // OFFSETPOS, SATEN
      const int32_t result = shifted(sum) + (adds ? amount : -amount);
      return saturates ? std::clamp(result, 0, (1 << now_.resolution) - 1) : result;
    }
    const int32_t result = shifted(sum - static_cast<int32_t>(bits(offset, 0, 26) >> unused));
    // SSATE keeps it in the range of the resolution, if it isn't oversampled.
    const int32_t limit = 1 << (now_.resolution - 1);
    return bits(offset, 31, 1) != 0 && !now_.oversampled ? std::clamp(result, -limit, limit - 1) : result;
  }

  uint32_t aligned(int32_t result) const {
    if (layout_.h7) return static_cast<uint32_t>(result) << bits(reg_(CFGR2), 28, 4);
    if ((reg_(CFGR) & bit(layout_.align_bit)) == 0 || now_.oversampled) return static_cast<uint32_t>(result) & 0xFFFF;
    return static_cast<uint32_t>(result * (now_.resolution == 6 ? 4 : 1 << (16 - now_.resolution))) & 0xFFFF;
  }

  // What the watchdogs compare: a sample as if of full resolution.  When oversampling, the H7's see the
  // sum of up to 26 bits, before the shift; the others' the upper 12 of the result's 16 bits.
  // Offsets come after, but in the G4 before.
  uint32_t watched_level() const {
    const unsigned unused = full_resolution() - now_.resolution;
    if (layout_.g4 && !now_.oversampled) return static_cast<uint32_t>(corrected()) << unused & 0xFFF;
    if (!now_.oversampled) return now_.sum << unused;
    return layout_.h7 ? now_.sum : static_cast<uint32_t>(shifted(static_cast<int32_t>(now_.sum))) >> 4 & 0xFFF;
  }

  void watch(uint32_t enable) {
    const uint32_t control = reg_(CFGR);
    const unsigned channel = now_.channel;
    const uint32_t level = watched_level();
    const auto outside = [level](uint32_t thresholds, unsigned width) {
      const uint32_t seen = level >> (12 - width);
      return seen < bits(thresholds, 0, width) || seen > bits(thresholds, 16, width);
    };
    const bool watched = (control & enable) != 0 && ((control & kWatchOne) == 0 || bits(control, 26, 5) == channel);
    if (layout_.h7) {
      const auto beyond = [&](uint32_t low, uint32_t high) { return level < reg_(low) || level > reg_(high); };
      if (watched && beyond(LTR1, HTR1)) reg_(ISR) |= kWatchdog1;
      if (bits(reg_(AWD2CR), channel, 1) != 0 && beyond(LTR2, HTR2)) reg_(ISR) |= kWatchdog1 << 1;
      if (bits(reg_(AWD3CR), channel, 1) != 0 && beyond(LTR3, HTR3)) reg_(ISR) |= kWatchdog1 << 2;
      return;
    }
    if (watched && outside(reg_(TR1), 12)) reg_(ISR) |= kWatchdog1;
    if (!has(AWD2CR) || channel >= kChannels) return;
    const unsigned width = layout_.small ? 12 : 8;
    if (bits(reg_(AWD2CR), channel, 1) != 0 && outside(reg_(TR2), width)) reg_(ISR) |= kWatchdog1 << 1;
    if (bits(reg_(AWD3CR), channel, 1) != 0 && outside(reg_(layout_.small ? SMALL_TR3 : TR3), width)) reg_(ISR) |= kWatchdog1 << 2;
  }

  void update() {
    set_irq(0, (reg_(ISR) & reg_(IER)) != 0);
    dma_.set((reg_(CFGR) & kDmaOn) != 0 && !results_.empty() && !dma_over_ && (reg_(ISR) & kOverrun) == 0);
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
  bool stopped_ = false;  // in the middle of a conversion, for want of a clock
  Conversion now_;
  // Samples of a regular result that waits for injected conversions, or for a trigger with TROVS.
  uint32_t kept_ = 0, kept_sum_ = 0;
  std::deque<uint32_t> results_;        // that nobody has read; the first is in DR
  bool unread_ = false;                 // for WAIT and AUTDLY, which a cleared EOC satisfies too
  bool injected_unread_ = false;        // and for the injected sequence a cleared JEOS
  bool after_injected_ = false;         // the regular group was triggered during injected conversions
  bool dma_over_ = false;        // no more requests in one-shot mode
  bool dma_goes_round_ = false;  // that was with a circular channel, which never stops
  Time done_at_ = kNever, sampled_at_ = kNever, ready_at_ = kNever, calibrated_at_ = kNever;
};

}  // namespace

std::unique_ptr<Peripheral> make_adc_v3(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<AdcV3>(chip, spec); }
std::unique_ptr<Peripheral> make_adc_common_v3(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<AdcCommonV3>(chip, spec);
}

}  // namespace costar::target::stm32
