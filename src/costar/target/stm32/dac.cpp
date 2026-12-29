// The digital-to-analog converter (RM0090 ch. 14, RM0351 ch. 19, RM0440 ch. 22), two
// channels with triggers, DMA, and noise and triangle waves.
//
// Outside it is a registers device of its own name: registers 0 and 1 are the
// output voltages in millivolts.
//
// Unsupported, of the later ones: sample and hold, calibration of the offset, sawtooth
// waves, two data for one DMA request and signed data.
//
// Board: `irqs` = the DMA underrun interrupt.  Parameters:
//   vref_mv    3300
//   layout     "f4" (also the F0's, F1's and F3's), "l4" (with MCR and what belongs to
//              it), "g0" or "g4" (also with more triggers)
//   triggers   what each value of TSEL is: "tim6 tim8 exti9 software -"; the F4's
#include <algorithm>
#include <array>
#include <format>
#include <stdexcept>
#include <string>
#include <vector>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/tim.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR = 0x00, SWTRIGR = 0x04, DHR12R1 = 0x08, DHR12L1 = 0x0C, DHR8R1 = 0x10, DHR12R2 = 0x14, DHR12L2 = 0x18, DHR8R2 = 0x1C,
  DHR12RD = 0x20, DHR12LD = 0x24, DHR8RD = 0x28, DOR1 = 0x2C, DOR2 = 0x30, SR = 0x34,
  CCR = 0x38, MCR = 0x3C, SHSR1 = 0x40, SHSR2 = 0x44, SHHR = 0x48, SHRR = 0x4C,
};
// CR, for channel 1; channel 2's are 16 bits higher.
constexpr uint32_t kOn = bit(0), kCalibrating = bit(14), kDmaOn = bit(12), kUnderrunIe = bit(13);
constexpr uint32_t kUnderrun = bit(13);

Registers table(const std::string& layout) {
  Registers all = {{CR, "CR"}, {SWTRIGR, "SWTRIGR"}, {DHR12R1, "DHR12R1"}, {DHR12L1, "DHR12L1"}, {DHR8R1, "DHR8R1"},
                   {DHR12R2, "DHR12R2"}, {DHR12L2, "DHR12L2"}, {DHR8R2, "DHR8R2"}, {DHR12RD, "DHR12RD"}, {DHR12LD, "DHR12LD"},
                   {DHR8RD, "DHR8RD"}, {DOR1, "DOR1"}, {DOR2, "DOR2"}, {SR, "SR"}};
  if (layout == "f4") return all;
  for (const Register& more : Registers{{CCR, "CCR"}, {MCR, "MCR"}, {SHSR1, "SHSR1"}, {SHSR2, "SHSR2"}, {SHHR, "SHHR", 0x0001'0001},
                                        {SHRR, "SHRR", 0x0001'0001}}) {
    all.push_back(more);
  }
  return all;
}

std::string layout_of(const PeripheralSpec& spec) {
  std::string layout = text_param(spec, "layout", "f4");
  if (layout != "f4" && layout != "l4" && layout != "g0" && layout != "g4") {
    throw std::invalid_argument(spec.name + ": layout must be f4, l4, g0 or g4");
  }
  return layout;
}

class Dac final : public Model, public TriggerListener {
 public:
  Dac(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(layout_of(spec))),
        vref_(static_cast<uint32_t>(int_param(spec, "vref_mv", 3300))),
        triggers_(words(text_param(spec, "triggers", "tim6 tim8 tim7 tim5 tim2 tim4 exti9 software"))),
        long_triggers_(layout_of(spec).starts_with('g')),
        is_g4_(layout_of(spec) == "g4") {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }

  bool listens(const TriggerSource& source, Trigger what, unsigned line) const override {
    return selects(0, source, what, line) || selects(1, source, what, line);
  }
  void triggered(const TriggerSource& source, Trigger what, unsigned line, Edges edges) override {
    if ((edges & kRisingEdge) == 0) return;
    for (unsigned c = 0; c < 2; ++c) {
      if (selects(c, source, what, line)) convert(c);
    }
    update();
  }

 private:
  uint32_t control(unsigned channel) const { return reg_(CR) >> 16 * channel; }

  // On, and waiting for a trigger (CR.TEN).
  bool triggered(unsigned channel) const {
    const uint32_t enable = long_triggers_ ? bit(1) : bit(2);
    return (~control(channel) & (kOn | enable)) == 0;
  }
  // CR.TSEL
  std::string_view trigger(unsigned channel) const {
    const uint32_t selection = long_triggers_ ? bits(control(channel), 2, 4) : bits(control(channel), 3, 3);
    return selection < triggers_.size() ? std::string_view(triggers_[selection]) : "-";
  }

  bool selects(unsigned channel, const TriggerSource& source, Trigger what, unsigned line) const {
    if (!triggered(channel)) return false;
    const std::string_view selected = trigger(channel);
    if (what == Trigger::ExtiLine) return selected == "exti9" && line == 9;
    return what == Trigger::Output && dynamic_cast<const Peripheral&>(source).name() == selected;
  }

  void connect() override {
    dma_[0].connect(chip_, name() + "_ch1");
    dma_[1].connect(chip_, name() + "_ch2");
    for (const std::string& name : triggers_) {
      Timer* timer = part<Timer>(name);
      if (timer == nullptr || std::ranges::find(timers_, timer) != timers_.end()) continue;
      timer->add_listener(*this);
      timers_.push_back(timer);
    }
    if (Exti* exti = part<Exti>("exti")) exti->add_listener(*this);
  }

  void on_reset() override {
    held_ = {};
    noise_ = {0xAAA, 0xAAA};
    triangle_ = {};
    falling_ = {};
    show();
    for (DmaRequest& line : dma_) line.reset();
  }

  void on_state(StateIo& io) override {
    io(held_, noise_, triangle_, falling_, shown_);
    for (DmaRequest& line : dma_) line.state(io);
  }

  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case SWTRIGR: return 0;
      case DHR12R1: return held_[0];
      case DHR12L1: return held_[0] << 4;
      case DHR8R1: return held_[0] >> 4;
      case DHR12R2: return held_[1];
      case DHR12L2: return held_[1] << 4;
      case DHR8R2: return held_[1] >> 4;
      case DHR12RD: return held_[0] | held_[1] << 16;
      case DHR12LD: return held_[0] << 4 | held_[1] << 20;
      case DHR8RD: return held_[0] >> 4 | held_[1] >> 4 << 8;
      case SR: return reg_(SR) | (is_g4_ ? (control(0) & kOn) << 11 | (control(1) & kOn) << 27 : 0);  // ready
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    const uint32_t before = reg_(CR);
    if (reg == CR && has(MCR) && (value & (kCalibrating | kCalibrating << 16)) != 0) return unsupported("calibrating the offset (CR.CEN)");
    if (reg == CR && is_g4_ && (bits(value, 6, 2) == 3 || bits(value, 22, 2) == 3)) return unsupported("sawtooth waves (CR.WAVE)");
    if (reg == MCR && (value & 0x0004'0004) != 0) return unsupported("sample and hold (MCR.MODE)");
    if (reg == MCR && is_g4_ && (value & 0x0300'0300) != 0) return unsupported("DMA of two data at once, or signed data (MCR)");
    if (reg == CR) tell_timers(&Timer::listeners_change);
    switch (reg) {
      case CR: reg_(CR) = value; break;
      case SWTRIGR:
        for (unsigned c = 0; c < 2; ++c) {
          if ((value & bit(c)) != 0 && triggered(c) && trigger(c) == "software") convert(c);
        }
        break;
      case DHR12R1: hold(0, value); break;
      case DHR12L1: hold(0, value >> 4); break;
      case DHR8R1: hold(0, value << 4); break;
      case DHR12R2: hold(1, value); break;
      case DHR12L2: hold(1, value >> 4); break;
      case DHR8R2: hold(1, value << 4); break;
      case DHR12RD: hold(0, value); hold(1, value >> 16); break;
      case DHR12LD: hold(0, value >> 4); hold(1, value >> 20); break;
      case DHR8RD: hold(0, value << 4); hold(1, value >> 4); break;
      case SR: reg_(SR) &= ~value; break;
      case DOR1: case DOR2: break;  // read-only
      default: reg_(reg) = value;
    }
    if (reg == CR && before != value) {
      tell_timers(&Timer::listeners_changed);
      for (unsigned c = 0; c < 2; ++c) {
        const bool switched_on = (control(c) & kOn) != 0 && (before >> 16 * c & kOn) == 0;
        if (switched_on && !triggered(c)) reg_(DOR1 + 4 * c) = held_[c];
        if ((control(c) & kDmaOn) == 0) dma_[c].set(false);
      }
    }
    show();
    update();
  }

  void tell_timers(void (Timer::*what)()) {
    for (Timer* timer : timers_) (timer->*what)();
  }

  void hold(unsigned channel, uint32_t value) {
    held_[channel] = value & 0xFFF;
    dma_[channel].set(false);
    if ((control(channel) & kOn) != 0 && !triggered(channel)) reg_(DOR1 + 4 * channel) = held_[channel];
  }

  void convert(unsigned channel) {
    const uint32_t control = this->control(channel);
    const uint32_t amplitude = (2u << std::min(bits(control, 8, 4), 11u)) - 1;
    uint32_t output = held_[channel];
    if (bits(control, 6, 2) == 1) {
      const uint32_t noise = noise_[channel];
      output = (output + (noise & amplitude)) & 0xFFF;
      const uint32_t feedback = (noise ^ noise >> 1 ^ noise >> 4 ^ noise >> 6) & 1;
      noise_[channel] = noise >> 1 | (feedback ^ (noise == 0 ? 1u : 0u)) << 11;
    } else if (bits(control, 6, 2) >= 2) {
      output = (output + triangle_[channel]) & 0xFFF;
      if (triangle_[channel] >= amplitude) falling_[channel] = true;
      if (triangle_[channel] == 0) falling_[channel] = false;
      triangle_[channel] += falling_[channel] ? -1u : 1u;
    }
    reg_(DOR1 + 4 * channel) = output;
    show();
    if ((control & kDmaOn) == 0) return;
    if (waiting(channel)) {
      reg_(SR) |= kUnderrun << 16 * channel;
      return;
    }
    dma_[channel].set(true);
  }

  // The last request wasn't served yet.
  bool waiting(unsigned channel) const { return dma_[channel].level(); }

  void show() {
    for (unsigned c = 0; c < 2; ++c) {
      const uint32_t millivolts = (control(c) & kOn) != 0 ? reg_(DOR1 + 4 * c) * vref_ / 4095 : 0;
      if (millivolts != shown_[c]) chip_.set_output(name(), c, millivolts);
      shown_[c] = millivolts;
    }
  }

  void update() {
    bool active = false;
    for (unsigned c = 0; c < 2; ++c) active |= (reg_(SR) >> 16 * c & kUnderrun) != 0 && (control(c) & kUnderrunIe) != 0;
    set_irq(0, active);
  }

  const uint32_t vref_;
  const std::vector<std::string> triggers_;
  const bool long_triggers_, is_g4_;
  std::vector<Timer*> timers_;
  std::array<DmaRequest, 2> dma_;
  std::array<uint32_t, 2> held_{}, noise_{0xAAA, 0xAAA}, triangle_{};
  std::array<bool, 2> falling_{};
  std::array<uint32_t, 2> shown_{};
};

}  // namespace

std::unique_ptr<Peripheral> make_dac(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Dac>(chip, spec); }

}  // namespace costar::target::stm32
