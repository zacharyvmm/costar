// Microsemi's CoreTimer 2.0, the timer on the APB bus of Mi-V designs.
#include <stdexcept>

#include "costar/target/params.hpp"
#include "costar/target/riscv/peripherals.hpp"

namespace costar::target::riscv {

namespace {

// A 32-bit counter that goes down once per 2 to 1024 clocks and requests an
// interrupt when it gets to 0.  Then it starts over from the load value, one
// count later, so a period has load + 1 counts; or stays at 0 (one-shot).
//
// Writing the load value starts the count and the prescaler over at once, also
// while the timer is off.  The prescaler always runs: a timer that is turned on
// later has its first count at the next multiple since that write.
//
// The few clocks that the real one takes to act on a write, and from 0 to its
// interrupt, are left out.
//
// `irqs`: the interrupt.  Parameters: clock_hz, the bus clock (66000000).
class CoreTimer final : public WordPeripheral {
 public:
  CoreTimer(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    hz_ = params.number("clock_hz", 66'000'000);
    params.finish();
    if (hz_ == 0) throw std::invalid_argument(spec.name + ": clock_hz must not be 0");
    if (irqs_.size() > 1) throw std::invalid_argument(spec.name + ": a CoreTimer has one interrupt");
  }

  void reset() override {
    load_ = 0;
    count_ = 0xFFFF'FFFF;
    control_ = prescale_ = 0;
    raw_ = false;
    restart_prescaler();
    update();
  }

  void state(StateIo& io) override { io(load_, count_, control_, prescale_, raw_, prescaler_from_, pulses_); }

  void on_time() override {
    settle();
    update();
  }

  std::string register_name(uint32_t offset) const override {
    switch (offset) {
      case kLoad: return "TimerLoad";
      case kValue: return "TimerValue";
      case kControl: return "TimerControl";
      case kPrescale: return "TimerPrescale";
      case kClear: return "TimerIntClr";
      case kRaw: return "TimerRIS";
      case kMasked: return "TimerMIS";
      default: return "";
    }
  }

 private:
  static constexpr uint32_t kLoad = 0x00, kValue = 0x04, kControl = 0x08, kPrescale = 0x0C, kClear = 0x10, kRaw = 0x14,
                            kMasked = 0x18;
  static constexpr uint32_t kEnabled = 1, kInterruptOn = 2, kOneShot = 4;

  bool enabled() const { return (control_ & kEnabled) != 0; }
  bool one_shot() const { return (control_ & kOneShot) != 0; }
  bool interrupt_on() const { return (control_ & kInterruptOn) != 0; }

  // Clocks per count: 2, 4 and so on; from 9 on they are 1024.
  uint64_t divider() const { return uint64_t{2} << (prescale_ < 9 ? prescale_ : 9); }
  uint64_t clocks() const { return ticks_at(chip_.now(), hz_); }
  uint64_t pulses() const { return (clocks() - prescaler_from_) / divider(); }
  Time time_of_pulse(uint64_t pulse) const { return time_of_tick(prescaler_from_ + pulse * divider(), hz_); }

  // Counts since `count_` was right.
  uint64_t passed() const { return enabled() ? pulses() - pulses_ : 0; }
  uint32_t count() const {
    const uint64_t counts = passed();
    if (counts <= count_) return static_cast<uint32_t>(count_ - counts);
    if (one_shot()) return 0;
    return static_cast<uint32_t>(load_ - (counts - count_ - 1) % (uint64_t{load_} + 1));
  }
  // Counts from `count_` until it gets to 0; 0: it never does.
  uint64_t counts_to_zero() const {
    if (!enabled()) return 0;
    if (count_ != 0) return count_;
    return one_shot() || load_ == 0 ? 0 : uint64_t{load_} + 1;
  }
  bool raw() const {
    const uint64_t counts = counts_to_zero();
    return raw_ || (counts != 0 && passed() >= counts);
  }

  std::optional<uint32_t> value(uint32_t offset) const override {
    switch (offset) {
      case kLoad: return load_;
      case kValue: return count();
      case kControl: return control_;
      case kPrescale: return prescale_;
      case kClear: return 0;
      case kRaw: return raw();
      case kMasked: return raw() && interrupt_on();
      default: return std::nullopt;
    }
  }

  std::optional<Time> steady_until(uint32_t offset) const override {
    if (offset == kValue) {
      const bool stays = !enabled() || (count() == 0 && (one_shot() || load_ == 0));
      return stays ? kNever : time_of_pulse(pulses() + 1);
    }
    if (offset == kRaw || offset == kMasked) return raw() ? kNever : next_zero();
    return kNever;
  }

  void write_word(uint32_t offset, uint32_t value) override {
    settle();
    switch (offset) {
      case kLoad:
        load_ = value;
        start_over();
        break;
      case kControl: {
        // Leaving one-shot mode is the other way to start over from 0.
        const bool starts_over = count_ == 0 && one_shot() && (value & kOneShot) == 0;
        control_ = value & (kEnabled | kInterruptOn | kOneShot);
        if (starts_over) start_over();
        break;
      }
      case kPrescale:
        prescale_ = value & 0xF;
        pulses_ = pulses();
        break;
      case kClear: raw_ = false; break;
      default: break;  // read-only
    }
    update();
  }

  // It is getting to 0 that counts: starting over from 0 does so too, once.
  void start_over() {
    if (load_ == 0 && count_ != 0) raw_ = true;
    count_ = load_;
    restart_prescaler();
  }
  void restart_prescaler() {
    prescaler_from_ = clocks();
    pulses_ = 0;
  }

  // Bring the count up to now.
  void settle() {
    const uint32_t count = this->count();
    raw_ = raw();
    count_ = count;
    pulses_ = pulses();
  }

  Time next_zero() const {
    const uint64_t counts = counts_to_zero();
    return counts == 0 ? kNever : time_of_pulse(pulses_ + counts);
  }

  // Once it has requested an interrupt, getting to 0 again changes nothing.
  void update() {
    if (!irqs_.empty()) chip_.set_irq(irqs_[0], raw_ && interrupt_on());
    chip_.schedule(*this, raw_ ? kNever : next_zero());
  }

  const std::vector<unsigned> irqs_;
  uint32_t hz_;
  uint32_t load_ = 0;
  uint32_t count_ = 0xFFFF'FFFF;  // after `pulses_`
  uint32_t control_ = 0;
  uint32_t prescale_ = 0;
  bool raw_ = false;             // the interrupt, whether it is enabled or not
  uint64_t prescaler_from_ = 0;  // the clock at which the prescaler was last 0
  uint64_t pulses_ = 0;          // of the prescaler since then
};

}  // namespace

std::unique_ptr<Peripheral> make_miv_coretimer(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<CoreTimer>(chip, spec);
}

}  // namespace costar::target::riscv
