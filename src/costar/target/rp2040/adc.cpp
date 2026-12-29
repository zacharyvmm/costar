// ADC (datasheet 4.9): inputs 0 to 3 on GPIO26 to 29, and 4, the temperature
// sensor.  Voltages come from registers device `adc`: register n is input n's,
// in millivolts; the sensor's too (706 mV at 27 degrees, and 1.721 mV less for
// each degree more).
//
// A conversion takes 96 periods of clk_adc and is exact.  Errors never happen.
//
// Board: `irqs` = the interrupt; `dreq` = its request line.  Parameters:
//   vref_mv   the reference (3300)
#include <algorithm>
#include <array>
#include <memory>
#include <vector>

#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

namespace {

enum : uint32_t {
  CS = 0x00, RESULT = 0x04, FCS = 0x08, FIFO = 0x0C, DIV = 0x10, INTR = 0x14, INTE = 0x18, INTF = 0x1C, INTS = 0x20,
};
constexpr uint32_t kOn = bit(0), kSensorOn = bit(1), kStartOnce = bit(2), kStartMany = bit(3), kReady = bit(8);  // CS
constexpr uint32_t kFifoOn = bit(0), kShift = bit(1), kRequests = bit(3), kUnder = bit(10), kOver = bit(11);     // FCS
constexpr unsigned kInputs = 5, kSensor = 4;
constexpr size_t kDepth = 4;

class Adc final : public Model {
 public:
  Adc(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{CS, "CS", 0, 0x1F'700F, bit(10)}, {RESULT, "RESULT", 0, 0},
               {FCS, "FCS", 0, 0x0F00'000F, kUnder | kOver}, {FIFO, "FIFO", 0, 0}, {DIV, "DIV", 0, 0xFF'FFFF},
               {INTR, "INTR", 0, 0}, {INTE, "INTE", 0, 1}, {INTF, "INTF", 0, 1}, {INTS, "INTS", 0, 0}}),
        vref_mv_(static_cast<uint32_t>(std::clamp<int64_t>(param<int64_t>("vref_mv", 3300), 1, 100'000))) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }
  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg < kInputs) millivolts_[reg] = value;
  }

 private:
  void on_reset() override {
    samples_.clear();
    ends_ = next_start_ = kNever;
    update();
  }
  void on_state(StateIo& io) override { io(millivolts_, samples_, ends_, next_start_, fraction_); }

  Time cycles(uint64_t count) const {
    const uint64_t hz = clocks().hz(Clocks::kAdc);
    return hz == 0 ? kNever : ticks_to_ns(count, hz);
  }
  unsigned selected() const { return bits(reg_(CS), 12, 3); }

  void start() {
    if ((reg_(CS) & kOn) == 0) return warn_once(CS | 1, "a conversion is started while CS.EN is 0");
    if (ends_ != kNever) return;
    ends_ = time_add(chip_.now(), cycles(96));
  }
  uint64_t next_period() {
    const uint32_t divider = reg_(DIV);
    fraction_ += divider & 0xFF;
    const uint64_t period = 1 + (divider >> 8) + (fraction_ >> 8);
    fraction_ &= 0xFF;
    return period;
  }
  // The start of the one after this, when they repeat.
  void repeat() { next_start_ = time_add(chip_.now(), cycles(std::max<uint64_t>(next_period(), 96))); }
  // DIV was written, which restarts it, but not a conversion under way.
  void restart_divider() {
    if (next_start_ == kNever) return;
    fraction_ = 0;
    next_start_ = time_add(chip_.now(), cycles(next_period()));
    if (ends_ != kNever) next_start_ = std::max(next_start_, ends_);
  }

  void on_time() override {
    if (ends_ <= chip_.now()) converted();
    if (next_start_ <= chip_.now()) {
      repeat();
      start();
    }
    update();
  }
  void converted() {
    ends_ = kNever;
    const unsigned input = std::min(selected(), kInputs - 1);
    const bool off = input == kSensor && (reg_(CS) & kSensorOn) == 0;
    const uint64_t code = off ? 0 : uint64_t{millivolts_[input]} * 4096 / vref_mv_;
    reg_(RESULT) = static_cast<uint32_t>(std::min<uint64_t>(code, 4095));
    if (const uint32_t robin = bits(reg_(CS), 16, 5); robin != 0) {
      unsigned next = selected();
      do next = (next + 1) % kInputs;
      while ((robin & bit(next)) == 0);
      reg_(CS) = (reg_(CS) & ~0x7000u) | next << 12;
    }
    if ((reg_(FCS) & kFifoOn) == 0) return;
    if (samples_.size() >= kDepth) {
      reg_(FCS) |= kOver;
    } else {
      samples_.push_back(static_cast<uint16_t>((reg_(FCS) & kShift) != 0 ? reg_(RESULT) >> 4 : reg_(RESULT)));
    }
  }

  bool reached() const { return samples_.size() >= std::max(bits(reg_(FCS), 24, 4), 1u); }
  void update() {
    set_irq(0, (reached() && (reg_(INTE) & 1) != 0) || reg_(INTF) != 0);
    set_dreq(0, (reg_(FCS) & kRequests) != 0 && reached());
    chip_.schedule(*this, std::min(ends_, next_start_));
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg != FIFO) return result;
    if (samples_.empty()) {
      reg_(FCS) |= kUnder;
    } else {
      samples_.erase(samples_.begin());
    }
    update();
    return result;
  }
  std::optional<Time> steady_until(uint32_t reg) const override { return reg == FIFO ? std::nullopt : std::optional(kNever); }
  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case CS: return reg_(CS) | ((reg_(CS) & kOn) != 0 && ends_ == kNever ? kReady : 0);
      case FCS:
        return reg_(FCS) | (samples_.empty() ? bit(8) : 0) | (samples_.size() >= kDepth ? bit(9) : 0) |
               static_cast<uint32_t>(samples_.size()) << 16;
      case FIFO: return samples_.empty() ? 0 : samples_.front();
      case INTR: return reached() ? 1 : 0;
      case INTS: return ((reached() ? 1 : 0) & reg_(INTE)) | reg_(INTF);
      default: return reg_(reg);
    }
  }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CS) {
      const uint32_t before = reg_(CS);
      reg_(CS) = value & 0x1F'700B;
      if ((value & kOn) == 0) ends_ = kNever;
      if ((value & kStartOnce) != 0) start();
      const auto repeats = [](uint32_t control) { return (control & (kStartMany | kOn)) == (kStartMany | kOn); };
      const bool many = repeats(value);
      if (many && !repeats(before)) {
        fraction_ = 0;
        start();
        repeat();
      } else if (!many) {
        next_start_ = kNever;
      }
    } else if (reg == FCS) {
      reg_(FCS) = (value & 0x0F00'000F) | (reg_(FCS) & ~value & (kUnder | kOver));
    } else {
      reg_(reg) = value;
      if (reg == DIV) restart_divider();
    }
    update();
  }

  const uint32_t vref_mv_;
  std::array<uint32_t, kInputs> millivolts_{0, 0, 0, 0, 706};
  std::vector<uint16_t> samples_;
  Time ends_ = kNever;        // of the conversion
  Time next_start_ = kNever;  // of the next one, when they repeat
  uint32_t fraction_ = 0;     // of DIV, 1/256 periods
};

}  // namespace

std::unique_ptr<Model> make_adc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Adc>(chip, spec); }

}  // namespace costar::target::rp2040
