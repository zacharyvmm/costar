// The two comparators of the STM32WB55 (RM0434, comparator), whose registers are laid out as
// the L4's.  Each compares the voltage at a pin with that at another pin or with a part of the
// internal reference, and its output is an EXTI line.
//
// Outside it is a registers device of its own name:
//
//   registers 0-127     the voltage at a pin in millivolts, by 16 * port + pin: PA0 is 0, PB0 16
//                       and PC5 37.  kFollowsPin (0xFFFFFFFF) takes that back
//   registers 128, 129  the outputs of COMP1 and COMP2, as in CSR.VALUE
//
// A pin that was given no voltage has that of its digital level, 0 or vdd_mv: so what drives
// a GPIO pin, or its pull resistor, is seen here too.
//
// The output follows at once: there is no start-up time, no propagation delay and no offset, so
// CSR.PWRMODE is only kept.  The hysteresis is the typical one.  A comparator that is off
// has a low output, whatever CSR.POLARITY says.
//
// Not modelled: the outputs on pins and as inputs of timers (capture, break and clear) and
// low-power timers.  Unsupported: blanking by a timer, and selections that the chip reserves
// (on the L4, the DAC's outputs).
//
// Board parameters:
//   plus1, plus2     the pins that INPSEL selects from: "gpioc.5 gpiob.2 gpioa.1"
//   minus1, minus2   those of INMSEL 6, and of 7 with INMESEL 0 to 3
//   exti_lines       of COMP1 and COMP2 ("20 21")
//   vdd_mv (3300), vrefint_mv (1212)
#include <algorithm>
#include <array>
#include <charconv>
#include <format>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

// CSR
constexpr uint32_t kOn = bit(0), kWindow = bit(9), kInverted = bit(15), kBridge = bit(22), kScaler = bit(23), kValue = bit(30),
                   kLock = bit(31);
constexpr uint32_t kKept = 0x86DF'81FD;  // what can be written in both; kWindow is only COMP2's
constexpr uint32_t kFirstPinInput = 6;   // of INMSEL

constexpr unsigned kPins = 128;  // of 8 ports
constexpr uint32_t kFollowsPin = ~0u;
constexpr uint32_t kFirstOutput = 128;
constexpr std::array<int64_t, 4> kHysteresis = {0, 8, 15, 27};  // mV

class Comp final : public Model, public PinListener {
 public:
  Comp(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, {{0, "COMP1_CSR"}, {4, "COMP2_CSR"}}),
        plus_{pins(spec, "plus1", 3), pins(spec, "plus2", 3)},
        minus_{pins(spec, "minus1", 5), pins(spec, "minus2", 5)},
        vdd_(millivolts_param(spec, "vdd_mv", 3300)),
        vrefint_(millivolts_param(spec, "vrefint_mv", 1212)) {
    given_.fill(kFollowsPin);
    const std::vector<std::string> lines = words(text_param(spec, "exti_lines", "20 21"));
    if (lines.size() != 2) throw std::invalid_argument(name() + ": exti_lines are those of COMP1 and COMP2");
    for (size_t n = 0; n < 2; ++n) {
      const char* const end = lines[n].data() + lines[n].size();
      const auto [at, error] = std::from_chars(lines[n].data(), end, lines_[n]);
      if (error != std::errc{} || at != end || lines_[n] >= 96) throw std::invalid_argument(name() + ": no such EXTI line: " + lines[n]);
    }
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }

  void input(std::string_view, uint32_t reg, uint32_t value) override {
    const auto has_pin = [reg](const std::vector<unsigned>& pins) { return std::ranges::find(pins, reg) != pins.end(); };
    if (std::ranges::none_of(plus_, has_pin) && std::ranges::none_of(minus_, has_pin)) {
      return chip_.trace("warning", reg, std::format("{}: input {} is no pin of a comparator", name(), reg));
    }
    given_[reg] = value;
    update();
  }

  void pin_changed(const Gpio&, unsigned, bool) override { update(); }

 private:
  static uint32_t millivolts_param(const PeripheralSpec& spec, const char* key, int64_t fallback) {
    const int64_t value = int_param(spec, key, fallback);
    if (value < 0 || value > 10'000) throw std::invalid_argument(std::format("{}: {} must be in millivolts", spec.name, key));
    return static_cast<uint32_t>(value);
  }

  // By 16 * port + pin.
  static std::vector<unsigned> pins(const PeripheralSpec& spec, const char* key, size_t most) {
    std::vector<unsigned> all;
    for (const std::string& text : words(text_param(spec, key, ""))) {
      const PinName pin = parse_pin(text, spec.name + ": " + key);
      if (pin.port.size() != 5 || !pin.port.starts_with("gpio") || pin.port[4] < 'a' || pin.port[4] > 'h') {
        throw std::invalid_argument(std::format("{}: {}: \"{}\" should be a pin, as \"gpioa.5\"", spec.name, key, text));
      }
      all.push_back(16 * static_cast<unsigned>(pin.port[4] - 'a') + pin.pin);
    }
    if (all.empty() || all.size() > most) throw std::invalid_argument(std::format("{}: {} names 1 to {} pins", spec.name, key, most));
    return all;
  }

  void connect() override {
    exti_ = part<Exti>("exti");
    std::array<bool, kPins> heard{};
    for (const auto* side : {&plus_, &minus_}) {
      for (const std::vector<unsigned>& pins : *side) {
        for (const unsigned pin : pins) {
          Gpio*& port = ports_[pin / 16];
          if (port == nullptr) port = part<Gpio>(std::string("gpio") + static_cast<char>('a' + pin / 16));
          if (port != nullptr && !std::exchange(heard[pin], true)) port->add_listener(pin % 16, *this);
        }
      }
    }
  }

  // The voltages outside stay.
  void on_reset() override { update(); }
  void on_state(StateIo& io) override { io(given_, high_, shown_); }

  // Every change of an input is one of the output, at once.
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  uint32_t value(uint32_t reg) const override { return reg_(reg) | (output(reg / 4) ? kValue : 0); }

  void on_write(uint32_t reg, uint32_t value) override {
    if ((reg_(reg) & kLock) != 0) return;  // until a reset
    reg_(reg) = value & (reg == 0 ? kKept : kKept | kWindow);
    update();
  }

  bool output(size_t n) const {
    const uint32_t control = reg_(static_cast<uint32_t>(4 * n));
    return (control & kOn) != 0 && high_[n] != ((control & kInverted) != 0);
  }

  uint32_t pin_millivolts(unsigned pin) const {
    if (given_[pin] != kFollowsPin) return given_[pin];
    const Gpio* port = ports_[pin / 16];
    return port != nullptr && port->level(pin % 16) ? vdd_ : 0;
  }

  std::optional<uint32_t> plus_millivolts(size_t n) {
    // Window mode: both compare the pin of COMP1.
    if (n == 1 && (reg_(4) & kWindow) != 0) n = 0;
    const uint32_t selection = bits(reg_(static_cast<uint32_t>(4 * n)), 7, 2);
    if (selection >= plus_[n].size()) {
      unsupported(std::format("COMP{} compares a reserved input (INPSEL {})", n + 1, selection));
      return std::nullopt;
    }
    return pin_millivolts(plus_[n][selection]);
  }

  std::optional<uint32_t> minus_millivolts(size_t n) {
    const uint32_t control = reg_(static_cast<uint32_t>(4 * n));
    const uint32_t selection = bits(control, 4, 3);
    if (selection < 4) {
      // One scaler and one bridge serve both comparators.
      const uint32_t shared = reg_(0) | reg_(4);
      if ((shared & kScaler) == 0) {
        warn_once(static_cast<uint32_t>(0x100 + n), std::format("COMP{} compares with VREFINT, but the scaler is off (SCALEN)", n + 1));
        return 0;
      }
      // Without the bridge, all of its taps have the whole voltage.
      return (shared & kBridge) != 0 ? vrefint_ * (selection + 1) / 4 : vrefint_;
    }
    const size_t pin = selection == kFirstPinInput ? 0 : 1 + bits(control, 25, 2);
    if (selection < kFirstPinInput || pin >= minus_[n].size()) {
      unsupported(std::format("COMP{} compares with a reserved input (INMSEL {}, INMESEL {})", n + 1, selection, bits(control, 25, 2)));
      return std::nullopt;
    }
    return pin_millivolts(minus_[n][pin]);
  }

  void update() {
    for (size_t n = 0; n < 2; ++n) compare(n);
    for (size_t n = 0; n < 2; ++n) {
      const bool level = output(n);
      if (level != shown_[n]) {
        shown_[n] = level;
        chip_.set_output(name(), static_cast<uint32_t>(kFirstOutput + n), level);
      }
      // Also when it is as it was: EXTI knows.
      if (exti_ != nullptr) exti_->set_line(lines_[n], level);
    }
  }

  void compare(size_t n) {
    const uint32_t control = reg_(static_cast<uint32_t>(4 * n));
    if ((control & kOn) == 0) {
      high_[n] = false;
      return;
    }
    if (bits(control, 18, 3) != 0) return unsupported(std::format("COMP{} is blanked by a timer (BLANKING)", n + 1));
    const std::optional<uint32_t> plus = plus_millivolts(n), minus = minus_millivolts(n);
    if (!plus || !minus) return;
    // It rises above the minus input, and falls below that by the hysteresis.
    const int64_t threshold = int64_t{*minus} - (high_[n] ? kHysteresis[bits(control, 16, 2)] : 0);
    high_[n] = *plus > threshold;
  }

  const std::array<std::vector<unsigned>, 2> plus_, minus_;
  const uint32_t vdd_, vrefint_;
  std::array<unsigned, 2> lines_{};
  Exti* exti_ = nullptr;
  std::array<Gpio*, kPins / 16> ports_{};

  std::array<uint32_t, kPins> given_;     // from outside, or kFollowsPin
  std::array<bool, 2> high_{}, shown_{};  // before POLARITY; what the device last said
};

}  // namespace

std::unique_ptr<Peripheral> make_comp(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Comp>(chip, spec); }

}  // namespace costar::target::stm32
