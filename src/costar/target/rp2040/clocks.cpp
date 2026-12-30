#include "costar/target/rp2040/clocks.hpp"

#include <algorithm>
#include <format>
#include <memory>

#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

namespace {

// Clock n's registers are at 12 n.
constexpr uint32_t kStride = 0x0C, CTRL = 0x0, DIV = 0x4, SELECTED = 0x8;
enum : uint32_t {
  RESUS_CTRL = 0x78, RESUS_STATUS = 0x7C, FC0_REF_KHZ = 0x80, FC0_MIN_KHZ = 0x84, FC0_MAX_KHZ = 0x88, FC0_DELAY = 0x8C,
  FC0_INTERVAL = 0x90, FC0_SRC = 0x94, FC0_STATUS = 0x98, FC0_RESULT = 0x9C, WAKE_EN0 = 0xA0, WAKE_EN1 = 0xA4,
  SLEEP_EN0 = 0xA8, SLEEP_EN1 = 0xAC, ENABLED0 = 0xB0, ENABLED1 = 0xB4, INTR = 0xB8, INTE = 0xBC, INTF = 0xC0,
  INTS = 0xC4,
};
constexpr uint32_t kEnable = bit(11), kKill = bit(10);
constexpr uint32_t kResusClear = bit(16), kResusForce = bit(12), kResusEnable = bit(8);

Registers clock_table() {
  Registers all;
  static constexpr const char* kNames[] = {"GPOUT0", "GPOUT1", "GPOUT2", "GPOUT3", "REF", "SYS", "PERI", "USB",
                                           "ADC", "RTC"};
  static constexpr uint32_t kControl[] = {0x131DE0, 0x131DE0, 0x131DE0, 0x131DE0, 0x63, 0xE1, 0xCE0, 0x130CE0,
                                          0x130CE0, 0x130CE0};
  static constexpr uint32_t kDivider[] = {~0u, ~0u, ~0u, ~0u, 0x300, ~0u, 0, 0x300, 0x300, ~0u};
  for (unsigned n = 0; n < Clocks::kClocks; ++n) {
    const std::string name = std::format("CLK_{}_", kNames[n]);
    all.push_back({n * kStride + CTRL, name + "CTRL", 0, kControl[n]});
    // CLK_PERI has no divider, and the Pico SDK reads it all the same: 0.
    const uint32_t undivided = kDivider[n] != 0 ? 0x100 : 0;
    all.push_back({n * kStride + DIV, name + "DIV", undivided, kDivider[n]});
    all.push_back({n * kStride + SELECTED, name + "SELECTED", 1, 0});
  }
  const Registers more = {
      {RESUS_CTRL, "CLK_SYS_RESUS_CTRL", 0xFF, 0x111FF}, {RESUS_STATUS, "CLK_SYS_RESUS_STATUS", 0, 0},
      {FC0_REF_KHZ, "FC0_REF_KHZ", 0, 0xFFFFF}, {FC0_MIN_KHZ, "FC0_MIN_KHZ", 0, 0x1FFFFFF},
      {FC0_MAX_KHZ, "FC0_MAX_KHZ", 0x1FFFFFF, 0x1FFFFFF}, {FC0_DELAY, "FC0_DELAY", 1, 7},
      {FC0_INTERVAL, "FC0_INTERVAL", 8, 15}, {FC0_SRC, "FC0_SRC", 0, 0xFF}, {FC0_STATUS, "FC0_STATUS", 0, 0},
      {FC0_RESULT, "FC0_RESULT", 0, 0}, {WAKE_EN0, "WAKE_EN0", ~0u}, {WAKE_EN1, "WAKE_EN1", 0x7FFF, 0x7FFF},
      {SLEEP_EN0, "SLEEP_EN0", ~0u}, {SLEEP_EN1, "SLEEP_EN1", 0x7FFF, 0x7FFF}, {ENABLED0, "ENABLED0", 0, 0},
      {ENABLED1, "ENABLED1", 0, 0}, {INTR, "INTR", 0, 0}, {INTE, "INTE", 0, 1}, {INTF, "INTF", 0, 1},
      {INTS, "INTS", 0, 0}};
  all.insert(all.end(), more.begin(), more.end());
  return all;
}

}  // namespace

Clocks::Clocks(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, clock_table()) {}

void Clocks::connect() {
  rosc_ = &part<ClockSource>("rosc");
  xosc_ = &part<ClockSource>("xosc");
  pll_sys_ = &part<ClockSource>("pll_sys");
  pll_usb_ = &part<ClockSource>("pll_usb");
}

void Clocks::attach(Model& model) {
  if (&model != this) models_.push_back(&model);
}

void Clocks::notify() {
  for (Model* const model : models_) model->clocks_changed();
}

void Clocks::on_reset() {
  hz_ = {};
  resussed_ = false;
  refresh();
}

uint64_t Clocks::auxiliary(Clock clock) const {
  const uint32_t control = reg_(clock * kStride + CTRL);
  using Sources = std::array<const ClockSource*, 5>;
  const Sources of_sys = {pll_sys_, pll_usb_, rosc_, xosc_}, of_usb = {pll_usb_, pll_sys_, rosc_, xosc_};
  const uint32_t source = clock == kRef ? bits(control, 5, 2) : bits(control, 5, clock <= kGpout3 ? 4 : 3);
  const ClockSource* from = nullptr;
  switch (clock) {
    case kRef: from = source == 0 ? pll_usb_ : nullptr; break;
    case kSys: from = source < 4 ? of_sys[source] : nullptr; break;
    case kPeri:
      if (source == 0) return hz_[kSys];
      from = source < 5 ? of_sys[source - 1] : nullptr;
      break;
    case kUsb:
    case kAdc:
    case kRtc: from = source < 4 ? of_usb[source] : nullptr; break;
    default: {  // the outputs
      if (source >= 6 && source <= 10) {
        static constexpr Clock kInside[] = {kSys, kUsb, kAdc, kRtc, kRef};
        return hz_[kInside[source - 6]];
      }
      from = source == 0 ? pll_sys_ : source == 3 ? pll_usb_ : source == 4 ? rosc_ : source == 5 ? xosc_ : nullptr;
    }
  }
  return from == nullptr ? 0 : from->hz();
}

uint64_t Clocks::rate(Clock clock) const {
  const uint32_t control = reg_(clock * kStride + CTRL);
  uint64_t from = 0;
  if (clock == kRef) {
    const uint32_t source = bits(control, 0, 2);
    from = source == 0 ? rosc_->hz() : source == 2 ? xosc_->hz() : auxiliary(clock);
  } else if (clock == kSys) {
    from = resussed_ || (control & 1) == 0 ? hz_[kRef] : auxiliary(clock);
  } else if ((control & (kEnable | kKill)) == kEnable) {
    from = auxiliary(clock);
  }
  if (clock == kPeri) return from;
  // 24.8 fixed point; the integer part 0 means 2^16.
  const uint64_t divider = reg_(clock * kStride + DIV);
  const uint64_t by = divider >> 8 == 0 ? (uint64_t{1} << 24) + divider : divider;
  return from * 256 / by;
}

// Whether resus takes clk_sys over: no edge of it comes in TIMEOUT periods of
// clk_ref, or firmware forces it.
bool Clocks::needs_resus() const {
  const uint32_t control = reg_(RESUS_CTRL);
  if ((control & kResusClear) != 0) return false;
  if ((control & kResusForce) != 0) return true;
  return (control & kResusEnable) != 0 && hz_[kSys] * bits(control, 0, 8) < hz_[kRef];
}

void Clocks::update_irq() { set_irq(0, value(INTS) != 0); }

void Clocks::refresh() {
  if (rosc_ == nullptr) return;  // the board is still being built
  const std::array<uint64_t, kClocks> before = hz_;
  // clk_ref and clk_sys first: others can run from them.
  hz_[kRef] = rate(kRef);
  hz_[kSys] = rate(kSys);
  if (!resussed_ && needs_resus()) {
    resussed_ = true;
    hz_[kSys] = rate(kSys);
  }
  for (const Clock clock : {kPeri, kUsb, kAdc, kRtc, kGpout0, kGpout1, kGpout2, kGpout3}) hz_[clock] = rate(clock);
  update_irq();
  if (hz_[kSys] == 0) {
    hz_[kSys] = before[kSys];
    if (!power_on()) unsupported("clk_sys has no clock: its source is stopped, or a GPIO pin");
    return;
  }
  if (hz_[kSys] != before[kSys]) chip_.set_core_clock(hz_[kSys]);
  if (hz_ == before) return;
  notify();
}

// What the frequency counter finds, in Hz.
uint64_t Clocks::counted() const {
  static constexpr Clock kInside[] = {kRef, kSys, kPeri, kUsb, kAdc, kRtc};
  const uint32_t source = reg_(FC0_SRC);
  switch (source) {
    case 1: return pll_sys_->hz();
    case 2: return pll_usb_->hz();
    case 3:
    case 4: return rosc_->hz();
    case 5: return xosc_->hz();
    default: return source >= 8 && source < 14 ? hz_[kInside[source - 8]] : 0;
  }
}

uint32_t Clocks::value(uint32_t reg) const {
  if (reg < RESUS_CTRL && reg % kStride == SELECTED) {
    const auto clock = static_cast<Clock>(reg / kStride);
    const uint32_t control = reg_(clock * kStride + CTRL);
    return clock == kRef ? bit(bits(control, 0, 2)) : clock == kSys ? bit(resussed_ ? 0 : control & 1) : 1;
  }
  switch (reg) {
    case FC0_STATUS: {
      if (reg_(FC0_SRC) == 0) return 0;
      const uint64_t khz = counted() / 1000;
      const uint32_t in_range = khz >= reg_(FC0_MIN_KHZ) && khz <= reg_(FC0_MAX_KHZ) ? bit(0) : 0;
      return bit(4) | in_range;  // done
    }
    case FC0_RESULT: return static_cast<uint32_t>(counted() * 32 / 1000);
    case ENABLED0: return reg_(WAKE_EN0);
    case ENABLED1: return reg_(WAKE_EN1);
    case RESUS_STATUS:
    case INTR: return resussed_ ? 1 : 0;
    case INTS: return (value(INTR) & reg_(INTE)) | reg_(INTF);
    default: return reg_(reg);
  }
}

void Clocks::on_write(uint32_t reg, uint32_t value) {
  reg_(reg) = value;
  if (reg == RESUS_CTRL && (value & kResusClear) != 0) resussed_ = false;
  if (reg <= RESUS_CTRL) refresh();
  if (reg == INTE || reg == INTF) update_irq();
}

// ── Oscillators and PLLs ──────────────────────────────────────────────

namespace {

// The crystal oscillator: stable after the STARTUP delay.
// Parameters: hz (12000000).
class Xosc final : public ClockSource {
 public:
  enum : uint32_t { CTRL = 0x00, STATUS = 0x04, DORMANT = 0x08, STARTUP = 0x0C, COUNT = 0x1C };
  Xosc(Chip& chip, const PeripheralSpec& spec)
      : ClockSource(chip, spec, {{CTRL, "CTRL", 0, 0xFFFFFF}, {STATUS, "STATUS", 0, 0, bit(24)}, {DORMANT, "DORMANT"},
                                 {STARTUP, "STARTUP", 0, 0x103FFF}, {COUNT, "COUNT", 0, 0xFF}}),
        crystal_(static_cast<uint64_t>(param<int64_t>("hz", 12'000'000))) {}

  uint64_t hz() const override { return stable_ ? crystal_ : 0; }

 private:
  static constexpr uint32_t kOn = 0xFAB, kOff = 0xD1E, kDormant = 0x636F'6D61, kAwake = 0x7761'6B65;

  void connect() override { of_ = &part<Clocks>("clocks"); }
  void on_reset() override {
    if (!was_kept()) {
      stable_ = on_ = false;
      stable_at_ = kNever;
      counting_from_ = 0;
    }
    chip_.schedule(*this, stable_at_);
    of_->source_changed();
  }
  void on_state(StateIo& io) override { io(kept_, stable_, on_, stable_at_, counting_from_, count_); }
  void on_time() override {
    stable_ = true;
    stable_at_ = kNever;
    of_->source_changed();
  }
  std::optional<Time> steady_until(uint32_t reg) const override { return reg == COUNT ? std::nullopt : std::optional(kNever); }
  uint32_t value(uint32_t reg) const override {
    if (reg == STATUS) return (stable_ ? bit(31) : 0) | (on_ ? bit(12) : 0);
    if (reg == COUNT) {
      const uint64_t passed = on_ ? ns_to_ticks(chip_.now() - counting_from_, crystal_) : count_;
      return static_cast<uint32_t>(count_ - std::min<uint64_t>(passed, count_));
    }
    return reg_(reg);
  }
  void on_write(uint32_t reg, uint32_t value) override {
    reg_(reg) = value;
    if (reg == COUNT) count_ = value, counting_from_ = chip_.now();
    if (reg == DORMANT && value == kDormant) return unsupported("the dormant mode (DORMANT)");
    if (reg == DORMANT) reg_(DORMANT) = kAwake;
    if (reg != CTRL) return;
    const uint32_t enable = value >> 12;
    if (enable == kOn && !on_) {
      on_ = true;
      const uint64_t delay = uint64_t{bits(reg_(STARTUP), 0, 14)} * 256 * ((reg_(STARTUP) & bit(20)) != 0 ? 4 : 1);
      stable_at_ = time_add(chip_.now(), ticks_to_ns(delay, crystal_));
      chip_.schedule(*this, stable_at_);
    } else if (enable == kOff && on_) {
      stable_ = on_ = false;
      stable_at_ = kNever;
      chip_.schedule(*this, stable_at_);
      of_->source_changed();
    }
  }

  const uint64_t crystal_;
  Clocks* of_ = nullptr;
  bool stable_ = false, on_ = false;
  Time stable_at_ = kNever;
  Time counting_from_ = 0;
  uint64_t count_ = 0;
};

// The ring oscillator.  Its frequency isn't what a real one's is after changes
// of FREQA and FREQB, only DIV counts.  RANDOMBIT comes from a generator that
// the board's serial number seeds.
// Parameters: hz (6500000), with DIV at its reset value.
class Rosc final : public ClockSource {
 public:
  enum : uint32_t {
    CTRL = 0x00, FREQA = 0x04, FREQB = 0x08, DORMANT = 0x0C, DIV = 0x10, PHASE = 0x14, STATUS = 0x18,
    RANDOMBIT = 0x1C, COUNT = 0x20,
  };
  Rosc(Chip& chip, const PeripheralSpec& spec)
      : ClockSource(chip, spec,
                    {{CTRL, "CTRL", 0xAA0, 0xFFFFFF}, {FREQA, "FREQA", 0, 0xFFFF7777}, {FREQB, "FREQB", 0, 0xFFFF7777},
                     {DORMANT, "DORMANT"}, {DIV, "DIV", kDivPass + 16, 0xFFF}, {PHASE, "PHASE", 8, 0xFFF},
                     {STATUS, "STATUS", 0, 0, bit(24)}, {RANDOMBIT, "RANDOMBIT", 1, 0}, {COUNT, "COUNT", 0, 0xFF}}),
        nominal_(static_cast<uint64_t>(param<int64_t>("hz", 6'500'000))) {}

  uint64_t hz() const override {
    if (off()) return 0;
    const uint32_t field = reg_(DIV) - kDivPass;
    const uint32_t by = field == 0 || field > 31 ? 32 : field;
    return nominal_ * 16 / by;
  }

 private:
  static constexpr uint32_t kDivPass = 0xAA0, kOff = 0xD1E, kDormant = 0x636F'6D61, kAwake = 0x7761'6B65;

  bool off() const { return reg_(CTRL) >> 12 == kOff; }
  void connect() override {
    of_ = &part<Clocks>("clocks");
    random_ = 0x9E37'79B9'7F4A'7C15 ^ (chip_.serial() + 1) * 0xD134'2543'DE82'EF95;
  }
  void on_reset() override {
    was_kept();
    of_->source_changed();
  }
  void on_state(StateIo& io) override { io(kept_, random_, counting_from_, count_); }
  uint32_t on_read(uint32_t reg) override {
    if (reg != RANDOMBIT) return value(reg);
    random_ ^= random_ << 13, random_ ^= random_ >> 7, random_ ^= random_ << 17;
    return static_cast<uint32_t>(random_ >> 40) & 1;
  }
  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == RANDOMBIT || reg == COUNT ? std::nullopt : std::optional(kNever);
  }
  uint32_t value(uint32_t reg) const override {
    if (reg == STATUS) return off() ? 0 : bit(31) | bit(16) | bit(12);
    if (reg == RANDOMBIT) return static_cast<uint32_t>(random_ >> 40) & 1;
    if (reg == COUNT) {
      const uint64_t passed = ns_to_ticks(chip_.now() - counting_from_, hz());
      return static_cast<uint32_t>(count_ - std::min<uint64_t>(passed, count_));
    }
    return reg_(reg);
  }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == DORMANT && value == kDormant) return unsupported("the dormant mode (DORMANT)");
    reg_(reg) = reg == DORMANT ? kAwake : value;
    if (reg == COUNT) count_ = value, counting_from_ = chip_.now();
    if (reg == CTRL || reg == DIV) of_->source_changed();
  }

  const uint64_t nominal_;
  Clocks* of_ = nullptr;
  uint64_t random_ = 1;
  Time counting_from_ = 0;
  uint64_t count_ = 0;
};

// A PLL, which locks at once.
class Pll final : public ClockSource {
 public:
  enum : uint32_t { CS = 0x0, PWR = 0x4, FBDIV_INT = 0x8, PRIM = 0xC };
  Pll(Chip& chip, const PeripheralSpec& spec)
      : ClockSource(chip, spec, {{CS, "CS", 1, 0x13F}, {PWR, "PWR", 0x2D, 0x2D}, {FBDIV_INT, "FBDIV_INT", 0, 0xFFF},
                                 {PRIM, "PRIM", 0x77000, 0x77000}}) {}

  uint64_t hz() const override {
    if (held_in_reset() || crystal_ == nullptr) return 0;
    const uint64_t reference = crystal_->hz() / std::max(1u, bits(reg_(CS), 0, 6));
    if ((reg_(CS) & kBypass) != 0) return reference;
    if (!locked() || (reg_(PWR) & kPostDividersOff) != 0) return 0;
    const uint32_t by = std::max(1u, bits(reg_(PRIM), 16, 3)) * std::max(1u, bits(reg_(PRIM), 12, 3));
    return reference * reg_(FBDIV_INT) / by;
  }

 private:
  static constexpr uint32_t kLock = bit(31), kBypass = bit(8), kOff = bit(0), kPostDividersOff = bit(3), kVcoOff = bit(5);

  bool locked() const {
    return (reg_(PWR) & (kOff | kVcoOff)) == 0 && bits(reg_(FBDIV_INT), 0, 12) >= 16 && crystal_->hz() != 0;
  }
  void connect() override {
    of_ = &part<Clocks>("clocks");
    crystal_ = &part<ClockSource>("xosc");
  }
  void on_reset() override { of_->source_changed(); }
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  uint32_t value(uint32_t reg) const override { return reg == CS ? reg_(CS) | (locked() ? kLock : 0) : reg_(reg); }
  void on_write(uint32_t reg, uint32_t value) override {
    reg_(reg) = value;
    of_->source_changed();
  }

  Clocks* of_ = nullptr;
  ClockSource* crystal_ = nullptr;
};

}  // namespace

std::unique_ptr<Model> make_xosc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Xosc>(chip, spec); }
std::unique_ptr<Model> make_rosc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Rosc>(chip, spec); }
std::unique_ptr<Model> make_pll(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Pll>(chip, spec); }

}  // namespace costar::target::rp2040
