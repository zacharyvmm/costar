#include "costar/target/rp2040/resets.hpp"

#include <algorithm>
#include <format>
#include <memory>

#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

// ── RESETS ────────────────────────────────────────────────────────────

namespace resets {
enum : uint32_t { RESET = 0x0, WDSEL = 0x4, RESET_DONE = 0x8 };
constexpr uint32_t kAll = 0x1FF'FFFF;
}  // namespace resets

Resets::Resets(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec,
            {{resets::RESET, "RESET", resets::kAll, resets::kAll}, {resets::WDSEL, "WDSEL", 0, resets::kAll},
             {resets::RESET_DONE, "RESET_DONE", 0, 0}}) {}

uint32_t Resets::value(uint32_t reg) const {
  return reg == resets::RESET_DONE ? ~reg_(resets::RESET) & resets::kAll : reg_(reg);
}

void Resets::on_write(uint32_t reg, uint32_t value) {
  reg_(reg) = value;
  if (reg != resets::RESET) return;
  for (Model* const model : clocks().models()) {
    if (model->reset_bit() >= 0) model->hold_in_reset((value & bit(model->reset_bit())) != 0);
  }
}

void Resets::watchdog_fired() {
  const uint32_t chosen = reg_(resets::WDSEL);
  for (Model* const model : clocks().models()) {
    if (model->reset_bit() < 0 || (chosen & bit(model->reset_bit())) == 0) continue;
    model->hold_in_reset(true);
    model->hold_in_reset((reg_(resets::RESET) & bit(model->reset_bit())) != 0);
  }
}

// ── PSM ───────────────────────────────────────────────────────────────

namespace psm {
enum : uint32_t { FRCE_ON = 0x0, FRCE_OFF = 0x4, WDSEL = 0x8, DONE = 0xC };
constexpr uint32_t kAll = 0x1FFFF;
constexpr uint32_t kRosc = bit(0), kXosc = bit(1), kClocks = bit(2);
constexpr unsigned kSio = 14, kProc0 = 15, kProc1 = 16, kStages = 17;
}  // namespace psm

Psm::Psm(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec,
            {{psm::FRCE_ON, "FRCE_ON", 0, psm::kAll}, {psm::FRCE_OFF, "FRCE_OFF", 0, psm::kAll},
             {psm::WDSEL, "WDSEL", 0, psm::kAll}, {psm::DONE, "DONE", 0, 0}}) {}

void Psm::connect() {
  rosc_ = &part<ClockSource>("rosc");
  xosc_ = &part<ClockSource>("xosc");
  sio_ = &part<Model>("sio");
}

uint32_t Psm::in_reset() const {
  const uint32_t on = reg_(psm::FRCE_ON), off = reg_(psm::FRCE_OFF);
  uint32_t stages = off;
  for (unsigned n = 1; n < psm::kStages; ++n) {
    if ((stages & bit(n - 1)) != 0 && (on & bit(n)) == 0) stages |= bit(n);
  }
  return stages;
}

bool Psm::watchdog_fired() {
  const uint32_t chosen = reg_(psm::WDSEL);
  if ((chosen & (psm::kRosc | psm::kXosc | psm::kClocks)) != 0) {  // everything else follows these
    if ((chosen & psm::kRosc) == 0) rosc_->keep_through_reset();
    if ((chosen & (psm::kRosc | psm::kXosc)) == 0) xosc_->keep_through_reset();
    chip_.request_reset();
    return true;
  }
  if ((chosen & ~(bit(psm::kProc0) | bit(psm::kProc1))) != 0) {
    unsupported(std::format("a watchdog that resets a part of the chip other than its cores (WDSEL is 0x{:x})", chosen));
    return true;
  }
  for (const unsigned core : {0u, 1u}) {
    const uint32_t mask = bit(psm::kProc0 + core);
    if ((chosen & mask) == 0 || core >= chip_.core_count()) continue;
    chip_.hold_in_reset(core, true);
    if ((in_reset() & mask) == 0) chip_.hold_in_reset(core, false);
  }
  return false;
}

uint32_t Psm::value(uint32_t reg) const { return reg == psm::DONE ? ~in_reset() & psm::kAll : reg_(reg); }

void Psm::on_write(uint32_t reg, uint32_t value) {
  if (reg == psm::FRCE_OFF && (value & (bit(psm::kSio) - 1)) != 0) {
    return unsupported(std::format("FRCE_OFF can only turn SIO and the cores off, and firmware wrote 0x{:x}", value));
  }
  const uint32_t before = in_reset();
  reg_(reg) = value;
  const uint32_t after = in_reset(), changed = before ^ after;
  if ((changed & bit(psm::kSio)) != 0) sio_->hold_in_reset((after & bit(psm::kSio)) != 0);
  for (const unsigned core : {0u, 1u}) {
    const uint32_t mask = bit(psm::kProc0 + core);
    if ((changed & mask) != 0 && core < chip_.core_count()) chip_.hold_in_reset(core, (after & mask) != 0);
  }
}

// ── WATCHDOG ──────────────────────────────────────────────────────────

namespace watchdog {
enum : uint32_t { CTRL = 0x00, LOAD = 0x04, REASON = 0x08, SCRATCH = 0x0C, TICK = 0x2C };
constexpr uint32_t kEnable = bit(30), kTrigger = bit(31), kLongest = 0xFF'FFFF, kTickEnable = bit(9),
    kTickRunning = bit(10);
constexpr uint32_t kTimer = bit(0), kForce = bit(1);

Registers table() {
  Registers all = {{CTRL, "CTRL", 0x0700'0000, 0xC700'0000}, {LOAD, "LOAD", 0, kLongest}, {REASON, "REASON", 0, 0}};
  add_registers(all, 8, 4, {{SCRATCH, "SCRATCH"}});
  all.push_back({TICK, "TICK", 0x200, 0x3FF});
  return all;
}
}  // namespace watchdog

Watchdog::Watchdog(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, watchdog::table()) {}

void Watchdog::connect() {
  resets_ = &part<Resets>("resets");
  psm_ = &part<Psm>("psm");
}

bool Watchdog::is_retained(uint32_t reg) const { return reg >= watchdog::REASON && reg < watchdog::TICK; }

uint64_t Watchdog::tick_hz() const {
  const uint32_t tick = reg_(watchdog::TICK), cycles = bits(tick, 0, 9);
  return (tick & watchdog::kTickEnable) == 0 || cycles == 0 ? 0 : clocks().hz(Clocks::kRef) / cycles;
}

void Watchdog::on_reset() {
  count_ = 0;
  counting_ = {};
}

uint32_t Watchdog::remaining() const {
  return count_ - static_cast<uint32_t>(std::min<uint64_t>(count_, counting_.ticks(chip_.now())));
}

void Watchdog::rebase() {
  count_ = remaining();
  const bool on = (reg_(watchdog::CTRL) & watchdog::kEnable) != 0;
  counting_ = {.start = chip_.now(), .hz = on ? 2 * tick_hz() : 0};
  chip_.schedule(*this, counting_.at(count_));
}

void Watchdog::clocks_changed() {
  if (counting_.hz != 0 || (reg_(watchdog::CTRL) & watchdog::kEnable) != 0) rebase();
}

void Watchdog::on_time() { fire(watchdog::kTimer); }

void Watchdog::fire(uint32_t reason) {
  reg_(watchdog::REASON) = reason;
  chip_.trace("watchdog", reason, name() + (reason == watchdog::kForce ? ": triggered by firmware" : ": not fed in time"));
  if (!psm_->watchdog_fired()) resets_->watchdog_fired();
}

uint32_t Watchdog::value(uint32_t reg) const {
  if (reg == watchdog::CTRL) return reg_(reg) | remaining();
  if (reg == watchdog::LOAD) return 0;
  if (reg == watchdog::TICK && tick_hz() != 0) return reg_(reg) | watchdog::kTickRunning;
  return reg_(reg);
}

std::optional<Time> Watchdog::steady_until(uint32_t reg) const {
  return reg == watchdog::CTRL ? std::nullopt : std::optional(kNever);
}

void Watchdog::on_write(uint32_t reg, uint32_t value) {
  switch (reg) {
    case watchdog::CTRL: {
      const bool triggered = (value & watchdog::kTrigger) != 0;
      reg_(reg) = value & ~(watchdog::kTrigger | watchdog::kLongest);
      rebase();
      if (triggered) fire(watchdog::kForce);
      return;
    }
    case watchdog::LOAD:
      count_ = value;
      counting_.start = chip_.now();
      return rebase();
    case watchdog::TICK:
      reg_(reg) = value & 0x3FF;
      return clocks().notify();
    default: reg_(reg) = value;
  }
}

// ── VREG_AND_CHIP_RESET ───────────────────────────────────────────────

namespace {

// The voltage regulator is always in regulation, and there are no brown-outs.
class Vreg final : public Model {
 public:
  enum : uint32_t { VREG = 0x0, BOD = 0x4, CHIP_RESET = 0x8 };
  Vreg(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, {{VREG, "VREG", 0xB1, 0xF3}, {BOD, "BOD", 0x91, 0xF1},
                           {CHIP_RESET, "CHIP_RESET", kPowerOn, 0, bit(24)}}) {}

 private:
  static constexpr uint32_t kPowerOn = bit(8), kRunPin = bit(16), kRestartFlag = bit(24), kInRegulation = bit(12);
  void on_reset() override {
    if (by_pin()) reg_(CHIP_RESET) = kRunPin;
  }
  uint32_t value(uint32_t reg) const override { return reg == VREG ? reg_(VREG) | kInRegulation : reg_(reg); }
  void on_write(uint32_t reg, uint32_t value) override {
    reg_(reg) = reg == CHIP_RESET ? reg_(CHIP_RESET) & ~(value & kRestartFlag) : value;
  }
  bool is_retained(uint32_t reg) const override { return reg == CHIP_RESET; }
};

}  // namespace

std::unique_ptr<Model> make_vreg(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Vreg>(chip, spec); }

}  // namespace costar::target::rp2040
