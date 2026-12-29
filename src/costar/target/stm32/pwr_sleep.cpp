#include "costar/target/stm32/pwr_sleep.hpp"

#include <stdexcept>

namespace costar::target::stm32 {

namespace {
constexpr uint8_t kLost = 0xA5;  // SRAM comes back with anything in it: not with zeros, which would hide mistakes
}

SleepingPwr::SleepingPwr(Chip& chip, const PeripheralSpec& spec, Registers registers)
    : Pwr(chip, spec, std::move(registers)),
      pin_names_(words(text_param(spec, "wakeup", ""))),
      sram_(memory_ranges(spec, "sram")),
      sram2_(memory_ranges(spec, "sram2")) {
  for (const std::string& text : pin_names_) pins_.push_back(text == "-" ? PinName{} : parse_pin(text, name() + ": wakeup"));
}

void SleepingPwr::connect() {
  rcc_ = part<RccBase>("rcc");
  flash_ = part<Flash>("flash");
  for (const PinName& pin : pins_) {
    Gpio* port = pin.port.empty() ? nullptr : part<Gpio>(pin.port);
    ports_.push_back(port);
    if (pin.port.empty()) continue;
    if (port == nullptr) throw std::invalid_argument(name() + ": wakeup names " + pin.port + ", which the board lacks");
    port->add_listener(pin.pin, *this);
  }
}

void SleepingPwr::on_reset() {
  // The end of shutdown is a power-on reset.
  if (power_on() || mode_ == Mode::Shutdown) was_in_standby_ = false;
  mode_ = Mode::Run;
}

// ── Going to sleep ────────────────────────────────────────────────────

void SleepingPwr::core_sleeps(bool deeply) {
  if (rcc_ == nullptr) return;
  if (!deeply) {
    // Awake in a mode without power: only by a debugger, or an event that reached the core before the reset did.
    if (!in(rcc_->modes(), mode_).has_power()) return wake_by_reset();
    mode_ = Mode::Run;
    return rcc_->resume();
  }
  const Mode mode = deep_sleep();
  const InMode& what = in(rcc_->modes(), mode);
  if (!what.exists()) return unsupported("a deep sleep in a mode that this family doesn't have (LPMS)");
  if (flash_ != nullptr && flash_->low_power().resets_at(mode)) return rcc_->reset_chip(Rcc::ResetCause::LowPower);
  mode_ = mode;
  rcc_->enter(mode);
  if (what.has_power()) flag_stop(); else switch_off(what);
}

void SleepingPwr::switch_off(const InMode& mode) {
  if (mode_ == Mode::Standby) was_in_standby_ = true;
  rcc_->power_off_parts();
  lose(sram_, mode.sram);
  lose(sram2_, mode.sram2);
  if (wakeup_flagged()) wake_by_reset();
}

void SleepingPwr::wake_by_reset() {
  rcc_->reset_chip(mode_ == Mode::Shutdown ? Rcc::ResetCause::Shutdown : Rcc::ResetCause::Standby);
}

void SleepingPwr::lose(const std::vector<MemoryRange>& memories, InMode::Memory what_happens) {
  if (what_happens == InMode::Memory::Kept || (what_happens == InMode::Memory::IfAsked && asks_for_memory())) return;
  for (const MemoryRange& memory : memories) {
    if (!fill(chip_, memory, kLost)) return unsupported("standby: sram names memory the board lacks");
  }
}

// ── Waking up ─────────────────────────────────────────────────────────

void SleepingPwr::pin_changed(const Gpio& port, unsigned pin, bool level) {
  for (unsigned n = 0; n < pins_.size(); ++n) {
    if (pins_[n].pin != pin || pins_[n].port != port.name()) continue;
    if (!pin_enabled(n) || level == pin_falling(n)) continue;
    flag_pin(n);
    if (woken_by(InMode::kPins)) wake_by_reset();
  }
}

void SleepingPwr::rtc_event(bool active) {
  if (active == rtc_active_) return;
  rtc_active_ = active;
  if (!active || !rtc_wakes()) return;
  flag_rtc();
  if (woken_by(InMode::kRtc)) wake_by_reset();
}

}  // namespace costar::target::stm32
