// SysTick: a counter that is only computed when somebody looks.
//
// `tick_value` was the count at tick `tick_anchor`.  From there it goes down
// by one a tick; the tick after 0 loads the reload value, so the period is
// that value + 1, and 0 is reached (COUNTFLAG, the exception) at its last tick.
// The tick at cycle c is c / divider: exactly c instructions ran before it.

#include <algorithm>

#include "costar/target/arm/cortex_m.hpp"

namespace costar::target::arm {

namespace {

constexpr uint32_t kEnable = 1, kInterrupt = 2, kCoreClock = 4;

}  // namespace

uint64_t CortexM::tick_divider(const Bank& bank) const {
  return (bank.tick_control & kCoreClock) != 0 ? 1 : config_.systick_ref_divider;
}

uint64_t CortexM::tick_now(const Bank& bank) const { return cycles() / tick_divider(bank); }

// The first tick after now at which the count gets to 0.
uint64_t CortexM::next_zero(const Bank& bank) const {
  if ((bank.tick_control & kEnable) == 0) return UINT64_MAX;
  const uint64_t now = tick_now(bank);
  const uint64_t first = bank.tick_anchor + bank.tick_value;
  if (first > now) return first;
  if (bank.tick_reload == 0) return UINT64_MAX;  // stays at 0
  const uint64_t period = uint64_t{bank.tick_reload} + 1;
  return first + ((now - first) / period + 1) * period;
}

// Make `tick_value` the count now.  True: it got to 0 since last time.
bool CortexM::sync_tick(bool secure) { return sync_tick(bank_[secure]); }

bool CortexM::sync_tick(Bank& bank) const {
  if (ticks_stopped_) return false;
  const uint64_t now = tick_now(bank);
  const uint64_t elapsed = now - bank.tick_anchor;
  bank.tick_anchor = now;
  if ((bank.tick_control & kEnable) == 0 || elapsed == 0) return false;
  if (elapsed < bank.tick_value) {
    bank.tick_value -= static_cast<uint32_t>(elapsed);
    return false;
  }
  const bool reached_zero = bank.tick_value != 0;
  const uint64_t since_zero = elapsed - bank.tick_value;
  const uint64_t period = uint64_t{bank.tick_reload} + 1;
  const auto phase = static_cast<uint32_t>(since_zero % period);
  bank.tick_value = phase == 0 ? 0 : bank.tick_reload + 1 - phase;
  const bool wrapped = bank.tick_reload != 0 && since_zero >= period;
  if (!reached_zero && !wrapped) return false;
  bank.tick_counted = 1;
  return true;
}

void CortexM::write_tick_control(bool secure, uint32_t value) {
  sync_tick(secure);
  Bank& bank = bank_[secure];
  bank.tick_control = value & 7;
  if (config_.systick_ref_divider == 0) bank.tick_control |= kCoreClock;
  bank.tick_anchor = tick_now(bank);
  ticks_changed();
}

// The next cycle at which an exception becomes pending.  While one is, or if
// none is wanted, nothing needs doing at any time.
void CortexM::ticks_changed() {
  tick_due_ = UINT64_MAX;
  if (ticks_stopped_) return;
  for (unsigned secure = 0; secure <= isa_.security; ++secure) {
    const Bank& bank = bank_[secure];
    const bool pending = (bank.pending >> kSysTick & 1) != 0;
    if ((bank.tick_control & kInterrupt) == 0 || pending) continue;
    const uint64_t tick = next_zero(bank);
    if (tick != UINT64_MAX) tick_due_ = std::min(tick_due_, tick * tick_divider(bank));
  }
  if (tick_due_ < slice_end_) cut();
}

void CortexM::stop_timers(bool stopped) {
  if (stopped) run_ticks();
  for (unsigned secure = 0; secure <= isa_.security; ++secure) {
    if (stopped) sync_tick(secure != 0); else bank_[secure].tick_anchor = tick_now(bank_[secure]);
  }
  ticks_stopped_ = stopped;
  ticks_changed();
}

void CortexM::run_ticks() {
  for (unsigned secure = 0; secure <= isa_.security; ++secure) {
    const bool interrupts = (bank_[secure].tick_control & kInterrupt) != 0;
    if (interrupts && sync_tick(secure != 0)) set_pending(kSysTick, secure != 0, true);
  }
  ticks_changed();
}

}  // namespace costar::target::arm
