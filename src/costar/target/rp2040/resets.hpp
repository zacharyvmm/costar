#pragma once

#include <cstdint>

#include "costar/target/rp2040/clocks.hpp"

namespace costar::target::rp2040 {

// RESETS (datasheet 2.14): one bit holds each peripheral in reset.  A released
// one is ready at once.
class Resets final : public Model {
 public:
  Resets(Chip& chip, const PeripheralSpec& spec);

  // The watchdog fired: reset what WDSEL names.
  void watchdog_fired();

 private:
  void on_reset() override {}
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
};

// PSM (datasheet 2.13), the power-on state machine: a chain of stages that ends
// with SIO, PROC0 and PROC1.  One is in reset while FRCE_OFF names it, or while
// the one before it is in reset and FRCE_ON doesn't name it.  Firmware can only
// turn those three off here: what else FRCE_OFF names isn't supported.
class Psm final : public Model {
 public:
  Psm(Chip& chip, const PeripheralSpec& spec);

  // The watchdog fired: reset what WDSEL names, and what follows it in the
  // sequence.  True if that is the whole chip.
  bool watchdog_fired();

 private:
  void connect() override;
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  // The stages that are in reset now, as FRCE_ON and FRCE_OFF have them.
  uint32_t in_reset() const;

  ClockSource* rosc_ = nullptr;
  ClockSource* xosc_ = nullptr;
  Model* sio_ = nullptr;
};

// WATCHDOG (datasheet 4.7), with the tick that it, TIMER and nothing else
// counts.  It counts down twice for each tick, as the chip does (erratum
// RP2040-E1).  When it fires, what PSM.WDSEL names is reset: the chip, with or
// without its oscillators, or cores.  A choice between those isn't supported.
// Without the whole chip, what RESETS.WDSEL names is reset too.  The debug pauses
// do nothing.
class Watchdog final : public Model {
 public:
  Watchdog(Chip& chip, const PeripheralSpec& spec);

  uint64_t tick_hz() const;

 private:
  void connect() override;
  void on_reset() override;
  void clocks_changed() override;
  void on_time() override;
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t reg) const override;
  bool is_retained(uint32_t reg) const override;
  void on_state(StateIo& io) override { io(count_, counting_.start, counting_.hz); }

  uint32_t remaining() const;
  void fire(uint32_t reason);
  void rebase();

  Resets* resets_ = nullptr;
  Psm* psm_ = nullptr;
  uint32_t count_ = 0;  // at counting_.start
  TickClock counting_;
};

}  // namespace costar::target::rp2040
