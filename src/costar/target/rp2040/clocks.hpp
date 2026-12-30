#pragma once

#include <array>
#include <cstdint>
#include <utility>
#include <vector>

#include "costar/target/rp2040/model.hpp"

namespace costar::target::rp2040 {

// The oscillators and PLLs, as sources of CLOCKS.
class ClockSource : public Model {
 public:
  using Model::Model;
  virtual uint64_t hz() const = 0;  // 0: stopped
  // The next reset of the chip leaves it running, unless it is the RUN pin's.
  void keep_through_reset() { kept_ = true; }

 protected:
  // For on_reset().
  bool was_kept() { return std::exchange(kept_, false) && !by_pin(); }
  bool is_retained(uint32_t) const override { return kept_; }

  bool kept_ = false;
};

// CLOCKS (datasheet 2.15): which source each clock of the chip runs from, and
// its divider.  The cores run at clk_sys.
//
// Changes take effect at once.  The frequency counter's answer is exact, and
// ready at once.  Unsupported: clocks from GPIO pins.  Clocks stopped by WAKE_EN
// or SLEEP_EN go on.
//
// Resus runs clk_sys from clk_ref once it stops, or is too slow for an edge in
// TIMEOUT periods of clk_ref, until firmware writes CLEAR.  It does so at once
// too: the cores don't stand still for the TIMEOUT.
//
// Board: `irqs` = the resus interrupt.
class Clocks final : public Model {
 public:
  Clocks(Chip& chip, const PeripheralSpec& spec);

  enum Clock : unsigned { kGpout0, kGpout1, kGpout2, kGpout3, kRef, kSys, kPeri, kUsb, kAdc, kRtc, kClocks };
  uint64_t hz(Clock clock) const { return hz_[clock]; }
  uint64_t sys_hz() const { return hz_[kSys]; }

  void attach(Model& model);
  const std::vector<Model*>& models() const { return models_; }
  // An oscillator or PLL changed.
  void source_changed() { refresh(); }
  // Tell every peripheral that some rate changed.
  void notify();

 private:
  void connect() override;
  void on_reset() override;
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void on_state(StateIo& io) override { io(hz_, resussed_); }

  uint64_t rate(Clock clock) const;
  uint64_t auxiliary(Clock clock) const;
  uint64_t counted() const;
  bool needs_resus() const;
  void update_irq();
  void refresh();

  ClockSource* rosc_ = nullptr;
  ClockSource* xosc_ = nullptr;
  ClockSource* pll_sys_ = nullptr;
  ClockSource* pll_usb_ = nullptr;
  std::vector<Model*> models_;
  std::array<uint64_t, kClocks> hz_{};
  bool resussed_ = false;
};

}  // namespace costar::target::rp2040
