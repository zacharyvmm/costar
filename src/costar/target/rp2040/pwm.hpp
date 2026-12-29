#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "costar/target/rp2040/dma.hpp"
#include "costar/target/rp2040/pins.hpp"

namespace costar::target::rp2040 {

// PWM (datasheet 4.5): eight slices of two outputs, A and B.
//
// Outside, it is the registers device `pwm`: registers 3c, 3c+1 and 3c+2 are
// channel c's, 2n for slice n's A and 2n+1 for its B, as costar's Zephyr PWM
// driver has them: period and pulse in nanoseconds, and 1 if it is inverted.
// 0, 0, 0 while the slice is off or no pin has it.  Register 1 of the GPIO
// device doesn't show the pulses; a pin's other readers see them.
//
// A period costs something only if somebody waits for its end or its edges: an
// interrupt, DMA, a new level that takes effect with it, a pin that has an
// interrupt or a jumper, or a PIO that reads pins.
//
// Board: `irqs` = the wrap interrupt.
class Pwm final : public Model, private PinListener, private PwmOutputs, private PulsedRequests {
 public:
  Pwm(Chip& chip, const PeripheralSpec& spec);

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }

 private:
  static constexpr unsigned kSlices = 8;
  // What the counter compares with; the registers' values take effect when it
  // wraps.
  struct Slice {
    uint32_t compare = 0, top = 0xFFFF;
    // How far it is since the last wrap that has been taken in, in 1/16 cycles of clk_sys: this
    // in cycle `from`.  Less than nothing if that wrap came later.
    int64_t progress = 0;
    uint64_t from = 0;
    bool runs = false;  // and goes on by 16 in each cycle
    bool gate = false;  // the level of its B pin

    int64_t cycles_until(uint64_t cycle) const { return runs ? static_cast<int64_t>(cycle - from) : 0; }
  };
  // How the slices were set until some time.
  struct Setting {
    Time until = 0;
    std::array<Slice, kSlices> slices{};
    std::array<uint32_t, kSlices> controls{}, dividers{};  // CSR and DIV
    TickClock clock;
    uint64_t first_cycle = 0;
  };
  // A slice at some time.
  struct Reached {
    uint32_t position = 0;  // in its period, in counts
    int64_t wraps = 0;      // that haven't been taken in
  };

  uint32_t levels(Time at) const override;
  uint32_t enabled(Time at) const override;
  void watched_pins_changed() override;
  void pins_changed(uint32_t changed) override;
  void take_in_wraps() override;
  void requests_wanted() override;

  void connect() override;
  void before_reset() override;
  void on_reset() override;
  void on_time() override;
  void clocks_changed() override;
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t on_read(uint32_t reg) override;
  uint32_t value(uint32_t reg) const override;
  void on_state(StateIo& io) override;

  uint32_t& slice_reg(unsigned n, uint32_t reg) { return reg_(n * 0x14 + reg); }
  uint32_t slice_reg(unsigned n, uint32_t reg) const { return reg_(n * 0x14 + reg); }
  uint32_t divider(unsigned n) const;
  uint32_t divide_mode(unsigned n) const;
  bool is_on(unsigned n) const;
  bool phase_correct(unsigned n) const;
  uint32_t period(unsigned n) const;    // in counts
  uint64_t cycle_now() const { return first_cycle_ + clock_.ticks(chip_.now()); }
  static void take_in(Slice& slice, int64_t wraps, int64_t whole);
  static Reached reached(const Slice& slice, uint32_t period, uint32_t divider, uint64_t cycle);
  Reached reached(unsigned n) const { return reached(slices_[n], period(n), divider(n), cycle_now()); }
  Time time_of(unsigned n, uint32_t count) const;  // of the enable that brings it there
  void remember();
  const Setting* setting_at(Time at) const;
  bool b_input(unsigned n) const;
  void catch_up(unsigned n);
  int64_t progress_now(unsigned n) const;
  void run_from(unsigned n, int64_t progress);
  void set_control(unsigned n, uint32_t value);
  void latch(unsigned n);
  Time next_event(unsigned n) const;
  void refresh();
  void show();
  void update_irq();

  IoBank* gpio_ = nullptr;
  Dma* dma_ = nullptr;
  TickClock clock_;           // clk_sys
  uint64_t first_cycle_ = 0;  // at clock_.start
  std::array<Slice, kSlices> slices_{};
  // For levels(): the latest first.  Changes come in different cycles, or are one.
  std::array<Setting, 4> settings_before_{};
  uint32_t wrapped_ = 0;  // INTR
  uint32_t watched_ = 0;  // outputs whose edges matter
  std::array<std::array<uint32_t, 3>, 2 * kSlices> shown_{};
};

}  // namespace costar::target::rp2040
