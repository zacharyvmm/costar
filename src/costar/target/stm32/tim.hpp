#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/model.hpp"
#include "costar/target/stm32/trigger.hpp"

namespace costar::target::stm32 {

// The timers TIM1 to TIM14 (RM0090 ch. 17-20): counting up, down and
// centre-aligned, one-pulse, compare and PWM, input capture, encoder and other
// slave modes, triggers between timers, repetition counter and break.
//
// The counter is worked out from the time that has passed, so a running timer
// costs nothing until something is due that firmware or another part notices.
//
// Outside, a timer is the registers device `timN`:
//
//   registers 3c, 3c+1, 3c+2  output channel c (0-3), as costar's Zephyr PWM
//             driver has them: period and pulse in nanoseconds, and 1 if it is
//             active low.  0, 0, 0 while the channel is off.
//   registers 16-19  the level of input TI1 to TI4 (0 or 1), set from outside
//   register 20      the level of ETR
//   register 21      the level of the break input
//   register 22      an encoder's position in counts: setting it turns the
//             encoder there in one step, without edges on TI1 and TI2
//
// Input filters and prescalers other than the capture prescaler have no effect,
// as edges are clean.  Unsupported: the hall sensor interface, OCREF clear and
// preloaded commutation.
//
// Board: `irqs` = the interrupt, or break, update, trigger and commutation,
// capture/compare of an advanced timer.  Parameters:
//   channels   0, 1, 2 or 4
//   bits       16 or 32
//   advanced   dead time, break, repetition and complementary outputs
//   triggers   the timers behind ITR0 to ITR3: "tim1 tim8 tim3 tim4"
class Timer final : public Model, public TriggerSource, public TriggerListener {
 public:
  Timer(Chip& chip, const PeripheralSpec& spec);

  std::vector<DeviceSpec> devices() const override;
  void input(std::string_view device, uint32_t reg, uint32_t value) override;

  bool listens(const TriggerSource& source, Trigger what, unsigned line) const override;
  void triggered(const TriggerSource& source, Trigger what, unsigned line) override;
  void listeners_change() override { sync(); }
  void listeners_changed() override;

 private:
  // What advancing the counter can cause: bit 0 for an update, bit c + 1 for
  // a match of channel c.
  static constexpr uint32_t kAllEvents = 0x1F;

  struct Output {
    uint32_t period = 0, pulse = 0, flags = 0;
    bool operator==(const Output&) const = default;
  };

  uint64_t input_rate(const Rcc& rcc) const override;
  uint32_t on_read(uint32_t reg) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t reg) const override;
  uint32_t steady_value(uint32_t reg) const override;
  void on_write(uint32_t reg, uint32_t value) override;
  void on_reset() override;
  void on_clock() override;
  void clocks_changed() override;
  void on_time() override;
  void connect() override;
  void on_state(StateIo& io) override;
  void write_register(uint32_t reg, uint32_t value);
  void write_control(uint32_t value);
  void write_events(uint32_t value);
  void write_slave_mode(uint32_t value);
  void continue_burst();

  // ── Counting ────────────────────────────────────────────────────────
  bool enabled() const;
  bool down() const;
  bool centre_aligned() const;
  uint32_t slave_mode() const;
  bool counts_clock() const;
  uint64_t counts_since_sync() const;
  void sync();
  void restart_clock();
  void step(uint64_t counts);
  void advance(uint64_t counts);
  uint64_t counts_to(uint32_t events) const;
  uint64_t counts_per_period() const;
  uint32_t noticed() const;
  void reschedule();

  // ── Events ──────────────────────────────────────────────────────────
  void end_of_count();
  void update_event(bool by_software);
  void match(unsigned channel);
  void raise(uint32_t flags);
  void update_interrupts();
  void request_dma(unsigned line);
  void enable_counter(bool on);
  void start_again();
  void trigger_input();
  void set_gate(bool open);
  void follow_references();
  void break_outputs();
  void commutate();
  void load_commutation();

  // ── Inputs ──────────────────────────────────────────────────────────
  void edge(unsigned input, bool level);
  void capture(unsigned channel);
  bool wants_edge(unsigned channel, bool level) const;
  void encoder_edge(unsigned input, bool level);
  bool active_level(unsigned input) const;
  bool ti1() const;
  uint64_t input_clock_hz() const;
  void connect_input_clock();
  Time next_input_edge();
  unsigned clocked_input() const;

  // ── Channels ────────────────────────────────────────────────────────
  uint32_t capture_source(unsigned channel) const;
  bool commutation_preloaded() const;
  uint32_t output_enables(unsigned channel) const;
  uint32_t output_mode(unsigned channel) const;
  uint32_t register_mode(unsigned channel) const;
  bool compare_preloaded(unsigned channel) const;
  bool settled() const;
  bool drives_outputs() const;
  bool reference(unsigned channel) const;
  Output output(unsigned channel) const;
  void show_outputs();

  const unsigned channels_;
  const uint32_t max_;
  const bool advanced_;
  const std::string remap_;
  std::vector<std::string> trigger_names_;
  std::array<Timer*, 4> triggers_{};
  std::array<DmaRequest, 7> dma_;  // update, channels 1 to 4, commutation, trigger

  // The counter was count_ when clock_ had made ticks_ ticks.  A count takes
  // prescaler_ + 1 of them.
  TickClock clock_;
  int64_t ticks_ = 0;
  uint32_t count_ = 0;
  // The values in use, where the registers hold those for the next update.
  uint32_t prescaler_ = 0;
  uint32_t reload_ = 0;
  std::array<uint32_t, 4> compare_{};
  uint32_t repetitions_ = 0;  // ends of count to pass before the next update

  uint32_t references_ = 0;   // OCxREF of the set, clear, toggle and frozen modes
  uint32_t followed_ = 0;     // OCxREF as the trigger output last had them
  // CCER and OCxM as of the last commutation event, if they wait for one.
  uint32_t commutated_enables_ = 0;
  std::array<uint32_t, 4> commutated_modes_{};
  bool trigger_level_ = false;  // of TRGO
  bool gate_ = false;         // gated mode: the trigger input's level
  uint32_t pins_ = 0;         // levels of the channels' pins
  uint32_t inputs_ = 0;       // levels of TI1 to TI4
  bool etr_ = false, break_ = false;
  std::array<uint32_t, 4> captures_{};  // edges since the last capture
  TickClock input_clock_;               // the oscillator that OR connects
  Time input_due_ = kNever;             // its next edge
  uint32_t position_ = 0;     // of the encoder outside
  std::array<Output, 4> shown_{};
  uint32_t burst_line_ = 0, burst_left_ = 0, burst_index_ = 0;
  bool syncing_ = false;
};

}  // namespace costar::target::stm32
