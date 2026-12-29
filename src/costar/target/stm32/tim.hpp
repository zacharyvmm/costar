#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/model.hpp"
#include "costar/target/stm32/trigger.hpp"

namespace costar::target::stm32 {

// The timers TIM1 to TIM22 (RM0090 ch. 17-20, RM0440 ch. 28-31): counting up, down and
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
// as edges are clean.  Channels 5 and 6 of the later timers set their flags, which is all
// they do: they have no pins, interrupts or DMA requests.  Unsupported: what else they are for
// (TRGO2, and combined PWM on channels 1 to 3), OCREF clear, and of the later timers the
// output modes above PWM 2 and the slave modes above reset + trigger.
//
// Board: `irqs` = the interrupt; of an advanced timer also: capture/compare apart from the
// rest (two), or break, update, trigger and commutation, capture/compare (four).
// Parameters:
//   channels   0, 1, 2 or 4
//   bits       16 or 32
//   advanced   dead time, break, repetition and complementary outputs
//   triggers   the timers behind ITR0 on: "tim1 tim8 tim3 tim4"; "-" for something else
//   layout     f4 (also the F0's and F1's), l0, f3, l4, wb, g0, g4, f746, f767 or h7
//   clock_inputs      the oscillators that TISEL or OR connects to TI1: "1:lsi 2:lse 4:msi 5:hse"
//                     (hse: divided as for the RTC)
//   clock_input_bit   where OR has that field (0)
class Timer final : public Model, public TriggerSource, public TriggerListener {
 public:
  Timer(Chip& chip, const PeripheralSpec& spec);

  std::vector<DeviceSpec> devices() const override;
  void input(std::string_view device, uint32_t reg, uint32_t value) override;

  bool listens(const TriggerSource& source, Trigger what, unsigned line) const override;
  void triggered(const TriggerSource& source, Trigger what, unsigned line, Edges edges) override;
  void listeners_change() override { sync(); }
  void before_reset_alone() override;
  void listeners_changed() override;

 private:
  // What advancing the counter can cause, as the flags in SR: an update, and a match of
  // channels 1 to 4 and 5 and 6.
  static constexpr uint32_t kAllEvents = 0x3'001F;

  struct Output {
    uint32_t period = 0, pulse = 0, flags = 0;
    bool operator==(const Output&) const = default;
  };

  uint64_t input_rate(const Rcc& rcc) const override;
  uint32_t on_read(uint32_t reg) override;
  uint32_t shown_count(uint32_t count) const;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t reg) const override;
  uint32_t steady_value(uint32_t reg) const override;
  void on_write(uint32_t reg, uint32_t value) override;
  void on_reset() override;
  void on_clock() override;
  void clocks_changed() override;
  void clocks_settled() override;
  void on_time() override;
  void connect() override;
  void on_state(StateIo& io) override;
  void write_register(uint32_t reg, uint32_t value);
  void write_control(uint32_t value);
  void write_events(uint32_t value);
  void write_slave_mode(uint32_t value);
  void select_inputs(uint32_t value);
  void continue_burst();

  // ── Counting ────────────────────────────────────────────────────────
  bool enabled() const;
  bool down() const;
  bool centre_aligned() const;
  uint32_t slave_mode() const;
  uint32_t selected_trigger() const;
  Timer* master(uint32_t selected) const;
  bool counts_clock() const;
  uint64_t counts_since_sync() const;
  void sync();
  void restart_clock();
  bool flags_matches() const;
  void step(uint64_t counts);
  void advance(uint64_t counts);
  uint64_t counts_to(uint32_t events) const;
  uint64_t counts_per_period() const;
  uint32_t noticed() const;
  void reschedule();

  // ── Events ──────────────────────────────────────────────────────────
  void end_of_count();
  void update_event(bool by_software);
  void compare(unsigned channel, bool unreached);
  void drive_reference(unsigned channel);
  void compare_event(unsigned channel);
  void raise(uint32_t flags);
  void update_interrupts();
  void request_dma(unsigned line);
  void enable_counter(bool on);
  void start_again();
  void trigger_input();
  void set_gate(bool open);
  void follow_trigger_levels();
  void set_trigger_level(unsigned trigger_output, bool level);
  uint32_t master_mode(unsigned trigger_output) const;
  void fire_outputs(uint32_t mode);
  void break_outputs();
  void commutate();
  void load_commutation();

  // ── Inputs ──────────────────────────────────────────────────────────
  void edge(unsigned input, bool level);
  void external_edge(bool level);
  void see_inputs();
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
  uint32_t mode_byte(unsigned channel) const;
  uint32_t register_mode(unsigned channel) const;
  bool compare_preloaded(unsigned channel) const;
  bool settled() const;
  bool drives_outputs() const;
  bool reference(unsigned channel) const;
  Output output(unsigned channel) const;
  void show_outputs();

  const unsigned channels_;
  const unsigned compares_;  // channels that compare: also 5 and 6, which have no pins
  const uint32_t max_;
  const bool advanced_;
  const std::string remap_;
  // What the families after the F4 add, and where they have it.
  const bool selects_inputs_, extended_, long_triggers_;
  const uint32_t ccmr3_;
  const std::array<uint32_t, 6> ccr_;  // the channels' compare registers
  const uint32_t dcr_, dmar_, selection_;  // selection_: the register that chooses inputs
  const unsigned selection_bit_;
  std::array<std::string, 8> clock_inputs_;
  std::vector<std::string> trigger_names_;
  std::array<Timer*, 14> triggers_{};
  std::array<DmaRequest, 7> dma_;  // update, channels 1 to 4, commutation, trigger

  // The counter was count_ when clock_ had made ticks_ ticks.  A count takes
  // prescaler_ + 1 of them.
  TickClock clock_;
  int64_t ticks_ = 0;
  uint32_t count_ = 0;
  // The values in use, where the registers hold those for the next update.
  uint32_t prescaler_ = 0;
  uint32_t reload_ = 0;
  std::array<uint32_t, 6> compare_{};
  uint32_t repetitions_ = 0;  // ends of count to pass before the next update

  uint32_t references_ = 0;   // OCxREF of the set, clear, toggle and frozen modes
  uint32_t followed_ = 0;     // OCxREF as the trigger output last had them
  // CCER and OCxM as of the last commutation event, if they wait for one.
  uint32_t commutated_enables_ = 0;
  std::array<uint32_t, 4> commutated_modes_{};
  std::array<bool, 2> trigger_levels_{};  // of TRGO and TRGO2
  unsigned nested_ = 0;       // calls of triggered(), one in another
  bool gate_ = false;         // gated mode: the trigger input's level
  uint32_t pins_ = 0;         // levels of the channels' pins
  uint32_t inputs_ = 0;       // levels of TI1 to TI4
  bool etr_pin_ = false, etr_ = false;  // the pin's level, and the one that it knows of
  bool break_ = false;
  std::array<uint32_t, 4> captures_{};  // edges since the last capture
  TickClock input_clock_;               // the oscillator that OR connects
  Time input_due_ = kNever;             // its next edge
  uint32_t position_ = 0;     // of the encoder outside
  std::array<Output, 4> shown_{};
  uint32_t burst_line_ = 0, burst_left_ = 0, burst_index_ = 0;
  bool syncing_ = false;
  bool starts_ = false;  // its clock does, and it is to look at its inputs then
};

}  // namespace costar::target::stm32
