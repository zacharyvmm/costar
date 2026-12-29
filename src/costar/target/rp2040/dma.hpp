#pragma once

#include <array>
#include <cstdint>

#include "costar/target/rp2040/model.hpp"

namespace costar::target::rp2040 {

// Asks for items by pulses, and saves the work of making them for nobody.
class PulsedRequests {
 public:
  // A channel is about to wait for these requests: those that have come aren't for it.
  virtual void take_in_wraps() = 0;
  // And now it does.
  virtual void requests_wanted() = 0;

 protected:
  ~PulsedRequests() = default;
};

// DMA (datasheet 2.5): twelve channels with chaining, rings, byte swapping, the
// sniffer and the pacing timers.
//
// It moves one item in each cycle of clk_sys, and a channel ends a cycle after its
// last one.  (Where nobody can tell, several cycles are done at once.)  Channels
// that can go at the same time take turns: in each round every one of high
// priority goes, and then one of the others.
//
// Board: `irqs` = DMA_IRQ_0, DMA_IRQ_1.
class Dma final : public Model {
 public:
  Dma(Chip& chip, const PeripheralSpec& spec);

  // A peripheral's request line, by its DREQ number: high for as long as the
  // peripheral has, or takes, another item.
  void set_request(unsigned line, bool level);
  // One item is asked for (a PWM slice wraps).
  void pulse_request(unsigned line);
  void attach(PulsedRequests& pwm) { pulsed_ = &pwm; }
  // Whether a running channel waits for this line.
  bool is_wanted(unsigned line) const;

 private:
  static constexpr unsigned kChannels = 12, kNone = kChannels;

  struct Channel {
    uint32_t read = 0, write = 0;
    uint32_t count = 0;   // items left
    uint32_t reload = 0;  // what TRANS_COUNT was set to
    uint32_t control = 0;
    uint32_t credit = 0;  // items asked for by pulses
    uint64_t ticks = 0;   // those of its pacing timer that moved an item, or came before it started
    bool busy = false;
  };
  // Whose turn it is, and what comes after that.
  struct Turn {
    unsigned channel = kNone;
    unsigned next_high = 0, last_low = 0;
  };

  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t reg) const override;
  void on_write(uint32_t reg, uint32_t value) override;
  void on_reset() override;
  void on_time() override;
  void work_ahead(const Ahead& ahead) override;
  bool works_ahead() const override { return true; }
  void clocks_changed() override;
  void on_state(StateIo& io) override;

  void write_channel(unsigned n, unsigned word, uint32_t value);
  void start(unsigned n);
  // A running channel is about to wait for this line, and now does: what was asked for before
  // isn't for it.
  void before_waiting(unsigned line);
  void begin_waiting(Channel& channel);
  void finish(unsigned n);
  void fail(unsigned n, uint32_t error, uint32_t address);
  bool running(unsigned n) const;
  // When channel n may move its next item; not before now.
  Time ready_at(unsigned n, Time now) const;
  Turn next_turn() const;
  void plan();
  Time item_waits_until(unsigned n) const;
  uint32_t plain_items(unsigned n, uint32_t most) const;
  // One item, or as many as plain_items() allows; false: a bus error.
  bool move(unsigned n, uint32_t items = 1);
  uint32_t move_more(unsigned n, Time until);
  uint32_t items_before(unsigned n, Time until) const;
  uint32_t asked_for(unsigned n) const;
  bool is_sniffed(unsigned n) const;
  void sniff(uint32_t data, unsigned bits);
  uint32_t sniffed() const;
  void update_irqs();
  Time bus_free() const { return bus_.at(items_); }
  uint64_t cycle_now() const { return first_cycle_ + clock_.ticks(chip_.now()); }
  uint64_t ticks_now(unsigned timer) const;
  Time time_of_tick(unsigned timer, uint64_t tick) const;

  PulsedRequests* pulsed_ = nullptr;
  std::array<Channel, kChannels> channels_{};
  uint64_t requests_ = 0;
  unsigned next_high_ = 0;     // where this round goes on: kChannels if all of high priority had their turn
  unsigned last_low_ = 0;      // the last other one that moved
  unsigned ending_ = kNone;    // moved its last item, and ends when the bus is free
  TickClock bus_;              // cycles since the bus was idle, or clk_sys changed
  uint64_t items_ = 0;         // that took one of them
  bool moving_ = false;        // within on_time(), which plans at its end
  // Counts X/Y in each cycle of clk_sys.  It ticks when that comes to one more.
  struct PacingTimer {
    uint64_t cycle = 0;  // at which it had
    uint64_t ticks = 0;
    uint32_t phase = 0;  // and this many Yths
  };
  std::array<PacingTimer, 4> timers_{};
  TickClock clock_;            // clk_sys
  uint64_t first_cycle_ = 0;   // at clock_.start
};

}  // namespace costar::target::rp2040
