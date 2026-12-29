#pragma once

#include <array>
#include <cstdint>

#include "costar/target/rp2040/pins.hpp"

namespace costar::target::rp2040 {

// PIO0 and PIO1 (datasheet ch. 3): four state machines that execute their
// programs, each instruction in its own cycle of clk_sys.
//
// Nothing outside can notice most of those cycles.  So the block runs ahead on a
// copy of its state until something shows (a pin, an interrupt flag, a request
// line), and has itself called at that time.  If firmware or an input pin does
// something before, it goes on from its state at that moment instead.
//
// Pins pass a register on either side (3.5.6.1): they follow a state machine in the
// cycle after its instruction, and it sees a pin in the cycle after that changed, or
// two cycles later still unless INPUT_SYNC_BYPASS is set.  So it sees its own outputs
// after two or four cycles.
//
// Unsupported: OUT_STICKY.
//
// Board: `irqs` = PIOn_IRQ_0, PIOn_IRQ_1; `dreq` = its first request line (TX0
// to TX3, RX0 to RX3).  Parameter: index (0 or 1), which one it is.
class Pio final : public Model, private PinListener {
 public:
  Pio(Chip& chip, const PeripheralSpec& spec);

 private:
  static constexpr unsigned kMachines = 4, kWords = 8;
  // How many cycles after a pin has changed a machine sees it.
  static constexpr uint64_t kBypassed = 1, kSynchronised = 3;

  struct Fifo {
    std::array<uint32_t, kWords> words;
    uint32_t first, count;
    void push(uint32_t word) { words[(first + count++) % kWords] = word; }
    uint32_t pop() {
      const uint32_t word = words[first];
      first = (first + 1) % kWords;
      --count;
      return word;
    }
  };
  // One state machine.
  struct Machine {
    uint32_t pc, x, y, isr, osr;
    uint32_t isr_count, osr_count;  // bits shifted in, and out
    uint32_t latched;               // the instruction to execute in place of the program's, + a source; 0: none
    uint32_t waits;                 // why it stalls: a Wait
    uint32_t parked;                // it stalls until something changes
    uint64_t next;                  // the cycle of its next instruction
    uint32_t fraction;              // of that cycle, in 1/256
    uint64_t delayed;               // while it is off: its cycles until then
    uint64_t counted;               // within run(): what the last loop has counted, see uncount()
    Fifo tx, rx;
  };
  // Everything that a cycle can change.
  struct Block {
    uint64_t done;  // the last cycle that has been executed
    std::array<Machine, kMachines> machines;
    uint32_t flags;             // interrupt flags
    uint32_t levels, enabled;   // of the pins, as the machines have written them
    uint32_t pad_levels, pad_enabled;  // and as they are in cycle `done`
    uint32_t debug;             // FDEBUG
  };
  // What the outside can see of a Block without asking.
  struct Visible {
    uint32_t flags, levels, enabled, requests;
    bool operator==(const Visible&) const = default;
  };
  // A machine's registers, taken apart.
  struct Config {
    uint32_t divider;  // 1/256 cycles
    uint32_t wrap_bottom, wrap_top;
    uint32_t side_count, side_base;
    bool side_optional, side_directions;
    uint32_t jump_pin, status_select, status_level;
    bool inline_enable;
    uint32_t enable_bit;
    uint32_t in_base, out_base, out_count, set_base, set_count;
    bool in_right, out_right, autopush, autopull;
    uint32_t push_at, pull_at, tx_depth, rx_depth;
    bool on;
  };
  // An input change, for the synchroniser.
  struct Input {
    uint64_t cycle;
    uint32_t levels;
  };

  void connect() override;
  void on_reset() override;
  void on_time() override;
  void clocks_changed() override;
  void pins_changed(uint32_t changed) override;
  void take_in_pins() override;
  uint32_t on_read(uint32_t reg) override;
  uint32_t value(uint32_t reg) const override;
  void on_write(uint32_t reg, uint32_t value) override;
  void on_state(StateIo& io) override;
  static void block_state(StateIo& io, Block& block);

  void configure(unsigned n);
  void write_machine(unsigned n, uint32_t reg, uint32_t value);
  void write_control(uint32_t value);

  uint64_t cycle_now() const { return first_cycle_ + clock_.ticks(chip_.now()); }
  Visible visible(const Block& block) const;
  // Bring block_ to the present.
  void catch_up();
  // Show what has changed, and find out when something will next.
  void settle();
  void publish();
  void plan();
  void watch_pins();
  void program_changed();
  bool may_read_pins() const;
  // Whether the machine has something to execute.
  bool goes(unsigned n, const Machine& machine) const;

  // Execute up to and including cycle `until`.  With `ahead`, until something
  // visible changes, or for kLookahead instructions; false if nothing will ever
  // happen without the outside.
  bool run(Block& block, uint64_t until, bool ahead) const;
  bool run_cycles(Block& block, uint64_t until, bool ahead) const;
  void uncount(Block& block) const;
  static void go_to(Block& block, uint64_t cycle);
  // True: it jumped.
  bool step(Block& block, unsigned n, uint64_t cycle, uint64_t until, uint32_t flags_before) const;
  // False: it stalls.
  bool execute(Block& block, unsigned n, uint64_t cycle, uint32_t instruction, uint32_t flags_before, bool& jumped) const;
  bool out(Block& block, unsigned n, uint32_t instruction, bool& jumped) const;
  void side_set(Block& block, unsigned n, uint32_t instruction) const;
  uint32_t delay(unsigned n, uint32_t instruction) const;
  uint32_t inputs_at(uint64_t cycle) const;
  uint32_t pins_in(uint64_t cycle) const;
  bool inputs_are_settled(uint64_t cycle) const { return inputs_[0].cycle + kSynchronised <= cycle; }
  void refill(Machine& machine, const Config& config) const;
  void advance(Machine& machine, const Config& config, uint64_t ticks) const;
  uint64_t to_first_tick(Machine& machine, const Config& config, uint64_t cycle) const;
  // Its next instruction is the first of its own cycles after `cycle`.
  void unpark(Block& block, uint64_t cycle) const;
  void force(unsigned n, uint32_t instruction);

  const unsigned index_;
  IoBank* gpio_ = nullptr;

  std::array<uint32_t, 32> program_{};
  std::array<Config, kMachines> config_{};
  Block block_{}, future_{};
  bool has_future_ = false;     // future_ is what block_ will be, if nothing interferes
  std::array<Input, kSynchronised + 1> inputs_{};  // the latest first
  uint64_t taken_in_ = 0;       // the cycle of the last take_in_pins()
  uint32_t shown_requests_ = 0;
  TickClock clock_;
  uint64_t first_cycle_ = 0;    // at clock_.start
  bool settling_ = false;
  bool watches_ = false;        // every edge of a PWM is told
  bool program_may_read_ = false;  // pins
};

}  // namespace costar::target::rp2040
