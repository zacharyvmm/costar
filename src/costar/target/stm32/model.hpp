#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/tick_clock.hpp"

namespace costar::target::stm32 {

class Rcc;
class TriggerSource;

constexpr uint32_t bit(unsigned n) { return 1u << n; }
constexpr uint32_t bits(uint32_t value, unsigned low, unsigned count) {
  return value >> low & (count == 32 ? ~0u : (1u << count) - 1);
}

// A register as the reference manual lists it.
struct Register {
  uint32_t offset;
  std::string name;
  uint32_t reset = 0;
  // Bits that writing 1 clears.  A byte or halfword write must not write back
  // the ones it reads there.
  uint32_t write_1_clears = 0;
};
using Registers = std::vector<Register>;

// Which bit of RCC's enable registers switches a peripheral's bus clock on.
struct Gate {
  // Apb1High: the second register of an APB1 that needs two; Iop: the G0's
  // GPIO bus.
  enum class Bus { None, Ahb1, Ahb2, Ahb3, Ahb4, Apb1, Apb1High, Apb2, Apb3, Apb4, Iop };
  Bus bus = Bus::None;
  int bit = -1;  // -1: the clock is always on
};

// What a board says about a peripheral, with defaults and strict types.
int64_t int_param(const PeripheralSpec& spec, std::string_view key, int64_t fallback);
std::string text_param(const PeripheralSpec& spec, std::string_view key, std::string_view fallback);
bool flag_param(const PeripheralSpec& spec, std::string_view key, bool fallback);
std::vector<std::string> words(std::string_view text);

// Memory that a parameter names, as base:bytes: "0x20000000:0x18000 0x10000000:0x8000".
struct MemoryRange {
  uint32_t base, size;
};
std::vector<MemoryRange> memory_ranges(const PeripheralSpec& spec, const char* key);
// False if the board has no memory there.
bool fill(Chip& chip, const MemoryRange& memory, uint8_t with);

// "gpioa.5"
struct PinName {
  std::string port;
  unsigned pin;
};
PinName parse_pin(const std::string& text, const std::string& what);

// What the STM32 peripherals have in common: registers with names and reset
// values, a bus clock that RCC gates, interrupt lines that several of them
// may share, and reports of accesses a chip would silently ignore.
//
// An access with the clock off, or to an offset without a register, reads 0
// and writes nothing, as on the chip.  It is also a firmware bug, so it is
// traced as a `warning` (once per register until the peripheral is reset or
// its clock starts again).  What a model can't do goes to Chip::unsupported(),
// which stops the machine.
class Model : public Peripheral {
 public:
  uint32_t read(uint32_t offset, unsigned width) final;
  void write(uint32_t offset, uint32_t value, unsigned width) final;
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const final;
  std::optional<Steady> steady(uint32_t offset, unsigned width) const final;
  void reset() final;
  void set_clock(uint64_t hz) final;
  void state(StateIo& io) final;

  // ── For RCC ─────────────────────────────────────────────────────────
  const Gate& clock_gate() const { return clock_gate_; }
  const Gate& reset_gate() const { return reset_gate_; }
  const std::vector<unsigned>& irq_lines() const { return irqs_; }
  bool drives(unsigned line) const;
  // The level of the n-th of its interrupt lines, whoever shares it.
  bool irq_level(size_t n) const { return n < irqs_.size() && (irq_levels_ & bit(static_cast<unsigned>(n))) != 0; }
  // The rate of the clock it runs on when that is on.
  virtual uint64_t input_rate(const Rcc& rcc) const;
  // It asks for Rcc::kernel_rate(): RCC then has to know the part by its name.
  virtual bool has_own_clock() const { return false; }
  // A change of clocks has three steps, each for all parts before the next one, so that no part
  // acts on another that has its old clock yet: every part gets its bus's clock (take_clock) and
  // stops or goes on (follow_clocks); then it follows the new rates with what it counts
  // (on_clock, if its bus's clock changed, and clocks_changed for one with a clock besides
  // that); and last it does what the others see: serve DMA requests, trigger (clocks_settled).
  // True if that is another rate.
  bool take_clock(uint64_t hz);
  static void follow_clocks(std::span<Model* const> parts);
  // clock_hz() changed.
  virtual void on_clock() {}
  virtual void clocks_changed() {}
  virtual void clocks_settled() {}
  // The clock of this part alone may have stopped or started: see works().
  void follow_clock();
  // Software is about to reset this part and not the chip (RCC's reset registers): the parts that go
  // on see its outputs change.
  virtual void before_reset_alone() {}
  // RCC_BDCR.BDRST: only for the parts in the backup domain.
  virtual void backup_domain_reset() {}

  const Registers& registers() const { return table_; }

  // ── The clock that it works with ────────────────────────────────────
  // Whether that runs, which RCC decides by the enable bits and the chip's mode
  // (Rcc::kernel_rate(), counts_outside(), modes.hpp).  Without it a part does nothing, and
  // not only to a register access: whatever reaches it from outside or from another part (an
  // edge, a frame, a trigger, a DMA request) has to ask this first.  Triggers do so in
  // TriggerSource, and a time at which something would have been over in deadlines().
  bool works() const { return works_; }
  // Its triggers come from `source`, which has to know when it works.
  void triggered_by(TriggerSource& source) { trigger_sources_.push_back(&source); }

 protected:
  Model(Chip& chip, const PeripheralSpec& spec, Registers registers);

  // A whole register, by its offset.  `value` has the bits that a narrower
  // access did not write as they are now.
  virtual uint32_t on_read(uint32_t reg) { return value(reg); }
  virtual void on_write(uint32_t reg, uint32_t value) { reg_(reg) = value; }
  // What on_read() would return, without its side effects.
  virtual uint32_t value(uint32_t reg) const { return reg_(reg); }
  // Until when on_read() returns the same, for steady().
  virtual std::optional<Time> steady_until(uint32_t reg) const { return (void)reg, std::nullopt; }
  virtual uint32_t steady_value(uint32_t reg) const { return value(reg); }

  // Offsets that are not registers but a way into something else, such as a FIFO.
  virtual bool in_window(uint32_t offset) const { return (void)offset, false; }
  virtual uint32_t read_window(uint32_t offset, unsigned width) { return (void)offset, (void)width, 0; }
  virtual void write_window(uint32_t offset, uint32_t value, unsigned width) { (void)offset, (void)value, (void)width; }

  // The registers have their reset values.
  virtual void on_reset() {}
  // This register keeps its value through a reset other than power-on.
  virtual bool in_backup_domain(uint32_t reg) const { return (void)reg, false; }
  // Called once, before the first reset: find() works.
  virtual void connect() {}
  // What works() is to say: whether the bus's clock runs, except for a part that has another.
  virtual bool has_clock() const { return hz_ != 0; }
  // When what it does with that clock is over (kNever: nothing).  Without the clock they stand
  // still: they are kNever then, and later by the pause when it goes on.  After either,
  // deadlines_moved() has to schedule the next one again.  An access to a register, which only
  // needs the bus's clock, finds them as if the clock came back now: so firmware sees what is
  // going on, and what it cancels (kNever) doesn't come back.
  virtual std::vector<Time*> deadlines() { return {}; }
  virtual void deadlines_moved() {}
  virtual void on_state(StateIo& io) { (void)io; }

  uint32_t& reg_(uint32_t offset) { return values_[offset / 4]; }
  uint32_t reg_(uint32_t offset) const { return values_[offset / 4]; }
  bool has(uint32_t offset) const { return offset / 4 < index_.size() && index_[offset / 4] >= 0; }
  std::string register_name(uint32_t offset) const override {
    return has(offset) ? table_[index_[offset / 4]].name : std::string();
  }

  // The offset and width of the access being handled.
  uint32_t access_offset() const { return access_offset_; }
  unsigned access_width() const { return access_width_; }

  uint64_t clock_hz() const { return hz_; }
  // Drive the n-th of the board's `irqs`.
  void set_irq(size_t n, bool level);
  // Trace a `warning` once per `key` (until the next reset).
  void warn_once(uint32_t key, std::string text);
  void unsupported(const std::string& what) { chip_.unsupported(name() + ": " + what); }

  // Bus accesses by a part that is a master itself, of what the chip's bus matrix lets it
  // reach.  False on a bus error.  The board gives the main port's `out_of_reach`.  A part may
  // have a second port, which gets to nothing but `second_port`; without that key, it is
  // connected as the main one.
  enum class Port : uint8_t { Main, Second };
  bool bus_read(uint32_t address, std::span<uint8_t> to, Port port = Port::Main);
  bool bus_write(uint32_t address, std::span<const uint8_t> from, Port port = Port::Main);

  // The part `name`, if the board has one of this class.
  template <class T>
  T* part(std::string_view name) {
    return dynamic_cast<T*>(chip_.find(name));
  }

  bool power_on() const { return power_on_; }
  Rcc* rcc() const { return rcc_; }

 private:
  void hold_deadlines();
  void release_deadlines();
  // Around an access by firmware.  The first is false if there is nothing to do, nor to end.
  bool begin_access();
  void end_access();
  template <class Look>
  void as_accessed(Look look) const;

  bool accessible(uint32_t offset, const char* what);
  bool window_open(uint32_t offset);
  bool in_reach(uint32_t address, Port port);

  struct Range {
    uint32_t first;
    uint32_t last;
  };
  static std::vector<Range> parse_ranges(const PeripheralSpec& spec, std::string_view key);

  const uint32_t base_;
  const Registers table_;
  std::vector<int16_t> index_;  // by offset / 4: into table_, or -1
  const Gate clock_gate_;
  const Gate reset_gate_;
  const std::vector<unsigned> irqs_;
  const bool trace_registers_;
  const std::vector<Range> out_of_reach_;
  const std::vector<Range> second_port_;

  Rcc* rcc_ = nullptr;
  bool connected_ = false;

  std::vector<TriggerSource*> trigger_sources_;

  std::vector<uint32_t> values_;
  uint64_t hz_;
  bool works_;
  std::vector<Time> left_;  // of deadlines(), while they stand still
  bool accessed_ = false;   // now, without its clock: they are released
  uint32_t irq_levels_ = 0;
  bool power_on_ = true;
  std::vector<uint32_t> warned_;
  uint32_t access_offset_ = 0;
  unsigned access_width_ = 4;
};

// Every STM32 peripheral type (types.cpp).
void add_types(PeripheralTypes& types);

}  // namespace costar::target::stm32
