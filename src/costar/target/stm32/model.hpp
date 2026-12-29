#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/tick_clock.hpp"

namespace costar::target::stm32 {

class Dma;
class Rcc;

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
  enum class Bus { None, Ahb1, Ahb2, Ahb3, Apb1, Apb2 };
  Bus bus = Bus::None;
  int bit = -1;  // -1: the clock is always on
};

// What a board says about a peripheral, with defaults and strict types.
int64_t int_param(const PeripheralSpec& spec, std::string_view key, int64_t fallback);
std::string text_param(const PeripheralSpec& spec, std::string_view key, std::string_view fallback);
bool flag_param(const PeripheralSpec& spec, std::string_view key, bool fallback);
std::vector<std::string> words(std::string_view text);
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
  void reset() final;
  void set_clock(uint64_t hz) final;
  void state(StateIo& io) final;

  // ── For RCC ─────────────────────────────────────────────────────────
  const Gate& clock_gate() const { return clock_gate_; }
  const Gate& reset_gate() const { return reset_gate_; }
  const std::vector<unsigned>& irq_lines() const { return irqs_; }
  bool drives(unsigned line) const;
  // The rate of the clock it runs on when that is on.
  virtual uint64_t input_rate(const Rcc& rcc) const;
  // Some clock of the chip changed: for models with a clock besides the bus's.
  virtual void clocks_changed() {}
  // RCC_BDCR.BDRST: only for the parts in the backup domain.
  virtual void backup_domain_reset() {}

  const Registers& registers() const { return table_; }

 protected:
  Model(Chip& chip, const PeripheralSpec& spec, Registers registers);

  // A whole register, by its offset.  `value` has the bits that a narrower
  // access did not write as they are now.
  virtual uint32_t on_read(uint32_t reg) { return value(reg); }
  virtual void on_write(uint32_t reg, uint32_t value) { reg_(reg) = value; }
  // What on_read() would return, without its side effects.
  virtual uint32_t value(uint32_t reg) const { return reg_(reg); }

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
  // clock_hz() changed.
  virtual void on_clock() {}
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

  // The part `name`, if the board has one of this class.
  template <class T>
  T* part(std::string_view name) {
    return dynamic_cast<T*>(chip_.find(name));
  }

  bool power_on() const { return power_on_; }
  Rcc* rcc() const { return rcc_; }

 private:
  bool accessible(uint32_t offset, const char* what);
  bool window_open(uint32_t offset);

  const uint32_t base_;
  const Registers table_;
  std::vector<int16_t> index_;  // by offset / 4: into table_, or -1
  const Gate clock_gate_;
  const Gate reset_gate_;
  const std::vector<unsigned> irqs_;
  const bool trace_registers_;

  Rcc* rcc_ = nullptr;
  bool connected_ = false;

  std::vector<uint32_t> values_;
  uint64_t hz_;
  uint32_t irq_levels_ = 0;
  bool power_on_ = true;
  std::vector<uint32_t> warned_;
  uint32_t access_offset_ = 0;
  unsigned access_width_ = 4;
};

// Every STM32 peripheral type (types.cpp).
void add_types(PeripheralTypes& types);

}  // namespace costar::target::stm32
