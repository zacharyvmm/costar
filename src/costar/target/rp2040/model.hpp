#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/params.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/tick_clock.hpp"

namespace costar::target::rp2040 {

class Clocks;
class Dma;

constexpr uint32_t bit(unsigned n) { return 1u << n; }
constexpr uint32_t bits(uint32_t value, unsigned low, unsigned count) {
  return value >> low & (count == 32 ? ~0u : (1u << count) - 1);
}

// A register as the datasheet lists it.
struct Register {
  uint32_t offset;
  std::string name;
  uint32_t reset = 0;
  uint32_t writable = ~0u;        // the rest keeps its value
  uint32_t write_1_clears = 0;
};
using Registers = std::vector<Register>;
// `count` of them, `stride` bytes apart, named NAME0, NAME1, ..., or with the
// number in place of a '#'.
void add_registers(Registers& all, unsigned count, uint32_t stride, const Registers& each);

// What the RP2040's peripherals have in common (datasheet 2.1.2 to 2.1.4):
// every register can also be written through three aliases that flip, set and
// clear bits, a narrow write is repeated over the whole word, and RESETS holds
// a peripheral in reset until firmware lets it go.
//
// An access in reset, or to an offset without a register, reads 0 and writes
// nothing, as on the chip.  It is also a firmware bug, so it is traced as a
// `warning`, once per register until the peripheral is reset.  What a model
// can't do goes to Chip::unsupported(), which stops the machine.
class Model : public Peripheral {
 public:
  uint32_t read(uint32_t offset, unsigned width) final;
  void write(uint32_t offset, uint32_t value, unsigned width) final;
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const final;
  std::optional<Steady> steady(uint32_t offset, unsigned width) const final;
  void reset() final;
  void before_chip_reset() override { if (!power_on_) before_reset(); }
  void reset_pin_low() override { by_pin_ = true; }
  void state(StateIo& io) final;
  // Through an alias it is the same register.
  std::string register_name(uint32_t offset) const override;

  // ── For RESETS and CLOCKS ───────────────────────────────────────────
  // This peripheral's bit in RESETS; -1: only a reset of the chip resets it.
  int reset_bit() const { return reset_bit_; }
  void hold_in_reset(bool on);
  // Some clock of the chip changed.
  virtual void clocks_changed() {}

 protected:
  // Reads the parameters that every type has.  One with its own reads them with
  // param(), in its constructor; types.cpp checks that there are no others.
  Model(Chip& chip, const PeripheralSpec& spec, Registers registers);

  // A whole register, by its offset.  In `value`, bits that aren't writable or
  // that a set or clear doesn't concern are as they are now; those that writing
  // 1 clears are 1 only where it was written.
  virtual uint32_t on_read(uint32_t reg) { return value(reg); }
  virtual void on_write(uint32_t reg, uint32_t value) { reg_(reg) = value; }
  // The bus turns a write through an alias into a read and a write, and the read
  // has its effects (datasheet 2.1.2): I2C, UART, SPI and SSI.
  virtual bool aliases_read() const { return false; }
  // What on_read() would return, without its side effects.
  virtual uint32_t value(uint32_t reg) const { return reg_(reg); }
  // Until when on_read() returns the same, for steady().
  virtual std::optional<Time> steady_until(uint32_t reg) const { return (void)reg, std::nullopt; }
  // The chip or RESETS is about to reset it, or RESETS to let it go: its registers
  // are still what they were.
  virtual void before_reset() {}
  // The registers have their reset values.
  virtual void on_reset() {}
  // Keeps its value through a reset other than power-on and the RUN pin.
  virtual bool is_retained(uint32_t reg) const { return (void)reg, false; }
  // Called once, before the first reset: find() works.
  virtual void connect() {}
  virtual void on_state(StateIo& io) { (void)io; }

  uint32_t& reg_(uint32_t offset) { return values_[offset / 4]; }
  uint32_t reg_(uint32_t offset) const { return values_[offset / 4]; }
  bool has(uint32_t offset) const { return offset / 4 < index_.size() && index_[offset / 4] >= 0; }
  bool held_in_reset() const { return held_; }

  // Drive the n-th of the board's `irqs`: the same for every core.
  void set_irq(size_t n, bool level);
  // The n-th of its DMA request lines, from the board's `dreq` on.
  void set_dreq(unsigned n, bool level);
  void warn_once(uint32_t key, std::string text);
  void unsupported(const std::string& what) { chip_.unsupported(name() + ": " + what); }

  template <class T>
  T param(std::string_view name, T otherwise) {
    return params_.get<T>(name, otherwise);
  }
  // The part `name`, which the board must have.
  template <class T>
  T& part(std::string_view name) {
    T* const found = dynamic_cast<T*>(chip_.find(name));
    if (found == nullptr) missing(name);
    return *found;
  }

  bool power_on() const { return power_on_; }
  // on_reset() is the RUN pin's doing.
  bool by_pin() const { return by_pin_; }
  Clocks& clocks() const { return *clocks_; }
  unsigned irq_line(size_t n) const { return irqs_.at(n); }

 public:
  const Registers& registers() const { return table_; }
  // Throws if the board gives it a parameter that it hasn't read.
  void check_parameters() const { params_.finish(); }

 private:
  [[noreturn]] void missing(std::string_view name) const;
  bool accessible(uint32_t offset, const char* what);

  const uint32_t base_;
  ParamReader params_;
  const Registers table_;
  const std::vector<int16_t> index_;  // by offset / 4: into table_, or -1
  const std::vector<unsigned> irqs_;
  const int reset_bit_;
  const int dreq_;  // -1: none

  Clocks* clocks_ = nullptr;
  Dma* dma_ = nullptr;
  bool connected_ = false;
  std::vector<uint32_t> values_;
  uint32_t irq_levels_ = 0;
  bool held_ = false;
  bool power_on_ = true;
  bool by_pin_ = false;  // only until the reset() that follows at once
  std::vector<uint32_t> warned_;
};

// Every RP2040 peripheral type (types.cpp).
void add_types(PeripheralTypes& types);

}  // namespace costar::target::rp2040
