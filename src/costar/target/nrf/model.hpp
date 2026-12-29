#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/params.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/tick_clock.hpp"

namespace costar::target::nrf {

class Ppi;

constexpr uint32_t bit(unsigned n) { return 1u << n; }
constexpr uint32_t bits(uint32_t value, unsigned low, unsigned count) {
  return value >> low & (count == 32 ? ~0u : (1u << count) - 1);
}

inline constexpr uint64_t kClockHz = 16'000'000;  // PCLK16M: timers, bit rates

// The registers that every Nordic peripheral has in the same places.
enum : uint32_t {
  TASKS = 0x000, EVENTS = 0x100, SHORTS = 0x200, INTEN = 0x300, INTENSET = 0x304, INTENCLR = 0x308, ENABLE = 0x500,
};
constexpr unsigned kNoTask = ~0u;

// A register, task or event as the product specification lists it.  `count` of
// them, `stride` bytes apart, are named NAME[0], NAME[1], ...
struct Register {
  uint32_t offset;
  std::string name;
  uint32_t reset = 0;
  unsigned count = 1;
  uint32_t stride = 4;
};
using Registers = std::vector<Register>;

// Bit `bit` of SHORTS starts task `task` whenever event `event` happens.
struct Short {
  unsigned bit;
  uint32_t event;
  uint32_t task;
};
using Shorts = std::vector<Short>;

// What Nordic's peripherals have in common: tasks, events, the shortcuts
// between them, interrupts by event, and PPI, which connects any event to any
// task.  Tasks and events are named by their register offsets.
//
// No two peripherals share an interrupt line: those with the same number are
// at the same address, and are one model here.
//
// An access to an offset without a register reads 0 and writes nothing, as on
// the chip.  It is also a firmware bug, so it is traced as a `warning`, once per
// register until the chip is reset.  Nordic's own code writes some undocumented
// registers for its errata; those are quietly accepted.  What a model can't do
// goes to Chip::unsupported(), which stops the machine.
class Model : public Peripheral {
 public:
  uint32_t read(uint32_t offset, unsigned width) final;
  void write(uint32_t offset, uint32_t value, unsigned width) final;
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const final;
  std::optional<Steady> steady(uint32_t offset, unsigned width) const final;
  void reset() final;
  void state(StateIo& io) final;

  const std::vector<Register>& registers() const { return table_; }  // each instance on its own
  // Where offset 0 of the product specification's list is.
  uint32_t base() const { return base_; }
  // Throws if the board gives a parameter that the type doesn't have.
  void check_parameters();

 protected:
  // `first`: the offset, in the product specification, of what is at the board's
  // base address.  Not 0 for a port of GPIO, whose own base isn't at a page.
  Model(Chip& chip, const PeripheralSpec& spec, const Registers& registers, Shorts shorts = {}, uint32_t first = 0);

  // ── For a peripheral ────────────────────────────────────────────────
  virtual void on_task(uint32_t task) { (void)task; }
  // Registers other than tasks, events, SHORTS and INTEN.
  virtual uint32_t on_read(uint32_t reg) { return value(reg); }
  virtual void on_write(uint32_t reg, uint32_t value) { reg_(reg) = value; }
  // What on_read() would return, without its side effects.
  virtual uint32_t value(uint32_t reg) const { return reg_(reg); }
  // Until when on_read() returns the same, for steady().
  virtual std::optional<Time> steady_until(uint32_t reg) const { return (void)reg, std::nullopt; }
  virtual void on_reset() {}
  // Keeps its value through a reset other than power-on.
  virtual bool is_retained(uint32_t reg) const { return (void)reg, false; }
  // Called once, before the first reset: find() works.
  virtual void connect() {}
  // Whether PPI hears of `event` now.
  virtual bool is_routed(uint32_t event) const { return (void)event, true; }
  // INTEN, SHORTS or an event register was written.
  virtual void on_control() {}
  virtual void on_state(StateIo& io) { (void)io; }

  // `event` happens now: its register, interrupt, shortcuts and PPI.
  void event(uint32_t event);
  bool has_happened(uint32_t event) const { return reg_(event) != 0; }
  // Whether something is waiting for `event`: an interrupt, a shortcut or PPI.
  bool is_awaited(uint32_t event) const;
  bool interrupt_enabled(uint32_t event) const { return (reg_(INTEN) & event_bit(event)) != 0; }
  bool short_enabled(unsigned n) const { return (reg_(SHORTS) & bit(n)) != 0; }
  static constexpr uint32_t event_bit(uint32_t event) { return bit((event - EVENTS) / 4); }

  uint32_t& reg_(uint32_t offset) { return values_[offset / 4]; }
  uint32_t reg_(uint32_t offset) const { return values_[offset / 4]; }
  bool has(uint32_t offset) const { return offset / 4 < index_.size() && index_[offset / 4] >= 0; }
  std::string register_name(uint32_t offset) const override {
    return has(offset) ? table_[index_[offset / 4]].name : std::string();
  }

  // Undocumented registers that Nordic's workarounds write.
  void accept(std::initializer_list<uint32_t> undocumented) { undocumented_ = undocumented; }
  void warn_once(uint32_t key, std::string text);
  void unsupported(const std::string& what) { chip_.unsupported(name() + ": " + what); }

  // EasyDMA, which reaches RAM only.  False: a bus error, already reported.
  bool dma_read(uint32_t address, std::span<uint8_t> to);
  bool dma_write(uint32_t address, std::span<const uint8_t> from);

  // The part `name`, if the board has one of this class.
  template <class T>
  T* part(std::string_view name) {
    return dynamic_cast<T*>(chip_.find(name));
  }
  // A parameter of the board's.  Only in the constructor.
  template <class T>
  T param(std::string_view name, T otherwise) {
    return params_->get<T>(name, otherwise);
  }
  bool power_on() const { return power_on_; }

 private:
  void update_interrupt();

  const uint32_t first_;
  const uint32_t base_;  // the product specification's
  std::vector<Register> table_;
  std::vector<int16_t> index_;  // by offset / 4: into table_, or -1
  const Shorts shorts_;
  const std::optional<unsigned> irq_;
  std::vector<uint32_t> undocumented_;
  std::optional<ParamReader> params_;  // until the board's parameters are checked

  Ppi* ppi_ = nullptr;
  bool connected_ = false;
  std::vector<uint32_t> values_;
  bool irq_level_ = false;
  bool power_on_ = true;
  std::vector<uint32_t> warned_;
};

// Every nRF52 peripheral type (types.cpp).
void add_types(PeripheralTypes& types);

}  // namespace costar::target::nrf
