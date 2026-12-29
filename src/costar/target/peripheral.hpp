#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/devices.hpp"
#include "costar/target/state_io.hpp"
#include "costar/time.hpp"

namespace costar::target {

class Peripheral;
class Waiter;

// The chip around a peripheral or core: everything a model may do to the
// rest of the system.  Models never touch host pointers, wall-clock time or
// each other's state except through this and Peripheral's own methods.
class Chip {
 public:
  // The time of the instruction (or event) being handled.
  virtual Time now() const = 0;
  // The core's cycles from now to the first whose time is `at` or later; 0:
  // this chip can't tell.
  virtual uint64_t cycles_until(Time at) const { return (void)at, 0; }

  // Drive an interrupt line of the core's interrupt controller.  Lines are
  // levels: a peripheral keeps its line high while its condition holds, and
  // the controller does the latching.  For a pulse, drive it high, then low.
  virtual void set_irq(unsigned line, bool level) = 0;
  // The same for one core of several, and not for the others that get this
  // peripheral's interrupts.
  virtual void set_irq_of(unsigned core, unsigned line, bool level) { if (core == 0) set_irq(line, level); }
  // Have `peripheral.on_time()` called at `at` (kNever: not at all).  Each
  // peripheral has one deadline; this replaces it.
  virtual void schedule(Peripheral& peripheral, Time at) = 0;

  // Bus accesses by a bus master other than the core.  False on a bus error.
  virtual bool dma_read(uint32_t address, std::span<uint8_t> to) = 0;
  virtual bool dma_write(uint32_t address, std::span<const uint8_t> from) = 0;
  // When another bus master than a core may do that: 0, or a time a little later
  // if a core that is ahead of this moment may have used the memory already
  // (System, quantum).  The controller has to wait until then.
  virtual Time dma_waits_until(uint32_t address, uint32_t size, bool write) { return (void)address, (void)size, (void)write, 0; }
  // The bytes there, if all are in one page of memory, where an access does nothing else
  // and doesn't fail; or nullptr.  They tell whether two addresses are the same memory.
  virtual const uint8_t* memory_at(uint32_t address, uint32_t size, bool write) const {
    return (void)address, (void)size, (void)write, nullptr;
  }
  // Until when nobody can see or change anything but the peripheral whose deadline
  // it is: no core executes, no other deadline comes.  now() at the least.  What it
  // does at several instants before that it may do at once.
  virtual Time undisturbed_until() const { return now(); }
  // The present core goes round a loop that waits: a peripheral may do what is due
  // later already now, if the core can't tell (Peripheral::work_ahead).
  virtual void work_beside(const Waiter& waiter) { (void)waiter; }
  // Replace bytes of memory, also where stores can't (flash): for a flash
  // controller, which first decides what is programmed or erased.  Nothing if
  // there is no memory there, else when the cores see it: now(), or a little
  // later if one may have read ahead there (System, quantum).  The controller
  // has to be busy until then.  dma_read() sees it at once.
  virtual std::optional<Time> program(uint32_t address, std::span<const uint8_t> bytes) {
    return (void)address, (void)bytes, std::nullopt;
  }
  // Show `size` bytes of memory from `target` at `base` too (Bus::map_alias).
  virtual void map_alias(uint32_t base, uint32_t target, uint32_t size) { (void)base, (void)target, (void)size; }

  // The peripheral of this name on the board, or nullptr: for wiring that the
  // chip has inside (DMA requests, clocks, EXTI lines).
  virtual Peripheral* find(std::string_view name) = 0;
  // Which of the world's boards this is, for parts that are given an identity in
  // the factory (BoardSpec::serial).
  virtual uint64_t serial() const { return 0; }
  // The core runs at `hz` from now on (one instruction per cycle).  0, only while it
  // sleeps: its clock is off, and its timers stand still until there is a rate again.
  virtual void set_core_clock(uint64_t hz) = 0;
  // Reset the whole chip once the current instruction is done.
  virtual void request_reset() = 0;
  // Send the core an event, which ends its wait for one (WFE).  All of them, if there are several.
  virtual void send_event() {}

  // ── Several cores ───────────────────────────────────────────────────
  virtual unsigned core_count() const { return 1; }
  // Whose access, or whose instruction, is being handled.
  virtual unsigned core_index() const { return 0; }
  // Hold a core in reset, or let it start from its reset vector.
  virtual void hold_in_reset(unsigned core, bool on) { (void)core, (void)on; }
  // The present core has signalled an event to the others (Arm's SEV).
  virtual void signal_event() {}

  // ── The outside: the machine's costar devices ───────────────────────
  // Send a frame on channel device `device`, from now.
  virtual void send(std::string_view device, Frame frame) = 0;
  // The same, with flags beside the frame: a UART's break (costar_uart.h), a
  // controller's word to its CAN bus (costar_can.h).
  virtual void send_flagged(std::string_view device, Frame frame, uint32_t flags) {
    (void)flags;
    send(device, std::move(frame));
  }
  // Set a register of registers device `device` (an output pin, say).
  virtual void set_output(std::string_view device, uint32_t reg, uint32_t value) = 0;
  // A GPIO port (DeviceSpec::pins) drives its pins in another way, for wires.
  virtual void drive_pins(std::string_view device, const PinDrive& drive) { (void)device, (void)drive; }
  // What a channel is on: COSTAR_MEDIUM_* (costar.h).
  virtual uint32_t medium_of(std::string_view /*device*/) const { return 0; }

  // ── Observability ───────────────────────────────────────────────────
  virtual void trace(std::string_view label, uint32_t value, std::string text = {}) = 0;
  // Console text (semihosting, ITM).
  virtual void log(std::string_view text) = 0;
  // Firmware ended itself (semihosting exit): the machine stops.
  virtual void stop(int status) = 0;
  // The model can't do what the firmware asked: the machine stops with
  // `message`.  Never ignore such a request silently.
  virtual void unsupported(std::string message) = 0;

 protected:
  ~Chip() = default;
};

// What a register reads as until a time, if nothing happens before.
struct Steady {
  uint32_t value;
  Time until = kNever;
};

// A core in a loop that waits (loops.hpp), for Chip::work_beside().
class Waiter {
 public:
  // For how long that is certain, unless something it looks at changes.
  virtual uint64_t cycles() const = 0;
  // Whether it uses this memory of the host's, code included.
  virtual bool uses(const uint8_t* memory, size_t size) const = 0;
  // The addresses at which it reads devices.
  virtual std::vector<uint32_t> registers() const = 0;

 protected:
  ~Waiter() = default;
};

// How far a peripheral may work ahead of a core that waits.
struct Ahead {
  Time until;                       // what is due before
  std::vector<uint32_t> registers;  // offsets in the peripheral, which the core goes on reading
  std::function<bool(uint32_t address, uint32_t size)> uses;  // whether it uses memory there, too
};

// A register-level model of one peripheral, seen by the core as a range of
// addresses.  Interrupts, DMA, time and the outside go through its Chip.
class Peripheral {
 public:
  Peripheral(Chip& chip, std::string name) : chip_(chip), name_(std::move(name)) {}
  virtual ~Peripheral() = default;
  Peripheral(const Peripheral&) = delete;
  Peripheral& operator=(const Peripheral&) = delete;

  const std::string& name() const { return name_; }

  // `width` is 1, 2 or 4 bytes; `offset` is a multiple of it.
  virtual uint32_t read(uint32_t offset, unsigned width) = 0;
  virtual void write(uint32_t offset, uint32_t value, unsigned width) = 0;
  // What read() would return, without its side effects, for debuggers and
  // tests (nullopt: can't tell).
  virtual std::optional<uint32_t> peek(uint32_t offset, unsigned width) const {
    (void)offset, (void)width;
    return std::nullopt;
  }

  // What read() returns now and at any later time before `until`, if by then
  // nothing is written, nothing arrives and no deadline comes; and not reading
  // is as good as reading.  Then loops that wait for a change are skipped (see
  // loops.hpp).  nullopt: can't tell, or reading it now would change something.
  virtual std::optional<Steady> steady(uint32_t offset, unsigned width) const {
    (void)offset, (void)width;
    return std::nullopt;
  }
  // With several cores: whether each core has what is at `offset` for itself, so
  // that accesses to it concern no other core and need no turn (System,
  // quantum).  They must then leave time, interrupts and the outside alone.
  virtual bool is_private(uint32_t offset) const { return (void)offset, false; }
  // What its manual calls the register at `offset`; "": nothing is there, or it can't tell.
  virtual std::string register_name(uint32_t offset) const { return (void)offset, std::string(); }

  // Chip reset: registers take their reset values.  Called once after the
  // whole board is built, too, so find() works here.
  virtual void reset() = 0;
  // The chip is about to be reset, and all of its parts are still what they were.
  // Called before the first reset() too.
  virtual void before_chip_reset() {}
  // The chip's reset pin goes low: the next reset(), which follows at once, is
  // its doing (for the register that tells firmware why it starts).
  virtual void reset_pin_low() {}
  // As Cpu's.
  virtual bool joins_medium() const { return false; }
  // The deadline set by Chip::schedule() has come (and is now cleared).
  virtual void on_time() {}
  // Before that: the peripheral may do now what it would do at its deadline and at
  // later ones before `ahead.until`, as far as `ahead` allows, and set the next one.
  // It has to end up as if it had done each thing at its time.
  virtual void work_ahead(const Ahead& ahead) { (void)ahead; }
  virtual bool works_ahead() const { return false; }
  // The peripheral's input clock is now `hz` (0: gated off).
  virtual void set_clock(uint64_t hz) { (void)hz; }
  // The core went to sleep as deep as the chip allows, or woke from that: for the
  // chip's power control.  It comes before the core's next instruction, whatever woke it.
  // Not called on a chip with several cores: which of their sleeps make the chip's is
  // for its power control to say, and no such chip here has a model of one.
  virtual void core_sleeps(bool deeply) { (void)deeply; }

  // ── The outside ─────────────────────────────────────────────────────
  // The costar devices this peripheral shows to scenarios and wires.
  virtual std::vector<DeviceSpec> devices() const { return {}; }
  // A frame arrived on one of its channel devices.
  virtual void receive(std::string_view device, Frame frame) { (void)device, (void)frame; }
  // The same, with flags beside the frame, which only a UART's or a CAN bus's
  // have.  A model that can't show them receives the bare frame.
  virtual void receive_flagged(std::string_view device, Frame frame, uint32_t flags) {
    (void)flags;
    receive(device, std::move(frame));
  }
  // The world changed a register of one of its registers devices (an input pin).
  virtual void input(std::string_view device, uint32_t reg, uint32_t value) { (void)device, (void)reg, (void)value; }

  // Every field that changes at run time.
  virtual void state(StateIo& io) = 0;
  // All parts have been restored by it: the place to work out again what isn't saved, if it
  // comes from other parts too.  Nothing has happened, so this tells nobody and asks for no time.
  virtual void restored() {}

 protected:
  Chip& chip_;

 private:
  std::string name_;
};

}  // namespace costar::target
