#pragma once

#include <cstdint>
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

// The chip around a peripheral or core: everything a model may do to the
// rest of the system.  Models never touch host pointers, wall-clock time or
// each other's state except through this and Peripheral's own methods.
class Chip {
 public:
  // The time of the instruction (or event) being handled.
  virtual Time now() const = 0;

  // Drive an interrupt line of the core's interrupt controller.  Lines are
  // levels: a peripheral keeps its line high while its condition holds, and
  // the controller does the latching.  For a pulse, drive it high, then low.
  virtual void set_irq(unsigned line, bool level) = 0;
  // Have `peripheral.on_time()` called at `at` (kNever: not at all).  Each
  // peripheral has one deadline; this replaces it.
  virtual void schedule(Peripheral& peripheral, Time at) = 0;

  // Bus accesses by a bus master other than the core.  False on a bus error.
  virtual bool dma_read(uint32_t address, std::span<uint8_t> to) = 0;
  virtual bool dma_write(uint32_t address, std::span<const uint8_t> from) = 0;
  // Replace bytes of memory, also where stores can't (flash): for a flash
  // controller, which first decides what is programmed or erased.  False if
  // there is no memory there.
  virtual bool program(uint32_t address, std::span<const uint8_t> bytes) { return (void)address, (void)bytes, false; }
  // Show `size` bytes of memory from `target` at `base` too (Bus::map_alias).
  virtual void map_alias(uint32_t base, uint32_t target, uint32_t size) { (void)base, (void)target, (void)size; }

  // The peripheral of this name on the board, or nullptr: for wiring that the
  // chip has inside (DMA requests, clocks, EXTI lines).
  virtual Peripheral* find(std::string_view name) = 0;
  // Which of the world's boards this is, for parts that are given an identity in
  // the factory (BoardSpec::serial).
  virtual uint64_t serial() const { return 0; }
  // The core runs at `hz` from now on (one instruction per cycle).
  virtual void set_core_clock(uint64_t hz) = 0;
  // Reset the whole chip once the current instruction is done.
  virtual void request_reset() = 0;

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

  // What its manual calls the register at `offset`; "": nothing is there, or it can't tell.
  virtual std::string register_name(uint32_t offset) const { return (void)offset, std::string(); }

  // Chip reset: registers take their reset values.  Called once after the
  // whole board is built, too, so find() works here.
  virtual void reset() = 0;
  // The chip's reset pin goes low: the next reset(), which follows at once, is
  // its doing (for the register that tells firmware why it starts).
  virtual void reset_pin_low() {}
  // As Cpu's.
  virtual bool joins_medium() const { return false; }
  // The deadline set by Chip::schedule() has come (and is now cleared).
  virtual void on_time() {}
  // The peripheral's input clock is now `hz` (0: gated off).
  virtual void set_clock(uint64_t hz) { (void)hz; }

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

 protected:
  Chip& chip_;

 private:
  std::string name_;
};

}  // namespace costar::target
