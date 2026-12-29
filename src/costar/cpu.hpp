#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/devices.hpp"
#include "costar/time.hpp"

namespace costar {

// Where the effects of a CPU with a clock of its own go: its machine, or a
// test.  Each call comes with the time it happened at, which may be later
// than the world's.
class Outside {
 public:
  virtual void send(Time at, std::string_view device, Frame frame) = 0;
  // The same, with flags beside the frame (see Arrived).
  virtual void send_flagged(Time at, std::string_view device, Frame frame, uint32_t /*flags*/) {
    send(at, device, std::move(frame));
  }
  virtual void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) = 0;
  // A GPIO port of a board's drives its pins in another way.
  virtual void drive_pins(Time /*at*/, std::string_view /*device*/, const PinDrive& /*drive*/) {}
  // Whether a GPIO wire is on this device: others may then answer what it does
  // to its pins, as they answer a frame.
  virtual bool pins_wired(std::string_view /*device*/) const { return false; }
  // What a channel is on: COSTAR_MEDIUM_*.
  virtual uint32_t medium_of(std::string_view /*device*/) const { return 0; }
  virtual void trace(Time at, std::string_view label, uint32_t value, std::string text) = 0;
  virtual void log(Time at, std::string_view text) = 0;

 protected:
  ~Outside() = default;
};

// A named piece of a firmware's memory.
struct Symbol {
  uint64_t address;
  uint64_t size;  // 0: not known
};

// A register of a CPU's, by the name that GDB has for it.
struct CpuRegister {
  std::string name;
  unsigned bits = 32;
  uint64_t value = 0;
};

// A CPU's memory, for tests and debuggers, while it isn't running.
class CpuMemory {
 public:
  // The function or object `name`.  Throws std::invalid_argument if there is
  // none, or if several (static ones of different files) have that name.
  virtual Symbol symbol(std::string_view name) const = 0;
  // False: something in the range isn't memory (or can't be written).
  virtual bool read(uint64_t address, std::span<uint8_t> to) const = 0;
  virtual bool write(uint64_t address, std::span<const uint8_t> from) = 0;
  virtual bool can_write(uint64_t address, size_t size) const = 0;
  // Whether an address means the same thing in every run.  If not, name a
  // symbol.
  virtual bool fixed_addresses() const = 0;

 protected:
  ~CpuMemory() = default;
};

// What runs a machine's firmware.  The world drives every kind through this
// interface, and there are two ways to keep time:
//
// - At the world's instants (runs_ahead() is false): firmware takes no time
//   while run() lasts, and the CPU says with next_event() when it wants to
//   run again.  FiberCpu, which runs images built for the host.
// - Ahead of the world (runs_ahead() is true): the CPU has a clock of its
//   own.  run(horizon) executes everything that starts before the horizon,
//   and its effects reach the machine through Outside with their own times.
//   The world picks horizons that nothing from outside can come before.
//   TargetCpu, which runs target binaries, and guests in another process.
//
// The second kind must not show how its time was cut up: run(a) then run(b)
// does exactly what run(b) does.
class Cpu {
 public:
  enum class State {
    Awake,   // has something to execute now
    Halted,  // waiting for an interrupt
    Busy,    // letting time pass
    Exited,  // off, or stopped by its firmware
  };

  explicit Cpu(bool runs_ahead) : runs_ahead_(runs_ahead) {}
  virtual ~Cpu() = default;
  Cpu(const Cpu&) = delete;
  Cpu& operator=(const Cpu&) = delete;

  bool runs_ahead() const { return runs_ahead_; }

  // ── Power ───────────────────────────────────────────────────────────
  // Load the firmware and start it at `now`.  Until then the CPU is off.
  virtual void power_on(Time now) = 0;
  // Lose everything but persistent memory.  Not from inside run().
  virtual void power_off() = 0;

  // Whether what is behind a channel that is on a CAN bus asks medium_of(), and
  // then joins the bus by itself (costar_can.h).
  virtual bool joins_medium(std::string_view /*device*/) const { return false; }

  // Whether it can be held in reset (its reset pin is low) with its memory kept.
  // If not, a pin that resets its machine switches it off and on.
  virtual bool has_reset_pin() const { return false; }
  // At clock(), after advance_to().  While it is held, only time passes.
  virtual void hold_in_reset(bool /*held*/) { throw_unsupported("a reset pin"); }

  // ── Running ─────────────────────────────────────────────────────────
  // Run firmware until the CPU stops being awake.  One that runs ahead also
  // returns at `horizon`, having executed what starts before it, or earlier:
  // right after it sent a frame (if stops_to_send()) or reached a breakpoint.
  virtual State run(Time horizon) = 0;
  // Before the outside acts at `now`: timers due by then have fired.  One
  // that runs ahead has executed what starts before `now`.
  virtual void advance_to(Time now) = 0;
  virtual State state() const = 0;
  // When this CPU next needs to run (kNever: only the outside can wake it).
  virtual Time next_event() const = 0;

  // ── For CPUs that run ahead ─────────────────────────────────────────
  // The time up to which it has executed.  Asleep: when it went to sleep, or
  // the last advance_to().
  virtual Time clock() const { throw_unsupported("a clock of its own"); }
  // Whether run() returns as soon as a frame was sent.  If not, an answer
  // can't come before the horizon it was given.
  virtual bool stops_to_send() const { return true; }
  // The devices its board has, by the names Outside gets.
  virtual std::vector<DeviceSpec> devices() const { return {}; }
  // A frame arrived on one of them, or the world set a register: at clock(),
  // after advance_to().
  virtual void receive(std::string_view, Frame) { throw_unsupported("devices of its own"); }
  // The same, with flags beside the frame (see Arrived).
  virtual void receive_flagged(std::string_view device, Frame frame, uint32_t /*flags*/) {
    receive(device, std::move(frame));
  }
  virtual void input(std::string_view, uint32_t /*reg*/, uint32_t /*value*/) {
    throw_unsupported("devices of its own");
  }
  // Why it stopped, if that wasn't the firmware's own doing: a model that
  // can't do what the firmware asked, a guest process that died.
  virtual std::optional<std::string> failure() const { return std::nullopt; }

  // ── What only some kinds can do ─────────────────────────────────────
  // Snapshots, off or on.  restore() is into a CPU made from the same spec.
  virtual bool can_save() const { return false; }
  virtual std::vector<uint8_t> save() { throw_unsupported("snapshots"); }
  virtual void restore(std::span<const uint8_t>) { throw_unsupported("snapshots"); }
  // nullptr: its memory can't be reached (or the CPU is off).
  virtual CpuMemory* memory() { return nullptr; }
  // For tests and debuggers, while it is on and not running.
  virtual std::vector<CpuRegister> registers() { throw_unsupported("registers to look at"); }
  virtual void write_register(std::string_view /*name*/, uint64_t /*value*/) {
    throw_unsupported("registers to change");
  }
  // run() returns before it executes the instruction at `address`, with
  // at_breakpoint() true until it runs again.
  virtual void set_breakpoint(uint64_t /*address*/, bool /*on*/) { throw_unsupported("breakpoints"); }
  virtual bool at_breakpoint() const { return false; }
  // If it stands at one: the next run() goes on from there, also in a CPU that was
  // restored there, which would stop once more.
  virtual void pass_breakpoint() {}
  // Which of its cores stands there, or comes next.
  virtual size_t present_core() const { return 0; }

 protected:
  // What it runs, for messages: "an image built for the host".
  virtual std::string kind() const = 0;
  [[noreturn]] void throw_unsupported(std::string_view what) const {
    throw std::invalid_argument(kind() + " has no " + std::string(what));
  }

 private:
  const bool runs_ahead_;
};

}  // namespace costar
