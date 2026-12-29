#pragma once

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/cpu.hpp"
#include "costar/devices.hpp"
#include "costar/fiber_cpu.hpp"
#include "costar/target/state_io.hpp"
#include "costar/target/target_cpu.hpp"
#include "costar/time.hpp"
#include "costar/trace.hpp"

namespace costar {

// Firmware calls into costar at one instant before its machine is stopped as
// stalled.  On an infinitely fast CPU, firmware that keeps running without
// letting time pass (a thread switch or polling loop) would hang the world.
constexpr uint64_t kDefaultStallLimit = 1'000'000;

// What a basic block of instrumented firmware costs, in picoseconds, unless
// the machine says otherwise (costar_cpu_work(); INSTRUMENT, ARCHITECTURE.md §5).
constexpr uint64_t kDefaultBlockPs = 10'000;

// A thread that used more of its stack than its machine's StackCheck allows.
struct StackOverrun {
  Time at;
  uint32_t machine;
  ThreadStack thread;

  bool operator==(const StackOverrun&) const = default;
};

// A CPU that stopped because costar couldn't go on with its firmware (see
// Cpu::failure()).
struct CpuFailure {
  Time at;
  uint32_t machine;
  std::string why;

  bool operator==(const CpuFailure&) const = default;
};

// A frame on its way out of a machine.
struct Outgoing {
  Time at;
  std::string device;
  Frame frame;
  uint32_t flags = 0;  // see Arrived
};

// What a machine did to a device's pins, for the wires on them.
struct PinChange {
  Time at;
  std::string device;
  // Register `reg` of a registers device was written; nullopt: a GPIO port has
  // this `drive` now.
  std::optional<uint32_t> reg = {};
  uint32_t value = 0;
  PinDrive drive = {};
};

// Makes a machine's CPU, whose effects go to the Outside it gets.
using MakeCpu = std::function<std::unique_ptr<Cpu>(Outside&)>;

// Machines that something was done to, whose next event the world must look
// up again.
class Touched {
 public:
  void add(uint32_t machine) {
    if (machine >= listed_.size()) listed_.resize(machine + 1, false);
    if (listed_[machine]) return;
    listed_[machine] = true;
    machines_.push_back(machine);
  }
  bool empty() const { return machines_.empty(); }
  size_t size() const { return machines_.size(); }
  template <class F>
  void take_each(F&& f) {
    for (const uint32_t machine : machines_) {
      listed_[machine] = false;
      f(machine);
    }
    machines_.clear();
  }

 private:
  std::vector<uint32_t> machines_;
  std::vector<bool> listed_;
};

// One simulated board: a CPU running its own copy of some firmware, and the
// board's devices.  The firmware is an image built for the host (a shared
// object, on a FiberCpu), a target binary (an ELF for a microcontroller, on
// a TargetCpu, which brings its board's devices), or whatever another CPU that
// runs ahead has.  A machine without firmware
// is a passive endpoint whose devices only the host drives.
//
// A machine starts powered on.  Powering it off loses the CPU's state and the
// image's RAM, and frames queued on its channels; frames that arrive while it
// is off are dropped.  Registers and memory keep their contents (sensors and
// flash).  Powering on boots a fresh copy of the image.
//
// A watchdog device that firmware has started resets the machine (as power
// off and on, at once) if it isn't fed in time.
class Machine {
 public:
  // `target` goes with a target binary, and `devices` with anything else.
  Machine(uint32_t id, const std::optional<std::filesystem::path>& image, const std::vector<DeviceSpec>& devices,
          std::optional<target::TargetSpec> target, const Time& now, Trace& trace, Touched& touched);
  // On a CPU that runs ahead, and has the machine's devices.
  Machine(uint32_t id, const MakeCpu& make_cpu, const Time& now, Trace& trace, Touched& touched);
  ~Machine();
  Machine(const Machine&) = delete;
  Machine& operator=(const Machine&) = delete;

  uint32_t id() const { return id_; }
  // The scenario's name for the machine, for debuggers ("" if none).
  const std::string& name() const { return name_; }
  void set_name(std::string name) { name_ = std::move(name); }
  Time now() const { return now_; }
  // When this machine next needs the world's attention: its CPU's next event
  // or a watchdog's deadline (kNever if never).
  Time next_event() const;
  Cpu& cpu() { return *cpu_; }
  const Cpu& cpu() const { return *cpu_; }
  // The CPU, if it runs an image built for the host: its threads and their
  // stacks.  nullptr for other firmware.
  FiberCpu* fibers() { return fibers_; }
  const FiberCpu* fibers() const { return fibers_; }
  bool has_firmware() const { return image_file_.has_value() || fibers_ == nullptr; }
  Devices& devices() { return devices_; }
  const Devices& devices() const { return devices_; }
  // 0: never stop the machine as stalled.
  void set_stall_limit(uint64_t limit) { stall_limit_ = limit; }
  // When the machine was stopped as stalled, oldest first.  Kept apart from
  // the trace: firmware may trace a label of its own named `stall`.
  const std::vector<Time>& stalls() const { return stalls_; }
  // For threads created or described from now on.  Only for an image built
  // for the host, as the next.
  void set_stack_check(const StackCheck& check);
  // How long a basic block of instrumented firmware takes on this machine's
  // CPU, in picoseconds (at least 1): its speed.
  void set_block_ps(uint64_t picoseconds);
  uint64_t block_ps() const { return block_ps_; }
  // Threads that overran their stacks, oldest first.  The first stopped the
  // CPU, with a `stack` record.
  const std::vector<StackOverrun>& overruns() const { return overruns_; }
  // Oldest first.
  const std::vector<CpuFailure>& failures() const { return failures_; }

  // Cpu::run().  A thread found to have overrun its stack stops the CPU.
  Cpu::State run(Time horizon = kNever);
  // Scan every thread's whole stack, and record overruns that the canaries
  // missed (a thread that jumped over its canary).  Powering off does this.
  void check_stacks();
  // Reset the machine if a watchdog's deadline has come: a `watchdog`
  // record, then off and on.  Between runs of the CPU, as power_off().
  void expire_watchdogs();
  // Watchdogs and timers due by `now`, before the CPU runs at that time.
  void advance_to(Time now);
  bool awake() const { return (fibers_ != nullptr ? fibers_->state() : cpu_->state()) == Cpu::State::Awake; }

  // ── Power ───────────────────────────────────────────────────────────
  // Only between runs of the CPU (host events, plants, sessions).
  void power_off();
  // A no-op if the machine is on, even if its firmware has stopped (as a
  // board that has halted stays powered): power off first, or reset.
  void power_on();
  bool powered() const { return powered_; }
  // The reset pin: while `low`, the CPU is held in reset, with a `reset` record
  // at each end.  A board's memory keeps its contents, and an image built for
  // the host starts again as at power-on.
  void set_reset_pin(bool low);

  // ── Host side ───────────────────────────────────────────────────────
  // A frame arrives on a channel: queue it and raise the device's IRQ.
  // `flags`: what its line says about it (see Arrived).
  void deliver(std::string_view device, Frame frame, uint32_t flags = 0);
  // Take the oldest frame received on a channel, as a device model does
  // (nullopt: none is waiting).
  std::optional<Frame> receive(std::string_view device);
  // The same, with what its line says about it.
  std::optional<Arrived> receive_flagged(std::string_view device);
  bool has_received(std::string_view device) const;
  // For models: a record of what one saw, now.
  void note(std::string label, uint32_t value, std::string text);
  // The device transmits a frame, as if the firmware had sent it.
  void send(std::string_view device, Frame frame, uint32_t flags = 0);
  // The world changes a register (a sensor reading, an input pin).
  void set_register(std::string_view device, uint32_t reg, uint32_t value);
  // Preload or overwrite memory contents.
  void write_memory(std::string_view device, uint32_t offset, std::span<const uint8_t> data);
  // Erase memory (to 0xFF), as a flash part does.
  void erase_memory(std::string_view device, uint32_t offset, size_t length);
  // Change a variable of the firmware's: `data` at `offset` in the symbol
  // `name`, or at an address ("0x20000000").  Throws if there is no such
  // memory, or it can't be written.  Dropped if the machine is off.
  void write_variable(const std::string& name, uint64_t offset, std::span<const uint8_t> data);
  // `size` bytes of it.
  Frame read_variable(const std::string& name, uint64_t offset, size_t size);
  // Throws what write_variable() would, on a machine that is on.
  void check_variable(const std::string& name, uint64_t offset, size_t size);
  // The CPU's registers, by GDB's names: only a target binary's.  Writing one is
  // dropped if the machine is off.
  std::vector<CpuRegister> registers();
  void check_register(const std::string& name);
  void write_register(const std::string& name, uint64_t value);
  // Throws std::invalid_argument if this machine runs something else.
  target::TargetCpu& target_cpu();
  // The function it is about to start isn't executed, but returns `value`
  // (target::TargetCpu::return_from_call()).
  void return_from_call(int64_t value);
  // Where it is.  An address has no size (0).
  Symbol find_variable(const std::string& name);
  // Let a CPU that runs ahead do everything it does before now(), so that the
  // outside can look at the machine or act on it at that time.
  void catch_up();
  // Frames sent until now(), in send order.
  std::vector<Outgoing> take_outbox();
  bool has_outbox() const { return !outbox_.empty(); }
  // A GPIO wire is on `pins` or a register of this device: note what happens to
  // them from now on.  `outputs`: those of a port without a model that drive
  // their wires, unless firmware says itself which do (COSTAR_GPIO_DRIVEN).
  void wire_pins(std::string_view device, uint32_t pins, uint32_t outputs);
  void wire_register(std::string_view device, uint32_t reg);
  // A channel is on a medium that talks to its controllers (COSTAR_MEDIUM_*).
  // Returns whether its controller joins that by itself.  `shows_packets`: a USB
  // cable's are in the trace, for whoever plays the device from outside.
  bool put_on(std::string_view device, uint32_t medium, bool shows_packets = false);
  // What it does to its pins now.
  PinDrive pin_drive(std::string_view device) const;
  // What happened to wired pins until now(), in order.
  std::vector<PinChange> take_pin_changes();
  bool has_pin_changes() const { return !pin_changes_.empty(); }
  // When the first of the frames, or changes of wired pins, waiting to be passed
  // on was sent (kNever: none is).
  Time next_send() const {
    return std::min(outbox_.empty() ? kNever : outbox_.front().at,
                    pin_changes_.empty() ? kNever : pin_changes_.front().at);
  }

  // ── Snapshots ───────────────────────────────────────────────────────
  // Only if its CPU can.  Restore into a machine made from the same spec.
  bool can_save() const { return cpu_->can_save(); }
  std::vector<uint8_t> save();
  void restore(std::span<const uint8_t> saved);

  // ── Firmware side (costar.h, via abi.cpp) ───────────────────────────
  // Every call from firmware passes through here first.  Too many at one
  // instant stop the CPU as stalled: a `stall` record, then as costar_cpu_stop().
  void count_call();
  void trace(const char* label, uint32_t value);
  void log(std::string_view text);
  [[noreturn]] void stop(int status);
  // Busy for `blocks` basic blocks at this machine's speed.
  void cpu_work(uint32_t blocks);
  int dev_irq(int dev);
  int chan_send(int dev, std::span<const uint8_t> frame, uint32_t flags = 0);
  int chan_recv(int dev, std::span<uint8_t> buffer, uint32_t& flags);
  uint32_t chan_medium(int dev) const;
  uint32_t reg_read(int dev, uint32_t reg);
  void reg_write(int dev, uint32_t reg, uint32_t value);
  size_t mem_size(int dev);
  int mem_read(int dev, uint32_t offset, std::span<uint8_t> buffer);
  int mem_write(int dev, uint32_t offset, std::span<const uint8_t> data);
  int mem_erase(int dev, uint32_t offset, size_t length);

 private:
  struct Waiting {
    Time at;
    int dev;
    Frame frame;
    uint32_t flags = 0;
  };

  void boot();
  // Lose power: the CPU, the image's RAM, running watchdogs, and frames
  // queued on channels, which are recorded as dropped after `why`.
  void shut_down(TraceRecord why);
  void watchdog_write(int dev, uint32_t reg, uint32_t value);
  void raise_irq_of(int dev);
  // A frame that comes ("rx") or goes ("tx"), with what its flags say.
  void record_frame(Time at, const char* label, int dev, const Frame& frame, uint32_t flags);
  // Tell the CAN buses and USB cables that it is on that its controllers are as new.
  void leave_media(bool plain);
  void record_overrun(const ThreadStack& thread);
  // A GPIO wire may be on this register, or on the pins that it drives.
  // Whether the register says what the device's pins do to GPIO wires, or is itself
  // on one.
  bool drives_pins(int dev, uint32_t reg) const;
  bool drives_wires(int dev, uint32_t reg) const;
  void note_register(Time at, int dev, uint32_t reg, uint32_t value);
  void note_pins(Time at, int dev, const PinDrive& drive);
  void add_pin_change(PinChange change);
  PinDrive drive_by_registers(int dev) const;
  bool pins_by_registers(int dev) const { return devices_.at(dev).pins == 0; }
  void note_failure();
  std::optional<std::span<uint8_t>> memory_range(int dev, uint32_t offset, size_t length);
  CpuMemory& cpu_memory();
  void state(target::StateIo& io);

  // What a CPU that runs ahead did, at its own time.
  struct Effects final : Outside {
    explicit Effects(Machine& machine) : machine(machine) {}
    void send(Time at, std::string_view device, Frame frame) override { send_flagged(at, device, std::move(frame), 0); }
    void send_flagged(Time at, std::string_view device, Frame frame, uint32_t flags) override;
    void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) override;
    void drive_pins(Time at, std::string_view device, const PinDrive& drive) override;
    bool pins_wired(std::string_view device) const override {
      return machine.wired_.contains(machine.devices_.find(device));
    }
    uint32_t medium_of(std::string_view device) const override { return machine.chan_medium(machine.devices_.find(device)); }
    void trace(Time at, std::string_view label, uint32_t value, std::string text) override;
    void log(Time at, std::string_view text) override;
    Machine& machine;
  };

  uint32_t id_;
  std::string name_;
  const Time& now_;
  Trace& trace_;
  Touched& touched_;
  Devices devices_{{}};
  std::vector<Waiting> outbox_;  // by time
  // What a GPIO wire is on, of a device: some of its registers, or its pins.
  struct Wired {
    uint32_t pins = 0;
    uint32_t outputs = 0;
    std::set<uint32_t> registers;
  };
  std::map<int, Wired> wired_;           // by device handle
  struct Medium {
    uint32_t kind;
    bool joins_by_itself;
    bool shows_packets;
  };
  std::map<int, Medium> media_;          // by device handle
  std::map<int, PinDrive> pin_drives_;   // each GPIO port's, as last said or written
  std::vector<PinChange> pin_changes_;   // of wired ones, by time
  bool powered_ = false;      // the CPU is on
  bool has_supply_ = false;   // it may be off nonetheless: held in reset
  bool in_reset_ = false;     // the reset pin is low
  uint64_t stall_limit_ = kDefaultStallLimit;
  Time calls_at_ = 0;  // the instant `calls_` counts at
  uint64_t calls_ = 0;
  std::vector<Time> stalls_;
  std::vector<StackOverrun> overruns_;
  std::vector<CpuFailure> failures_;
  bool failure_noted_ = false;  // since power-on
  uint64_t block_ps_ = kDefaultBlockPs;
  uint64_t work_ps_ = 0;  // charged work not yet a whole nanosecond
  std::map<int, Time> watchdogs_;  // running watchdogs (device handle) and their deadlines
  std::optional<std::filesystem::path> image_file_;
  Effects effects_{*this};
  std::unique_ptr<Cpu> cpu_;
  FiberCpu* fibers_ = nullptr;  // cpu_, if it is one
};

}  // namespace costar
