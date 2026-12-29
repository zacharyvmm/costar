#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "costar/cpu.hpp"
#include "costar/target/board.hpp"
#include "costar/target/bus.hpp"
#include "costar/target/core.hpp"
#include "costar/target/elf.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/translate/translation.hpp"
#include "costar/target/unmodelled.hpp"
#include "costar/time.hpp"

namespace costar::target {

using costar::Outside;

// Has stops of its own in the firmware (hooks.hpp), besides a debugger's.
class StopHandler {
 public:
  // The core has stopped at a breakpoint or a watchpoint.  Whether it goes on at
  // once: it doesn't where a debugger has one too.
  virtual bool goes_on() = 0;
  // The core is to run on from such a stop.  As goes_on(), for what was left to do before that.
  virtual bool resumes() { return true; }
  // The core stands still, after that or for whatever other reason.
  virtual void stands() = 0;

 protected:
  ~StopHandler() = default;
};

// A chip built from a BoardSpec, running a target ELF: core, bus, peripherals,
// and the clock they share.
//
// It runs ahead of the world up to a horizon, on its own clock.  Everything
// inside it happens at an exact time: a peripheral's deadline falls between
// two instructions, whatever slices it is run in.
class System final : private Chip, private ExceptionObserver {
 public:
  System(const BoardSpec& board, const ElfImage& firmware, Outside& outside, Time now = 0,
         const Catalog& types = catalog());
  ~System();

  // ── Running ─────────────────────────────────────────────────────────
  enum class Stop {
    Horizon,     // time reached the horizon
    Sent,        // a frame was sent during the last instruction: others may answer it
    Breakpoint,  // the core is about to execute an instruction with one
    Stopped,     // firmware ended, or did what a model can't
    Asleep,      // run_awake() only: nothing happens before the horizon by itself
    Paused,      // at pause_at()
  };
  // Run until `horizon` at the latest.  An instruction that starts before the
  // horizon is executed, so now() may end up less than one cycle after it.
  Stop run(Time horizon);
  // As run(), but time stays where the core went to sleep if nothing wakes it
  // before `horizon`: the outside may still wake it earlier.
  Stop run_awake(Time horizon);
  // Stop when cycles() is `cycle`, though the horizon is later: above 1 GHz
  // several pass in one nanosecond.  It holds until it is called again.
  static constexpr uint64_t kNoPause = UINT64_MAX;
  void pause_at(uint64_t cycle) { pause_at_ = cycle; }
  Time now() const override;
  // `cycles` earlier: no further back than the clock's last change.
  Time before_now(uint64_t cycles) const { return time_at(core_->cycles() - cycles); }
  // Cycles that have passed since this system was made.  The core's own count
  // starts again with every reset.
  uint64_t cycles() const { return cycles_before_reset_ + core_->cycles(); }
  // When something will happen by itself: now() if the core is awake, else
  // the next deadline or core timer (kNever: only the outside can wake it).
  Time next_event() const;
  bool stopped() const { return status_.has_value(); }
  // The status firmware ended with; nullopt while running.
  std::optional<int> status() const { return status_; }
  // When it stopped, and why if a model couldn't do what firmware asked
  // (empty: firmware ended itself).
  Time stopped_at() const { return stopped_at_; }
  const std::string& failure() const { return failure_; }

  // The outside acts at now() (run to that time first).
  void receive(std::string_view device, Frame frame, uint32_t flags = 0);
  bool joins_medium(std::string_view device) const { return owner_of(device).joins_medium(); }
  void input(std::string_view device, uint32_t reg, uint32_t value);
  // Chip reset: cores and peripherals, not memory contents.
  void reset();
  // The reset pin.  While it is low, only time passes.
  void hold_in_reset(bool held);

  // Go on with translated code once there is some.  It changes nothing but the
  // speed.  nullptr: keep to the interpreter.
  void use(std::shared_ptr<translate::Translation> translation) { translation_ = std::move(translation); }

  // ── Stops and observers ─────────────────────────────────────────────
  // A debugger's, and those of the StopHandler: an address can have both.
  enum class StopOf : uint8_t { Debugger = 1, Handler = 2 };
  void set_breakpoint(uint32_t address, bool on, StopOf whose = StopOf::Debugger);
  // False: this core has no watchpoints.
  bool set_watchpoint(uint32_t address, uint32_t size, Core::Watch kind, bool on, StopOf whose = StopOf::Debugger);
  // Whether the debugger has one for where the core has stopped.
  bool debugger_stops() const;
  void handle_stops(StopHandler* handler) { stop_handler_ = handler; }
  // Tell `observer`, among others, about exceptions and sleep.
  void observe_exceptions(ExceptionObserver& observer, bool on);
  // Whether a DMA controller, not the core, makes the access that a peripheral sees.
  bool in_dma() const { return in_dma_; }
  Chip& chip() { return *this; }

  // ── Parts ───────────────────────────────────────────────────────────
  Core& core() { return *core_; }
  const Core& core() const { return *core_; }
  Bus& bus() { return bus_; }
  const ElfImage& firmware() const { return firmware_; }
  Peripheral* find(std::string_view name) override;
  // Cycles until the core executes something: 0 if it does now.
  uint64_t idle_cycles() const { return held_ ? UINT64_MAX : core_->idle_cycles(); }
  // Every peripheral's devices, in board order.
  std::vector<DeviceSpec> devices() const;

  // Everything that changes at run time: a snapshot of the machine.
  std::vector<uint8_t> save();
  void restore(std::span<const uint8_t> snapshot);

 private:
  struct Part {
    std::unique_ptr<Peripheral> peripheral;
    Time deadline = kNever;
  };

  // Chip, for the peripherals and the core.
  void set_irq(unsigned line, bool level) override { core_->set_irq(line, level); }
  void schedule(Peripheral& peripheral, Time at) override;
  bool dma_read(uint32_t address, std::span<uint8_t> to) override;
  bool dma_write(uint32_t address, std::span<const uint8_t> from) override;
  bool program(uint32_t address, std::span<const uint8_t> bytes) override { return bus_.load(address, bytes); }
  void map_alias(uint32_t base, uint32_t target, uint32_t size) override { bus_.map_alias(base, target, size); }
  uint64_t serial() const override { return serial_; }
  void set_core_clock(uint64_t hz) override;
  void request_reset() override;
  void send(std::string_view device, Frame frame) override { send_flagged(device, std::move(frame), 0); }
  void send_flagged(std::string_view device, Frame frame, uint32_t flags) override;
  void set_output(std::string_view device, uint32_t reg, uint32_t value) override;
  void drive_pins(std::string_view device, const PinDrive& drive) override;
  uint32_t medium_of(std::string_view device) const override { return outside_.medium_of(device); }
  void trace(std::string_view label, uint32_t value, std::string text) override;
  void log(std::string_view text) override;
  void stop(int status) override;
  void unsupported(std::string message) override;

  void pended(uint32_t number) override;
  void entered(uint32_t number, uint32_t handler) override;
  void returned() override;
  void slept(uint64_t cycles) override;

  void run_core(uint64_t budget);
  void run_deadlines();
  void find_next_deadline();
  Time time_at(uint64_t cycles) const;
  uint64_t cycles_until(Time at) const;  // rounded up: the first cycle not before `at`
  void rebase();
  Peripheral& owner_of(std::string_view device) const;
  void state(StateIo& io);

  Outside& outside_;
  const uint64_t serial_;
  ElfImage firmware_;
  Bus bus_;
  UnmodelledRegisters unmodelled_;
  std::vector<Part> parts_;  // in board order
  std::unique_ptr<Core> core_;
  std::shared_ptr<translate::Translation> translation_;  // until the core has it

  struct Watched {
    uint32_t address, size;
    Core::Watch kind;
    auto operator<=>(const Watched&) const = default;
  };
  // By whom they are set: StopOf bits.  The core has each once, while anyone does.
  std::map<uint32_t, uint8_t> breakpoints_;
  std::map<Watched, uint8_t> watches_;
  StopHandler* stop_handler_ = nullptr;
  std::vector<ExceptionObserver*> exception_observers_;
  bool in_dma_ = false;

  // Cycle `base_cycles_` starts at `base_time_`, and cycles take 1/hz_ s.
  uint64_t hz_;
  uint64_t base_cycles_ = 0;
  Time base_time_;
  uint64_t cycles_before_reset_ = 0;
  uint64_t pause_at_ = kNoPause;  // in cycles()
  Time next_deadline_ = kNever;
  bool sent_ = false;
  bool stands_ = false;  // at a breakpoint that a debugger wants, before its instruction
  bool reset_requested_ = false;
  bool held_ = false;  // in reset
  std::optional<int> status_;
  Time stopped_at_ = 0;
  std::string failure_;
};

// The devices the peripherals of a board built from `board` will show, in
// board order, without building it.
std::vector<DeviceSpec> board_devices(const BoardSpec& board, const Catalog& types = catalog());

}  // namespace costar::target
