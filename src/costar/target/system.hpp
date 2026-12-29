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
#include "costar/target/sharing.hpp"
#include "costar/target/translate/translation.hpp"
#include "costar/target/unmodelled.hpp"
#include "costar/time.hpp"

namespace costar::target {

using costar::Outside;

// Has stops of its own in the firmware (hooks.hpp), besides a debugger's.
class StopHandler {
 public:
  // Core `core` has stopped at a breakpoint or a watchpoint.  Whether it goes on
  // at once: it doesn't where a debugger has one too.
  virtual bool goes_on(size_t core) = 0;
  // It is to run on from such a stop.  As goes_on(), for what was left to do before that.
  virtual bool resumes(size_t core) { return (void)core, true; }
  // No core is inside an instruction, after that or for whatever other reason.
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
//
// A chip may have several cores (cores.cpp).  They run on one thread, one
// after the other, and the order in which they see each other's doings is a
// function of virtual time only.  With a quantum of 1 ns the instructions of
// all cores are executed in the order of the times they start at, and in board
// order at the same time.  A longer quantum lets a core run on by itself up to
// the next multiple of it, as long as it uses nothing that another core uses:
// accesses to peripherals and to shared memory still happen in exact order, with
// two exceptions, which don't depend on slices or translation either:
//   - what reaches a core that is awake from outside of it (an interrupt or
//     event that another core, or a peripheral it has just started, causes) does
//     so when the quantum ends;
//   - a core that asks for memory that another core has had for itself waits
//     until then.
class System final : private Chip {
 public:
  // `kept`: what memories hold instead of the firmware's own contents, by name.
  using Contents = std::map<std::string, std::vector<uint8_t>, std::less<>>;
  System(const BoardSpec& board, const ElfImage& firmware, Outside& outside, Time now = 0,
         const Catalog& types = catalog(), const Contents& kept = {});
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
  // `cycles` earlier than core_time(): no further back than the clock's last change.
  Time before_now(uint64_t cycles, size_t core = 0) const { return time_at(clock_of(core), lanes_[core].core->cycles() - cycles); }
  // Cycles that have passed since this system was made.  The core's own count
  // starts again with every reset.
  // With several cores: those that any of them was awake in, all together.
  uint64_t cycles() const { return several() ? executed_ : cycles_before_reset_ + core_->cycles(); }
  // Of that core, since this system was made, and with several cores only those in
  // which it executed something: an instruction that waits for another core has none.
  uint64_t executed(size_t core) const { return several() ? lanes_[core].executed : cycles(); }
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

  // Memory as the first core sees it, flash included.  Stores by the outside
  // reach the cores as a flash controller's do (Chip::program).
  bool read_memory(uint32_t address, std::span<uint8_t> to) const;
  bool write_memory(uint32_t address, std::span<const uint8_t> from) { return program_for(0, address, from).has_value(); }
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
  void use(std::shared_ptr<translate::Translation> translation);

  // ── Stops and observers ─────────────────────────────────────────────
  // A debugger's, and those of the StopHandler: an address can have both.  They
  // are there for every core.
  enum class StopOf : uint8_t { Debugger = 1, Handler = 2 };
  void set_breakpoint(uint32_t address, bool on, StopOf whose = StopOf::Debugger);
  // False: this core has no watchpoints.
  bool set_watchpoint(uint32_t address, uint32_t size, Core::Watch kind, bool on, StopOf whose = StopOf::Debugger);
  // Whether the debugger has one for where core `core` has stopped.
  bool debugger_stops(size_t core = 0) const;
  void handle_stops(StopHandler* handler) { stop_handler_ = handler; }
  // Cores that stand at a breakpoint go on from there, also those of a snapshot, which
  // would stop once more.
  void pass_breakpoints();
  // Tell `observer`, among others, about a core's exceptions and sleep.
  void observe_exceptions(ExceptionObserver& observer, bool on, size_t core = 0);
  // Whether a DMA controller, not the core, makes the access that a peripheral sees.
  bool in_dma() const { return in_dma_; }
  Chip& chip() { return *this; }

  // ── Parts ───────────────────────────────────────────────────────────
  // The only core, or the first.
  Core& core() { return core(0); }
  const Core& core() const { return core(0); }
  Core& core(size_t index) { return *lanes_[index].core; }
  const Core& core(size_t index) const { return *lanes_[index].core; }
  size_t cores() const { return lanes_.size(); }
  const std::string& core_name(size_t index) const { return lanes_[index].name; }
  // The one that stopped at a breakpoint, or whose instruction comes next.
  size_t present_core() const;
  // The one that executes an instruction, or did last.
  size_t running_core() const { return present_; }
  // That core's own time, which with several is not always now().
  Time core_time(size_t index) const;
  // nullptr: no core has one of that name.
  Bus::Memory* memory(std::string_view name) const;
  bool in_reset(size_t index) const { return lanes_[index].in_reset; }
  // The address space, as core `index` sees it.
  Bus& bus(size_t index = 0) { return *lanes_[index].bus; }
  // While this exists, an access from outside is that core's, for the registers
  // that each core has for itself.  Only between two runs.
  class AsCore {
   public:
    AsCore(System& system, size_t index) : system_(system), before_(system.present_) { system_.select(index); }
    ~AsCore() { system_.select(before_); }
    AsCore(const AsCore&) = delete;
    AsCore& operator=(const AsCore&) = delete;

   private:
    System& system_;
    const size_t before_;
  };
  bool at_breakpoint() const;
  // Whether a core has an instruction to execute at now().
  bool executes() const;
  // Whether a core is awake.
  bool awake() const;
  // Let no core run ahead of another, whatever the quantum: this changes
  // nothing but the speed, and what a stop halfway through an epoch shows.
  void keep_together(bool on) { together_ = on; }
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
  // A core with its view of the chip and its clock.  Cycle `base_cycles`
  // starts at `base_time`, and cycles take 1/hz s.
  struct Clock {
    uint64_t hz;
    uint64_t base_cycles = 0;
    Time base_time = 0;
  };
  // Passes on what a core tells of its exceptions.
  struct Observers final : ExceptionObserver {
    void pended(uint32_t number) override { for (ExceptionObserver* one : all) one->pended(number); }
    void entered(uint32_t number, uint32_t handler) override { for (ExceptionObserver* one : all) one->entered(number, handler); }
    void returned() override { for (ExceptionObserver* one : all) one->returned(); }
    void slept(uint64_t cycles) override { for (ExceptionObserver* one : all) if (!stalls) one->slept(cycles); }
    void held() override { for (ExceptionObserver* one : all) one->held(); }
    void released() override { for (ExceptionObserver* one : all) one->released(); }

    std::vector<ExceptionObserver*> all = {};
    bool stalls = false;  // it stands still in the middle of its work
  };
  struct Lane {
    std::unique_ptr<Core> core;
    Bus* bus;
    std::string name;
    CoreSpec spec;
    std::shared_ptr<translate::Translation> translation = {};
    unsigned translations = 0;  // of Translation::made(), that the core has had
    bool stands = false;  // at a breakpoint that a debugger wants, before its instruction
    // The rest only with several cores.
    Clock clock = {};           // not that of the present one: that is in the System
    uint64_t executed = 0;
    bool in_reset = false;
    bool waits_for_epoch = false;
    std::unique_ptr<Observers> observers = {};
  };
  // What reaches a core from outside of it.
  struct Influence {
    enum class Kind : uint8_t { Irq, Event, Clock, Hold, Release, Alias } kind;
    uint32_t core;
    uint64_t value;  // the line, the clock's frequency, or what the alias shows
    bool level = false;
    uint32_t base = 0, size = 0;  // of the alias
  };
  // What a flash controller wrote while a core may have been ahead, and may
  // have read the old contents.
  struct Programmed {
    uint32_t lane;  // whose addresses these are
    uint32_t address = 0;
    std::vector<uint8_t> bytes = {};
  };
  // What a core did to the outside while it was ahead of another.
  struct Deed {
    enum class Kind : uint8_t { Trace, Log, Stop, Unsupported, Event, Reset } kind;
    uint32_t core = 0;
    Time at = 0;
    uint32_t value = 0;
    std::string label = {}, text = {};
  };
  class PartChip;
  friend class PartChip;

  // Chip, for the peripherals and the core.
  // Of the present core.  Rounded up: the first cycle not before `at`.
  uint64_t cycles_until(Time at) const override {
    return cycles_until(Clock{hz_, base_cycles_, base_time_}, core_->cycles(), at);
  }
  void set_irq(unsigned line, bool level) override;
  void set_irq_of(unsigned core, unsigned line, bool level) override;
  Time dma_waits_until(uint32_t address, uint32_t size, bool write) override {
    return dma_waits_until_for(0, address, size, write);
  }
  const uint8_t* memory_at(uint32_t address, uint32_t size, bool write) const override {
    return memory_for(0, address, size, write);
  }
  unsigned core_count() const override { return static_cast<unsigned>(lanes_.size()); }
  unsigned core_index() const override { return static_cast<unsigned>(present_); }
  void hold_in_reset(unsigned core, bool on) override;
  void signal_event() override;
  void schedule(Peripheral& peripheral, Time at) override;
  Time undisturbed_until() const override;
  void work_beside(const Waiter& waiter) override;
  bool dma_read(uint32_t address, std::span<uint8_t> to) override { return read_for_dma(0, address, to); }
  bool dma_write(uint32_t address, std::span<const uint8_t> from) override { return write_for_dma(0, address, from); }
  std::optional<Time> program(uint32_t address, std::span<const uint8_t> bytes) override {
    return program_for(0, address, bytes);
  }
  void map_alias(uint32_t base, uint32_t target, uint32_t size) override;
  uint64_t serial() const override { return serial_; }
  void set_core_clock(uint64_t hz) override;
  void request_reset() override;
  void send_event() override;
  void send(std::string_view device, Frame frame) override { send_flagged(device, std::move(frame), 0); }
  void send_flagged(std::string_view device, Frame frame, uint32_t flags) override;
  void set_output(std::string_view device, uint32_t reg, uint32_t value) override;
  void drive_pins(std::string_view device, const PinDrive& drive) override;
  uint32_t medium_of(std::string_view device) const override { return outside_.medium_of(device); }
  void trace(std::string_view label, uint32_t value, std::string text) override;
  void log(std::string_view text) override;
  void stop(int status) override;
  void unsupported(std::string message) override;

  Lane& add_core(const CoreSpec& spec, Bus& bus);
  std::vector<unsigned> all_or(const CoreList& cores) const;
  void tell_caches(const Bus& bus, uint32_t address, uint32_t size, bool write);
  // For a peripheral that sees the chip as core `lane` does.
  bool read_for_dma(size_t lane, uint32_t address, std::span<uint8_t> to);
  bool write_for_dma(size_t lane, uint32_t address, std::span<const uint8_t> from);
  const uint8_t* memory_for(size_t lane, uint32_t address, uint32_t size, bool write) const;
  Time dma_waits_until_for(size_t lane, uint32_t address, uint32_t size, bool write);
  std::optional<Time> program_for(size_t lane, uint32_t address, std::span<const uint8_t> bytes);
  // Whether the present core, which has just run, has stopped, and not only for the StopHandler.
  bool stops_here() {
    return (stop_handler_ != nullptr || core_->at_breakpoint()) && comes_to_stop();
  }
  bool comes_to_stop();
  // Before the present core runs on from a stop.  False: it has stopped once more, or the machine has.
  bool resumes() { return !lanes_[present_].stands || leaves_stop(); }
  bool leaves_stop();
  void stands() { if (stop_handler_ != nullptr) stop_handler_->stands(); }
  void run_core(uint64_t budget);
  void run_deadlines();
  void follow_sleep();
  void find_next_deadline();
  Part& part_of(const Peripheral& peripheral);
  Time time_at(uint64_t cycles) const { return time_at(Clock{hz_, base_cycles_, base_time_}, cycles); }
  static Time time_at(const Clock& clock, uint64_t cycles);
  static uint64_t cycles_until(const Clock& clock, uint64_t cycles, Time at);
  void rebase();
  Peripheral& owner_of(std::string_view device) const;
  void state(StateIo& io);

  // ── Several cores (cores.cpp) ───────────────────────────────────────
  bool several() const { return several_; }
  Stop run_several(Time horizon);
  bool run_first(Time horizon);
  bool run_present(Time until, bool in_turn);
  void end_turn();
  void finish_epoch();
  void reset_several();
  void start_cores();
  void select(size_t lane);
  Clock clock_of(size_t lane) const;
  void set_clock(size_t lane, const Clock& clock);
  Time chip_time() const { return running_ ? time_at(core_->cycles()) : reached_; }
  Time next_event_of_several() const;
  bool all_asleep() const;
  bool awake(size_t lane) const { return !lanes_[lane].in_reset && lanes_[lane].core->idle_cycles() == 0; }
  Time due(size_t lane) const;
  size_t first_due() const;
  void bring_up(size_t lane, Time at);
  void hold(size_t lane);
  bool broke(size_t lane) const;
  void begin_epoch(Time from);
  void end_epoch();
  void stall(size_t lane, Time until);
  void influence(const Influence& influence);
  void apply(const Influence& influence);
  bool put_off(Deed deed);
  void do_deed();
  void show_alias(uint32_t lane, uint32_t base, uint32_t target, uint32_t size);
  void store_programmed();
  void show_programmed(uint32_t address, std::span<uint8_t> in) const;
  void state_of_several(StateIo& io);
  void fail(uint32_t pc, std::string failure);
  void has_sent();
  void dma_race(uint32_t address);

  Outside& outside_;
  const uint64_t serial_;
  const bool several_;       // more than one core: asked for each access to the time
  ElfImage firmware_;
  Bus bus_;                  // the first core's view
  UnmodelledRegisters unmodelled_;
  std::vector<Lane> lanes_;  // the cores, in board order
  std::vector<Part> parts_;  // in board order
  Core* core_ = nullptr;     // the present one: that runs, or ran last
  std::shared_ptr<translate::Translation> translation_;  // until the present core has all of it
  uint64_t until_report_ = 0;  // to it: instructions

  struct Watched {
    uint32_t address, size;
    Core::Watch kind;
    auto operator<=>(const Watched&) const = default;
  };
  // By whom they are set: StopOf bits.  The core has each once, while anyone does.
  std::map<uint32_t, uint8_t> breakpoints_;
  std::map<Watched, uint8_t> watches_;
  StopHandler* stop_handler_ = nullptr;
  bool in_dma_ = false;

  // Cycle `base_cycles_` starts at `base_time_`, and cycles take 1/hz_ s.
  uint64_t hz_;
  uint64_t base_cycles_ = 0;
  Time base_time_;
  uint64_t cycles_before_reset_ = 0;
  uint64_t pause_at_ = kNoPause;  // in cycles()
  Time next_deadline_ = kNever;
  Time horizon_ = 0;  // of the present run
  size_t last_scheduled_ = 0;  // in parts_: most often it is the next one, too
  bool sent_ = false;
  Time sent_at_ = 0;   // the first time in a run
  bool reset_requested_ = false;
  bool held_ = false;  // in reset
  bool deeply_asleep_ = false;  // as the peripherals know it
  bool clock_stopped_ = false;
  std::optional<int> status_;
  Time stopped_at_ = 0;
  std::string failure_;

  // With several cores.  While a core runs, `chip_time()` is its time; else it
  // is reached_, before which everything has happened.  run_several() moves that
  // to what comes next, and end_turn() to what ended a core's turn.
  size_t present_ = 0;
  Time quantum_ = 1;
  std::vector<std::unique_ptr<Bus>> other_buses_;
  std::vector<std::unique_ptr<PartChip>> part_chips_;
  std::unique_ptr<Sharing> sharing_;
  uint64_t executed_ = 0;
  Time reached_ = 0;
  Time ran_until_ = 0;       // the furthest that any core has executed: once all sleep, since when
  bool running_ = false;
  bool ahead_ = false;       // the core that runs has overtaken another
  Time epoch_ends_ = kNever;  // kNever: there is none, and no core is ahead
  std::vector<Influence> put_off_;  // until the epoch's end
  std::vector<Programmed> programmed_;  // the same
  std::vector<Influence> own_;      // what the present core did to itself, for after the instruction
  std::vector<Deed> deeds_;         // of cores that were ahead, each core's in order
  // While a debugger looks, no core runs ahead: where the others are at a stop
  // would depend on it.
  bool together_ = false;
};

// The devices the peripherals of a board built from `board` will show, in
// board order, without building it.
std::vector<DeviceSpec> board_devices(const BoardSpec& board, const Catalog& types = catalog());

}  // namespace costar::target
