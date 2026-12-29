#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "costar/cpu.hpp"
#include "costar/debug_types.hpp"
#include "costar/scenario.hpp"
#include "costar/time.hpp"
#include "costar/trace.hpp"
#include "costar/world.hpp"

namespace costar {

class SessionEngine;
struct SessionSetup;

struct SessionStatus {
  Time now = 0;
  bool running = false;
  bool realtime = false;
  Time run_until = 0;
  size_t trace_length = 0;
  std::string error = {};  // why the simulation stopped, if it failed
  bool at_symbol = false;  // stopped where run_to() asked, and still there
  uint64_t symbol_hits = 0;  // how often the last run_to() came to its symbol
  uint64_t inputs = 0;  // that it was ever given: never less than before
};

// What a session's world looks like at one instant.
struct DeviceSnapshot {
  std::string name;
  DeviceKind kind;
  int irq;                                  // -1: none
  size_t queued_frames = 0;                   // Channel
  std::map<uint32_t, uint32_t> registers = {};  // Registers
  Frame memory = {};                          // Memory
  uint32_t pins = 0, first_pin_register = 0;  // as DeviceSpec's
};

struct MachineSnapshot {
  uint32_t id;
  std::string name;
  std::string firmware;   // "target" (a target binary), "host" (an image built for the host) or "" (none)
  std::string cpu_state;  // "awake", "halted", "busy", "stopped" (by firmware) or "off" (powered off)
  std::vector<DeviceSnapshot> devices;
  std::vector<ThreadStack> threads = {};  // live threads, in creation order, with their stack use
  std::optional<std::string> failure = {};  // why costar couldn't go on with its firmware
};

struct Snapshot {
  Time now;
  std::vector<MachineSnapshot> machines;
};

// Trace records a run stops at (see Session::run): each field that is set
// must match.
struct TraceMatch {
  std::optional<uint32_t> machine = std::nullopt;
  std::optional<std::string> label = std::nullopt;
  std::optional<uint32_t> value = std::nullopt;
  // Of a frame (tx, rx), a drop, or a register written (reg, set): its device.
  std::optional<std::string> device = std::nullopt;
  std::optional<uint32_t> reg = std::nullopt;  // the register written
  Frame contains = {};  // bytes somewhere in the frame, or in the text of another record (log)

  bool matches(const TraceRecord& record) const;
};

// Stop before `machine` executes `symbol` (or an address, "0x8000100") for the
// `hits`-th time.  Only for a machine that runs a target binary.
struct SymbolStop {
  uint32_t machine;
  std::string symbol;
  uint64_t hits = 1;
};

// How far a session runs.
struct RunGoal {
  Time until = kNever;
  bool realtime = false;
  std::vector<TraceMatch> stop_on = {};  // any of them
  std::optional<SymbolStop> stop_at = {};
};

// Where an expression such as "settings.offsets[1].x" leads in a firmware's
// memory, and the type of what is there.
struct FoundVariable {
  std::string name;  // for read_variable() and WriteVariable: a variable, or an address
  uint64_t offset = 0;
  uint64_t address = 0;  // 0: not the same in every run (an image built for the host)
  uint64_t size = 0;     // 0: unknown
  unsigned bit_offset = 0, bit_size = 0;  // of a bit field; size 0: it is none
  std::vector<FlatType> types = {};       // its own first; none: no debug information
};

// One interactive simulation, for a remote client.
//
// A session is an actor: its own thread builds and owns the World, and every
// public method is a command that thread runs between slices of simulation.
// Nothing else ever touches the World.
//
// Inputs are recorded with the virtual time they take effect, so the history
// is deterministic: seek(t) rebuilds the world and replays to `t`.
class Session {
 public:
  // Builds the world on the session's thread.  Throws what building throws.
  // With `debuggable`, the session's world is listed for debuggers
  // (DebugEntry) while it lives, and so are its clones'.
  Session(Scenario scenario, PlantFactories plants, bool debuggable = false);
  // One that drives an engine made elsewhere (ForkServer::engine()): its thread
  // makes it.
  using EngineMaker = std::function<std::unique_ptr<SessionEngine>()>;
  Session(std::shared_ptr<const SessionSetup> setup, EngineMaker make_engine = {});
  ~Session();  // close()s
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;

  const std::string& name() const;
  const Scenario& scenario() const;

  // Run toward `until` in the background (until pause() or `until`).  In
  // real time, virtual time keeps pace with the wall clock and host bridges
  // are served; otherwise the session runs as fast as it can.  With
  // `stop_on`, the run also stops at the end of the step (the instant) that
  // records a matching trace record, so a client sees it at a point that
  // doesn't depend on wall-clock timing.  A matching record from a host
  // bridge (a frame arriving, in real time) stops it at once, at that
  // record's instant.  With target binaries, whose instructions are not
  // steps, it stops at the end of the quantum (World::set_quantum()) that has
  // the record.
  SessionStatus run(const RunGoal& goal);
  SessionStatus run(Time until, bool realtime = false, std::optional<TraceMatch> stop_on = std::nullopt);
  // Run until `machine` is about to execute `symbol` (or an address,
  // "0x8000100"), or until `until`; status().at_symbol then tells which.
  // Only for a machine that runs a target binary.  Running again from there
  // goes on past it.
  SessionStatus run_to(uint32_t machine, const std::string& symbol, Time until = kNever);
  // Ready once the session isn't running: at once if it isn't now, or else
  // when the run stops (at its target, paused, out of things to happen,
  // failed, or at its `stop_on` record), with the status then.  Its trace is
  // published by then.  Throws from get() if the session closes first.
  std::future<SessionStatus> stopped();
  SessionStatus pause();
  // Apply an input at `input.at`, or now if that is in the past.
  SessionStatus input(Input input);
  // A variable of a machine's firmware as it is now: `size` bytes (0: all of
  // it) at `offset` in the symbol `name`, or at an address ("0x20000000").
  // To change one, input() a WriteVariable.
  Frame read_variable(uint32_t machine, const std::string& name, uint64_t offset = 0, size_t size = 0);
  // Where an expression leads now, and the type there, from the firmware's debug
  // information.  Throws std::invalid_argument if it leads nowhere.
  FoundVariable find_variable(uint32_t machine, const std::string& expression);
  // The CPU's registers, by GDB's names for them.  Only of a machine that runs a
  // target binary, and is on.  To change one, input() a WriteCpuRegister.
  std::vector<CpuRegister> read_registers(uint32_t machine);
  // What the function that the machine is about to start was called with; nullopt:
  // none is.  Then input() a ReturnFromCall to have it left out.
  std::optional<target::TargetCpu::Call> read_call(uint32_t machine);
  // Where the time of the machines that run target binaries goes from here on, in
  // these files once stop_profile() is called (ProfileSpec).  Until then, the
  // session can't go back.
  void start_profile(ProfileSpec profile);
  void stop_profile();
  // Rebuild and replay to `time`.  Recorded inputs after `time` are dropped.
  // Replay queues each input at the point of the run (World::position()) it
  // was submitted at, so it lands in the same place among the world's own
  // events as it did the first time.  If everything in the world can be saved
  // (target binaries and passive machines; not images built for the host),
  // the replay starts from the last keyframe before `time`, with the same
  // result.  Sessions with host bridges can't seek: host traffic is not
  // recorded.
  SessionStatus seek(Time time);
  // This point of the run in a file, for SessionSetup::state in another process
  // (saved_state.hpp).  Throws if something in the world can't be saved, as
  // above.
  void save_state(const std::filesystem::path& file);
  // Remember this exact point of the run (its time and step), to go back to as
  // often as wanted, with what was submitted since undone.  As seek() otherwise.
  // A clone has none of its original's points.
  uint64_t save_point();
  SessionStatus restore_point(uint64_t point);
  // A new, paused session with this one's scenario and history, at this
  // one's exact point in the run (its time and step): a branch to try
  // something else from here.  Its trace and devices are the same, and so
  // are its pending events, inputs not yet applied included.  Sessions with
  // host bridges can't be cloned.
  std::unique_ptr<Session> clone();
  SessionStatus status();
  Snapshot inspect();
  // Stop the session's thread for good.  Pending calls are answered; later
  // ones throw.  Idempotent; safe while other threads hold the session.
  void close();

  // A reader's position in the trace.  A seek rewinds the trace; readers
  // that started before it must start again.
  struct TraceCursor {
    size_t next = 0;
    std::optional<uint64_t> rewinds = std::nullopt;  // set on first use
  };

  // New trace records at the cursor, waiting up to `timeout` for some (an
  // empty result means none arrived).  Returns nullopt if a seek rewound the
  // trace since the cursor's first use, or the session is closing.
  std::optional<std::vector<TraceRecord>> wait_trace(TraceCursor& cursor, std::chrono::milliseconds timeout);

  // Trace records from `from`, at most `most` of them.
  struct TracePart {
    std::vector<TraceRecord> records;
    size_t length;     // of the whole trace
    uint64_t rewinds;  // how often it was rewound: a part of another count is of another trace
  };
  TracePart read_trace(size_t from, size_t most);

 private:
  struct State;
  using Command = std::function<void(State&)>;

  // Run `f` on the session's thread and return its result.
  template <class F>
  auto call(F f) -> decltype(f(std::declval<State&>()));

  void loop(const EngineMaker& make_engine, std::promise<void> built);
  void check_can_go_back(const char* what) const;
  void publish(State& state);
  // If the session isn't running, answer stopped() callers.
  void answer_waiters(State& state);

  const std::shared_ptr<const SessionSetup> setup_;

  std::mutex mutex_;  // guards the members below
  std::condition_variable commands_ready_;
  std::condition_variable trace_grew_;
  std::vector<Command> commands_;
  bool closing_ = false;
  std::vector<TraceRecord> published_;  // the world's trace, as of the last command or slice
  uint64_t rewinds_ = 0;

  std::mutex join_mutex_;  // close() may run on several threads
  std::thread thread_;     // last: started after everything above exists
};

}  // namespace costar
