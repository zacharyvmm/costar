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

#include "costar/scenario.hpp"
#include "costar/time.hpp"
#include "costar/trace.hpp"
#include "costar/world.hpp"

namespace costar {

struct SessionStatus {
  Time now = 0;
  bool running = false;
  bool realtime = false;
  Time run_until = 0;
  size_t trace_length = 0;
  std::string error = {};  // why the simulation stopped, if it failed
  bool at_symbol = false;  // stopped where run_to() asked, and still there
};

// What a session's world looks like at one instant.
struct DeviceSnapshot {
  std::string name;
  DeviceKind kind;
  int irq;                                  // -1: none
  size_t queued_frames = 0;                   // Channel
  std::map<uint32_t, uint32_t> registers = {};  // Registers
  Frame memory = {};                          // Memory
};

struct MachineSnapshot {
  uint32_t id;
  std::string name;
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

  bool matches(const TraceRecord& record) const;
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
  ~Session();  // close()s
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;

  const std::string& name() const { return scenario_.name; }
  const Scenario& scenario() const { return scenario_; }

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
  // Rebuild and replay to `time`.  Recorded inputs after `time` are dropped.
  // Replay queues each input at the point of the run (World::position()) it
  // was submitted at, so it lands in the same place among the world's own
  // events as it did the first time.  If everything in the world can be saved
  // (target binaries and passive machines; not images built for the host),
  // the replay starts from the last keyframe before `time`, with the same
  // result.  Sessions with host bridges can't seek: host traffic is not
  // recorded.
  SessionStatus seek(Time time);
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

 private:
  struct State;
  struct RecordedInput;
  struct Keyframe;
  struct History;
  using Command = std::function<void(State&)>;

  // Run `f` on the session's thread and return its result.
  template <class F>
  auto call(F f) -> decltype(f(std::declval<State&>()));

  void loop(std::promise<void> built);
  // Make `history` the session's, replayed from its last keyframe.  Then run
  // through everything due by `time`, or exactly to `position` if given.  On
  // failure, nothing changes.
  void replay(State& state, History history, Time time, std::optional<Position> position = std::nullopt);
  static void keep_keyframe(State& state);
  std::chrono::nanoseconds run_slice(State& state);
  void publish(const State& state);
  // If the session isn't running, answer stopped() callers.
  void answer_waiters(State& state);
  SessionStatus status_of(const State& state) const;

  const Scenario scenario_;
  const PlantFactories plants_;
  const bool debuggable_;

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
