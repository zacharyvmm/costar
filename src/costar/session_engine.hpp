#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "costar/debug.hpp"
#include "costar/debug_types.hpp"
#include "costar/scenario.hpp"
#include "costar/session.hpp"
#include "costar/time.hpp"
#include "costar/trace.hpp"
#include "costar/world.hpp"

namespace costar {

struct SavedState;  // saved_state.hpp
namespace cli {
class FirmwareObservers;  // cli_firmware.hpp
}

// What a session's world is built from, by it and by its clones.
struct SessionSetup {
  Scenario scenario;
  PlantFactories plants;
  bool debuggable = false;  // list the world for debuggers (DebugEntry)
  // Where the session starts, instead of when the power comes on.
  std::shared_ptr<const SavedState> state = {};
};

// What a Session drives: its world, with the history to go back and branch.
// One thread calls it.  There are two: LocalEngine keeps the world in this
// process, and ForkedEngine in processes of its own (forked_engine.hpp), which
// can be split to keep points of a run that has no snapshots.  Their results
// are the same.
class SessionEngine {
 public:
  virtual ~SessionEngine() = default;

  virtual SessionStatus status() = 0;
  // Start a run, or stop one: run_slice() goes on while status().running.
  virtual void start(const RunGoal& goal) = 0;
  virtual void pause() = 0;
  // Advance the run by a slice.  A real-time slice is due once the wall clock
  // reaches its end: if it hasn't, returns how long to wait.
  virtual std::chrono::nanoseconds run_slice() = 0;
  // Append the records made since the last call.  True: the trace was rewound
  // first, and these are all of it.
  virtual bool take_trace(std::vector<TraceRecord>& records) = 0;

  virtual void input(Input input) = 0;
  virtual Frame read_variable(uint32_t machine, const std::string& name, uint64_t offset, size_t size) = 0;
  virtual FoundVariable find_variable(uint32_t machine, const std::string& expression) = 0;
  virtual std::vector<CpuRegister> read_registers(uint32_t machine) = 0;
  virtual std::optional<target::TargetCpu::Call> read_call(uint32_t machine) = 0;
  virtual Snapshot inspect() = 0;
  // Until the profile stops, the session can't go back.
  virtual void start_profile(const ProfileSpec& profile) = 0;
  virtual void stop_profile() = 0;

  // This point of the run, for a file.  Throws std::invalid_argument if the
  // world has no snapshots.
  virtual SavedState saved_state() = 0;

  virtual void seek(Time time) = 0;
  virtual uint64_t save_point() = 0;
  virtual void restore_point(uint64_t point) = 0;
  // Makes an engine at this one's exact point in the run as it is now.  To be
  // called once, on the thread that will drive the copy.
  using Maker = std::function<std::unique_ptr<SessionEngine>()>;
  virtual Maker clone() = 0;
};

// A world in this process.
class LocalEngine : public SessionEngine {
 public:
  explicit LocalEngine(std::shared_ptr<const SessionSetup> setup);
  ~LocalEngine() override;

  SessionStatus status() override;
  void start(const RunGoal& goal) override;
  void pause() override { running_ = false; }
  std::chrono::nanoseconds run_slice() override;
  bool take_trace(std::vector<TraceRecord>& records) override;
  void input(Input input) override;
  Frame read_variable(uint32_t machine, const std::string& name, uint64_t offset, size_t size) override;
  FoundVariable find_variable(uint32_t machine, const std::string& expression) override;
  std::vector<CpuRegister> read_registers(uint32_t machine) override;
  std::optional<target::TargetCpu::Call> read_call(uint32_t machine) override;
  Snapshot inspect() override;
  void start_profile(const ProfileSpec& profile) override;
  void stop_profile() override;
  SavedState saved_state() override;
  void seek(Time time) override;
  uint64_t save_point() override;
  void restore_point(uint64_t point) override;
  Maker clone() override;

  // ── For engines in other processes (forked_engine.hpp) ──────────────
  // An input, and the point in the run it was submitted at.  Time alone is not
  // enough: steps at one instant can come before and after a submission.
  struct RecordedInput {
    Input input;
    Position submitted_at;
    uint64_t id = 0;  // never used again, in any branch of the run
    // A seek went back to before it took effect.  It keeps its place, because
    // keyframes know inputs by their number.
    bool dropped = false;
  };
  // A point of the run: everything due by `time`, or exactly `position`.
  struct Target {
    Time time = 0;
    std::optional<Position> position = {};
    bool at_symbol = false;

    // Whether a run that is at `here` still comes to it.  The time of a stop is before that stop.
    bool follows(const Position& here) const {
      if (position) return here.leads_to(*position);
      return here.now < time || (here.now == time && !here.stop);
    }
  };
  // What leads to a point, but for what this process keeps to get there sooner.
  struct Past {
    struct Point {
      std::vector<RecordedInput> inputs;
      Target target;
    };
    std::vector<RecordedInput> inputs = {};  // in submission order
    std::vector<Point> points = {};          // save_point()s
    uint64_t next_input = 0;                 // the next id
  };
  Position position() const { return world_->position(); }
  size_t input_count() const;
  Past past() const;
  // The same, after a seek to `time`; or for restore_point().
  Past past_until(Time time) const;
  // Where a seek to `time` goes.
  Target target_at(Time time) const;
  Past past_of(uint64_t point, Target& target) const;
  // Go on in this very world to `target`: `past` begins with this one's.
  void go_on(Past past, const Target& target);
  // Go there in a new one.
  void go_to(Past past, const Target& target);
  // This process was split, and this half is another session's from now on.
  void branch();

 private:
  struct Keyframe;
  struct History;
  // An exact point of the run, and what leads there.
  struct Point;

  // Make `history` this engine's, replayed from its last keyframe.  Then run
  // through everything due by `time`, or exactly to `position` if given.  On
  // failure, nothing changes.
  void replay(History history, Time time, std::optional<Position> position = std::nullopt);
  void arrived();
  Point here();
  void go_to(const Point& point);
  static void submit(World& world, const RecordedInput& input);
  void set_past(Past past, const Target& target);
  void check_still_there(uint32_t machine) const;
  void keep_keyframe();
  std::chrono::nanoseconds advance();
  // Whether a record that the run should stop at was made since the last look.
  bool matched();
  bool run_events_until(Time until);
  // The variable `name` as the debug information of the machine's firmware has it.
  std::optional<DebugTypes::Variable> typed_variable(uint32_t machine, const std::string& name);

  const std::shared_ptr<const SessionSetup> setup_;
  std::unique_ptr<World> world_;
  std::unique_ptr<cli::FirmwareObservers> profile_;
  std::optional<DebugEntry> listed_;  // the world, for debuggers; after it: unlisted first
  std::unique_ptr<History> history_;
  std::vector<Point> points_;  // save_point()s
  uint64_t next_input_ = 0;
  std::map<std::filesystem::path, std::unique_ptr<DebugTypes>> types_;  // each firmware's, once needed
  bool running_ = false;
  RunGoal goal_;
  std::optional<uint64_t> stop_address_;  // goal_.stop_at's
  size_t checked_ = 0;                    // trace records looked at for goal_.stop_on
  bool at_symbol_ = false;
  uint64_t hits_ = 0;  // of goal_.stop_at, in this run
  // Real time: virtual time `virtual_start_` corresponds to `wall_start_`.
  std::chrono::steady_clock::time_point wall_start_;
  Time virtual_start_ = 0;
  std::string error_;  // set if the simulation failed
  size_t taken_ = 0;   // trace records that take_trace() gave
  bool rewound_ = false;
};

}  // namespace costar
