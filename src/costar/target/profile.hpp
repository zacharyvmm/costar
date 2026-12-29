#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <ostream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "costar/target/calls.hpp"
#include "costar/target/coverage.hpp"
#include "costar/target/system.hpp"
#include "costar/target/threads.hpp"
#include "costar/time.hpp"

namespace costar::target {

// Slices of time on named tracks, as trace events in JSON, which Perfetto and
// chrome://tracing show.  A machine is a process there, and a track a thread.
class Timeline {
 public:
  using Write = std::function<void(std::string_view)>;
  explicit Timeline(Write write) : write_(std::move(write)) { write_("{\"displayTimeUnit\":\"ns\",\"traceEvents\":["); }

  void name_machine(uint32_t machine, std::string_view name);
  void name_track(uint32_t machine, uint32_t track, std::string_view name);
  void slice(uint32_t machine, uint32_t track, std::string_view name, Time from, Time to);
  void finish() { write_("\n]}\n"); }

 private:
  void event(const std::string& text);
  Write write_;
  bool first_ = true;
};

// Where a machine's time goes: by function, by call stack, by thread and by
// interrupt.  It sees every instruction, so the times are exact, to the
// nanosecond; and it follows the stack at every call and return, so it needs no
// frame pointers or unwind tables.
//
//  - A call is an instruction that leaves a return address, and it ends where
//    execution comes to that address with the stack pointer it began with.
//  - Another jump out of a function is a tail call: the new function takes the
//    old one's place.
//  - Each interrupt has a stack of its own, and so does each thread of an RTOS
//    that Threads knows.
//
// With several cores there is one for each.
class Profile final : public InstructionObserver, public ExceptionObserver {
 public:
  struct Settings {
    Time from = 0, until = kNever;  // what counts
    Time shortest = 1000;           // calls shorter than this aren't on the timeline
  };
  // `timeline` (nullptr: none) and the others outlive this.  `core`: which of the board's.
  Profile(const Firmware& firmware, const BoardSpec& board, std::string machine, const Settings& settings,
          Timeline* timeline = nullptr, uint32_t machine_id = 0, size_t core = 0);
  ~Profile() { let_go(); }
  Profile(const Profile&) = delete;
  Profile& operator=(const Profile&) = delete;

  // `system` is about to run; it was observed until now.  detach() it before it goes.
  void attach(System& system);
  void detach();

  void executed(uint32_t pc, uint32_t next) override {
    if (!windowed_ || in_window()) {
      ++instructions_;
      counts_.executed(pc, next);
    }
    if (next - pc <= 4 && function_->has(next) && !check_thread_) return;
    transfer(pc, next);
  }
  void pended(uint32_t number) override;
  void entered(uint32_t number, uint32_t handler) override;
  void returned() override;
  void slept(uint64_t cycles) override;
  void held() override { charge(), end_run(); }
  void released() override;

  // "machine;thread;main;work 1234": each call stack, and the nanoseconds in its
  // last function itself.  Time asleep isn't there.  With several cores:
  // "machine;core1;thread;...".
  void write_folded(std::ostream& out) const;
  // Tables for people.
  void write_report(std::ostream& out) const;

 private:
  void let_go();  // of the system: it tells this nothing more

  struct Function {
    std::string name;
    uint32_t begin = 0, size = 0;
    uint16_t module = 0;
    bool has(uint32_t address) const { return address - begin < size; }
  };
  struct Node {  // of the tree of calls
    const Function* function;  // nullptr: a thread or an interrupt, whose `name` this has
    std::string name;
    uint32_t parent;
    Time self = 0;
    uint64_t instructions = 0, calls = 0;
    std::map<const Function*, uint32_t> callees = {};
  };
  struct Frame {
    uint32_t node;
    uint32_t return_to, stack;  // where it was called from, with the stack pointer there
    Time began;
  };
  struct Context {
    uint32_t root = 0;   // its node
    uint32_t track = 0;  // on the timeline
    std::vector<Frame> frames = {};
    uint32_t exception = 0;  // an interrupt's
    Time began = 0, self = 0;
  };
  struct Handled {  // one exception number
    uint64_t times = 0;
    Time self = 0, longest = 0;
    uint64_t waits = 0;  // whose start is known
    Time waited = 0, longest_wait = 0, shortest_wait = kNever;
  };

  Time now() const { return system_->core_time(core_); }
  bool in_window() const { return now() > settings_.from && now() <= settings_.until; }
  void transfer(uint32_t pc, uint32_t next);
  bool is_call(uint32_t pc) const;
  void enter(uint32_t function, uint32_t return_to, uint32_t stack);
  void leave();
  // The last function of the current stack becomes the one at `address`.
  void replace(uint32_t address);
  Context begin(uint32_t root, uint32_t track, uint32_t address);
  void start();  // at the reset vector, or wherever the core is now
  void stood_still(Time from, std::string_view how);
  bool returns(const Context& context, uint32_t next, uint32_t stack) const;
  // The thread that the firmware says is running; false: still the same.
  bool follow_thread(uint32_t next, bool starts = false);
  void finish_return();
  void end_interrupt();
  void end_context(Context& context);

  // Everything up to now belongs to the current function.
  void charge();
  Time counted(Time from, Time to) const;
  void select(Context& context);
  void end_run();

  const Function* function_at(uint32_t address);
  uint32_t node_of(uint32_t parent, const Function* function);
  uint32_t root_named(const std::string& name);
  std::string thread_name(uint32_t thread) const;
  uint32_t reg(size_t index) const { return static_cast<uint32_t>(system_->core(core_).read_register(index)); }
  void name_track(uint32_t track, const std::string& name);
  void slice(uint32_t track, std::string_view name, Time from, Time to, bool always = false);

  const Firmware& firmware_;
  const BoardSpec& board_;
  const size_t core_;
  const std::string core_name_;  // empty: it is the only one
  const std::string machine_;
  const Settings settings_;
  const bool windowed_;
  Timeline* const timeline_;
  const uint32_t machine_id_;
  const uint32_t first_track_;  // on the timeline: each core has its own
  const Calls calls_;
  const Threads rtos_;

  System* system_ = nullptr;
  std::map<uint32_t, std::unique_ptr<Function>> functions_;  // by address
  std::unordered_map<uint32_t, const Function*> others_;     // code outside of functions, by address
  Function unknown_{.name = "[unknown]"};
  std::vector<Node> nodes_;
  std::map<std::string, uint32_t> roots_;
  std::map<uint32_t, Context> threads_;  // by the RTOS's address for them; 0: there is none yet
  std::map<uint32_t, uint16_t> modules_;  // of threads: whose RTOS
  uint32_t thread_ = 0;                  // the one that runs, below any interrupts
  std::vector<Context> interrupts_;      // the innermost last
  Context* context_ = nullptr;           // what runs
  const Function* function_ = &unknown_;  // its last frame's
  bool check_thread_ = false;
  bool returning_ = false;               // from the innermost interrupt
  std::map<uint32_t, Time> pended_;  // since when, by exception
  std::map<uint32_t, Handled> handled_;
  std::map<uint32_t, uint32_t> tracks_;  // of threads
  Time last_ = 0;                        // charged up to there
  uint64_t instructions_ = 0, charged_instructions_ = 0;
  Time asleep_ = 0, ran_ = 0;
  Time run_began_ = 0;  // when context_ was last selected
  Coverage counts_;     // for instructions by class
};

}  // namespace costar::target
