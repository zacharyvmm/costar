#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// Processes for `costar test`: each scenario runs in one of its own, so what
// firmware does to its process (crash, hang, leave state in the host's libc)
// ends with that scenario.  Everything that depends on how the host starts
// processes and reports their end is here.  Internal to cli.cpp.
namespace costar::cli {

// How a piece of work ended, and what it left.
struct WorkResult {
  size_t id = 0;
  std::string report = {};                // what it sent, all of it if `ended` is empty
  std::string out = {}, err = {};         // its standard output and error; in this process, they went there
  std::optional<std::string> ended = {};  // "crashed with SIGSEGV (Segmentation fault)"; none: it returned
  double seconds = 0;
};

// Runs pieces of work side by side, each in a process of its own (fork()).
class ProcessPool {
 public:
  using Work = std::function<void(const std::function<void(std::string_view)>& send)>;

  // Without `isolated`, work runs in this process, during start(): for a
  // debugger, which would not follow it into another, and for hosts where a
  // process can't be split in two.
  explicit ProcessPool(bool isolated) : isolated_(isolated) {}
  ~ProcessPool();
  ProcessPool(const ProcessPool&) = delete;
  ProcessPool& operator=(const ProcessPool&) = delete;

  // Start `work`.  What it sends is its result's report.  If it is still
  // running after `limit`, it is killed.
  void start(size_t id, std::optional<std::chrono::milliseconds> limit, const Work& work);
  // Pieces started that wait() hasn't returned.
  size_t size() const { return running_.size() + finished_.size(); }
  // The next to finish.
  WorkResult wait();

 private:
  using Clock = std::chrono::steady_clock;

  struct Pipe {
    int fd = -1;  // the end this process reads; -1 once everything is read
    std::string text = {};
  };
  struct Child {
    size_t id;
    int pid;
    Pipe report, out, err;
    Clock::time_point started;
    std::optional<Clock::time_point> deadline;
    bool overdue = false;  // killed at its deadline
  };

  [[noreturn]] void run_child(const Work& work, int report, int out, int err);
  WorkResult finish(Child& child, int status);

  bool isolated_;
  std::vector<Child> running_;
  std::vector<WorkResult> finished_;
};

// While it lasts, `save` runs when a signal (or a sanitizer's finding) is
// about to end this process, to keep what a crashed run has so far.  `how` is
// as in WorkResult::ended.  It runs
// on a thread of its own, for at most two seconds: what the crashed thread
// was in the middle of may never end.
class CrashGuard {
 public:
  explicit CrashGuard(std::function<void(const std::string& how)> save);
  ~CrashGuard();
  CrashGuard(const CrashGuard&) = delete;
  CrashGuard& operator=(const CrashGuard&) = delete;

 private:
  struct State;
  std::unique_ptr<State> state_;
};

}  // namespace costar::cli
