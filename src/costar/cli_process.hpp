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
  bool killed = false;                    // from outside: at its limit, or by a system out of memory
};

// Runs pieces of work side by side, each in a process of its own.  Where a
// process can be split in two, that is a fork() of this one.  On Windows it is
// this program started again with the same arguments, which finds in
// given_work() which piece it is there for, and does it with do_given_work().
class ProcessPool {
 public:
  using Work = std::function<void(const std::function<void(std::string_view)>& send)>;

  // Without `isolated`, work runs in this process, during start(): for a
  // debugger, which would not follow it into another.
  explicit ProcessPool(bool isolated);
  ~ProcessPool();
  ProcessPool(const ProcessPool&) = delete;
  ProcessPool& operator=(const ProcessPool&) = delete;

  // Start `work`.  What it sends is its result's report.  If it is still
  // running after `limit`, it is killed.  Throws std::system_error if there
  // can't be another process now.
  void start(size_t id, std::optional<std::chrono::milliseconds> limit, const Work& work);
  // Pieces started that wait() hasn't returned.
  size_t size() const { return running_.size() + finished_.size(); }
  // The next to finish.
  WorkResult wait();

  // The piece that this process was started for, if it was.
  static std::optional<size_t> given_work();
  // Do it, and end this process.
  [[noreturn]] static void do_given_work(const Work& work);

 private:
  struct Child;

  bool isolated_;
  std::vector<std::unique_ptr<Child>> running_;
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
