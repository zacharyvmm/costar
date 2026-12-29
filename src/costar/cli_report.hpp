#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "costar/fiber_cpu.hpp"
#include "costar/pcap.hpp"
#include "costar/scenario.hpp"
#include "costar/trace.hpp"

// What the `costar` command makes of a run: why it failed, the golden check,
// and what it writes (the trace as it goes, CI artifacts, a JUnit report).
// Internal to cli.cpp.
namespace costar::cli {

struct Run;  // cli_run.hpp

// Every frame from the host's bridges and console (`costar run --record`), as a
// scenario that repeats the run without them: it extends the one that ran, has
// the frames as inputs, and expects the trace that the run had, which is written
// next to it.
class HostRecording {
 public:
  HostRecording(std::filesystem::path file, const Scenario& scenario, const std::vector<Override>& overrides);

  void add(Time at, const Endpoint& endpoint, const Frame& frame);
  // Where the trace of a recording in `file` goes.
  static std::filesystem::path golden_of(std::filesystem::path file) { return file.replace_extension(".trace"); }

  // The run ended.  Writes both files.
  void write(const Run& run);

 private:
  std::filesystem::path file_;
  const Scenario& scenario_;
  std::vector<Override> overrides_;
  struct Arrival {
    Time at;
    std::string text;  // its [[input]]
  };
  std::vector<Arrival> arrivals_;
};

// ── Why a run failed ──────────────────────────────────────────────────

// One message per stall, stack overrun, failed machine and failed
// expectation.
std::vector<std::string> run_failures(const Scenario& scenario, const Run& run);

std::string timeout_message(std::chrono::seconds budget);

// "machine m, thread t: 1840 bytes of stack used, 12288 allowed (2048 declared)"
std::string stack_report(const Scenario& scenario, uint32_t machine, const ThreadStack& thread);

// A scenario's trace against its golden file.
struct GoldenCheck {
  std::optional<std::string> actual = {};  // what the golden would be; none: the scenario has no golden
  std::string problem = {};                // "" if it matches; else the first hunks of a unified diff
  std::string headline = {};               // the problem, up to the end of its first hunk
  std::string full_diff = {};              // every hunk, when asked for
};

GoldenCheck check_golden(const Scenario& scenario, const Trace& trace, bool full_diff);

// ── Writing ───────────────────────────────────────────────────────────

// Replace `file`'s content, all at once: a failure leaves it as it was.
void write_file(const std::filesystem::path& file, const std::string& content);
constexpr int kStandardOutput = 1;
constexpr int kStandardError = 2;

// Write all of `text` to `fd`, from any thread, without the C++ streams.
void say(int fd, std::string_view text) noexcept;

// Text for standard output, or for a file.  A file is written through a new
// sibling file of our own (never an existing one), renamed into place by
// commit(): a failed write leaves the old file as it was.  Text is written as
// it comes, in blocks, so the timeout watchdog's thread can commit what a
// hung run has written so far.
class Output {
 public:
  explicit Output(std::optional<std::filesystem::path> file);
  ~Output();
  Output(const Output&) = delete;
  Output& operator=(const Output&) = delete;

  void append(std::string_view text) {
    append_with([text](std::string& out) { out += text; });
  }
  // What `write` adds to the string it is given.
  template <class Write>
  void append_with(Write write) {
    const std::lock_guard lock(mutex_);
    write(buffer_);
    if (buffer_.size() >= kBlock) flush();
  }
  // Write out what has been appended so far.
  void sync();
  // Write out the rest, and `last` after it; a file is renamed into place.
  void commit(std::string_view last = {});
  bool try_commit(std::string_view last = {}) noexcept;

 private:
  static constexpr size_t kBlock = 64 * 1024;

  // A file is closed and renamed into place.
  bool finish() noexcept;
  void flush() noexcept;

  std::optional<std::filesystem::path> file_;
  std::string temporary_;
  int fd_;
  bool ok_ = true;
  bool committed_ = false;
  std::mutex mutex_;
  std::string buffer_;
};

// How `run` writes the trace (--format): costar's text, JSON lines, or only
// the console text (`log` records) as a console shows it.
enum class TraceFormat { Text, JsonLines, Console };

// Where `run` writes the trace as it goes, filtered: text, JSON lines or
// console text on standard output or in a `trace_file`, and a Perfetto file.  A
// packet capture has every frame, whatever the filter.
// Without `trace`, only the Perfetto file (a console has standard output).
// Console text is each `log` record's text, after "<machine>: " if the filter
// keeps several machines, written out line by line.
class TraceOutputs {
 public:
  TraceOutputs(const Scenario& scenario, TraceFilter filter, TraceFormat format, bool trace,
               std::optional<std::filesystem::path> trace_file, std::optional<std::filesystem::path> perfetto_file,
               std::optional<std::filesystem::path> pcap_file);

  void record(const TraceRecord& r);
  // Everything is written, and files are renamed into place.
  void commit();
  // What there is so far (a failed or timed-out run), from any thread.
  void try_commit() noexcept;
  // Write out what has been recorded so far (before a debugger break).
  void sync();

 private:
  TraceFilter filter_;
  std::vector<std::string> names_;
  TraceFormat format_;
  bool several_;  // machines whose console text is shown
  TraceLines lines_ = {};
  PerfettoTrace perfetto_;
  std::optional<Output> trace_;
  std::optional<Output> perfetto_file_;
  std::optional<PacketCapture> capture_;  // of every wire, whatever the filter
  std::optional<Output> pcap_file_;
};

// Where a scenario's artifacts go: <root>/<scenario>-<hash>.
std::filesystem::path artifact_dir(const std::filesystem::path& root, const Scenario& scenario);

// What a scenario leaves behind for CI (--artifacts), in its artifact_dir():
//   trace.txt               the whole trace (text), and trace.json (Perfetto)
//   <machine>.console.txt   each machine's console text (its log records)
//   actual.trace            what the golden trace would be (with its filter)
//   diff.txt                the whole golden diff
//   state.costar            a failure's world at its end (saved_state.hpp), if it has snapshots
//   summary.txt             the result, why it failed, and how to open the state
// Traces are written as the run goes, so a run that times out or crashes
// leaves what it had (abandon()).  A passing scenario leaves nothing unless
// every one should.
class Artifacts {
 public:
  Artifacts(std::filesystem::path dir, const Scenario& scenario, bool keep_passing);
  ~Artifacts();
  Artifacts(const Artifacts&) = delete;
  Artifacts& operator=(const Artifacts&) = delete;

  const std::filesystem::path& dir() const { return dir_; }

  void record(const TraceRecord& r);
  // The run is over: keep everything if it failed (or all are kept).
  // `state`: a line about the state that was saved.
  void finish(const std::vector<std::string>& problems, const Run& run, const GoldenCheck& golden,
              const std::string& state = {});
  // The run timed out or crashed: keep what there is, from another thread.
  // `result` and `problems` are for summary.txt.
  void abandon(std::string_view result, const std::vector<std::string>& problems) noexcept;

 private:
  void commit(std::string_view result, const std::vector<std::string>& problems, const std::string& more);

  std::filesystem::path dir_;
  std::string scenario_, file_;
  bool keep_passing_;
  std::vector<std::string> names_;
  PerfettoTrace perfetto_format_;
  TraceLines lines_ = {};
  std::mutex mutex_;
  std::optional<Output> trace_;
  std::optional<Output> perfetto_;
  std::map<uint32_t, std::unique_ptr<Output>> consoles_;
  uint64_t records_ = 0;
  bool committed_ = false;
};

// A scenario's outcome, for its line of output and the JUnit report.
struct Result {
  enum class Status { Pass, Fail, Skip };
  std::string name;
  std::filesystem::path file;
  Status status;
  std::vector<std::string> problems = {};  // Fail: why; Skip: why
  std::string headline = {};               // Fail: the first problem, shortly
  double seconds = 0;
};

// The JUnit report of a run that took `seconds`: one <testsuite>, with a
// <testcase> per result.
std::string junit_xml(const std::vector<Result>& results, double seconds);

}  // namespace costar::cli
