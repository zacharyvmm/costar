#include "costar/cli_report.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <format>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include "costar/cli_run.hpp"
#include "costar/diff.hpp"
#include "costar/os.hpp"

namespace costar::cli {

namespace fs = std::filesystem;

namespace {

// Hunks of a golden trace's diff that `test` prints, and lines per hunk.
constexpr DiffOptions kGoldenDiff{.max_hunks = 5, .max_hunk_lines = 40};

std::string read_file(const fs::path& file) {
  std::ifstream in(file, std::ios::binary);
  std::string text;
  if (in && fs::is_regular_file(file)) text.assign(std::istreambuf_iterator<char>(in), {});
  if (!in || in.bad() || !fs::is_regular_file(file)) throw std::runtime_error("cannot read " + file.string());
  return text;
}

// `text`, each line indented by `indent`.
std::string indented(std::string_view text, std::string_view indent) {
  std::string out;
  while (!text.empty()) {
    const size_t end = std::min(text.find('\n'), text.size());
    out += indent;
    out += text.substr(0, end);
    out += '\n';
    text.remove_prefix(std::min(end + 1, text.size()));
  }
  return out;
}

std::vector<std::string> machine_names(const Scenario& scenario) {
  std::vector<std::string> names;
  for (const MachineSpec& machine : scenario.machines) names.push_back(machine.name);
  return names;
}

// One message per machine whose firmware stalled.
std::vector<std::string> stall_failures(const Scenario& scenario, const std::vector<Stall>& stalls) {
  std::vector<std::string> out;
  for (const Stall& s : stalls) {
    out.push_back("machine " + scenario.machines.at(s.machine).name + " stalled at " + std::to_string(s.at) +
                  " ns: its firmware made more than " + std::to_string(scenario.stall_limit.value_or(kDefaultStallLimit)) +
                  " costar calls without letting time pass (a busy loop? build it with INSTRUMENT, or call "
                  "costar_cpu_poll() in the loop; or raise stall_limit)");
  }
  return out;
}

// One message per machine costar couldn't go on with.
std::vector<std::string> cpu_failures(const Scenario& scenario, const std::vector<CpuFailure>& failures) {
  std::vector<std::string> out;
  for (const CpuFailure& f : failures) {
    out.push_back("machine " + scenario.machines.at(f.machine).name + " failed at " + std::to_string(f.at) + " ns: " + f.why);
  }
  return out;
}

// One message per thread that overran its stack.
std::vector<std::string> stack_failures(const Scenario& scenario, const std::vector<StackOverrun>& overruns) {
  std::vector<std::string> out;
  for (const StackOverrun& o : overruns) {
    out.push_back("machine " + scenario.machines.at(o.machine).name + ": thread '" + o.thread.name +
                  "' overran its stack at " + std::to_string(o.at) + " ns: it used " +
                  std::to_string(o.thread.used) + " bytes, more than the " + std::to_string(o.thread.limit) +
                  " allowed for its " + std::to_string(o.thread.declared) +
                  "-byte stack (give it a bigger stack, or raise stack_check's allowance if only host frames are "
                  "bigger)");
  }
  return out;
}

// Characters safe in a directory name; the rest become '_'.
std::string file_name(std::string_view name) {
  std::string out;
  for (const char c : name) out += std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '.' ? c : '_';
  return out.empty() || out == "." || out == ".." ? "_" + out : out;
}

}  // namespace

// ── Why a run failed ──────────────────────────────────────────────────

std::vector<std::string> run_failures(const Scenario& scenario, const Run& run) {
  std::vector<std::string> failed = stall_failures(scenario, run.stalls);
  std::ranges::move(stack_failures(scenario, run.overruns), std::back_inserter(failed));
  std::ranges::move(cpu_failures(scenario, run.cpu_failures), std::back_inserter(failed));
  std::ranges::move(check_expectations(scenario, run.trace), std::back_inserter(failed));
  return failed;
}

std::string timeout_message(std::chrono::seconds budget) {
  return "timed out after " + std::to_string(budget.count()) +
         " s of wall-clock time (firmware in a busy loop that makes no costar calls? build it with INSTRUMENT, "
         "or call costar_cpu_poll() in the loop)";
}

std::string stack_report(const Scenario& scenario, uint32_t machine, const ThreadStack& thread) {
  std::string out = "machine " + scenario.machines.at(machine).name + ", thread '" + thread.name +
                    "': " + std::to_string(thread.used) + " bytes of stack used";
  if (thread.limit != 0) out += ", " + std::to_string(thread.limit) + " allowed";
  out += thread.declared != 0 ? " (" + std::to_string(thread.declared) + " declared)" : " (size unknown)";
  return out;
}

GoldenCheck check_golden(const Scenario& scenario, const Trace& trace, bool full_diff) {
  GoldenCheck check;
  if (!scenario.expected_trace) return check;
  const std::string& actual = check.actual.emplace(trace.format(scenario.golden_filter));
  std::string expected;
  try {
    expected = read_file(*scenario.expected_trace);
  } catch (const std::exception& error) {
    check.problem = check.headline = error.what();
    return check;
  }
  const Diff diff = diff_lines(expected, actual, kGoldenDiff);
  if (diff.empty()) return check;
  const std::string header = scenario.expected_trace->string() + ": the trace differs (- golden, + actual):\n";
  check.problem = header + indented(diff.text(), "    ");
  check.problem.pop_back();  // the caller ends the line
  check.headline = header + (diff.hunks.empty() ? diff.text() : diff.hunks.front());
  check.headline.pop_back();
  if (full_diff) check.full_diff = diff_lines(expected, actual).text();
  return check;
}

// ── Writing ───────────────────────────────────────────────────────────

void write_file(const fs::path& file, const std::string& content) {
  Output out(file);
  out.append(content);
  out.commit();
}

void say(int fd, std::string_view text) noexcept { os::write_all(fd, text); }

Output::Output(std::optional<fs::path> file) : file_(std::move(file)), fd_(kStandardOutput) {
  if (!file_) return;
  temporary_ = file_->string() + ".XXXXXX";
  fd_ = os::create_unique_file(temporary_);
  if (fd_ < 0) throw std::runtime_error("cannot write " + file_->string());
  ok_ = os::allow_usual_access(fd_);
}

Output::~Output() {
  if (!file_ || committed_) return;
  os::close_file(fd_);
  std::error_code error;
  fs::remove(temporary_, error);
}

void Output::sync() {
  const std::lock_guard lock(mutex_);
  flush();
}

void Output::commit(std::string_view last) {
  if (try_commit(last)) return;
  throw std::runtime_error(file_ ? "cannot write " + file_->string() : "cannot write to standard output");
}

bool Output::try_commit(std::string_view last) noexcept {
  const std::lock_guard lock(mutex_);
  if (committed_) return ok_;
  committed_ = true;
  buffer_ += last;
  flush();
  return finish();
}

bool Output::finish() noexcept {
  if (!file_) return ok_;
  ok_ = os::close_file(fd_) && ok_;
  std::error_code error;
  if (ok_) fs::rename(temporary_, *file_, error);
  if (!ok_ || error) {
    fs::remove(temporary_, error);
    ok_ = false;
  }
  return ok_;
}

void Output::flush() noexcept {
  ok_ = ok_ && os::write_all(fd_, buffer_);
  buffer_.clear();
}

TraceOutputs::TraceOutputs(const Scenario& scenario, TraceFilter filter, TraceFormat format, bool trace,
                           std::optional<fs::path> trace_file, std::optional<fs::path> perfetto_file,
                           std::optional<fs::path> pcap_file)
    : filter_(std::move(filter)),
      names_(machine_names(scenario)),
      format_(format),
      several_((filter_.machines.empty() ? names_.size() : filter_.machines.size()) > 1),
      perfetto_(scenario.name, names_) {
  if (trace) trace_.emplace(std::move(trace_file));
  if (perfetto_file) {
    perfetto_file_.emplace(std::move(perfetto_file));
    perfetto_file_->append(perfetto_.begin());
  }
  if (pcap_file) {
    capture_.emplace(scenario);
    pcap_file_.emplace(std::move(pcap_file));
    pcap_file_->append(capture_->begin());
  }
}

void TraceOutputs::record(const TraceRecord& r) {
  if (capture_) pcap_file_->append(capture_->packet(r));
  if (!filter_.keeps(r)) return;
  // A console may stay silent when the firmware is stuck in a fault handler.
  if ((!trace_ || format_ == TraceFormat::Console) && r.label == "fault" && r.text) {
    say(kStandardError, std::format("costar: {} at {} ns: {}\n", names_.at(r.machine), r.at, *r.text));
  }
  if (trace_) {
    switch (format_) {
      case TraceFormat::Text: trace_->append_with([&](std::string& out) { lines_.add(r, out); }); break;
      case TraceFormat::JsonLines: trace_->append(format_json(r, names_.at(r.machine)) + '\n'); break;
      case TraceFormat::Console:
        if (r.label != "log" || !r.text) break;
        trace_->append((several_ ? names_.at(r.machine) + ": " : "") + *r.text + '\n');
        trace_->sync();
        break;
    }
  }
  if (perfetto_file_) perfetto_file_->append(perfetto_.event(r));
}

void TraceOutputs::commit() {
  if (trace_) trace_->commit();
  if (perfetto_file_) perfetto_file_->commit(PerfettoTrace::end());
  if (pcap_file_) pcap_file_->commit();
}

void TraceOutputs::try_commit() noexcept {
  if (trace_) trace_->try_commit();
  if (perfetto_file_) perfetto_file_->try_commit(PerfettoTrace::end());
  if (pcap_file_) pcap_file_->try_commit();
}

void TraceOutputs::sync() {
  if (trace_) trace_->sync();
  if (perfetto_file_) perfetto_file_->sync();
  if (pcap_file_) pcap_file_->sync();
}

// ── Recording the host ────────────────────────────────────────────────

namespace {

std::string toml_string(std::string_view text) {
  std::string out = "\"";
  for (const char c : text) {
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out + '"';
}

}  // namespace

HostRecording::HostRecording(fs::path file, const Scenario& scenario, const std::vector<Override>& overrides)
    : file_(std::move(file)), scenario_(scenario), overrides_(overrides) {}

void HostRecording::add(Time at, const Endpoint& endpoint, const Frame& frame) {
  std::string hex;
  for (const uint8_t byte : frame) hex += std::format("{:02x}", byte);
  const std::string target = scenario_.machines.at(endpoint.machine).name + "." + endpoint.device;
  arrivals_.push_back({at, std::format("\n[[input]]\nat_ns = {}\ntarget = {}\ndeliver_hex = \"{}\"\n", at,
                                       toml_string(target), hex)});
}

void HostRecording::write(const Run& run) {
  const fs::path golden = golden_of(file_);
  std::string text = "# Recorded by costar run --record: what came from the host, as inputs.\n";
  text += "extends = " + toml_string(fs::relative(scenario_.file, fs::absolute(file_).parent_path()).generic_string()) + '\n';
  if (!overrides_.empty()) {
    text += "set = [";
    for (size_t i = 0; i < overrides_.size(); ++i) text += (i == 0 ? "" : ", ") + toml_string(overrides_[i].text());
    text += "]\n";
  }
  text += std::format("name = {}\nduration_ns = {}\nbridge = []\nsweep = []\n", toml_string(scenario_.name + " (recorded)"), run.end);
  text += "\n[expect]\ntrace = " + toml_string(golden.filename().string()) + '\n';
  for (const Arrival& arrival : arrivals_) {
    if (arrival.at <= run.end) text += arrival.text;
  }
  write_file(golden, run.trace.format(scenario_.golden_filter));
  write_file(file_, text);
}

// The scenario's name, made safe and cut to kArtifactNameMax characters (a
// file name has at most 255 bytes), then a hash of its file's canonical path
// and its whole name.  Scenarios whose names look alike once made safe or cut
// ("a/b", "a?b"), or share a name in different files, never share a directory,
// so neither removes the other's artifacts (in one run, or in ctest processes
// running side by side).
fs::path artifact_dir(const fs::path& root, const Scenario& scenario) {
  constexpr size_t kArtifactNameMax = 64;
  std::error_code error;
  fs::path canonical = fs::weakly_canonical(fs::absolute(scenario.file), error);
  if (error) canonical = fs::absolute(scenario.file);
  uint64_t hash = 0xcbf29ce484222325;  // FNV-1a
  for (const std::string& part : {canonical.string(), std::string(1, '\0'), scenario.name}) {
    for (const char c : part) hash = (hash ^ static_cast<unsigned char>(c)) * 0x100000001b3;
  }
  return root / std::format("{}-{:012x}", file_name(scenario.name).substr(0, kArtifactNameMax),
                            hash & 0xffff'ffff'ffff);
}

Artifacts::Artifacts(fs::path dir, const Scenario& scenario, bool keep_passing)
    : dir_(std::move(dir)),
      scenario_(scenario.name),
      file_(scenario.file.string()),
      keep_passing_(keep_passing),
      names_(machine_names(scenario)),
      perfetto_format_(scenario.name, names_) {
  std::error_code error;
  fs::remove_all(dir_, error);  // this scenario's, from a previous run
  fs::create_directories(dir_);
  trace_.emplace(dir_ / "trace.txt");
  perfetto_.emplace(dir_ / "trace.json");
  perfetto_->append(perfetto_format_.begin());
}

Artifacts::~Artifacts() {
  if (committed_) return;
  // A passing scenario's: the outputs delete their own files first.
  trace_.reset();
  perfetto_.reset();
  consoles_.clear();
  std::error_code error;
  fs::remove_all(dir_, error);
}

void Artifacts::record(const TraceRecord& r) {
  const std::lock_guard lock(mutex_);
  ++records_;
  trace_->append_with([&](std::string& out) { lines_.add(r, out); });
  perfetto_->append(perfetto_format_.event(r));
  if (r.label == "log" && r.text) {
    std::unique_ptr<Output>& console = consoles_[r.machine];
    if (!console) console = std::make_unique<Output>(dir_ / (file_name(names_.at(r.machine)) + ".console.txt"));
    console->append(*r.text + '\n');
  }
}

void Artifacts::finish(const std::vector<std::string>& problems, const Run& run, const GoldenCheck& golden,
                       const std::string& state) {
  const std::lock_guard lock(mutex_);
  const bool failed = !problems.empty();
  if (!failed && !keep_passing_) return;
  commit(failed ? "FAIL" : "PASS", problems,
         std::format("virtual time: {} ns\nrecords: {} (trace.txt)\n", run.end, run.trace.records().size()) + state);
  if (golden.actual) write_file(dir_ / "actual.trace", *golden.actual);
  if (!golden.full_diff.empty()) write_file(dir_ / "diff.txt", golden.full_diff);
}

void Artifacts::abandon(std::string_view result, const std::vector<std::string>& problems) noexcept {
  const std::lock_guard lock(mutex_);
  try {
    commit(result, problems, std::format("records so far: {} (trace.txt)\n", records_));
  } catch (...) {
    // Leave what could be written.
  }
}

void Artifacts::commit(std::string_view result, const std::vector<std::string>& problems, const std::string& more) {
  committed_ = true;
  perfetto_->append(PerfettoTrace::end());
  trace_->try_commit();
  perfetto_->try_commit();
  for (auto& [machine, console] : consoles_) console->try_commit();
  Output summary(dir_ / "summary.txt");
  summary.append(std::format("scenario: {}\nfile: {}\nresult: {}\n", scenario_, file_, result));
  for (const std::string& problem : problems) summary.append(indented(problem, "  ").replace(0, 2, "- "));
  summary.append(more);
  summary.try_commit();
}

// ── JUnit ─────────────────────────────────────────────────────────────

std::string junit_xml(const std::vector<Result>& results, double seconds) {
  const auto count = [&](Result::Status status) {
    return std::ranges::count(results, status, &Result::status);
  };
  std::string xml = std::format(
      "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
      "<testsuites name=\"costar\" tests=\"{0}\" failures=\"{1}\" skipped=\"{2}\" time=\"{3:.3f}\">\n"
      "  <testsuite name=\"costar test\" tests=\"{0}\" failures=\"{1}\" errors=\"0\" skipped=\"{2}\" time=\"{3:.3f}\">\n",
      results.size(), count(Result::Status::Fail), count(Result::Status::Skip), seconds);
  for (const Result& r : results) {
    const std::string directory = r.file.parent_path().string();
    xml += std::format("    <testcase classname=\"{}\" name=\"{}\" file=\"{}\" time=\"{:.3f}\"",
                       xml_escaped(directory.empty() ? "." : directory, true), xml_escaped(r.name, true),
                       xml_escaped(r.file.string(), true), r.seconds);
    switch (r.status) {
      case Result::Status::Pass: xml += "/>\n"; break;
      case Result::Status::Skip:
        xml += std::format(">\n      <skipped message=\"{}\"/>\n    </testcase>\n",
                           xml_escaped(r.problems.empty() ? "" : r.problems.front(), true));
        break;
      case Result::Status::Fail: {
        std::string body;
        for (const std::string& problem : r.problems) body += problem + '\n';
        xml += std::format(">\n      <failure message=\"{}\">{}</failure>\n    </testcase>\n",
                           xml_escaped(r.headline, true), xml_escaped(body, false));
        break;
      }
    }
  }
  xml += "  </testsuite>\n</testsuites>\n";
  return xml;
}

}  // namespace costar::cli
