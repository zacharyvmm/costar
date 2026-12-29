#include "costar/cli.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <chrono>
#include <format>
#include <functional>
#include <iostream>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "costar/cli_firmware.hpp"
#include "costar/cli_process.hpp"
#include "costar/cli_report.hpp"
#include "costar/cli_run.hpp"
#include "costar/debug.hpp"
#include "costar/os.hpp"
#include "costar/target/target_cpu.hpp"
#include "costar/terminal.hpp"

namespace costar::cli {

namespace fs = std::filesystem;

namespace {

constexpr const char* kUsage =
    "usage:\n"
    "  costar run  <scenario.toml> [--images DIR]... [--set KEY=VALUE]... [--until-ms N] [--trace FILE]\n"
    "              [--realtime] [--timeout-s N] [--stacks]\n"
    "              [--console MACHINE.DEVICE] [--format text|jsonl|console] [--perfetto FILE]\n"
    "              [--machine NAME]... [--label LABEL]... [--exclude-label LABEL]...\n"
    "              [--break-at-ms N] [--break-on [MACHINE:]LABEL[=VALUE]]... [--translate off|auto|wait]\n"
    "              [--pcap FILE] [--record FILE]\n"
    "              [--gdb PORT [--gdb-machine NAME]] [--coverage FILE] [--execution-trace FILE]\n"
    "              [--save-state FILE] [--from-state FILE]\n"
    "              [--profile FILE.folded|FILE.json|FILE.txt]... [--profile-from-ms N] [--profile-until-ms N]\n"
    "              [--profile-shortest-us N]\n"
    "              [--log-calls [MACHINE:]PATTERN]... [--log-returns [MACHINE:]PATTERN]...\n"
    "              [--log-accesses [MACHINE:]PERIPHERAL[.REGISTER]]...\n"
    "  costar test <scenario.toml | DIR>... [--images DIR]... [--set KEY=VALUE]... [-j N] [--update]\n"
    "              [--timeout-s N] [--artifacts DIR [--all-artifacts]] [--junit FILE] [--coverage FILE]\n"
    "              [--translate off|auto|wait]\n"
    "  costar translate <scenario.toml | DIR>... [--images DIR]... [--set KEY=VALUE]...\n"
    "--gdb, --coverage, --execution-trace, --profile and --log-... are for machines that run target binaries (ELF\n"
    "files for Arm or RISC-V).  For images built for the host: run costar itself under GDB, with --break-at-ms or --break-on; and\n"
    "build them with COSTAR_COVERAGE for gcov.\n";

// A problem with the command line itself.
struct UsageError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct Options {
  std::string program;  // argv[0], for the commands that reproduce a failure
  std::string command;
  std::vector<fs::path> paths = {};
  std::vector<fs::path> image_dirs = {};
  std::vector<Override> overrides = {};  // --set, in order
  std::optional<target::translate::Mode> translate = {};  // for every target binary; none: what the scenario says
  std::optional<Time> until = {};
  std::optional<fs::path> trace_file = {};
  size_t jobs = os::usable_processors();  // test: scenarios run at once
  bool update = false;
  bool realtime = false;
  bool stacks = false;  // report every thread's stack use at the end
  std::optional<std::chrono::seconds> timeout = {};  // wall-clock budget per scenario
  std::optional<std::string> console = {};           // "machine.device" on standard input and output
  TraceFormat format = TraceFormat::Text;            // --format
  std::optional<fs::path> perfetto_file = {};
  std::vector<std::string> machines = {};  // the trace filter (TraceFilter), by name
  std::vector<std::string> labels = {};
  std::vector<std::string> excluded_labels = {};
  std::optional<fs::path> artifacts_dir = {};  // test: what failing scenarios leave behind
  bool all_artifacts = false;                  // ... and passing ones
  std::optional<fs::path> junit_file = {};
  std::optional<Time> break_at = {};                 // stop in the debugger at this virtual time
  std::vector<std::string> break_on = {};            // ... and at these trace records
  std::optional<uint16_t> gdb_port = {};
  std::optional<std::string> gdb_machine = {};
  std::optional<fs::path> coverage_file = {};         // of target binaries
  std::optional<fs::path> execution_trace_file = {};  // ... each instruction
  std::vector<fs::path> profile_files = {};           // ... where their time goes
  std::optional<Time> profile_from = {}, profile_until = {}, profile_shortest = {};
  std::vector<std::string> log_calls = {}, log_returns = {}, log_accesses = {};  // "[machine:]pattern"
  std::optional<fs::path> pcap_file = {};
  std::optional<fs::path> record_file = {};  // what came from the host, as a scenario
  std::optional<fs::path> save_state = {};   // the world at the end of the run
  std::optional<fs::path> from_state = {};   // where to start
};

// A whole number between `min` and `max`, for `option`.
uint64_t parse_whole(const std::string& text, const std::string& option, uint64_t min, uint64_t max,
                     const char* unit) {
  uint64_t n = 0;
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), n);
  if (error != std::errc() || end != text.data() + text.size() || n < min || n > max) {
    throw UsageError(option + " needs a whole number of " + unit + ", not '" + text + "'");
  }
  return n;
}

Options parse_args(int argc, char** argv) {
  if (argc < 2) throw UsageError("missing command");
  Options options{.program = argv[0], .command = argv[1]};
  bool jobs_given = false;
  for (int i = 2; i < argc; ++i) {
    const std::string arg = argv[i];
    auto value = [&]() -> std::string {
      if (++i >= argc) throw UsageError(arg + " needs a value");
      return argv[i];
    };
    if (arg == "--images") {
      options.image_dirs.emplace_back(value());
    } else if (arg == "--set") {
      try {
        options.overrides.push_back(parse_override(value()));
      } catch (const std::invalid_argument& error) {
        throw UsageError(error.what());
      }
    } else if (arg == "--translate") {
      const std::string mode = value();
      options.translate = target::translate::parse_mode(mode);
      if (!options.translate) throw UsageError("--translate is off, auto or wait, not '" + mode + "'");
    } else if (arg == "--until-ms") {
      options.until = milliseconds(parse_whole(value(), arg, 0, kNever / 1'000'000, "milliseconds"));
    } else if (arg == "--trace") {
      options.trace_file = value();
    } else if (arg == "--update") {
      options.update = true;
    } else if (arg == "--realtime") {
      options.realtime = true;
    } else if (arg == "--stacks") {
      options.stacks = true;
    } else if (arg == "--console") {
      options.console = value();
    } else if (arg == "--format") {
      const std::string format = value();
      if (format == "text") {
        options.format = TraceFormat::Text;
      } else if (format == "jsonl") {
        options.format = TraceFormat::JsonLines;
      } else if (format == "console") {
        options.format = TraceFormat::Console;
      } else {
        throw UsageError("--format is text, jsonl or console, not '" + format + "'");
      }
    } else if (arg == "--perfetto") {
      options.perfetto_file = value();
    } else if (arg == "--machine") {
      options.machines.push_back(value());
    } else if (arg == "--label") {
      options.labels.push_back(value());
    } else if (arg == "--exclude-label") {
      options.excluded_labels.push_back(value());
    } else if (arg == "--artifacts") {
      options.artifacts_dir = value();
    } else if (arg == "--all-artifacts") {
      options.all_artifacts = true;
    } else if (arg == "--junit") {
      options.junit_file = value();
    } else if (arg.starts_with("-j")) {  // -j N, -jN
      options.jobs = parse_whole(arg.size() > 2 ? arg.substr(2) : value(), "-j", 1, 1024, "processes (1 to 1024)");
      jobs_given = true;
    } else if (arg == "--timeout-s") {
      options.timeout = std::chrono::seconds(parse_whole(value(), arg, 1, 1'000'000'000, "seconds (at least 1)"));
    } else if (arg == "--break-at-ms") {
      options.break_at = milliseconds(parse_whole(value(), arg, 0, kNever / 1'000'000 - 1, "milliseconds"));
    } else if (arg == "--break-on") {
      options.break_on.push_back(value());
    } else if (arg == "--gdb") {
      options.gdb_port = static_cast<uint16_t>(parse_whole(value(), arg, 0, 65535, "a TCP port (0: any)"));
    } else if (arg == "--gdb-machine") {
      options.gdb_machine = value();
    } else if (arg == "--coverage") {
      options.coverage_file = value();
    } else if (arg == "--execution-trace") {
      options.execution_trace_file = value();
    } else if (arg == "--profile") {
      options.profile_files.emplace_back(value());
    } else if (arg == "--profile-from-ms") {
      options.profile_from = milliseconds(parse_whole(value(), arg, 0, kNever / 1'000'000, "milliseconds"));
    } else if (arg == "--profile-until-ms") {
      options.profile_until = milliseconds(parse_whole(value(), arg, 0, kNever / 1'000'000, "milliseconds"));
    } else if (arg == "--profile-shortest-us") {
      options.profile_shortest = 1000 * parse_whole(value(), arg, 0, kNever / 1'000'000, "microseconds");
    } else if (arg == "--log-calls") {
      options.log_calls.push_back(value());
    } else if (arg == "--log-returns") {
      options.log_returns.push_back(value());
    } else if (arg == "--log-accesses") {
      options.log_accesses.push_back(value());
    } else if (arg == "--save-state") {
      options.save_state = value();
    } else if (arg == "--from-state") {
      options.from_state = value();
    } else if (arg == "--pcap") {
      options.pcap_file = value();
    } else if (arg == "--record") {
      options.record_file = value();
    } else if (arg.starts_with("--")) {
      throw UsageError("unknown option " + arg);
    } else {
      options.paths.emplace_back(arg);
    }
  }
  if (options.paths.empty()) throw UsageError("no scenario given");
  if (options.command != "run") {
    for (const auto& [given, option] : {std::pair{options.console.has_value(), "--console"},
                                        {options.format != TraceFormat::Text, "--format"},
                                        {options.perfetto_file.has_value(), "--perfetto"},
                                        {!options.machines.empty(), "--machine"},
                                        {!options.labels.empty(), "--label"},
                                        {!options.excluded_labels.empty(), "--exclude-label"},
                                        {options.break_at.has_value(), "--break-at-ms"},
                                        {!options.break_on.empty(), "--break-on"},
                                        {options.gdb_port.has_value(), "--gdb"},
                                        {options.gdb_machine.has_value(), "--gdb-machine"},
                                        {options.execution_trace_file.has_value(), "--execution-trace"},
                                        {!options.profile_files.empty(), "--profile"},
                                        {!options.log_calls.empty(), "--log-calls"},
                                        {!options.log_returns.empty(), "--log-returns"},
                                        {!options.log_accesses.empty(), "--log-accesses"},
                                        {options.pcap_file.has_value(), "--pcap"},
                                        {options.save_state.has_value(), "--save-state"},
                                        {options.from_state.has_value(), "--from-state"},
                                        {options.record_file.has_value(), "--record"}}) {
      if (given) throw UsageError(std::string(option) + " goes with run");
    }
  }
  if (options.command != "test") {
    for (const auto& [given, option] : {std::pair{options.artifacts_dir.has_value(), "--artifacts"},
                                        {options.all_artifacts, "--all-artifacts"},
                                        {options.junit_file.has_value(), "--junit"},
                                        {jobs_given, "-j"}}) {
      if (given) throw UsageError(std::string(option) + " goes with test");
    }
  }
  if (options.all_artifacts && !options.artifacts_dir) throw UsageError("--all-artifacts needs --artifacts DIR");
  if (options.gdb_machine && !options.gdb_port) throw UsageError("--gdb-machine goes with --gdb PORT");
  if (options.gdb_port && (options.coverage_file || options.execution_trace_file)) {
    throw UsageError("--gdb can go back and execute instructions again: not with --coverage or --execution-trace");
  }
  if (options.from_state && options.record_file) {
    throw UsageError("--from-state starts in the middle, and a --record'ed scenario runs from the start");
  }
  if (options.gdb_port && options.timeout) throw UsageError("--gdb waits for a person: not with --timeout-s");
  return options;
}

// What --profile asks for, or else the scenario's [profile].
std::optional<ProfileSpec> profile_of(const Options& options, const Scenario& scenario) {
  std::optional<ProfileSpec> profile = scenario.profile;
  if (!options.profile_files.empty()) {
    if (!profile) profile.emplace();
    profile->files = options.profile_files;
  }
  if (!profile) {
    if (options.profile_from || options.profile_until || options.profile_shortest) {
      throw UsageError("--profile-from-ms, --profile-until-ms and --profile-shortest-us go with --profile FILE");
    }
    return std::nullopt;
  }
  profile->from = options.profile_from.value_or(profile->from);
  profile->until = options.profile_until.value_or(profile->until);
  profile->shortest = options.profile_shortest.value_or(profile->shortest);
  return profile;
}

// --log-calls, --log-returns and --log-accesses.
std::vector<LogOption> log_options(const Options& options, const Scenario& scenario) {
  std::vector<LogOption> logs;
  const std::vector<uint32_t> machines = target_machines(scenario);
  const auto add = [&](const std::vector<std::string>& wanted, const char* option, const target::Hook& kind) {
    if (wanted.empty()) return;
    if (machines.empty()) {
      throw std::runtime_error(std::string(option) + " needs a machine that runs a target binary, and " + scenario.name + " has none");
    }
    LogOption log{.option = option, .kind = kind, .machines = machines};
    for (const std::string& text : wanted) {
      // "node:main", but also "mcuboot:main", which is one of an ELF's.
      const size_t colon = text.find(':');
      const auto named = std::ranges::find(machines, text.substr(0, colon), [&](uint32_t id) { return scenario.machines[id].name; });
      if (colon != std::string::npos && named != machines.end()) {
        log.patterns.push_back({text.substr(colon + 1), *named});
      } else {
        log.patterns.push_back({text, std::nullopt});
      }
    }
    logs.push_back(std::move(log));
  };
  using On = target::Hook::On;
  add(options.log_calls, "--log-calls", {.on = On::Call});
  add(options.log_returns, "--log-returns", {.on = On::Call, .log_return = true});
  add(options.log_accesses, "--log-accesses", {.on = On::Access});
  return logs;
}

// "[MACHINE:]LABEL[=VALUE]": trace records to break at.
TraceMatch parse_break_on(const std::string& text, const Scenario& scenario) {
  TraceMatch match;
  std::string rest = text;
  if (const size_t colon = rest.find(':'); colon != std::string::npos) {
    match.machine = scenario.machine_id(rest.substr(0, colon));
    rest.erase(0, colon + 1);
  }
  if (const size_t equals = rest.find('='); equals != std::string::npos) {
    match.value = static_cast<uint32_t>(parse_whole(rest.substr(equals + 1), "--break-on " + text, 0, UINT32_MAX,
                                                    "(a record's value)"));
    rest.erase(equals);
  }
  if (rest.empty()) throw UsageError("--break-on " + text + " needs a label");
  match.label = rest;
  return match;
}

// Scenario files named on the command line; directories contribute their
// *.toml files in name order.
std::vector<fs::path> scenario_files(const std::vector<fs::path>& paths) {
  std::vector<fs::path> files;
  for (const fs::path& path : paths) {
    if (!fs::is_directory(path)) {
      files.push_back(path);  // load_scenario() rejects anything but a readable file
      continue;
    }
    std::vector<fs::path> found;
    for (const auto& entry : fs::directory_iterator(path)) {
      if (entry.is_regular_file() && entry.path().extension() == ".toml") found.push_back(entry.path());
    }
    std::ranges::sort(found);
    files.insert(files.end(), found.begin(), found.end());
  }
  return files;
}

Scenario load(const Options& options, const fs::path& file, const std::vector<Override>& overrides,
              const BoardSource& boards) {
  Scenario scenario = load_scenario(file, options.image_dirs, overrides, boards);
  for (MachineSpec& machine : scenario.machines) {
    if (machine.target && options.translate) machine.target->translate = *options.translate;
  }
  return scenario;
}

// --console: "machine.device", a channel of the scenario's.
Console console_of(const Scenario& scenario, const std::string& text) {
  const size_t dot = text.find('.');
  if (dot == std::string::npos) throw UsageError("--console needs machine.device, not '" + text + "'");
  const std::string machine = text.substr(0, dot);
  const std::string device = text.substr(dot + 1);
  for (uint32_t id = 0; id < scenario.machines.size(); ++id) {
    if (scenario.machines[id].name != machine) continue;
    for (const DeviceSpec& spec : scenario.machines[id].devices) {
      if (spec.name == device && spec.kind == DeviceKind::Channel) return {text, {id, device}};
    }
    throw UsageError("--console: machine '" + machine + "' has no channel '" + device + "'");
  }
  throw UsageError("--console: no machine named '" + machine + "'");
}

// --machine, --label and --exclude-label, with machines named in the scenario.
TraceFilter trace_filter(const Scenario& scenario, const Options& options) {
  TraceFilter filter{.labels = options.labels, .excluded_labels = options.excluded_labels};
  for (const std::string& name : options.machines) {
    const auto& machines = scenario.machines;
    const auto found = std::ranges::find(machines, name, &MachineSpec::name);
    if (found == machines.end()) throw UsageError("--machine: no machine named '" + name + "'");
    filter.machines.push_back(static_cast<uint32_t>(found - machines.begin()));
  }
  return filter;
}

// Why `test` skips a scenario, if it does.
std::optional<std::string> skip_reason(const Scenario& scenario) {
  if (!scenario.expected_trace && scenario.expectations.empty()) return "nothing in [expect]";
  if (!scenario.bridges.empty()) return "host bridges are not deterministic";
  return std::nullopt;
}

bool same_file(const fs::path& a, const fs::path& b) {
  std::error_code error;
  if (fs::equivalent(a, b, error)) return fs::is_regular_file(a, error);  // /dev/null has room for both
  return !fs::exists(a, error) && fs::weakly_canonical(a, error) == fs::weakly_canonical(b, error);
}

// Before anything is written: nothing goes over a scenario that is read, nor over another output.
void check_outputs(const Options& options, const std::vector<fs::path>& scenarios, const std::vector<fs::path>& profiles) {
  std::vector<std::pair<std::string, fs::path>> outputs;
  for (const auto& [option, file] : {std::pair{"--trace", &options.trace_file}, std::pair{"--perfetto", &options.perfetto_file},
                                     std::pair{"--pcap", &options.pcap_file}, std::pair{"--record", &options.record_file},
                                     std::pair{"--execution-trace", &options.execution_trace_file},
                                     std::pair{"--coverage", &options.coverage_file}, std::pair{"--junit", &options.junit_file},
                                     std::pair{"--save-state", &options.save_state}}) {
    if (*file) outputs.emplace_back(option, **file);
  }
  for (const fs::path& file : profiles) outputs.emplace_back("the profile", file);
  for (auto output = outputs.begin(); output != outputs.end(); ++output) {
    const auto& [option, file] = *output;
    if (std::ranges::any_of(scenarios, [&](const fs::path& scenario) { return same_file(file, scenario); })) {
      throw UsageError(option + ": " + file.string() + " is the scenario that runs: name another file");
    }
    const auto other = std::find_if(outputs.begin(), output, [&](const auto& before) { return same_file(before.second, file); });
    if (other != output) throw UsageError(other->first + " and " + option + " are the same file, " + file.string());
  }
}

// ── costar run ────────────────────────────────────────────────────────

// The trace goes out as the run goes.  A run that fails or times out still
// writes the trace so far.  Stalls and failed expectations are reported on
// standard error and make the command fail.  Expectations are checked
// against the whole trace, whatever the filter.
int run_command(const Options& options, const PlantFactories& plants, const BoardSource& boards) {
  const Scenario scenario = load(options, options.paths.front(), options.overrides, boards);
  const std::optional<ProfileSpec> profile = profile_of(options, scenario);
  if (options.gdb_port && profile) {
    throw UsageError(options.profile_files.empty()
                         ? "--gdb can go back and execute instructions again: not with " + scenario.name + "'s [profile]"
                         : "--gdb can go back and execute instructions again: not with --profile");
  }
  std::optional<Debugger> gdb;
  if (options.gdb_port) {
    const uint32_t machine = gdb_machine(scenario, options.gdb_machine);
    gdb = Debugger{.port = *options.gdb_port, .machine = machine, .waiting = [&scenario, machine](uint16_t port) {
                     const MachineSpec& spec = scenario.machines[machine];
                     std::string symbols;
                     for (const fs::path& elf : target::load_firmware(*spec.image, *spec.target).elfs) {
                       symbols += symbols.empty() ? " " + elf.string() : " -ex 'add-symbol-file " + elf.string() + "'";
                     }
                     std::cerr << "costar: waiting for GDB on machine " << spec.name << ": gdb" << symbols
                               << " -ex 'target remote :" << port << "'\n";
                   }};
  }
  if (options.coverage_file && target_machines(scenario).empty()) {
    throw std::runtime_error("--coverage needs a machine that runs a target binary, and " + scenario.name +
                             " has none: build images for the host with COSTAR_COVERAGE, for gcov");
  }
  if (options.record_file && scenario.bridges.empty() && !options.console) {
    throw std::runtime_error("--record: nothing comes from the host in " + scenario.name + " (no [[bridge]], no --console)");
  }
  if (options.record_file) {
    if (HostRecording::golden_of(*options.record_file) == *options.record_file) {
      throw UsageError("--record: " + options.record_file->string() +
                       " is where the trace would go: name the scenario something else, like session.toml");
    }
  }
  check_outputs(options, {scenario.file}, profile ? profile->files : std::vector<fs::path>{});
  std::optional<HostRecording> recording;
  if (options.record_file) recording.emplace(*options.record_file, scenario, options.overrides);
  TraceOutputs outputs(scenario, trace_filter(scenario, options), options.format,
                       /*trace=*/!options.console || options.trace_file, options.trace_file, options.perfetto_file,
                       options.pcap_file);
  Watchdog watchdog(options.timeout, [&](const std::string& name) {
    restore_terminal();
    // The message first: committing the output may block.
    say(kStandardError, "costar: " + name + ": " + timeout_message(*options.timeout) + "\n");
    outputs.try_commit();
  });
  watchdog.start(scenario.name);
  RunSettings settings{.until = options.until,
                       .realtime = options.realtime,
                       .sink = [&outputs](const TraceRecord& r) { outputs.record(r); },
                       .break_at = options.break_at,
                       .before_break = [&outputs] { outputs.sync(); },
                       .gdb = std::move(gdb),
                       .observe = {.coverage = options.coverage_file.has_value(),
                                   .execution_trace = options.execution_trace_file,
                                   .profile = profile},
                       .logs = log_options(options, scenario)};
  std::optional<SavedState> state;
  if (options.from_state) {
    state = read_state(*options.from_state);
    settings.from_state = &*state;
    std::cerr << std::format("costar: {} is at {} ns\n", options.from_state->string(), state->at);
  }
  if (options.save_state) {
    settings.at_end = [&](World& world, const Run&) {
      if (const auto why = why_unsaved(scenario, world)) throw std::runtime_error("--save-state: " + *why);
      // A session's inputs before the state that this run started from may be still to come.
      const auto inputs = state ? state->inputs : std::vector<LocalEngine::RecordedInput>{};
      write_state(*options.save_state, state_of(world, scenario, plants, inputs));
    };
  }
  if (recording) {
    settings.host_sink = [&recording](Time at, const Endpoint& endpoint, const Frame& frame) {
      recording->add(at, endpoint, frame);
    };
  }
  for (const std::string& spec : options.break_on) settings.break_on.push_back(parse_break_on(spec, scenario));

  Run run;
  try {
    if (options.console) settings.console = console_of(scenario, *options.console);
    run = run_scenario(scenario, plants, settings);
  } catch (...) {
    outputs.try_commit();
    throw;
  }
  outputs.commit();
  if (recording) recording->write(run);
  if (options.coverage_file) write_coverage(*options.coverage_file, run.coverage);
  if (run.killed) {
    std::cerr << "costar: GDB ended the run at " << run.end << " ns: its expectations are not checked\n";
    return 1;
  }

  if (options.stacks) {
    for (const auto& [machine, thread] : run.stacks) {
      std::cerr << "costar: " << stack_report(scenario, machine, thread) << '\n';
    }
  }
  const std::vector<std::string> failed = run_failures(scenario, run);
  for (const std::string& failure : failed) std::cerr << "costar: " << failure << '\n';
  return failed.empty() ? 0 : 1;
}

// ── costar test ───────────────────────────────────────────────────────

// `arg` as one word for a POSIX shell.
std::string shell_word(std::string_view arg) {
  const bool plain = !arg.empty() && std::ranges::all_of(arg, [](char c) {
    return std::isalnum(static_cast<unsigned char>(c)) || std::string_view("_-./=:,+@%").find(c) != std::string_view::npos;
  });
  if (plain) return std::string(arg);
  std::string out = "'";
  for (const char c : arg) out += c == '\'' ? std::string("'\\''") : std::string(1, c);
  return out + "'";
}

// The `run` command line that reproduces one combination of a sweep.
std::string reproduce_command(const Options& options, const fs::path& file, const std::vector<Override>& overrides) {
  std::string out = shell_word(options.program) + " run " + shell_word(file.string());
  for (const fs::path& dir : options.image_dirs) out += " --images " + shell_word(dir.string());
  for (const Override& o : overrides) out += " --set " + shell_word(o.text());
  return out;
}

// "name [key=value, ...]": a sweep combination's name in results.
std::string combination_name(const std::string& name, const std::vector<Override>& combination) {
  std::string out = name + " [";
  for (size_t i = 0; i < combination.size(); ++i) out += (i == 0 ? "" : ", ") + combination[i].text();
  return out + "]";
}

// One run of `costar test`: a scenario, or one combination of its sweeps.
struct TestCase {
  std::string name;
  fs::path file;
  std::optional<Scenario> scenario = {};      // what to run; none: `result` says why not
  bool golden = false;                        // check the golden trace too (or rewrite it, with --update)
  std::optional<std::string> reproduce = {};  // the command that reruns a failure
  std::optional<fs::path> artifacts = {};     // its directory
  std::optional<Result> result = {};          // once known
};

Result failed_result(const TestCase& test, std::string problem) {
  return {.name = test.name, .file = test.file, .status = Result::Status::Fail, .problems = {problem},
          .headline = problem};
}

// Every run the command line asks for, in order.  A golden trace covers what
// the scenario's golden filter keeps, and is the base configuration's: a
// scenario with sweeps then runs once per combination of their values, and
// each checks the expectations.  What can't be loaded fails on its own.
std::vector<TestCase> test_cases(const Options& options, const BoardSource& boards) {
  std::vector<TestCase> cases;
  const auto add = [&](TestCase test) {
    if (test.scenario && options.artifacts_dir) test.artifacts = artifact_dir(*options.artifacts_dir, *test.scenario);
    cases.push_back(std::move(test));
  };
  for (const fs::path& file : scenario_files(options.paths)) {
    TestCase base{.name = file.string(), .file = file, .golden = true};
    try {
      base.scenario = load(options, file, options.overrides, boards);
    } catch (const std::exception& error) {
      base.result = failed_result(base, error.what());
      add(std::move(base));
      continue;
    }
    const Scenario scenario = *base.scenario;
    base.name = scenario.name;
    if (const std::optional<std::string> why = skip_reason(scenario)) {
      base.scenario.reset();
      base.result = {.name = base.name, .file = file, .status = Result::Status::Skip, .problems = {*why}};
      add(std::move(base));
      continue;
    }
    add(std::move(base));
    for (const std::vector<Override>& combination : sweep_combinations(scenario)) {
      std::vector<Override> overrides = options.overrides;
      overrides.insert(overrides.end(), combination.begin(), combination.end());
      TestCase variant{.name = combination_name(scenario.name, combination), .file = file,
                       .reproduce = reproduce_command(options, file, overrides)};
      try {
        variant.scenario = load(options, file, overrides, boards);
        variant.scenario->name = variant.name;
      } catch (const std::exception& error) {
        variant.result = failed_result(variant, error.what());
      }
      add(std::move(variant));
    }
  }
  return cases;
}

// What running a case makes known, sent from the process it ran in.
struct CaseReport {
  std::vector<std::string> problems = {};
  std::string headline = {};                // the first problem, shortly
  std::optional<std::string> golden = {};   // --update: the new golden trace
  double seconds = 0;
  bool timed_out = false;                   // the process ends right after this, with status 1
  bool starved = false;                     // the host had too little time, threads or memory for it
  std::string coverage = {};                // --coverage: pack()ed

  // As text: each field after its length, after their number.
  std::string pack() const {
    std::vector<std::string> fields{headline, golden ? "golden" : "", golden.value_or(""), std::format("{}", seconds),
                                    timed_out ? "timed out" : "", coverage, starved ? "starved" : ""};
    fields.insert(fields.end(), problems.begin(), problems.end());
    std::string out = std::format("{}:", fields.size());
    for (const std::string& field : fields) out += std::format("{}:", field.size()) + field;
    return out;
  }
  // None if the text isn't a whole report: its process ended too soon.
  static std::optional<CaseReport> unpack(std::string_view text) {
    const auto number = [&text]() -> std::optional<size_t> {
      size_t n = 0;
      const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), n);
      if (error != std::errc() || end == text.data() + text.size() || *end != ':') return std::nullopt;
      text.remove_prefix(static_cast<size_t>(end - text.data()) + 1);
      return n;
    };
    constexpr size_t kFixed = 7;
    const std::optional<size_t> count = number();
    if (!count || *count < kFixed) return std::nullopt;
    std::vector<std::string> fields;
    for (size_t i = 0; i < *count; ++i) {
      const std::optional<size_t> length = number();
      if (!length || *length > text.size()) return std::nullopt;
      fields.emplace_back(text.substr(0, *length));
      text.remove_prefix(*length);
    }
    CaseReport report{.problems = {fields.begin() + kFixed, fields.end()}, .headline = fields[0],
                      .timed_out = !fields[4].empty(), .starved = !fields[6].empty(), .coverage = fields[5]};
    if (!fields[1].empty()) report.golden = fields[2];
    os::read_number(fields[3].data(), fields[3].data() + fields[3].size(), report.seconds);
    return report;
  }
};

// Keep a failure's world, for whoever looks into it: a line for summary.txt.
std::string save_failure(World& world, const TestCase& test, const Options& options, const PlantFactories& plants) {
  const Scenario& scenario = *test.scenario;
  if (const auto why = why_unsaved(scenario, world)) return "state: none, as " + *why + "\n";
  const fs::path file = *test.artifacts / "state.costar";
  write_state(file, state_of(world, scenario, plants));
  const bool debugged = std::ranges::any_of(scenario.machines, [](const MachineSpec& m) { return m.target.has_value(); });
  return std::format("state: state.costar, at {} ns.  To look at it, and go on with a later --until-ms:\n  {} --from-state {}{}\n",
                     world.now(), reproduce_command(options, test.file, scenario.overrides), shell_word(file.string()),
                     debugged ? " --gdb 3333" : "");
}

// Whether the host had no thread or memory left to give.
bool no_room(const std::exception& error) {
  if (dynamic_cast<const std::bad_alloc*>(&error) != nullptr) return true;
  const auto* const system = dynamic_cast<const std::system_error*>(&error);
  return system != nullptr &&
         (system->code() == std::errc::resource_unavailable_try_again || system->code() == std::errc::not_enough_memory);
}

// Run a case and check it.  In a process of its own (`isolated`), a timeout
// ends the process, once `send` has the report and the artifacts are saved;
// a crash saves the artifacts.
CaseReport run_case(const TestCase& test, const Options& options, const PlantFactories& plants, bool isolated,
                    const std::function<void(std::string_view)>& send) {
  using Clock = std::chrono::steady_clock;
  const Clock::time_point started = Clock::now();
  const auto seconds = [started] { return std::chrono::duration<double>(Clock::now() - started).count(); };
  const auto with_reproduce = [&test](std::vector<std::string> problems) {
    if (!problems.empty() && test.reproduce) problems.push_back("reproduce: " + *test.reproduce);
    return problems;
  };
  const Scenario& scenario = *test.scenario;
  CaseReport report;
  std::optional<Artifacts> artifacts;
  try {
    if (test.artifacts) artifacts.emplace(*test.artifacts, scenario, options.all_artifacts);
    std::optional<CrashGuard> crash_guard;
    if (isolated) {
      crash_guard.emplace([&](const std::string& how) {
        if (artifacts) artifacts->abandon("CRASH", with_reproduce({how}));
      });
    }
    // A debugger's user takes as long as they like.
    Watchdog watchdog(isolated ? options.timeout : std::nullopt, [&](const std::string&) {
      const std::string message = timeout_message(*options.timeout);
      const std::vector<std::string> problems = with_reproduce({message});
      send(CaseReport{.problems = problems, .headline = message, .seconds = seconds(), .timed_out = true, .starved = true}.pack());
      if (artifacts) artifacts->abandon("TIMEOUT", problems);
    });
    watchdog.start(scenario.name);

    RunSettings settings;
    if (artifacts) settings.sink = [&artifacts](const TraceRecord& r) { artifacts->record(r); };
    settings.observe.coverage = options.coverage_file.has_value();
    if (scenario.profile && test.artifacts) {  // there, not where runs at the same time would write the same file
      settings.observe.profile = scenario.profile;
      for (fs::path& file : settings.observe.profile->files) file = *test.artifacts / file.filename();
    }
    settings.at_end = [&](World& world, const Run& run) {
      if (!run.coverage.empty()) report.coverage = pack(run.coverage);
      std::vector<std::string> problems = run_failures(scenario, run);
      if (!problems.empty()) report.headline = problems.front();
      GoldenCheck golden;
      if (test.golden && scenario.expected_trace && options.update) {
        golden.actual = report.golden = run.trace.format(scenario.golden_filter);
      } else if (test.golden) {
        golden = check_golden(scenario, run.trace, artifacts.has_value());
      }
      if (!golden.problem.empty()) {
        problems.insert(problems.begin(), golden.problem);
        report.headline = golden.headline;
      }
      report.problems = with_reproduce(std::move(problems));
      if (!artifacts) return;
      const std::string state = report.problems.empty() ? "" : save_failure(world, test, options, plants);
      artifacts->finish(report.problems, run, golden, state);
    };
    run_scenario(scenario, plants, settings);
  } catch (const std::exception& error) {
    report = {.problems = with_reproduce({error.what()}), .headline = error.what(), .starved = no_room(error)};
    if (artifacts) artifacts->abandon("FAIL", report.problems);
  }
  report.seconds = seconds();
  return report;
}

// The outcome of a case that ran, from its report and how its process ended.
Result result_of(const TestCase& test, const Options& options, const WorkResult& work) {
  const std::optional<CaseReport> report = CaseReport::unpack(work.report);
  Result result{.name = test.name, .file = test.file, .status = Result::Status::Pass, .seconds = work.seconds};
  if (report) {
    result.problems = report->problems;
    result.headline = report->headline;
    result.seconds = report->seconds;
  }
  // A process that ends badly fails its scenario even after its report: a
  // leak that LeakSanitizer found, a crash in an image's destructor.
  const bool ended_well = !work.ended || (report && report->timed_out);
  if (!report || !ended_well) {
    const std::string how = work.ended.value_or("its process ended before the scenario did");
    if (result.problems.empty()) result.headline = how;
    result.problems.push_back(how);
    if (test.reproduce && result.problems.size() == 1) result.problems.push_back("reproduce: " + *test.reproduce);
  }
  if (!result.problems.empty()) result.status = Result::Status::Fail;
  const bool kept = result.status == Result::Status::Fail || options.all_artifacts;
  if (kept && test.artifacts && fs::exists(*test.artifacts)) {
    result.problems.push_back("artifacts: " + test.artifacts->string());
  }
  return result;
}

// SKIP, PASS or FAIL, and why.  A scenario whose golden was rewritten said
// UPDATED already, and passing, says nothing more.
void print_result(const Result& result, bool updated) {
  switch (result.status) {
    case Result::Status::Skip: std::cout << "SKIP " << result.name << " (" << result.problems.front() << ")\n"; break;
    case Result::Status::Pass:
      if (!updated) std::cout << "PASS " << result.name << '\n';
      break;
    case Result::Status::Fail:
      std::cout << "FAIL " << result.name << '\n';
      for (const std::string& problem : result.problems) std::cout << "  " << problem << '\n';
  }
  std::cout << std::flush;
}

// Rewrite the golden (--update).  False, failing the case, if it can't be.
bool update_golden(const TestCase& test, const std::string& golden, Result& result) {
  try {
    write_file(*test.scenario->expected_trace, golden);
  } catch (const std::exception& error) {
    if (result.problems.empty()) result.headline = error.what();
    result.problems.insert(result.problems.begin(), error.what());
    result.status = Result::Status::Fail;
    return false;
  }
  std::cout << "UPDATED " << test.name << '\n';
  return true;
}

// Run every scenario that has a golden trace or expectations, and check it,
// each run in a process of its own and up to `-j` at once.  This process
// alone writes the output, the goldens and the report, in the order of the
// cases, so they don't depend on `-j` or on which run ends first.  Nor may the
// results: a case that runs out of time, threads or memory beside others runs
// once more later, alone.
int test_command(const Options& options, const PlantFactories& plants, const BoardSource& boards) {
  const auto begun = std::chrono::steady_clock::now();
  std::vector<TestCase> cases = test_cases(options, boards);
  if (const std::optional<size_t> given = ProcessPool::given_work()) {
    const TestCase& test = cases.at(*given);
    ProcessPool::do_given_work([&](const std::function<void(std::string_view)>& send) {
      send(run_case(test, options, plants, /*isolated=*/true, send).pack());
    });
  }
  check_outputs(options, scenario_files(options.paths), {});
  std::vector<WorkResult> works(cases.size());  // of finished cases, until reported
  std::vector<Result> results;
  CoverageByFile coverage;

  const bool isolated = !debugger_attached();
  size_t jobs = isolated ? options.jobs : 1;
  // Its watchdog ends a run that takes too long.  This is for one whose
  // watchdog can't: it has this much longer.
  constexpr std::chrono::seconds kLastResort{10};
  const auto limit = options.timeout ? std::optional(*options.timeout + kLastResort) : std::nullopt;
  std::vector<fs::path> busy;  // artifact directories of running cases
  std::vector<size_t> running;
  std::vector<bool> crowded(cases.size());  // it ran beside another
  std::vector<size_t> again;                // to run alone
  ProcessPool pool(isolated);
  for (size_t next = 0; results.size() < cases.size();) {
    const auto can_start = [&](const TestCase& test) {
      return pool.size() < jobs && (!test.artifacts || std::ranges::find(busy, *test.artifacts) == busy.end());
    };
    const auto start = [&](size_t id) {
      const TestCase& test = cases[id];
      pool.start(id, limit, [&](const std::function<void(std::string_view)>& send) {
        send(run_case(test, options, plants, isolated, send).pack());
      });
      if (test.artifacts) busy.push_back(*test.artifacts);
      running.push_back(id);
      crowded[id] = running.size() > 1;
      if (crowded[id]) crowded[running.front()] = true;  // the others have been already
    };
    TestCase& first = cases[results.size()];
    if (first.result) {  // done, and so is every case before it
      const WorkResult& work = works[results.size()];
      say(kStandardOutput, work.out);
      say(kStandardError, work.err);
      const std::optional<CaseReport> report = CaseReport::unpack(work.report);
      if (report) merge_packed(coverage, report->coverage);
      const bool updated = report && report->golden && update_golden(first, *report->golden, *first.result);
      print_result(*first.result, updated);
      results.push_back(std::move(*first.result));
      works[results.size() - 1] = {};
      first = {};
    } else if (next < cases.size() && (cases[next].result || can_start(cases[next]))) {
      if (!cases[next].result) {
        try {
          start(next);
        } catch (const std::system_error&) {
          if (pool.size() == 0) throw;
          jobs = pool.size();  // the system has no room for more at once
          continue;
        }
      }
      ++next;
    } else if (pool.size() == 0) {
      start(again.front());
      again.erase(again.begin());
    } else {
      WorkResult work = pool.wait();
      TestCase& test = cases[work.id];
      std::erase(running, work.id);
      const std::optional<CaseReport> report = CaseReport::unpack(work.report);
      if (crowded[work.id] && (work.killed || (report && report->starved))) {
        // For whoever watches.  It isn't worth waiting for a reader of a full pipe.
        if (os::has_room(kStandardError)) {
          say(kStandardError, "costar: " + test.name + " ran out of time, threads or memory beside other scenarios: it will run again, alone\n");
        }
        again.push_back(work.id);  // and nobody else has its artifacts' directory until then
        jobs = std::max<size_t>(1, jobs / 2);
        continue;
      }
      if (test.artifacts) std::erase(busy, *test.artifacts);
      test.result = result_of(test, options, work);
      works[work.id] = std::move(work);
    }
  }
  if (options.junit_file) {
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count();
    write_file(*options.junit_file, junit_xml(results, seconds));
  }

  if (options.coverage_file) {
    if (coverage.empty()) {
      throw std::runtime_error("--coverage: no scenario that ran has a machine with a target binary; for images built for the "
                               "host, build them with COSTAR_COVERAGE, for gcov");
    }
    write_coverage(*options.coverage_file, coverage);
  }

  const auto count = [&](Result::Status status) { return std::ranges::count(results, status, &Result::status); };
  if (count(Result::Status::Fail) + count(Result::Status::Pass) == 0) {
    std::cout << "no scenario had anything to check\n";
    return 1;
  }
  return count(Result::Status::Fail) == 0 ? 0 : 1;
}

// ── costar translate ──────────────────────────────────────────────────

// Fills the cache with what the scenarios' target binaries need, for CI.
int translate_command(const Options& options, const BoardSource& boards) {
  struct Nobody final : target::Outside {
    void send(Time, std::string_view, Frame) override {}
    void set_output(Time, std::string_view, uint32_t, uint32_t) override {}
    void trace(Time, std::string_view, uint32_t, std::string) override {}
    void log(Time, std::string_view) override {}
  } nobody;
  bool all_translated = true;
  const auto translate = [&](const Scenario& scenario) {
    for (const MachineSpec& machine : scenario.machines) {
      if (!machine.target) continue;
      target::TargetSpec spec = *machine.target;
      spec.translate = target::translate::Mode::Wait;
      target::TargetCpu cpu(*machine.image, std::move(spec), nobody);
      cpu.power_on(0);
      const target::translate::Translation* translation = cpu.translation();
      const bool translated = translation != nullptr && translation->failure().empty();
      all_translated = all_translated && translated;
      const size_t count = translated ? translation->instructions() : 0;
      std::cout << std::format("{}, {}: {}\n", scenario.name, machine.name,
                               !translated  ? "not translated"
                               : count == 0 ? "in the cache already"
                                            : std::format("{} instructions translated", count));
    }
  };
  for (const fs::path& file : scenario_files(options.paths)) {
    const Scenario scenario = load(options, file, options.overrides, boards);
    translate(scenario);
    for (const std::vector<Override>& combination : sweep_combinations(scenario)) {
      std::vector<Override> overrides = options.overrides;
      overrides.insert(overrides.end(), combination.begin(), combination.end());
      translate(load(options, file, overrides, boards));
    }
  }
  return all_translated ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv, const PlantFactories& plants, const BoardSource& boards) {
  os::keep_newlines();
  try {
    const Options options = parse_args(argc, argv);
    int status;
    if (options.command == "run") {
      status = run_command(options, plants, boards);
    } else if (options.command == "test") {
      status = test_command(options, plants, boards);
    } else if (options.command == "translate") {
      status = translate_command(options, boards);
    } else {
      throw UsageError("unknown command " + options.command);
    }
    if (!(std::cout << std::flush)) throw std::runtime_error("cannot write to standard output");
    return status;
  } catch (const UsageError& error) {
    std::cerr << "costar: " << error.what() << '\n' << kUsage;
    return 2;
  } catch (const std::exception& error) {
    std::cerr << "costar: " << error.what() << '\n';
    return 1;
  }
}

}  // namespace costar::cli
