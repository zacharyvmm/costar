#include "costar/cli_firmware.hpp"

#include <algorithm>
#include <deque>
#include <format>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "costar/target/line_table.hpp"
#include "costar/target/state_io.hpp"
#include "costar/target/target_cpu.hpp"

namespace costar::cli {

namespace fs = std::filesystem;

namespace {

// "cov.info", "node" → "cov-node.info"
fs::path labelled(const fs::path& file, const std::string& label) {
  return file.parent_path() / (file.stem().string() + "-" + label + file.extension().string());
}

}  // namespace

// ── Coverage files ────────────────────────────────────────────────────

std::string pack(const CoverageByFile& coverage) {
  target::StateIo io;
  io.count(coverage.size());
  for (const auto& [file, covered] : coverage) {
    std::string name = file.string();
    std::vector<uint8_t> counts = covered.save();
    io(name, counts);
  }
  const std::vector<uint8_t> bytes = io.take();
  return {bytes.begin(), bytes.end()};
}

void merge_packed(CoverageByFile& into, std::string_view packed) {
  if (packed.empty()) return;
  target::StateIo io(std::span(reinterpret_cast<const uint8_t*>(packed.data()), packed.size()));
  const size_t count = io.count(0);
  for (size_t i = 0; i < count; ++i) {
    std::string name;
    std::vector<uint8_t> counts;
    io(name, counts);
    into[name].add(counts);
  }
}

std::vector<fs::path> write_coverage(const fs::path& file, const CoverageByFile& coverage) {
  std::vector<fs::path> written;
  std::set<std::string> labels;
  for (const auto& [firmware, covered] : coverage) {
    std::string label = firmware.stem().string();
    for (unsigned n = 2; !labels.insert(label).second; ++n) label = std::format("{}-{}", firmware.stem().string(), n);
    std::ostringstream text;
    covered.write_lcov(text, target::load_elf(firmware), target::load_line_table(firmware));
    written.push_back(coverage.size() == 1 ? file : labelled(file, label));
    write_file(written.back(), text.str());
  }
  return written;
}

// ── Which machines ────────────────────────────────────────────────────

std::vector<uint32_t> target_machines(const Scenario& scenario) {
  std::vector<uint32_t> machines;
  for (uint32_t id = 0; id < scenario.machines.size(); ++id) {
    if (scenario.machines[id].target) machines.push_back(id);
  }
  return machines;
}

uint32_t gdb_machine(const Scenario& scenario, const std::optional<std::string>& name) {
  const std::vector<uint32_t> machines = target_machines(scenario);
  if (name) {
    const uint32_t id = scenario.machine_id(*name);
    const MachineSpec& machine = scenario.machines[id];
    if (machine.target) return id;
    throw std::runtime_error("--gdb needs a target binary, and machine '" + *name + "' " +
                             (machine.image ? "runs an image built for the host: run costar itself under GDB for it, with "
                                              "--break-at-ms or --break-on"
                                            : "has no firmware"));
  }
  if (machines.size() == 1) return machines.front();
  if (machines.empty()) {
    throw std::runtime_error("--gdb needs a machine that runs a target binary, and " + scenario.name +
                             " has none: for images built for the host, run costar itself under GDB, with --break-at-ms or "
                             "--break-on");
  }
  std::string names;
  for (const uint32_t id : machines) names += (names.empty() ? "" : ", ") + scenario.machines[id].name;
  throw std::runtime_error("several machines run target binaries: say which one with --gdb-machine (" + names + ")");
}

// ── Observers ─────────────────────────────────────────────────────────

class FirmwareObservers::Observer final : target::SystemWatcher {
 public:
  Observer(const MachineSpec& spec, Machine& machine, bool coverage, std::optional<fs::path> trace,
           const std::optional<ProfileSpec>& profile, target::Timeline* timeline, uint32_t id)
      : name_(spec.name), machine_(machine), cpu_(dynamic_cast<target::TargetCpu&>(machine.cpu())), covers_(coverage) {
    if (coverage && elfs().empty()) {
      throw std::runtime_error("--coverage: machine '" + name_ + "' has no ELF file: name it in symbols = [...]");
    }
    if (trace) {
      for (const fs::path& elf : elfs()) lines_.add(target::load_line_table(elf));
      file_.emplace(std::move(trace));
    }
    if (profile) {
      if (cpu_.firmware().image.symbols.empty()) {
        throw std::runtime_error("--profile: machine '" + name_ + "' has no symbols: name its ELF in symbols = [...]");
      }
      const target::BoardSpec& board = spec.target->board;
      const target::Profile::Settings settings{.from = profile->from, .until = profile->until, .shortest = profile->shortest};
      for (size_t core = 0; core <= board.other_cores.size(); ++core) {
        profiles_.emplace_back(cpu_.firmware(), board, name_, settings, timeline, id, core);
      }
    }
  }
  // Also after a start() that failed, and where the run ends in the middle.
  ~Observer() {
    cpu_.watch(nullptr);
    target::System* const system = cpu_.system();
    for (size_t core = 0; system != nullptr && core < system->cores(); ++core) system->core(core).observe(nullptr);
  }
  Observer(const Observer&) = delete;
  Observer& operator=(const Observer&) = delete;

  void start() {
    if (!profiles_.empty()) machine_.catch_up();  // or a sleep that began before counts whole
    cpu_.watch(this);
  }

  const std::vector<fs::path>& elfs() const { return cpu_.firmware().elfs; }
  bool covers() const { return covers_; }
  target::Coverage& coverage() { return coverage_; }
  const std::deque<target::Profile>& profiles() const { return profiles_; }

  void finish() {
    end_trace();
    if (file_) file_->commit();
    if (profiles_.empty()) return;
    machine_.catch_up();  // it may sleep until after now
    for (target::Profile& profile : profiles_) profile.detach();
  }

 private:
  void started(target::System& system) override {
    cores_.clear();
    for (target::Profile& profile : profiles_) profile.attach(system);
    if (!covers_ && !file_) return;  // the profile alone sees every instruction
    system.keep_together(true);  // so that the trace is in order
    for (size_t number = 0; number < system.cores(); ++number) {
      CoreObserver& observer = *cores_.emplace_back(std::make_unique<CoreObserver>(*this));
      if (!profiles_.empty()) observer.profile = &profiles_[number];
      if (file_) observer.trace.emplace(text_, system, lines_, number);
      if (system.core(number).observe(&observer)) continue;
      throw std::runtime_error("machine '" + name_ + "': this core can't be observed (--coverage, --execution-trace)");
    }
    if (file_) file_->append(std::format("# {} ns: power on\n", system.now()));
  }
  void ended(std::unique_ptr<target::System>) override {
    for (target::Profile& profile : profiles_) profile.detach();
    end_trace();
  }

  struct CoreObserver final : target::InstructionObserver {
    explicit CoreObserver(Observer& all) : all(all) {}
    void executed(uint32_t pc, uint32_t next) override {
      if (all.covers_) all.coverage_.executed(pc, next);
      if (profile != nullptr) profile->executed(pc, next);
      if (!trace) return;
      trace->executed(pc, next);
      constexpr std::streamoff kBlock = 64 * 1024;
      if (all.text_.tellp() >= kBlock) all.write_text();
    }

    Observer& all;
    target::Profile* profile = nullptr;
    std::optional<target::ExecutionTrace> trace;
  };

  void end_trace() {
    for (const std::unique_ptr<CoreObserver>& core : cores_) core->trace.reset();  // it writes what it held back
    if (file_) write_text();
  }
  void write_text() {
    file_->append(text_.view());
    text_.str({});
  }

  std::string name_;
  Machine& machine_;
  target::TargetCpu& cpu_;
  const bool covers_;
  target::Coverage coverage_;
  target::LineTable lines_;
  std::optional<Output> file_;
  std::ostringstream text_;
  std::vector<std::unique_ptr<CoreObserver>> cores_;
  std::deque<target::Profile> profiles_;  // of each core
};

FirmwareObservers::FirmwareObservers(const Scenario& scenario, World& world, const Options& options) {
  if (!options.coverage && !options.execution_trace && !options.profile) return;
  const std::vector<uint32_t> machines = target_machines(scenario);
  if (machines.empty() && options.execution_trace) {
    throw std::runtime_error("--execution-trace needs a machine that runs a target binary, and " + scenario.name + " has none");
  }
  if (machines.empty() && options.profile) {
    throw std::runtime_error("--profile needs a machine that runs a target binary, and " + scenario.name + " has none");
  }
  if (options.profile) {
    profiles_ = options.profile->files;
    for (const fs::path& file : profiles_) {
      if (file.extension() == ".json") timeline_files_.push_back(std::make_unique<Output>(file));
    }
    if (!timeline_files_.empty()) {
      timeline_ = std::make_unique<target::Timeline>([this](std::string_view text) {
        for (const std::unique_ptr<Output>& file : timeline_files_) file->append(text);
      });
    }
  }
  for (const uint32_t id : machines) {
    std::optional<fs::path> trace = options.execution_trace;
    if (trace && machines.size() > 1) trace = labelled(*trace, scenario.machines[id].name);
    observers_.push_back(
        std::make_unique<Observer>(scenario.machines[id], world.machine(id), options.coverage, std::move(trace),
                                   options.profile, timeline_.get(), id));
  }
  // Once it is known that none of them refuses.
  for (const std::unique_ptr<Observer>& observer : observers_) observer->start();
}

FirmwareObservers::~FirmwareObservers() = default;

void FirmwareObservers::write_profiles() {
  if (timeline_) {
    timeline_->finish();
    for (const std::unique_ptr<Output>& file : timeline_files_) file->commit();
  }
  for (const fs::path& file : profiles_) {
    if (file.extension() == ".json") continue;
    std::ostringstream text;
    for (const std::unique_ptr<Observer>& observer : observers_) {
      for (const target::Profile& profile : observer->profiles()) {
        if (file.extension() == ".folded") {
          profile.write_folded(text);
        } else {
          if (text.tellp() != 0) text << '\n';
          profile.write_report(text);
        }
      }
    }
    write_file(file, text.str());
  }
}

CoverageByFile FirmwareObservers::finish() {
  CoverageByFile coverage;
  for (const std::unique_ptr<Observer>& observer : observers_) {
    observer->finish();
    if (!observer->covers()) continue;
    for (const fs::path& elf : observer->elfs()) coverage[fs::weakly_canonical(elf)].add(observer->coverage());
  }
  if (!profiles_.empty()) write_profiles();
  return coverage;
}

}  // namespace costar::cli
