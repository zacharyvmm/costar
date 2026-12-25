#include "costar/cli_firmware.hpp"

#include <algorithm>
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
  uint64_t count = coverage.size();
  io(count);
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
  uint64_t count = 0;
  io(count);
  for (uint64_t i = 0; i < count; ++i) {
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

class FirmwareObservers::Observer final : target::SystemWatcher, target::InstructionObserver {
 public:
  Observer(const MachineSpec& spec, Machine& machine, bool coverage, std::optional<fs::path> trace)
      : name_(spec.name), firmware_(*spec.image), cpu_(dynamic_cast<target::TargetCpu&>(machine.cpu())),
        covers_(coverage) {
    if (trace) {
      lines_ = target::load_line_table(firmware_);
      file_.emplace(std::move(trace));
    }
    cpu_.watch(this);
  }
  ~Observer() { cpu_.watch(nullptr); }

  const fs::path& firmware() const { return firmware_; }
  target::Coverage& coverage() { return coverage_; }

  void finish() {
    end_trace();
    if (file_) file_->commit();
  }

 private:
  void started(target::System& system) override {
    if (!system.core().observe(this)) {
      throw std::runtime_error("machine '" + name_ + "': this core can't be observed (--coverage, --execution-trace)");
    }
    if (!file_) return;
    file_->append(std::format("# {} ns: power on\n", system.now()));
    trace_.emplace(text_, system, lines_);
  }
  void ended(std::unique_ptr<target::System>) override { end_trace(); }

  void executed(uint32_t pc, uint32_t next) override {
    if (covers_) coverage_.executed(pc, next);
    if (!trace_) return;
    trace_->executed(pc, next);
    constexpr std::streamoff kBlock = 64 * 1024;
    if (text_.tellp() >= kBlock) write_text();
  }

  void end_trace() {
    if (!trace_) return;
    trace_.reset();  // it writes what it held back
    write_text();
  }
  void write_text() {
    file_->append(text_.view());
    text_.str({});
  }

  std::string name_;
  fs::path firmware_;
  target::TargetCpu& cpu_;
  const bool covers_;
  target::Coverage coverage_;
  target::LineTable lines_;
  std::optional<Output> file_;
  std::ostringstream text_;
  std::optional<target::ExecutionTrace> trace_;
};

FirmwareObservers::FirmwareObservers(const Scenario& scenario, World& world, const Options& options) {
  if (!options.coverage && !options.execution_trace) return;
  const std::vector<uint32_t> machines = target_machines(scenario);
  if (machines.empty() && options.execution_trace) {
    throw std::runtime_error("--execution-trace needs a machine that runs a target binary, and " + scenario.name + " has none");
  }
  for (const uint32_t id : machines) {
    std::optional<fs::path> trace = options.execution_trace;
    if (trace && machines.size() > 1) trace = labelled(*trace, scenario.machines[id].name);
    observers_.push_back(
        std::make_unique<Observer>(scenario.machines[id], world.machine(id), options.coverage, std::move(trace)));
  }
}

FirmwareObservers::~FirmwareObservers() = default;

CoverageByFile FirmwareObservers::finish() {
  CoverageByFile coverage;
  for (const std::unique_ptr<Observer>& observer : observers_) {
    observer->finish();
    coverage[fs::weakly_canonical(observer->firmware())].add(observer->coverage());
  }
  return coverage;
}

}  // namespace costar::cli
