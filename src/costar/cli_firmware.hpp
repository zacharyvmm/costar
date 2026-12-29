#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "costar/cli_report.hpp"
#include "costar/scenario.hpp"
#include "costar/target/coverage.hpp"
#include "costar/target/profile.hpp"
#include "costar/world.hpp"

// What the `costar` command does with machines that run target binaries, beyond
// running them: --gdb, --coverage, --execution-trace and --profile.  Internal to cli.cpp.
namespace costar::cli {

// The coverage of each target binary, by its file: machines that run the same
// one add up.
using CoverageByFile = std::map<std::filesystem::path, target::Coverage>;

// To and from bytes, for a process that ran a scenario to send home.
std::string pack(const CoverageByFile& coverage);
void merge_packed(CoverageByFile& into, std::string_view packed);

// One lcov tracefile per binary: `file` if there is one binary, else `file`
// with the binary's name before the extension (cov.info: cov-node.info).
// Returns the files written.
std::vector<std::filesystem::path> write_coverage(const std::filesystem::path& file, const CoverageByFile& coverage);

// The machines of a scenario that run target binaries.
std::vector<uint32_t> target_machines(const Scenario& scenario);

// The machine for --gdb: the one named, or the only one that runs a target
// binary.  Throws std::runtime_error saying why there is none.
uint32_t gdb_machine(const Scenario& scenario, const std::optional<std::string>& name);

// Watches the machines of a world that run target binaries, for --coverage,
// --execution-trace and --profile, from their first instruction on, through every reset.
class FirmwareObservers {
 public:
  struct Options {
    bool coverage = false;
    // One file per machine: this one if there is one machine, else this one with
    // the machine's name before the extension.
    std::optional<std::filesystem::path> execution_trace = {};
    std::optional<ProfileSpec> profile = {};
  };
  // Throws std::runtime_error if a trace is wanted and no machine runs a target
  // binary.
  FirmwareObservers(const Scenario& scenario, World& world, const Options& options);
  ~FirmwareObservers();

  // The run is over: what was covered, and the traces' and profiles' files in place.
  CoverageByFile finish();

 private:
  class Observer;
  void write_profiles();

  std::vector<std::filesystem::path> profiles_;
  std::vector<std::unique_ptr<Output>> timeline_files_;  // each the same
  std::unique_ptr<target::Timeline> timeline_;
  std::vector<std::unique_ptr<Observer>> observers_;
};

}  // namespace costar::cli
