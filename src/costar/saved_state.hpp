#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "costar/fingerprint.hpp"
#include "costar/scenario.hpp"
#include "costar/session_engine.hpp"
#include "costar/trace.hpp"
#include "costar/world.hpp"

namespace costar {

// A point of a scenario's run in a file: what `costar test --artifacts` keeps of
// a failure, and what `costar run --from-state` and a session go on from.  Only
// target binaries and passive machines have such a state (World::can_save()).
struct SavedState {
  std::string scenario;   // the file it is a run of, and its overrides, for messages
  std::string overrides;  // "key=value key=value"
  Time at = 0;
  std::vector<FingerprintPart> fingerprint;
  // A digest of each part of the world (World::Saved) as it was when the power
  // came on: if only this differs, costar's models have changed.  "": unknown, as
  // the firmware's file has changed since the run started.
  std::vector<std::string> initial;
  std::vector<LocalEngine::RecordedInput> inputs;  // a session's own
  World::Saved world;
  std::vector<TraceRecord> trace;  // until then
};

// Why `world`, a run of `scenario`, has no state to save.  nullopt: it has.
std::optional<std::string> why_unsaved(const Scenario& scenario, const World& world);

// The state of `world`, which build_world(scenario, plants) made and which was
// given `inputs` since.
SavedState state_of(World& world, const Scenario& scenario, const PlantFactories& plants,
                    const std::vector<LocalEngine::RecordedInput>& inputs = {});

// Bring `world`, which build_world(scenario) has just made, to `state`.  Throws
// std::runtime_error saying what differs if it is not the same world.
void go_to_state(World& world, const Scenario& scenario, const SavedState& state);

// The file has a version of its format and of costar, and says for what kind of
// computer costar was built: another costar's throws std::runtime_error, and so
// does a damaged file.
void write_state(const std::filesystem::path& file, const SavedState& state);
SavedState read_state(const std::filesystem::path& file);

}  // namespace costar
