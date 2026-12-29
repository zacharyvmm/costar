#include "costar/saved_state.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstring>
#include <format>
#include <fstream>
#include <iterator>
#include <span>
#include <stdexcept>
#include <string_view>

#include "costar/target/state_io.hpp"
#include "costar/target/translate/digest.hpp"

namespace costar {

namespace fs = std::filesystem;

namespace {

// The file: kMagic, the format, costar's version and what the rest's layout
// depends on as text, a checksum of the rest, and the rest.  Change kFormat
// whenever a model's state changes its meaning but not what it is at power-on,
// which `initial` would tell.
constexpr std::string_view kMagic = "costar state\n";
constexpr std::string_view kFormat = "5";

// The rest is as it was in memory.  No state has a long, whose size differs between
// systems of the same kind.
std::string layout() {
  struct Mixed {
    uint8_t first;
    uint64_t second;
  };
  return std::format("{}-endian {}-bit, uint64 at {}", std::endian::native == std::endian::little ? "little" : "big",
                     8 * sizeof(size_t), offsetof(Mixed, second));
}

std::string version_line() { return std::format("format {}, costar {}, {}\n", kFormat, COSTAR_VERSION, layout()); }

std::vector<std::string> digests_of(const World::Saved& parts) {
  std::vector<std::string> digests;
  for (const std::vector<uint8_t>& part : parts) {
    digests.push_back(target::translate::Digest().add(std::span<const uint8_t>(part)).hex());
  }
  return digests;
}

bool same(const std::vector<FingerprintPart>& a, const std::vector<FingerprintPart>& b) {
  return std::ranges::equal(a, b, {}, &FingerprintPart::digest, &FingerprintPart::digest);
}

template <class T, class Each>
void list(target::StateIo& io, std::vector<T>& items, Each each) {
  const size_t count = io.count(items.size());
  if (io.restoring()) items.resize(count);
  for (T& item : items) each(item);
}

void travel(target::StateIo& io, SavedState& state) {
  io(state.scenario, state.overrides, state.at);
  list(io, state.fingerprint, [&](FingerprintPart& part) { io(part.difference, part.digest); });
  list(io, state.initial, [&](std::string& digest) { io(digest); });
  list(io, state.inputs, [&](LocalEngine::RecordedInput& r) {
    r.input.state(io);
    io(r.submitted_at, r.id, r.dropped);
  });
  list(io, state.world, [&](std::vector<uint8_t>& part) { io(part); });
  list(io, state.trace, [&](TraceRecord& record) {
    io(record.at, record.machine, record.label, record.value);
    record.text.state(io);
  });
}

}  // namespace

std::optional<std::string> why_unsaved(const Scenario& scenario, const World& world) {
  if (world.can_save()) return std::nullopt;
  for (const MachineSpec& machine : scenario.machines) {
    if (machine.qemu) return "QEMU runs machine '" + machine.name + "'";
    if (machine.image && !machine.target) return "machine '" + machine.name + "' runs an image built for the host";
  }
  if (!scenario.bridges.empty()) return "a channel is bridged to the host";
  return "a model or plant has no snapshots";
}

SavedState state_of(World& world, const Scenario& scenario, const PlantFactories& plants,
                    const std::vector<LocalEngine::RecordedInput>& inputs) {
  const std::vector<FingerprintPart> print = fingerprint(scenario, world);
  // Built again rather than remembered from the start, which every run would pay for.
  Scenario untranslated = scenario;
  for (MachineSpec& machine : untranslated.machines) {
    if (machine.target) machine.target->translate = target::translate::Mode::Off;
  }
  std::vector<std::string> initial(world.machine_count() + 1);
  try {
    World fresh;
    build_world(untranslated, fresh, plants);
    if (same(print, fingerprint(scenario, fresh))) initial = digests_of(fresh.save());
  } catch (const std::runtime_error&) {
    // A file that it needs is gone.
  }
  std::string overrides;
  for (const Override& o : scenario.overrides) overrides += (overrides.empty() ? "" : " ") + o.text();
  return {.scenario = scenario.file.string(),
          .overrides = overrides,
          .at = world.now(),
          .fingerprint = print,
          .initial = initial,
          .inputs = inputs,
          .world = world.save(),
          .trace = world.trace().records()};
}

void go_to_state(World& world, const Scenario& scenario, const SavedState& state) {
  const auto differs = [&](const std::string& what) {
    throw std::runtime_error(std::format("this state is not of {}: {} (it was saved from {}{}{})", scenario.file.string(), what,
                                         state.scenario, state.overrides.empty() ? "" : " with --set ", state.overrides));
  };
  if (const auto why = why_unsaved(scenario, world)) differs(*why);
  const std::vector<std::string> initial = digests_of(world.save());
  if (initial.size() != state.initial.size()) differs("it has other machines");
  const std::vector<FingerprintPart> print = fingerprint(scenario, world);
  for (size_t part = 0; part < std::min(print.size(), state.fingerprint.size()); ++part) {
    if (print[part].digest != state.fingerprint[part].digest) differs(print[part].difference);
  }
  if (print.size() != state.fingerprint.size()) differs("it has other machines");
  for (size_t part = 0; part < initial.size(); ++part) {
    if (state.initial[part].empty() || initial[part] == state.initial[part]) continue;
    const std::string whose = part == 0 ? "the world" : "machine '" + scenario.machines[part - 1].name + "'";
    differs(whose + " starts in another state: costar's models, or a plant, have changed");
  }
  for (const LocalEngine::RecordedInput& r : state.inputs) r.dropped ? world.skip_action() : schedule_input(world, r.input);
  world.restore(state.world, state.trace);
}

void write_state(const fs::path& file, const SavedState& state) {
  target::StateIo io;
  SavedState copy = state;
  travel(io, copy);
  const std::vector<uint8_t> bytes = io.take();
  const uint64_t checksum = target::translate::checksum(bytes);
  std::ofstream out(file, std::ios::binary);
  out << kMagic << version_line();
  out.write(reinterpret_cast<const char*>(&checksum), sizeof checksum);
  out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
  if (!out.flush()) throw std::runtime_error(file.string() + ": can't be written");
}

SavedState read_state(const fs::path& file) {
  std::ifstream in(file, std::ios::binary);
  if (!in) throw std::runtime_error(file.string() + ": can't be read");
  const std::string all{std::istreambuf_iterator<char>(in), {}};
  std::string_view rest = all;
  if (!rest.starts_with(kMagic)) throw std::runtime_error(file.string() + " is not a state that costar saved");
  rest.remove_prefix(kMagic.size());
  const std::string version = version_line();
  if (!rest.starts_with(version)) {
    throw std::runtime_error(std::format("{} was saved by another costar ({}), and this is {}: only the same one can go on from it",
                                         file.string(), rest.substr(0, std::min(rest.find('\n'), size_t{80})),
                                         version.substr(0, version.size() - 1)));
  }
  rest.remove_prefix(version.size());
  uint64_t checksum = 0;
  if (rest.size() >= sizeof checksum) std::memcpy(&checksum, rest.data(), sizeof checksum);
  rest.remove_prefix(std::min(rest.size(), sizeof checksum));
  const std::span bytes(reinterpret_cast<const uint8_t*>(rest.data()), rest.size());
  if (target::translate::checksum(bytes) != checksum) throw std::runtime_error(file.string() + " is damaged");
  target::StateIo io(bytes);
  SavedState state;
  travel(io, state);
  return state;
}

}  // namespace costar
