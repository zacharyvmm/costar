#include "costar/lookahead.hpp"

#include <algorithm>
#include <functional>
#include <queue>
#include <utility>

namespace costar {

namespace {

// The shortest ways from a machine to the target: one that takes no time, and
// one that takes some.
struct Ways {
  bool at_once = false;
  Time delay = kNever;

  // Whether the way of `after` was shorter than what was known.
  bool add(Time after) {
    if (after == 0) return !std::exchange(at_once, true);
    if (after >= delay) return false;
    delay = after;
    return true;
  }
  // These, after a hop that takes `transit`.
  void add_through(Time transit, const Ways& rest) {
    if (rest.at_once) add(transit);
    if (rest.delay != kNever) add(time_add(transit, rest.delay));
  }
};

}  // namespace

// Dijkstra's algorithm from the target, against the direction frames travel,
// on ways that take no time and ways that take some.  Each kind follows a wire
// once, from the machine on it that is nearest the target: from any other the
// path would be longer.
std::vector<Influence> influences_on(uint32_t target, size_t machines, const std::vector<Wire>& wires,
                                     const std::vector<std::pair<uint32_t, uint32_t>>& touches,
                                     const std::vector<Path>& paths) {
  std::vector<std::vector<size_t>> wires_on(machines);
  for (size_t w = 0; w < wires.size(); ++w) {
    for (const Endpoint& endpoint : wires[w].endpoints) wires_on.at(endpoint.machine).push_back(w);
  }
  using Reached = std::pair<Time, uint32_t>;
  std::priority_queue<Reached, std::vector<Reached>, std::greater<>> nearest;
  std::vector<Ways> ways(machines);
  std::vector<bool> followed_at_once(wires.size(), false), followed_later(wires.size(), false);
  const auto reach = [&](uint32_t machine, Time after) {
    if (after != kNever && ways[machine].add(after)) nearest.push({after, machine});
  };
  reach(target, 0);
  while (!nearest.empty()) {
    const auto [after, machine] = nearest.top();
    nearest.pop();
    if (after != 0 && after > ways[machine].delay) continue;
    std::vector<bool>& followed = after == 0 ? followed_at_once : followed_later;
    for (const size_t w : wires_on[machine]) {
      if (followed[w]) continue;
      followed[w] = true;
      for (const Endpoint& sender : wires[w].endpoints) {
        reach(sender.machine, time_add(after, wires[w].shortest_transit()));
      }
    }
    for (const auto& [from, to] : touches) {
      if (to == machine) reach(from, after);
    }
    for (const Path& path : paths) {
      if (path.to == machine) reach(path.from, time_add(after, path.delay));
    }
  }

  // The target's own frames come back through whoever answers them, or on a
  // wire from it to itself, as one on which senders hear themselves is.  So does
  // what it does to its pins.
  Ways answer;
  for (const size_t w : wires_on[target]) {
    const Time transit = wires[w].shortest_transit();
    if (wires[w].echo || std::ranges::count(wires[w].endpoints, target, &Endpoint::machine) > 1) answer.add(transit);
    for (const Endpoint& answering : wires[w].endpoints) {
      if (answering.machine != target) answer.add_through(transit, ways[answering.machine]);
    }
  }
  for (const Path& path : paths) {
    if (path.from != target) continue;
    path.to == target ? static_cast<void>(answer.add(path.delay)) : answer.add_through(path.delay, ways[path.to]);
  }
  ways[target] = answer;

  std::vector<Influence> influences;
  for (uint32_t machine = 0; machine < machines; ++machine) {
    const auto& [at_once, delay] = ways[machine];
    if (at_once || delay != kNever) influences.push_back({machine, at_once, delay});
  }
  return influences;
}

}  // namespace costar
