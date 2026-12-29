#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "costar/time.hpp"
#include "costar/wires.hpp"

namespace costar {

// How soon what `machine` does at a time t can be felt elsewhere.  Paths that
// take no time are kept apart from the others, because their frames wait for
// the next quantum (World::set_quantum()): one that takes a moment can be
// faster.
struct Influence {
  uint32_t machine;
  bool at_once;  // over a path that takes no time
  Time delay;    // over the shortest path that takes some (kNever: there is none)

  bool operator==(const Influence&) const = default;
};

// `to` feels what `from` does after `delay`, over something other than a wire
// between channels: a pin's, or a bus that takes its own decisions.
struct Path {
  uint32_t from, to;
  Time delay;
};

// Every machine whose acts can reach `target` over `wires`, directly or
// through what other machines answer.  If the target is among them, the delay
// is that of the first answer to a frame of its own.
// `touches` lists pairs {a, b} where a acts on b directly, with no delay (a
// device model on a's bus that keeps its registers on b).
std::vector<Influence> influences_on(uint32_t target, size_t machines, const std::vector<Wire>& wires,
                                     const std::vector<std::pair<uint32_t, uint32_t>>& touches,
                                     const std::vector<Path>& paths = {});

}  // namespace costar
