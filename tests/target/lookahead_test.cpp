#include <doctest/doctest.h>

#include <map>
#include <random>
#include <vector>

#include "costar/lookahead.hpp"
#include "costar/next_events.hpp"

using namespace costar;

TEST_CASE("the next-event index agrees with a scan") {
  std::mt19937 random(1);
  for (const size_t machines : {1, 2, 3, 7, 8, 9, 100}) {
    NextEvents index;
    std::vector<Time> times;
    std::vector<uint32_t> due;
    for (size_t round = 0; round < 500; ++round) {
      if (times.size() < machines) {  // machines are added as it is used
        times.push_back(kNever);
        index.resize(times.size());
      }
      const auto id = static_cast<uint32_t>(random() % times.size());
      times[id] = random() % 4 == 0 ? kNever : random() % 50;
      if (random() % 2 == 0) {
        index.set(id, times[id]);
      } else {
        index.set_leaf(id, times[id]);
        index.rebuild();
      }
      CHECK(index.earliest() == *std::ranges::min_element(times));
      CHECK(index.of(id) == times[id]);
      const Time now = random() % 50;
      std::vector<uint32_t> expected;
      for (uint32_t m = 0; m < times.size(); ++m) {
        if (times[m] <= now) expected.push_back(m);
      }
      index.collect_due(now, due);
      CHECK(due == expected);
    }
  }
}

namespace {

std::map<uint32_t, Time> delays(uint32_t target, size_t machines, const std::vector<Wire>& wires,
                                const std::vector<std::pair<uint32_t, uint32_t>>& touches = {}) {
  std::map<uint32_t, Time> out;
  for (const Influence& i : influences_on(target, machines, wires, touches)) {
    CHECK_FALSE(i.at_once);
    out[i.machine] = i.delay;
  }
  return out;
}

Wire wire(uint32_t a, uint32_t b, Time latency) { return {.endpoints = {{a, "x"}, {b, "x"}}, .latency = latency}; }

}  // namespace

TEST_CASE("what a machine does is felt after the shortest path to the other") {
  // 0 -10- 1 -5- 2, and 0 -100- 2; 3 is alone.
  const std::vector<Wire> wires{wire(0, 1, 10), wire(1, 2, 5), wire(0, 2, 100)};
  CHECK(delays(0, 4, wires) == std::map<uint32_t, Time>{{0, 20}, {1, 10}, {2, 15}});
  CHECK(delays(2, 4, wires) == std::map<uint32_t, Time>{{0, 15}, {1, 5}, {2, 10}});
  CHECK(delays(3, 4, wires).empty());
}

TEST_CASE("transmission time counts, and so does what a model touches") {
  // 0 - 1 at 1 bit per 100 ns; a model on 1 acts on 2, which is wired to 3.
  std::vector<Wire> wires{wire(0, 1, 7), wire(2, 3, 3)};
  wires[0].bits_per_second = 10'000'000;
  CHECK(delays(0, 4, wires) == std::map<uint32_t, Time>{{0, 1614}, {1, 807}});
  CHECK(delays(3, 4, wires, {{1, 2}}) == std::map<uint32_t, Time>{{0, 810}, {1, 3}, {2, 3}, {3, 6}});
}

TEST_CASE("a path that takes a moment is kept beside one that takes no time") {
  // 0 and 1 share a wire that takes no time and one that takes 3; 2 is behind 1.
  const std::vector<Wire> wires{wire(0, 1, 0), wire(0, 1, 3), wire(1, 2, 0)};
  const std::vector<Influence> expected{{0, true, 3}, {1, true, 3}, {2, true, 3}};
  CHECK(influences_on(0, 3, wires, {}) == expected);
  const std::vector<Influence> through{{0, true, 3}, {1, true, 3}, {2, true, 3}};
  CHECK(influences_on(2, 3, wires, {}) == through);  // by way of 0 and back
}

TEST_CASE("a machine wired to itself hears itself") {
  CHECK(delays(0, 1, {wire(0, 0, 4)}) == std::map<uint32_t, Time>{{0, 4}});
}

TEST_CASE("a machine hears itself on a wire with an echo, before anyone can answer") {
  std::vector<Wire> wires{wire(0, 1, 4)};
  wires[0].echo = true;
  CHECK(delays(0, 2, wires) == std::map<uint32_t, Time>{{0, 4}, {1, 4}});
}
