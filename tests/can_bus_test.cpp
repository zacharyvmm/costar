#include <doctest/doctest.h>

#include <string>
#include <vector>

#include "costar/can_bus.hpp"
#include "costar/scenario.hpp"
#include "costar/world.hpp"
#include "costar_can.h"

using namespace costar;

namespace {

const std::string kMachines = R"(
[[machine]]
name = "a"
devices = [{ name = "can", kind = "channel" }]
[[machine]]
name = "b"
devices = [{ name = "can", kind = "channel" }]
[[machine]]
name = "c"
devices = [{ name = "can", kind = "channel" }]
)";
const std::string kBus = "[[can]]\nname = \"bus\"\nendpoints = [\"a.can\", \"b.can\", \"c.can\"]\nbits_per_second = 500000\n";
constexpr Time kBit = 2'000;

Frame can(uint32_t id, std::vector<uint8_t> data = {}) {
  Frame frame{static_cast<uint8_t>(id >> 24), static_cast<uint8_t>(id >> 16), static_cast<uint8_t>(id >> 8),
              static_cast<uint8_t>(id), static_cast<uint8_t>(data.size())};
  frame.insert(frame.end(), data.begin(), data.end());
  return frame;
}

struct Bench {
  World world;
  explicit Bench(const std::string& bus = kBus) { build_world(parse_scenario(kMachines + bus, "can.toml"), world); }

  void send(Time at, uint32_t machine, Frame frame, uint32_t flags = 0) {
    world.at(at, machine, [this, machine, frame, flags] { world.machine(machine).send("can", frame, flags); });
  }
  // A controller that wants to know: at 500 kbit/s, without CAN FD.
  void join(Time at, uint32_t machine, uint8_t options = 0, uint32_t rate = 500'000, uint32_t data_rate = 0) {
    Frame settings;
    for (const uint32_t bits : {rate, data_rate}) {
      for (int shift = 24; shift >= 0; shift -= 8) settings.push_back(static_cast<uint8_t>(bits >> shift));
    }
    settings.push_back(options);
    send(at, machine, settings, COSTAR_CAN_FLAGS(COSTAR_CAN_JOIN, 0));
  }
  void offer(Time at, uint32_t machine, Frame frame, uint32_t slot = 0, uint32_t options = 0) {
    send(at, machine, std::move(frame), COSTAR_CAN_FLAGS(COSTAR_CAN_OFFER, slot) | options);
  }
  // What a machine received, with the times if asked: "123 [1] 05", or a message's text.
  std::string heard(uint32_t machine, const std::string& label, bool times = false) const {
    std::string all;
    for (const TraceRecord& r : world.trace().records()) {
      if (r.machine != machine || r.label != label) continue;
      all += (times ? std::to_string(r.at) + " " : "") + *r.text + "\n";
    }
    return all;
  }
  int count(uint32_t machine, const std::string& label, const std::string& text = "") const {
    int found = 0;
    for (const TraceRecord& r : world.trace().records()) {
      found += r.machine == machine && r.label == label && (*r.text).find(text) != std::string::npos;
    }
    return found;
  }
};

}  // namespace

TEST_CASE("can: the length of a frame has its stuff bits") {
  // 44 bits and the intermission, and stuff bits: 4 zeros and the start of frame make 5, ...
  CHECK(can_length(can(0x555)).total() >= 47);
  CHECK(can_length(can(0x000)).total() > can_length(can(0x555)).total());
  CHECK(can_length(can(0x555, {0x55})).total() >= can_length(can(0x555)).total() + 8);
  const Frame fd = {0x20, 0, 5, 0x55, 0x81, 0x55};
  CHECK(can_length(fd).fast > 0);
  CHECK(can_length(fd).after == 12);
}

TEST_CASE("can: frames that start together arbitrate, and all wait for the bus") {
  Bench bench;
  bench.send(1000, 0, can(0x200, {1}));
  bench.send(1500, 1, can(0x100, {2}));  // within the first bit
  bench.send(9000, 2, can(0x080, {3}));  // too late for that
  bench.world.run_until(milliseconds(2));
  CHECK(bench.count(2, "rx") == 2);
  CHECK(bench.count(0, "rx") == 2);
  const Time first = 1000 + (can_length(can(0x100, {2})).total() - 3) * kBit;
  const Time second = first + (can_length(can(0x080, {3})).total()) * kBit;
  const Time third = second + (can_length(can(0x200, {1})).total()) * kBit;
  std::vector<Time> arrivals;
  for (const TraceRecord& r : bench.world.trace().records()) {
    if (r.label == "rx" && (arrivals.empty() || arrivals.back() != r.at)) arrivals.push_back(r.at);
  }
  CHECK(arrivals == std::vector<Time>{first, second, third});
}

TEST_CASE("can: a controller alone gets no acknowledgement and turns passive, not off") {
  Bench bench;
  bench.join(0, 0);
  bench.send(0, 1, {}, COSTAR_CAN_FLAGS(COSTAR_CAN_LEAVE, 0));
  bench.send(0, 2, {}, COSTAR_CAN_FLAGS(COSTAR_CAN_LEAVE, 0));
  bench.offer(100'000, 0, can(0x123, {1, 2}), 1);
  bench.world.run_until(milliseconds(20));
  CHECK(bench.count(0, "can", "error ack active tec=88 rec=0") == 1);
  CHECK(bench.count(0, "can", "error ack warning tec=96 rec=0") == 1);
  CHECK(bench.count(0, "can", "error ack passive tec=128 rec=0") > 10);
  CHECK(bench.count(0, "can", "bus-off") == 0);
  // Then somebody is there.
  bench.join(milliseconds(21), 1);
  bench.world.run_until(milliseconds(30));
  CHECK(bench.count(0, "can", "sent warning tec=127 rec=0") == 1);
  CHECK(bench.count(1, "rx") == 1);
}

TEST_CASE("can: a spoilt frame is sent again; enough of them turn the sender off, until it recovers") {
  Bench bench(kBus + "faults = [{ kind = \"corrupt\", until_ms = 10 }]\n");
  bench.join(0, 0);
  bench.join(0, 1);
  bench.offer(100'000, 0, can(0x123, {1, 2}));
  bench.world.run_until(milliseconds(12));
  CHECK(bench.count(0, "can", "error bit") == 32);
  CHECK(bench.count(0, "can", "bus-off tec=255") == 1);
  CHECK(bench.count(1, "rx") == 0);
  CHECK(bench.count(1, "can", "error stuff") == 32);
  bench.send(milliseconds(12), 0, {}, COSTAR_CAN_FLAGS(COSTAR_CAN_RECOVER, 0));
  bench.world.run_until(milliseconds(20));
  // 128 times 11 recessive bits later
  CHECK(bench.heard(0, "can", true).find(std::to_string(milliseconds(12) + 128 * 11 * kBit) + " can state active tec=0 rec=0") !=
        std::string::npos);
  CHECK(bench.count(0, "can", "sent active tec=0 rec=0") == 1);
  CHECK(bench.count(1, "rx") == 1);
}

TEST_CASE("can: one node's bit error makes it object, and everyone sees that") {
  Bench bench(kBus + "faults = [{ kind = \"corrupt\", until_us = 200, nodes = [\"c.can\"] }]\n");
  for (uint32_t machine = 0; machine < 3; ++machine) bench.join(0, machine);
  bench.offer(100'000, 0, can(0x123));
  bench.world.run_until(milliseconds(2));
  CHECK(bench.count(0, "can", "error form active tec=8 rec=0") == 1);
  CHECK(bench.count(2, "can", "error crc active tec=0 rec=9") == 1);
  CHECK(bench.count(1, "can", "error stuff active tec=0 rec=1") == 1);
  CHECK(bench.count(0, "can", "sent active tec=7 rec=0") == 1);
  CHECK(bench.count(2, "rx") == 1);
  CHECK(bench.count(2, "can", "state active tec=0 rec=8") == 1);
}

TEST_CASE("can: nodes that miss a frame don't notice; without any that heard it nobody acknowledges") {
  Bench deaf(kBus + "faults = [{ kind = \"drop\", nodes = [\"c.can\"] }]\n"), nobody(kBus + "faults = [{ kind = \"drop\", until_us = 150 }]\n");
  for (Bench* bench : {&deaf, &nobody}) {
    bench->join(0, 0);
    bench->offer(100'000, 0, can(0x123));
    bench->world.run_until(milliseconds(2));
  }
  CHECK(deaf.count(1, "rx") == 1);
  CHECK(deaf.count(2, "rx") == 0);
  CHECK(nobody.count(0, "can", "error ack") == 1);
  CHECK(nobody.count(1, "rx") == 1);
}

TEST_CASE("can: an error in the last bit makes a frame arrive twice") {
  Bench bench(kBus + "faults = [{ kind = \"duplicate\", until_us = 150 }]\n");
  bench.join(0, 0);
  bench.offer(100'000, 0, can(0x123));
  bench.world.run_until(milliseconds(2));
  CHECK(bench.count(1, "rx") == 2);
  CHECK(bench.count(0, "can", "sent") == 1);
}

TEST_CASE("can: one-shot frames give up, and mailboxes can be withdrawn") {
  Bench bench;
  bench.join(0, 0);
  bench.offer(100'000, 0, can(0x200), 0, COSTAR_CAN_ONE_SHOT);
  bench.send(100'000, 1, can(0x100));
  bench.send(100'000, 2, can(0x001));
  bench.offer(110'000, 0, can(0x300), 1);
  bench.send(120'000, 0, {}, COSTAR_CAN_FLAGS(COSTAR_CAN_WITHDRAW, 1));
  bench.world.run_until(milliseconds(2));
  CHECK(bench.count(0, "can", "lost arbitration") == 1);
  CHECK(bench.count(0, "can", "withdrawn") == 1);
  CHECK(bench.count(1, "rx") == 1);
  CHECK(bench.count(2, "rx") == 1);
}

TEST_CASE("can: a node at another bit rate disturbs the bus until it is passive") {
  Bench bench;
  bench.join(0, 0);
  bench.join(0, 1, 0, 250'000);
  bench.offer(100'000, 0, can(0x123));
  bench.world.run_until(milliseconds(10));
  CHECK(bench.count(0, "can", "error") > 5);
  CHECK(bench.count(0, "can", "sent") == 1);  // c acknowledges in the end
  CHECK(bench.count(1, "can", "passive") >= 1);
  CHECK(bench.count(1, "rx") == 0);
  CHECK(bench.count(2, "rx") == 1);
}

TEST_CASE("can: a node at another data bit rate disturbs only the frames that switch to it") {
  const std::string bus = kBus + "data_bits_per_second = 2000000\n";
  const Frame slow = {0x20, 0, 5, 0x55, 0x01, 0x55}, fast = {0x20, 0, 5, 0x55, 0x81, 0x55};
  for (const uint8_t options : {uint8_t{0}, uint8_t{COSTAR_CAN_JOIN_SILENT}}) {
    CAPTURE(options);
    Bench bench(bus);
    bench.join(0, 0, 0, 500'000, 2'000'000);
    bench.join(0, 1, options, 500'000, 1'000'000);
    bench.offer(100'000, 0, slow, 0);
    bench.offer(milliseconds(1), 0, fast, 1);
    bench.world.run_until(milliseconds(20));
    CHECK(bench.count(1, "rx") == 1);  // the slow one
    CHECK(bench.count(2, "rx") == 2);
    CHECK(bench.count(0, "can", "sent") == 2);
    if (options == 0) {
      CHECK(bench.count(0, "can", "error") > 5);
      CHECK(bench.count(1, "can", "passive") >= 1);
    } else {
      CHECK(bench.count(0, "can", "error") == 0);  // it only listens
    }
  }
  // The sender alone is at another rate: nobody can make sense of its data.
  Bench wrong(bus);
  wrong.join(0, 0, 0, 500'000, 1'000'000);
  wrong.offer(100'000, 0, fast);
  wrong.world.run_until(milliseconds(10));
  CHECK(wrong.count(0, "can", "bus-off") == 1);
  CHECK(wrong.count(1, "rx") + wrong.count(2, "rx") == 0);
}

TEST_CASE("can: a silent node at another bit rate hears nothing") {
  Bench bench;
  bench.join(0, 0);
  bench.join(0, 1, COSTAR_CAN_JOIN_SILENT, 250'000);
  bench.offer(100'000, 0, can(0x123));
  bench.world.run_until(milliseconds(2));
  CHECK(bench.count(0, "can", "error") == 0);
  CHECK(bench.count(1, "rx") == 0);
  CHECK(bench.count(2, "rx") == 1);
}

TEST_CASE("can: a node recovers while others keep the bus busy: the end of each frame counts") {
  Bench bench(kBus + "faults = [{ kind = \"corrupt\", until_ms = 10 }]\n");
  bench.join(0, 0);
  bench.offer(100'000, 0, can(0x001));
  for (int i = 0; i < 300; ++i) bench.send(milliseconds(12), 1, can(0x555));
  const Time asks = milliseconds(12) + 1'000;
  bench.send(asks, 0, {}, COSTAR_CAN_FLAGS(COSTAR_CAN_RECOVER, 0));
  bench.world.run_until(milliseconds(60));
  CHECK(bench.count(0, "can", "bus-off") == 1);
  // After 128 frames, whose length has the 3 bits that follow; then its own is the most urgent.
  const Time recovered = milliseconds(12) + 128 * Time{can_length(can(0x555)).total()} * kBit;
  CHECK(bench.heard(0, "can", true).find(std::to_string(recovered) + " can state active tec=0 rec=0\n") != std::string::npos);
  const Time sent = recovered + (can_length(can(0x001)).total() - 3) * kBit;
  CHECK(bench.heard(0, "can", true).find(std::to_string(sent) + " can sent active tec=0 rec=0\n") != std::string::npos);
  CHECK(bench.count(0, "rx") == 300 - 128);
}

TEST_CASE("can: a node that has recovered when a frame starts takes part in it") {
  Bench bench(kBus + "faults = [{ kind = \"corrupt\", until_ms = 10 }]\n");
  bench.join(0, 0);
  bench.offer(100'000, 0, can(0x001), 0, COSTAR_CAN_ONE_SHOT);
  for (int i = 1; i < 32; ++i) bench.offer(100'000 + i, 0, can(0x001), i % 3, COSTAR_CAN_ONE_SHOT);
  for (uint32_t other : {1u, 2u}) bench.send(milliseconds(11), other, {}, COSTAR_CAN_FLAGS(COSTAR_CAN_LEAVE, 0));
  bench.send(milliseconds(12), 0, {}, COSTAR_CAN_FLAGS(COSTAR_CAN_RECOVER, 0));
  // Another joins 5 bits before, so that its frame starts 6 bits after.
  const Time recovered = milliseconds(12) + 128 * 11 * kBit;
  bench.join(recovered - 5 * kBit, 1);
  bench.offer(recovered - 4 * kBit, 1, can(0x123));
  bench.world.run_until(milliseconds(20));
  CHECK(bench.heard(0, "can", true).find(std::to_string(recovered) + " can state active") != std::string::npos);
  // Acknowledged at once.  (It counted the errors of the frames that were spoilt.)
  CHECK(bench.heard(1, "can") == "can leave\ncan join 500000\ncan sent active tec=0 rec=32\n");
  CHECK(bench.count(0, "rx") == 1);
}

TEST_CASE("can: faults with rates of 0 and 1 are never and always") {
  const auto sent = [](const std::string& fault) {
    Bench bench(kBus + "faults = [{ " + fault + " }]\n");
    bench.join(0, 0);
    bench.offer(100'000, 0, can(0x123, {1, 2}), 0, COSTAR_CAN_ONE_SHOT);
    bench.world.run_until(milliseconds(2));
    const int whole = bench.count(0, "can", "sent");
    CHECK(whole + bench.count(0, "can", "error") == 1);
    return whole == 1 && bench.count(1, "rx") == 1;
  };
  for (const std::string kind : {"flip", "corrupt", "drop", "duplicate"}) {
    CAPTURE(kind);
    CHECK(sent("kind = \"" + kind + "\", probability = 0"));
    if (kind != "duplicate") CHECK_FALSE(sent("kind = \"" + kind + "\", probability = 1"));
    if (kind != "duplicate") CHECK_FALSE(sent("kind = \"" + kind + "\""));
  }
  CHECK(sent("kind = \"flip\", bit_rate = 0"));
  CHECK_FALSE(sent("kind = \"flip\", bit_rate = 1"));
  // Both: the bits of those frames that chance picks.
  CHECK(sent("kind = \"flip\", bit_rate = 1, probability = 0"));
  CHECK(sent("kind = \"flip\", bit_rate = 0, probability = 1"));
  CHECK_FALSE(sent("kind = \"flip\", bit_rate = 1, probability = 1"));
}

TEST_CASE("can: random errors repeat, and snapshots change nothing") {
  const std::string bus = kBus + "seed = 5\nfaults = [{ kind = \"flip\", bit_rate = 2e-3 }, { kind = \"drop\", probability = 0.1, nodes = [\"b.can\"] }]\n";
  const auto fill = [](Bench& bench) {
    bench.join(0, 0);
    bench.join(0, 1);
    for (int i = 0; i < 40; ++i) {
      bench.offer(milliseconds(1) + static_cast<Time>(i) * 200'000, 0, can(0x100 + i, {1, 2, 3, 4}), i % 3);
      bench.send(milliseconds(1) + static_cast<Time>(i) * 190'000, 2, can(0x110 + i, {5}));
    }
  };
  Bench whole(bus);
  fill(whole);
  CHECK(whole.world.machine(0).name() == "a");
  whole.world.run_until(milliseconds(30));
  CHECK(whole.count(0, "can", "error") > 2);
  Bench again(bus);
  fill(again);
  again.world.run_until(milliseconds(30));
  CHECK(again.world.trace().records() == whole.world.trace().records());
  // Host actions are not in a snapshot, so take it after the last.
  for (Time at = milliseconds(9); at < milliseconds(14); at += 777'777) {
    Bench first(bus), then(bus);
    fill(first);
    first.world.run_until(at);
    then.world.restore(first.world.save(), first.world.trace().records());
    then.world.run_until(milliseconds(30));
    CHECK(then.world.trace().records() == whole.world.trace().records());
  }
}

TEST_CASE("can: what a scenario can't say") {
  const auto rejected = [](const std::string& bus, const std::string& why) {
    std::string error;
    try {
      parse_scenario(kMachines + bus, "can.toml");
    } catch (const std::exception& e) {
      error = e.what();
    }
    CHECK_MESSAGE(error.find(why) != std::string::npos, error);
  };
  rejected("[[can]]\nendpoints = [\"a.can\", \"b.can\"]\n", "needs bits_per_second");
  rejected("[[can]]\nendpoints = [\"a.can\", \"a.can\"]\nbits_per_second = 500000\n", "endpoints list a.can twice");
  rejected(kBus + "faults = [{ kind = \"drop\", nodes = [\"a.can\", \"a.can\"] }]\n", "nodes list a.can twice");
  rejected("[[wire]]\nendpoints = [\"a.can\", \"b.can\", \"a.can\"]\n", "endpoints list a.can twice");
  rejected(kBus + kBus, "is on another bus or wire");
  rejected(kBus + "faults = [{ kind = \"delay\", delay_us = 1 }]\n", "on a CAN bus it is drop, corrupt, flip or duplicate");
  rejected(kBus + "faults = [{ kind = \"drop\", nodes = [\"a.lin\"] }]\n", "lin");
  rejected("[[wire]]\nendpoints = [\"a.can\", \"b.can\"]\nfaults = [{ kind = \"drop\", nodes = [\"a.can\"] }]\n", "only a CAN bus's faults have nodes");
}
