// Worlds with machines that run ahead: horizons, frames, trace order,
// breakpoints and snapshots, with the toy chip (toy.hpp).
#include <doctest/doctest.h>

#include <algorithm>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "costar/target/target_cpu.hpp"
#include "costar/world.hpp"
#include "toy.hpp"

using namespace costar;

namespace {

using Build = std::function<void(World&)>;
const std::vector<DeviceSpec> kLink{{.name = "link", .kind = DeviceKind::Channel}};

std::filesystem::path echo_file(bool starts) {
  static const std::filesystem::path first = toy::echo(true).write("echo_first");
  static const std::filesystem::path second = toy::echo(false).write("echo_second");
  return starts ? first : second;
}
std::filesystem::path counter_file() {
  static const std::filesystem::path file = toy::counter().write("counter");
  return file;
}
std::filesystem::path ticker_file(uint32_t period) {
  return toy::ticker(period).write("ticker" + std::to_string(period));
}

struct Outcome {
  std::string trace;
  uint64_t steps;
  Time now;
  bool operator==(const Outcome&) const = default;
};
std::ostream& operator<<(std::ostream& out, const Outcome& o) {
  return out << o.steps << " steps, now " << o.now << "\n" << o.trace;
}

// Run to `until` with stops at multiples of `slice`.
Outcome run_in_slices(const Build& build, Time until, Time slice) {
  World world;
  build(world);
  for (Time at = std::min(until, slice); at < until; at += slice) world.run_until(at);
  world.run_until(until);
  return {world.trace().format(), world.steps(), world.now()};
}

void check_order(const Trace& trace) {
  CHECK(std::ranges::is_sorted(trace.records(), {}, [](const TraceRecord& r) { return std::pair(r.at, r.machine); }));
}

// Answers every frame at once, and counts them on machine 0's register.
struct Answer : Model {
  explicit Answer(uint32_t machine) : machine(machine) {}
  uint32_t machine;
  uint32_t count = 0;
  void receive(const Frame& frame, World& world) override {
    ++count;
    world.machine(machine).send("link", {static_cast<uint8_t>(frame.at(0) + 1)});
  }
  bool can_save() const override { return true; }
  void state(target::StateIo& io) override { io(count); }
};

// Reads machine 0's output pin and drives its input pin.
struct Follow : Plant {
  void step(Time, World& world) override {
    Machine& machine = world.machine(0);
    const uint32_t seen = machine.devices().get<Registers>("pins").values[0];
    machine.set_register("pins", 1, seen * 2);
  }
  bool can_save() const override { return true; }
};

}  // namespace

TEST_CASE("two target machines answer each other over a wire with latency, however the run is sliced") {
  const Build build = [](World& world) {
    world.add_machine(echo_file(true), toy::spec());
    world.add_machine(echo_file(false), toy::spec(33'000'000));
    world.connect({.endpoints = {{0, "uart"}, {1, "uart"}}, .latency = 700, .bits_per_second = 10'000'000});
  };
  const Outcome whole = run_in_slices(build, 40'000, kNever);
  CHECK(whole.trace.starts_with("90 m0 tx uart 01\n1590 m1 rx uart 01\n"));
  CHECK(std::ranges::count(whole.trace, '\n') > 50);
  for (const Time slice : {Time{10'000}, Time{777}, Time{10}, Time{1}}) CHECK(run_in_slices(build, 40'000, slice) == whole);
}

TEST_CASE("over a wire that takes no time, a frame arrives at the next quantum") {
  World world;
  world.set_quantum(500);
  world.add_machine(echo_file(true), toy::spec());
  world.add_machine(echo_file(false), toy::spec());
  world.add_passive_machine(kLink);  // doesn't run ahead: gets it at once
  world.connect({.endpoints = {{0, "uart"}, {1, "uart"}, {2, "link"}}});
  world.run_until(1'700);
  std::vector<std::string> frames;
  for (const TraceRecord& r : world.trace().records()) {
    if (r.label == "tx" || r.label == "rx") frames.push_back(format(r));
  }
  REQUIRE(frames.size() > 5);
  CHECK(frames[0] == "90 m0 tx uart 01");
  CHECK(frames[1] == "90 m2 rx link 01");
  CHECK(frames[2] == "500 m1 rx uart 01");
  CHECK(frames[3].starts_with("530 m1 tx uart 02"));
  CHECK(frames[4].starts_with("530 m2 rx link 02"));
  CHECK(frames[5] == "1000 m0 rx uart 02");
  check_order(world.trace());
  CHECK_THROWS_AS(world.set_quantum(0), std::invalid_argument);
}

TEST_CASE("a frame arrives exactly when a machine that never sleeps gets there") {
  World world;
  world.add_machine(counter_file(), toy::spec());
  world.add_passive_machine(kLink);
  world.connect({.endpoints = {{0, "uart"}, {1, "link"}}, .latency = 30});
  world.at(12'345, [&] { world.machine(1).send("link", {9}); });
  world.run_until(20'000);
  const std::vector<TraceRecord> passive = world.trace().for_machine(1);
  REQUIRE(passive.size() == 1);
  CHECK(format(passive[0]) == "12345 m1 tx link 09");
  const auto rx = std::ranges::find(world.trace().records(), "rx", &TraceRecord::label);
  REQUIRE(rx != world.trace().records().end());
  CHECK(format(*rx) == "12375 m0 rx uart 09");
  check_order(world.trace());
}

TEST_CASE("the trace is in time order through a sink too") {
  World world;
  std::string streamed;
  world.on_record([&](const TraceRecord& r) { streamed += format(r) + "\n"; });
  world.add_machine(ticker_file(1'700), toy::spec());
  world.add_machine(counter_file(), toy::spec());
  world.add_machine(ticker_file(900), toy::spec());
  world.add_passive_machine({{.name = "pins", .kind = DeviceKind::Registers}});
  for (Time at = 0; at < 100'000; at += 3'100) {
    world.at(at, 3, [&, at] { world.machine(3).set_register("pins", 0, static_cast<uint32_t>(at)); });
  }
  for (Time at = 5'000; at <= 100'000; at += 5'000) {
    world.run_until(at);
    CHECK(streamed == world.trace().format());  // nothing until now is kept back
  }
  check_order(world.trace());
  CHECK(world.trace().records().size() > 200);
}

TEST_CASE("plants and inputs act on a machine that runs ahead at their time") {
  const Build build = [](World& world) {
    world.add_machine(ticker_file(2'000), toy::spec());
    world.add_plant(std::make_unique<Follow>(), 5'000);
  };
  const Outcome whole = run_in_slices(build, 60'000, kNever);
  CHECK(whole.trace.find("5000 m0 set pins[1]=4\n") != std::string::npos);  // two ticks by then
  CHECK(run_in_slices(build, 60'000, 501) == whole);
}

TEST_CASE("a device model answers a target machine from a passive one") {
  const Build build = [](World& world) {
    world.add_machine(echo_file(true), toy::spec());
    world.add_passive_machine(kLink);
    world.add_model({1, "link"}, std::make_unique<Answer>(1));
    world.connect({.endpoints = {{0, "uart"}, {1, "link"}}, .latency = 0, .bits_per_second = 1'000'000});
  };
  const Outcome whole = run_in_slices(build, 100'000, kNever);
  CHECK(std::ranges::count(whole.trace, '\n') > 25);
  CHECK(run_in_slices(build, 100'000, 13) == whole);

  World world;
  world.add_machine(echo_file(true), toy::spec());
  CHECK_THROWS_WITH_AS(world.add_model({0, "uart"}, std::make_unique<Answer>(0)),
                       doctest::Contains("put it on a machine without an image"), std::invalid_argument);
}

TEST_CASE("power cycles lose RAM and keep persistent memory, and inputs hold their level") {
  // Counts boots in the backup memory and in RAM, and shows its input pin.
  const auto file = toy::program()
                        .li(1, toy::kBackup).load(2, 1).addi(2, 2, 1).store(2, 1).store(2, 13)
                        .li(1, toy::kRam).load(2, 1).addi(2, 2, 1).store(2, 1).store(2, 13)
                        .load(2, 11, 4).store(2, 13).label("wait").wfi().jump("wait").write("boots");
  World world;
  Machine& machine = world.add_machine(file, toy::spec());
  machine.set_register("pins", 1, 77);
  world.at(1'000, [&] { machine.power_off(); });
  world.at(2'000, [&] { machine.set_register("pins", 1, 78); });
  world.at(3'000, [&] { machine.power_on(); });
  world.run_until(5'000);
  std::vector<uint32_t> marks;
  for (const TraceRecord& r : world.trace().records()) {
    if (r.label == "mark") marks.push_back(r.value);
  }
  CHECK(marks == std::vector<uint32_t>{1, 1, 77, 2, 1, 78});
}

TEST_CASE("a power cycle keeps what each core has at the same address") {
  target::TargetSpec two = toy::spec();
  two.board.other_cores = {two.board.core};
  two.board.memories.back().cores = {0};
  two.board.memories.push_back({.name = "other backup", .base = toy::kBackup, .size = 0x400, .persistent = true, .cores = {1}});
  World world;
  Machine& machine = world.add_machine(toy::program().label("wait").wfi().jump("wait").write("two"), two);
  const auto bus = [&](size_t core) -> target::Bus& { return dynamic_cast<target::TargetCpu&>(machine.cpu()).system()->bus(core); };
  world.run_until(1'000);
  for (const size_t core : {0u, 1u}) REQUIRE(bus(core).load(toy::kBackup + 8, std::vector<uint8_t>(4, static_cast<uint8_t>(core + 1))));
  machine.power_off();
  machine.power_on();
  CHECK(bus(0).peek(toy::kBackup + 8, 4) == 0x0101'0101);
  CHECK(bus(1).peek(toy::kBackup + 8, 4) == 0x0202'0202);
}

TEST_CASE("firmware can stop itself, reset the chip, or do what costar can't") {
  World world;
  world.add_machine(toy::program().li(1, 3).store(1, 13, 12).write("stops"), toy::spec());
  world.add_machine(toy::program().trap().write("traps"), toy::spec());
  world.run_until(1'000);
  CHECK(world.trace().format().find("m0 stop 3\n") != std::string::npos);
  REQUIRE(world.failures().size() == 1);
  CHECK(world.failures()[0].machine == 1);
  CHECK(world.failures()[0].at == 90);
  CHECK(world.failures()[0].why.starts_with("a trap instruction (pc 0x"));
  CHECK(world.machine(1).cpu().state() == Cpu::State::Exited);
  CHECK(world.quiescent());
}

TEST_CASE("a watchdog resets a chip at its deadline, whether it sleeps or not") {
  // Marks every boot, starts the watchdog, then sleeps or loops for ever.
  const auto watched = [](bool sleeps) {
    toy::Program program = toy::program().li(1, 5).store(1, 13).li(1, 1'000).store(1, 13, 16).label("wait");
    if (sleeps) program.wfi();
    return program.jump("wait").write(sleeps ? "watched_asleep" : "watched_awake");
  };
  for (const bool sleeps : {true, false}) {
    CAPTURE(sleeps);
    const Build build = [file = watched(sleeps)](World& world) { world.add_machine(file, toy::spec()); };
    const Outcome whole = run_in_slices(build, 5'000, kNever);
    CHECK(std::ranges::count(whole.trace, '\n') == 5);
    for (const Time slice : {Time{700}, Time{333}, Time{10}}) CHECK(run_in_slices(build, 5'000, slice) == whole);
  }
}

TEST_CASE("an empty frame doesn't outrun what other machines count on") {
  // Machine 0 sends to the passive 1, whose model answers a machine that never sleeps, at once: the frame's
  // transmission is all the time there is between 0 and 2.
  const Build build = [](World& world) {
    world.add_passive_machine(kLink);
    world.add_passive_machine({{.name = "link", .kind = DeviceKind::Channel}, {.name = "out", .kind = DeviceKind::Channel}});
    world.add_machine(counter_file(), toy::spec());
    struct Relay : Model {
      void receive(const Frame&, World& world) override { world.machine(1).send("out", {1}); }
    };
    world.add_model({1, "link"}, std::make_unique<Relay>());
    world.connect({.endpoints = {{0, "link"}, {1, "link"}}, .bits_per_second = 1'000'000});
    world.connect({.endpoints = {{1, "out"}, {2, "uart"}}, .latency = 10});
    world.at(1'000, 0, [&world] { world.machine(0).send("link", {}); });
  };
  const Outcome whole = run_in_slices(build, 30'000, kNever);
  CHECK(whole.trace.find("m2 rx uart 01") != std::string::npos);
  CHECK(run_in_slices(build, 30'000, 10) == whole);
}

TEST_CASE("the world stops where a machine is about to execute a symbol") {
  World world;
  world.add_machine(counter_file(), toy::spec());
  world.add_machine(ticker_file(1'000), toy::spec(16'000'000));
  Machine& machine = world.machine(0);
  const uint64_t add = machine.find_variable("add").address;
  REQUIRE(world.run_to_breakpoint(0, add, kNever));
  const Time first = machine.cpu().clock();
  CHECK(world.now() == first - 1);
  CHECK(machine.read_variable("count", 0, 4) == Frame{0, 0, 0, 0});
  REQUIRE(world.run_to_breakpoint(0, add, kNever));
  CHECK(machine.cpu().clock() == first + 50);  // five instructions a round
  CHECK(machine.read_variable("count", 0, 4) == Frame{1, 0, 0, 0});

  // A write between two instructions is what the next one reads.
  REQUIRE(world.run_to_breakpoint(0, machine.find_variable("round").address, kNever));
  machine.write_variable("count", 1, Frame{0x12});
  REQUIRE(world.run_to_breakpoint(0, add, kNever));
  REQUIRE(world.run_to_breakpoint(0, add, kNever));
  CHECK(machine.read_variable("0x20000000", 0, 2) == Frame{0x03, 0x12});
  CHECK(world.trace().records().back().label == "mem");
  // The others got as far, and no further.
  CHECK(world.machine(1).cpu().clock() <= machine.cpu().clock() + 63);

  CHECK_FALSE(world.run_to_breakpoint(0, 0xffc, 50'000));
  CHECK(world.now() == 50'000);
  CHECK_THROWS_AS(machine.find_variable("nothing"), std::invalid_argument);
  CHECK_THROWS_AS(machine.read_variable("0x50000000", 0, 4), std::out_of_range);
}

TEST_CASE("a stop is over as soon as its machine goes on, if only within the same nanosecond") {
  World world;
  Machine& machine = world.add_machine(counter_file(), toy::spec(8'000'000'000));
  const uint64_t round = machine.find_variable("round").address;
  bool same_time = false;
  for (int i = 0; i < 8 && !same_time; ++i) {
    REQUIRE(world.run_to_breakpoint(0, round, kNever));
    const Position stopped = world.position();
    CHECK(stopped.stop.address == round);
    machine.cpu().set_breakpoint(round + 4, true);
    world.run_led_by(0, kNever);
    machine.cpu().set_breakpoint(round + 4, false);
    same_time = world.position().ahead_to == stopped.ahead_to;
    CHECK_FALSE(world.position().stop);
  }
  CHECK(same_time);
}

TEST_CASE("a passive machine has no breakpoints or memory, and says so") {
  World world;
  world.add_passive_machine(kLink);
  CHECK_THROWS_WITH_AS(world.run_to_breakpoint(0, 0, 100), doctest::Contains("no breakpoints"), std::invalid_argument);
  CHECK_THROWS_AS(world.machine(0).read_variable("x", 0, 1), std::invalid_argument);
}

TEST_CASE("a target binary needs a board, and a board a target binary") {
  World world;
  CHECK_THROWS_WITH_AS(world.add_machine(counter_file()), doctest::Contains("it needs a board"), std::invalid_argument);
  CHECK_THROWS_WITH_AS(world.add_machine("/dev/null", toy::spec()), doctest::Contains("a board needs a target binary"),
                       std::invalid_argument);
  CHECK(world.machine_count() == 0);
  world.run_until(10);  // what failed to start is forgotten
}

namespace {

// A random world: machines of every kind, wires of every speed, inputs, a
// model and a plant.
Build random_world(uint32_t seed) {
  return [seed](World& world) {
    std::mt19937 random(seed);
    const auto pick = [&](uint32_t limit) { return static_cast<uint32_t>(random() % limit); };
    world.set_quantum(1 + pick(3'000));
    world.add_machine(ticker_file(700 + 100 * pick(20)), toy::spec(20'000'000 + 1'000'000 * pick(200)));
    const uint32_t machines = 2 + pick(4);
    std::vector<Endpoint> endpoints{{0, "uart"}};
    for (uint32_t id = 1; id < machines; ++id) {
      const uint32_t kind = pick(5);
      if (kind == 0) {
        world.add_passive_machine(kLink);
      } else {
        const auto file = kind == 1 ? counter_file() : kind == 2 ? ticker_file(900) : echo_file(kind == 3);
        world.add_machine(file, toy::spec(8'000'000 + 1'000'000 * pick(300)));
      }
      endpoints.push_back({id, kind == 0 ? "link" : "uart"});
    }
    const auto latency = [&] { return pick(2) == 0 ? Time{0} : Time{pick(5'000)}; };
    for (uint32_t id = 1; id < machines; ++id) {
      world.connect({.endpoints = {endpoints[pick(id)], endpoints[id]},
                     .latency = latency(),
                     .bits_per_second = pick(2) * 4'000'000,
                     .byte_stream = pick(2) == 0,
                     .shared_medium = pick(2) == 0});
    }
    if (pick(2) == 0) world.connect({.endpoints = endpoints, .latency = latency()});  // a bus, closing loops
    if (pick(2) == 0) world.add_plant(std::make_unique<Follow>(), 1'000 + pick(5'000));
    if (endpoints[1].device == "link") world.add_model(endpoints[1], std::make_unique<Answer>(1));
    for (int i = 0; i < 6; ++i) {
      const uint32_t id = pick(machines);
      const Time at = pick(30'000);
      switch (pick(3)) {
        case 0: world.at(at, id, [&world, to = endpoints[id]] { world.machine(to.machine).deliver(to.device, {1, 2}); }); break;
        case 1: world.at(at, [&world, to = endpoints[id]] { world.machine(to.machine).send(to.device, {7}); }); break;
        case 2:
          world.at(at, id, [&world, id] { world.machine(id).power_off(); });
          world.at(at + pick(3'000), id, [&world, id] { world.machine(id).power_on(); });
          break;
      }
    }
  };
}

}  // namespace

TEST_CASE("random worlds run the same in slices of any size, and from a snapshot taken anywhere") {
  constexpr Time kEnd = 30'000;
#ifdef __SANITIZE_ADDRESS__
  constexpr uint32_t kWorlds = 40;  // about 30 times slower
#else
  constexpr uint32_t kWorlds = 150;
#endif
  size_t records = 0;
  for (uint32_t seed = 0; seed < kWorlds; ++seed) {
    CAPTURE(seed);
    const Build build = random_world(seed);
    World whole;
    build(whole);
    whole.run_until(kEnd);
    check_order(whole.trace());
    records += whole.trace().records().size();
    const Outcome expected{whole.trace().format(), whole.steps(), whole.now()};
    REQUIRE(run_in_slices(build, kEnd, 1 + seed % 40) == expected);
    REQUIRE(run_in_slices(build, kEnd, 1'000 + 13 * seed) == expected);

    World first;
    build(first);
    REQUIRE(first.can_save());
    first.run_until(seed * 199 % kEnd);
    World second;
    build(second);
    second.restore(first.save(), first.trace().records());
    CHECK(second.position() == first.position());
    second.run_until(kEnd);
    REQUIRE(Outcome{second.trace().format(), second.steps(), second.now()} == expected);
  }
  CHECK(records > 60 * kWorlds);
}
