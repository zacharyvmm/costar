// A debugger on one machine of a world: the others stop with it, and nothing it
// does changes the run.
#include <doctest/doctest.h>

#include <deque>
#include <format>
#include <string>
#include <vector>

#include "costar/target/gdb.hpp"
#include "costar/world_debug.hpp"
#include "toy.hpp"

using namespace costar;
using target::GdbSession;

namespace {

constexpr uint32_t kTicker = 0, kCounter = 1, kHost = 2;

toy::Program ticking() { return toy::ticker(50'000); }
// The instruction after wfi: once per tick, or whatever else wakes it.
uint32_t woken() { return ticking().address("wait") + 4; }

// A ticker whose frames cross a wire to a passive machine, and a counter that
// never sleeps.  Halfway, the ticker is off for a while.
void build(World& world, uint64_t hz = 100'000'000) {
  world.add_machine(ticking().write("debugged_ticker"), toy::spec(hz));
  world.add_machine(toy::counter().write("debugged_counter"), toy::spec(hz));
  world.add_passive_machine({{.name = "link", .kind = DeviceKind::Channel}});
  world.connect({.endpoints = {{kTicker, "uart"}, {kHost, "link"}, {kCounter, "uart"}}, .latency = microseconds(3)});
  world.at(microseconds(120), kTicker, [&world] { world.machine(kTicker).set_register("pins", 1, 7); });
  world.at(microseconds(500), kTicker, [&world] { world.machine(kTicker).power_off(); });
  world.at(microseconds(700), kTicker, [&world] { world.machine(kTicker).power_on(); });
}
constexpr Time kEnd = microseconds(1000);

struct Script final : GdbSession::Line {
  explicit Script(std::vector<std::string> packets) : packets(packets.begin(), packets.end()) {}
  std::deque<std::string> packets;
  std::string output;
  void write(std::string_view bytes) override { output += bytes; }
  std::optional<std::string> read(bool wait) override {
    if (!wait) return "";
    if (packets.empty()) return std::nullopt;
    const std::string packet = packets.front();
    packets.pop_front();
    uint8_t sum = 0;
    for (const char c : packet) sum = static_cast<uint8_t>(sum + static_cast<uint8_t>(c));
    return std::format("${}#{:02x}", packet, sum);
  }
};

std::vector<std::string> talk(target::DebugTarget& target, std::vector<std::string> packets) {
  Script script(std::move(packets));
  GdbSession(target, script).serve();
  std::vector<std::string> answers;
  for (size_t at = 0; (at = script.output.find('$', at)) != std::string::npos;) {
    const size_t end = script.output.find('#', at);
    answers.push_back(script.output.substr(at + 1, end - at - 1));
    at = end;
  }
  return answers;
}

std::string breakpoint(uint32_t address) { return std::format("Z0,{:x},4", address); }

std::string whole_run(uint64_t hz) {
  World world;
  build(world, hz);
  world.run_until(kEnd);
  return world.trace().format();
}

const std::string kStopped = "T05swbreak:;thread:1;";

}  // namespace

TEST_CASE("the whole world stops when the debugged machine does") {
  World world;
  build(world);
  WorldDebugTarget target(world, kTicker, {.end = kEnd});
  Time last = 0;
  for (int i = 0; i < 6; ++i) {
    const std::vector<std::string> answers = talk(target, {"qSupported:swbreak+", breakpoint(woken()), "c"});
    REQUIRE(answers.at(2) == kStopped);
    CHECK(target.system().core().pc() == woken());
    CHECK(target.now() > last);
    last = target.now();
    CHECK(world.machine(kCounter).cpu().clock() <= last);
    CHECK(world.machine(kCounter).cpu().clock() + 100 >= last);
    CHECK(world.trace().records().back().at < last);
  }
  // 50 us apart, and once for the input pin.
  CHECK(last / 1000 == 250);
}

TEST_CASE("a debugged world makes the run that nobody debugs") {
  uint64_t hz = 100'000'000;
  SUBCASE("at 100 MHz") {}
  SUBCASE("at 7 GHz") { hz = 7'000'000'000; }
  World world;
  build(world, hz);
  std::string streamed;
  {
    WorldDebugTarget target(world, kTicker, {.end = kEnd});
    world.on_record(target.once([&](const TraceRecord& r) { streamed += format(r) + '\n'; }));
    REQUIRE(target.reversible());
    std::vector<std::string> packets{breakpoint(woken())};
    for (int i = 0; i < 5; ++i) packets.insert(packets.end(), {"c", "s", "s", "s", "bs", "bs", "bc", "c", "c"});
    // The rest without a stop, through the time that the machine is off.
    packets.insert(packets.end(), {std::format("z0,{:x},4", woken()), "c"});
    const std::vector<std::string> answers = talk(target, packets);
    CHECK(answers.back() == "W00");
  }
  world.run_until(kEnd);
  CHECK(world.trace().format() == whole_run(hz));
  CHECK(streamed == whole_run(hz));
}

TEST_CASE("in a world, a step is one instruction above 1 GHz too, and so is a step back") {
  World world;
  build(world, 7'000'000'000);
  WorldDebugTarget target(world, kTicker, {.end = kEnd});
  REQUIRE(talk(target, {"qSupported:swbreak+", breakpoint(woken()), "c"}).at(2) == kStopped);
  std::vector<std::pair<uint64_t, uint32_t>> places;
  const auto place = [&] { return std::pair{target.system().core().cycles(), target.system().core().pc()}; };
  for (int i = 0; i < 40; ++i) {
    places.push_back(place());
    talk(target, {"s"});
    if (target.system().core().idle_cycles() != 0) break;
    REQUIRE(place().first == places.back().first + 1);
  }
  REQUIRE(places.size() > 3);
  while (!places.empty()) {
    talk(target, {"bs"});
    CHECK(place() == places.back());
    places.pop_back();
  }
}

TEST_CASE("a debugger steps back through a world, and breakpoints outlive a power cycle") {
  World world;
  build(world);
  WorldDebugTarget target(world, kTicker, {.end = kEnd});
  const auto stop = [&](const char* how) { return talk(target, {breakpoint(woken()), how}).at(1); };
  std::vector<Time> stops;
  while (stop("c") != "W00") stops.push_back(target.now());
  // Ticks before it is off and after it, and the input: once when it changes, and
  // once when the machine is on again and finds it as it was left.
  CHECK(stops.back() / 1000 == 950);
  REQUIRE(stops.size() == 9 + 1 + 1 + 5);
  CHECK(stops[10] / 1000 == 700);
  CHECK(stops[11] / 1000 == 750);

  const auto pc = [&] { return target.system().core().pc(); };
  for (size_t i = stops.size(); i-- > 0;) {
    stop("bc");
    CHECK(target.now() == stops[i]);
    CHECK(pc() == woken());
  }
  CHECK(talk(target, {"bc"}).at(0) == "T05replaylog:begin;thread:1;");
  CHECK(target.now() == 0);
  stop("c");
  CHECK(target.now() == stops[0]);
  target.step_back();
  CHECK(pc() == woken() - 4);  // it went to sleep there
  CHECK(target.now() < microseconds(1));
  CHECK(world.trace().records().empty());
}

TEST_CASE("only a world that can be saved goes backwards, and only a target binary is debugged") {
  World world;
  build(world);
  world.at(1, [&world] { world.at(2, [] {}); });
  world.run_until(1);
  CHECK_FALSE(WorldDebugTarget(world, kTicker).reversible());
  CHECK_THROWS_AS(WorldDebugTarget(world, kHost), std::invalid_argument);
}
