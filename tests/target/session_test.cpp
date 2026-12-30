// Scenarios and sessions with target binaries: boards, seeking from
// keyframes, clones, stopping at symbols, and the firmware's variables.
#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <future>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "costar/cli.hpp"
#include "costar/cli_firmware.hpp"
#include "costar/saved_state.hpp"
#include "costar/session.hpp"
#include "costar/session_engine.hpp"
#include "costar/target/state_io.hpp"
#include "costar/target/translate/digest.hpp"
#include "toy.hpp"

using namespace costar;

namespace {

const BoardSource& toy_boards() {
  static const BoardSource boards{.load =
                                      [](const std::string& name, const std::vector<std::filesystem::path>&) {
                                        if (name != "toy") throw std::runtime_error("no board '" + name + "'");
                                        return toy::board(10'000'000);  // slow, for quick tests
                                      },
                                  .types = &toy::types()};
  return boards;
}

// The same with a stub, whose bit 0 is set once it was read.
const BoardSource& boards_with_a_stub() {
  static const target::Catalog types = [] {
    target::Catalog all = toy::types();
    all.peripherals["stub"] = target::catalog().peripherals.at("stub");
    return all;
  }();
  static const BoardSource boards{.load =
                                      [](const std::string& name, const std::vector<std::filesystem::path>& dirs) {
                                        target::BoardSpec board = toy_boards().load(name, dirs);
                                        board.peripherals.push_back({.type = "stub",
                                                                     .name = "clocks",
                                                                     .base = 0x4000'4000,
                                                                     .size = 0x20,
                                                                     .registers = {{.name = "ready", .offset = 0, .set = 1, .after_reads = 1}}});
                                        return board;
                                      },
                                  .types = &types};
  return boards;
}

Scenario parse(const std::string& text) { return parse_scenario(text, "test.toml", {}, {}, toy_boards()); }

std::string quoted(const std::filesystem::path& file) { return "\"" + file.generic_string() + "\""; }

std::string target_machine(const std::string& name, const std::filesystem::path& file, const std::string& more = "") {
  return "[[machine]]\nname = \"" + name + "\"\nimage = " + quoted(file) + "\nboard = \"toy\"\n" + more + "\n";
}

// A ticker whose frames go to a machine without firmware, which can answer; a
// counter that never sleeps; and an EEPROM on a passive machine.
const std::string& world_text() {
  static const std::string text =
      target_machine("ticker", toy::ticker(50'000).write("session_ticker"),
                     "devices = [{ name = \"console\", board_device = \"uart\" }]") +
      target_machine("counter", toy::counter().write("session_counter")) + R"(
[[machine]]
name = "host"
devices = [{ name = "link", kind = "channel" }, { name = "pins", kind = "registers" }]
[[wire]]
endpoints = ["ticker.console", "host.link", "counter.uart"]
latency_us = 3
bits_per_second = 1_000_000
[[input]]
at_ms = 4
target = "ticker.pins"
register = 1
value = 5
)";
  return text;
}
Scenario world_scenario() { return parse(world_text()); }

Input deliver(Time at, uint32_t machine, const char* device, uint8_t byte) {
  return {.kind = Input::Kind::Deliver, .at = at, .target = {machine, device}, .data = {byte}};
}

SessionStatus run(Session& session, Time until) {
  session.run(until);
  return session.stopped().get();
}

std::vector<TraceRecord> whole_trace(Session& session) {
  Session::TraceCursor cursor;
  return *session.wait_trace(cursor, std::chrono::milliseconds(0));
}

// Everything a client can see.
void check_same(Session& a, Session& b) {
  CHECK(a.status().now == b.status().now);
  CHECK(whole_trace(a) == whole_trace(b));
  const Snapshot left = a.inspect(), right = b.inspect();
  REQUIRE(left.machines.size() == right.machines.size());
  for (size_t m = 0; m < left.machines.size(); ++m) {
    CHECK(left.machines[m].cpu_state == right.machines[m].cpu_state);
    for (size_t d = 0; d < left.machines[m].devices.size(); ++d) {
      CHECK(left.machines[m].devices[d].registers == right.machines[m].devices[d].registers);
      CHECK(left.machines[m].devices[d].queued_frames == right.machines[m].devices[d].queued_frames);
    }
  }
  for (const uint32_t machine : {0u, 1u}) {
    CHECK(a.read_variable(machine, "0x20000000", 0, 0x1000) == b.read_variable(machine, "0x20000000", 0, 0x1000));
  }
}

}  // namespace

TEST_CASE("a scenario's target machines have their board's devices, under names of their own") {
  const Scenario s = world_scenario();
  REQUIRE(s.machines[0].devices.size() == 2);
  CHECK(s.machines[0].devices[0].name == "console");
  CHECK(s.machines[0].devices[1].name == "pins");
  CHECK(s.wires[0].endpoints[0] == Endpoint{0, "console"});

  World world;
  build_world(s, world);
  world.run_until(milliseconds(5));
  const std::string trace = world.trace().format();
  CHECK(trace.find(" m0 tx console 01\n") != std::string::npos);
  CHECK(trace.find(" m2 rx link 01\n") != std::string::npos);
  CHECK(trace.find("4000000 m0 set pins[1]=5\n") != std::string::npos);
}

TEST_CASE("a machine's memories hold several files, and each ELF's variables have its name") {
  toy::Program boot, app;
  boot.label("start").jump("start").variable("counter", toy::kRam);
  app.label("start").jump("start").variable("counter", toy::kRam + 8);
  const auto boot_file = boot.write("session_boot"), app_file = app.write("session_app");
  const Scenario s = parse("[[machine]]\nname = \"m\"\nboard = \"toy\"\nimages = [{ file = " + quoted(boot_file) +
                           ", name = \"boot\" }]\nsymbols = [{ file = " + quoted(app_file) + ", check = false }]\n");
  CHECK(s.machines[0].image == boot_file);
  Session session(s, {});
  CHECK(session.find_variable(0, "boot:counter").address == toy::kRam);
  CHECK(session.find_variable(0, "session_app:counter").address == toy::kRam + 8);
  CHECK_THROWS_WITH_AS(session.find_variable(0, "counter"), doctest::Contains("use boot:counter or session_app:counter"),
                       std::invalid_argument);
}

TEST_CASE("a scenario with a target machine that can't be is an error that says why") {
  const auto file = toy::counter().write("errors");
  const auto check = [](const std::string& text, const char* why) {
    CHECK_THROWS_WITH_AS(parse(text), doctest::Contains(why), std::runtime_error);
  };
  const std::string machine = "[[machine]]\nname = \"m\"\nimage = " + quoted(file) + "\n";
  check(machine, "machine 'm': errors.elf is a target binary, so it needs a board");
  check(machine + "board = \"other\"", "machine 'm': board 'other': no board 'other'");
  check(machine + "board = \"toy\"\nstack_check = false", "stack_check is for images built for the host");
  check(machine + "board = \"toy\"\ncpu = { ns_per_block = 1 }", "cpu is for images built for the host");
  check(machine + "board = \"toy\"\ndevices = [{ name = \"x\", kind = \"channel\" }]", "unknown key 'kind'");
  check(machine + "board = \"toy\"\ndevices = [{ name = \"x\" }]", "board_device");
  check(machine + "board = \"toy\"\ndevices = [{ name = \"x\", board_device = \"y\" }]", "board toy has no device \"y\"");
  check(machine + "board = \"toy\"\ndevices = [{ name = \"pins\", board_device = \"uart\" }]", "two devices are named 'pins'");
  check("[[machine]]\nname = \"m\"\nboard = \"toy\"", "a board goes with a target binary");
  check(machine + "images = [\"x\"]", "give either image or images");
  check(machine + "board = \"toy\"\nsymbols = \"x\"", "symbols must be an array of ELF files");
  const std::string images = "[[machine]]\nname = \"m\"\nboard = \"toy\"\nimages = [{ file = " + quoted(file);
  check(images + ", at = 1 }]", "images, file 1: unknown key 'at'");
  check(images + ", format = \"exe\" }]", "format must be elf, hex, srec, uf2, uimage or binary");
  check(images + ", name = \"a:b\" }]", "a name can't have a colon");
  check("quantum_us = 0", "the quantum must be positive");
  check(target_machine("m", file) + "[[input]]\ntarget = \"m.uart\"\nsymbol = \"count\"\nwrite = \"x\"", "is a machine");
  check(target_machine("m", file) + "[[input]]\ntarget = \"m\"\nsymbol = \"count\"\nregister = 1", "symbol goes with write");

  const std::string link = "[[machine]]\nname = \"p\"\ndevices = [{ name = \"i2c\", kind = \"channel\" }]\n";
  const Scenario touching = parse(target_machine("m", file) + link +
                                  "[[model]]\ntype = \"i2c-registers\"\nbus = \"p.i2c\"\naddress = 1\nregisters = \"m.pins\"");
  World world;
  CHECK_THROWS_WITH_AS(build_world(touching, world), doctest::Contains("a device model can't be on machine 0"),
                       std::invalid_argument);
  CHECK_THROWS_WITH_AS(world.add_machine(file, target::TargetSpec{.board = {.name = "b", .core = {.type = "rv32imac"}}}),
                       doctest::Contains("is for Arm, and board b has a rv32imac"), std::invalid_argument);
}

TEST_CASE("a scenario has hooks, calls that it expects, and a profile") {
  const std::string machine = target_machine("m", toy::counter().write("hooked"), "log_calls = [\"a\", \"b*\"]\nlog_accesses = \"uart\"");
  const Scenario s = parse(machine + R"(
[[hook]]
name = "failing"
call = ["alloc", "calloc"]
arguments = { size = 64, 1 = "x", zero = true }
skip = 2
times = 1
return = -12
from_ms = 1
[[hook]]
watch = "counter"
accesses = "write"
bytes = 2
[[expect.call]]
function = "led_set"
arguments = { on = true }
returns = 0
times = 3
before_ms = 7
[[expect.call]]
machine = "m"
function = "panic"
times = 0
[profile]
file = "cpu.folded"
from_ms = 2
)");
  using target::Hook;
  const std::vector<Hook>& hooks = s.machines[0].target->hooks;
  REQUIRE(hooks.size() == 6);
  CHECK(hooks[0].what == std::vector<std::string>{"a", "b*"});
  CHECK(hooks[0].name.empty());
  CHECK(hooks[1].on == Hook::On::Access);
  CHECK(hooks[2].returned == "0");  // what is only looked at comes before what may answer a call
  CHECK(hooks[2].until == milliseconds(7));
  CHECK(hooks[3].what == std::vector<std::string>{"panic"});
  CHECK(hooks[4].name == "failing");
  CHECK(hooks[4].what == std::vector<std::string>{"alloc", "calloc"});
  CHECK(std::ranges::is_permutation(hooks[4].arguments, std::vector<Hook::Named>{{"size", "64"}, {"1", "x"}, {"zero", "true"}}));
  CHECK((hooks[4].after == 2 && hooks[4].times == 1 && hooks[4].from == milliseconds(1)));
  CHECK(hooks[4].result == -12);
  CHECK((hooks[5].on == Hook::On::Watch && hooks[5].size == 2 && !hooks[5].reads && hooks[5].writes));
  REQUIRE(s.expectations.size() == 2);
  CHECK(s.expectations[0].times == 3);
  CHECK(s.expectations[0].call == "led_set(on=true) returning 0");
  CHECK_FALSE(s.expectations[1].present);
  REQUIRE(s.profile.has_value());
  CHECK(s.profile->from == milliseconds(2));

  const auto refused = [&](const std::string& text, const char* why) {
    CHECK_THROWS_WITH_AS(parse(machine + text), doctest::Contains(why), std::runtime_error);
  };
  refused("[[hook]]\nname = \"x\"", "hook 1 needs one of call, at, watch, interrupt and access");
  refused("[[hook]]\ncall = \"x\"\nat = \"y\"", "needs one of call");
  refused("[[hook]]\nwatch = \"x\"\nreturn = 1", "return goes with call");
  refused("[[hook]]\ninterrupt = \"x\"\nregisters = { r0 = 1 }", "registers goes with call or at");
  refused("[[hook]]\ncall = \"x\"\naccesses = \"write\"", "accesses goes with watch or access");
  refused("[[hook]]\nmachine = \"n\"\ncall = \"x\"", "n");
  refused("[[expect.call]]\nmachine = \"m\"", "function");
  refused("[profile]\nfrom_ms = 1", "needs a file");
  refused(target_machine("other", toy::counter().write("hooked")) + "[[hook]]\ncall = \"x\"", "needs a machine: several run target binaries");
  CHECK_THROWS_WITH_AS(parse("[[machine]]\nname = \"p\"\n[[hook]]\ncall = \"x\""), doctest::Contains("runs a target binary"), std::runtime_error);

  // Whether the firmware has them is known once it is there.
  World world;
  CHECK_THROWS_WITH_AS(build_world(s, world), doctest::Contains("a"), std::invalid_argument);
}

TEST_CASE("an input can write a variable of the firmware") {
  const Scenario s = parse(target_machine("m", toy::counter().write("variable")) + R"(
[[input]]
at_us = 100
target = "m"
symbol = "count"
offset = 2
write_hex = "01"
)");
  World world;
  build_world(s, world);
  world.run_until(microseconds(150));
  CHECK(world.trace().format().find("100000 m0 mem count+2 01\n") != std::string::npos);
  CHECK(world.machine(0).read_variable("count", 2, 2) == Frame{1, 0});
}

TEST_CASE("a seek gives the state and trace of a run from the start") {
  const Scenario s = world_scenario();
  Session session(s, {});
  run(session, milliseconds(33));
  session.input(deliver(milliseconds(41), 1, "uart", 7));
  session.input({.kind = Input::Kind::WriteVariable, .at = 0, .target = {1, ""}, .data = {1, 2, 3}, .offset = 1, .symbol = "count"});
  run(session, milliseconds(70));
  session.input({.kind = Input::Kind::Power, .at = milliseconds(75), .target = {0, ""}, .power = Input::Power::Reset});
  run(session, milliseconds(110));

  // Back, on, before the inputs and between them.  The reference replays
  // every step: it never had a keyframe to start from.
  for (const Time to : {milliseconds(100), milliseconds(72) + 123, milliseconds(41), milliseconds(33), milliseconds(5), Time{0}}) {
    CAPTURE(to);
    CHECK(session.seek(to).now == to);
    World reference;
    build_world(s, reference);
    reference.run_until(milliseconds(33) < to ? milliseconds(33) : to);
    if (to >= milliseconds(33)) {
      if (to >= milliseconds(41)) schedule_input(reference, deliver(milliseconds(41), 1, "uart", 7));
      schedule_input(reference, {.kind = Input::Kind::WriteVariable, .at = milliseconds(33), .target = {1, ""}, .data = {1, 2, 3}, .offset = 1, .symbol = "count"});
      reference.run_until(std::min(to, milliseconds(70)));
      if (to >= milliseconds(75)) schedule_input(reference, {.kind = Input::Kind::Power, .at = milliseconds(75), .target = {0, ""}, .power = Input::Power::Reset});
      reference.run_until(to);
    }
    CHECK(whole_trace(session) == reference.trace().records());
    for (const uint32_t machine : {0u, 1u}) {
      CHECK(session.read_variable(machine, "0x20000000", 0, 0x1000) == reference.machine(machine).read_variable("0x20000000", 0, 0x1000));
    }
  }
}

TEST_CASE("after a seek the run goes on as if inputs that were dropped had never been") {
  const Scenario s = world_scenario();
  Session session(s, {});
  run(session, milliseconds(12));
  session.input(deliver(milliseconds(60), 1, "uart", 9));  // waits in every keyframe until it is dropped
  run(session, milliseconds(90));
  session.seek(milliseconds(55));
  session.input(deliver(milliseconds(65), 1, "uart", 8));
  run(session, milliseconds(100));

  Session straight(s, {});
  run(straight, milliseconds(55));
  straight.input(deliver(milliseconds(65), 1, "uart", 8));
  run(straight, milliseconds(100));
  check_same(session, straight);

  session.seek(milliseconds(80));  // from a keyframe that knows of both
  straight.seek(milliseconds(80));
  check_same(session, straight);
}

TEST_CASE("long runs keep a bounded number of keyframes, and seeks from them stay exact") {
  const Scenario s = parse(target_machine("ticker", toy::ticker(3'000'000).write("slow")) +
                           target_machine("other", toy::ticker(7'000'000).write("slower")));
  Session session(s, {});
  run(session, milliseconds(5'000));
  for (const Time to : {milliseconds(4'321), milliseconds(1'234), milliseconds(3)}) {
    session.seek(to);
    Session straight(s, {});
    run(straight, to);
    check_same(session, straight);
  }
}

TEST_CASE("a clone of target machines goes on from the same point") {
  Session session(world_scenario(), {});
  run(session, milliseconds(17));
  session.input(deliver(milliseconds(20), 1, "uart", 3));
  const std::unique_ptr<Session> copy = session.clone();
  check_same(session, *copy);
  run(session, milliseconds(40));
  run(*copy, milliseconds(40));
  check_same(session, *copy);
  copy->seek(milliseconds(19));
  session.seek(milliseconds(19));
  check_same(session, *copy);
}

TEST_CASE("a session goes on from another's state in a file") {
  const Scenario s = world_scenario();
  const auto file = toy::ticker(50'000).write("session_state").replace_extension(".costar");
  Session session(s, {});
  run(session, milliseconds(2));
  session.input(deliver(milliseconds(3), 1, "uart", 7));  // still to come
  run(session, milliseconds(2) + 500);
  session.save_state(file);
  const auto setup = std::make_shared<const SessionSetup>(
      SessionSetup{.scenario = s, .plants = {}, .state = std::make_shared<const SavedState>(read_state(file))});
  Session again(setup);
  CHECK(again.status().now == milliseconds(2) + 500);
  check_same(session, again);
  run(session, milliseconds(400));
  run(again, milliseconds(400));  // long enough to drop keyframes
  check_same(session, again);
  again.seek(milliseconds(5));
  session.seek(milliseconds(5));
  check_same(session, again);
  const std::unique_ptr<Session> copy = again.clone();
  check_same(session, *copy);
  CHECK_THROWS_WITH_AS(again.seek(milliseconds(2)), doctest::Contains("started from a state at 2000500 ns"), std::invalid_argument);
}

TEST_CASE("a saved state goes on only with what its run depends on") {
  const auto scenario = [](const std::string& text) { return parse_scenario(text, "test.toml", {}, {}, boards_with_a_stub()); };
  const std::string text = world_text() + "[[hook]]\nmachine = \"ticker\"\nname = \"told\"\nat = \"0x20\"\nskip = 3\n";
  const Scenario s = scenario(text);
  World world;
  build_world(s, world);
  world.run_until(milliseconds(2));
  const SavedState saved = state_of(world, s, {});
  const auto refused = [&](const Scenario& other, const char* why) {
    CAPTURE(why);
    World again;
    build_world(other, again);
    CHECK_THROWS_WITH_AS(go_to_state(again, other, saved), doctest::Contains(why), std::runtime_error);
  };
  const auto goes_on = [&](const Scenario& other) {
    World again;
    build_world(other, again);
    CHECK_NOTHROW(go_to_state(again, other, saved));
    CHECK(again.trace().records() == world.trace().records());
  };
  goes_on(s);

  // None of these shows in the state at power-on, or in this one.
  Scenario other = s;
  other.inputs[0].value = 6;
  refused(other, "it has other inputs");
  other = s;
  other.inputs[0].at += 1;
  refused(other, "it has other inputs");
  other = s;
  other.machines[0].target->board.peripherals.back().registers[0].set = 2;
  refused(other, "machine 'ticker' has another board");
  other = s;
  other.machines[1].target->board.unmodelled = target::Unmodelled::Warn;
  refused(other, "machine 'counter' has another board");
  // Of a chip with several cores.
  const auto changes = [&](const std::function<void(target::BoardSpec&)>& change) {
    other = s;
    change(other.machines[1].target->board);
    refused(other, "machine 'counter' has another board");
  };
  changes([](target::BoardSpec& board) { board.other_cores.push_back(board.core); });
  changes([](target::BoardSpec& board) { board.quantum = 7; });
  changes([](target::BoardSpec& board) { board.core.name = "main"; });
  changes([](target::BoardSpec& board) { board.memories.at(0).cores = {0}; });
  changes([](target::BoardSpec& board) { board.peripherals.at(0).cores = {0}; });
  changes([](target::BoardSpec& board) { board.peripherals.at(0).irq_cores = {0}; });
  other = s;
  other.machines[0].target->hooks[0].name = "said";
  refused(other, "machine 'ticker' has other hooks");
  other = s;
  other.wires[0].latency += 1;
  refused(other, "it has other wires");
  other = s;
  other.quantum = microseconds(7);
  refused(other, "it has another quantum");

  // These don't matter to what comes.
  other = s;
  other.name = "another", other.duration = milliseconds(9), other.stall_limit = 12345;
  other.wires[0].protocol = "uart";
  other.machines[0].target->translate = target::translate::Mode::Off;
  other.profile = ProfileSpec{.files = {"cpu.folded"}};
  goes_on(other);
}

TEST_CASE("a saved state is of the firmware that ran, not of what its file holds since") {
  const auto file = toy::counter().write("session_rebuilt");
  const Scenario s = parse(target_machine("m", file));
  World world;
  build_world(s, world);
  world.run_until(milliseconds(1));
  toy::ticker(50'000).write("session_rebuilt");
  const SavedState saved = state_of(world, s, {});
  World rebuilt;
  build_world(s, rebuilt);
  CHECK_THROWS_WITH_AS(go_to_state(rebuilt, s, saved), doctest::Contains("machine 'm' has other firmware"), std::runtime_error);
  toy::counter().write("session_rebuilt");
  World same;
  build_world(s, same);
  CHECK_NOTHROW(go_to_state(same, s, saved));
}

TEST_CASE("a debugger's break changes no saved state, and leaves it") {
  const Scenario s = world_scenario();
  const auto run_to = [&](World& world, bool breaks) {
    if (breaks) world.break_at(milliseconds(3), [] {});  // still to come, as the input is
    build_world(s, world);
    world.run_until(milliseconds(2));
  };
  World plain, broken;
  run_to(plain, false), run_to(broken, true);
  for (World* from : {&plain, &broken}) {
    const SavedState saved = state_of(*from, s, {});
    for (const bool breaks : {false, true}) {
      World again;
      int stops = 0;
      build_world(s, again);
      go_to_state(again, s, saved);
      if (breaks) again.break_at(milliseconds(5), [&] { ++stops; });
      again.run_until(milliseconds(8));
      World whole;
      build_world(s, whole);
      whole.run_until(milliseconds(8));
      CHECK(again.trace().records() == whole.trace().records());
      CHECK(whole.trace().format().find("4000000 m0 set pins[1]=5") != std::string::npos);
      CHECK(stops == (breaks ? 1 : 0));
    }
  }
}

TEST_CASE("the command line saves a session's inputs again") {
  const auto scenario_file = toy::ticker(50'000).write("resaved").replace_extension(".toml");
  std::ofstream(scenario_file) << world_text();
  const Scenario s = load_scenario(scenario_file, {}, {}, toy_boards());
  const auto first = std::filesystem::path(scenario_file).replace_extension(".1.costar");
  const auto second = std::filesystem::path(scenario_file).replace_extension(".2.costar");
  Session session(s, {});
  run(session, milliseconds(2));
  session.input(deliver(milliseconds(6), 1, "uart", 7));
  run(session, milliseconds(2) + 500);
  session.save_state(first);

  std::vector<std::string> words{"costar", "run", scenario_file.string(), "--from-state", first.string(), "--until-ms", "3",
                                 "--save-state", second.string()};
  std::vector<char*> args;
  for (std::string& word : words) args.push_back(word.data());
  REQUIRE(cli::main(static_cast<int>(args.size()), args.data(), {}, toy_boards()) == 0);

  Session again(std::make_shared<const SessionSetup>(
      SessionSetup{.scenario = s, .plants = {}, .state = std::make_shared<const SavedState>(read_state(second))}));
  run(session, milliseconds(9));
  run(again, milliseconds(9));
  check_same(session, again);
}

TEST_CASE("a state that lacks an input that it waits for is refused") {
  const Scenario s = world_scenario();
  Session session(s, {});
  run(session, milliseconds(2));
  session.input(deliver(milliseconds(6), 1, "uart", 7));
  run(session, milliseconds(2) + 500);
  const auto file = toy::ticker(50'000).write("session_lacks").replace_extension(".costar");
  session.save_state(file);
  SavedState state = read_state(file);
  REQUIRE(state.inputs.size() == 1);
  state.inputs.clear();
  World world;
  build_world(s, world);
  CHECK_THROWS_WITH_AS(go_to_state(world, s, state), doctest::Contains("waits for an input at 6000000 ns"), std::runtime_error);
}

TEST_CASE("a file with a state says what it is, and asks for no more memory than it has bytes") {
  const Scenario s = world_scenario();
  World world;
  build_world(s, world);
  const auto file = toy::ticker(50'000).write("session_layout").replace_extension(".costar");
  write_state(file, state_of(world, s, {}));
  std::ifstream in(file, std::ios::binary);
  const std::string content{std::istreambuf_iterator<char>(in), {}};
  const size_t line = content.find('\n') + 1, end = content.find('\n', line);
  CHECK(content.substr(line, end - line).starts_with("format "));
  CHECK(content.substr(line, end - line).find(", costar ") != std::string::npos);

  const auto refused = [&](std::string changed, const char* why) {
    std::ofstream(file, std::ios::binary | std::ios::trunc) << changed;
    CHECK_THROWS_WITH_AS(read_state(file), doctest::Contains(why), std::runtime_error);
  };
  const size_t bits_at = content.find("-bit, ", line) - 2;
  REQUIRE(bits_at < end);
  std::string other = content;
  other.replace(bits_at, 2, "16");
  refused(other, "was saved by another costar");

  // A length that isn't there, with the right checksum.
  target::StateIo io;
  std::string scenario, overrides;
  Time at = 0;
  uint64_t parts = uint64_t{1} << 60;
  io(scenario, overrides, at, parts);
  const std::vector<uint8_t> bytes = io.take();
  const uint64_t checksum = target::translate::checksum(bytes);
  std::string damaged = content.substr(0, end + 1);
  damaged.append(reinterpret_cast<const char*>(&checksum), sizeof checksum);
  damaged.append(bytes.begin(), bytes.end());
  refused(damaged, "too short");
}

TEST_CASE("a machine's damaged state asks for no more memory than it has bytes, wherever it is damaged") {
  const Scenario s = parse("[[machine]]\nname = \"host\"\ndevices = [{ name = \"link\", kind = \"channel\" }]\n");
  World world;
  build_world(s, world);
  const World::Saved whole = world.save();
  REQUIRE(whole.size() == 2);
  const uint64_t many = uint64_t{1} << 58;
  size_t refused = 0;
  for (size_t at = 0; at + sizeof many <= whole[1].size(); ++at) {
    CAPTURE(at);
    World::Saved damaged = whole;
    std::memcpy(damaged[1].data() + at, &many, sizeof many);
    World again;
    build_world(s, again);
    try {
      again.restore(damaged, {});
    } catch (const std::runtime_error& error) {
      const std::string why = error.what();
      CHECK((why.find("too short") != std::string::npos || why == "snapshot: damaged"));
      ++refused;
    }
  }
  CHECK(refused > 2);
}

TEST_CASE("a session runs to a symbol, and past it") {
  Session session(world_scenario(), {});
  const auto run_to = [&](const char* symbol, Time until = kNever) {
    session.run_to(1, symbol, until);
    return session.stopped().get();
  };
  const SessionStatus first = run_to("add");
  CHECK(first.at_symbol);
  CHECK(session.read_variable(1, "count") == Frame{0, 0, 0, 0});
  const SessionStatus second = run_to("add");
  CHECK(second.at_symbol);
  CHECK(second.now == first.now + 500);  // five instructions
  CHECK(session.read_variable(1, "count") == Frame{1, 0, 0, 0});

  // A point a clone and an input find again.
  session.input({.kind = Input::Kind::WriteVariable, .at = 0, .target = {1, ""}, .data = {0, 9}, .symbol = "count"});
  const std::unique_ptr<Session> copy = session.clone();
  CHECK(copy->status().at_symbol);
  CHECK(run(session, milliseconds(3)).at_symbol == false);
  run(*copy, milliseconds(3));
  check_same(session, *copy);
  const std::vector<TraceRecord> before = whole_trace(session);
  session.seek(milliseconds(3));
  CHECK(whole_trace(session) == before);

  const SessionStatus missed = run_to("0x0", milliseconds(4));
  CHECK_FALSE(missed.at_symbol);
  CHECK(missed.now == milliseconds(4));
  CHECK_THROWS_AS(session.run_to(1, "nothing"), std::invalid_argument);
  CHECK_THROWS_WITH_AS(session.run_to(2, "add"), doctest::Contains("has no firmware"), std::invalid_argument);
  CHECK_THROWS_AS(session.run_to(9, "add"), std::invalid_argument);
}

TEST_CASE("a run counts how often a machine came to a symbol") {
  Session session(world_scenario(), {});
  const auto run_to = [&](uint64_t hits, Time until) {
    session.run({.until = until, .stop_at = SymbolStop{.machine = 1, .symbol = "add", .hits = hits}});
    return session.stopped().get();
  };
  const SessionStatus fifth = run_to(5, kNever);
  CHECK(fifth.at_symbol);
  CHECK(fifth.symbol_hits == 5);
  CHECK(session.read_variable(1, "count") == Frame{4, 0, 0, 0});
  // From there it isn't counted again.
  const SessionStatus rest = run_to(1'000'000, fifth.now + 1700);  // 500 ns each
  CHECK_FALSE(rest.at_symbol);
  CHECK(rest.symbol_hits == 3);
}

TEST_CASE("save points of worlds that can be saved are exact, wherever they are") {
  Session session(world_scenario(), {});
  session.run_to(1, "add", kNever);
  session.stopped().get();
  session.input(deliver(0, 0, "console", 7));  // queued at that point
  const uint64_t early = session.save_point();
  run(session, milliseconds(30));
  const uint64_t late = session.save_point();
  const std::vector<TraceRecord> whole = whole_trace(session);
  session.input(deliver(milliseconds(31), 0, "console", 8));
  run(session, milliseconds(35));

  Session other(world_scenario(), {});
  other.run_to(1, "add", kNever);
  other.stopped().get();
  other.input(deliver(0, 0, "console", 7));
  session.restore_point(early);
  CHECK(session.status().at_symbol);
  check_same(session, other);
  run(session, milliseconds(30));
  run(other, milliseconds(30));
  check_same(session, other);
  session.restore_point(late);
  CHECK(whole_trace(session) == whole);
  check_same(session, other);
  CHECK_THROWS_WITH_AS(session.restore_point(99), doctest::Contains("no save point 99"), std::invalid_argument);
}

TEST_CASE("the registers of a target machine's CPU are read, and changed by inputs") {
  Session session(world_scenario(), {});
  session.run_to(1, "add", kNever);
  session.stopped().get();
  const std::vector<CpuRegister> all = session.read_registers(1);  // the toy has one
  REQUIRE(all.size() == 1);
  CHECK(all[0].name == "pc");
  CHECK(all[0].bits == 32);
  const auto write = [&](const char* name) {
    session.input({.kind = Input::Kind::WriteCpuRegister, .at = 0, .target = {1, ""},
                   .data = {static_cast<uint8_t>(all[0].value), static_cast<uint8_t>(all[0].value >> 8)}, .symbol = name});
  };
  CHECK_THROWS_WITH_AS(write("r99"), doctest::Contains("no register r99"), std::invalid_argument);
  // Two instructions on, "add" has added; it starts again there.
  const Time then = session.status().now;
  run(session, then + 200);
  CHECK(session.read_registers(1)[0].value != all[0].value);
  write("pc");
  const std::unique_ptr<Session> copy = session.clone();
  run(session, milliseconds(1));
  run(*copy, milliseconds(1));
  std::vector<std::string> writes;
  for (const TraceRecord& record : whole_trace(session)) {
    if (record.label == "mem") writes.push_back(*record.text);
  }
  REQUIRE(writes.size() == 1);
  CHECK(writes[0].starts_with("cpu.pc+0 "));
  check_same(session, *copy);
  CHECK_THROWS_AS(session.read_registers(2), std::invalid_argument);  // it has no firmware
}

TEST_CASE("a RISC-V machine can start at a different address without moving its image") {
  const auto file = std::filesystem::path(COSTAR_TARGET_TEST_DATA) / "tooling" / "tooling.elf";
  const std::string text = "[[machine]]\nname = \"cpu\"\nboard = \"hifive1\"\nimage = " + quoted(file) + "\n";
  const auto scenario = [&](const std::string& more) { return parse_scenario(text + more, "test.toml", {COSTAR_BOARDS_DIR}); };
  const auto load = [&](const std::string& more) {
    const Scenario s = scenario(more);
    return target::load_firmware(file, *s.machines.front().target).image;
  };
  const auto original = load("");
  CHECK(original.entry == 0x2001'0000);
  const auto changed = load("entry = 0x20010002");
  CHECK(changed.entry == 0x2001'0002);
  REQUIRE_FALSE(original.segments.empty());
  REQUIRE(changed.segments.size() == original.segments.size());
  CHECK(changed.segments.front().address == original.segments.front().address);
  CHECK(load("entry = 0").entry == 0);
  CHECK_THROWS_WITH_AS(load("entry = 1"), doctest::Contains("even address"), std::invalid_argument);
  CHECK_THROWS_AS(scenario("entry = -1"), std::runtime_error);
  CHECK_THROWS_AS(scenario("entry = 0x100000000"), std::runtime_error);
  CHECK_THROWS_AS(parse("[[machine]]\nname = \"host\"\nentry = 0"), std::runtime_error);

  const auto arm = toy::counter().write("entry_arm");
  const auto s = parse(target_machine("arm", arm, "entry = 0"));
  CHECK_THROWS_WITH_AS(target::load_firmware(arm, *s.machines.front().target), doctest::Contains("RISC-V board"),
                       std::invalid_argument);
}

TEST_CASE("a bit field's size is that of its own bytes, not of its type") {
  const std::filesystem::path firmware = std::filesystem::path(COSTAR_TARGET_TEST_DATA) / "tooling" / "tooling.elf";
  const std::string text = "[[machine]]\nname = \"mcu\"\nboard = \"hifive1\"\nimage = " + quoted(firmware) + "\n";
  const std::filesystem::path boards = std::filesystem::path(COSTAR_BOARDS_DIR).parent_path() / "python" / "tests" / "boards";
  Session session(parse_scenario(text, "test.toml", {boards}), {});
  const FoundVariable trim = session.find_variable(0, "settings.trim");  // int trim : 5, then a bool
  CHECK(trim.bit_offset == 1);
  CHECK(trim.bit_size == 5);
  CHECK(trim.size == 1);
  CHECK(session.find_variable(0, "settings.total").size == 8);
}

TEST_CASE("a profile or coverage that one machine can't have leaves the others as they were") {
  const std::filesystem::path firmware = std::filesystem::path(COSTAR_TARGET_TEST_DATA) / "tooling" / "tooling.elf";
  const std::filesystem::path stripped = std::filesystem::temp_directory_path() / "costar_session_stripped.elf";
  {
    std::ifstream in(firmware, std::ios::binary);
    std::string bytes{std::istreambuf_iterator<char>(in), {}};
    REQUIRE(bytes.size() > 52);
    std::fill_n(bytes.begin() + 32, 4, '\0');  // e_shoff
    std::fill_n(bytes.begin() + 48, 4, '\0');  // e_shnum, e_shstrndx
    std::ofstream(stripped, std::ios::binary) << bytes;
  }
  static const target::Catalog types = [] {
    target::Catalog all = target::catalog();
    for (const auto& [name, make] : toy::types().cores) all.cores[name] = make;
    for (const auto& [name, make] : toy::types().peripherals) all.peripherals[name] = make;
    return all;
  }();
  const BoardSource boards{.load =
                               [](const std::string& name, const std::vector<std::filesystem::path>& dirs) {
                                 return name == "toy" ? toy::board(10'000'000) : board_files().load(name, dirs);
                               },
                           .types = &types};
  const auto machine = [](const char* name, const char* board, const std::filesystem::path& image) {
    return std::format("[[machine]]\nname = \"{}\"\nboard = \"{}\"\nimage = {}\n", name, board, quoted(image));
  };
  const std::filesystem::path dir = std::filesystem::path(COSTAR_BOARDS_DIR).parent_path() / "python" / "tests" / "boards";
  const auto scenario = [&](const std::string& second) {
    return parse_scenario(machine("first", "hifive1", firmware) + second, "test.toml", {dir}, {}, boards);
  };
  constexpr Time kEnd = milliseconds(2);
  const auto records_of = [](const Scenario& s, const std::function<void(World&)>& before) {
    World world;
    build_world(s, world);
    world.run_until(microseconds(100));
    before(world);
    world.run_until(kEnd);
    return world.trace().records();
  };

  // Its images have no symbols.
  const Scenario nameless = scenario(machine("second", "hifive1", stripped));
  const std::filesystem::path folded = std::filesystem::temp_directory_path() / "costar_session_cpu.folded";
  LocalEngine engine(std::make_shared<SessionSetup>(SessionSetup{.scenario = nameless}));
  for (int tries = 0; tries < 2; ++tries) {
    CHECK_THROWS_WITH_AS(engine.start_profile({.files = {folded}}), doctest::Contains("machine 'second' has no symbols"), std::runtime_error);
  }
  CHECK_THROWS_WITH_AS(engine.stop_profile(), "there is no profile to stop", std::invalid_argument);
  engine.start({.until = kEnd});
  while (engine.status().running) engine.run_slice();
  CHECK(engine.status().error.empty());
  CHECK(engine.status().now == kEnd);
  engine.seek(microseconds(100));
  CHECK(engine.status().now == microseconds(100));
  CHECK(!std::filesystem::exists(folded));

  // Its core can't be observed, which shows once the first one is.
  const Scenario unseen = scenario(machine("second", "toy", toy::counter().write("session_unseen")));
  const auto plain = records_of(unseen, [](World&) {});
  CHECK(!plain.empty());
  CHECK(records_of(unseen, [&](World& world) {
          CHECK_THROWS_WITH_AS(cli::FirmwareObservers(unseen, world, {.coverage = true}), doctest::Contains("this core can't be observed"),
                               std::runtime_error);
        }) == plain);
  // One that is never finished, as where a run fails.
  const Scenario alone = scenario("");
  CHECK(records_of(alone, [&](World& world) {
          const cli::FirmwareObservers unfinished(alone, world, {.coverage = true, .profile = ProfileSpec{.files = {folded}}});
          world.run_until(microseconds(200));
        }) == records_of(alone, [](World&) {}));
  std::filesystem::remove(stripped);
}

TEST_CASE("a run stops at the end of the quantum that has a matching record") {
  Session session(world_scenario(), {});
  session.run(milliseconds(50), false, TraceMatch{.machine = 0, .label = "tx", .value = std::nullopt});
  const SessionStatus status = session.stopped().get();
  const std::vector<TraceRecord> records = whole_trace(session);
  const auto tx = std::ranges::find(records, "tx", &TraceRecord::label);
  REQUIRE(tx != records.end());
  CHECK(status.now == tx->at / 1000 * 1000 + 999);
}

TEST_CASE("variables are checked when they are asked for") {
  Session session(world_scenario(), {});
  CHECK_THROWS_WITH_AS(session.read_variable(1, "cuont"), doctest::Contains("no symbol cuont"), std::invalid_argument);
  CHECK_THROWS_AS(session.read_variable(1, "0x20000000"), std::invalid_argument);  // how much?
  CHECK_THROWS_AS(session.read_variable(1, "count", 0, 1 << 20), std::out_of_range);
  CHECK_THROWS_AS(session.read_variable(1, "0xfffffffffffffff0", 0x20000010, 4), std::out_of_range);  // past the end, to RAM
  CHECK(session.read_variable(1, "count", 1).size() == 3);
  CHECK(session.read_variable(0, "0x40001004", 0, 4).size() == 4);  // a register that can be peeked at
  Input write{.kind = Input::Kind::WriteVariable, .at = 0, .target = {1, ""}, .data = {1}, .symbol = "0x40000000"};
  CHECK_THROWS_AS(session.input(write), std::out_of_range);  // a store there would send a byte
  session.input({.kind = Input::Kind::Power, .at = 0, .target = {1, ""}, .power = Input::Power::Off});
  run(session, milliseconds(1));
  CHECK_THROWS_WITH_AS(session.read_variable(1, "count"), doctest::Contains("off"), std::invalid_argument);
  write.symbol = "count";
  session.input(write);
  run(session, milliseconds(2));
  CHECK(session.status().error.empty());
  CHECK(std::ranges::count(whole_trace(session), TraceRecord{milliseconds(1), 1, "drop", 1, "count"}) == 1);
}

TEST_CASE("a target binary and an image built for the host talk to each other") {
  const auto scenario = [](int latency_us) {
    return parse(target_machine("mcu", toy::echo(true).write("beside_an_image")) + "[[machine]]\nname = \"rtos\"\nimage = " +
                 quoted(ECHO_IMAGE) + "\ndevices = [{ name = \"uart\", kind = \"channel\", irq = 1 }]\n" +
                 "[[wire]]\nendpoints = [\"mcu.uart\", \"rtos.uart\"]\nlatency_us = " + std::to_string(latency_us));
  };
  // Each byte goes there and back, and the target answers with the next one.
  Session session(scenario(10), {});
  run(session, microseconds(1'000));
  const std::vector<TraceRecord> records = whole_trace(session);
  const auto answers = std::ranges::count_if(records, [](const TraceRecord& r) { return r.machine == 1 && r.label == "tx"; });
  CHECK(answers == 49);  // 20 us on the wire each, and a few instructions
  CHECK(std::ranges::is_sorted(records, {}, &TraceRecord::at));

  // It replays (an image can't be saved), and runs on in a clone.
  session.seek(microseconds(405));
  const std::unique_ptr<Session> copy = session.clone();
  run(session, microseconds(700));
  session.run_to(0, "next", microseconds(1'000));
  CHECK(session.stopped().get().at_symbol);
  run(session, microseconds(1'000));
  run(*copy, microseconds(1'000));
  CHECK(whole_trace(session) == records);
  CHECK(whole_trace(*copy) == records);

  // Over a wire that takes no time, the image answers at once, and the target
  // gets that at the end of the quantum.
  Session close(scenario(0), {});
  run(close, microseconds(20));
  const std::vector<TraceRecord> quick = whole_trace(close);
  const auto received = std::ranges::find_if(quick, [](const TraceRecord& r) { return r.machine == 0 && r.label == "rx"; });
  REQUIRE(received != quick.end());
  CHECK(received->at == microseconds(1));
  CHECK((received - 1)->label == "tx");
  CHECK((received - 1)->machine == 1);
  CHECK((received - 1)->at < microseconds(1));
}
