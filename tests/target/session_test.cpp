// Scenarios and sessions with target binaries: boards, seeking from
// keyframes, clones, stopping at symbols, and the firmware's variables.
#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <future>
#include <string>
#include <vector>

#include "costar/session.hpp"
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

Scenario parse(const std::string& text) { return parse_scenario(text, "test.toml", {}, {}, toy_boards()); }

std::string quoted(const std::filesystem::path& file) { return "\"" + file.generic_string() + "\""; }

std::string target_machine(const std::string& name, const std::filesystem::path& file, const std::string& more = "") {
  return "[[machine]]\nname = \"" + name + "\"\nimage = " + quoted(file) + "\nboard = \"toy\"\n" + more + "\n";
}

// A ticker whose frames go to a machine without firmware, which can answer; a
// counter that never sleeps; and an EEPROM on a passive machine.
Scenario world_scenario() {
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
  return parse(text);
}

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
