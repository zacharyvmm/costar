// What is done to a session that stands where run_to() stopped it: the same comes
// of it live, in a clone, from a file and after going back.
#include <doctest/doctest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <functional>
#include <iterator>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "costar/saved_state.hpp"
#include "costar/session.hpp"
#include "costar/session_engine.hpp"
#include "costar/world.hpp"
#include "elf_file.hpp"
#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target::riscv::test;
using target::Hook;

namespace {

constexpr uint32_t kWork = kCode + 0x100, kLeaf = kCode + 0x200, kTimer = kCode + 0x300, kSecond = kCode + 0x400, kStart = kCode + 0x500;

// main calls work(n) for ever, with n from 1 to 7, and stores what it returns; work
// calls leaf(n), which returns n + 1, and adds 10.  A timer interrupts every 300 ns.
// A second hart, if there is one, calls work(n), too, with n from 1 to 5.
std::filesystem::path calling_firmware() {
  using Kind = target::ElfImage::Symbol::Kind;
  Program program;
  program.li(sp, kData + 0x1000).li(t0, kTimer)({csrw(kMtvec, t0)});
  program.li(t0, kClint + 0x4000).li(t1, 2)({sw(t1, t0, 0), sw(zero, t0, 4)});  // mtimecmp
  program.li(t0, 0x80)({csrw(kMie, t0), addi(t0, zero, 8), csrw(kMstatus, t0)});
  program.li(s1, kData).li(s2, kWork).li(s0, 0);
  program({addi(s0, s0, 1), addi(a0, s0, 0), jalr(ra, s2), sw(a0, s1, 0), addi(t0, zero, 7), bne(s0, t0, -20)});
  program({addi(s0, zero, 0), beq(zero, zero, -28)});
  program.at(kWork)({addi(sp, sp, -16), sw(ra, sp, 12)});
  program.li(t0, kLeaf)({jalr(ra, t0), addi(a0, a0, 10), lw(ra, sp, 12), addi(sp, sp, 16), jalr(zero, ra)});
  program.at(kLeaf)({addi(a0, a0, 1), jalr(zero, ra)});
  program.at(kTimer)({addi(sp, sp, -16), sw(t0, sp, 0), sw(t1, sp, 4)});
  program.li(t0, kClint + 0x4000)({lw(t1, t0, 0), addi(t1, t1, 3), sw(t1, t0, 0)});
  program({lw(t0, sp, 0), lw(t1, sp, 4), addi(sp, sp, 16), kMret});
  // As far behind as makes both come to leaf at 35 ns.
  program.at(kSecond);
  for (int i = 0; i < 14; ++i) program({kNop});
  program.li(sp, kData + 0x2000).li(s1, kData).li(s2, kWork).li(s0, 0);
  program({addi(s0, s0, 1), addi(a0, s0, 0), jalr(ra, s2), sw(a0, s1, 0), addi(t0, zero, 5), bne(s0, t0, -20)});
  program({addi(s0, zero, 0), beq(zero, zero, -28)});
  program.at(kStart)({csrr(t0, 0xF14), bne(t0, zero, 16)}).li(t0, kCode)({jalr(zero, t0)}).li(t0, kSecond)({jalr(zero, t0)});
  const std::vector<target::ElfImage::Symbol> symbols = {{"main", kCode, 0x100, Kind::Function},
                                                         {"work", kWork, 0x24, Kind::Function},
                                                         {"leaf", kLeaf, 8, Kind::Function},
                                                         {"handler", kTimer, 0x40, Kind::Function},
                                                         {"main2", kSecond, 0x80, Kind::Function},
                                                         {"result", kData, 4, Kind::Object}};
  const target::ElfImage image = program.image();
  return target::write_elf("calling", target::elf_file(target::ElfImage::kRiscv, kStart, image.segments[0].bytes, symbols, kStart - kCode));
}

// "one", or two harts: "1", "50", ... is their quantum.
target::BoardSpec load_board(const std::string& name) {
  target::BoardSpec spec = board();
  if (name == "one") return spec;
  spec.core.name = "hart0";
  spec.other_cores = {spec.core};
  spec.other_cores[0].name = "hart1";
  spec.other_cores[0].params["mhartid"] = int64_t{1};
  spec.quantum = std::stoull(name);
  for (target::PeripheralSpec& part : spec.peripherals) {
    if (part.name == "clint") part.irq_cores = {0};
  }
  return spec;
}

const BoardSource& test_boards() {
  static const BoardSource boards{.load = [](const std::string& name, const std::vector<std::filesystem::path>&) { return load_board(name); },
                                  .types = &target::catalog()};
  return boards;
}

Scenario scenario_with(const std::string& more, const std::string& board = "one") {
  static const std::string file = calling_firmware().generic_string();
  return parse_scenario("[[machine]]\nname = \"mcu\"\nboard = \"" + board + "\"\nimage = \"" + file + "\"\n" + more, "test.toml", {}, {},
                        test_boards());
}

SessionStatus run(Session& session, Time until) {
  session.run(until);
  return session.stopped().get();
}

SessionStatus run_to(Session& session, const std::string& symbol, Time until) {
  session.run_to(0, symbol, until);
  return session.stopped().get();
}

// ── Ways to come to the point where a session is ──────────────────────

std::unique_ptr<Session> cloned(Session& session) { return session.clone(); }

std::unique_ptr<Session> from_a_file(Session& session) {
  const std::filesystem::path file = target::write_elf("stopped", {}).replace_extension(".costar");
  session.save_state(file);
  return std::make_unique<Session>(std::make_shared<const SessionSetup>(SessionSetup{
      .scenario = session.scenario(), .plants = {}, .state = std::make_shared<const SavedState>(read_state(file))}));
}

std::unique_ptr<Session> after_a_seek(Session& session) {
  std::unique_ptr<Session> copy = session.clone();
  copy->seek(copy->status().now);
  return copy;
}

std::unique_ptr<Session> from_a_save_point(Session& session) {
  std::unique_ptr<Session> copy = session.clone();
  const uint64_t point = copy->save_point();
  run(*copy, copy->status().now + 700);
  copy->restore_point(point);
  return copy;
}

using Way = std::pair<const char*, std::unique_ptr<Session> (*)(Session&)>;
constexpr Way kWays[] = {
    {"a clone", cloned}, {"a file", from_a_file}, {"a seek to now", after_a_seek}, {"a save point", from_a_save_point}};

// ── What a client sees ────────────────────────────────────────────────

std::vector<std::string> trace_of(Session& session) {
  Session::TraceCursor cursor;
  const std::vector<TraceRecord> records = *session.wait_trace(cursor, std::chrono::milliseconds(0));
  std::vector<std::string> lines;
  for (const TraceRecord& r : records) {
    lines.push_back(std::format("{} {} {} {}", r.at, r.label, r.value, *r.text));
  }
  return lines;
}

struct Seen {
  Time now;
  bool at_symbol;
  std::string error;
  std::vector<std::string> trace;
  std::vector<uint64_t> registers;
  Frame memory;
  bool operator==(const Seen&) const = default;
};

Seen seen(Session& session) {
  const SessionStatus status = session.status();
  Seen all{status.now, status.at_symbol, status.error, trace_of(session), {}, session.read_variable(0, "result")};
  for (const CpuRegister& reg : session.read_registers(0)) all.registers.push_back(reg.value);
  return all;
}

void check_same(const Seen& a, const Seen& b) {
  CHECK(a.now == b.now);
  CHECK(a.at_symbol == b.at_symbol);
  CHECK(a.error == b.error);
  CHECK(a.trace == b.trace);
  CHECK(a.registers == b.registers);
  CHECK(a.memory == b.memory);
}

Input add_hook(Hook hook) {
  return {.kind = Input::Kind::AddHook, .at = 0, .target = {0, ""}, .hook = std::make_shared<const Hook>(std::move(hook))};
}
Input remove_hook(const std::string& name) {
  return {.kind = Input::Kind::RemoveHook, .at = 0, .target = {0, ""}, .symbol = name};
}
Input return_from_call(int64_t value) { return {.kind = Input::Kind::ReturnFromCall, .at = 0, .target = {0, ""}, .result = value}; }

size_t count(const std::vector<std::string>& lines, const std::string& text) {
  size_t found = 0;
  for (const std::string& line : lines) found += ("\n" + line).find(text) != std::string::npos ? 1 : 0;
  return found;
}

}  // namespace

TEST_CASE("what is done at a symbol stop does the same live, in a clone, from a file and after a seek") {
  struct Change {
    const char* what;
    std::vector<Input> inputs;
    const char* seen;  // in the trace, at the time of the stop
  };
  const std::vector<Change> changes = {
      {"nothing", {}, ""},
      {"a hook that logs", {add_hook({.what = {"leaf"}, .name = "added"})}, "added: leaf"},
      {"a hook that answers", {add_hook({.what = {"leaf"}, .name = "added", .result = 7})}, "added: leaf"},
      {"a hook on the address", {add_hook({.on = Hook::On::Address, .what = {"leaf"}, .name = "added"})}, "added: 0x80000200 <leaf>"},
      {"two hooks", {add_hook({.what = {"leaf"}, .name = "one"}), add_hook({.what = {"leaf"}, .name = "added", .result = 3})}, "added: leaf"},
      {"one that is taken away again", {add_hook({.what = {"leaf"}, .name = "added"}), remove_hook("added")}, ""},
      {"no more hooks", {remove_hook("there")}, ""},
      {"a return", {return_from_call(9)}, ""},
      {"a hook, and a return", {add_hook({.what = {"leaf"}, .name = "added"}), return_from_call(9)}, ""},
  };
  for (const char* before : {"", "log_calls = \"leaf\"\n", "log_returns = \"leaf\"\n", "[[hook]]\ncall = \"leaf\"\nname = \"there\"\nreturn = 5\n"}) {
    CAPTURE(std::string(before));
    for (size_t i = 0; i < 2 * changes.size(); ++i) {
      const Change& change = changes[i / 2];
      const bool two = i % 2 != 0;
      CAPTURE(std::string(change.what));
      CAPTURE(two);
      Session live(scenario_with(before, two ? "50" : "one"), {});
      const SessionStatus stopped = run_to(live, "leaf", kNever);
      REQUIRE(stopped.at_symbol);
      std::vector<std::unique_ptr<Session>> early, late;
      for (const auto& [name, go] : kWays) early.push_back(go(live));
      for (const Input& input : change.inputs) live.input(input);
      for (const auto& [name, go] : kWays) late.push_back(go(live));

      run(live, stopped.now + 1000);
      const Seen reference = seen(live);
      const std::string at = "\n" + std::to_string(stopped.now + 1) + " ";
      // Not where a hook that was there answers the call.
      const size_t times = std::string(before).find("return = ") == std::string::npos ? 1 : 0;
      if (*change.seen != '\0' && !two) CHECK(count(reference.trace, at + "hook " + std::to_string(kLeaf) + " " + change.seen) == times);
      if (std::string(before).starts_with("log_") && !two) CHECK(count(reference.trace, at + "call") == 1);
      for (size_t way = 0; way < std::size(kWays); ++way) {
        CAPTURE(std::string(kWays[way].first));
        {
          INFO("changed there");
          for (const Input& input : change.inputs) early[way]->input(input);
          run(*early[way], stopped.now + 1000);
          check_same(seen(*early[way]), reference);
        }
        INFO("changed before that");
        run(*late[way], stopped.now + 1000);
        check_same(seen(*late[way]), reference);
      }
      live.seek(live.status().now);
      check_same(seen(live), reference);
    }
  }
}

TEST_CASE("a run to the symbol where it stands goes past it, also in a copy") {
  Session live(scenario_with("log_calls = \"leaf\"\n"), {});
  const SessionStatus first = run_to(live, "leaf", kNever);
  for (const auto& [name, go] : kWays) {
    CAPTURE(std::string(name));
    const std::unique_ptr<Session> copy = go(live);
    CHECK(copy->status().at_symbol);
    const SessionStatus second = run_to(*copy, "leaf", kNever);
    CHECK(second.at_symbol);
    CHECK(second.now > first.now);
    run(*copy, second.now + 1);
    CHECK(count(trace_of(*copy), "call") == 2);
  }
}

TEST_CASE("two cores that come to a function at the same time stop there one after the other, also in a copy") {
  for (const char* quantum : {"1", "50", "1000"}) {
    CAPTURE(std::string(quantum));
    Session live(scenario_with("log_calls = \"leaf\"\n", quantum), {});
    for (int stop = 0; stop < 40; ++stop) {
      CAPTURE(stop);
      std::vector<std::unique_ptr<Session>> copies;
      if (stop > 0) {
        for (const auto& [name, go] : kWays) copies.push_back(go(live));
      }
      if (stop % 3 == 2) live.input(return_from_call(stop));
      REQUIRE(run_to(live, "leaf", kNever).at_symbol);
      const Seen reference = seen(live);
      for (size_t way = 0; way < copies.size(); ++way) {
        CAPTURE(std::string(kWays[way].first));
        if (stop % 3 == 2) copies[way]->input(return_from_call(stop));
        run_to(*copies[way], "leaf", kNever);
        check_same(seen(*copies[way]), reference);
      }
    }
    const std::vector<std::string> trace = trace_of(live);
    CHECK(count(trace, "\n35 call") == 2);
  }
}

TEST_CASE("a return at a stop is that of the core that stopped, also when the run is replayed") {
  for (const int stops : {1, 2}) {  // both come to leaf at 35 ns: hart0 stops first
    CAPTURE(stops);
    Session live(scenario_with("log_returns = \"leaf\"\n", "1"), {});
    for (int stop = 0; stop < stops; ++stop) REQUIRE(run_to(live, "leaf", kNever).at_symbol);
    live.input(return_from_call(100));
    run(live, 45);
    const Seen reference = seen(live);
    const std::string stopped = stops == 1 ? "hart0" : "hart1", other = stops == 1 ? "hart1" : "hart0";
    CHECK(count(reference.trace, "35 return 100 " + stopped + ": leaf = 0x64 after 0 ns") == 1);
    CHECK(count(reference.trace, "37 return 2 " + other + ": leaf = 0x2 after 2 ns") == 1);
    live.seek(40);  // which does all of it again, with the input
    run(live, 45);
    check_same(seen(live), reference);
  }
}

TEST_CASE("an interrupt that a client lets in at a stop comes after the hooks there") {
  for (const char* before : {"log_calls = \"leaf\"\n", "[[hook]]\ncall = \"leaf\"\nname = \"there\"\nreturn = 5\n"}) {
    CAPTURE(std::string(before));
    for (const bool again : {false, true}) {  // with a breakpoint where it stands
      CAPTURE(again);
      const auto interrupts = [](uint8_t mstatus) {
        return Input{.kind = Input::Kind::WriteCpuRegister, .at = 0, .target = {0, ""}, .data = {mstatus, 0, 0, 0}, .symbol = "mstatus"};
      };
      const auto go_on = [&](Session& session) {
        session.input(add_hook({.what = {"leaf"}, .name = "added"}));
        session.input(interrupts(8));
        const Time now = session.status().now;
        if (again) run_to(session, "leaf", now + 1000);
        run(session, now + 1000);
        return seen(session);
      };
      Session live(scenario_with(before + std::string("[[hook]]\ncall = \"handler\"\nname = \"interrupt\"\n")), {});
      run(live, 250);
      live.input(interrupts(0));
      run(live, 700);  // one is waiting now
      REQUIRE(run_to(live, "leaf", kNever).at_symbol);
      std::vector<std::unique_ptr<Session>> copies;
      for (const auto& [name, go] : kWays) copies.push_back(go(live));
      const Seen reference = go_on(live);
      CHECK(count(reference.trace, "interrupt: handler") > 0);
      for (size_t way = 0; way < std::size(kWays); ++way) {
        CAPTURE(std::string(kWays[way].first));
        check_same(go_on(*copies[way]), reference);
      }
    }
  }
}

TEST_CASE("going back to the time of a stop comes to the point before it, whatever was kept there") {
  Session live(scenario_with("[[hook]]\ncall = \"leaf\"\nname = \"there\"\n"), {});
  const SessionStatus stopped = run_to(live, "leaf", kNever);
  for (const auto& [name, go] : kWays) {
    CAPTURE(std::string(name));
    const std::unique_ptr<Session> copy = go(live);
    const bool begins_there = std::string(name) == "a file";
    run(*copy, stopped.now + 1000);
    copy->seek(stopped.now);
    CHECK(copy->status().now == stopped.now);
    CHECK(copy->status().at_symbol == begins_there);
    if (!begins_there) copy->input(remove_hook("there"));
    run(*copy, stopped.now + 1);
    CHECK(count(trace_of(*copy), "there: leaf") == (begins_there ? 1 : 0));

    // What was given at the stop is still given there.
    const std::unique_ptr<Session> changed = go(live);
    changed->input(remove_hook("there"));
    run(*changed, stopped.now + 1000);
    changed->seek(stopped.now);
    CHECK(changed->status().at_symbol);
    run(*changed, stopped.now + 1);
    CHECK(count(trace_of(*changed), "there: leaf") == 1);
  }
}

TEST_CASE("an expected call and a logged one are seen although a hook answers them") {
  const auto failures = [](const std::string& expected, const std::string& more = "") {
    const Scenario scenario = scenario_with(more + "[[hook]]\ncall = \"leaf\"\nreturn = 7\n[[expect.call]]\nfunction = \"leaf\"\n" + expected);
    World world;
    build_world(scenario, world);
    world.run_until(1000);
    if (!more.empty()) CHECK(world.trace().format().find(" call leaf(") != std::string::npos);
    return check_expectations(scenario, world.trace()).size();
  };
  CHECK(failures("") == 0);
  CHECK(failures("times = 0\n") == 1);
  CHECK(failures("returns = 7\n", "log_calls = \"leaf\"\n") == 0);
  CHECK(failures("returns = 8\n") == 1);
}

TEST_CASE("a return that can't be is refused, and not in the run's history") {
  const std::string file = COSTAR_TARGET_TEST_DATA "/calls/riscv_ilp32.elf";
  Session session(parse_scenario("[[machine]]\nname = \"mcu\"\nboard = \"one\"\nimage = \"" + file + "\"\n", "test.toml", {}, {}, test_boards()), {});
  const auto refused = [&](const char* why) {
    CHECK_THROWS_WITH_AS(session.input(return_from_call(1)), doctest::Contains(why), std::invalid_argument);
  };
  run(session, 3);
  refused("no function is about to start");
  REQUIRE(run_to(session, "make_int", milliseconds(1)).at_symbol);
  session.input({.kind = Input::Kind::AddHook, .at = 0, .target = {0, ""}, .hook = std::make_shared<const Hook>(Hook{.what = {"make_int"}, .name = "x"})});
  session.input(return_from_call(1));
  refused("just been told to go on elsewhere");
  REQUIRE(run_to(session, "make_three", milliseconds(1)).at_symbol);
  refused("its result is a struct three, which a number can't stand for");
  const SessionStatus done = run_to(session, "done", milliseconds(1));
  CHECK(done.error.empty());
  CHECK(done.at_symbol);
  session.input(return_from_call(1));  // another stop
}

// ── Random sessions ───────────────────────────────────────────────────

namespace {

class Client {
 public:
  explicit Client(uint32_t seed) : random_(seed) {}

  uint32_t below(uint32_t end) { return random_() % end; }

  std::string scenario() {
    static const std::vector<std::string> some{"", "log_calls = \"leaf\"\n", "log_returns = \"*\"\n",
                                               "[[hook]]\nname = \"a\"\ncall = \"leaf\"\nreturn = 5\nskip = 2\n",
                                               "log_calls = \"*\"\nlog_accesses = \"*\"\n"};
    return some[below(static_cast<uint32_t>(some.size()))];
  }

  // Something to do to each of several sessions.  Whether it could be done.
  std::function<bool(Session&)> act() {
    const uint32_t kind = below(10);
    if (kind < 2) return [time = 1 + below(400)](Session& s) { return run(s, s.status().now + time).error.empty(); };
    if (kind < 6) {
      const std::string symbol = function();
      const uint32_t time = 200 + below(1500);
      return [=](Session& s) { return run_to(s, symbol, s.status().now + time).error.empty(); };
    }
    if (kind == 6) return given(remove_hook(name()));
    if (kind == 7) return given(return_from_call(below(8)));
    if (kind == 8 && below(2) == 0) {  // interrupts off, or on, when one may be waiting
      const auto mstatus = static_cast<uint8_t>(8 * below(2));
      return given({.kind = Input::Kind::WriteCpuRegister, .at = 0, .target = {0, ""}, .data = {mstatus, 0, 0, 0}, .symbol = "mstatus"});
    }
    return given(add_hook(hook()));
  }

 private:
  static std::function<bool(Session&)> given(const Input& input) {
    return [input](Session& s) {
      try {
        s.input(input);
        return true;
      } catch (const std::invalid_argument&) {  // no function is about to start
        return false;
      }
    };
  }
  std::string name() { return std::string(1, static_cast<char>('a' + below(4))); }
  std::string function() {
    static const std::vector<std::string> functions{"leaf", "leaf", "work", "work", "handler", std::format("0x{:x}", kLeaf + 4)};
    return functions[below(static_cast<uint32_t>(functions.size()))];
  }
  Hook hook() {
    Hook hook{.name = name()};
    hook.what = {function()};
    if (hook.what[0].starts_with("0x") || below(4) == 0) hook.on = Hook::On::Address;
    if (below(4) == 0) hook.after = below(3);
    if (below(3) == 0) hook.times = 1 + below(3);
    if (hook.on == Hook::On::Call) {
      const uint32_t also = below(5);
      if (also == 0 && hook.what[0] != "handler") hook.result = below(8);
      if (also == 1) hook.log_return = true;
      if (also == 2) hook.returned = std::to_string(below(20));
      if (also == 3) hook.arguments = {{"0", std::to_string(below(8))}};
    }
    if (below(4) == 0) hook.set = {{"a0", std::to_string(below(8))}};
    return hook;
  }

  std::mt19937 random_;
};

// With one hart, or with two and these quanta.
void check_sessions(const std::vector<std::string>& boards) {
  size_t stops = 0, changes_at_stops = 0, returns = 0, records = 0;
  for (uint32_t seed = 0; seed < 150; ++seed) {
    CAPTURE(seed);
    Client client(seed);
    const Scenario scenario = scenario_with(client.scenario(), boards[seed % boards.size()]);
    Session live(scenario, {});
    auto other = std::make_unique<Session>(scenario, PlantFactories{});
    run(live, 1), run(*other, 1);  // a seek to 0 does what happens then
    Time stop = 1, begins = 0;     // the last stop, and before what the other can't go back
    for (int step = 0; step < 14; ++step) {
      CAPTURE(step);
      const uint32_t way = client.below(8);
      CAPTURE(way);
      if (way < std::size(kWays)) {
        other = kWays[way].second(*other);
        CHECK(other->status().now == live.status().now);
        if (kWays[way].second == from_a_file) begins = live.status().now;
      }
      if (const Time back = client.below(2) == 0 ? stop : stop + client.below(200);
          client.below(6) == 0 && back > begins && back <= live.status().now) {
        live.seek(back), other->seek(back);
        ++returns;
      }
      const bool stood = live.status().at_symbol;
      const auto act = client.act();
      const Time before = live.status().now;
      const bool done = act(live);
      REQUIRE(act(*other) == done);
      if (stood && live.status().now == before && done) ++changes_at_stops;
      if (live.status().at_symbol) ++stops, stop = live.status().now;
      if (!live.status().error.empty()) break;
      REQUIRE(other->status().now == live.status().now);
      REQUIRE(other->status().at_symbol == live.status().at_symbol);
    }
    if (live.status().error.empty()) {
      const Time end = live.status().now + 1000;
      run(live, end);
      run(*other, end);
    }
    const Seen reference = seen(live);
    const Seen copied = seen(*other);
    check_same(copied, reference);
    records += reference.trace.size();
    if (!(copied == reference)) break;
  }
  // They aren't about nothing.
  CAPTURE(stops);
  CAPTURE(changes_at_stops);
  CAPTURE(returns);
  CAPTURE(records);
  CHECK(stops > 500);
  CHECK(changes_at_stops > 150);
  CHECK(returns > 50);
  CHECK(records > 3'000);
}

}  // namespace

TEST_CASE("any session goes on the same from copies of it, wherever they are made") { check_sessions({"one"}); }

TEST_CASE("any session of two cores goes on the same from copies of it, wherever they are made") {
  check_sessions({"1", "50", "1000"});
}
