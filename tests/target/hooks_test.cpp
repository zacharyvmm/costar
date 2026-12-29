// Hooks (hooks.hpp), on a RISC-V program without debug information.  With it,
// and on Arm: cli_tools.py.
#include <doctest/doctest.h>

#include <algorithm>
#include <format>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "called_program.hpp"
#include "costar/target/hooks.hpp"
#include "gdb_script.hpp"
#include "translate.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

struct Hooked {
  explicit Hooked(const std::vector<Hook>& wanted, Firmware of = called_firmware(), BoardSpec on = board())
      : firmware(std::move(of)), spec(std::move(on)), system(spec, firmware.image, out),
        hooks(firmware, spec, [this](Time at, std::string_view label, uint32_t, std::string text) {
          said.push_back(std::format("{}: {}", label, text));
          said_at = at;
          if (heard) heard();
        }) {
    hooks.attach(system);
    for (const Hook& hook : wanted) hooks.add(hook);
  }

  System::Stop run(Time horizon) {
    for (;;) {
      const System::Stop stop = system.run(horizon);
      if (stop != System::Stop::Sent) return stop;
    }
  }
  uint32_t result() { return system.bus().peek(kData, 4).value(); }
  size_t count(std::string_view text) const {
    return static_cast<size_t>(std::ranges::count_if(said, [&](const std::string& s) { return s.find(text) != std::string::npos; }));
  }

  std::vector<std::string> said;
  Time said_at = 0;  // the last of them
  std::function<void()> heard;  // whenever something was said
  Recorder out;
  Firmware firmware;
  BoardSpec spec;
  System system;
  Hooks hooks;
};

constexpr Time kEnd = 2000;

}  // namespace

TEST_CASE("hooks log the calls of the functions that a pattern names, and take no time") {
  Hooked plain({});
  plain.run(kEnd);
  CHECK(plain.said.empty());
  REQUIRE(plain.result() == 16);

  Hooked logged({{.on = Hook::On::Call, .what = {"w*", "leaf"}, .log_return = true}});
  logged.run(kEnd);
  REQUIRE(logged.said.size() == 20);
  CHECK(logged.said[0].starts_with("call: work(0x1, "));
  CHECK(logged.said[1].starts_with("call: leaf(0x1, "));
  CHECK(logged.said[2] == "return: leaf = 0x2 after 2 ns");
  CHECK(logged.said[3].starts_with("return: work = 0xc after "));
  CHECK(logged.result() == 16);
  CHECK(logged.system.cycles() == plain.system.cycles());
  CHECK(logged.out.events == plain.out.events);
}

TEST_CASE("a hook waits for arguments, a number of calls, and what a call returns") {
  Hooked third({{.on = Hook::On::Call, .what = {"work"}, .name = "third", .arguments = {{"0", "3"}}}});
  third.run(kEnd);
  REQUIRE(third.said.size() == 1);
  CHECK(third.said[0].starts_with("hook: third: work(0x3, "));

  Hooked some({{.on = Hook::On::Call, .what = {"leaf"}, .after = 1, .times = 2}});
  some.run(kEnd);
  CHECK(some.said.size() == 2);
  CHECK(some.count("leaf(0x2") == 1);
  CHECK(some.count("leaf(0x3") == 1);

  Hooked returned({{.on = Hook::On::Call, .what = {"leaf"}, .returned = "5"}});
  returned.run(kEnd);
  REQUIRE(returned.said.size() == 1);
  CHECK(returned.said[0] == "return: leaf = 0x5 after 2 ns");

  // What that sets it sets then, and only then.
  Hooked sets({{.on = Hook::On::Call, .what = {"leaf"}, .returned = "5", .set = {{"a0", "42"}}}});
  std::vector<uint32_t> results;
  sets.system.set_breakpoint(kWork + 24, true);
  while (sets.run(kEnd) == System::Stop::Breakpoint) results.push_back(static_cast<uint32_t>(sets.system.core().read_register(a0)));
  CHECK(results == std::vector<uint32_t>{12, 13, 14, 52, 16});
  CHECK(sets.said == std::vector<std::string>{"return: leaf = 0x5 after 2 ns"});
  Hooked elsewhere({{.on = Hook::On::Call, .what = {"leaf"}, .from = 1000, .returned = "5", .set = {{"a0", "42"}}}});
  elsewhere.run(kEnd);
  CHECK(elsewhere.result() == 16);
  // The program can go elsewhere then: work() leaves out its addition.
  Hooked leads({{.on = Hook::On::Call, .what = {"leaf"}, .returned = "6", .set = {{"pc", std::format("0x{:x}", kWork + 24)}}}});
  leads.run(kEnd);
  CHECK(leads.result() == 6);

  Hooked wrong({{.on = Hook::On::Call, .what = {"leaf"}, .arguments = {{"size", "3"}}}});
  CHECK_THROWS_WITH_AS(wrong.run(kEnd), doctest::Contains("leaf has no argument size"), std::runtime_error);
  const std::string many = "12345678901234567890123";
  Hooked far({{.on = Hook::On::Call, .what = {"leaf"}, .arguments = {{many, "3"}}}});
  CHECK_THROWS_WITH_AS(far.run(kEnd), doctest::Contains(("leaf has no argument " + many).c_str()), std::runtime_error);
}

TEST_CASE("a hook answers a call in the function's place, and sets registers") {
  Hooked failing({{.on = Hook::On::Call, .what = {"leaf"}, .after = 4, .result = -12}});
  failing.run(kEnd);
  CHECK(failing.result() == static_cast<uint32_t>(-12 + 10));
  CHECK(failing.count("call: leaf(0x5") == 1);

  // Its caller goes on at an address that has a hook as well.
  Hooked both({{.on = Hook::On::Call, .what = {"leaf"}, .log = false, .result = 7},
               {.on = Hook::On::Address, .what = {"work+20"}, .set = {{"a0", "0x64"}}}});
  both.run(kEnd);
  CHECK(both.count("address: ") == 5);
  CHECK(both.result() == 110);

  Hooked negative({{.on = Hook::On::Call, .what = {"leaf"}, .set = {{"a0", "-3"}}}});
  negative.run(kEnd);
  CHECK(negative.result() == 8);
}

TEST_CASE("what an answered call is told to comes before the hook that answers it") {
  Hooked hooked({{.on = Hook::On::Call, .what = {"leaf"}, .name = "answers", .result = 7}});
  hooked.hooks.add_first({.on = Hook::On::Call, .what = {"leaf"}, .log_return = true});
  hooked.hooks.add_first({.on = Hook::On::Call, .what = {"leaf"}, .name = "sevens", .returned = "7"});
  hooked.system.set_breakpoint(kWork + 20, true);  // where the third returns to
  for (int calls = 0; calls < 3; ++calls) REQUIRE(hooked.run(kEnd) == System::Stop::Breakpoint);
  CHECK(hooked.count("call: leaf(") == 3);
  CHECK(hooked.count("hook: answers: leaf(") == 3);
  CHECK(hooked.count("return: leaf = 0x7") == 3);
  CHECK(hooked.count("hook: sevens: leaf = 0x7") == 3);
  CHECK(hooked.said[0].starts_with("call: "));

  hooked.hooks.add_first({.on = Hook::On::Call, .what = {"leaf"}, .log_return = true});  // it has that
  hooked.system.set_breakpoint(kWork + 20, false);
  hooked.run(kEnd);
  CHECK(hooked.count("call: leaf(") == 5);
  CHECK(hooked.count("hook: answers: leaf(") == 5);
}

TEST_CASE("a trap's handler has no caller that a hook could return to") {
  const Hook answered{.on = Hook::On::Call, .what = {"handler"}, .result = 0};
  Hooked refused({answered});
  CHECK_THROWS_WITH_AS(refused.run(kEnd), "a hook can't return from handler, which handles an exception: it has no caller to return to",
                       std::runtime_error);

  // ra is main's, still: what returns there isn't the handler.
  Hooked logged({{.on = Hook::On::Call, .what = {"handler"}, .log_return = true}});
  logged.run(kEnd);
  CHECK(logged.count("call: handler(") == 1);
  CHECK(logged.count("return: ") == 0);

  // Nor after that hook, or one before it, has given it something in ra.
  const std::vector<Hook::Named> link{{"ra", std::format("0x{:x}", kLeaf)}};
  Hook gives = answered;
  gives.set = link;
  const Hook first{.on = Hook::On::Address, .what = {"handler"}, .set = link};
  for (const std::vector<Hook>& hooks : {std::vector{gives}, std::vector{first, answered}}) {
    Hooked given(hooks);
    CHECK_THROWS_WITH_AS(given.run(kEnd), doctest::Contains("a hook can't return from handler, which handles an exception"),
                         std::runtime_error);
  }
  Hook waits = gives;
  waits.result = {};
  waits.log_return = true;
  waits.set = {{"ra", std::format("0x{:x}", kCode + 0x74)}};  // where the interrupt came, after main's WFI
  Hooked waiting({waits});
  waiting.run(kEnd);
  CHECK(waiting.count("call: handler(") == 1);
  CHECK(waiting.count("return: ") == 0);

  // A snapshot in the handler knows that it is one.
  Hooked stopped({});
  stopped.system.set_breakpoint(kTimer, true);
  REQUIRE(stopped.run(kEnd) == System::Stop::Breakpoint);
  Hooked later({});
  later.system.restore(stopped.system.save());
  CHECK(later.system.core().pc() == kTimer);
  CHECK(!later.system.core().returns_to().has_value());
}

TEST_CASE("hooks at variables, interrupts and peripherals' registers") {
  Hooked watching({{.on = Hook::On::Watch, .what = {"result"}, .reads = false}, {.on = Hook::On::Interrupt, .what = {"timer*"}}});
  watching.run(kEnd);
  CHECK(watching.count("watch: write 0x80004000 <result> = 0xc, in main") == 1);
  CHECK(watching.count("watch: ") == 5);
  CHECK(watching.count("interrupt: timer interrupt (7), handler") == 1);

  Hooked accesses({{.on = Hook::On::Access, .what = {"clint"}, .reads = false}});
  accesses.run(kEnd);
  CHECK(accesses.count("access: write clint") == 3);
  CHECK(accesses.count("in main") == 2);
  CHECK(accesses.count("in handler") == 1);
}

TEST_CASE("a debugger's breakpoint and a hook share an address") {
  Hooked hooked({{.on = Hook::On::Call, .what = {"leaf"}}});
  hooked.system.set_breakpoint(kLeaf, true);
  CHECK(hooked.run(kEnd) == System::Stop::Breakpoint);
  CHECK(hooked.said.size() == 1);
  CHECK(hooked.run(kEnd) == System::Stop::Breakpoint);
  CHECK(hooked.said.size() == 2);
  hooked.system.set_breakpoint(kLeaf, false);
  CHECK(hooked.run(kEnd) == System::Stop::Horizon);
  CHECK(hooked.said.size() == 5);  // the hook is still there
}

TEST_CASE("hooks that lead to each other for ever stop the machine, others get there") {
  const Hook there{.on = Hook::On::Address, .what = {"work"}, .log = false, .set = {{"pc", std::format("0x{:x}", kLeaf)}}};
  const Hook back{.on = Hook::On::Address, .what = {"leaf"}, .log = false, .set = {{"pc", std::format("0x{:x}", kWork)}}};
  Hooked circle({there, back});
  CHECK(circle.run(kEnd) == System::Stop::Stopped);
  CHECK(circle.system.failure().starts_with("hooks lead from 0x80000100 <work> to 0x80000200 <leaf> and back, for ever"));

  // Four times there and back in one stop: then work() is executed.
  Hook some = back;
  some.times = 4;
  Hook first = there;
  first.times = 4;
  Hooked ends({first, some});
  CHECK(ends.run(kEnd) == System::Stop::Horizon);
  CHECK(ends.result() == 16);

  // One that has an end leads into a circle that has none.
  Hooked into({{.on = Hook::On::Address, .what = {"main"}, .times = 1, .log = false, .set = {{"pc", std::format("0x{:x}", kWork)}}},
               there, back});
  CHECK(into.run(kEnd) == System::Stop::Stopped);
  CHECK(into.system.failure().find(" and back, for ever") != std::string::npos);

  // One leads out after some rounds, to where work() returns from.  At the next call nothing does.
  Hooked out({{.on = Hook::On::Address, .what = {"work"}, .after = 5, .times = 1, .log = false,
               .set = {{"pc", std::format("0x{:x}", kWork + 32)}}},
              there, back});
  CHECK(out.run(kEnd) == System::Stop::Stopped);
  CHECK(out.system.cycles() > circle.system.cycles());
  CHECK(out.system.failure().find(" and back, for ever") != std::string::npos);

  // Registers count: each of these is at the same place several times, but not for ever.
  const auto counts = [](const char* a, const char* b, const char* c, const char* next_a, const char* next_b, const char* next_c) {
    return Hook{.on = Hook::On::Call, .what = {"work"}, .arguments = {{"1", a}, {"2", b}, {"3", c}}, .log = false,
                .set = {{"a1", next_a}, {"a2", next_b}, {"a3", next_c}, {"pc", std::format("0x{:x}", kCode + 0x90)}}};
  };
  std::vector<Hook> counter{{.on = Hook::On::Address, .what = {"main"}, .log = false, .set = {{"a1", "0"}, {"a2", "0"}, {"a3", "0"}}}};
  for (unsigned n = 0; n < 7; ++n) {
    const auto bit = [](unsigned number, unsigned index) { return (number >> index & 1) != 0 ? "1" : "0"; };
    counter.push_back(counts(bit(n, 0), bit(n, 1), bit(n, 2), bit(n + 1, 0), bit(n + 1, 1), bit(n + 1, 2)));
  }
  counter.push_back({.on = Hook::On::Address, .what = {"main+0x90"}, .log = false, .set = {{"pc", std::format("0x{:x}", kWork)}}});
  Hooked seven(counter);
  CHECK(seven.run(kEnd) == System::Stop::Horizon);
  CHECK(seven.result() == 16);

  // The timer's interrupt still waits, and is taken again before anything is executed.
  Hooked entered({{.on = Hook::On::Address, .what = {"handler"}, .log = false,
                   .set = {{"mstatus", "8"}, {"pc", std::format("0x{:x}", kCode + 0x90)}}}});
  CHECK(entered.run(kEnd) == System::Stop::Stopped);
  CHECK(entered.system.failure().starts_with("hooks lead from 0x80000300 <handler> to 0x80000090 <main+144> and back, for ever"));

  // It would end, but not in anyone's lifetime.
  Hook late = there;
  late.after = 1'000'000'000'000;
  late.set = {{"pc", std::format("0x{:x}", kWork + 32)}};
  Hooked long_({late, there, back});
  CHECK(long_.run(kEnd) == System::Stop::Stopped);
  CHECK(long_.system.failure().find(" and on, 10000 times in a row") != std::string::npos);
}

TEST_CASE("a debugger stops before a hook that changes the machine") {
  const auto breaks = [](Hooked& hooked, uint32_t at) { hooked.system.set_breakpoint(at, true); };
  const auto stops_at = [](Hooked& hooked, uint32_t pc) {
    return hooked.run(kEnd) == System::Stop::Breakpoint && hooked.system.core().pc() == pc;
  };
  const Hook note{.on = Hook::On::Call, .what = {"leaf"}, .name = "note"};
  const Hook answer{.on = Hook::On::Call, .what = {"leaf"}, .name = "answer", .result = 7};
  const Hook later{.on = Hook::On::Call, .what = {"leaf"}, .name = "later"};
  Hooked hooked({note, answer, later});
  breaks(hooked, kLeaf);
  for (size_t call = 1; call <= 5; ++call) {
    REQUIRE(stops_at(hooked, kLeaf));
    CHECK(hooked.system.core().read_register(a0) == call);
    CHECK(hooked.count("note: ") == call);
    CHECK(hooked.count("answer: ") == call - 1);
  }
  CHECK(hooked.run(kEnd) == System::Stop::Horizon);
  CHECK(hooked.count("answer: ") == 5);
  CHECK(hooked.count("later: ") == 0);
  CHECK(hooked.result() == 17);

  // Where it leads has one as well: a stop each.
  Hooked both({answer});
  breaks(both, kLeaf);
  breaks(both, kWork + 20);
  REQUIRE(stops_at(both, kLeaf));
  REQUIRE(stops_at(both, kWork + 20));
  CHECK(both.system.core().read_register(a0) == 7);
  both.system.set_breakpoint(kLeaf, false);
  CHECK(stops_at(both, kWork + 20));

  // What sets registers and goes on there makes one stop, and so does a return.
  Hooked sets({{.on = Hook::On::Address, .what = {"leaf"}, .name = "first", .set = {{"a0", "20"}}},
               {.on = Hook::On::Call, .what = {"leaf"}, .name = "second", .returned = "21", .set = {{"a0", "30"}}}});
  breaks(sets, kLeaf);
  breaks(sets, kWork + 20);
  REQUIRE(stops_at(sets, kLeaf));
  CHECK(sets.system.core().read_register(a0) == 1);
  REQUIRE(stops_at(sets, kWork + 20));
  CHECK(sets.system.core().read_register(a0) == 21);
  CHECK(sets.count("second: ") == 0);
  REQUIRE(stops_at(sets, kLeaf));
  CHECK(sets.count("second: ") == 1);
  sets.system.set_breakpoint(kLeaf, false);
  sets.system.set_breakpoint(kWork + 20, false);
  CHECK(sets.run(kEnd) == System::Stop::Horizon);
  CHECK(sets.result() == 40);

  // A hook that doesn't act yet is no reason to stop early.
  Hook third = answer;
  third.after = 2;
  Hooked waits({third, note});
  breaks(waits, kLeaf);
  for (size_t call = 1; call <= 3; ++call) REQUIRE(stops_at(waits, kLeaf));
  CHECK(waits.count("note: ") == 2);

  // Nor does it keep hooks from being found to lead in a circle.
  Hooked circle({{.on = Hook::On::Address, .what = {"work"}, .log = false, .set = {{"pc", std::format("0x{:x}", kLeaf)}}},
                 {.on = Hook::On::Address, .what = {"leaf"}, .log = false, .set = {{"pc", std::format("0x{:x}", kWork)}}}});
  breaks(circle, kLeaf);
  for (int stops = 0; stops_at(circle, kLeaf); ++stops) REQUIRE(stops < 10);
  CHECK(circle.system.failure().find(" and back, for ever") != std::string::npos);

  // The program goes elsewhere from there: that was this place.
  Hooked led({answer});
  breaks(led, kLeaf);
  REQUIRE(stops_at(led, kLeaf));
  led.system.core().write_register(32, kLeaf + 4);
  led.system.set_breakpoint(kLeaf, false);
  CHECK(led.run(kEnd) == System::Stop::Horizon);
  CHECK(led.count("answer: ") == 4);
}

TEST_CASE("a debugger's step ends at a breakpoint that a hook leads to") {
  Hooked hooked({{.on = Hook::On::Call, .what = {"leaf"}, .result = 7}});
  DebugTarget target(hooked.system);
  const std::string caller = std::format("{:x}", kWork + 20);
  const std::vector<std::string> answers = talk(target, {"Z0," + std::format("{:x}", kLeaf) + ",4", "Z0," + caller + ",4", "c", "p20", "s",
                                                         "p20", "pa", "s", "p20", "D"});
  CHECK(answers == std::vector<std::string>{"OK", "OK", "T05thread:1;", "00020080", "T05thread:1;", "14010080", "07000000",
                                            "T05thread:1;", "18010080", "OK"});
}

TEST_CASE("a snapshot at a debugger's stop knows which hooks have been told") {
  const Hook note{.on = Hook::On::Call, .what = {"leaf"}, .name = "note"};
  const Hook answer{.on = Hook::On::Call, .what = {"leaf"}, .name = "answer", .result = 7};
  const Hook added{.on = Hook::On::Call, .what = {"leaf", "work"}, .name = "added"};
  // Which changes the hooks at the third call: for when that place is over.
  const auto changes = [&](Hooked& hooked, size_t said) {
    hooked.heard = [&hooked, said, added] {
      if (said + hooked.said.size() != 5) return;
      hooked.hooks.remove("answer");
      hooked.hooks.add(added);
    };
  };
  Hooked whole({note, answer});
  changes(whole, 0);
  CHECK(whole.run(kEnd) == System::Stop::Horizon);
  CHECK(whole.count("answer: ") == 3);
  CHECK(whole.count("added: ") == 4);

  for (size_t stops = 1; stops <= 5; ++stops) {
    CAPTURE(stops);
    Hooked first({note, answer});
    changes(first, 0);
    first.system.set_breakpoint(kLeaf, true);
    for (size_t stop = 0; stop < stops; ++stop) REQUIRE(first.run(kEnd) == System::Stop::Breakpoint);
    StateIo saving;
    first.hooks.state(saving);
    const std::vector<uint8_t> hooks = saving.take();

    Hooked second({});
    changes(second, first.said.size());
    second.hooks.detach();
    second.system.restore(first.system.save());
    StateIo restoring(hooks);
    second.hooks.state(restoring);
    second.hooks.attach(second.system);
    CHECK(second.run(kEnd) == System::Stop::Horizon);
    first.system.set_breakpoint(kLeaf, false);
    const std::vector<std::string> before = first.said;
    CHECK(first.run(kEnd) == System::Stop::Horizon);
    CHECK(first.said == whole.said);
    std::vector<std::string> said = before;
    said.insert(said.end(), second.said.begin(), second.said.end());
    CHECK(said == whole.said);
    CHECK(second.result() == whole.result());
  }
}

TEST_CASE("a debugger and hooks watch the same variable, and parts of one") {
  const auto stops_in = [](Hooked& hooked) {
    int stops = 0;
    while (hooked.run(kEnd) == System::Stop::Breakpoint) ++stops;
    return stops;
  };
  constexpr auto kWrite = Core::Watch::Write;
  const Hook result{.on = Hook::On::Watch, .what = {"result"}, .name = "result", .reads = false};
  Hooked shared({result});
  REQUIRE(shared.system.set_watchpoint(kData, 4, kWrite, true));
  shared.hooks.remove("result");
  CHECK(stops_in(shared) == 5);
  CHECK(shared.said.empty());

  Hooked later({});  // the debugger was first
  REQUIRE(later.system.set_watchpoint(kData, 4, kWrite, true));
  later.hooks.add(result);
  later.hooks.remove("result");
  CHECK(stops_in(later) == 5);
  CHECK(later.said.empty());

  Hooked kept({result});
  REQUIRE(kept.system.set_watchpoint(kData, 4, kWrite, true));
  REQUIRE(kept.system.set_watchpoint(kData, 4, kWrite, false));
  CHECK(stops_in(kept) == 0);
  CHECK(kept.said.size() == 5);

  // The word's store is one access for all of them.
  Hook upper = result;
  upper.what = {std::format("0x{:x}", kData + 2)};
  upper.size = 1;
  Hooked parts({result, upper});
  REQUIRE(parts.system.set_watchpoint(kData + 1, 1, kWrite, true));
  CHECK(stops_in(parts) == 5);
  CHECK(parts.count("<result> = ") == 5);
  CHECK(parts.count("<result+2> = 0x0, ") == 5);
}

TEST_CASE("one of two equal hooks is removed") {
  const auto both = [](Hook hook) {
    hook.name = "one";
    std::vector<Hook> hooks{hook};
    hook.name = "two";
    hooks.push_back(hook);
    return hooks;
  };
  for (const Hook& hook : {Hook{.on = Hook::On::Watch, .what = {"result"}, .reads = false}, Hook{.on = Hook::On::Address, .what = {"leaf"}},
                           Hook{.on = Hook::On::Call, .what = {"leaf"}}}) {
    Hooked hooked(both(hook));
    hooked.hooks.remove("one");
    hooked.run(kEnd);
    CHECK(hooked.said.size() == 5);
    CHECK(hooked.count("hook: two: ") == 5);
  }
}

TEST_CASE("hooks are added and removed while one is told about") {
  // All that there were have the event first.
  const Hook calls{.on = Hook::On::Call, .what = {"leaf"}, .name = "one"};
  Hook other = calls;
  other.name = "two";
  Hooked ends({calls, other});
  ends.heard = [&] {
    ends.hooks.remove("one");
    ends.hooks.remove("two");
  };
  ends.run(kEnd);
  CHECK(ends.said.size() == 2);
  CHECK(ends.result() == 16);

  Hooked grows({calls});
  grows.heard = [&] {
    if (grows.said.size() == 2) grows.hooks.add(other);
  };
  grows.run(kEnd);
  CHECK(grows.count("one: ") == 5);
  CHECK(grows.count("two: ") == 3);

  // In the middle of an instruction: of a store to a peripheral, and of an interrupt's entry.
  const Hook stores{.on = Hook::On::Access, .what = {"clint"}, .name = "store", .reads = false};
  const Hook timer{.on = Hook::On::Interrupt, .what = {"timer*"}, .name = "timer"};
  const Hook handler{.on = Hook::On::Address, .what = {"handler+4"}, .name = "in handler"};
  Hooked within({stores, timer});
  within.heard = [&] {
    within.hooks.remove("store");
    if (within.count("timer: ") != 0) {
      within.hooks.remove("timer");
      within.hooks.add(handler);
      within.hooks.add(stores);
    }
  };
  within.run(kEnd);
  CHECK(within.count("store: ") == 2);
  CHECK(within.count("in handler: ") == 1);
  CHECK(within.count("timer: ") == 1);
  Hooked plain({});
  plain.run(kEnd);
  CHECK(within.system.cycles() == plain.system.cycles());
  CHECK(within.out.events == plain.out.events);
}

TEST_CASE("a hook that is added at a debugger's stop has that place, one that a hook's record adds there hasn't") {
  Hooked hooked({{.on = Hook::On::Call, .what = {"leaf"}, .name = "tells"},
                 {.on = Hook::On::Call, .what = {"leaf"}, .name = "sets", .set = {{"a0", "1"}}},
                 {.on = Hook::On::Call, .what = {"leaf"}, .name = "gone"}});
  hooked.heard = [&] {
    if (hooked.said.size() != 1) return;
    hooked.hooks.add({.on = Hook::On::Call, .what = {"leaf"}, .name = "from a record"});
    hooked.hooks.add({.on = Hook::On::Call, .what = {"leaf"}, .name = "not for long"});
  };
  hooked.system.set_breakpoint(kLeaf, true);
  REQUIRE(hooked.run(kEnd) == System::Stop::Breakpoint);
  CHECK(hooked.said.size() == 1);  // the next would change the machine
  hooked.hooks.add({.on = Hook::On::Call, .what = {"leaf"}, .name = "from outside"});
  hooked.hooks.remove("gone");
  hooked.hooks.remove("not for long");  // which waits until all have been told
  REQUIRE(hooked.run(kEnd) == System::Stop::Breakpoint);
  const auto told = [&](size_t from) {
    std::vector<std::string> names;
    for (size_t i = from; i < hooked.said.size(); ++i) names.push_back(hooked.said[i].substr(6, hooked.said[i].find(": leaf") - 6));
    return names;
  };
  CHECK(told(0) == std::vector<std::string>{"tells", "sets", "from outside", "tells"});
  hooked.system.set_breakpoint(kLeaf, false);
  hooked.hooks.remove("tells");
  hooked.hooks.remove("sets");
  hooked.hooks.add({.on = Hook::On::Call, .what = {"leaf"}, .name = "last", .times = 1});
  hooked.system.set_breakpoint(kLeaf + 4, true);
  REQUIRE(hooked.run(kEnd) == System::Stop::Breakpoint);
  CHECK(told(4) == std::vector<std::string>{"from outside", "from a record", "last"});
}

TEST_CASE("a hook that a record adds where a debugger stops is for the next time, though nothing there changes the machine") {
  Hooked hooked({{.on = Hook::On::Call, .what = {"leaf"}, .name = "tells"}});
  hooked.heard = [&] {
    if (hooked.said.size() == 1) hooked.hooks.add({.on = Hook::On::Call, .what = {"leaf"}, .name = "new"});
  };
  hooked.system.set_breakpoint(kLeaf, true);
  REQUIRE(hooked.run(kEnd) == System::Stop::Breakpoint);
  CHECK(hooked.said.size() == 1);
  REQUIRE(hooked.run(kEnd) == System::Stop::Breakpoint);
  CHECK(hooked.count("tells: ") == 2);
  CHECK(hooked.count("new: ") == 1);
}

TEST_CASE("a hook that is added where one leads the program has that place") {
  const Hook redirect{.on = Hook::On::Address, .what = {"work"}, .name = "redirect", .times = 1,
                      .set = {{"pc", std::format("0x{:x}", kLeaf)}}};
  Hooked grows({redirect});
  grows.heard = [&] {
    if (grows.said.size() == 1) grows.hooks.add({.on = Hook::On::Call, .what = {"leaf"}, .name = "new"});
  };
  grows.run(kEnd);
  CHECK(grows.count("new: ") == 5);

  Hooked shrinks({redirect, {.on = Hook::On::Call, .what = {"leaf"}, .name = "old"}});
  shrinks.heard = [&] { shrinks.hooks.remove("old"); };
  shrinks.run(kEnd);
  CHECK(shrinks.count("old: ") == 0);
  CHECK(shrinks.result() == 16);
}

TEST_CASE("what is told about hooks may use the peripherals") {
  const auto value_of_clint = [](Hooked& hooked) {
    uint32_t value = 0;
    REQUIRE(hooked.system.bus().read(kClint + 0xBFF8, 4, value));
  };
  // That isn't the firmware's doing.
  const Hook accesses{.on = Hook::On::Access, .what = {"clint"}, .name = "access"};
  Hooked plain({accesses});
  plain.run(kEnd);
  Hooked reads({accesses});
  reads.heard = [&] { value_of_clint(reads); };
  reads.run(kEnd);
  CHECK(reads.said == plain.said);

  Hooked removes({accesses});
  removes.heard = [&] {
    value_of_clint(removes);
    removes.hooks.remove("access");
    value_of_clint(removes);
  };
  CHECK(removes.run(kEnd) == System::Stop::Horizon);
  CHECK(removes.said.size() == 1);
  CHECK(removes.result() == 16);
}

TEST_CASE("a hook tells the watched bytes that an access touched, wherever they are") {
  Program program;
  program.li(t0, kData).li(t1, 0x44332211)({sw(t1, t0, 0), sw(t1, t0, 4), sb(zero, t0, 5), kSelf});
  Firmware firmware{.image = program.image(), .elfs = {}};
  firmware.image.machine = ElfImage::kRiscv;
  struct Watched {
    uint32_t offset, size;
    std::vector<std::string> values;
  };
  for (const Watched& w : {Watched{0, 4, {"0x44332211"}}, Watched{1, 1, {"0x22"}}, Watched{1, 2, {"0x3322"}}, Watched{1, 3, {"0x443322"}},
                           Watched{2, 2, {"0x4433"}}, Watched{3, 1, {"0x44"}}, Watched{3, 3, {"0x44", "0x2211", "0x0"}},
                           Watched{4, 2, {"0x2211", "0x0"}}, Watched{5, 3, {"0x443322", "0x443300"}}}) {
    CAPTURE(w.offset);
    CAPTURE(w.size);
    Hooked hooked({{.on = Hook::On::Watch, .what = {std::format("0x{:x}", kData + w.offset)}, .size = w.size}}, firmware);
    CHECK(hooked.run(kEnd) == System::Stop::Horizon);
    REQUIRE(hooked.said.size() == w.values.size());
    for (size_t i = 0; i < w.values.size(); ++i) CHECK(hooked.said[i].find("= " + w.values[i] + ",") != std::string::npos);
  }
}

TEST_CASE("hooks see what no model has, on a chip without peripherals") {
  Program program;
  program.li(t0, 0x4000'0000)({addi(t1, zero, 7), sw(t1, t0, 0), lw(t2, t0, 0), sw(t1, t0, 4), kSelf});
  Firmware firmware{.image = program.image(), .elfs = {}};
  firmware.image.machine = ElfImage::kRiscv;
  BoardSpec bare = board();
  bare.peripherals.clear();
  bare.unmodelled = Unmodelled::Warn;
  const auto accesses = [](const char* name) { return Hook{.on = Hook::On::Access, .what = {"*"}, .name = name}; };
  Hooked hooked({accesses("one"), accesses("two")}, firmware, bare);
  hooked.hooks.add(accesses("three"));
  hooked.run(kEnd);
  CHECK(hooked.said.size() == 9);
  CHECK(hooked.count("three: write 0x40000000 = 0x7, at 0x") == 1);
  hooked.hooks.remove("one");
  hooked.hooks.remove("two");
  hooked.hooks.remove("three");
  uint32_t value = 0;
  CHECK(hooked.system.bus().read(0x4000'0000, 4, value));
}

TEST_CASE("a snapshot has the hooks, and those that wait for a return") {
  const std::vector<Hook> wanted{{.on = Hook::On::Call, .what = {"work"}, .after = 1, .log_return = true},
                                 {.on = Hook::On::Access, .what = {"*"}}};
  Hooked whole(wanted);
  whole.run(kEnd);
  for (const Time cut : {40, 60, 75, 90, 130}) {
    Hooked first(wanted);
    first.run(cut);
    const std::vector<uint8_t> system = first.system.save();
    StateIo saving;
    first.hooks.state(saving);
    const std::vector<uint8_t> hooks = saving.take();

    Hooked second({});
    second.hooks.detach();
    second.system.restore(system);
    StateIo restoring(hooks);
    second.hooks.state(restoring);
    second.hooks.attach(second.system);
    second.run(kEnd);
    std::vector<std::string> said = first.said;
    said.insert(said.end(), second.said.begin(), second.said.end());
    CHECK(said == whole.said);
  }
}

TEST_CASE("hooks that mean nothing in this firmware are refused") {
  Hooked hooked({});
  const auto refused = [&](const Hook& hook, const char* why) {
    CHECK_THROWS_WITH_AS(hooked.hooks.add(hook), doctest::Contains(why), std::invalid_argument);
  };
  refused({.on = Hook::On::Call, .what = {"nothing"}}, "no function of the firmware is called that");
  refused({.on = Hook::On::Call, .what = {"no*"}}, "is called like that");
  refused({.on = Hook::On::Watch, .what = {"nothing"}}, "no such symbol");
  refused({.on = Hook::On::Watch, .what = {"result"}, .result = 1}, "those of a function");
  refused({.on = Hook::On::Call, .what = {}}, "something to wait for");
  for (const char* what : {"usrat*", "uatr0.*", "uatr0", "clint0+0x4", "0x10000000", "?art"}) {
    refused({.on = Hook::On::Access, .what = {"clint", what}}, (std::string(what) + ": no peripheral of qemu-virt-riscv32 is called that").c_str());
  }
  for (const char* what : {"uatr0", "tiemr*", "9999"}) refused({.on = Hook::On::Interrupt, .what = {what}}, "no interrupt or exception");
  refused({.what = {"leaf"}, .set = {{"a00", "1"}}}, "register a00, which this core doesn't have");
  refused({.what = {"leaf"}, .set = {{"a0", "--1"}}}, "register a0: --1 is no number");
  const auto saved = [](Hooks& hooks) {
    StateIo io;
    hooks.state(io);
    return io.take();
  };
  Hooked fresh({});
  CHECK(saved(hooked.hooks) == saved(fresh.hooks));  // none was added

  for (const char* what : {"*", "uart0", "uart?", "u*0x8", "clint+0x4004", "*+0x8", "*.CR1"}) {
    CHECK_NOTHROW(hooked.hooks.check({.on = Hook::On::Access, .what = {what}}));
  }
  for (const char* what : {"*", "timer*", "7", "handler", "interrupt 30", "ecall"}) {
    CHECK_NOTHROW(hooked.hooks.check({.on = Hook::On::Interrupt, .what = {what}}));
  }
  BoardSpec warns = board();
  warns.unmodelled = Unmodelled::Warn;
  warns.peripherals.push_back({.type = "nrf-not-modelled", .name = "adc", .base = 0x4000'0000, .size = 0x100});
  Hooked other({}, called_firmware(), warns);
  CHECK_NOTHROW(other.hooks.check({.on = Hook::On::Access, .what = {"0x400000*"}}));
  CHECK_THROWS_WITH_AS(other.hooks.check({.on = Hook::On::Access, .what = {"adc"}}), doctest::Contains("goes by its address"), std::invalid_argument);

  hooked.hooks.add({.on = Hook::On::Call, .what = {"leaf"}, .name = "one"});
  hooked.hooks.remove("one");
  hooked.run(kEnd);
  CHECK(hooked.said.empty());
}

TEST_CASE("labels name code only in sections of code") {
  using Kind = ElfImage::Symbol::Kind;
  Firmware firmware = called_firmware();
  firmware.image.symbols = {{"entry", 0x100, 0, Kind::Other, 0, 0x140},
                            {"function", 0x120, 8, Kind::Function, 0, 0x140},
                            {"end_of_code", 0x140, 0, Kind::Other, 0, 0x140},
                            {"end_of_list", 0x200, 0, Kind::Other}};  // a linker script's, before a table
  const Calls calls(firmware);
  const auto name_at = [&](uint32_t address) { return calls.at(address) == nullptr ? "" : calls.at(address)->name; };
  CHECK(name_at(0x100) == "entry");
  CHECK(name_at(0x11E) == "entry");
  CHECK(name_at(0x120) == "function");
  CHECK(name_at(0x128) == "");
  CHECK(name_at(0x140) == "");
  CHECK(name_at(0x208) == "");
}

// ── Any of them at once ───────────────────────────────────────────────

namespace {

// Hooks, what is done to them while they are told, and a debugger's breakpoints.
struct Mixture {
  struct Change {
    size_t after;  // so many were said, or so many of a debugger's stops
    bool adds;
    Hook hook;  // or only its name
  };
  std::vector<Hook> hooks;
  std::vector<Change> changes, at_stops;
  std::vector<uint32_t> breakpoints;
};

class Mixer {
 public:
  // For the program of two harts, or of one.
  Mixer(uint32_t seed, bool two) : random_(seed), two_(two) {}

  Mixture mix() {
    Mixture all;
    for (uint32_t n = 1 + below(6); n > 0; --n) all.hooks.push_back(hook());
    for (uint32_t n = below(4); n > 0; --n) {
      const size_t said = 1 + below(12);
      const bool adds = below(2) == 0;
      all.changes.push_back({.after = said, .adds = adds, .hook = hook()});
    }
    for (uint32_t n = 1 + below(3); n > 0; --n) all.breakpoints.push_back(place());
    for (uint32_t n = 1 + below(4); n > 0; --n) {
      const size_t stop = 1 + below(10);
      const bool adds = below(4) != 0;
      all.at_stops.push_back({.after = stop, .adds = adds, .hook = hook()});
    }
    return all;
  }

 private:
  uint32_t below(uint32_t end) { return random_() % end; }
  uint32_t place() {
    static const std::vector<uint32_t> places{kWork, kWork, kLeaf,     kLeaf,     kLeaf + 4, kTimer,
                                              kWork + 20, kWork + 24, kWork + 32, kCode + 0x58, kCode + 0x90};
    static const std::vector<uint32_t> of_second{kSecond + 0x48, kSecond + 0x54, kSecond + 0x58, kSecondTimer, kSecondTimer + 8};
    if (two_ && below(4) == 0) return of_second[below(static_cast<uint32_t>(of_second.size()))];
    return places[below(static_cast<uint32_t>(places.size()))];
  }
  std::string number() { return std::to_string(below(8)); }

  Hook hook() {
    Hook hook{.name = std::string(1, static_cast<char>('a' + below(5)))};
    if (below(3) == 0) hook.after = below(4);
    if (below(2) == 0) hook.times = 1 + below(4);
    if (below(5) == 0) hook.from = below(150);
    if (below(5) == 0) hook.until = 60 + below(300);
    switch (below(8)) {
      case 0:
        hook.on = Hook::On::Watch;
        hook.what = {std::format("0x{:x}", kData + below(4))};
        hook.size = 1 + below(4);
        return hook;
      case 1:
        hook.on = Hook::On::Interrupt;
        hook.what = {"timer*"};
        return hook;
      case 2:
        hook.on = Hook::On::Access;
        hook.what = {two_ ? "clint*" : "clint"};
        return hook;
      case 3:
      case 4:
        hook.on = Hook::On::Address;
        hook.what = {std::format("0x{:x}", place())};
        break;
      default: {
        static const std::vector<std::string> functions{"work", "leaf", "leaf", "handler", "*"};
        hook.on = Hook::On::Call;
        hook.what = {functions[below(5)]};
        if (below(4) == 0) hook.arguments = {{"0", number()}};
        switch (below(5)) {
          case 0: hook.result = below(8); break;
          case 1: hook.returned = number(); break;
          case 2: hook.log_return = true; break;
          default: break;
        }
      }
    }
    if (below(3) == 0) hook.set.push_back({"a0", number()});
    if (below(8) == 0) hook.set.push_back({"ra", std::format("0x{:x}", place())});
    if (below(8) == 0) hook.set.push_back({"mstatus", below(2) == 0 ? "0" : "8"});
    if (below(4) == 0) hook.set.push_back({"pc", std::format("0x{:x}", place())});
    return hook;
  }

  std::mt19937 random_;
  bool two_;
};

constexpr Time kLongEnough = 500;  // the program sleeps from about 200 on, that of two harts from 300

struct Ways {
  bool translated = false;
  bool debugger = false;
  bool client = false;  // changes hooks at the debugger's stops
  Time slice = kLongEnough;
  size_t cut = 0;  // a new machine goes on from a snapshot after so many slices and stops; 0: never
  Time quantum = 0;  // of two harts; 0: there is one
};

struct Outcome {
  std::vector<std::string> said, stops;
  std::string failure;
  uint64_t state = 0;
};

Outcome run(const Mixture& mixture, const Ways& ways) {
  Outcome outcome;
  const auto make = [&](const std::vector<Hook>& hooks) {
    const bool two = ways.quantum != 0;
    auto hooked = two ? std::make_unique<Hooked>(hooks, firmware_of_two(), board_of_two(ways.quantum)) : std::make_unique<Hooked>(hooks);
    if (ways.translated && two) {
      hooked->system.use(translation_of(hooked->system));
    } else if (ways.translated) {
      const auto library = translation_of(hooked->system)->poll(0);
      REQUIRE(library != nullptr);
      hooked->system.core().use(library);
    }
    hooked->heard = [&outcome, &mixture, now = hooked.get()] {
      outcome.said.push_back(std::format("{} {}", now->said_at, now->said.back()));
      for (const Mixture::Change& change : mixture.changes) {
        if (change.after != outcome.said.size()) continue;
        change.adds ? now->hooks.add(change.hook) : now->hooks.remove(change.hook.name);
      }
    };
    return hooked;
  };
  auto hooked = make(mixture.hooks);
  const auto breaks = [&](bool on) {
    for (const uint32_t address : mixture.breakpoints) hooked->system.set_breakpoint(address, on);
  };
  if (ways.debugger) breaks(true);

  Time until = 0;
  bool arrived = true;
  for (size_t step = 1; !arrived || until < kLongEnough; ++step) {
    if (arrived) until = std::min<Time>(kLongEnough, until + ways.slice);
    System::Stop stop;
    try {
      stop = hooked->run(until);
    } catch (const std::runtime_error& error) {  // of a hook that can't do what it should
      outcome.failure = error.what();
      return outcome;
    }
    if (stop == System::Stop::Stopped) break;
    arrived = stop != System::Stop::Breakpoint;
    if (!arrived) {
      REQUIRE_FALSE(hooked->system.stopped());
      const size_t core = hooked->system.present_core();
      const Core& stopped = hooked->system.core(core);
      outcome.stops.push_back(std::format("{} {} 0x{:x}", core, stopped.cycles(), stopped.pc()));
      REQUIRE(outcome.stops.size() < 20'000);
      for (const Mixture::Change& change : mixture.at_stops) {
        if (!ways.client || change.after != outcome.stops.size()) continue;
        change.adds ? hooked->hooks.add(change.hook) : hooked->hooks.remove(change.hook.name);
      }
    }
    if (step != ways.cut) continue;
    StateIo saving;
    hooked->hooks.state(saving);
    const std::vector<uint8_t> hooks = saving.take(), system = hooked->system.save();
    hooked = make({});
    hooked->hooks.detach();
    hooked->system.restore(system);
    StateIo restoring(hooks);
    hooked->hooks.state(restoring);
    hooked->hooks.attach(hooked->system);
    if (ways.debugger) breaks(true);
    if (ways.client) hooked->system.pass_breakpoints();
  }
  outcome.failure = hooked->system.failure();
  hooked->hooks.detach();
  outcome.state = state_of(hooked->system);
  return outcome;
}

struct Counts {
  size_t said = 0, stops = 0, failed = 0;
};

// The hooks of `seed`, in one hart or, with a quantum, in two.
void check_all_ways(uint32_t seed, Time quantum, bool translates, Counts& counts) {
  CAPTURE(seed);
  CAPTURE(quantum);
  const Mixture mixture = Mixer(seed, quantum != 0).mix();
  const Outcome plain = run(mixture, {.quantum = quantum});
  counts.said += plain.said.size();
  counts.failed += plain.failure.empty() ? 0 : 1;
  const auto same = [&](Ways ways) {
    ways.quantum = quantum;
    CAPTURE(ways.translated);
    CAPTURE(ways.debugger);
    CAPTURE(ways.slice);
    CAPTURE(ways.cut);
    const Outcome other = run(mixture, ways);
    REQUIRE(other.said == plain.said);
    REQUIRE(other.failure == plain.failure);
    REQUIRE(other.state == plain.state);
    return other.stops;
  };
  same({.slice = 1 + seed % 7});
  same({.slice = 30, .cut = 1 + seed % 6});
  const std::vector<std::string> seen = same({.debugger = true});
  counts.stops += seen.size();
  REQUIRE(same({.debugger = true, .slice = 1 + seed % 11}) == seen);
  same({.debugger = true, .cut = 1 + seed % 5});
  if (translates) {
    same({.translated = true});
    REQUIRE(same({.translated = true, .debugger = true, .slice = 100}) == seen);
  }

  // With a client it is another run, but the same one in every way.
  const Outcome changed = run(mixture, {.debugger = true, .client = true, .quantum = quantum});
  counts.said += changed.said.size();
  const auto as_changed = [&](Ways ways) {
    ways.debugger = ways.client = true;
    ways.quantum = quantum;
    CAPTURE(ways.translated);
    CAPTURE(ways.slice);
    CAPTURE(ways.cut);
    const Outcome other = run(mixture, ways);
    REQUIRE(other.said == changed.said);
    REQUIRE(other.stops == changed.stops);
    REQUIRE(other.failure == changed.failure);
    REQUIRE(other.state == changed.state);
  };
  as_changed({.slice = 1 + seed % 13});
  for (size_t cut = 1; cut < 6; ++cut) as_changed({.cut = cut});
  if (translates) as_changed({.translated = true, .slice = 40});
}

// They aren't about nothing.
void check(const Counts& counts) {
  CAPTURE(counts.said);
  CAPTURE(counts.stops);
  CAPTURE(counts.failed);
  CHECK(counts.said > 2'000);
  CHECK(counts.stops > 2'000);
  CHECK(counts.failed > 20);
  CHECK(counts.failed < 200);
}

}  // namespace

TEST_CASE("any hooks do the same in translated code, in slices, from snapshots, and under a debugger") {
  const bool translates = can_translate();
  Counts counts;
  for (uint32_t seed = 0; seed < 300; ++seed) check_all_ways(seed, 0, translates, counts);
  check(counts);
}

TEST_CASE("any hooks on two cores do the same in translated code, in slices, from snapshots, and under a debugger") {
  const bool translates = can_translate();
  constexpr Time kQuanta[] = {1, 50, 1000};
  Counts counts;
  for (uint32_t seed = 0; seed < 300; ++seed) check_all_ways(seed, kQuanta[seed % 3], translates, counts);
  check(counts);
}
