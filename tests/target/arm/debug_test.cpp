// What debuggers, coverage and traces need from the Cortex-M cores: watchpoints,
// an observer of every instruction, and a past to go back to.  With a real GDB
// and compiled firmware: arm_gdb.py and arm_coverage.py.
#include <doctest/doctest.h>

#include <deque>
#include <format>
#include <sstream>
#include <string>
#include <vector>

#include "arm/thumb.hpp"
#include "costar/target/coverage.hpp"
#include "costar/target/history.hpp"
#include "costar/target/hooks.hpp"
#include "gdb_script.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kCode = 0x1400;  // where Machine puts the first program
constexpr uint32_t kData = Machine::kRam + 0x100;

struct Step {
  Time cycle;
  uint32_t pc, next;
  bool operator==(const Step&) const = default;
};
std::ostream& operator<<(std::ostream& out, const Step& step) {
  return out << std::format("{} {:x}>{:x}", step.cycle, step.pc, step.next);
}

struct Steps final : InstructionObserver {
  explicit Steps(System& system) : core(system.core()) { REQUIRE(core.observe(this)); }
  void executed(uint32_t pc, uint32_t next) override { all.push_back({core.cycles(), pc, next}); }
  Core& core;
  std::vector<Step> all;
};

struct Stopped {
  uint32_t pc;  // the instruction after
  uint32_t address;
  bool operator==(const Stopped&) const = default;
};
std::ostream& operator<<(std::ostream& out, const Stopped& stop) {
  return out << std::format("{:x} @{:x}", stop.pc, stop.address);
}

// Every stop at a watchpoint until `end`.
std::vector<Stopped> watch(System& system, uint32_t address, uint32_t size, Core::Watch kind, Time end) {
  REQUIRE(system.core().set_watchpoint(address, size, kind, true));
  std::vector<Stopped> stops;
  while (system.run(end) == System::Stop::Breakpoint) {
    REQUIRE(system.core().at_breakpoint());
    stops.push_back({system.core().pc(), system.core().watch_hit().value()});
  }
  system.core().set_watchpoint(address, size, kind, false);
  return stops;
}

BoardSpec freertos_board() {
  BoardSpec board = plain_board("m4");
  board.core.hz = 25'000'000;
  board.memories.at(0).size = 64 << 10;  // smaller snapshots
  board.memories.at(1).size = 128 << 10;
  return board;
}

}  // namespace

TEST_CASE("arm: an observer sees each instruction, what follows it, and the cycles with it") {
  Machine machine("m4");
  machine.at(1, Code().raw({0x2001, 0x2801,           // 00 MOVS r0, #1; CMP r0, #1
                            0xD100,                   // 04 BNE 08
                            0xBF18, 0x2205,           // 06 IT NE; MOVNE r2, #5
                            0xDF00, 0xDE00}));        // 0A SVC; UDF
  const uint32_t call = machine.at(11, Code().give_back());
  const uint32_t fault = machine.at(3, Code().stay());
  Steps steps(machine.start());
  machine.run(11, 3);
  CHECK(steps.all == std::vector<Step>{{1, kCode, kCode + 2},
                                       {2, kCode + 2, kCode + 4},
                                       {3, kCode + 4, kCode + 6},
                                       {4, kCode + 6, kCode + 8},
                                       {5, kCode + 8, kCode + 10},
                                       {6, kCode + 10, call},
                                       {7, call, kCode + 12},
                                       {8, kCode + 12, fault},
                                       {9, fault, fault},
                                       {10, fault, fault},
                                       {11, fault, fault}});
}

TEST_CASE("arm: an interrupt isn't what follows the instruction before it") {
  Machine machine("m4");
  machine.at(1, Code().poke(0xE000'E100, 1).poke(Probe::kPulse, 0).stay());
  const uint32_t handler = machine.at(16, Code().give_back());
  Steps steps(machine.start());
  machine.run(13);
  REQUIRE(steps.all.size() == 13);
  const uint32_t store = kCode + 2 * (9 + 8);
  CHECK(steps.all[9] == Step{10, store, store + 2});
  CHECK(steps.all[10] == Step{11, handler, store + 2});
  CHECK(steps.all[11] == Step{12, store + 2, store + 2});
}

TEST_CASE("arm: observed programs do the same, and nothing they do is missed") {
  struct Chain final : InstructionObserver {
    explicit Chain(System& system) : core(system.core()) { core.observe(this); }
    void executed(uint32_t pc, uint32_t next) override {
      ++count;
      // Only an interrupt comes between an instruction and the next.
      if (count > 1 && pc != expected && (core.read_register(16) & 0x1FF) == 0) ++broken;
      expected = next;
    }
    Core& core;
    uint64_t count = 0, broken = 0;
    uint32_t expected = 0;
  };
  for (const auto& [core, program] :
       {std::pair{"m0", "exceptions-m0"}, {"m4", "exceptions-m4"}, {"m33", "trustzone-m33"}, {"m7", "m7"}, {"m4", "freertos"}}) {
    const std::string name = program;
    CAPTURE(name);
    const BoardSpec board = name == "freertos" ? freertos_board() : plain_board(core);
    const ElfImage image = load_elf(arm_data(name + ".elf"));
    Console alone_console, observed_console;
    System alone(board, image, alone_console), observed(board, image, observed_console);
    Chain chain(observed);
    alone.run(milliseconds(100));
    observed.run(milliseconds(100));
    CHECK(observed_console.text == alone_console.text);
    CHECK(difference(observed.save(), alone.save()) == "");
    CHECK(chain.broken == 0);
    CHECK(chain.count > 1000);
    CHECK(chain.count == observed.core().cycles());
  }
}

TEST_CASE("arm: watchpoints see every kind of access, and only to their bytes") {
  Machine machine("m4");
  machine.at(1, Code()
                    .set(4, kData)
                    .set(5, 0x2200'0000 + (kData + 8 - Machine::kRam) * 32)  // that word's bit 0
                    .raw({0x60A0,                                            // 10 STR r0, [r4, #8]
                          0x7A61,                                            // 12 LDRB r1, [r4, #9]
                          0xE884, 0x000F,                                    // 14 STM r4, {r0-r3}
                          0xE9C4, 0x0101,                                    // 18 STRD r0, r1, [r4, #4]
                          0xF8C4, 0x0007,                                    // 1C STR r0, [r4, #7]
                          0x6028,                                            // 20 STR r0, [r5]
                          0xE854, 0x1F02,                                    // 22 LDREX r1, [r4, #8]
                          0xE844, 0x2002,                                    // 26 STREX r2, r0, [r4, #8]
                          0x7320, 0x71E0, 0x7B21, 0xE7FE}));                 // 2A at 12, 7 and 12: not these
  const uint32_t word = kData + 8;
  const std::vector<Stopped> reads = {{kCode + 0x14, word + 1}, {kCode + 0x26, word}};
  const std::vector<Stopped> writes = {{kCode + 0x12, word}, {kCode + 0x18, word}, {kCode + 0x1C, word},
                                       {kCode + 0x20, word}, {kCode + 0x22, word}, {kCode + 0x2A, word}};
  CHECK(watch(machine.start(), word, 4, Core::Watch::Read, 100) == reads);
  CHECK(watch(machine.start(), word, 4, Core::Watch::Write, 100) == writes);
  CHECK(watch(machine.start(), word, 4, Core::Watch::Access, 100).size() == 8);
  CHECK(watch(machine.start(), word + 3, 1, Core::Watch::Read, 100) == std::vector<Stopped>{{kCode + 0x26, word + 3}});
}

TEST_CASE("arm: watched memory that was in use before is noticed, and forgotten after") {
  Machine machine("m4");
  machine.at(1, Code().set(4, kData).raw({0x6020, 0x3001}).back(2));  // STR r0, [r4]; ADDS r0, #1; B
  System& system = machine.start();
  machine.run(100);
  CHECK(watch(system, kData, 4, Core::Watch::Write, 130).size() == 10);
  CHECK(system.run(200) == System::Stop::Horizon);
}

TEST_CASE("arm: each word of a store multiple has its watchpoints, a debugger's and a handler's") {
  struct Handler final : StopHandler {
    explicit Handler(System& in) : system(in) {}
    bool goes_on(size_t) override {
      ++stops;
      for (const Core::Touch& access : system.core().watched()) addresses.push_back(access.address);
      return !system.debugger_stops();
    }
    void stands() override {}
    System& system;
    int stops = 0;
    std::vector<uint32_t> addresses;
  };
  Machine machine("m4");
  machine.at(1, Code().set(4, kData).raw({0xE884, 0x000F}).stay());  // STM r4, {r0-r3}
  System& system = machine.start();
  Handler handler(system);
  system.handle_stops(&handler);
  constexpr auto kWrite = Core::Watch::Write;
  REQUIRE(system.set_watchpoint(kData + 4, 4, kWrite, true, System::StopOf::Handler));
  REQUIRE(system.set_watchpoint(kData + 12, 4, kWrite, true));
  CHECK(system.run(100) == System::Stop::Breakpoint);
  CHECK(handler.stops == 1);
  CHECK(handler.addresses == std::vector<uint32_t>{kData + 4, kData + 12});
}

TEST_CASE("arm: hooks at the instructions of an IT block, taken and skipped, change nothing") {
  const auto program = [](Machine& machine) {
    machine.at(1, Code().raw({0x2001, 0x2801,                           // 00 MOVS r0, #1; CMP r0, #1
                              0xBF0B, 0x3101, 0x3201, 0x3301, 0x3401,   // 04 ITETE EQ; ADDEQ r1, #1; ADDNE r2, #1; ADDEQ r3, #1; ADDNE r4, #1
                              0x2802,                                   // 0E CMP r0, #2
                              0xBF0C, 0x3501, 0x3601}).stay());         // 10 ITE EQ; ADDEQ r5, #1; ADDNE r6, #1
  };
  Machine plain("m4"), hooked("m4");
  program(plain), program(hooked);
  plain.start();
  System& system = hooked.start();
  const Firmware firmware{.image = hooked.image(), .elfs = {}};
  std::vector<std::string> said;
  Hooks hooks(firmware, hooked.board(), [&](Time at, std::string_view, uint32_t, const std::string& text) {
    said.push_back(std::format("{} {}", at, text));
  });
  hooks.attach(system);
  for (uint32_t n = 0; n < 11; ++n) {
    const std::string where = std::format("0x{:x}", kCode + 2 * n);
    hooks.add({.on = Hook::On::Address, .what = {where}, .name = std::to_string(n)});
  }
  for (Time end = 1; end <= 20; ++end) {
    plain.run(end), hooked.run(end);
    REQUIRE(system.cycles() == plain.system().cycles());
    for (size_t r = 0; r < system.core().registers().size(); ++r) {
      CAPTURE(system.core().registers()[r].name);
      REQUIRE(system.core().read_register(r) == plain.system().core().read_register(r));
    }
  }
  // Each once, with the skipped ones, which take their cycle too.
  REQUIRE(said.size() == 11);
  for (size_t n = 0; n < said.size(); ++n) CHECK(said[n].starts_with(std::format("{} {}: ", n, n)));
  hooks.detach();
}

TEST_CASE("arm: an exception's stack frame is written with its handler's first instruction") {
  Machine machine("m4");
  machine.at(1, Code().raw({0xDF00}).stay());
  const uint32_t handler = machine.at(11, Code().nops(3).give_back());
  const uint32_t saved_psr = Machine::kStack - 4;
  System& system = machine.start();
  REQUIRE(system.core().set_watchpoint(saved_psr, 4, Core::Watch::Access, true));
  for (const bool whole : {true, false}) {
    CAPTURE(whole);
    if (!whole) system.reset();
    const Time start = system.now();
    const auto run = [&] {
      if (whole) return system.run(start + 100);
      while (system.now() < start + 100) {
        if (system.run(system.now() + 1) == System::Stop::Breakpoint) return System::Stop::Breakpoint;
      }
      return System::Stop::Horizon;
    };
    REQUIRE(run() == System::Stop::Breakpoint);
    CHECK(system.core().pc() == handler + 2);
    CHECK(system.core().watch_hit() == saved_psr);
    CHECK(system.now() == start + 2);
    REQUIRE(run() == System::Stop::Breakpoint);  // read by the return
    CHECK(system.core().pc() == kCode + 2);
    CHECK(system.now() == start + 5);
    CHECK(run() == System::Stop::Horizon);
  }
}

TEST_CASE("arm: a debugger learns the registers, and stops at exact times") {
  Machine machine("m4");
  machine.at(1, Code().set(4, kData).raw({0x6020, 0x3001}).back(2));
  DebugTarget target(machine.start());
  const uint32_t loop = kCode + 8;
  const std::vector<std::string> answers =
      talk(target, {"qXfer:features:read:target.xml:0,3fff", "g", "pf", "p10", std::format("Z0,{:x},2", loop), "vCont;c", "vCont;c",
                    std::format("z0,{:x},2", loop), std::format("Z2,{:x},1", kData + 2), "vCont;c", "qRcmd," + hex("time"),
                    std::format("z2,{:x},1", kData + 2), "vCont;s", "qRcmd," + hex("time"), "pf"});
  REQUIRE(answers.size() == 15);
  for (const char* text : {"<architecture>arm</architecture>", "org.gnu.gdb.arm.m-profile\"><reg name=\"r0\" bitsize=\"32\"",
                           "org.gnu.gdb.arm.vfp\"><reg name=\"d0\" bitsize=\"64\"", "org.gnu.gdb.arm.m-system\"><reg name=\"msp\""}) {
    CAPTURE(answers[0]);
    CHECK(answers[0].find(text) != std::string::npos);
  }
  size_t digits = 0;
  for (const Core::Register& reg : machine.system().core().registers()) digits += reg.bits / 4;
  CHECK(answers[1].size() == digits);
  CHECK(answers[2] == "00140000");
  CHECK(answers[3] == "00000001");  // T
  CHECK(answers[5] == "T05thread:1;");
  CHECK(answers[6] == "T05thread:1;");
  CHECK(answers[9] == std::format("T05watch:{:x};thread:1;", kData + 2));
  CHECK(answers[10] == hex("6 ns, cycle 6\n"));
  CHECK(answers[12] == "T05thread:1;");
  CHECK(answers[13] == hex("7 ns, cycle 7\n"));
  CHECK(answers[14] == "0c140000");
}

TEST_CASE("arm: a debugged run is the run that nobody debugs") {
  const ElfImage image = load_elf(arm_data("freertos.elf"));
  Console alone_console, debugged_console;
  System alone(freertos_board(), image, alone_console), debugged(freertos_board(), image, debugged_console);
  const Time end = milliseconds(30);
  alone.run(end);
  size_t stops = 0;
  debugged.run(milliseconds(3));  // after the memory was cleared
  while (debugged.now() < end) {
    // Another part of the memory each time: variables, heap and stacks.
    const uint32_t address = Machine::kRam + static_cast<uint32_t>(debugged.now() / 100'000 * 212 % 0x8000) / 4 * 4;
    stops += watch(debugged, address, 512, Core::Watch::Access, std::min(end, debugged.now() + 100'000)).size();
  }
  CHECK(stops > 100);
  CHECK(debugged_console.text == alone_console.text);
  CHECK(difference(debugged.save(), alone.save()) == "");
}

TEST_CASE("arm: every instruction can be stepped back, through a context switch") {
  Console console;
  History history(console);
  System system(freertos_board(), load_elf(arm_data("freertos.elf")), history);
  history.start(system);
  while (system.now() < 4'690'000) history.run(4'690'000);
  std::deque<std::vector<uint8_t>> states;
  bool ticked = false, switched = false;
  for (unsigned more = 60; more > 0; more -= switched) {
    states.push_back(system.save());
    if (states.size() > 400) states.pop_front();
    REQUIRE(system.now() < 6'000'000);
    history.run(system.now() + 1);
    const uint64_t exception = system.core().read_register(16) & 0x1FF;
    ticked |= exception == 15;
    switched |= ticked && exception == 14;
  }
  const std::vector<uint8_t> last = system.save();
  const Time end = system.now();
  for (; !states.empty(); states.pop_back()) {
    REQUIRE(history.step_back());
    REQUIRE(difference(system.save(), states.back()) == "");
  }
  while (system.now() < end) history.run(end);
  CHECK(difference(system.save(), last) == "");
}

TEST_CASE("arm: going back finds the same watchpoints as going on") {
  Machine machine("m4");
  machine.at(1, Code().set(4, kData).raw({0xDF00, 0x3001, 0x6020}).back(3));  // SVC; ADDS r0, #1; STR r0, [r4]
  machine.at(11, Code().give_back());
  History history(machine.console, {.interval = 50, .bytes = 1 << 20});
  System& system = machine.start(history);
  history.start(system);
  system.core().set_watchpoint(kData, 4, Core::Watch::Write, true);
  system.core().set_watchpoint(Machine::kStack - 4, 4, Core::Watch::Access, true);
  struct Found {
    Time at;
    uint32_t pc, address;
    bool operator==(const Found&) const = default;
  };
  const auto here = [&] { return Found{system.now(), system.core().pc(), system.core().watch_hit().value()}; };
  std::vector<Found> found;
  while (found.size() < 60) {
    if (history.run(10'000) == System::Stop::Breakpoint) found.push_back(here());
  }
  for (size_t n = found.size() - 1; n-- > 0;) {
    CAPTURE(n);
    REQUIRE(history.run_back() == System::Stop::Breakpoint);
    CHECK(here() == found[n]);
  }
  CHECK(history.run_back() == System::Stop::Horizon);
  CHECK(system.now() == 0);
}

TEST_CASE("arm: coverage counts lines and both ways of a branch, and a trace shows a loop once") {
  Machine machine("m3");
  machine.at(1, Code().raw({0x2104,           // 00 MOVS r1, #4
                            0x3001, 0x3901,   // 02 ADDS r0, #1; SUBS r1, #1
                            0xD1FC,           // 06 BNE 02
                            0xB101, 0x2063,   // 08 CBZ r1, 0C; MOVS r0, #99
                            0xE7FE}));        // 0C B .
  System& system = machine.start();
  ElfImage image = system.firmware();
  image.symbols = {{"main", kCode, 14, ElfImage::Symbol::Kind::Function}};
  LineTable lines;
  lines.files = {"/main.c"};
  lines.rows = {{kCode, kCode + 2, 0, 1},     {kCode + 2, kCode + 6, 0, 2},   {kCode + 6, kCode + 8, 0, 3},
                {kCode + 8, kCode + 10, 0, 4}, {kCode + 10, kCode + 12, 0, 5}, {kCode + 12, kCode + 14, 0, 6}};
  for (const ElfImage::Segment& segment : image.segments) {
    if (segment.address == kCode) lines.code = {{kCode, segment.bytes}};
  }
  Coverage coverage;
  REQUIRE(system.core().observe(&coverage));
  machine.run(16);
  std::ostringstream report;
  coverage.write_lcov(report, image, lines);
  CHECK(report.str() ==
        "TN:\nSF:/main.c\nFN:1,main\nFNDA:1,main\nFNF:1\nFNH:1\n"
        "BRDA:3,0,0,1\nBRDA:3,0,1,3\nBRDA:4,0,0,0\nBRDA:4,0,1,1\nBRF:4\nBRH:3\n"
        "DA:1,1\nDA:2,4\nDA:3,4\nDA:4,1\nDA:5,0\nDA:6,2\nLF:6\nLH:5\nend_of_record\n");

  machine.start();
  std::ostringstream text;
  ExecutionTrace trace(text, machine.system(), lines);
  REQUIRE(machine.system().core().observe(&trace));
  machine.run(16);
  trace.finish();
  CHECK(text.str() ==
        "0 00001400-00001406 /main.c:1\n"
        "4 00001402-00001406 /main.c:2 x2\n"
        "10 00001402-00001408 /main.c:2\n"
        "14 0000140c-0000140c /main.c:6 x2\n");
}
