// The GDB server's side of the protocol, and visiting a system's past.  With a
// real GDB: riscv_gdb.py.
#include <doctest/doctest.h>

#include <thread>

#include "costar/host_os.hpp"
#include "costar/target/history.hpp"
#include "gdb_script.hpp"
#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

// Counts in s0, stores the count, prints its low byte every 256 rounds, and
// sleeps for 1 ms after 1024.
Program counting() {
  Program program;
  program.li(a0, kData).li(tp, kUart).li(t0, kClint + 0x4000).li(t1, 10'000)({sw(zero, t0, 4), sw(t1, t0, 0)});
  program.li(t0, 0x80)({csrw(kMie, t0)}).li(a2, 1024);
  program({addi(s0, s0, 1), sw(s0, a0, 0), i_type(0x13, 7, t2, s0, 0xFF), bne(t2, zero, 8), sb(s0, tp, 0),
           bne(s0, a2, -20), kWfi, addi(s1, s1, 1), kSelf});
  return program;
}
constexpr uint32_t kLoop = kCode + 0x3C;

BoardSpec board_at(uint64_t hz) {
  BoardSpec spec = board();
  spec.core.hz = hz;
  return spec;
}

struct Reversible {
  explicit Reversible(const Program& program, History::Limits limits = {}, uint64_t hz = 1'000'000'000)
      : history(out, limits), system(board_at(hz), program.image(), history) {
    history.start(system);
  }
  Recorder out;
  History history;
  System system;
};

}  // namespace

TEST_CASE("a debugger reads and writes registers and memory") {
  Machine machine(counting());
  DebugTarget target(machine.system);
  const std::vector<std::string> answers =
      talk(target, {"?", "p20", "P8=78563412", "p8", "m80004000,4", "M80004000,2:beef", "m80004000,4", "m40000000,4",
                    "mc000000,4", "m10000005,1", "X80004001,2:}]}\x03", "m80004000,4", "nonsense", "p999"});
  CHECK(answers == std::vector<std::string>{"T05thread:1;", "00000080", "OK", "78563412", "00000000", "OK", "beef0000", "E0e",
                                            "00000000", "60", "OK", "be7d2300", "", "E01"});
  CHECK(machine.system.now() == 0);
}

TEST_CASE("a debugger learns the registers from their description") {
  Machine machine(counting());
  DebugTarget target(machine.system);
  const std::vector<std::string> answers = talk(target, {"qXfer:features:read:target.xml:0,3fff", "g"});
  REQUIRE(answers.size() == 2);
  CHECK(answers[0].starts_with("l<?xml"));
  CHECK(answers[0].find("<feature name=\"org.gnu.gdb.riscv.cpu\"><reg name=\"zero\" bitsize=\"32\"") != std::string::npos);
  size_t digits = 0;
  for (const Core::Register& reg : machine.system.core().registers()) digits += (reg.bits + 7) / 8 * 2;
  CHECK(answers[1].size() == digits);
}

TEST_CASE("breakpoints, watchpoints and steps stop at exact times") {
  Machine machine(counting());
  DebugTarget target(machine.system);
  const std::string loop = std::format("{:x}", kLoop);
  const std::vector<std::string> answers = talk(
      target, {"qSupported:swbreak+;hwbreak+", "Z0," + loop + ",4", "vCont;c", "vCont;c:1", "z0," + loop + ",4", "Z2,80004002,1",
               "vCont;c", "z2,80004002,1", "Z2,80004000,4", "vCont;c", "z2,80004000,4", "qRcmd," + hex("time"), "vCont;s:1",
               "qRcmd," + hex("time"), "vCont;r" + loop + ",80000054:1", "qRcmd," + hex("run-for 1us"), "D"});
  REQUIRE(answers.size() == 17);
  CHECK(answers[2] == "T05swbreak:;thread:1;");
  CHECK(answers[3] == "T05swbreak:;thread:1;");
  // Byte 2 is never written on its own: the word store covers it.
  CHECK(answers[6] == "T05watch:80004002;thread:1;");
  CHECK(answers[9] == "T05watch:80004000;thread:1;");
  CHECK(answers[11] == hex("27 ns, cycle 27\n"));
  CHECK(answers[12] == "T05thread:1;");
  CHECK(answers[13] == hex("28 ns, cycle 28\n"));
  CHECK(answers[14] == "T05thread:1;");
  CHECK(answers[15] == hex("6139 ns, cycle 6139\n"));
  CHECK(answers[16] == "OK");
}

TEST_CASE("above 1 GHz a step is still one instruction") {
  constexpr uint64_t kHz = 4'000'000'000;
  Recorder out;
  System system(board_at(kHz), counting().image(), out);
  DebugTarget target(system);
  Machine slower(counting());
  for (uint64_t cycle = 1; cycle <= 200; ++cycle) {
    CHECK(talk(target, {"s"}) == std::vector<std::string>{"T05thread:1;"});
    slower.run(cycle);
    REQUIRE(system.core().cycles() == cycle);
    REQUIRE(system.now() == cycle / 4);
    REQUIRE(system.core().pc() == slower.system.core().pc());
  }
}

TEST_CASE("a debugged run is the run that nobody debugs") {
  const Program program = counting();
  Machine alone(program), debugged(program);
  alone.run(2'000'000);
  DebugTarget target(debugged.system);
  std::vector<std::string> packets = {std::format("Z0,{:x},4", kLoop + 16)};  // the output
  for (int i = 0; i < 4; ++i) packets.insert(packets.end(), {"vCont;c", "vCont;s"});
  packets.insert(packets.end(), {"vCont;s", "vCont;s", "vCont;s", "vCont;s", "qRcmd," + hex("run-until 2ms")});
  talk(target, packets);
  CHECK(debugged.system.now() == 2'000'000);
  CHECK(debugged.x(s1) == 1);
  CHECK(alone.out.events == debugged.out.events);
  CHECK(alone.system.save() == debugged.system.save());
}

TEST_CASE("debuggers connect over TCP, one after the other") {
  Machine machine(counting());
  DebugTarget target(machine.system);
  GdbServer server(0);
  CHECK_THROWS_AS(GdbServer{server.port()}, std::system_error);  // taken
  // Sends `packets`, and returns all that was answered by the time `last` was.
  const auto debugger = [&](std::string packets, std::string last) {
    host_os::Socket socket(SOCK_STREAM);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(server.port());
    ::connect(socket.get(), reinterpret_cast<const sockaddr*>(&address), sizeof address);
    host_os::writable(socket.get(), 5000);  // connected
    ::send(socket.get(), packets.data(), packets.size(), host_os::kSendFlags);
    std::string answers;
    char buffer[4096];
    while (answers.find(last) == std::string::npos && host_os::readable(socket.get(), 5000)) {
      const auto size = ::recv(socket.get(), buffer, sizeof buffer, 0);
      if (size <= 0) break;
      answers.append(buffer, static_cast<size_t>(size));
    }
    return answers;
  };
  std::string answers;
  GdbSession::End end{};
  {
    std::thread first([&] { answers = debugger("$p20#d2", "$00000080#88"); });
    end = server.serve(target);  // until it hangs up
    first.join();
    CHECK(end == GdbSession::End::HungUp);
    CHECK(answers == "+$00000080#88");
  }
  {
    // More than a socket takes at once, and Ctrl-C while the firmware runs.
    std::thread second([&] { answers = debugger("$m80000000,1000#e2$vCont;c#a8\x03$D#44", "$OK#9a"); });
    end = server.serve(target);
    second.join();
    CHECK(end == GdbSession::End::Detached);
    CHECK(answers.size() > 0x2000);
    CHECK(answers.find("$T02") != std::string::npos);
    CHECK(answers.ends_with("$OK#9a"));
  }
}

TEST_CASE("firmware that fails stops once to be looked at; one that ends is gone") {
  const auto ending = [](uint32_t status) {
    Program program;
    program.li(a0, 0x10'0000).li(a1, status)({sw(a1, a0, 0), kSelf});
    return program;
  };
  Machine good(ending(0x5555)), bad(ending(0x7'3333));
  DebugTarget good_target(good.system), bad_target(bad.system);
  CHECK(talk(good_target, {"vCont;c", "?"}) == std::vector<std::string>{"W00", "W00"});
  CHECK(talk(bad_target, {"vCont;c", "p20", "vCont;c"}) == std::vector<std::string>{"T06thread:1;", "14000080", "W07"});
}

TEST_CASE("every instruction can be stepped back, through sleep and output, and the outside sees nothing twice") {
  uint64_t ghz = 1;
  SUBCASE("at 1 GHz") {}
  SUBCASE("at 3 GHz") { ghz = 3; }
  SUBCASE("at 8 GHz") { ghz = 8; }
  CAPTURE(ghz);
  Reversible machine(counting(), {}, ghz * 1'000'000'000);
  std::vector<std::vector<uint8_t>> states;
  // The last instructions before the core sleeps, and two after it wakes.
  while (machine.history.run(4090 / ghz) == System::Stop::Sent) {
  }
  while (machine.system.core().read_register(s1) == 0) {
    const bool awake = machine.system.core().idle_cycles() == 0;
    if (awake) states.push_back(machine.system.save());
    const Time next = machine.system.next_event();
    awake || next == machine.system.now() ? machine.history.step() : machine.history.run(next);
  }
  REQUIRE(states.size() > 1000);
  const std::vector<std::string> events = machine.out.events;
  const std::vector<uint8_t> last = machine.system.save();
  const Time end = machine.system.now();
  const uint64_t cycles = machine.system.cycles();

  for (size_t i = 0; i < 40; ++i) {
    REQUIRE(machine.history.step_back());
    REQUIRE(machine.system.save() == states[states.size() - 1 - i]);
  }
  while (machine.system.now() < end) machine.history.run(end);
  while (machine.system.cycles() < cycles) machine.history.step();
  CHECK(machine.system.save() == last);
  CHECK(machine.out.events == events);
}

TEST_CASE("going back finds the last breakpoint, and the beginning") {
  uint64_t hz = 1'000'000'000;
  SUBCASE("at 1 GHz") {}
  SUBCASE("at 5 GHz") { hz *= 5; }
  Reversible machine(counting(), {.interval = 700, .bytes = 2'000'000}, hz);  // so that snapshots are dropped
  while (machine.history.run(1'500'000) != System::Stop::Horizon) {
  }
  machine.system.core().set_breakpoint(kLoop, true);
  for (uint32_t count = 1023; count > 1000; --count) {
    REQUIRE(machine.history.run_back() == System::Stop::Breakpoint);
    CHECK(machine.system.core().pc() == kLoop);
    CHECK(machine.system.core().read_register(s0) == count);
  }
  machine.system.core().set_breakpoint(kLoop, false);
  CHECK(machine.history.run_back() == System::Stop::Horizon);
  CHECK(machine.system.now() == 0);
  CHECK(!machine.history.step_back());
}

TEST_CASE("what arrived is part of the past; a change there starts another future") {
  Program program;
  program.li(a0, kUart).li(t0, 3)({sb(t0, a0, 3), lbu(a1, a0, 5), i_type(0x13, 7, a1, a1, 1), beq(a1, zero, -8), lbu(a2, a0, 0),
                                   add(s0, s0, a2), beq(zero, zero, -20)});
  Reversible machine(program);
  machine.history.run(1000);
  machine.history.receive("uart0", {40});
  machine.history.run(2000);
  machine.history.receive("uart0", {2});
  machine.history.run(100'000);
  const auto sum = [&] { return machine.system.core().read_register(s0); };
  CHECK(sum() == 42);
  const std::vector<uint8_t> after = machine.system.save();

  machine.system.core().set_watchpoint(kUart, 1, Core::Watch::Read, true);
  CHECK(machine.history.run_back() == System::Stop::Breakpoint);
  CHECK(sum() == 40);
  machine.system.core().set_watchpoint(kUart, 1, Core::Watch::Read, false);
  while (machine.system.now() < 100'000) machine.history.run(100'000);
  CHECK(machine.system.save() == after);

  machine.system.core().set_watchpoint(kUart, 1, Core::Watch::Read, true);
  CHECK(machine.history.run_back() == System::Stop::Breakpoint);
  machine.system.core().set_watchpoint(kUart, 1, Core::Watch::Read, false);
  machine.system.core().write_register(s0, 100);
  machine.history.changed();
  const Time changed_at = machine.system.now();
  machine.history.run(changed_at + 20);
  CHECK(sum() == 102);
  while (machine.system.now() > changed_at) REQUIRE(machine.history.step_back());
  CHECK(sum() == 100);
}

TEST_CASE("the past is exact between two instructions of one nanosecond") {
  Reversible machine(counting(), {}, 4'000'000'000);
  const auto count = [&] { return machine.system.core().read_register(s0); };
  const auto steps = [&](int n) {
    while (n-- > 0) machine.history.step();
  };
  machine.history.run(100);
  steps(2);
  const uint64_t counted = count();
  machine.system.core().write_register(s0, 500);
  machine.history.changed();
  machine.history.receive("uart0", {7});
  REQUIRE(machine.system.core().cycles() == 402);
  steps(1);
  const std::vector<uint8_t> next = machine.system.save();
  REQUIRE(machine.system.now() == 100);
  const auto run_on = [&] {
    while (machine.system.now() < 300) machine.history.run(300);
  };
  run_on();
  const std::vector<uint8_t> later = machine.system.save();

  while (machine.system.now() > 100) REQUIRE(machine.history.step_back());  // to its last cycle, 403
  CHECK((machine.system.save() == next));
  REQUIRE(machine.history.step_back());
  CHECK(machine.system.core().cycles() == 402);
  CHECK(count() == 500);
  run_on();
  CHECK((machine.system.save() == later));

  while (machine.system.core().cycles() > 401) REQUIRE(machine.history.step_back());
  steps(1);
  CHECK(count() == counted);  // running again doesn't repeat what the debugger did
}

TEST_CASE("the server listens on this computer, on a port of its own") {
  const GdbServer first(0), second(0);
  CHECK(first.port() != 0);
  CHECK(first.port() != second.port());
  CHECK_THROWS_AS(GdbServer(first.port()), std::system_error);
}
