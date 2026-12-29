// The RV32 core as a part of a system: traps, privilege, interrupts, sleep,
// time, code that changes, debugging.  What instructions compute is tested by
// riscv_replay_test.cpp and by the suites that riscv_*.py run.
#include <doctest/doctest.h>

#include <algorithm>

#include "riscv_program.hpp"
#include "translate.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

// Exception handler that keeps mcause, mepc and mtval in s0, s1 and s2, counts
// in s3, and goes on 4 bytes further.
void add_handler(Program& program) {
  program.at(kHandler)({csrr(s0, kMcause), csrr(s1, kMepc), csrr(s2, kMtval), addi(s3, s3, 1), addi(t0, s1, 4),
                        csrw(kMepc, t0), kMret});
}

struct Trap {
  uint32_t cause, pc, value;
  bool operator==(const Trap&) const = default;
};
doctest::String toString(const Trap& trap) {
  return std::format("cause {} at {:08x} with {:08x}", trap.cause, trap.pc, trap.value).c_str();
}

// What happens when `instruction` runs with `address` in a0.
Trap trap_of(uint32_t instruction, uint32_t address, const BoardSpec& spec = board()) {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(a0, address);
  const uint32_t pc = program.here();
  program({instruction, kSelf});
  add_handler(program);
  Machine machine(program, spec);
  machine.run(100);
  CHECK(machine.x(s3) == 1);
  CHECK(machine.x(s1) == pc);
  return {machine.x(s0), machine.x(s1) - kCode, machine.x(s2)};
}

}  // namespace

TEST_CASE("exceptions tell their cause, address and value") {
  constexpr uint32_t kPc = 0x14, kNowhere = 0x4000'0000;
  CHECK(trap_of(0xFFFF'FFFF, 0) == Trap{2, kPc, 0xFFFF'FFFF});
  CHECK(trap_of(csrr(a1, 0x7C0), 0) == Trap{2, kPc, csrr(a1, 0x7C0)});
  CHECK(trap_of(csrw(0xF14, a0), 0) == Trap{2, kPc, csrw(0xF14, a0)});  // read-only
  CHECK(trap_of(kEbreak, 0) == Trap{3, kPc, kCode + kPc});
  CHECK(trap_of(lw(a1, a0, 0), kData + 2) == Trap{4, kPc, kData + 2});
  CHECK(trap_of(lw(a1, a0, 0), kNowhere) == Trap{5, kPc, kNowhere});
  CHECK(trap_of(sw(a1, a0, 1), kData) == Trap{6, kPc, kData + 1});
  CHECK(trap_of(sw(a1, a0, 0), kNowhere) == Trap{7, kPc, kNowhere});
  CHECK(trap_of(sc_w(a1, a0, a0), kData + 1) == Trap{6, kPc, kData + 1});
  CHECK(trap_of(kEcall, 0) == Trap{11, kPc, 0});
  // Without compressed instructions a jump may not go to half a word.
  CHECK(trap_of(jalr(ra, a0), kCode + 0x42, board("rv32i")) == Trap{0, kPc, kCode + 0x42});
  // An operation of an extension that this core doesn't have.
  CHECK(trap_of(mul(a0, a0, a0), 0, board("rv32i")) == Trap{2, kPc, mul(a0, a0, a0)});
}

TEST_CASE("a jump to where nothing is faults there") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(a0, 0x4000'0000)({jalr(ra, a0)});
  program.at(kHandler)({csrr(s0, kMcause), csrr(s1, kMepc), csrr(s2, kMtval), kSelf});
  Machine machine(program);
  machine.run(100);
  CHECK(machine.x(s0) == 1);
  CHECK(machine.x(s1) == 0x4000'0000);
  CHECK(machine.x(s2) == 0x4000'0000);
}

TEST_CASE("an ISA string must name extensions that the core has") {
  const Program program;
  CHECK_THROWS_WITH_AS(Machine(program, board("rv32imv")), doctest::Contains("v"), std::invalid_argument);
  CHECK_THROWS_AS(Machine(program, board("rv64i")), std::invalid_argument);
  CHECK_THROWS_AS(Machine(program, board("rv32i", {{"no_such", true}})), std::invalid_argument);
}

TEST_CASE("a handler that raises its own exception for ever stops the machine") {
  Program program;
  program.li(t0, 0x4000'0000)({csrw(kMtvec, t0), kEcall});
  Machine machine(program);
  machine.run(1000);
  CHECK(machine.system.stopped());
  REQUIRE(!machine.out.events.empty());
  CHECK(machine.out.events.back().find("trap loop") != std::string::npos);
}

namespace {

constexpr uint32_t kNoCsr = 0xBC0, kNoCsrEither = 0xFC0;

// Its handler, like many, makes room on the stack first, and then reads a CSR
// that isn't there.  `more` runs in between.
Program recursing(std::initializer_list<uint32_t> more = {}) {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(sp, kData + 0x8000)({csrw(kNoCsr, zero), kSelf});
  program.at(kHandler)({addi(sp, sp, -16), sw(t0, sp, 0)})(more)({csrr(t0, kNoCsrEither), kMret});
  return program;
}

bool reports_trap_loop(Machine& machine) {
  return machine.system.stopped() && !machine.out.events.empty() &&
         machine.out.events.back().find("trap loop") != std::string::npos;
}

}  // namespace

TEST_CASE("a handler that traps after its first instruction is a trap loop, reported with what came first") {
  Machine machine(recursing());
  machine.run(100'000);
  REQUIRE(reports_trap_loop(machine));
  const std::string& report = machine.out.events.back();
  CAPTURE(report);
  CHECK(report.find("handler at 0x80000800, at 0x80000808,") != std::string::npos);
  CHECK(report.find("CSR 0xfc0") != std::string::npos);
  CHECK(report.find("0x80000014 raised exception 2 (illegal instruction 0xbc001073, CSR 0xbc0)") != std::string::npos);
}

TEST_CASE("a trap loop is found when the handler branches, or there is no RAM at sp") {
  Machine branches(recursing({beq(zero, zero, 8), kNop}));
  branches.run(100'000);
  CHECK(reports_trap_loop(branches));

  Program program;  // sp is 0
  program.li(t0, kHandler)({csrw(kMtvec, t0), csrw(kNoCsr, zero), kSelf});
  program.at(kHandler)({addi(sp, sp, -128), sw(ra, sp, 0), kMret});
  Machine no_stack(program);
  no_stack.run(100'000);
  REQUIRE(reports_trap_loop(no_stack));
  CHECK(no_stack.out.events.back().find("0x8000000c raised exception 2") != std::string::npos);
}

TEST_CASE("a trap loop is found when the handler leaves sp alone") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0), kEcall, kSelf});
  program.at(kHandler)({csrr(s0, kMcause), csrr(s1, kNoCsrEither), kMret});
  Machine machine(program);
  machine.run(100'000);
  REQUIRE(reports_trap_loop(machine));
  CHECK(machine.out.events.back().find("0x8000000c raised exception 11 (ECALL)") != std::string::npos);
}

TEST_CASE("exceptions that repeat for good reason are no trap loop") {
  constexpr Time kLong = 100'000;
  SUBCASE("the handler retries the instruction") {
    Program program;
    program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(a0, 0x4000'0000)({lw(a1, a0, 0), kSelf});
    program.at(kHandler)({addi(s3, s3, 1), kMret});
    Machine machine(program);
    machine.run(kLong);
    CHECK(!machine.system.stopped());
    CHECK(machine.x(s3) > 1000);
  }
  SUBCASE("system calls in a loop") {
    Program program;
    program.li(t0, kHandler)({csrw(kMtvec, t0), addi(sp, sp, -16), kEcall, beq(zero, zero, -8)});
    add_handler(program);
    Machine machine(program);
    machine.run(kLong);
    CHECK(!machine.system.stopped());
    CHECK(machine.x(s3) > 1000);
  }
  SUBCASE("the handler leaves with a jump, as longjmp() does") {
    Program program;
    program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(a5, kCode + 0x100);
    program.at(kCode + 0x100)({addi(sp, sp, -16), csrr(a0, kNoCsr), kSelf});
    program.at(kHandler)({addi(s3, s3, 1), addi(sp, sp, 16), jalr(zero, a5)});
    Machine machine(program);
    machine.run(kLong);
    CHECK(!machine.system.stopped());
    CHECK(machine.x(s3) > 1000);
  }
  SUBCASE("the handler meets one of its own each time, and returns from both") {
    Program program;
    program.li(t0, kHandler)({csrw(kMtvec, t0), kEcall, beq(zero, zero, -4)});
    // The outer one, with s4 = 0, keeps mepc in s5 and makes a system call.
    program.at(kHandler)({addi(s3, s3, 1), bne(s4, zero, 32), addi(s4, zero, 1), csrr(s5, kMepc), kEcall,
                          addi(s4, zero, 0), addi(s5, s5, 4), csrw(kMepc, s5), kMret,
                          csrr(t0, kMepc), addi(t0, t0, 4), csrw(kMepc, t0), kMret});
    Machine machine(program);
    machine.run(kLong);
    CHECK(!machine.system.stopped());
    CHECK(machine.x(s3) > 1000);
  }
}

TEST_CASE("user mode can't touch machine CSRs, and memory only through the PMP") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)});
  // Region 0: 32 bytes of data, no access.  Region 1: everything.
  program.li(t0, (kData >> 2) | 3)({csrw(kPmpaddr0, t0)}).li(t0, ~0u)({csrw(kPmpaddr0 + 1, t0)});
  program.li(t0, 0x1F18)({csrw(kPmpcfg0, t0)}).li(a0, kData);
  program({sw(a0, a0, 0)});  // machine mode ignores regions that aren't locked
  program({csrw(kMstatus, zero)}).li(t0, program.here() + 4 * 4)({csrw(kMepc, t0), kMret});
  const uint32_t user = program.here();
  program({csrr(a1, kMstatus), lw(a1, a0, 0), lw(a1, a0, 32), kEcall, kSelf});
  program.at(kHandler)({csrr(t1, kMcause), sw(t1, a0, 64), csrr(t1, kMepc), sw(t1, a0, 68), addi(a0, a0, 8), addi(t1, t1, 4),
                        csrw(kMepc, t1), csrr(s4, kMstatus), kMret});
  Machine machine(program);
  machine.run(500);
  CHECK(machine.word(kData) == kData);
  CHECK(machine.word(kData + 64) == 2);
  CHECK(machine.word(kData + 68) == user);
  // a0 has moved by 8, still in region 0.
  CHECK(machine.word(kData + 72) == 5);
  CHECK(machine.word(kData + 76) == user + 4);
  CHECK(machine.word(kData + 80) == 8);
  CHECK(machine.word(kData + 84) == user + 12);
  CHECK((machine.x(s4) & 0x1800) == 0);  // from user mode
  CHECK(machine.named("priv") == 0);
}

TEST_CASE("a locked PMP region binds machine mode, its own accesses and its code") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(a0, kData);
  program.li(t0, (kData >> 2) | 0x1FF)({csrw(kPmpaddr0, t0)}).li(t0, 0x99)({csrw(kPmpcfg0, t0)});  // 4 KiB, L, NAPOT, R
  program({csrw(kPmpaddr0, zero), csrr(s5, kPmpaddr0), lw(a1, a0, 0), sw(a0, a0, 4), kSelf});
  add_handler(program);
  Machine machine(program);
  machine.run(200);
  CHECK(machine.x(s0) == 7);
  CHECK(machine.x(s2) == kData + 4);
  CHECK(machine.x(s3) == 1);
  CHECK(machine.x(s5) == ((kData >> 2) | 0x1FF));
  CHECK(machine.word(kData + 4) == 0);
}

TEST_CASE("WFI sleeps until the CLINT's timer, to the nanosecond, and time goes on") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(t0, kClint + 0x4000).li(t1, 50);
  program({sw(zero, t0, 4), sw(t1, t0, 0)}).li(t1, 0x80)({csrw(kMie, t1), csrrs(zero, kMstatus, t1)});
  program.li(t1, 8)({csrrs(zero, kMstatus, t1), kWfi, kSelf});
  program.at(kHandler)({csrr(s0, kMcause), csrr(s1, kMcycle), csrr(s2, kMinstret), csrr(s3, kTime), csrr(s4, kMepc), kSelf});
  Machine machine(program);
  machine.run(1000);
  CHECK(machine.system.next_event() == 5000);  // 50 ticks of 10 MHz
  machine.run(6000);
  CHECK(machine.x(s0) == 0x8000'0007);
  CHECK(machine.x(s1) == 5001);
  CHECK(machine.x(s2) < 50);
  CHECK(machine.x(s3) == 50);
}

TEST_CASE("an interrupt that is enabled in mie wakes WFI with interrupts off, and waits") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(t0, kClint + 0x4000).li(t1, 10)({sw(zero, t0, 4), sw(t1, t0, 0)});
  program.li(t1, 0x80)({csrw(kMie, t1), kWfi, csrr(a0, kMip), addi(a1, zero, 1), kSelf});
  add_handler(program);
  Machine machine(program);
  machine.run(1500);
  CHECK(machine.x(a0) == 0x80);
  CHECK(machine.x(a1) == 1);
  CHECK(machine.x(s3) == 0);
}

TEST_CASE("vectored interrupts go to base + 4 * cause, exceptions to the base") {
  Program program;
  program.li(t0, kHandler | 1)({csrw(kMtvec, t0), kEcall}).li(t0, 8)({csrw(kMie, t0), csrw(kMstatus, t0)});
  program.li(t0, kClint).li(t1, 1)({sw(t1, t0, 0), kSelf});
  program.at(kHandler)({beq(zero, zero, 0x40), kNop, kNop, addi(a1, zero, 33), kSelf});
  program.at(kHandler + 0x40)({csrr(a0, kMcause), csrr(t0, kMepc), addi(t0, t0, 4), csrw(kMepc, t0), kMret});
  Machine machine(program);
  machine.run(300);
  CHECK(machine.x(a0) == 11);
  CHECK(machine.x(a1) == 33);
  CHECK(machine.named("mcause") == 0x8000'0003);
}

TEST_CASE("received bytes interrupt through the PLIC, claimed once each") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(t0, kUart).li(t1, 3)({sb(t1, t0, 3), addi(t1, zero, 1), sb(t1, t0, 1)});  // 8 bits
  program.li(t0, kPlic)({sw(t1, t0, 40)}).li(t0, kPlic + 0x2000).li(t1, 1 << 10)({sw(t1, t0, 0)});
  program.li(s1, kPlic + 0x20'0004).li(s2, kUart).li(t1, 0x800)({csrw(kMie, t1)}).li(t1, 8)({csrrs(zero, kMstatus, t1)});
  program({kWfi, beq(zero, zero, -4)});
  program.at(kHandler)({lw(a0, s1, 0), lbu(a1, s2, 0), sw(a0, s1, 0), addi(s3, s3, 1), add(s4, s4, a1), kMret});
  Machine machine(program);
  machine.run(1000);
  CHECK(machine.x(s3) == 0);
  machine.system.receive("uart0", {5, 7});
  machine.run(1010);
  CHECK(machine.x(s3) == 1);
  CHECK(machine.x(a0) == 10);
  CHECK(machine.x(s4) == 5);
  // Divisor 1 at 3.6864 MHz: 10 bits of 16 clocks are 43.4 us.
  machine.run(44'300);
  CHECK(machine.x(s3) == 1);
  machine.run(44'420);
  CHECK(machine.x(s3) == 2);
  CHECK(machine.x(s4) == 12);
}

TEST_CASE("code that a program writes is executed, wherever its old form was run") {
  Program program;
  program.li(a0, kCode + 0x100).li(t1, addi(s0, s0, 16)).li(s1, 3);
  const uint32_t loop = program.here();
  program({jalr(ra, a0), sw(t1, a0, 0), kFenceI, addi(s1, s1, -1), bne(s1, zero, static_cast<int32_t>(loop - program.here()) - 16),
           kSelf});
  program.at(kCode + 0x100)({addi(s0, s0, 1), jalr(zero, ra)});
  Machine machine(program);
  machine.run(200);
  CHECK(machine.x(s0) == 33);
}

TEST_CASE("another's store breaks a reservation; one's own doesn't until it is used") {
  Program program;
  program.li(a0, kData)({lr_w(a1, a0), kNop, kNop, sc_w(a2, a0, a0), sc_w(a3, a0, a0), lr_w(a1, a0), kNop, kNop, sc_w(a4, a0, a0),
                         kSelf});
  Machine machine(program);
  machine.run(8);
  machine.system.bus().write(kData, 4, 1);
  machine.run(100);
  CHECK(machine.x(a2) == 0);
  CHECK(machine.x(a3) == 1);
  CHECK(machine.x(a4) == 1);
}

TEST_CASE("semihosting prints and exits") {
  const auto call = [](Program& program, uint32_t operation, uint32_t argument) {
    program.li(a0, operation).li(a1, argument);
    while (program.here() % 16 != 0) program({kNop});
    program({0x01F0'1013, kEbreak, 0x4070'5013});
  };
  Program program;
  call(program, 0x04, kCode + 0x200);  // SYS_WRITE0
  call(program, 0x18, 0x2'0026);       // SYS_EXIT: ADP_Stopped_ApplicationExit
  program.at(kCode + 0x200)({0x0A69'6968, 0});
  Machine machine(program);
  machine.run(200);
  CHECK(machine.system.status() == 0);
  REQUIRE(machine.out.events.size() == 1);
  CHECK(machine.out.events[0].ends_with("log hii\n"));
}

TEST_CASE("breakpoints stop before an instruction, watchpoints after an access") {
  Program program;
  program.li(a0, kData);
  const uint32_t loop = program.here();
  program({addi(s0, s0, 1), sw(s0, a0, 0), lw(a1, a0, 4), beq(zero, zero, -12)});
  Machine machine(program);
  Core& core = machine.system.core();

  core.set_breakpoint(loop + 4, true);
  for (uint32_t round = 1; round <= 3; ++round) {
    CHECK(machine.system.run(kNever) == System::Stop::Breakpoint);
    CHECK(core.pc() == loop + 4);
    CHECK(machine.x(s0) == round);
  }
  CHECK(!core.watch_hit());
  core.set_breakpoint(loop + 4, false);

  CHECK(core.set_watchpoint(kData + 1, 1, Core::Watch::Write, true));
  CHECK(machine.system.run(kNever) == System::Stop::Breakpoint);
  CHECK(core.watch_hit() == kData + 1);
  CHECK(core.pc() == loop + 8);
  core.set_watchpoint(kData + 1, 1, Core::Watch::Write, false);

  CHECK(core.set_watchpoint(kData + 4, 4, Core::Watch::Read, true));
  CHECK(machine.system.run(kNever) == System::Stop::Breakpoint);
  CHECK(core.watch_hit() == kData + 4);
  CHECK(core.pc() == loop + 12);
  core.set_watchpoint(kData + 4, 4, Core::Watch::Read, false);
  CHECK(machine.system.run(machine.system.now() + 100) == System::Stop::Horizon);
}

namespace {

// Where two snapshots differ first, or nothing: their contents are too long to print.
std::string difference(const std::vector<uint8_t>& ours, const std::vector<uint8_t>& other) {
  const auto [at, there] = std::ranges::mismatch(ours, other);
  if (at == ours.end() && there == other.end()) return "";
  return std::format("byte {} of {} and {}", at - ours.begin(), ours.size(), other.size());
}

// Everything at once: a timer that interrupts every 700 ns, output, stores,
// floating point, code that changes, sleep and user mode.
Program busy_program() {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(gp, kClint + 0x4000).li(tp, kUart).li(a0, kData).li(a5, kCode + 0x400);
  program.li(t1, 7)({sw(zero, gp, 4), sw(t1, gp, 0)}).li(t0, ~0u)({csrw(kPmpaddr0, t0)}).li(t0, 0x1F)({csrw(kPmpcfg0, t0)});
  program.li(t0, 0x6000)({csrw(kMstatus, t0)}).li(t0, 0x80)({csrw(kMie, t0)});
  program.li(t0, kCode + 0x200)({csrw(kMepc, t0), kMret});
  program.at(kCode + 0x200)({addi(s0, s0, 3), add(s1, s1, s0), mul(s1, s1, s0), sw(s1, a0, 0), lw(a1, a0, 0),
                             0xD005'F553u,      // fcvt.s.w fa0, a1
                             0x10A5'7553u,      // fmul.s fa0, fa0, fa0
                             sw(a1, a0, 8), jalr(ra, a5), lbu(a2, a0, 9), add(s1, s1, a2), beq(zero, zero, -44)});
  program.at(kCode + 0x400)({addi(s4, s4, 1), jalr(zero, ra)});
  program.at(kHandler)({lw(t1, gp, 0), addi(t1, t1, 7), sw(t1, gp, 0), sb(s0, tp, 0), lw(t2, a5, 0), lui(t1, 0x100),
                        add(t2, t2, t1), sw(t2, a5, 0), kFenceI, addi(s3, s3, 1), kMret});
  return program;
}

}  // namespace

TEST_CASE("the slices a run is cut into, and snapshots, change nothing") {
  const Program program = busy_program();
  constexpr Time kEnd = 40'000;
  Machine whole(program);
  whole.run(kEnd);
  const std::vector<uint8_t> expected = whole.system.save();
  CHECK(whole.x(s3) == 57);
  CHECK(whole.out.events.size() > 1);

  for (const Time slice : {1, 7, 100}) {
    CAPTURE(slice);
    Machine machine(program);
    for (Time horizon = slice; horizon < kEnd; horizon += slice) machine.run(horizon);
    machine.run(kEnd);
    CHECK(difference(machine.system.save(), expected) == "");
    CHECK(machine.out.events == whole.out.events);
  }

  Machine first(program), second(program);
  first.run(12'345);
  second.run(777);  // so that its caches hold other code
  second.system.restore(first.system.save());
  second.run(kEnd);
  CHECK(difference(second.system.save(), expected) == "");
}

TEST_CASE("a trap loop is found at the same instruction in slices and from a snapshot") {
  const Program program = recursing();
  constexpr Time kEnd = 100'000;
  Machine whole(program);
  whole.run(kEnd);
  REQUIRE(reports_trap_loop(whole));

  Machine sliced(program);
  for (Time horizon = 7; horizon < kEnd && !sliced.system.stopped(); horizon += 7) sliced.run(horizon);
  CHECK(sliced.out.events == whole.out.events);
  CHECK(difference(sliced.system.save(), whole.system.save()) == "");

  Machine first(program), second(program);
  first.run(500);  // halfway
  REQUIRE(!first.system.stopped());
  second.system.restore(first.system.save());
  second.run(kEnd);
  CHECK(second.out.events == whole.out.events);
  CHECK(difference(second.system.save(), whole.system.save()) == "");
}

TEST_CASE("translate: a trap loop is found at the same instruction") {
  if (!can_translate()) return;
  const ElfImage image = with_functions(recursing().image(), {kCode, kHandler});
  Recorder out;
  System interpreted(board(), image, out);
  TranslatedSystem<Recorder> translated(image, board());
  interpreted.run(100'000);
  translated.system.run(100'000);
  REQUIRE(interpreted.stopped());
  CHECK(translated.out.events == out.events);
  CHECK(difference(translated.system.save(), interpreted.save()) == "");
}

TEST_CASE("an observer sees every instruction and changes nothing") {
  struct Path : InstructionObserver {
    uint64_t count = 0, broken = 0;
    uint32_t expected = kCode;
    void executed(uint32_t pc, uint32_t next) override {
      ++count;
      const bool interrupted = pc == kHandler;
      if (pc != expected && !interrupted) ++broken;
      expected = next;
    }
  } path;
  const Program program = busy_program();
  Machine plain(program), observed(program);
  CHECK(observed.system.core().observe(&path));
  plain.run(20'000);
  observed.run(20'000);
  CHECK(difference(plain.system.save(), observed.system.save()) == "");
  CHECK(path.count == observed.system.core().cycles());
  CHECK(path.broken == 0);
}

TEST_CASE("a breakpoint that a debugger steps over, taking it away meanwhile, stops the next time round") {
  Program program;
  program({addi(s0, s0, 1), kNop, beq(zero, zero, -8)});
  Machine machine(program);
  Core& core = machine.system.core();
  for (uint32_t round = 1; round <= 4; ++round) {
    CAPTURE(round);
    core.set_breakpoint(kCode, true);
    CHECK(machine.system.run(kNever) == System::Stop::Breakpoint);
    CHECK(core.pc() == kCode);
    CHECK(machine.x(s0) == round - 1);
    core.set_breakpoint(kCode, false);
    machine.run(machine.system.now() + 1);
    CHECK(core.pc() == kCode + 4);
  }
}
