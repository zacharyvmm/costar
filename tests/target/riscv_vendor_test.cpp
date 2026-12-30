// What VexRiscv (as in LiteX) and Andes' cores add to RISC-V.
#include <doctest/doctest.h>

#include <stdexcept>

#include "costar/target/riscv/isa.hpp"
#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

constexpr uint32_t kIllegalInstruction = 2, kLoadMisaligned = 4, kStoreMisaligned = 6, kMeip = 1u << 11;
constexpr uint32_t kSetMie = i_type(0x73, 6, zero, 8, kMstatus);

constexpr uint32_t csrrc(Reg rd, uint32_t csr, Reg rs1) { return i_type(0x73, 3, rd, rs1, static_cast<int32_t>(csr)); }

// The handler counts in s0, keeps mcause in s1 and mtval in s2, and skips the instruction.
Program& add_skipping_handler(Program& program) {
  return program.at(kHandler)({addi(s0, s0, 1), csrr(s1, kMcause), csrr(s2, kMtval), csrr(t0, kMepc), addi(t0, t0, 4),
                               csrw(kMepc, t0), kMret});
}

// Runs one instruction with a0 = `operand`; true if it is illegal.
bool traps(const BoardSpec& spec, uint32_t instruction, uint32_t operand = 0) {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(a0, operand)({instruction, kSelf});
  add_skipping_handler(program);
  Machine machine(program, spec);
  machine.run(200);
  if (machine.x(s0) == 0) return false;
  CHECK(machine.x(s0) == 1);
  CHECK(machine.x(s1) == kIllegalInstruction);
  CHECK(machine.x(s2) == instruction);
  return true;
}

// ── VexRiscv ──────────────────────────────────────────────────────────

constexpr uint32_t kIrqMask = 0xBC0, kIrqPending = 0xFC0, kDataCacheInfo = 0xCC0;
constexpr uint32_t kInvalidateDataCache = 0x0000'500F, kInvalidateLine = 0x7005'500F;  // the line's address in a0

// LiteX has no PLIC: the core takes the lines itself.
BoardSpec vex_board(const std::string& isa = "rv32im_zicsr_zifencei_xvexriscv") {
  BoardSpec spec = board(isa, {{"user_mode", false}, {"pmp_regions", int64_t{0}}});
  std::erase_if(spec.peripherals, [](const PeripheralSpec& part) { return part.name == "plic"; });
  return spec;
}

Program& allow_external(Program& program) { return program.li(t0, kMeip)({csrw(kMie, t0), kSetMie}); }

}  // namespace

TEST_CASE("RISC-V: legacy delegation registers are hardwired to zero only when requested") {
  const BoardSpec legacy = board("rv32im_zicsr", {{"legacy_delegation", true}});
  for (const uint32_t csr : {0x302u, 0x303u}) {
    CHECK(traps(board(), csrr(a1, csr)));
    CHECK(traps(board(), csrw(csr, a0)));
    Program program;
    program.li(t0, kHandler)({csrw(kMtvec, t0), addi(a0, zero, -1), addi(a1, zero, -1),
                              csrw(csr, a0), csrr(a1, csr), kSelf});
    add_skipping_handler(program);
    Machine machine(program, legacy);
    machine.run(200);
    CHECK(machine.x(s0) == 0);
    CHECK(machine.x(a1) == 0);
  }
}

TEST_CASE("VexRiscv: without xvexriscv its CSRs and instructions are illegal") {
  const BoardSpec plain = vex_board("rv32im_zicsr_zifencei");
  for (const uint32_t csr : {kIrqMask, kIrqPending, kDataCacheInfo}) CHECK(traps(plain, csrr(a1, csr)));
  CHECK(traps(plain, kInvalidateDataCache));
  CHECK(traps(plain, kInvalidateLine));
}

TEST_CASE("VexRiscv: only its own CSRs are there, and what is pending can't be written") {
  const BoardSpec spec = vex_board();
  CHECK(!traps(spec, csrr(a1, kIrqMask)));
  CHECK(!traps(spec, csrw(kIrqMask, a0), ~0u));
  CHECK(!traps(spec, csrr(a1, kIrqPending)));
  CHECK(!traps(spec, csrr(a1, kDataCacheInfo)));
  CHECK(!traps(spec, kInvalidateDataCache));
  CHECK(!traps(spec, kInvalidateLine, kData));
  CHECK(traps(spec, csrw(kIrqPending, a0)));
  CHECK(traps(spec, csrw(kDataCacheInfo, a0)));
  for (const uint32_t csr : {0xBC1u, 0xBBFu, 0xFC1u, 0x9C0u, 0xDC0u, 0x7CAu, 0x7D0u}) CHECK(traps(spec, csrr(a1, csr)));
}

TEST_CASE("VexRiscv: the mask decides what is pending and what interrupts") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)});
  allow_external(program);
  program({csrr(a0, kIrqPending), csrr(a1, kMip)});  // lines 1 and 5 are high, and masked
  program.li(t1, 1 << 5 | 1 << 7);
  const uint32_t enables = program.here();
  program({csrw(kIrqMask, t1), kSelf});
  program.at(kHandler)({addi(s0, s0, 1), csrr(s1, kMcause), csrr(a2, kIrqPending), csrr(a3, kMip), csrr(a4, kMepc),
                        csrrc(a5, kIrqMask, a2), csrr(s2, kIrqPending), csrr(s3, kMip), csrr(s4, kIrqMask), kMret});
  Machine machine(program, vex_board());
  machine.system.core().set_irq(1, true);
  machine.system.core().set_irq(5, true);
  machine.run(500);
  CHECK(machine.x(a0) == 0);
  CHECK(machine.x(a1) == 0);
  CHECK(machine.x(s0) == 1);
  CHECK(machine.x(s1) == (0x8000'0000 | 11));
  CHECK(machine.x(a2) == 1 << 5);
  CHECK((machine.x(a3) & kMeip) != 0);
  CHECK(machine.x(a4) == enables + 4);
  CHECK(machine.x(a5) == (1 << 5 | 1 << 7));
  CHECK(machine.x(s2) == 0);  // masked again
  CHECK((machine.x(s3) & kMeip) == 0);
  CHECK(machine.x(s4) == 1 << 7);
}

TEST_CASE("VexRiscv: interrupts are levels, wake the core up, and come again until the line falls") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0), addi(t1, zero, 1), csrw(kIrqMask, t1)});
  allow_external(program);
  program({kWfi, addi(s4, s4, 1), beq(zero, zero, -8)});
  program.at(kHandler)({addi(s0, s0, 1), csrr(s1, kIrqPending), kMret});
  Machine machine(program, vex_board());
  machine.run(1000);
  CHECK(machine.x(s0) == 0);
  CHECK(machine.x(s4) == 0);  // asleep
  machine.system.core().set_irq(0, true);
  machine.run(2000);
  const uint32_t taken = machine.x(s0);
  CHECK(taken > 10);
  CHECK(machine.x(s1) == 1);
  machine.system.core().set_irq(0, false);
  machine.run(3000);
  const uint32_t at_the_end = machine.x(s0);
  CHECK(at_the_end <= taken + 1);
  machine.run(4000);
  CHECK(machine.x(s0) == at_the_end);
}

TEST_CASE("VexRiscv: line 31 is the last, and the timer interrupt is still the CLINT's") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(t1, 0x8000'0000)({csrw(kIrqMask, t1)});
  program.li(t0, kClint + 0x4000)({sw(zero, t0, 4), sw(zero, t0, 0), csrr(a0, kIrqPending), csrr(a1, kMip), kSelf});
  Machine machine(program, vex_board());
  machine.system.core().set_irq(31, true);
  machine.run(1000);
  CHECK(machine.x(a0) == 0x8000'0000);
  CHECK(machine.x(a1) == (kMeip | 1 << 7));
}

// ── Andes ─────────────────────────────────────────────────────────────

namespace {

constexpr uint32_t kMxstatus = 0x7C4, kMcacheCtl = 0x7CA, kMmiscCtl = 0x7D0;

BoardSpec andes_board() { return board("rv32imafdc_zicsr_zifencei_xandes"); }

}  // namespace

TEST_CASE("Andes: without xandes its CSRs are illegal, and with it the others still are") {
  for (const uint32_t csr : {kMxstatus, kMcacheCtl, kMmiscCtl}) {
    CHECK(traps(board(), csrr(a1, csr)));
    CHECK(!traps(andes_board(), csrr(a1, csr)));
  }
  for (const uint32_t csr : {0x7C5u, 0x7CBu, 0x7CCu, 0x7D1u, 0xBC0u, 0xFC0u, 0xFC2u}) CHECK(traps(andes_board(), csrr(a1, csr)));
}

TEST_CASE("Andes: Zephyr's reset code turns the caches on, and finds no coherence manager") {
  Program program;
  program.li(t0, 1 << 9 | 1 << 0)({csrrs(zero, kMcacheCtl, t0)});
  program.li(t0, 3 << 13)({csrrc(zero, kMcacheCtl, t0)});
  program.li(t0, 1 << 19 | 1 << 13 | 1 << 10 | 1 << 1)({csrrs(zero, kMcacheCtl, t0), csrr(a0, kMcacheCtl)});
  program.li(t0, 1 << 8 | 1 << 6 | 1 << 1)({csrrs(a1, kMmiscCtl, t0), csrr(a2, kMmiscCtl)});
  program.li(t0, ~0u)({csrw(kMxstatus, t0), csrr(a3, kMxstatus), kSelf});
  Machine machine(program, andes_board());
  machine.run(1000);
  CHECK(machine.x(a0) == 0x2603);
  CHECK(machine.x(a1) == 0x008);  // branch prediction
  CHECK(machine.x(a2) == 0x148);  // VEC_PLIC stays off
  CHECK(machine.x(a3) == 0);
}

TEST_CASE("Andes: misaligned accesses trap until mmisc_ctl.MSA_UNA allows them, and after") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(a0, kData).li(a1, 0x1234'5678).li(t1, 1 << 6);
  program({sw(a1, a0, 1), addi(s3, s1, 0), addi(s4, s0, 0)});
  program({csrrs(zero, kMmiscCtl, t1), sw(a1, a0, 1), lw(a2, a0, 1), addi(s5, s0, 0)});
  program({csrrc(zero, kMmiscCtl, t1), lw(a3, a0, 1), kSelf});
  add_skipping_handler(program);
  Machine machine(program, andes_board());
  machine.run(1000);
  CHECK(machine.x(s3) == kStoreMisaligned);
  CHECK(machine.x(s4) == 1);
  CHECK(machine.x(a2) == 0x1234'5678);
  CHECK(machine.x(s5) == 1);
  CHECK(machine.x(s0) == 2);
  CHECK(machine.x(s1) == kLoadMisaligned);
  CHECK(machine.x(a3) == 0);
}

TEST_CASE("one core can't be both, nor VexRiscv and Hazard3") {
  CHECK_THROWS_AS(riscv::parse_isa("rv32im_xvexriscv_xandes"), std::invalid_argument);
  CHECK_THROWS_AS(riscv::parse_isa("rv32im_xtheadba"), std::invalid_argument);
  BoardSpec both = vex_board();
  both.core.params["xh3irq"] = int64_t{52};
  CHECK_THROWS_AS(Machine(Program()({kSelf}), both), std::invalid_argument);
}

TEST_CASE("a snapshot has the lines and mask of VexRiscv, and Andes' control registers") {
  SUBCASE("VexRiscv") {
    Program program;
    program.li(t1, 0xF0)({csrw(kIrqMask, t1), csrr(a0, kIrqMask), csrr(a1, kIrqPending), beq(zero, zero, -8)});
    Machine first(program, vex_board()), second(program, vex_board());
    first.system.core().set_irq(6, true);
    first.run(100);
    second.system.restore(first.system.save());
    second.system.core().write_register(a0, 0);
    second.system.core().write_register(a1, 0);
    second.run(200);
    CHECK(second.x(a0) == 0xF0);
    CHECK(second.x(a1) == 1 << 6);
  }
  SUBCASE("Andes") {
    Program program;
    program.li(t1, 1 << 6)({csrw(kMmiscCtl, t1), csrw(kMcacheCtl, t1)}).li(a0, kData)({lw(a1, a0, 1), beq(zero, zero, -4)});
    Machine first(program, andes_board()), second(program, andes_board());
    first.run(100);
    second.system.restore(first.system.save());
    second.run(200);
    CHECK(second.named("mcause") == 0);  // misaligned accesses still work
  }
}
