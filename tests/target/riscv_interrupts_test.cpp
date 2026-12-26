// The interrupt controllers that work closely with the core: the CLIC, and
// Hazard3's.  The programs follow the examples in their specifications.
#include <doctest/doctest.h>

#include <algorithm>

#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

constexpr uint32_t kSetMie = i_type(0x73, 6, zero, 8, kMstatus), kClearMie = i_type(0x73, 7, zero, 8, kMstatus);

constexpr uint32_t csrrsi(Reg rd, uint32_t csr, uint32_t bits) { return i_type(0x73, 6, rd, bits, static_cast<int32_t>(csr)); }
constexpr uint32_t csrrci(Reg rd, uint32_t csr, uint32_t bits) { return i_type(0x73, 7, rd, bits, static_cast<int32_t>(csr)); }

// ── CLIC ──────────────────────────────────────────────────────────────

constexpr uint32_t kClic = 0x0D00'0000, kTable = kData + 0x100;
constexpr uint32_t kMtvt = 0x307, kMnxti = 0x345, kMintthresh = 0x347, kMscratchcsw = 0x348, kMscratchcswl = 0x349,
                   kMiselect = 0x350, kMireg = 0x351, kMireg2 = 0x352, kMintstatus = 0xFB1;
constexpr uint32_t kLevel = 0, kVectored = 1, kEdge = 2;

BoardSpec clic_board(Params params = {}) {
  BoardSpec spec = board();
  std::erase_if(spec.peripherals, [](const PeripheralSpec& part) { return part.name == "plic"; });
  spec.peripherals.push_back({.type = "riscv-clic", .name = "clic", .base = kClic, .size = 0x5000, .params = std::move(params)});
  return spec;
}

constexpr uint32_t word_of(uint32_t interrupt) { return kClic + 0x1000 + 4 * interrupt; }

// CLIC mode with 8 level bits, the handler at kHandler and the table at kTable.
Program clic_program() {
  Program program;
  program.li(t0, kHandler | 3)({csrw(kMtvec, t0)}).li(t0, kTable)({csrw(kMtvt, t0)});
  program.li(t0, kClic)({addi(t1, zero, 8), sw(t1, t0, 0)});
  return program;
}
void enable(Program& program, uint32_t interrupt, uint32_t level, uint32_t attributes) {
  program.li(t0, word_of(interrupt)).li(t1, level << 24 | attributes << 16 | 1 << 8)({sw(t1, t0, 0)});
}

}  // namespace

TEST_CASE("CLIC: a higher level preempts a handler, and mret goes back to the lower one") {
  Program program = clic_program();
  enable(program, 20, 0x80, kLevel);
  enable(program, 21, 0xC0, kLevel);
  program({kSetMie});
  const uint32_t idle = program.here();
  program({kSelf});
  // The first handler allows more interrupts and spins; the second disables its own.
  program.at(kHandler)({addi(s0, s0, 1), addi(t2, zero, 2), beq(s0, t2, 28), csrr(a0, kMcause), csrr(a1, kMintstatus),
                        csrr(a2, kMepc), kSetMie, kSelf, kSelf});
  program({csrr(a3, kMcause), csrr(a4, kMintstatus), csrr(a5, kMepc)}).li(t0, word_of(21) + 1)({sb(zero, t0, 0), kMret});
  Machine machine(program, clic_board());
  machine.run(100);
  CHECK(machine.x(s0) == 0);

  machine.system.core().set_irq(20, true);
  machine.run(200);
  CHECK(machine.x(s0) == 1);
  CHECK(machine.x(a0) == (0xB800'0000 | 20));  // interrupt, mpp = M, mpie, from level 0
  CHECK(machine.x(a1) == 0x8000'0000);
  CHECK(machine.x(a2) == idle);
  const uint32_t spinning = machine.system.core().pc();

  machine.system.core().set_irq(21, true);
  machine.run(300);
  CHECK(machine.x(s0) == 2);
  CHECK(machine.x(a3) == (0xB800'0000 | 0x80 << 16 | 21));  // from level 0x80
  CHECK(machine.x(a4) == 0xC000'0000);
  CHECK(machine.x(a5) == spinning);
  CHECK(machine.system.core().pc() == spinning);
  CHECK(machine.word(word_of(21)) == 0xC0C0'0001);  // machine mode, disabled, still pending
}

TEST_CASE("CLIC: a vectored interrupt goes where the table says, and its edge is served") {
  Program program = clic_program();
  enable(program, 30, 0x40, kVectored | kEdge);
  program({kSetMie, kSelf});
  program.at(kCode + 0x400)({addi(s0, s0, 1), csrr(a1, kMintstatus), kMret});
  program.at(kTable + 4 * 30)({kCode + 0x401});  // bit 0 is ignored
  Machine machine(program, clic_board());
  machine.run(100);
  machine.system.core().set_irq(30, true);
  machine.run(200);
  CHECK(machine.x(s0) == 1);  // the line is still high
  CHECK(machine.x(a1) == 0x4000'0000);
  machine.system.core().set_irq(30, false);
  machine.run(300);
  CHECK(machine.x(s0) == 1);
  machine.system.core().set_irq(30, true);
  machine.run(400);
  CHECK(machine.x(s0) == 2);
}

TEST_CASE("CLIC: a table that can't be read raises an exception, and mret tries again") {
  constexpr uint32_t kNowhere = 0x4000'0000;
  Program program = clic_program();
  program.li(t0, kNowhere)({csrw(kMtvt, t0)});
  enable(program, 30, 0x40, kVectored | kEdge);
  program({kSetMie, kSelf});
  program.at(kCode + 0x400)({addi(s0, s0, 1), kSelf});
  program.at(kHandler)({csrr(a0, kMcause), csrr(a1, kMepc), csrr(a2, kMtval)}).li(t0, kTable + 4 * 30)({csrw(kMepc, t0), kMret});
  program.at(kTable + 4 * 30)({kCode + 0x400});
  Machine machine(program, clic_board());
  machine.run(100);
  machine.system.core().set_irq(30, true);
  machine.run(200);
  CHECK(machine.x(a0) == (0x7000'0001 | 0x40 << 16));  // minhv, mpp = M, interrupts off, instruction access fault
  CHECK(machine.x(a1) == kNowhere + 4 * 30);
  CHECK(machine.x(a2) == kNowhere + 4 * 30);
  CHECK(machine.x(s0) == 1);
}

TEST_CASE("CLIC: mnxti serves interrupts one after another in one trap, the most urgent first") {
  Program program = clic_program();
  enable(program, 20, 0x40, kEdge);
  enable(program, 21, 0x80, kEdge);
  enable(program, 22, 0x80, kEdge);
  // All three become pending at once, by software.
  program.li(t0, word_of(20)).li(t1, 1)({sb(t1, t0, 0), sb(t1, t0, 4), sb(t1, t0, 8), kSetMie, kSelf});
  program.at(kHandler).li(s1, kData)({addi(s2, s2, 1), csrrsi(a0, kMnxti, 8)});
  // sw a0; csrr mintstatus; sw; next
  program({beq(a0, zero, 32), sw(a0, s1, 0), csrr(a1, kMintstatus), sw(a1, s1, 4), addi(s1, s1, 8), kClearMie,
           csrrsi(a0, kMnxti, 8), beq(zero, zero, -28), kMret});
  Machine machine(program, clic_board());
  machine.run(300);
  CHECK(machine.x(s2) == 1);
  const auto served = [&](uint32_t index) { return std::pair(machine.word(kData + 8 * index), machine.word(kData + 8 * index + 4)); };
  CHECK(served(0) == std::pair(kTable + 4 * 22, 0x8000'0000u));  // of equals, the highest number
  CHECK(served(1) == std::pair(kTable + 4 * 21, 0x8000'0000u));
  CHECK(served(2) == std::pair(kTable + 4 * 20, 0x4000'0000u));
  CHECK(served(3) == std::pair(0u, 0u));
}

TEST_CASE("CLIC: the threshold holds back interrupts and wakes nobody") {
  Program program = clic_program();
  enable(program, 7, 0x80, kLevel);  // the CLINT's timer
  program.li(t0, 0x80)({csrw(kMintthresh, t0)}).li(t0, kClint + 0x4000).li(t1, 1)({sw(t1, t0, 0), sw(zero, t0, 4)});
  program({kWfi, addi(s0, s0, 1), kSelf});
  Machine machine(program, clic_board());
  machine.run(1000);
  CHECK(machine.x(s0) == 0);
  machine.run(1'000'000);
  CHECK(machine.x(s0) == 0);
  CHECK(machine.system.core().idle_cycles() == UINT64_MAX);
}

TEST_CASE("CLIC: miselect reaches the registers that are also in memory") {
  Program program = clic_program();
  const auto write = [&](uint32_t select, uint32_t csr, uint32_t value) {
    program.li(t0, select).li(t1, value)({csrw(kMiselect, t0), csrw(csr, t1)});
  };
  write(0x1000 + 20 / 4, kMireg, 0x4433'2211);
  write(0x1000 + 20 / 4, kMireg2, 0x0000'0302);
  write(0x1400, kMireg2, 5 << 20);
  write(0x1400, kMireg, 1 << 20);  // 20 is edge-triggered
  program({csrr(a0, kMireg), csrr(a1, kMireg2)}).li(t0, 0x14A0)({csrw(kMiselect, t0), csrr(a2, kMireg), kSelf});
  Machine machine(program, clic_board({{"ctl_bits", int64_t{4}}}));
  machine.run(200);
  CHECK(machine.word(word_of(20)) == 0x1FC2'0101);
  CHECK(machine.word(word_of(21)) == 0x2FC3'0000);
  CHECK(machine.word(word_of(22)) == 0x3FC0'0100);
  CHECK(machine.x(a0) == 1 << 20);
  CHECK(machine.x(a1) == 5 << 20);
  CHECK(machine.x(a2) == 8);
}

TEST_CASE("CLIC: the scratch swaps exchange stacks when the trap changed them") {
  Program program = clic_program();
  enable(program, 20, 0x80, kLevel);
  program.li(sp, 111).li(t0, 222)({csrw(kMscratch, t0), kSetMie, kSelf});
  // From level 0 to 0x80: swapped; from machine mode: not.
  program.at(kHandler)({csrrw(sp, kMscratchcswl, sp), csrr(a0, kMscratch), csrrw(a1, kMscratchcsw, sp), kSelf});
  Machine machine(program, clic_board());
  machine.system.core().set_irq(20, true);
  machine.run(200);
  CHECK(machine.x(sp) == 222);
  CHECK(machine.x(a0) == 111);
  CHECK(machine.x(a1) == 222);
}

TEST_CASE("CLIC: its CSRs don't exist without one, and what is reserved stops the machine") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0), csrr(a0, kMnxti), kSelf});
  program.at(kHandler)({csrr(s0, kMcause), kSelf});
  Machine without(program);
  without.run(100);
  CHECK(without.x(s0) == 2);

  Machine reserved(clic_program()({csrw(kMnxti, zero), kSelf}), clic_board());
  reserved.run(100);
  CHECK(reserved.system.stopped());
}

// ── Hazard3 ───────────────────────────────────────────────────────────

namespace {

constexpr uint32_t kMeiea = 0xBE0, kMeipa = 0xBE1, kMeifa = 0xBE2, kMeipra = 0xBE3, kMeinext = 0xBE4, kMeicontext = 0xBE5;

BoardSpec hazard3_board() {
  BoardSpec spec = board("rv32imac_zba_zbb_zbs_zbkb", {{"xh3irq", int64_t{52}}});
  std::erase_if(spec.peripherals, [](const PeripheralSpec& part) { return part.name == "plic" || part.name == "uart0"; });
  return spec;
}

// Interrupts 17 and 18 enabled, with priorities 2 and 5.
Program hazard3_program() {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(t0, 0b110 << 16 | 1)({csrw(kMeiea, t0)});
  program.li(t0, 0x0520'0000 | 17 / 4)({csrw(kMeipra, t0)}).li(t0, 1 << 11 | 1 << 7)({csrw(kMie, t0)});
  return program;
}

}  // namespace

TEST_CASE("Hazard3: the manual's dispatcher nests by priority and restores the context") {
  Program program = hazard3_program();
  program.li(sp, kData + 0x800).li(s1, kData)({kSetMie, kSelf});
  // As in the manual, saving only what this program needs.
  program.at(kHandler)({addi(sp, sp, -32), sw(ra, sp, 0), sw(a0, sp, 4), csrr(a0, kMepc), sw(a0, sp, 8),
                        csrrsi(a0, kMeicontext, 2), sw(a0, sp, 12), csrr(a0, kMstatus), sw(a0, sp, 16), sw(t2, sp, 20)});
  const uint32_t next = program.here();
  program({csrrsi(a0, kMeinext, 1), b_type(4, a0, zero, 24)});               // bltz: no more
  program({csrr(a1, kMeicontext), kSetMie, i_type(0x67, 0, ra, s5, 0), kClearMie});  // the handler is in s5
  program({beq(zero, zero, static_cast<int32_t>(next - program.here()))});
  program({lw(a0, sp, 8), csrw(kMepc, a0), lw(a0, sp, 12), csrw(kMeicontext, a0), lw(a0, sp, 16), csrw(kMstatus, a0),
           lw(ra, sp, 0), lw(a0, sp, 4), lw(t2, sp, 20), addi(sp, sp, 32), kMret});
  // The handler logs meinext and meicontext, waits, and clears what forced it.
  program.at(kCode + 0xA00)({sw(a0, s1, 0), sw(a1, s1, 4), addi(s1, s1, 8), addi(t2, zero, 40), addi(t2, t2, -1),
                             bne(t2, zero, -4), sw(a0, s1, 0), addi(s1, s1, 8), jalr(zero, ra)});
  Machine machine(program, hazard3_board());
  machine.system.core().write_register(s5, kCode + 0xA00);
  Core& core = machine.system.core();
  machine.run(100);
  CHECK(machine.named("mie") == (1 << 11 | 1 << 7));

  // 17 begins; 18 preempts it; 17 goes on.  Both are held until they were seen.
  core.set_irq(17, true);
  machine.run(130);
  CHECK(machine.word(kData) == 17 << 2);
  CHECK(machine.word(kData + 4) == (0x3'0000 | 17 << 4 | 1));  // from 3 on may preempt
  CHECK(machine.named("mie") == 1 << 11);                      // the timer is held back
  core.set_irq(17, false);
  core.set_irq(18, true);
  machine.run(155);
  CHECK(machine.word(kData + 8) == 18 << 2);
  CHECK(machine.word(kData + 12) == (0x0306'0000 | 18 << 4 | 1));
  core.set_irq(18, false);
  machine.run(1000);
  CHECK(machine.word(kData + 16) != 0xDEAD'DEAD);
  CHECK(machine.x(s1) == kData + 4 * 8);
  CHECK(machine.x(sp) == kData + 0x800);
  CHECK(machine.named("mie") == (1 << 11 | 1 << 7));
  CHECK(machine.named("mip") == 0);
}

TEST_CASE("Hazard3: windows, forced interrupts and priorities") {
  Program program = hazard3_program();
  // Force 17 and 18, look, and serve them.
  program.li(t0, 0b110 << 16 | 1)({csrw(kMeifa, t0)}).li(t1, 1)({csrrs(a0, kMeipa, t1), csrrs(a1, kMeiea, t1), csrr(a2, kMip)});
  program({csrr(a3, kMeinext), csrr(a4, kMeinext), csrr(a5, kMeinext), csrr(a6, kMip), csrr(a7, kMeicontext), kSelf});
  Machine machine(program, hazard3_board());
  machine.run(100);
  CHECK(machine.x(a0) == 0b110 << 16);
  CHECK(machine.x(a1) == 0b110 << 16);
  CHECK(machine.x(a2) == 1 << 11);
  CHECK(machine.x(a3) == 18 << 2);  // reading it takes the force away
  CHECK(machine.x(a4) == 17 << 2);
  CHECK(machine.x(a5) == 1u << 31);
  CHECK(machine.x(a6) == 0);
  CHECK(machine.x(a7) == 1 << 15);
}

TEST_CASE("a line that a part raises while the chip is reset is still up when the core starts") {
  struct Held final : Peripheral {
    using Peripheral::Peripheral;
    uint32_t read(uint32_t, unsigned) override { return 0; }
    void write(uint32_t, uint32_t, unsigned) override {}
    void reset() override { chip_.set_irq(3, true); }
    void state(StateIo&) override {}
  };
  Catalog types = catalog();
  types.peripherals["held"] = [](Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Held>(chip, spec.name); };
  const Program program = Program()({kSelf});
  for (const bool has_plic : {true, false}) {
    CAPTURE(has_plic);
    BoardSpec spec = board();
    if (!has_plic) std::erase_if(spec.peripherals, [](const PeripheralSpec& part) { return part.type == "riscv-plic" || part.type == "ns16550"; });
    spec.peripherals.push_back({.type = "held", .name = "held", .base = 0x7000'0000, .size = 4});
    Recorder out;
    System system(spec, program.image(), out, 0, types);
    for (int resets = 0; resets < 2; ++resets) {
      const auto& registers = system.core().registers();
      const auto mip = std::ranges::find(registers, "mip", &Core::Register::name) - registers.begin();
      const bool up = has_plic ? (system.bus().peek(kPlic + 0x1000, 4).value() >> 3 & 1) != 0
                               : (system.core().read_register(static_cast<size_t>(mip)) >> 19 & 1) != 0;
      CHECK(up);
      CHECK(!system.stopped());
      system.reset();
    }
  }
}

TEST_CASE("Both: the slices a run is cut into, and snapshots, change nothing") {
  Program clic = clic_program();
  enable(clic, 7, 0x80, kLevel);
  enable(clic, 3, 0x40, kVectored);
  const auto add_timer = [](Program& program) {
    program.li(a5, kClint + 0x4000).li(a4, kClint + 0x8000 + 0x3FF8).li(a3, kClint)({sw(zero, a5, 4), sw(zero, a5, 0)});
  };
  add_timer(clic);
  clic({kSetMie, addi(s0, s0, 1), kWfi, beq(zero, zero, -8)});
  // Each timer interrupt sets the next, and every one the software interrupt.
  clic.at(kCode + 0x400)({sw(zero, a3, 0), addi(s3, s3, 1), kMret});
  clic.at(kHandler)({lw(t0, a4, 0), addi(t0, t0, 3), sw(t0, a5, 0), addi(t1, zero, 1), sw(t1, a3, 0), addi(s2, s2, 1), kMret});
  clic.at(kTable + 4 * 3)({kCode + 0x400});

  Program hazard3 = hazard3_program();
  add_timer(hazard3);
  hazard3.li(a1, 0b110 << 16 | 1)({kSetMie, addi(s0, s0, 1), kWfi, beq(zero, zero, -8)});
  hazard3.at(kHandler)({csrr(t0, kMcause), i_type(0x13, 1, t0, t0, 1), addi(t0, t0, -14), beq(t0, zero, 16),
                        csrrsi(t0, kMeinext, 1), addi(s3, s3, 1), kMret, lw(t0, a4, 0), addi(t0, t0, 3), sw(t0, a5, 0),
                        csrw(kMeifa, a1), addi(s2, s2, 1), kMret});

  for (const auto& [program, spec] : {std::pair(clic, clic_board()), std::pair(hazard3, hazard3_board())}) {
    constexpr Time kEnd = 20'000;
    Machine whole(program, spec);
    whole.run(kEnd);
    CHECK(whole.x(s2) > 50);
    CHECK(whole.x(s3) >= whole.x(s2));
    for (const Time slice : {1, 7, 100}) {
      Machine sliced(program, spec);
      for (Time at = slice; at < kEnd; at += slice) sliced.run(at);
      sliced.run(kEnd);
      CHECK(sliced.system.save() == whole.system.save());
    }
    Machine first(program, spec), second(program, spec);
    first.run(7'777);
    second.system.restore(first.system.save());
    second.run(kEnd);
    CHECK(second.system.save() == whole.system.save());
  }
}
