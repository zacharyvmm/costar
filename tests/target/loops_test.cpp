// Loops that wait are skipped, and nobody can tell: the same programs with and
// without it, on both kinds of core.

#include <doctest/doctest.h>

#include <functional>
#include <random>
#include <set>
#include <string>

#include "arm/thumb.hpp"
#include "costar/target/board_file.hpp"
#include "costar/target/loops.hpp"
#include "gauge.hpp"
#include "riscv_program.hpp"
#include "translate.hpp"

using namespace costar;
using namespace costar::target;

namespace {

bool holds(Relation relation, uint32_t a, uint32_t b) {
  if (relation == Relation::Equal) return a == b;
  return relation == Relation::Below ? a < b : static_cast<int32_t>(a) < static_cast<int32_t>(b);
}

}  // namespace

// ── The arithmetic ────────────────────────────────────────────────────

TEST_CASE("loops: turns_alike is right, and for equality exact") {
  std::minstd_rand random(1);
  const auto number = [&]() -> uint32_t {
    static constexpr uint32_t kCorners[] = {0, 1, 0x7FFF'FFFF, 0x8000'0000, 0xFFFF'FFFF};
    const uint32_t near = random() % 5 == 0 ? static_cast<uint32_t>(random()) : kCorners[random() % 5];
    return near + random() % 600 - 300;
  };
  const auto step = [&]() -> uint32_t { return random() % 4 == 0 ? number() : random() % 9 - 4; };
  constexpr uint64_t kLook = 1'000;
  uint64_t many = 0;
  for (int round = 0; round < 30'000; ++round) {
    const auto relation = static_cast<Relation>(random() % 3);
    const uint32_t a = number(), b = number(), a_step = step(), b_step = step();
    const uint64_t turns = turns_alike(relation, a, a_step, b, b_step);
    REQUIRE(turns >= 1);
    many += turns > 10;
    const bool first = holds(relation, a, b);
    uint64_t alike = 0;
    for (uint32_t k = 0; alike < kLook && holds(relation, a + k * a_step, b + k * b_step) == first; ++k) ++alike;
    CAPTURE(round);
    REQUIRE(std::min(turns, kLook) <= alike);
    if (relation == Relation::Equal) REQUIRE(std::min(turns, kLook) == alike);
  }
  CHECK(many > 3'000);
}

// The recorder knows memory by its address, so a loop that changes what it reads
// by another one looks as if it did the same in each turn.
TEST_CASE("loops: a loop that stores to what it loads by another address isn't skipped") {
  struct Host final : LoopHost {
    uint32_t read_place(unsigned) const override { return 0; }
    void write_place(unsigned, uint32_t) override {}
    const uint8_t* readable(uint32_t address, unsigned) const override { return at(address); }
    uint8_t* writable(uint32_t address, unsigned) const override { return at(address); }
    std::optional<SteadyRegister> steady(uint32_t, unsigned) const override { return std::nullopt; }
    uint8_t* at(uint32_t address) const { return bytes.data() + address % size; }
    mutable std::vector<uint8_t> bytes = std::vector<uint8_t>(0x2000);
    uint32_t size = 0x2000;
  };
  LoopRecorder recorder;
  recorder.store(0x1000, 4, recorder.add(recorder.load(0, 4, 0), LoopRecorder::constant(1)));
  const std::optional<Loop> loop = recorder.finish(10);
  REQUIRE(loop);
  Host host;
  CHECK(loop->skip(host, 1'000) == 990);
  host.size = 0x1000;  // now both are the same memory
  CHECK(loop->skip(host, 1'000) == 0);
}

namespace {

// ── Random programs ───────────────────────────────────────────────────

struct Subject {
  BoardSpec board;
  ElfImage image;
  Catalog types;
};

// The subject with and without skipping, compared after each slice.  Returns
// the cycles that were skipped.
uint64_t check_skipping(const Subject& subject, Time slice, Time end) {
  Recorder plain_out, out;
  System plain(subject.board, subject.image, plain_out, 0, subject.types);
  System skipping(subject.board, subject.image, out, 0, subject.types);
  plain.core().skip_loops(false);
  check_same(plain, skipping, slice, end, 50);
  CHECK(plain.core().skipped() == 0);
  CHECK(out.events == plain_out.events);
  CHECK(skipping.core().cycles() == plain.core().cycles());
  const auto* const probe = dynamic_cast<Probe*>(skipping.find("probe"));
  if (probe != nullptr) CHECK(probe->reports == dynamic_cast<Probe*>(plain.find("probe"))->reports);
  return skipping.core().skipped();
}

void add_gauge(Subject& subject, uint32_t base) {
  subject.board.peripherals.push_back({.type = "gauge", .name = "gauge", .base = base, .size = 0x400});
  Gauge::add_to(subject.types);
}

// Functions with a loop each, of a few random instructions and a way to wait.
class ArmLoops {
 public:
  explicit ArmLoops(uint32_t seed, const std::string& core) : random_(seed), machine_(core) {
    for (MemorySpec& memory : machine_.board().memories) memory.size = 64 * 1024;  // snapshots are taken often
    const uint32_t leaf = machine_.at(16 + 9, Code().raw({0x3001, 0xBF00, 0x4770}));  // ADDS r0, #1; NOP; BX lr
    const Code count = Code().set(1, kRam + 0x80).load(0, 1).raw({0x3001}).store(0, 1);
    machine_.at(15, Code(count).give_back());
    machine_.at(16 + Gauge::kLine, Code(count).then(Machine::report_number()));

    Code start;
    start.poke(0xE000'EDFC, 1u << 24).poke(0xE000'1000, 1);  // the cycle counter
    start.poke(0xE000'E014, 700 + below(20'000)).poke(0xE000'E010, below(3) == 0 ? 5 : 7);  // SysTick
    start.poke(0xE000'E100, 1u << Gauge::kLine);
    start.set(4, kGauge).set(5, kRam).set(7, Probe::kBase).set(8, 0xE000'1004).set(9, 0xE000'E018).set(10, leaf | 1);
    std::vector<uint32_t> functions;
    for (unsigned number = 100; number < 106; ++number) functions.push_back(machine_.at(number, loop()));
    for (const uint32_t function : functions) start.set(3, function | 1).raw({0x4798});  // BLX r3
    machine_.at(1, start.back(static_cast<unsigned>(functions.size()) * 5));
  }

  Subject subject() {
    Subject subject{machine_.board(), machine_.image(), machine_.types()};
    add_gauge(subject, kGauge);
    return subject;
  }

 private:
  static constexpr uint32_t kGauge = 0x4001'0000, kRam = Machine::kRam + 0x1000;
  uint32_t below(uint32_t end) { return random_() % end; }
  static uint16_t half(uint32_t value) { return static_cast<uint16_t>(value); }

  uint16_t simple() {
    const uint32_t rd = below(4), rn = below(4), rm = below(4);
    switch (below(7)) {
      case 0: return half(0x1800 | below(2) << 9 | rm << 6 | rn << 3 | rd);        // ADDS, SUBS
      case 1: return half(0x1C00 | below(2) << 9 | below(8) << 6 | rn << 3 | rd);  // with a constant
      case 2: return half(0x3000 | below(2) << 11 | rd << 8 | below(256));
      case 3: return half(0x2800 | rd << 8 | below(256));                          // CMP
      case 4: return half(below(3) << 11 | below(32) << 6 | rm << 3 | rd);         // LSLS, LSRS, ASRS
      case 5: return half(0x4000 | below(16) << 6 | rm << 3 | rd);                 // register with register
      default: return half(0x2000 | rd << 8 | below(256));                         // MOVS
    }
  }
  Code some() {
    const uint32_t rd = below(4), offset = below(4);
    switch (below(16)) {
      case 0: case 1: case 2: case 3: return Code().raw({simple()});
      case 4: return Code().load(rd, 4, Gauge::kLevel);
      case 5: return Code().load(rd, 4, Gauge::kCount);
      case 6: return Code().load(rd, 4, below(3) == 0 ? Gauge::kReads : Gauge::kRang);
      case 7: return Code().load(rd, 5, 4 * offset).raw({half(0x3001 | rd << 8)}).store(rd, 5, 4 * offset);
      case 8: return Code().store(rd, 5, 4 * offset);
      case 9: return Code().raw({half(0x7000 | offset << 6 | 5 << 3 | rd), half(0x7800 | offset << 6 | 5 << 3 | rd)});
      case 10: return Code().raw({half(0xD000 | below(14) << 8), simple()});             // over one, if ...
      case 11: return Code().raw({half(0xBF08 | below(14) << 4), simple()});             // IT
      case 12: return Code().raw({half(0xF8D0 | (8 + below(2))), half(rd << 12)});       // CYCCNT, SysTick
      case 13: return Code().raw({0x47D0});                                              // BLX r10
      case 14: return Code().raw({half(0xB662 | below(2) << 4)});                        // CPSIE, CPSID
      default: return Code().raw({0xB40F, simple(), 0xBC0F});                            // PUSH, POP {r0-r3}
    }
  }

  Code loop() {
    Code code;
    code.raw({0xB570}).set(6, 1 + below(4'000)).enable_interrupts();
    code.load(0, 4, Gauge::kCount).store(0, 5, 60);
    code.raw({half(0x2000 | below(256))}).store(0, 4, Gauge::kRang).raw({half(0x0180 | below(3) << 6)}).store(0, 4, Gauge::kAlarm);
    const size_t top = code.halfwords.size();
    for (uint32_t n = below(5); n > 0; --n) code.then(some());
    const auto back = [&](uint32_t condition) {
      const auto up = static_cast<uint32_t>(code.halfwords.size() - top) + 2;
      code.raw({half(0xD000 | condition << 8 | ((0u - up) & 0xFF))});
    };
    constexpr uint32_t kEq = 0, kNe = 1, kLo = 3;
    const uint32_t kind = below(5);
    code.raw({half(0x3E00 | (1 + below(3) / 2))});  // SUBS r6: it ends, whatever it waits for
    if (kind == 0) {
      back(below(2) == 0 ? 5 : 8);  // while it is positive, or carries and isn't 0
    } else {
      // BLS out: over the test and the branch
      const Code test = kind == 1   ? Code().load(0, 4, Gauge::kLevel).raw({half(0x2800 | below(2))})
                        : kind == 2 ? Code().load(0, 4, Gauge::kRang).raw({0x2800})
                        : kind == 3 ? Code().load(1, 4, below(4) == 0 ? Gauge::kUnknown : Gauge::kCount).load(0, 5, 60)
                                          .raw({0x1A09, half(0x2900 | below(200))})  // SUBS r1, r1, r0; CMP
                                    : Code().load(0, 4, Gauge::kLevel).raw({0x07C0});  // LSLS #31
      const auto length = static_cast<uint32_t>(test.halfwords.size());
      code.raw({half(0xD900 | length)}).then(test);
      back(kind == 1 ? below(2) : kind == 2 ? kEq : kind == 3 ? kLo : below(2) == 0 ? kNe : kEq);
    }
    for (unsigned rt = 0; rt < 4; ++rt) code.store(rt, 7);
    return code.store(6, 7).raw({0xBD70});
  }

  std::minstd_rand random_;
  Machine machine_;
};

class RiscvLoops {
 public:
  explicit RiscvLoops(uint32_t seed) : random_(seed) {
    using namespace riscv::test;
    program_.li(sp, kData + 0x2000).li(s0, kGauge).li(s1, kData).li(s3, kClint + 0xBFF8).li(s5, kProbe);
    program_.li(t0, kHandler)({csrw(kMtvec, t0)}).li(t0, 0x80)({csrw(kMie, t0)}).li(t0, 700 + below(20'000));
    program_({sw(t0, s1, 0x84)});
    const uint32_t kLeaf = kHandler + 0x100;
    program_.li(s4, kLeaf).li(t2, kClint + 0x4000)({sw(t0, t2, 0), sw(zero, t2, 4)});
    const uint32_t again = program_.here();
    for (int n = 0; n < 6; ++n) loop();
    program_({jump(static_cast<int32_t>(again - program_.here()))});
    REQUIRE(program_.here() <= kHandler);
    // The timer comes again after as long as before.
    program_.at(kHandler)({addi(sp, sp, -16), sw(t0, sp, 0), sw(t1, sp, 4), sw(t2, sp, 8)});
    program_({lw(t0, s1, 0x80), addi(t0, t0, 1), sw(t0, s1, 0x80)});
    program_.li(t2, kClint + 0x4000)({lw(t0, t2, 0), lw(t1, s1, 0x84), add(t0, t0, t1), sw(t0, t2, 0)});
    program_({lw(t0, sp, 0), lw(t1, sp, 4), lw(t2, sp, 8), addi(sp, sp, 16), kMret});
    program_.at(kLeaf)({addi(a0, a0, 1), kNop, jalr(zero, ra)});
  }

  Subject subject() const {
    Subject subject{riscv::test::board(), program_.image(), catalog()};
    subject.board.peripherals.push_back({.type = "probe", .name = "probe", .base = kProbe, .size = 0x400});
    subject.types.peripherals["probe"] = [](Chip& chip, const PeripheralSpec& spec) {
      return std::make_unique<Probe>(chip, spec.name);
    };
    add_gauge(subject, kGauge);
    return subject;
  }

 private:
  static constexpr uint32_t kGauge = 0x4001'0000, kProbe = 0x4000'0000;
  uint32_t below(uint32_t end) { return random_() % end; }
  riscv::test::Reg low() {
    using namespace riscv::test;
    static constexpr Reg kSome[] = {t0, t1, t2, a0};
    return kSome[below(4)];
  }
  static uint32_t jump(int32_t offset) {
    const auto imm = static_cast<uint32_t>(offset);
    return (imm >> 20 & 1) << 31 | (imm >> 1 & 0x3FF) << 21 | (imm >> 11 & 1) << 20 | (imm & 0xFF000) | 0x6F;
  }

  uint32_t simple() {
    using namespace riscv::test;
    const Reg rd = low(), a = low(), b = low();
    switch (below(5)) {
      case 0: return addi(rd, a, static_cast<int32_t>(below(64)) - 32);
      case 1: return r_type(0x33, 0, below(2) << 5, rd, a, b);  // add, sub
      case 2: return r_type(0x33, below(8), 0, rd, a, b);
      case 3: return r_type(0x33, below(8), 1, rd, a, b);       // mul, div
      default: return i_type(0x13, below(2) == 0 ? 7 : 2, rd, a, static_cast<int32_t>(below(64)));  // andi, slti
    }
  }
  void some() {
    using namespace riscv::test;
    const Reg rd = low();
    const auto offset = static_cast<int32_t>(4 * below(4));
    switch (below(16)) {
      case 0: case 1: case 2: case 3: program_({simple()}); break;
      case 4: program_({lw(rd, s0, Gauge::kLevel)}); break;
      case 5: program_({lw(rd, s0, Gauge::kCount)}); break;
      case 6: program_({lw(rd, s0, below(3) == 0 ? Gauge::kReads : Gauge::kRang)}); break;
      case 7: program_({lw(rd, s1, offset), addi(rd, rd, 1), sw(rd, s1, offset)}); break;
      case 8: program_({sw(rd, s1, offset)}); break;
      case 9: program_({sb(rd, s1, offset + 1), lbu(rd, s1, offset + 1)}); break;
      case 10: {
        static constexpr uint32_t kBranches[] = {0, 1, 4, 5, 6, 7};
        program_({b_type(kBranches[below(6)], low(), low(), 8), simple()});
        break;
      }
      case 11: program_({lw(rd, s3, 0)}); break;  // mtime
      case 12: {
        static constexpr uint32_t kCounters[] = {kMcycle, kMcycle, kTime, kMinstret};
        program_({csrr(rd, kCounters[below(4)])});
        break;
      }
      case 13: program_({jalr(ra, s4)}); break;
      case 14: program_({i_type(0x73, 6 + below(2), 0, 8, kMstatus)}); break;  // MIE
      default: program_({addi(sp, sp, -16), sw(rd, sp, 4), simple(), lw(rd, sp, 4), addi(sp, sp, 16)});
    }
  }

  void loop() {
    using namespace riscv::test;
    program_.li(s2, 1 + below(4'000))({i_type(0x73, 6, 0, 8, kMstatus)});
    program_({lw(a1, s0, Gauge::kCount), sw(zero, s0, Gauge::kRang)}).li(t0, below(20'000))({sw(t0, s0, Gauge::kAlarm)});
    const uint32_t top = program_.here();
    for (uint32_t n = below(5); n > 0; --n) some();
    const auto back = [&](uint32_t kind, Reg a, Reg b) {
      program_({b_type(kind, a, b, static_cast<int32_t>(top - program_.here()))});
    };
    program_({addi(s2, s2, -1)});
    constexpr uint32_t kBeq = 0, kBne = 1, kBlt = 4, kBltu = 6;
    switch (below(5)) {
      case 0: back(kBlt, zero, s2); break;
      case 1:
        program_({beq(s2, zero, 12), lw(a2, s0, Gauge::kLevel)});
        back(below(2) == 0 ? kBeq : kBne, a2, zero);
        break;
      case 2:
        program_({beq(s2, zero, 12), lw(a2, s0, Gauge::kRang)});
        back(kBeq, a2, zero);
        break;
      case 3:
        program_({beq(s2, zero, 20), lw(a2, s0, Gauge::kCount), r_type(0x33, 0, 0x20, a2, a2, a1),
                  addi(a3, zero, static_cast<int32_t>(below(200)))});
        back(kBltu, a2, a3);
        break;
      default: back(kBne, s2, zero); break;
    }
    for (const Reg reg : {t0, t1, t2, a0, a2, s2}) program_({sw(reg, s5, 0)});
  }

  std::minstd_rand random_;
  riscv::test::Program program_;
};

constexpr Time kSlices[] = {311, 5'021, 100'003, 3'000'000};

Time time_for(Time slice) { return slice < 1'000 ? 150'000 : slice < 10'000 ? 600'000 : 3'000'000; }

void check_random(const std::function<Subject(uint32_t)>& subject_of, uint32_t first, uint32_t end) {
  uint64_t skipped = 0;
  Time ran = 0;
  for (uint32_t seed = first; seed < end; ++seed) {
    CAPTURE(seed);
    const Subject subject = subject_of(seed);
    for (const Time slice : kSlices) {
      CAPTURE(slice);
      const uint64_t cycles = check_skipping(subject, slice, time_for(slice));
      if (slice != kSlices[3]) continue;
      skipped += cycles;
      ran += time_for(slice);
    }
  }
  MESSAGE("skipped ", skipped, " of ", ran, " cycles");
  CHECK(skipped > static_cast<uint64_t>(ran) / 5);  // or this tests little
}

}  // namespace

TEST_CASE("loops: skipping them in random Arm programs changes nothing") {
  SUBCASE("Armv7-M") {
    check_random([](uint32_t seed) { return ArmLoops(seed, "m3").subject(); }, 1, 25);
  }
  SUBCASE("Armv7E-M") {
    check_random([](uint32_t seed) { return ArmLoops(seed, "m4").subject(); }, 25, 50);
  }
}

TEST_CASE("loops: what an interrupt changes for a loop is noticed in the next turn") {
  constexpr uint32_t kGauge = 0x4001'0000, kRam = Machine::kRam + 0x1000, kCycles = 0xE000'1004;
  constexpr uint32_t kMpuControl = 0xE000'ED94, kMpuRegion = 0xE000'EDA0;
  Machine m("m4");
  // SysTick's handler is `tick`.  The loop begins with r4: the gauge, r5: kRam, r6: a limit, r7: the probe.
  const auto check = [&](Code before, const Code& loop, const Code& tick) {
    for (MemorySpec& memory : m.board().memories) memory.size = 64 * 1024;
    before.poke(0xE000'EDFC, 1u << 24).poke(0xE000'1000, 1);  // the cycle counter
    before.poke(0xE000'E014, 997).poke(0xE000'E010, 7);
    before.set(0, 0).set(3, 0).set(4, kGauge).set(5, kRam).set(6, 200'000).set(7, Probe::kReport);
    m.at(1, before.then(loop).store(3, 7).stay());
    m.at(15, tick);
    Subject subject{m.board(), m.image(), m.types()};
    add_gauge(subject, kGauge);
    for (const Time slice : {Time{5'021}, Time{400'000}}) {
      CAPTURE(slice);
      CHECK(check_skipping(subject, slice, 400'000) > 100'000);
    }
  };
  const Code report_time = Code().set(1, kCycles).load(0, 1).set(1, Probe::kReport).store(0, 1);

  SUBCASE("it comes when the loop unmasks interrupts") {
    const Code loop = Code().disable_interrupts().load(2, 4, Gauge::kRang).nops(5).enable_interrupts().raw({0x3E01, 0xD1F5});
    check({}, loop, Code(report_time).give_back());
  }
  SUBCASE("it changes the loop") {
    // In memory: LDR r2, [r4, #kRang]; ADDS r3, #1; NOP; SUBS r6, #1; BNE; BX LR.  The handler makes that ADDS r3, #2 or #1.
    const Code before = Code().poke(kRam, 0x3301'6922).poke(kRam + 4, 0x3E01'BF00).poke(kRam + 8, 0x4770'D1FA);
    const Code tick = Code().set(1, kRam).load(0, 1).set(2, 0x0003'0000).raw({0x4050}).store(0, 1).give_back();
    check(before, Code().set(1, kRam | 1).raw({0x4788}), tick);
  }
  SUBCASE("it forbids what the loop reads") {
    // A region that nobody may access, over the gauge; MemManage reports the time and lifts it.
    const Code before = Code().poke(0xE000'ED24, 1 << 16).poke(0xE000'ED9C, kGauge).poke(kMpuControl, 5);
    m.at(4, Code(report_time).poke(kMpuRegion, 0).give_back());
    check(before, Code().load(2, 4, Gauge::kRang).raw({0x3E01, 0xD1FC}), Code().poke(kMpuRegion, 9 << 1 | 1).give_back());
  }
}

TEST_CASE("loops: skipping them in random RISC-V programs changes nothing") {
  check_random([](uint32_t seed) { return RiscvLoops(seed).subject(); }, 1, 50);
}

TEST_CASE("loops: breakpoints, watchpoints, observers and snapshots see every turn") {
  struct Counter final : InstructionObserver {
    void executed(uint32_t pc, uint32_t next) override { sum = sum * 31 + (pc ^ next), ++count; }
    uint64_t sum = 0, count = 0;
  };
  const auto check = [](const Subject& subject, uint32_t counted) {
    Recorder plain_out, out;
    System plain(subject.board, subject.image, plain_out, 0, subject.types);
    System skipping(subject.board, subject.image, out, 0, subject.types);
    plain.core().skip_loops(false);
    const std::vector<System*> both = {&plain, &skipping};
    const auto run_both = [&](Time duration, int most_stops) {
      const Time end = plain.now() + duration;
      for (int stops = 0; plain.now() < end && stops < most_stops; ++stops) {
        const System::Stop stop = plain.run(end);
        REQUIRE(skipping.run(end) == stop);
        REQUIRE(skipping.core().at_breakpoint() == plain.core().at_breakpoint());
        REQUIRE(skipping.core().watch_hit() == plain.core().watch_hit());
        REQUIRE(skipping.core().cycles() == plain.core().cycles());
        REQUIRE(skipping.core().pc() == plain.core().pc());
      }
      REQUIRE(state_of(skipping) == state_of(plain));
      return most_stops;
    };
    for (int round = 0; round < 12; ++round) {
      CAPTURE(round);
      run_both(40'000, 1'000);
      const uint32_t here = plain.core().pc();
      for (System* system : both) system->core().set_breakpoint(here, true);
      run_both(40'000, 100);
      for (System* system : both) system->core().set_breakpoint(here, false);
      run_both(20'000, 1'000);

      for (System* system : both) REQUIRE(system->core().set_watchpoint(counted, 4, Core::Watch::Write, true));
      run_both(40'000, 100);
      for (System* system : both) REQUIRE(system->core().set_watchpoint(counted, 4, Core::Watch::Write, false));
      run_both(20'000, 1'000);

      Counter seen, plain_seen;
      REQUIRE(plain.core().observe(&plain_seen));
      REQUIRE(skipping.core().observe(&seen));
      run_both(20'000, 1'000);
      for (System* system : both) system->core().observe(nullptr);
      REQUIRE(seen.count == plain_seen.count);
      REQUIRE(seen.sum == plain_seen.sum);

      // Back to before, in a system that has met other loops since.
      const std::vector<uint8_t> before = plain.save();
      run_both(60'000, 1'000);
      const uint64_t after = state_of(plain);
      skipping.restore(before);
      skipping.run(plain.now());
      REQUIRE(state_of(skipping) == after);
    }
    CHECK(skipping.core().skipped() > 0);
  };
  for (uint32_t seed = 1; seed <= 6; ++seed) {
    CAPTURE(seed);
    check(ArmLoops(seed, "m4").subject(), Machine::kRam + 0x1004);
    check(RiscvLoops(seed).subject(), riscv::test::kData + 4);
  }
}

// ── The models' word ──────────────────────────────────────────────────

namespace {

// Lets time pass and does nothing.
class IdleCore final : public Core {
 public:
  void reset(uint32_t) override {}
  void run(uint64_t budget) override { cycles_ += budget; }
  void request_stop() override {}
  uint64_t cycles() const override { return cycles_; }
  uint64_t idle_cycles() const override { return UINT64_MAX; }
  void skip(uint64_t count) override { cycles_ += count; }
  void set_irq(unsigned, bool) override {}
  const std::vector<Register>& registers() const override {
    static const std::vector<Register> none;
    return none;
  }
  uint64_t read_register(size_t) const override { return 0; }
  void write_register(size_t, uint64_t) override {}
  uint32_t pc() const override { return 0; }
  void set_breakpoint(uint32_t, bool) override {}
  bool at_breakpoint() const override { return false; }
  void state(StateIo& io) override { io(cycles_); }

 private:
  uint64_t cycles_ = 0;
};

std::vector<uint8_t> state_of(Peripheral& peripheral) {
  StateIo io;
  peripheral.state(io);
  return io.take();
}

// Writes anything anywhere in a board's peripherals, and holds them to what
// they say of their registers.
class Doubter {
 public:
  Doubter(const std::string& name, uint32_t seed) : board_(load_board(COSTAR_BOARDS_DIR "/" + name + ".toml")), random_(seed) {
    types_.cores[board_.core.type] = [](Chip&, Bus&, const CoreSpec&) { return std::make_unique<IdleCore>(); };
    start();
  }

  void run(int rounds) {
    for (int round = 0; round < rounds; ++round) {
      if (system_->stopped()) start();  // it was asked for what it can't do
      const PeripheralSpec& spec = board_.peripherals[below(static_cast<uint32_t>(board_.peripherals.size()))];
      CAPTURE(spec.name);
      Peripheral& peripheral = *system_->find(spec.name);
      for (uint32_t n = below(6); n > 0 && !system_->stopped(); --n) {
        peripheral.write(offset_in(spec), value(), 4);
      }
      for (const DeviceSpec& device : peripheral.devices()) {
        if (device.kind == DeviceKind::Channel && below(4) == 0) system_->receive(device.name, {uint8_t(random_()), 'x', 7});
      }
      pass(below(3) == 0 ? below(5'000'000) : below(3'000));
      doubt(spec, peripheral);
    }
  }
  std::set<std::string> steady_parts;

 private:
  void start() {
    system_.emplace(board_, ElfImage{}, out_, 0, types_);
    Peripheral* const rcc = system_->find("rcc");
    for (uint32_t enable = 0x30; rcc != nullptr && enable <= 0x44; enable += 4) rcc->write(enable, 0x7FFF'FFFF, 4);
  }
  uint32_t below(uint32_t end) { return end == 0 ? 0 : static_cast<uint32_t>(random_()) % end; }
  uint32_t value() {
    const auto any = static_cast<uint32_t>(random_());
    const uint32_t kind = below(4);
    return kind == 0 ? any : kind == 1 ? 1u << any % 32 : kind == 2 ? any % 256 : any & static_cast<uint32_t>(random_());
  }
  uint32_t offset_in(const PeripheralSpec& spec) {
    const uint32_t size = std::min<uint32_t>(spec.size, 0x1000);
    return 4 * below((below(2) == 0 ? std::min<uint32_t>(size, 0x60) : size) / 4);
  }
  void pass(Time duration) {
    const Time end = system_->now() + duration;
    while (!system_->stopped() && system_->now() < end) system_->run(end);
  }

  void doubt(const PeripheralSpec& spec, Peripheral& peripheral) {
    for (int look = 0; look < 12 && !system_->stopped(); ++look) {
      const uint32_t offset = offset_in(spec);
      CAPTURE(offset);
      const std::optional<Steady> said = peripheral.steady(offset, 4);
      if (!said) continue;
      steady_parts.insert(spec.type);
      REQUIRE(peripheral.read(offset, 4) == said->value);
      const std::vector<uint8_t> once = state_of(peripheral);
      REQUIRE(peripheral.read(offset, 4) == said->value);
      REQUIRE(state_of(peripheral) == once);
      REQUIRE(!system_->stopped());
      // Later, if no deadline of anybody comes first.
      const Time now = system_->now(), next = std::min(said->until, system_->next_event());
      if (next <= now + 1) continue;
      const Time later = std::min<Time>(next - 1, now + 1 + (below(2) == 0 ? below(100) : below(1'000'000'000)));
      pass(later - now);
      CAPTURE(now);
      CAPTURE(later);
      if (system_->now() >= next) continue;  // cycles are longer than that
      REQUIRE(peripheral.read(offset, 4) == said->value);
    }
  }

  const BoardSpec board_;
  Catalog types_ = catalog();
  std::minstd_rand random_;
  Recorder out_;
  std::optional<System> system_;
};

}  // namespace

TEST_CASE("loops: registers stay for as long as their models say") {
  std::set<std::string> parts;
  for (const char* board : {"hifive1", "nrf52840dk", "nrf52dk", "nucleo_f401re", "nucleo_f429zi", "nucleo_f446re",
                            "qemu_virt_riscv32", "stm32f4_disco"}) {
    CAPTURE(board);
    Doubter doubter(board, 7);
    doubter.run(6'000);
    parts.merge(doubter.steady_parts);
  }
  std::string all;
  for (const std::string& part : parts) all += part + " ";
  MESSAGE("with steady registers: ", all);
  CHECK(parts.size() >= 25);
}

TEST_CASE("loops: skipping them is the same for translated code") {
  if (!can_translate()) return;
  uint64_t skipped = 0;
  for (uint32_t seed = 1; seed <= 4; ++seed) {
    CAPTURE(seed);
    Subject subject = ArmLoops(seed, "m4").subject();
    // Each of its pieces of code begins a function.
    Functions functions;
    for (const auto& segment : subject.image.segments) {
      if (segment.executable) functions.push_back(segment.address);
    }
    subject.image = with_functions(std::move(subject.image), functions);
    for (const Time slice : kSlices) {
      CAPTURE(slice);
      Recorder plain_out;
      System plain(subject.board, subject.image, plain_out, 0, subject.types);
      plain.core().skip_loops(false);
      TranslatedSystem<Recorder> translated(subject.image, subject.board, subject.types);
      check_same(plain, translated.system, slice, time_for(slice), 50);
      CHECK(translated.out.events == plain_out.events);
      skipped += translated.system.core().skipped();
    }
  }
  CHECK(skipped > 1'000'000);
}
