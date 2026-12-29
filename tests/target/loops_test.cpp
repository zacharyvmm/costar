// Loops that wait are skipped, and nobody can tell: the same programs with and
// without it, on both kinds of core.

#include <doctest/doctest.h>

#include <algorithm>
#include <functional>
#include <initializer_list>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "arm/thumb.hpp"
#include "costar/target/board_file.hpp"
#include "costar/target/loops.hpp"
#include "costar_i2c.h"
#include "costar_spi.h"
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

namespace {

// Nothing but memory, which comes again after `size` bytes.
struct MemoryHost final : LoopHost {
  uint32_t read_place(unsigned) const override { return 0; }
  void write_place(unsigned, uint32_t) override {}
  const uint8_t* readable(uint32_t address, unsigned) const override { return at(address); }
  uint8_t* writable(uint32_t address, unsigned) const override { return at(address); }
  std::optional<SteadyRegister> steady(uint32_t, unsigned) const override { return std::nullopt; }
  uint8_t* at(uint32_t address) const { return bytes.data() + address % size; }
  mutable std::vector<uint8_t> bytes = std::vector<uint8_t>(0x2000);
  uint32_t size = 0x2000;
};

}  // namespace

// The recorder knows memory by its address, so a loop that changes what it reads
// by another one looks as if it did the same in each turn.
TEST_CASE("loops: a loop that stores to what it loads by another address isn't skipped") {
  LoopRecorder recorder;
  recorder.store(0x1000, 4, recorder.add(recorder.load(0, 4, 0), LoopRecorder::constant(1)));
  const std::optional<Loop> loop = recorder.finish(10);
  REQUIRE(loop);
  MemoryHost host;
  CHECK(loop->skip(host, 1'000) == 990);
  host.size = 0x1000;  // now both are the same memory
  CHECK(loop->skip(host, 1'000) == 0);
}

// Others may come in the middle of a turn, if a deadline does.
TEST_CASE("loops: one that never has room for more than a few turns is looked at less often, until it has") {
  target::MetLoops loops;
  constexpr uint32_t kAt = 0x100;
  uint64_t now = 0;
  const auto visit = [&] { return loops.visit(kAt, now += 6); };
  target::MetLoop* met = nullptr;
  while (met == nullptr) met = visit();
  target::KnownLoop known;
  known.loop.period = 6;
  met->learn(known, 0);

  // A deadline now and then that is close says nothing.
  for (unsigned n = 0; n < 1000; ++n) {
    REQUIRE(visit() != nullptr);
    met->tried(n % 8 == 0, n % 8 == 0 ? 100 : 1);
  }
  for (const unsigned room : {1u, 3u}) {
    unsigned looks = 0;
    for (unsigned n = 0; n < 10'000; ++n) {
      if (visit() == nullptr) continue;
      met->tried(room > 1, room);
      ++looks;
    }
    CHECK(looks < 250);

    unsigned turns = 0;
    while (visit() == nullptr) ++turns;
    CHECK(turns <= 64);
    met->tried(true, 100);
    CHECK(visit() != nullptr);
  }
}

TEST_CASE("loops: a recorder notices that others changed what the turn has loaded or stored") {
  MemoryHost host;
  LoopRecorder recorder;
  *host.at(0x10) = 5;
  *host.at(0x21) = 7;
  recorder.load(0x10, 4, 5);
  recorder.store(0x20, 2, LoopRecorder::constant(0x700));
  CHECK(recorder.holds(host));
  *host.at(0x30) = 1;
  CHECK(recorder.holds(host));
  *host.at(0x11) = 1;
  CHECK_FALSE(recorder.holds(host));
  *host.at(0x11) = 0;
  CHECK(recorder.holds(host));
  *host.at(0x20) = 1;
  CHECK_FALSE(recorder.holds(host));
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
  explicit ArmLoops(uint32_t seed, const std::string& core)
      : random_(seed), machine_(core), only_narrow_(core == "m0"), has_bitband_(core == "m3" || core == "m4"),
        ram_(machine_.board().memories.at(1).base + 0x1000) {
    for (MemorySpec& memory : machine_.board().memories) memory.size = 64 * 1024;  // snapshots are taken often
    for (AliasSpec& alias : machine_.board().aliases) alias.size = 64 * 1024;
    const uint32_t leaf = at(16 + 9, Code().raw({0x3001, 0xBF00, 0x4770}));  // ADDS r0, #1; NOP; BX lr
    const Code count = Code().set(1, ram_ + 0x80).load(0, 1).raw({0x3001}).store(0, 1);
    at(15, Code(count).give_back());
    at(16 + Gauge::kLine, Code(count).then(Machine::report_number()));

    Code start;
    if (core == "m7") start.poke(0xE000'1FB0, 0xC5AC'CE55);  // unlocks the next
    if (!only_narrow_) start.poke(0xE000'EDFC, 1u << 24).poke(0xE000'1000, 1);  // the cycle counter
    start.poke(0xE000'E014, 700 + below(20'000)).poke(0xE000'E010, below(3) == 0 ? 5 : 7);  // SysTick
    start.poke(0xE000'E100, 1u << Gauge::kLine);
    start.set(4, kGauge).set(5, ram_).set(7, Probe::kBase).set(8, 0xE000'1004).set(9, 0xE000'E018).set(10, leaf | 1);
    std::vector<uint32_t> functions;
    for (unsigned number = 100; number < 106; ++number) functions.push_back(at(number, loop()));
    for (const uint32_t function : functions) start.set(3, function | 1).raw({0x4798});  // BLX r3
    at(1, start.back(static_cast<unsigned>(functions.size()) * 5));
  }

  Subject subject() {
    Subject subject{machine_.board(), machine_.image(), machine_.types()};
    add_gauge(subject, kGauge);
    return subject;
  }

 private:
  static constexpr uint32_t kGauge = 0x4001'0000;
  uint32_t below(uint32_t end) { return random_() % end; }
  static uint16_t half(uint32_t value) { return static_cast<uint16_t>(value); }

  uint32_t at(unsigned number, const Code& code) { return machine_.at(number, only_narrow_ ? narrow(code) : code); }
  // Code::set() as an Armv6-M core can do it, in as many halfwords: from a constant behind the code.
  static Code narrow(Code code) {
    std::vector<uint16_t>& halfwords = code.halfwords;
    if (halfwords.size() % 2 != 0) halfwords.push_back(0xBF00);
    for (size_t n = 0, end = halfwords.size(); n + 3 < end; ++n) {
      if ((halfwords[n] & 0xFBF0) != 0xF240 || (halfwords[n + 2] & 0xFBF0) != 0xF2C0) continue;
      const auto constant = [&](size_t at) {
        const uint32_t high = halfwords[at], low = halfwords[at + 1];
        return half((high & 15) << 12 | (high >> 10 & 1) << 11 | (low >> 12 & 7) << 8 | (low & 0xFF));
      };
      const uint16_t low = constant(n), high = constant(n + 2);
      const uint32_t rd = halfwords[n + 1] >> 8 & 15, words = static_cast<uint32_t>(halfwords.size() / 2 - (n + 2) / 2);
      REQUIRE(words < 256);
      halfwords[n] = half(0x4800 | (rd < 8 ? rd : 0) << 8 | words);         // LDR, for r8 and above by way of r0
      halfwords[n + 1] = rd < 8 ? half(0xBF00) : half(0x4680 | (rd & 7));  // MOV
      halfwords[n + 2] = halfwords[n + 3] = 0xBF00;
      halfwords.insert(halfwords.end(), {low, high});
    }
    return code;
  }

  // 32-bit data processing on r0-r3, nearly always setting flags
  Code wide() {
    const uint32_t rd = below(4), rn = below(4), rm = below(4), ra = below(4), s = below(4) != 0 ? 0x10 : 0;
    static constexpr uint32_t kOps[] = {0, 1, 2, 3, 4, 8, 10, 11, 13, 14};
    const uint32_t op = kOps[below(10)], shift = below(3) == 0 ? 0 : below(0x80) & 0x77;
    switch (below(9)) {
      case 0: case 1: return Code().raw({half(0xEA00 | op << 5 | s | rn), half((shift & 0x70) << 8 | rd << 8 | (shift & 3) << 6 | below(4) << 4 | rm)});
      case 2: {  // a constant, sometimes with a carry out
        const uint32_t a = below(16), b = below(256);
        const uint32_t v = b == 0 ? 1 : b;
        return Code().raw({half(0xF000 | (a >> 3) << 10 | op << 5 | s | rn), half((a & 7) << 12 | rd << 8 | v)});
      }
      case 3: {  // CMP, CMN, TST, TEQ
        static constexpr uint32_t kTests[] = {13, 8, 0, 4};
        return Code().raw({half(0xEA10 | kTests[below(4)] << 5 | rn), half(0x0F00 | below(4) << 6 | below(4) << 4 | rm)});
      }
      case 4: return Code().raw({half(0xFB00 | rn), half(ra << 12 | rd << 8 | below(2) << 4 | rm)});          // MLA, MLS
      case 5: return Code().raw({half(0xFB90 | below(2) << 5 | rn), half(0xF0F0 | rd << 8 | rm)});            // SDIV, UDIV
      case 6: return Code().raw({half(0xFB80 | below(2) << 5 | rn), half(rd << 12 | (rd ^ 1) << 8 | rm)});    // SMULL, UMULL
      case 7: return Code().raw({half(0xFA00 | below(4) << 5 | s | rn), half(0xF000 | rd << 8 | rm)});        // shifts by a register
      default: return Code().raw({half(0xFA0F | below(2) << 4 | below(2) << 6), half(0xF080 | rd << 8 | rm)});// extensions
    }
  }
  // Only N and Z, or N, Z and C: V stays from before.
  uint16_t sign() {
    const uint32_t rd = below(4), rm = below(4);
    switch (below(6)) {
      case 0: return half(0x0000 | rm << 3 | rd);                 // MOVS
      case 1: return half(0x4200 | rm << 3 | rd);                 // TST
      case 2: return half(0x4000 | below(2) << 6 | rm << 3 | rd); // ANDS, EORS
      case 3: return half(0x4300 | rm << 3 | rd);                 // ORRS
      case 4: return half(0x43C0 | rm << 3 | rd);                 // MVNS
      default: return half(0x2000 | rd << 8 | below(256));
    }
  }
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
    const uint32_t rd = below(4), offset = below(4), kind = below(26);
    if (only_narrow_ && (kind == 11 || kind == 12 || kind >= 16)) {
      if (kind == 20) return Code().raw({sign()});
      if (kind % 2 == 0) return Code().raw({half(0x4648 | rd), half(0x6800 | rd << 3 | rd)});  // SysTick
      return Code().raw({simple()});
    }
    switch (kind) {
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
      case 15: return Code().raw({0xB40F, simple(), 0xBC0F});                            // PUSH, POP {r0-r3}
      case 16: case 17: case 18: case 19: return wide();
      case 20: return Code().raw({sign()});
      case 21: {  // the bit-band alias of a word, if there is one, beside the word
        return Code().raw({half(0xF8D0 | 11), half(rd << 12 | 4 * below(40))}).store(rd, 5, 4 * offset);
      }
      case 22: return Code().raw({half(0xE9D5), half(rd << 12 | (rd ^ 1) << 8 | below(4))});  // LDRD
      case 23: return Code().raw({half(0xF915 | below(2) << 5), half(rd << 12 | 0x0C00 | below(16) * 2), simple()});  // LDRSB, LDRSH, to lower addresses
      case 24: return Code().raw({half(0xF8D9), half(rd << 12), half(0x0800 | below(32) << 6 | rd << 3 | rd)});  // SysTick, shifted
      default: return Code().raw({half(0xBF04 | below(14) << 4), simple(), simple()});
    }
  }

  Code loop() {
    Code code;
    code.raw({0xB570}).set(11, has_bitband_ ? 0x2200'0000 + (ram_ - 0x2000'0000) * 32 : ram_).set(6, 1 + below(4'000)).enable_interrupts();
    code.load(0, 4, Gauge::kCount).store(0, 5, 60);
    code.raw({half(0x2000 | below(256))}).store(0, 4, Gauge::kRang).raw({half(0x0180 | below(3) << 6)}).store(0, 4, Gauge::kAlarm);
    const size_t top = code.halfwords.size();
    for (uint32_t n = below(5); n > 0; --n) code.then(some());
    const auto back = [&](uint32_t condition) {
      const auto up = static_cast<uint32_t>(code.halfwords.size() - top) + 2;
      code.raw({half(0xD000 | condition << 8 | ((0u - up) & 0xFF))});
    };
    constexpr uint32_t kEq = 0, kNe = 1, kLo = 3;
    const uint32_t kind = below(12);
    if (kind < 5) code.raw({half(0x3E00 | (1 + below(3) / 2))});  // SUBS r6: it ends, whatever it waits for
    if (kind >= 5) {
      // SUBS r6; BLS out; compare; sometimes only N and Z; any condition
      Code test;
      const uint32_t a = below(4), b = below(4);
      switch (below(6)) {
        case 0: test.raw({half(0x2800 | a << 8 | below(256))}); break;
        case 1: test.raw({half(0x4280 | b << 3 | a)}); break;
        case 2: test.raw({half(0x42C0 | b << 3 | a)}); break;
        case 3: test.raw({half(0x3801 | a << 8)}); break;
        case 4: test.raw({half(0x3001 | a << 8)}); break;
        default: test.then(only_narrow_ ? Code().raw({simple()}) : wide());
      }
      if (below(2) == 0) test.raw({sign()});
      if (below(6) == 0) test.raw({simple()});
      code.raw({half(0x3E01), half(0xD900 | static_cast<uint32_t>(test.halfwords.size()))}).then(test);
      back(below(14));
    } else if (kind == 0) {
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
    code.store(6, 7).raw({0xF3EF, 0x8000}).store(0, 7);  // and the flags
    return code.raw({0xBD70});
  }

  std::minstd_rand random_;
  Machine machine_;
  bool only_narrow_, has_bitband_;
  uint32_t ram_;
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
    check_random([](uint32_t seed) { return ArmLoops(seed, "m3").subject(); }, 1, 11);
  }
  SUBCASE("Armv7E-M") {
    check_random([](uint32_t seed) { return ArmLoops(seed, "m4").subject(); }, 25, 40);
  }
  SUBCASE("Armv6-M") {
    check_random([](uint32_t seed) { return ArmLoops(seed, "m0").subject(); }, 50, 60);
  }
  SUBCASE("Armv7E-M without bit-banding") {
    check_random([](uint32_t seed) { return ArmLoops(seed, "m7").subject(); }, 75, 85);
  }
  SUBCASE("Armv8-M, Secure") {
    check_random([](uint32_t seed) { return ArmLoops(seed, "m33").subject(); }, 100, 110);
  }
}

TEST_CASE("loops: a signed branch may have N and V from two instructions") {
  constexpr uint32_t kGe = 10, kLt = 11, kGt = 12, kLe = 13;
  // MOVS r3, r2; TST r2, r2; MOVS, ANDS; MVNS r3, r2; TST.W; LSLS r3, r2, #1; none
  const std::vector<std::vector<uint16_t>> after = {
      {0x0013}, {0x4212}, {0x0013, 0x4013}, {0x43D3}, {0xEA12, 0x0F02}, {0x0053}, {}};
  uint64_t skipped = 0;
  for (size_t kind = 0; kind < after.size(); ++kind) {
    for (const uint32_t condition : {kGe, kLt, kGt, kLe}) {
      for (const uint32_t first : {0x7FFF'F000u, 0xFFFF'F000u, 0x3FFF'F000u, 0xBFFF'F000u}) {  // r2: its sign changes later
        for (const uint16_t minus : {uint16_t{0x3E01}, uint16_t{0x2E00}}) {                    // SUBS r6, #1; CMP r6, #0
          CAPTURE(kind);
          CAPTURE(condition);
          CAPTURE(first);
          CAPTURE(minus);
          Code loop = Code().raw({0x3201, minus});  // ADDS r2, #1
          for (const uint16_t half : after[kind]) loop.raw({half});
          const auto up = static_cast<uint32_t>(loop.halfwords.size()) + 2;
          loop.raw({static_cast<uint16_t>(0xD000 | condition << 8 | ((0u - up) & 0xFF))});
          Machine machine("m4");
          Code start = Code().set(2, first).set(6, 0x100'0000).set(7, Probe::kBase).then(loop);
          machine.at(1, start.store(2, 7).store(3, 7).store(6, 7).then(Code().stay()));
          skipped += check_skipping({machine.board(), machine.image(), machine.types()}, 50'000, 100'000);
        }
      }
    }
  }
  CHECK(skipped > 0);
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

namespace {

// All that an ExceptionObserver is told, and when.
struct ExceptionLog final : ExceptionObserver {
  explicit ExceptionLog(System& s) : system(s) { system.observe_exceptions(*this, true); }
  ~ExceptionLog() { system.observe_exceptions(*this, false); }
  void pended(uint32_t number) override { note(1, number); }
  void entered(uint32_t number, uint32_t handler) override { note(2, number ^ handler << 8); }
  void returned() override { note(3, 0); }
  void slept(uint64_t cycles) override { asleep += cycles; }
  void note(uint64_t kind, uint32_t what) {
    ++count;
    for (const uint64_t part : {kind, uint64_t{what}, system.core().cycles(), system.now(), asleep}) sum = sum * 0x100'0000'01B3 ^ part;
  }
  void clear() { sum = count = asleep = 0; }
  System& system;
  uint64_t sum = 0, count = 0, asleep = 0;
};

// As a hook: a watchpoint that the firmware goes on from at once.
struct Once final : StopHandler {
  Once(System& s, uint32_t address) : system(s), address(address) {
    system.handle_stops(this);
    set(true);
  }
  ~Once() {
    if (on) set(false);
    system.handle_stops(nullptr);
  }
  void set(bool now_on) {
    on = now_on;
    CHECK(system.set_watchpoint(address, 4, Core::Watch::Write, on, System::StopOf::Handler));
  }
  bool goes_on(size_t) override {
    sum = sum * 31 + system.core().cycles();
    if (++stops == 10) set(false);
    return true;
  }
  void stands() override {}
  System& system;
  const uint32_t address;
  bool on = false;
  unsigned stops = 0;
  uint64_t sum = 0;
};

}  // namespace

TEST_CASE("loops: breakpoints, watchpoints, observers and snapshots see every turn") {
  uint64_t skipped = 0;
  struct Counter final : InstructionObserver {
    void executed(uint32_t pc, uint32_t next) override { sum = sum * 31 + (pc ^ next), ++count; }
    uint64_t sum = 0, count = 0;
  };
  const auto check = [&skipped](const Subject& subject, uint32_t counted) {
    uint64_t stops = 0, told = 0;
    Recorder plain_out, out;
    System plain(subject.board, subject.image, plain_out, 0, subject.types);
    System skipping(subject.board, subject.image, out, 0, subject.types);
    plain.core().skip_loops(false);
    const std::vector<System*> both = {&plain, &skipping};
    ExceptionLog plain_log(plain), log(skipping);  // it slows nothing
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
      plain_log.clear(), log.clear();  // one of them went back in time
      run_both(40'000, 1'000);
      told += log.count;
      REQUIRE(log.count == plain_log.count);
      REQUIRE(log.sum == plain_log.sum);
      REQUIRE(log.asleep == plain_log.asleep);
      const uint32_t here = plain.core().pc();
      for (System* system : both) system->set_breakpoint(here, true);
      run_both(40'000, 100);
      for (System* system : both) system->set_breakpoint(here, false);
      run_both(20'000, 1'000);

      for (System* system : both) REQUIRE(system->set_watchpoint(counted, 4, Core::Watch::Write, true));
      run_both(40'000, 100);
      for (System* system : both) REQUIRE(system->set_watchpoint(counted, 4, Core::Watch::Write, false));
      run_both(20'000, 1'000);

      // One that takes itself away at its tenth stop, in the middle of a run.
      Once once(plain, counted), skipping_once(skipping, counted);
      run_both(60'000, 1'000);
      REQUIRE(skipping_once.sum == once.sum);
      REQUIRE(skipping_once.stops == once.stops);
      stops += once.stops;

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
    skipped += skipping.core().skipped();
    return std::pair(told, stops);
  };
  std::array<uint64_t, 4> seen{};  // exceptions and stops, on Arm and RISC-V
  for (uint32_t seed = 1; seed <= 6; ++seed) {
    CAPTURE(seed);
    const auto arm = check(ArmLoops(seed, "m4").subject(), Machine::kRam + 0x1004);
    const auto riscv = check(RiscvLoops(seed).subject(), riscv::test::kData + 0x80);  // what its handler counts in
    seen = {seen[0] + arm.first, seen[1] + arm.second, seen[2] + riscv.first, seen[3] + riscv.second};
  }
  CHECK(skipped > 0);
  for (const uint64_t count : seen) CHECK(count > 0);
}

TEST_CASE("loops: a chip that its reset pin holds skips nothing, and starts anew") {
  const Subject subject = ArmLoops(3, "m4").subject();
  Recorder plain_out, out;
  System plain(subject.board, subject.image, plain_out, 0, subject.types);
  System skipping(subject.board, subject.image, out, 0, subject.types);
  plain.core().skip_loops(false);
  const auto run_both = [&](Time until) {
    for (System* system : {&plain, &skipping}) {
      while (system->now() < until) system->run(until);
    }
    REQUIRE(state_of(skipping) == state_of(plain));
  };
  run_both(200'000);
  for (System* system : {&plain, &skipping}) system->hold_in_reset(true);
  const uint64_t skipped = skipping.core().skipped();
  CHECK(skipped > 0);
  run_both(300'000);
  CHECK(skipping.core().skipped() == skipped);
  for (System* system : {&plain, &skipping}) system->hold_in_reset(false);
  run_both(500'000);
  CHECK(skipping.core().skipped() > skipped);
}

// Stops the core's clock for 50 us whenever it sleeps deeply, then raises line 3.
class Sleeper final : public Peripheral {
 public:
  static constexpr uint32_t kBase = 0x4000'1000;  // a write lowers the line
  using Peripheral::Peripheral;
  uint32_t read(uint32_t, unsigned) override { return 0; }
  void write(uint32_t, uint32_t, unsigned) override { chip_.set_irq(3, false); }
  void core_sleeps(bool deeply) override {
    if (deeply) chip_.schedule(*this, chip_.now() + 50'000);
    chip_.set_core_clock(deeply ? 0 : 500'000'000);
  }
  void on_time() override { chip_.set_irq(3, true); }
  void reset() override {}
  void state(StateIo&) override {}
};

TEST_CASE("loops: SysTick stands still while the chip stops the core's clock, and goes on as soon as it wakes") {
  for (const Time slice : {Time{0}, Time{1'000}, Time{777}}) {
    CAPTURE(slice);
    std::array<std::vector<Probe::Report>, 2> reports;
    for (const bool skips : {false, true}) {
      Machine machine("m4");
      machine.board().peripherals.push_back({.type = "sleeper", .name = "sleeper", .base = Sleeper::kBase, .size = 0x400});
      Catalog types = machine.types();
      types.peripherals["sleeper"] = [](Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Sleeper>(chip, spec.name); };
      Code code;
      code.disable_interrupts().poke(0xE000'E100, 1u << 3).poke(0xE000'ED10, 1u << 2);     // SLEEPDEEP
      code.poke(0xE000'E014, 1'999).poke(0xE000'E018, 0).poke(0xE000'E010, 5);             // every 2000 cycles, no interrupt
      code.set(4, 0xE000'E010).set(5, Probe::kReport).set(6, Sleeper::kBase).set(7, 0xE000'E280);
      const size_t again = code.halfwords.size();
      code.wait_for_interrupt().store(0, 5).store(0, 6).raw({0x2008}).store(0, 7);         // ICPR: line 3
      code.load(0, 4, 8).store(0, 5);                                                      // the count as it woke
      code.load(0, 4).raw({0x03C0, 0xD5FC}).store(0, 5);                                   // while COUNTFLAG is 0
      code.back(static_cast<unsigned>(code.halfwords.size() - again));
      machine.at(1, code);
      Recorder out;
      System system(machine.board(), machine.image(), out, 0, types);
      system.core().skip_loops(skips);
      while (!system.stopped() && system.now() < 2'000'000) {
        system.run(slice == 0 ? 2'000'000 : std::min<Time>(2'000'000, system.now() + slice));
      }
      REQUIRE(!system.stopped());
      CHECK((system.core().skipped() > 0) == skips);
      reports[skips] = dynamic_cast<Probe*>(system.find("probe"))->reports;
    }
    CHECK(reports[true] == reports[false]);
    REQUIRE(reports[false].size() > 60);
    for (size_t i = 3; i + 2 < reports[false].size(); i += 3) {
      CAPTURE(i);
      const Probe::Report &wakes = reports[false][i], &count = reports[false][i + 1], &over = reports[false][i + 2];
      // It slept right after the last 0, and the 50 us are no counts; 2 ns each since.
      CHECK(wakes.at - reports[false][i - 1].at < 50'100);
      CHECK(count.value > 1'900);
      CHECK(over.at - wakes.at < 4'000);
      CHECK(over.at - wakes.at > 3'700);
    }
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

// Keeps what a serial part sent last, so that it can be answered.
struct Partner : Recorder {
  void send(Time at, std::string_view device, Frame frame) override {
    last = {std::string(device), frame};
    Recorder::send(at, device, std::move(frame));
  }
  std::optional<std::pair<std::string, Frame>> last;
};

// Writes anything anywhere in a board's peripherals, and holds them to what
// they say of their registers.  No expression draws two random numbers without an
// order between them, so that every compiler makes the same test of it.
class Doubter {
 public:
  Doubter(const std::string& name, uint32_t seed) : board_(load_board(COSTAR_BOARDS_DIR "/" + name + ".toml")), random_(seed) {
    types_.cores[board_.core.type] = [](Chip&, Bus&, const CoreSpec&) { return std::make_unique<IdleCore>(); };
    for (const CoreSpec& core : board_.other_cores) types_.cores[core.type] = types_.cores[board_.core.type];
    start();
  }

  void run(int rounds) {
    for (int round = 0; round < rounds; ++round) {
      if (system_->stopped()) start();  // it was asked for what it can't do
      const PeripheralSpec& spec = board_.peripherals[below(static_cast<uint32_t>(board_.peripherals.size()))];
      CAPTURE(spec.name);
      Peripheral& peripheral = *system_->find(spec.name);
      if (const PeripheralSpec* rcc = part("rcc"); rcc != nullptr && below(8) == 0) change_clocks(*rcc);
      if (const PeripheralSpec* rcc = part("rcc"); rcc != nullptr && below(16) == 0) reset_parts(*rcc);
      if (part("resets") != nullptr && below(8) == 0) start_pico();  // random writes hold most parts in reset
      for (uint32_t n = below(6); n > 0 && !system_->stopped(); --n) {
        const uint32_t offset = offset_in(spec);
        peripheral.write(offset, value(), 4);
      }
      if (below(3) == 0 && !system_->stopped()) get_going(spec);
      for (const DeviceSpec& device : peripheral.devices()) {
        const uint32_t first = below(2) == 0 ? below(8) : below(256);  // low ones are a USB host's
        if (device.kind == DeviceKind::Channel && below(4) == 0) system_->receive(device.name, {uint8_t(first), 'x', 7});
      }
      if (below(2) == 0) begin_as_master(spec);
      pass(below(3) == 0 ? below(5'000'000) : below(3'000));
      if (below(4) != 0) answer();
      doubt(spec, peripheral);
    }
  }
  std::set<std::string> steady_parts;

  // Whether a loop may leave out reading a register once these were written, a while later.
  bool steady_after(std::string_view name, std::initializer_list<std::pair<std::string_view, uint32_t>> writes, std::string_view reg) {
    REQUIRE(part(name) != nullptr);
    for (const auto& [to, value] : writes) {
      write(*part(name), to, value);
      pass(1'000'000);
    }
    REQUIRE(!system_->stopped());
    return steady(name, reg);
  }
  bool steady(std::string_view name, std::string_view reg) {
    return steady_value(name, reg).has_value();
  }
  std::optional<uint32_t> steady_value(std::string_view name, std::string_view reg) {
    const std::optional<Steady> said = system_->find(std::string(name))->steady(named(*part(name), reg).at(0), 4);
    return said ? std::optional(said->value) : std::nullopt;
  }
  void write(std::string_view name, std::string_view reg, uint32_t value) { write(*part(name), reg, value); }
  uint32_t read(std::string_view name, std::string_view reg) {
    return system_->find(std::string(name))->read(named(*part(name), reg).at(0), 4);
  }

 private:
  void start() {
    system_.emplace(board_, ElfImage{}, out_, 0, types_);
    if (const PeripheralSpec* rcc = part("rcc")) {
      for (const uint32_t reg : enables_of(*rcc)) write(*rcc, reg, kAllParts);
      if (const PeripheralSpec* pwr = part("pwr")) write(*pwr, "CR", 0x100), write(*pwr, "CR1", 0x100);  // DBP
      // The LSE is on, and the RTC's clock.
      write(*rcc, "BDCR", 0x8101);
      if (part("rtc") != nullptr && named(*rcc, "BDCR").empty()) write(*rcc, "CSR", 0x5'0100);
      // The HSI48, where the families have it.
      if (part("crs") != nullptr) write(*rcc, "CRRCR", 1), write(*rcc, "CR2", 1u << 16), write(*rcc, "CR", 0x40'0100);
      for (const PeripheralSpec& spec : board_.peripherals) {
        if (spec.type == "stm32-adc-common-v3") write(spec, "CCR", 1u << 16);  // CKMODE: the bus's clock
      }
      pass(3'000'000);
      REQUIRE(!system_->stopped());
    }
    if (part("resets") != nullptr) start_pico();
  }
  void start_pico() {
    system_->find("resets")->write(0, 0, 4);
    system_->find("xosc")->write(0, 0xFAB000, 4);
    pass(1000);
    system_->find("clocks")->write(0x30, 2, 4);              // CLK_REF_CTRL: the crystal
    system_->find("clocks")->write(0x48, 1u << 11, 4);       // CLK_PERI_CTRL
    system_->find("clocks")->write(0x60, 1u << 11 | 3u << 5, 4);  // CLK_ADC_CTRL: the crystal
    system_->find("watchdog")->write(0x2C, 1u << 9 | 12, 4);  // a tick each microsecond
  }
  // AHBENR, APB1ENR2, ...
  std::vector<uint32_t> enables_of(const PeripheralSpec& rcc) {
    std::vector<uint32_t> found;
    for (const auto& [reg, name] : registers_of(rcc)) {
      if (name.find("ENR") != std::string::npos && name.find("LP") == std::string::npos) found.push_back(reg);
    }
    return found;
  }
  // Some parts stand still for a while, or have another clock, in the middle of what they do.
  void change_clocks(const PeripheralSpec& rcc) {
    const std::vector<uint32_t> enables = enables_of(rcc);
    for (const uint32_t reg : enables) write(rcc, reg, kAllParts);
    if (enables.empty() || below(2) == 0) return;
    const uint32_t reg = enables[below(static_cast<uint32_t>(enables.size()))], off = value();
    write(rcc, reg, kAllParts & ~off);
    if (below(2) == 0) write(rcc, "CCIPR", value());
  }
  // RCC resets some of the parts, whatever they are doing.
  void reset_parts(const PeripheralSpec& rcc) {
    std::vector<uint32_t> resets;
    for (const auto& [reg, name] : registers_of(rcc)) {
      if (name.find("RSTR") != std::string::npos) resets.push_back(reg);
    }
    if (resets.empty()) return;
    const uint32_t reg = resets[below(static_cast<uint32_t>(resets.size()))];
    write(rcc, reg, value());
    if (below(4) == 0) pass(below(3'000));
    write(rcc, reg, 0);
  }
  static constexpr uint32_t kAllParts = 0x7FFF'FFFF;
  // What a slave of the last request on a bus would say.
  void answer() {
    const auto asked = std::exchange(out_.last, std::nullopt);
    if (!asked || system_->stopped()) return;
    const auto& [device, frame] = *asked;
    if (device.find("spi") != std::string::npos && frame.size() >= COSTAR_SPI_REQUEST_HEADER) {
      Frame reply(COSTAR_SPI_REPLY_HEADER + (size_t{frame[5]} << 8 | frame[6]), 0xA5);
      std::ranges::copy(Frame{frame[0], frame[1], COSTAR_SPI_OK}, reply.begin());
      system_->receive(device, reply);
    } else if (device.find("i2c") != std::string::npos && frame.size() >= COSTAR_I2C_REQUEST_HEADER) {
      const uint8_t status = below(4) == 0 ? COSTAR_I2C_NACK_ADDRESS : COSTAR_I2C_ACK;
      const bool reads = frame.size() > 5 && (frame[3] & COSTAR_I2C_MSG_READ) != 0;
      Frame reply(COSTAR_I2C_REPLY_HEADER + (reads && status == COSTAR_I2C_ACK ? frame[5] : 0u), 0x5A);
      std::ranges::copy(Frame{frame[0], frame[1], frame[2], status}, reply.begin());
      system_->receive(device, reply);
    }
  }
  // Another board on the part's bus asks it for something.
  void begin_as_master(const PeripheralSpec& spec) {
    const std::vector<DeviceSpec> devices = system_->find(spec.name)->devices();
    if (system_->stopped() || devices.empty()) return;
    const std::string& device = devices[below(static_cast<uint32_t>(devices.size()))].name;
    const std::string& kind = spec.type == "nrf-serial" ? device : spec.type;  // which is SPI and I2C in one
    const auto tag = static_cast<uint8_t>(below(256)), some = static_cast<uint8_t>(1 + below(4));
    const uint32_t end = below(8);
    if (kind.find("spi") != std::string::npos && kind.find("qspi") == std::string::npos && kind.find("quadspi") == std::string::npos) {
      // The last bytes of a transaction, or its end alone.
      const uint8_t length = end == 0 ? uint8_t{0} : some;
      const auto flags = static_cast<uint8_t>(end == 0 ? COSTAR_SPI_DESELECT
                                              : end < 4 ? COSTAR_SPI_SELECT | COSTAR_SPI_DESELECT : COSTAR_SPI_SELECT);
      Frame request(size_t{COSTAR_SPI_REQUEST_HEADER} + length, tag);
      std::ranges::copy(Frame{0, tag, flags, 0, length, 0, length}, request.begin());
      system_->receive(device, request);
    } else if (kind.find("i2c") != std::string::npos) {
      // A message that holds the bus, or the stop that lets go of it.
      const bool reads = below(2) == 0;
      const uint8_t length = end == 0 ? uint8_t{0} : some;
      const auto flags = static_cast<uint8_t>((reads ? COSTAR_I2C_MSG_READ : 0) |
                                              (end == 0 ? COSTAR_I2C_MSG_STOP : end < 4 ? COSTAR_I2C_MSG_HOLD : 0));
      Frame request(size_t{COSTAR_I2C_REQUEST_HEADER} + COSTAR_I2C_MESSAGE_HEADER + (reads ? 0 : length), tag);
      std::ranges::copy(Frame{0, kOwnAddress, tag, flags, 0, length}, request.begin());
      system_->receive(device, request);
    }
  }
  static constexpr uint8_t kOwnAddress = 0x42;

  // Random writes seldom find the way into what takes time by itself.
  void get_going(const PeripheralSpec& spec) {
    if (spec.type == "stm32-lptim") {
      write(spec, "CR", 0);
      write(spec, "CFGR", value() & 0xE00);  // PRESC
      write(spec, "CR", 1);
      write(spec, "ARR", 1 + below(below(2) == 0 ? 8 : 0xFFFF));
      write(spec, "CMP", below(below(2) == 0 ? 8 : 0xFFFF));
      const uint32_t start = below(3) == 0 ? 3 : 5;
      write(spec, "CR", start | below(2) << 4);  // RSTARE
    } else if (spec.type == "stm32-crs") {
      write(spec, "CR", 0);
      const uint32_t divider = below(8), limit = below(256);
      write(spec, "CFGR", 0x1000'0000 | divider << 24 | limit << 16 | below(0xFFFF));  // by the LSE
      write(spec, "CR", 0x2020 | below(2) << 6);
    } else if (spec.type == "stm32-rtc-f1") {
      write(*part("pwr"), "CR", 0x100);  // DBP
      write(spec, "CRL", 0x10);
      write(spec, "PRLH", 0);
      write(spec, "PRLL", below(100));
      write(spec, "ALRL", below(1000));
      write(spec, "CRL", 0);
    } else if (spec.type.starts_with("stm32-flash") && spec.type != "stm32-flash-array") {
      // Erase something, the way each family writes it.  A wrong key locks it until a reset.
      system_->find(spec.name)->reset();
      const bool banks = !named(spec, "KEYR1").empty();
      for (const uint32_t key : {0x4567'0123u, 0xCDEF'89ABu}) write(spec, banks ? "KEYR1" : "KEYR", key);
      write(spec, "AR", 0x0800'8000);
      if (banks) return write(spec, "CR1", 1u << 2 | 1u << 7);
      const uint32_t start = spec.type == "stm32-flash-f1" ? 1u << 6 : 1u << 16;
      for (const uint32_t erase : {1u << 1, 1u << 1 | start}) write(spec, "CR", erase);
    } else if (spec.type == "stm32-adc-v3") {
      write(spec, "CR", 0);
      write(spec, "CR", 1u << 28);  // ADVREGEN
      pass(30'000);
      write(spec, "SQR1", 0);
      write(spec, "CHSELR", 1);
      write(spec, "CR", 1u << 28 | 1);
      pass(30'000);
      const bool injected = !named(spec, "JSQR").empty() && below(2) == 0;
      const bool follows = injected && below(2) == 0;
      if (injected) write(spec, "JSQR", 0);
      write(spec, "CFGR", follows ? 1u << 25 : 0);  // JAUTO: after the regular ones
      write(spec, "CR", 1u << 28 | 1 | 1u << (injected && !follows ? 3 : 2));  // JADSTART or ADSTART
    } else if (spec.type == "stm32-rtc" || spec.type == "stm32-rtc-v3") {
      for (const uint32_t key : {0xCA, 0x53}) write(spec, "WPR", key);
      for (const char* status : {"ISR", "ICSR"}) write(spec, status, below(2) << 7);  // INIT
    } else if (spec.type == "stm32-quadspi") {
      write(spec, "CR", 2);  // ABORT
      write(spec, "FCR", 0x1B);
      write(spec, "DCR", 22 << 16);
      const uint32_t prescaler = below(256);
      write(spec, "CR", prescaler << 24 | below(32) << 8 | 1);
      write(spec, "DLR", below(200));
      write(spec, "CCR", 0x0500'2503);  // read, everything on one line, with 24 bits of address
      write(spec, "AR", 0);
    } else if (spec.type == "stm32-usart-v2") {
      write(spec, "CR1", 0);
      write(spec, "BRR", 0x400);
      const uint32_t way = below(3);
      const bool times_out = way == 1 && !named(spec, "RTOR").empty();
      write(spec, "CR3", way == 2 ? 1u << 3 : 0);  // HDSEL
      write(spec, "CR2", way == 0 ? 1u << 14 : times_out ? 1u << 23 : 0);  // LINEN, RTOEN
      if (times_out) write(spec, "RTOR", below(40));
      write(spec, "CR1", 0xD);  // UE, RE, TE
      if (below(3) == 0) write(spec, "RQR", 2);  // SBKRQ
      if (below(3) == 0) write(spec, "TDR", 'x');
      const uint32_t kinds = below(16), errors = below(2) * kinds;
      system_->receive(spec.name, {'a', 'b', 'c'}, errors);
      if (below(3) != 0) return;
      // Off in the middle of a byte, or one side of it, and on again.
      pass(below(3'000'000));
      const uint32_t off = below(3);
      write(spec, "CR1", off == 0 ? 0xC : off == 1 ? 0x9 : 0x5);  // without UE, RE or TE
      if (below(2) == 0) pass(below(1'000'000)), write(spec, "CR1", 0xD);
    } else if (spec.type == "stm32-usart") {
      write(spec, "BRR", 0x400);
      write(spec, "CR2", 1u << 14);
      write(spec, "CR1", 0x200C | below(2));  // UE, TE, RE; SBK
      const uint32_t kinds = below(16), errors = below(2) * kinds;
      system_->receive(spec.name, {'a', 'b', 'c'}, errors);
    } else if (spec.type == "stm32-i2c") {
      write(spec, "CR1", 0);
      write(spec, "CR2", 16);
      write(spec, "CCR", 80);
      write(spec, "TRISE", 17);
      write(spec, "OAR1", kOwnAddress << 1);
      write(spec, "CR1", 1u << 10 | 1);  // ACK
      if (below(2) == 0) return;
      write(spec, "CR1", 1u << 10 | 1u << 8 | 1);  // START
      pass(20'000);
      system_->find(spec.name)->read(named(spec, "SR1").at(0), 4);
      write(spec, "DR", 0xA0 | below(2));
      pass(200'000);
      answer();
      if (below(4) == 0) write(spec, "CR1", 0);  // off, in the middle of its transaction
    } else if (spec.type == "stm32-i2c-v2") {
      write(spec, "CR1", 0);
      write(spec, "TIMINGR", 0x1042'0F13);
      write(spec, "OAR1", 1u << 15 | kOwnAddress << 1);
      write(spec, "CR1", 1);
      if (below(2) == 0) return;
      write(spec, "CR2", 2u << 16 | 1u << 13 | below(2) << 10 | 0xA0);  // two bytes, START, RD_WRN
      if (below(4) != 0) return;
      pass(200'000);
      answer();
      write(spec, "CR1", 0);  // off, in the middle of its transaction
    } else if (spec.type == "stm32-spi" || spec.type == "stm32-spi-v2") {
      write(spec, "CR1", 0);
      const uint32_t master = below(2) << 2, crc = below(2) << 13;  // CRCEN
      const uint32_t set_up = crc | (master != 0 ? master | 3u << 8 | 3u << 3 : 1u << 9);  // SSM, SSI
      write(spec, "CR1", set_up);
      write(spec, "CR1", set_up | 1u << 6);
      write(spec, "DR", 0x12);
      if (crc != 0 && below(2) == 0) write(spec, "CR1", set_up | 1u << 6 | 1u << 12);  // CRCNEXT
    } else if (spec.type == "stm32-spi-v3") {
      write(spec, "CR1", 0);
      write(spec, "CFG1", 3u << 28 | 7);
      const uint32_t master = below(2);
      write(spec, "CFG2", 1u << 26 | master << 22);
      write(spec, "CR1", 1u << 12 | 1);  // SSI, SPE
      write(spec, "TXDR", 0x12);
      if (master != 0) write(spec, "CR1", 1u << 12 | 1u << 9 | 1);  // CSTART
    } else if (spec.type == "rp2040-uart") {
      write(spec, "UARTIBRD", 3);
      write(spec, "UARTLCR_H", 0x60 | below(2) << 4);  // FEN
      write(spec, "UARTCR", 0x301);
      write(spec, "UARTDR", 'x');
      const uint32_t kinds = below(16), errors = below(2) * kinds;
      system_->receive(spec.name, {'a', 'b', 'c'}, errors);
    } else if (spec.type == "rp2040-spi") {
      write(spec, "SSPCR1", 0);
      write(spec, "SSPCPSR", 2);
      write(spec, "SSPCR0", 7);
      write(spec, "SSPCR1", 2 | below(2) << 2);  // SSE, MS
      write(spec, "SSPDR", 0x12);
    } else if (spec.type == "rp2040-i2c") {
      write(spec, "IC_ENABLE", 0);
      const bool leads = below(2) == 0;
      write(spec, "IC_CON", leads ? 0x63 : 0x02);
      write(spec, "IC_TAR", 0x50);
      write(spec, "IC_SAR", kOwnAddress);
      write(spec, "IC_ENABLE", 1);
      if (!leads) return;
      const uint32_t stops = below(2) << 9;
      write(spec, "IC_DATA_CMD", stops | below(2) << 8);  // STOP, CMD
      if (below(3) != 0) return;
      pass(below(300'000));
      write(spec, "IC_ENABLE", 0);  // it may hold the bus then
      if (below(2) == 0) answer();
    } else if (spec.type == "nrf-serial") {
      const uint32_t mode = below(2) == 0 ? 9 : 2;  // TWIS, SPIS
      write(spec, "ENABLE", 0);
      write(spec, "ADDRESS[0]", kOwnAddress);
      write(spec, "RXD.PTR", 0x2000'0000);
      write(spec, "RXD.MAXCNT", below(6));
      write(spec, "TXD.PTR", 0x2000'0100);
      write(spec, "TXD.MAXCNT", below(6));
      write(spec, "ENABLE", mode);
      if (mode == 2) return write(spec, below(2) == 0 ? "TASKS_RELEASE" : "TASKS_ACQUIRE", 1);
      for (const char* task : {"TASKS_PREPARERX", "TASKS_PREPARETX"}) {
        if (below(2) == 0) write(spec, task, 1);
      }
    } else if (spec.type == "rp2040-adc") {
      write(spec, "FCS", 1u << 24 | 1);
      write(spec, "CS", below(2) == 0 ? 5 : 9);  // START_ONCE, START_MANY
    } else if (spec.type == "stm32-eth-v2") {
      write(spec, "MACSSIR", 10 << 16);
      write(spec, "MACTSCR", 1);
      write(spec, "MACTSCR", 5);  // TSINIT
    } else if (spec.type == "stm32-timer") {
      write(spec, "PSC", below(2) == 0 ? below(4) : below(5000));
      write(spec, "EGR", 1);
      write(spec, "CR1", 1 | (value() & 0x890));  // UIFREMAP, DIR, ARPE
    } else if (spec.type == "rp2040-sio") {
      write(spec, "DIV_UDIVIDEND", value());
      write(spec, "DIV_UDIVISOR", value());
    } else if (spec.type == "rp2040-dma") {
      // One item at each tick of a timer, or none while it is paused: then the ticks add up.
      const std::string channel = "CH" + std::to_string(below(12)) + "_";
      constexpr uint32_t kPaced = 60 << 15 | 2 << 2;  // by TIMER1
      write(spec, "TIMER1", 1 << 16 | (2 + below(5000)));
      write(spec, "CHAN_ABORT", 0xFFF);
      write(spec, channel + "READ_ADDR", 0x2000'0000);
      write(spec, channel + "WRITE_ADDR", 0x2000'1000);
      write(spec, channel + "TRANS_COUNT", 1 + below(1000));
      write(spec, channel + "CTRL_TRIG", kPaced | 1);
      if (below(2) == 0) write(spec, channel + "CTRL_TRIG", kPaced);
    }
  }

  const PeripheralSpec* part(std::string_view name) const {
    const auto found = std::ranges::find(board_.peripherals, name, &PeripheralSpec::name);
    return found == board_.peripherals.end() ? nullptr : &*found;
  }
  static uint32_t size_of(const PeripheralSpec& spec) { return std::min<uint32_t>(spec.size, 0x1200); }  // the H7's Ethernet is long
  // Offsets and names of the registers, of models that name them.
  const std::vector<std::pair<uint32_t, std::string>>& registers_of(const PeripheralSpec& spec) {
    const auto [entry, is_new] = registers_.try_emplace(spec.name);
    const Peripheral& peripheral = *system_->find(spec.name);
    // Beyond 4 KB, the RP2040 has the same registers again, to flip bits, set and clear them.
    const uint32_t end = spec.type.starts_with("rp2040") ? std::min<uint32_t>(size_of(spec), 0x1000) : size_of(spec);
    for (uint32_t offset = 0; is_new && offset < end; offset += 4) {
      if (std::string name = peripheral.register_name(offset); !name.empty()) entry->second.emplace_back(offset, std::move(name));
    }
    return entry->second;
  }
  std::vector<uint32_t> named(const PeripheralSpec& spec, std::string_view end) {
    std::vector<uint32_t> found;
    for (const auto& [offset, name] : registers_of(spec)) {
      if (name.ends_with(end)) found.push_back(offset);
    }
    return found;
  }
  void write(const PeripheralSpec& spec, uint32_t offset, uint32_t value) { system_->find(spec.name)->write(offset, value, 4); }
  // If it has the register.
  void write(const PeripheralSpec& spec, std::string_view name, uint32_t value) {
    for (const auto& [offset, its_name] : registers_of(spec)) {
      if (its_name == name) write(spec, offset, value);
    }
  }

  uint32_t below(uint32_t end) { return end == 0 ? 0 : static_cast<uint32_t>(random_()) % end; }
  uint32_t value() {
    const auto any = static_cast<uint32_t>(random_());
    const uint32_t kind = below(4);
    return kind == 0 ? any : kind == 1 ? 1u << any % 32 : kind == 2 ? any % 256 : any & static_cast<uint32_t>(random_());
  }
  uint32_t offset_in(const PeripheralSpec& spec) {
    const uint32_t size = size_of(spec);
    return 4 * below((below(2) == 0 ? std::min<uint32_t>(size, 0x60) : size) / 4);
  }
  void pass(Time duration) {
    const Time end = system_->now() + duration;
    while (!system_->stopped() && system_->now() < end) system_->run(end);
  }

  void doubt(const PeripheralSpec& spec, Peripheral& peripheral) {
    const std::vector<uint32_t> registers = named(spec, "");
    for (int look = 0; look < 12 && !system_->stopped(); ++look) {
      const bool known = !registers.empty() && below(4) != 0;
      const uint32_t offset = known ? registers[below(static_cast<uint32_t>(registers.size()))] : offset_in(spec);
      CAPTURE(offset);
      const std::optional<Steady> said = peripheral.steady(offset, 4);
      if (!said) {
        if (below(2) == 0) peripheral.read(offset, 4);  // a register may be steady once it was read
        continue;
      }
      steady_parts.insert(spec.type);
      std::vector<std::optional<Steady>> others;
      for (const uint32_t other : registers) others.push_back(peripheral.steady(other, 4));
      // A loop that stops before its last read must leave the state that the reads it left out
      // would have left.  Reading a timer only brings the counter it keeps up to date.
      const bool keeps_a_count = spec.type == "stm32-timer" || spec.type == "stm32-lptim";
      const std::vector<uint8_t> before = state_of(peripheral);
      REQUIRE(peripheral.read(offset, 4) == said->value);
      const std::vector<uint8_t> once = state_of(peripheral);
      if (!keeps_a_count) REQUIRE(once == before);
      REQUIRE(peripheral.read(offset, 4) == said->value);
      REQUIRE(state_of(peripheral) == once);
      for (size_t i = 0; i < registers.size(); ++i) {
        if (!others[i]) continue;
        CAPTURE(registers[i]);
        const std::optional<Steady> still = peripheral.steady(registers[i], 4);
        REQUIRE(still);
        REQUIRE(still->value == others[i]->value);
      }
      REQUIRE(!system_->stopped());
      // Later, if no deadline of anybody comes first.
      const Time now = system_->now(), next = std::min(said->until, system_->next_event());
      if (next <= now + 1) continue;
      const Time later = std::min<Time>(next - 1, now + 1 + below(1u << below(31)));
      pass(later - now);
      CAPTURE(now);
      CAPTURE(later);
      if (system_->now() >= next) continue;  // cycles are longer than that
      for (size_t i = 0; i < registers.size(); ++i) {
        if (!others[i] || others[i]->until <= system_->now()) continue;
        CAPTURE(registers[i]);
        const std::optional<Steady> still = peripheral.steady(registers[i], 4);
        REQUIRE(still);
        REQUIRE(still->value == others[i]->value);
      }
      REQUIRE(peripheral.read(offset, 4) == said->value);
    }
  }

  const BoardSpec board_;
  Catalog types_ = catalog();
  std::minstd_rand random_;
  Partner out_;
  std::optional<System> system_;
  std::map<std::string, std::vector<std::pair<uint32_t, std::string>>> registers_;  // by peripheral
};

}  // namespace

namespace {

void check_words(std::initializer_list<const char*> boards, size_t at_least) {
  std::set<std::string> parts;
  for (const char* board : boards) {
    CAPTURE(board);
    Doubter doubter(board, 7);
    doubter.run(6'000);
    parts.merge(doubter.steady_parts);
  }
  std::string all;
  for (const std::string& part : parts) all += part + " ";
  MESSAGE(parts.size(), " parts with steady registers: ", all);
  CHECK(parts.size() >= at_least);
}

}  // namespace

TEST_CASE("loops: registers stay for as long as their models say") {
  check_words({"hifive1", "nrf52840dk", "nrf52dk", "nucleo_f401re", "nucleo_f429zi", "nucleo_f446re", "qemu_virt_riscv32",
               "rpi_pico", "stm32f4_disco"}, 65);
}

TEST_CASE("loops: registers of the small STM32 families stay for as long as their models say") {
  check_words({"nucleo_f072rb", "nucleo_f091rc", "nucleo_f103rb", "nucleo_f303re", "nucleo_l073rz", "nucleo_g071rb",
               "nucleo_g0b1re"}, 37);
}

TEST_CASE("loops: registers of the large STM32 families stay for as long as their models say") {
  check_words({"nucleo_f746zg", "nucleo_f767zi", "nucleo_g474re", "nucleo_h743zi", "nucleo_l432kc", "nucleo_l476rg",
               "nucleo_wb55rg"}, 43);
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

TEST_CASE("loops: a look at a register that its model remembers isn't left out") {
  Doubter f401("nucleo_f401re", 1);
  CHECK(!f401.steady_after("i2c1", {{"CR2", 42}, {"CCR", 210}, {"TRISE", 43}, {"CR1", 0x101}}, "SR1"));
  CHECK(f401.read("i2c1", "SR1") == 1);  // SB, which is cleared once SR1 was read
  CHECK(f401.steady("i2c1", "SR1"));
  CHECK(!f401.steady_after("usart2", {{"BRR", 0x16D}, {"CR1", 0x2008}}, "SR"));
  CHECK(f401.read("usart2", "SR") == 0xC0);
  CHECK(f401.steady("usart2", "SR"));

  Doubter l476("nucleo_l476rg", 1);
  CHECK(l476.steady_after("rcc", {{"CCIPR", 3u << 28}}, "CCIPR"));  // the ADCs' clock
  constexpr uint32_t kReady = 1u << 28;                            // ADVREGEN
  CHECK(!l476.steady_after("adc1", {{"CR", 0}, {"CR", kReady}, {"CR", kReady | 1}, {"JSQR", 0}, {"CR", kReady | 9}}, "JDR1"));
  CHECK(l476.steady("adc1", "ISR"));
  CHECK((l476.read("adc1", "ISR") & 0x20) != 0);  // JEOC
  l476.read("adc1", "JDR1");
  CHECK((l476.read("adc1", "ISR") & 0x20) == 0);

  Doubter pico("rpi_pico", 1);
  CHECK(!pico.steady("gpio", "INTR0"));
  pico.read("gpio", "INTR0");
  CHECK(pico.steady("gpio", "INTR0"));
  CHECK(!pico.steady("gpio", "INTR1"));
}

// The part has registers then, and what it was doing goes on later.
TEST_CASE("loops: a part whose own clock stands still shows what it was doing, whether loops are skipped or not") {
  Doubter f401("nucleo_f401re", 1);
  constexpr uint32_t kActive = 1u << 11;  // STA.CMDACT
  CHECK(f401.steady_after("rcc", {{"CR", 0x81}, {"PLLCFGR", 7u << 24 | 1u << 16 | 336 << 6 | 16}, {"CR", 0x0100'0081}}, "CR"));  // 48 MHz
  CHECK(f401.steady_after("sdio", {{"POWER", 3}, {"CLKCR", 1 << 8 | 0xFF}}, "STA"));
  f401.write("sdio", "CMD", 1u << 10 | 1u << 6 | 13);
  CHECK((f401.read("sdio", "STA") & kActive) != 0);
  f401.write("rcc", "CR", 0x81);
  CHECK((f401.read("sdio", "STA") & kActive) != 0);
  CHECK(f401.steady_value("sdio", "STA") == f401.read("sdio", "STA"));
}
