// Translated Arm code against the interpreter, on the programs whose results
// were recorded on QEMU.

#include <random>
#include <set>

#include "arm/boards.hpp"
#include "arm/thumb.hpp"
#include "translate.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr Time kCycle = 10;  // of plain_board()
constexpr Time kEver = 10'000'000'000;
constexpr Time kFirst = 1'000'000 * kCycle;  // to look at cycle by cycle

// The images are stripped.  Where code went other than to the next instruction
// something begins that can be taken for a function.
class Entries final : public InstructionObserver {
 public:
  void executed(uint32_t address, uint32_t next) override {
    const bool follows = next - address == 2 || next - address == 4;
    if (!follows) addresses_.insert(next);
  }
  Functions every(size_t nth) const {
    Functions some;
    for (size_t n = 0; const uint32_t address : addresses_) {
      if (n++ % nth == 0) some.push_back(address);
    }
    return some;
  }

 private:
  std::set<uint32_t> addresses_;
};

Entries entries_of(const BoardSpec& board, const ElfImage& image) {
  Entries entries;
  Console console;
  System system(board, image, console);
  system.core().observe(&entries);
  system.run(kEver);
  REQUIRE(system.stopped());
  return entries;
}

void check(const std::string& core, const std::string& name, size_t nth = 1) {
  CAPTURE(core);
  CAPTURE(name);
  const BoardSpec board = plain_board(core);
  ElfImage image = load_elf(arm_data(name + ".elf"));
  const Functions entries = entries_of(board, image).every(nth);
  image = with_functions(std::move(image), entries);
  for (const Time slice : {kEver, kCycle, 7 * kCycle, 100 * kCycle}) {
    CAPTURE(slice);
    Console console;
    System interpreted(board, image, console);
    TranslatedSystem<Console> translated(image, board);
    check_same(interpreted, translated.system, slice, slice == kCycle ? kFirst : kEver, 0);
    CHECK(translated.out.text == console.text);
    CHECK(translated.out.problem == console.problem);
    CHECK(translated.system.core().cycles() == interpreted.core().cycles());
  }
}

}  // namespace

TEST_CASE("translate: random Arm instructions are the same at any budget") {
  if (!can_translate()) return;
  // One in some blocks, to compile them in seconds.
  SUBCASE("Armv6-M") { check("m0", "m0", 8); }
  SUBCASE("Armv7-M") { check("m3", "m3", 8); }
  SUBCASE("Armv7E-M, single precision") { check("m4", "m4", 16); }
  SUBCASE("Armv7E-M, double precision") { check("m7", "m7", 16); }
  SUBCASE("Armv8-M Mainline") { check("m33", "m33", 16); }
}

TEST_CASE("translate: Arm exceptions, faults and protection come at the same instruction") {
  if (!can_translate()) return;
  check("m0", "exceptions-m0");
  check("m3", "exceptions-m3");
  check("m4", "exceptions-m4");
  check("m7", "exceptions-m7");
  check("m33", "exceptions-m33");
  check("m33", "trustzone-m33");
}

// Translated code finds most flags out only where it is left, which is where
// the cycles run out, and at slow, trapping and interrupted accesses.
class FlagLoops {
 public:
  // Loops, one a function, of random instructions that set, use and keep
  // flags, and overwrite the registers they came from.  Some mask interrupts,
  // which decides when the next one comes, or access memory exclusively.
  explicit FlagLoops(uint32_t seed) : random_(seed) {
    constexpr uint32_t kBase = Machine::kRam + 0x1000, kIrq = 3;
    for (MemorySpec& memory : machine_.board().memories) memory.size = 64 * 1024;  // snapshots are taken often
    machine_.at(3, Code().raw({0x9806, 0x3002, 0x9006}).give_back());  // skips the instruction that faulted
    machine_.at(16 + kIrq, Code().give_back());
    const uint32_t first = machine_.at(100, loop());
    functions = {first, machine_.at(101, loop()), machine_.at(102, loop()), machine_.at(103, loop())};
    Code start;
    start.poke(0xE000'E400, 0x80u << 24).poke(0xE000'E100, 1u << kIrq).set(4, kIrq).set(6, kBase).set(7, Probe::kBase);
    for (const uint32_t function : functions) start.set(3, function | 1).raw({0x4798});  // BLX r3
    const unsigned calls = 5 * 4;
    functions.push_back(machine_.at(1, start.back(calls)));
  }

  ElfImage image() { return with_functions(machine_.image(), functions); }
  Machine& machine() { return machine_; }
  Functions functions;

 private:
  uint32_t below(uint32_t end) { return random_() % end; }
  uint32_t low() { return below(4); }  // one of r0 to r3

  std::vector<uint16_t> instruction() {
    const uint32_t rd = low(), rn = low();
    switch (below(24)) {
      case 0: return {half(0xB662 | below(2) << 4)};                                // CPSIE or CPSID i
      case 1: return {0xF3EF, half(0x8000 | rd << 8 | (below(2) != 0 ? 17 : 5 + below(2) * 11))};  // MRS
      case 2: return {half(0xF380 | rn), half(0x8800 | (16 + below(3)))};           // MSR PRIMASK, BASEPRI, BASEPRI_MAX
      case 3: return {0xE856, half(0x0F00 | rd << 12 | below(4))};                  // LDREX
      case 4: return {half(0xE850 | rn), half(0x0F00 | rd << 12)};                  // from anywhere
      case 5: return {0xE846, half(rn << 12 | (rn + 1) % 4 << 8 | below(4))};       // STREX
      case 6: return {0xF3BF, 0x8F2F};                                              // CLREX
      default: return {short_instruction()};
    }
  }
  uint16_t short_instruction() {
    const uint32_t rd = low(), rn = low(), rm = low(), amount = below(32);
    switch (below(13)) {
      case 0: return half(0x1800 | below(2) << 9 | rm << 6 | rn << 3 | rd);         // ADDS, SUBS
      case 1: return half(0x1C00 | below(2) << 9 | below(8) << 6 | rn << 3 | rd);   // with a constant
      case 2: return half(0x3000 | below(2) << 11 | rd << 8 | below(256));
      case 3: return half(0x2800 | rd << 8 | below(256));                           // CMP
      case 4: return half(below(3) << 11 | amount << 6 | rm << 3 | rd);             // LSLS, LSRS, ASRS
      case 5:
      case 6: return half(0x4000 | below(16) << 6 | rm << 3 | rd);                  // register with register
      case 7: return half(0x2000 | rd << 8 | below(256));                           // MOVS
      case 8: return half(0x6000 | below(2) << 11 | below(8) << 6 | 6 << 3 | rd);   // memory
      case 9: return half(0x6000 | below(2) << 11 | 7 << 3 | rd);                   // a peripheral
      case 10: return half(0x6000 | 3 << 6 | 7 << 3 | 4);                           // which pulses an interrupt
      case 11: return half(0x6800 | rn << 3 | rd);                                  // anywhere: most of it faults
      default: return half(0xC000 | 6 << 8 | (1 + below(15)));                      // STM r6!
    }
  }
  static uint16_t half(size_t value) { return static_cast<uint16_t>(value); }

  Code loop() {
    Code code;
    code.raw({0xB570, half(0x2500 | (3 + below(20)))});  // PUSH {r4-r6, lr}; MOVS r5
    const size_t start = code.halfwords.size();
    for (unsigned n = 4 + below(24); n > 0; --n) {
      const std::vector<uint16_t> next = instruction();
      if (below(8) == 0) code.raw({half(0xD000 | below(14) << 8 | ((next.size() - 1) & 0xFF))});  // over it, if ...
      code.halfwords.insert(code.halfwords.end(), next.begin(), next.end());
    }
    const size_t length = code.halfwords.size() - start;
    code.raw({half(0x3D01), half(0xD100 | ((0u - length - 3) & 0xFF))});  // SUBS r5; BNE
    return code.raw({0xBD70});
  }

  std::minstd_rand random_;
  Machine machine_{"m4"};
};

TEST_CASE("translate: Arm flags are right wherever translated code is left") {
  if (!can_translate()) return;
  for (uint32_t seed = 1; seed <= 6; ++seed) {
    CAPTURE(seed);
    FlagLoops loops(seed);
    const ElfImage image = loops.image();
    for (const Time slice : {Time{1}, Time{7}, Time{23}, Time{100}, Time{1'000}}) {
      CAPTURE(slice);
      Console console;
      System interpreted(loops.machine().board(), image, console, 0, loops.machine().types());
      TranslatedSystem<Console> translated(image, loops.machine().board(), loops.machine().types());
      check_same(interpreted, translated.system, slice, 20'000 + slice * 2'000, 500);
    }
  }
}

TEST_CASE("translate: FreeRTOS on a Cortex-M4 is the same at any budget") {
  if (!can_translate()) return;
  check("m4", "freertos");
  check("m4", "freertos-tickless");
}

TEST_CASE("translate: Arm breakpoints, watchpoints, observers and snapshots") {
  if (!can_translate()) return;
  const BoardSpec board = plain_board("m4");
  ElfImage image = load_elf(arm_data("freertos.elf"));
  const Functions entries = entries_of(board, image).every(1);
  image = with_functions(std::move(image), entries);
  Console console;
  System interpreted(board, image, console);
  TranslatedSystem<Console> translated(image, board);
  const std::vector<System*> both = {&interpreted, &translated.system};
  // Until both have stopped so often, or for so long.
  const auto run_both = [&](Time duration, int most_stops = 200) {
    const Time end = interpreted.now() + duration;
    for (int stops = 0; interpreted.now() < end && stops < most_stops; ++stops) {
      const System::Stop stop = interpreted.run(end);
      REQUIRE(translated.system.run(end) == stop);
      REQUIRE(translated.system.core().at_breakpoint() == interpreted.core().at_breakpoint());
      REQUIRE(translated.system.core().watch_hit() == interpreted.core().watch_hit());
      REQUIRE(translated.system.core().cycles() == interpreted.core().cycles());
      REQUIRE(translated.system.core().pc() == interpreted.core().pc());
    }
    REQUIRE(state_of(translated.system) == state_of(interpreted));
  };
  constexpr Time kMillisecond = 1'000'000;
  run_both(5 * kMillisecond);
  for (size_t n = 0; n < entries.size(); n += 7) {
    for (System* system : both) system->core().set_breakpoint(entries[n], true);
  }
  run_both(5 * kMillisecond);
  for (size_t n = 0; n < entries.size(); n += 7) {
    for (System* system : both) system->core().set_breakpoint(entries[n], false);
  }
  run_both(5 * kMillisecond);

  const uint32_t stack = static_cast<uint32_t>(interpreted.core().read_register(13)) - 16;
  for (const Core::Watch kind : {Core::Watch::Write, Core::Watch::Read}) {
    for (System* system : both) REQUIRE(system->core().set_watchpoint(stack, 8, kind, true));
    run_both(5 * kMillisecond);
    for (System* system : both) REQUIRE(system->core().set_watchpoint(stack, 8, kind, false));
  }
  run_both(5 * kMillisecond);
  // Constants among the code, which translated functions contain.
  for (System* system : both) REQUIRE(system->core().set_watchpoint(entries[1] & ~4095u, 4096, Core::Watch::Read, true));
  run_both(5 * kMillisecond);
  CHECK(interpreted.core().watch_hit());
  for (System* system : both) system->core().set_watchpoint(entries[1] & ~4095u, 4096, Core::Watch::Read, false);
  run_both(5 * kMillisecond);

  struct Observer final : InstructionObserver {
    void executed(uint32_t pc, uint32_t next) override { all.push_back(uint64_t{pc} << 32 | next); }
    std::vector<uint64_t> all;
  } first, second;
  REQUIRE(interpreted.core().observe(&first));
  REQUIRE(translated.system.core().observe(&second));
  run_both(kMillisecond / 2);
  CHECK(first.all.size() > 1'000);
  CHECK(first.all == second.all);
  for (System* system : both) system->core().observe(nullptr);
  run_both(5 * kMillisecond);

  // Each goes on from the other's snapshot.
  const std::vector<uint8_t> snapshot = interpreted.save();
  interpreted.restore(translated.system.save());
  translated.system.restore(snapshot);
  run_both(20 * kMillisecond);
}
