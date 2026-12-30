// What the comparisons with QEMU can't show: time to the cycle, interrupt
// lines, debugging, code that changes, snapshots, and what is refused.

#include <doctest/doctest.h>

#include "arm/thumb.hpp"
#include "costar/target/arm/stellaris.hpp"
#include "translate.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kSystControl = 0xE000'E010, kSystReload = 0xE000'E014, kSystCurrent = 0xE000'E018;
constexpr uint32_t kIser = 0xE000'E100, kIcpr = 0xE000'E280, kIspr = 0xE000'E200, kIpr = 0xE000'E400;
constexpr uint32_t kIcsr = 0xE000'ED04, kScr = 0xE000'ED10, kCcr = 0xE000'ED14, kShcsr = 0xE000'ED24;
constexpr uint32_t kDemcr = 0xE000'EDFC, kDwtControl = 0xE000'1000, kCycleCount = 0xE000'1004, kDwtLock = 0xE000'1FB0;
constexpr uint32_t kCpacr = 0xE000'ED88;

using Reports = std::vector<Probe::Report>;
using Values = std::vector<uint32_t>;

size_t register_index(Core& core, std::string_view name) {
  const auto& registers = core.registers();
  const auto found = std::ranges::find(registers, name, &Core::Register::name);
  REQUIRE(found != registers.end());
  return static_cast<size_t>(found - registers.begin());
}
uint64_t value_of(Core& core, std::string_view name) { return core.read_register(register_index(core, name)); }

}  // namespace

// ── Time ──────────────────────────────────────────────────────────────

TEST_CASE("arm: SysTick interrupts every RELOAD + 1 cycles, in any slices") {
  Reports whole;
  for (const Time slice : {0, 1, 7, 100}) {
    CAPTURE(slice);
    Machine m("m3");
    m.at(1, Code().poke(kSystReload, 99).poke(kSystCurrent, 0).poke(kSystControl, 7).stay());
    m.at(15, Machine::report_number());
    m.start();
    m.run(100'000, slice);
    const Reports& reports = m.reports();
    REQUIRE(reports.size() > 900);
    // Enabled by instruction 15 (cycle 14): the tick after that loads 99, 0 is
    // reached 99 later.  The handler reports in its fourth instruction.
    CHECK(reports.front() == Probe::Report{14 + 1 + 99 + 3, 15});
    for (size_t n = 1; n < reports.size(); ++n) REQUIRE(reports[n].at - reports[n - 1].at == 100);
    if (slice == 0) whole = reports;
    CHECK(reports == whole);
  }
}

TEST_CASE("arm: SysTick counts down one an instruction, and COUNTFLAG is cleared by reading it") {
  Machine m("m4");
  m.at(1, Code().poke(kSystReload, 19).set(2, kSystControl).set(3, Probe::kReport)
              .poke(kSystCurrent, 0).raw({0x2005}).store(0, 2)       // enable: core clock, no interrupt
              .load(4, 2, 8).load(5, 2, 8).nops(4).load(6, 2, 8)     // the count, thrice
              .nops(20).load(7, 2).load(0, 2)                        // the flag, twice
              .store(4, 3).store(5, 3).store(6, 3).store(7, 3).store(0, 3).stay());
  m.start();
  m.run(1000);
  CHECK(m.values() == Values{19, 18, 13, 0x1'0005, 0x5});
}

TEST_CASE("arm: a SysTick handler that is too slow loses ticks, and time goes on") {
  Machine m("m3");
  m.at(1, Code().poke(kSystReload, 9).poke(kSystCurrent, 0).poke(kSystControl, 7).stay());
  m.at(15, Code().ipsr(0).set(1, Probe::kReport).store(0, 1).nops(20).give_back());
  m.start();
  m.run(10'000);
  const Reports& reports = m.reports();
  REQUIRE(reports.size() > 100);
  // 25 instructions: back to back, as one tick is always waiting.
  CHECK(reports[50].at - reports[49].at == 25);
}

TEST_CASE("arm: DWT counts cycles once enabled, and through sleep") {
  Machine m("m7");
  m.at(1, Code().set(4, kDwtControl).set(5, Probe::kReport).poke(kDemcr, 1 << 24).poke(kDwtLock, 0xC5AC'CE55)
              .load(0, 4, 4).raw({0x2101}).store(1, 4).load(1, 4, 4).nops(10).load(2, 4, 4)
              .store(0, 5).store(1, 5).store(2, 5)
              .poke(kSystReload, 999).poke(kSystCurrent, 0).poke(kSystControl, 7).load(6, 4, 4).wait_for_interrupt()
              .load(7, 4, 4).store(6, 5).store(7, 5).stay());
  m.at(15, Code().give_back());
  m.start();
  m.run(1500);
  const Values values = m.values();
  REQUIRE(values.size() == 5);
  CHECK(values[0] == 0);
  CHECK(values[2] - values[1] == 11);
  CHECK(values[4] - values[3] == 1000);  // 999 ticks and the handler
}

TEST_CASE("arm: an interrupt is taken at the exact cycle its line rises") {
  Reports whole;
  for (const Time slice : {0, 1, 7, 100}) {
    CAPTURE(slice);
    Machine m("m3");
    m.at(1, Code().poke(kIser, 1 << 3).poke(Probe::kRaiseLater, 3u << 24 | 500).stay());
    m.at(16 + 3, Code().ipsr(0).set(1, Probe::kReport).store(0, 1).poke(Probe::kLower, 3).give_back());
    m.start();
    m.run(2000, slice);
    // The store to kRaiseLater is instruction 10: cycle 9.
    CHECK(m.reports() == Reports{{9 + 500 + 3, 16 + 3}});
  }
}

TEST_CASE("arm: WFI sleeps until SysTick or a line, and a sleeping system knows when") {
  Machine m("m4");
  m.at(1, Code().poke(kSystReload, 9'999).poke(kSystCurrent, 0).poke(kSystControl, 7).wait_for_interrupt().back(1));
  m.at(15, Machine::report_number());
  System& system = m.start();
  m.run(1000);
  CHECK(system.now() == 1000);
  CHECK(system.core().idle_cycles() == 15 + 9'999 - 1000);
  CHECK(system.next_event() == 15 + 9'999);
  m.run(50'000);
  const Reports& reports = m.reports();
  REQUIRE(reports.size() == 5 - 1);
  for (size_t n = 0; n < reports.size(); ++n) CHECK(reports[n].at == 15 + 9'999 + static_cast<Time>(n) * 10'000 + 3);
}

TEST_CASE("arm: WFI with PRIMASK set wakes without taking the interrupt") {
  Machine m("m0");
  // LDR from literals, as there is no MOVW: r1 = kIser, r2 = kRaiseLater, r3 = 0x100, r4 = kReport.
  m.at(1, Code().disable_interrupts().raw({0x4907, 0x4A07, 0x4B08, 0x4C08, 0x2001, 0x6008, 0x6013}).wait_for_interrupt()
              .raw({0x2007, 0x6020}).enable_interrupts().raw({0x2008, 0x6020}).stay().nops(1)
              .raw({0xE100, 0xE000, 0x0010, 0x4000, 0x0100, 0x0000, 0x0000, 0x4000}));
  m.at(16, Code().raw({0x2609}).store(6, 4).raw({0x2600}).store(6, 4, 8).give_back());  // report 9, lower line 0
  m.start();
  m.run(1000);
  REQUIRE(m.values().size() == 3);
  CHECK(m.values() == Values{7, 9, 8});
  CHECK(m.reports()[0].at == 7 + 0x100 + 1);  // slept from cycle 9 to 7 + 0x100
}

TEST_CASE("arm: WFE waits for an event, SEV is one") {
  Machine m("m3");
  m.at(1, Code().set(4, Probe::kReport).raw({0xBF40}).raw({0xBF20}).store(4, 4).raw({0xBF20}).store(4, 4).stay());
  System& system = m.start();
  m.run(1000);
  CHECK(m.reports().size() == 1);
  CHECK(system.next_event() == kNever);
}

TEST_CASE("arm: SLEEPONEXIT goes back to sleep instead of Thread mode") {
  Machine m("m3");
  m.at(1, Code().poke(kIser, 1).poke(kScr, 2).poke(Probe::kRaiseLater, 100).wait_for_interrupt()
              .poke(Probe::kReport, 1).stay());
  m.at(16, Code().poke(Probe::kReport, 2).poke(Probe::kLower, 0).give_back());
  System& system = m.start();
  m.run(1000);
  CHECK(m.values() == Values{2});
  CHECK(system.next_event() == kNever);
}

// ── Interrupt lines ───────────────────────────────────────────────────

TEST_CASE("arm: a line that stays high interrupts again, a pulse once") {
  Machine m("m3");
  m.at(1, Code().poke(kIser, 1 << 5 | 1 << 6).poke(Probe::kPulse, 6).poke(Probe::kRaise, 5).stay());
  m.at(16 + 6, Machine::report_number());
  // Lowers the line when it has run three times.
  m.at(16 + 5, Code().ipsr(0).set(1, Probe::kReport).store(0, 1).load(2, 1).raw({0x2A04, 0xD100}).raw({0xE000})
                   .give_back().raw({0x2005}).store(0, 1, 8).give_back());
  m.start();
  m.run(1000);
  CHECK(m.values() == Values{22, 21, 21, 21});
}

TEST_CASE("arm: a line that stays high lets one of the same priority run, not a less urgent one") {
  for (const auto& [core, other] : {std::pair{"m3", 0x40u}, {"m3", 0x60u}, {"m33", 0x40u}, {"m33", 0x60u}}) {
    CAPTURE(std::string(core));
    CAPTURE(other);
    Machine m(core);
    m.at(1, Code().disable_interrupts().poke(kIser, 3).poke(kIpr, other << 8 | 0x40).poke(Probe::kRaise, 0)
                .poke(Probe::kRaise, 1).enable_interrupts().stay());
    m.at(16, Machine::report_number());
    m.at(17, Machine::report_number());
    m.start();
    m.run(100);
    REQUIRE(m.values().size() > 4);
    const bool equal = other == 0x40;
    for (size_t i = 0; i < 4; ++i) CHECK(m.values()[i] == (equal && i % 2 == 1 ? 17 : 16));
  }
}

TEST_CASE("arm: a pulse while its handler runs makes it run once more") {
  Machine m("m3");
  m.at(1, Code().poke(kIser, 1).poke(Probe::kPulse, 0).stay());
  // The first time: three more pulses, which are one.
  m.at(16, Code().ipsr(0).set(1, Probe::kReport).load(2, 1).store(0, 1).raw({0x2A00, 0xD103, 0x2000})
               .store(0, 1, 12).store(0, 1, 12).store(0, 1, 12).give_back());
  m.start();
  m.run(1000);
  CHECK(m.values() == Values{16, 16});
}

TEST_CASE("arm: clearing the pending bit of a line that is high has no effect") {
  for (const bool high : {true, false}) {
    Machine m("m4");
    m.at(1, Code().poke(high ? Probe::kRaise : Probe::kPulse, 2).poke(kIcpr, 1 << 2).set(2, kIspr).load(3, 2)
                .set(1, Probe::kReport).store(3, 1).stay());
    m.start();
    m.run(1000);
    CHECK(m.values() == Values{high ? 4u : 0u});
  }
}

TEST_CASE("arm: 480 lines, each with its priority") {
  Machine m("m33");
  m.board().core.irq_lines = 480;
  m.at(1, Code().disable_interrupts().poke(kIser + 4 * 14, 0xC000'0000).poke(kIser + 4 * 7, 1).poke(kIpr + 476, 0x40600000)
              .poke(kIpr + 224, 0x50).poke(Probe::kPulse, 478).poke(Probe::kPulse, 224).poke(Probe::kPulse, 479)
              .enable_interrupts().stay());
  for (const unsigned line : {224u, 478u, 479u}) m.at(16 + line, Machine::report_number());
  m.start();
  m.run(1000);
  // By priority: 0x40, 0x50, 0x60; one after the other without a return in
  // between, 5 instructions each and none of Thread mode's.
  CHECK(m.values() == Values{16 + 479, 16 + 224, 16 + 478});
  CHECK(m.reports()[1].at - m.reports()[0].at == 5);
  CHECK(m.reports()[2].at - m.reports()[1].at == 5);
}

TEST_CASE("arm: a more urgent line interrupts a handler, an equal one waits") {
  for (const uint32_t other : {0x20u, 0x40u}) {
    CAPTURE(other);
    Machine m("m3");
    m.at(1, Code().poke(kIser, 3).poke(kIpr, other << 8 | 0x40).poke(Probe::kPulse, 0).stay());
    m.at(16, Code().poke(Probe::kReport, 1).poke(Probe::kPulse, 1).poke(Probe::kReport, 2).give_back());
    m.at(17, Code().poke(Probe::kReport, 3).give_back());
    m.start();
    m.run(1000);
    CHECK(m.values() == (other == 0x20 ? Values{1, 3, 2} : Values{1, 2, 3}));
  }
}

TEST_CASE("arm: a line the core doesn't have is refused") {
  Machine m("m3");
  m.board().core.irq_lines = 32;
  m.at(1, Code().poke(Probe::kRaise, 32).stay());
  m.start();
  m.run(100);
  CHECK(m.system().stopped());
  CHECK(m.console.problem.find("interrupt line 32: the cortex-m3 has 32") != std::string::npos);
}

// ── Faults ────────────────────────────────────────────────────────────

TEST_CASE("arm: a fault in HardFault locks up, with a message that says where") {
  Machine m("m3");
  m.at(1, Code().raw({0xDE00}));                     // UDF
  const uint32_t handler = m.at(3, Code().nops(1).raw({0xDE00}));
  m.start();
  m.run(1000);
  CHECK(m.system().stopped());
  CHECK(m.system().status() == 1);
  CAPTURE(m.console.problem);
  CHECK(m.console.problem.find("lockup") != std::string::npos);
  CHECK(m.console.problem.find(std::format("pc 0x{:08x}, in the handler of exception 3", handler + 2)) != std::string::npos);
}

TEST_CASE("arm: a fault is told as its handler is entered, with its place and cause") {
  // `enabled`: SHCSR.  The handler stays there without a word.
  const auto faults = [](const std::string& core, const Code& code, uint32_t enabled = 0) {
    Machine m(core);
    const uint32_t start = m.at(1, Code().poke(kShcsr, enabled).then(code).stay());
    for (const unsigned number : {3, 4, 5, 6}) m.at(number, Code().stay());
    m.start();
    m.run(1000);
    CHECK(!m.system().stopped());
    CHECK(m.console.problem == "");
    REQUIRE(m.console.faults.size() == 1);
    CHECK(m.console.faults[0].find(std::format(" at pc 0x{:08x}, lr 0xffffffff, in Thread mode: ",
                                               start + 2 * (10 - 1) + 2 * code.halfwords.size() - 2)) != std::string::npos);
    return m.console.faults[0];
  };
  const auto has = [](const std::string& text, std::string_view part) {
    CAPTURE(text);
    CHECK(text.find(part) != std::string::npos);
  };
  const Code load = Code().set(0, 0x7000'6080).load(1, 0);
  const std::string own = faults("m4", load, 1 << 17), escalated = faults("m4", load);
  has(own, "fault: BusFault at");
  has(own, "data access to 0x70006080");
  CHECK(own.find("HardFault") == std::string::npos);
  has(escalated, "data access to 0x70006080; taken as HardFault");
  has(faults("m3", Code().raw({0xDE00})), "fault: UsageFault at");
  has(faults("m3", Code().raw({0xDE00})), "undefined instruction");
  has(faults("m3", Code().raw({0xB672, 0xDF00})), "fault: SVCall at");
}

TEST_CASE("arm: faults that firmware recovers from are told once for each place, and not without end") {
  // The handler skips the instruction, and each turn has as many UDFs.
  const auto run = [](unsigned places, Time slice) {
    Machine m("m3");
    Code code;
    for (unsigned n = 0; n < places; ++n) code.raw({0xDE00});
    m.at(1, code.back(places));
    m.at(3, Code().raw({0x9806, 0x3002, 0x9006}).give_back());  // the stacked PC += 2
    m.start();
    m.run(20'000, slice);
    CHECK(!m.system().stopped());
    CHECK(m.console.problem == "");
    return m.console.faults;
  };
  CHECK(run(2, 0).size() == 2);
  CHECK(run(2, 7) == run(2, 0));
  const auto many = run(20, 0);
  REQUIRE(many.size() == 8);
  CHECK(many[6].find("not reported") == std::string::npos);
  CHECK(many[7].find("faults at further places are not reported") != std::string::npos);
}

TEST_CASE("arm: resets and snapshots don't tell of a fault again") {
  Machine m("m3");
  m.at(1, Code().raw({0xDE00}));
  m.at(3, Code().poke(0xE000'ED0C, 0x05FA'0004).stay());  // SYSRESETREQ
  System& system = m.start();
  m.run(500);
  const auto saved = system.save();
  m.run(1000);
  system.restore(saved);
  m.run(2000);
  CHECK(m.console.faults.size() == 1);
  CHECK(m.console.problem == "");
}

TEST_CASE("arm: exceptions that aren't faults, BKPT and the end of a program are no faults") {
  Machine m("m3");
  m.at(1, Code().raw({0xDF00}).poke(kIcsr, 1u << 31).poke(kIcsr, 1 << 28).nops(4).raw({0xBE00}));  // SVC, NMI, PendSV
  for (const unsigned number : {2, 11, 14}) m.at(number, Machine::report_number());
  m.at(3, Code().finish());
  m.start();
  m.run(1000);
  CHECK(m.values() == Values{11, 2, 14});
  CHECK(m.system().status() == 0);
  CHECK(m.console.problem == "");
  CHECK(m.console.faults.empty());
}

TEST_CASE("arm: an initial stack pointer outside RAM is a warning") {
  const auto problem = [](uint32_t stack, bool resets = false) {
    Machine m("m3");
    m.at(1, resets ? Code().poke(0xE000'ED0C, 0x05FA'0004).stay() : Code().stay());
    System& system = m.start();
    system.bus().load(0, std::array<uint8_t, 4>{static_cast<uint8_t>(stack), static_cast<uint8_t>(stack >> 8),
                                               static_cast<uint8_t>(stack >> 16), static_cast<uint8_t>(stack >> 24)});
    m.console.problem.clear();
    system.reset();
    m.run(1000);
    CHECK(!system.stopped());
    CHECK(m.console.faults.empty());
    return m.console.problem;
  };
  constexpr uint32_t kEnd = Machine::kRam + (4 << 20);
  CHECK(problem(kEnd) == "");  // full descending: the first word is below it
  CHECK(problem(Machine::kRam + 4) == "");
  CHECK(problem(0) == "");  // the code sets it
  for (const uint32_t stack : {kEnd + 4, kEnd + 0x1'0000, Machine::kRam}) {
    const std::string text = problem(stack);
    CAPTURE(text);
    CHECK(text.starts_with(std::format("warning={:x} ", stack)));
    CHECK(text.find(std::format("the initial stack pointer, 0x{:08x}, isn't in or at the end of RAM", stack)) != std::string::npos);
    CHECK(problem(stack, true) == text);  // once, whatever the resets
  }
}

TEST_CASE("arm: a blank vector table is only a lockup") {
  Machine m("m3");
  System& system = m.start();
  system.bus().load(0, std::vector<uint8_t>(64, 0xFF));
  system.reset();
  m.run(1000);
  CHECK(system.stopped());
  CHECK(m.console.problem.starts_with("lockup="));
  CHECK(m.console.problem.find("stack pointer") == std::string::npos);
  CHECK(m.console.faults.empty());
}

TEST_CASE("arm: BFHFNMIGN lets a HardFault handler probe addresses") {
  Machine m("m4");
  m.at(1, Code().poke(kCcr, 0x300).raw({0xDE00}));
  m.at(3, Code().set(0, 0xA000'0000).load(1, 0).set(2, 0xE000'ED28).load(3, 2).load(4, 2, 0x10)
              .set(1, Probe::kReport).store(3, 1).store(4, 1).stay());
  m.start();
  m.run(1000);
  // UNDEFINSTR, and BFARVALID with PRECISERR.
  CHECK(m.values() == Values{0x0001'8200, 0xA000'0000});
  CHECK(!m.system().stopped());
}

TEST_CASE("arm: an access to Secure memory from the Non-secure state records its address") {
  // Bit 28 of an address says Secure; without it the same memory is Non-secure.
  Machine m("m33");
  m.at(1, Code().poke(0xE000'EDD0, 2)                              // SAU_CTRL.ALLNS
              .poke(kShcsr, 1 << 19)                               // SecureFault enabled
              .set(0, 0x2800'2000).raw({0xF380, 0x8888})           // MSR MSP_NS, r0
              .set(0, 0x4000).raw({0x4784}).stay());               // BLXNS r0
  m.at(7, Code().set(2, 0xE000'EDE4).load(3, 2).load(4, 2, 4).set(1, Probe::kReport).store(3, 1).store(4, 1).stay());
  Code non_secure = Code().set(0, 0x3800'0010).load(1, 0).stay();
  System& system = m.start();
  for (size_t n = 0; n < non_secure.halfwords.size(); ++n) {
    system.bus().write(0x1000'4000 + 2 * static_cast<uint32_t>(n), 2, non_secure.halfwords[n]);
  }
  m.run(1000);
  // AUVIOL and SFARVALID.
  CHECK(m.values() == Values{0x48, 0x3800'0010});
}

TEST_CASE("arm: firmware can reset the chip") {
  Machine m("m3");
  // Counts its starts in memory, which a reset keeps.
  m.at(1, Code().set(2, Machine::kRam).load(3, 2).raw({0x3301}).store(3, 2).set(1, Probe::kReport).store(3, 1)
              .raw({0x2B03, 0xD008}).poke(0xE000'ED0C, 0x05FA'0004).stay());
  m.start();
  m.run(1000);
  CHECK(m.values() == Values{1, 2, 3});
}

// ── The Cortex-M7's caches and TCMs ───────────────────────────────────

TEST_CASE("arm: a Cortex-M7 tells the size of its caches and TCMs, and its floating point") {
  const auto identify = [](const Params& params) {
    Machine m("m7");
    for (const auto& [name, value] : params) m.board().core.params[name] = value;
    Code code = Code().set(5, Probe::kReport).poke(0xE000'ED84, 1);  // CSSELR: instructions
    const auto report = [&](uint32_t address) { code.set(4, address).load(0, 4).store(0, 5); };
    report(0xE000'ED80), code.poke(0xE000'ED84, 0), report(0xE000'ED80);  // CCSIDR
    // CPUID, CLIDR, CTR, MVFR0 to 2, ITCMCR, DTCMCR, AHBPCR, CACR
    for (const uint32_t reg : {0xD00, 0xD78, 0xD7C, 0xF40, 0xF44, 0xF48, 0xF90, 0xF94, 0xF98, 0xF9C}) report(0xE000'E000 + reg);
    m.at(1, code.stay());
    m.start();
    m.run(1000);
    CHECK(m.console.problem == "");
    return m.values();
  };
  // The STM32H743's, and the STM32F746's.
  CHECK(identify({{"cpuid", int64_t{0x411F'C271}}, {"itcm_kb", int64_t{64}}, {"dtcm_kb", int64_t{128}}}) ==
        Values{0xF01F'E009, 0xF00F'E019, 0x411F'C271, 0x0900'0003, 0x8303'C003, 0x1011'0221, 0x1200'0011, 0x40, 0x39, 0x41, 9, 0});
  CHECK(identify({{"cpuid", int64_t{0x410F'C271}}, {"fpu", std::string("sp")}, {"icache_kb", int64_t{4}},
                  {"dcache_kb", int64_t{4}}, {"itcm_kb", int64_t{16}}, {"dtcm_kb", int64_t{64}}}) ==
        Values{0xF007'E009, 0xF003'E019, 0x410F'C271, 0x0900'0003, 0x8303'C003, 0x1011'0021, 0x1100'0011, 0x40, 0x29, 0x39, 9, 0});
}

TEST_CASE("arm: a Cortex-M7 with single precision has no double precision") {
  const auto run = [](const char* fpu) {
    Machine m("m7");
    m.board().core.params["fpu"] = std::string(fpu);
    m.at(6, Machine::report_number());
    m.at(3, Machine::report_number());
    m.at(1, Code().poke(kCpacr, 0xF << 20).poke(kShcsr, 7 << 16).set(5, Probe::kReport)
                .raw({0xEE30, 0x0A20, 0xFEB8, 0x0A40})    // VADD.F32 s0, s0, s1; VRINTA.F32 s0, s0
                .store(5, 5).raw({0xEE30, 0x0B01}).stay());  // VADD.F64 d0, d0, d1
    m.start();
    m.run(40);
    return m.values();
  };
  CHECK(run("dp") == Values{Probe::kReport});
  const Values single = run("sp");
  REQUIRE(single.size() >= 2);
  CHECK(single[0] == Probe::kReport);
  CHECK(single[1] == 6);
}

TEST_CASE("arm: a Cortex-M7's cycle counter can't be written before it is unlocked") {
  Machine m("m7");
  m.at(1, Code().set(5, Probe::kReport).poke(kDemcr, 1 << 24).poke(kDwtControl, 1).set(4, kDwtControl).load(0, 4).store(0, 5)
              .load(0, 4, 4).store(0, 5).poke(kDwtLock, 0xC5AC'CE55).poke(kDwtControl, 1).load(0, 4).store(0, 5).stay());
  m.start();
  m.run(1000);
  const Values values = m.values();
  REQUIRE(values.size() == 3);
  CHECK(values[1] == 0);
  CHECK((values[0] & 1) == 0);
  CHECK((values[2] & 1) == 1);
  CHECK(m.console.problem.find("LAR") != std::string::npos);
}

TEST_CASE("arm: memory shared with DMA through the Cortex-M7's data cache is checked, if asked for") {
  constexpr uint32_t kBuffer = 0x2000'1000, kCleanLine = 0xE000'EF68, kInvalidateLine = 0xE000'EF5C;
  const Code cache_on = Code().poke(0xE000'ED14, 0x5'0200);
  const auto problem = [](const Code& code, bool check = true, uint32_t dtcm_kb = 0) {
    Machine m("m7");
    m.board().core.params["cache_check"] = check;
    m.board().core.params["dtcm_kb"] = int64_t{dtcm_kb};
    m.at(1, code);
    m.start();
    m.run(5000);
    const std::string whole = m.console.problem;
    Machine sliced("m7");
    sliced.board().core.params = m.board().core.params;
    sliced.at(1, code);
    sliced.start();
    sliced.run(5000, 3);
    CHECK(sliced.console.problem == whole);
    CHECK(sliced.values() == m.values());
    return whole;
  };
  const auto with = [&](const Code& code) { return Code(cache_on).then(code).stay(); };

  // What the core wrote and DMA reads.
  const Code send = Code().poke(kBuffer + 4, 7).poke(Probe::kDmaRead, kBuffer + 4);
  CHECK(problem(with(send)).find("DMA reads 0x20001004") != std::string::npos);
  CHECK(problem(with(send), false) == "");
  CHECK(problem(with(send), true, 64) == "");                // in DTCM
  CHECK(problem(Code(send).stay()) == "");                   // the cache is off
  CHECK(problem(with(Code().poke(kBuffer + 8, 7).poke(Probe::kDmaRead, kBuffer + 4))) == "");  // other bytes of the line
  CHECK(problem(with(Code().poke(kBuffer + 4, 7).poke(kCleanLine, kBuffer).poke(Probe::kDmaRead, kBuffer + 4))) == "");
  // By set and way: 4 ways of set 0 (0x1000 / 32 is a multiple of the 128 sets).
  Code all_ways = Code().poke(kBuffer + 4, 7);
  for (uint32_t way = 0; way < 3; ++way) all_ways.poke(0xE000'EF6C, way << 30);
  CHECK(problem(with(Code(all_ways).poke(Probe::kDmaRead, kBuffer + 4))).find("DMA reads") != std::string::npos);
  CHECK(problem(with(Code(all_ways).poke(0xE000'EF6C, 3u << 30).poke(Probe::kDmaRead, kBuffer + 4))) == "");

  // What DMA wrote and the core reads.
  const Code look = Code().set(2, kBuffer).load(3, 2, 4);
  CHECK(problem(with(Code(look).poke(Probe::kDmaWrite, kBuffer + 4).then(look))).find("the core reads 0x20001004") !=
        std::string::npos);
  CHECK(problem(with(Code().poke(Probe::kDmaWrite, kBuffer + 4).then(look))) == "");
  CHECK(problem(with(Code(look).poke(Probe::kDmaWrite, kBuffer + 4).poke(kInvalidateLine, kBuffer).then(look))) == "");
  // A variable that shares a line with the buffer.
  CHECK(problem(with(Code().poke(kBuffer + 28, 1).poke(Probe::kDmaWrite, kBuffer + 4))).find("in a line that the core wrote") !=
        std::string::npos);

  // An MPU region decides: 0x20001000, 256 bytes, all access.
  const auto region = [&](uint32_t attributes) {
    return Code().poke(0xE000'ED9C, kBuffer | 0x10).poke(0xE000'EDA0, 0x0300'000F | attributes << 16).poke(0xE000'ED94, 5);
  };
  CHECK(problem(with(region(0x08).then(send))) == "");      // TEX = 1: not cached
  CHECK(problem(with(region(0x02).then(send))) == "");      // written through
  CHECK(problem(with(region(0x0F).then(send))) == "");      // shared
  CHECK(problem(with(region(0x0B).then(send))).find("DMA reads") != std::string::npos);
}

namespace {

// Programs that use memory first, then change what the data cache holds of it, and
// then share it with DMA; and what has to be said of each.
struct LateCache {
  std::string name;
  Code code;
  std::string said;  // "": nothing
};

// Each calls functions of CheckedMachine, so often that translated code is used: before and
// after the change.
constexpr uint32_t kBuffer = 0x2000'1000, kTouch = 0x1400, kSend = 0x1800, kReceive = 0x1C00;
constexpr uint32_t kConstantInRam = 0x2000'2000;

Code call(uint32_t function, unsigned times = 1) {
  Code code;
  for (unsigned n = 0; n < times; ++n) code.set(3, function | 1).raw({0x4798});  // BLX r3
  return code;
}

Code in_order(std::initializer_list<Code> parts) {
  Code code;
  for (const Code& part : parts) code.then(part);
  return code.stay();
}

std::vector<LateCache> late_caches() {
  constexpr uint32_t kMpuControl = 0xE000'ED94, kCacr = 0xE000'EF9C;
  const Code cache_on = Code().poke(kCcr, 0x5'0200), cache_off = Code().poke(kCcr, 0x4'0200);
  const Code mpu_on = Code().poke(kMpuControl, 5), mpu_off = Code().poke(kMpuControl, 0);
  // 0x20001000, 256 bytes, all access; the default memory map for the rest.
  const auto region = [&](uint32_t attributes) {
    return Code().poke(0xE000'ED9C, kBuffer | 0x10).poke(0xE000'EDA0, 0x0300'000F | attributes << 16).then(mpu_on);
  };
  const Code written_back = region(0x0B), shared = region(0x0F);
  const Code touch = call(kTouch, 12), send = call(kSend), receive = call(kReceive);
  const std::string sent = "DMA reads 0x20001004", received = "the core reads 0x20001004";
  return {
      {"write, cache on", in_order({touch, cache_on, touch, send}), sent},
      {"read, cache on", in_order({touch, cache_on, touch, receive}), received},
      {"MPU, cache on", in_order({written_back, touch, cache_on, touch, send}), sent},
      {"MPU, cache on, MPU off and on", in_order({written_back, touch, cache_on, mpu_off, mpu_on, touch, send}), sent},
      {"MPU on, cache on, MPU off", in_order({touch, written_back, cache_on, mpu_off, touch, send}), sent},
      {"cache on, off and on", in_order({cache_on, cache_off, touch, cache_on, touch, send}), sent},
      {"shared, then cached by CACR.SIWT", in_order({shared, cache_on, touch, Code().poke(kCacr, 1), touch, receive}), received},
      {"cache on, off", in_order({cache_on, touch, cache_off, touch, send}), ""},
      {"a constant in the line of a buffer",
       in_order({cache_on, touch, call(kConstantInRam), Code().poke(Probe::kDmaWrite, kConstantInRam + 12)
                                                            .set(2, kConstantInRam).load(3, 2, 12)}),
       "the core reads 0x2000200c"},
  };
}

// All of them in one image, which is translated at once.
struct LateCacheBoard {
  LateCacheBoard() : programs(late_caches()), machine("m7") {
    machine.board().core.params["cache_check"] = true;
    for (MemorySpec& memory : machine.board().memories) memory.size = 64 * 1024;  // snapshots are taken often
    // The buffer's page is written and read, but not the bytes that DMA uses.
    REQUIRE(machine.at(100, Code().poke(kBuffer + 0x80, 1).set(2, kBuffer).load(3, 2, 0x40).give_back()) == kTouch);
    REQUIRE(machine.at(101, Code().poke(kBuffer + 4, 7).poke(Probe::kDmaRead, kBuffer + 4).give_back()) == kSend);
    const Code look = Code().set(2, kBuffer).load(3, 2, 4);
    REQUIRE(machine.at(102, Code(look).poke(Probe::kDmaWrite, kBuffer + 4).then(look).give_back()) == kReceive);
    Functions functions = {kTouch, kSend, kReceive, kConstantInRam};
    for (unsigned n = 0; n < programs.size(); ++n) functions.push_back(machine.at(200 + n, programs[n].code));
    entries.assign(functions.begin() + 4, functions.end());
    image = machine.image();
    // LDR r2, [pc, #4]; BX lr; two NOPs; the constant, and in its line a buffer.
    image.segments.push_back(
        {kConstantInRam, {0x01, 0x4A, 0x70, 0x47, 0x00, 0xBF, 0x00, 0xBF, 0x78, 0x56, 0x34, 0x12, 0, 0, 0, 0}, true});
    image = with_functions(std::move(image), functions);
  }

  std::vector<LateCache> programs;
  Machine machine;
  ElfImage image;
  Functions entries;  // of the programs
};

struct LateCacheRun {
  LateCacheRun(LateCacheBoard& board, size_t program)
      : system(board.machine.board(), board.image, console, 0, board.machine.types()) {
    system.core().write_register(15, board.entries[program]);
  }
  bool ends_like(LateCacheRun& other) {
    return console.problem == other.console.problem && system.save() == other.system.save();
  }
  Console console;
  System system;
};

constexpr Time kLateCacheEnd = 500, kLateCacheStep = 7;

}  // namespace

TEST_CASE("arm: the data cache's check sees memory that was used before the cache was turned on") {
  LateCacheBoard board;
  for (size_t n = 0; n < board.programs.size(); ++n) {
    CAPTURE(board.programs[n].name);
    LateCacheRun whole(board, n);
    whole.system.run(kLateCacheEnd);
    const std::string expected = board.programs[n].said, said = whole.console.problem;
    CAPTURE(said);
    CHECK((expected.empty() ? said.empty() : said.find(expected) != std::string::npos));
    CHECK(whole.system.core().pc() == board.entries[n] + 2 * (board.programs[n].code.halfwords.size() - 1));  // its end

    LateCacheRun sliced(board, n);
    while (sliced.system.now() < kLateCacheEnd) sliced.system.run(sliced.system.now() + 1);
    CHECK(sliced.ends_like(whole));

    // A snapshot changes nothing, for the machine that goes on or for another.
    std::vector<Time> different;
    for (Time at = 1; at < kLateCacheEnd; at += kLateCacheStep) {
      LateCacheRun first(board, n), second(board, n);
      first.system.run(at);
      second.console.problem = first.console.problem;
      second.system.restore(first.system.save());
      first.system.run(kLateCacheEnd), second.system.run(kLateCacheEnd);
      if (!first.ends_like(whole) || !second.ends_like(whole)) different.push_back(at);
    }
    CHECK(different == std::vector<Time>{});
  }
}

TEST_CASE("translate: Arm code gets the same warnings of the data cache whenever it is translated") {
  if (!can_translate()) return;
  LateCacheBoard board;
  System first(board.machine.board(), board.image, board.machine.console, 0, board.machine.types());
  const auto translation = translation_of(first);
  REQUIRE(translation->failure() == "");
  const auto library = translation->poll(0);
  REQUIRE(library != nullptr);
  for (size_t n = 0; n < board.programs.size(); ++n) {
    CAPTURE(board.programs[n].name);
    LateCacheRun interpreted(board, n);
    interpreted.system.run(kLateCacheEnd);
    const std::string expected = board.programs[n].said, said = interpreted.console.problem;
    CHECK((expected.empty() ? said.empty() : said.find(expected) != std::string::npos));
    // It may be ready at any time.
    std::vector<Time> different;
    for (Time at = 0; at < kLateCacheEnd; at += kLateCacheStep) {
      LateCacheRun translated(board, n);
      if (at != 0) translated.system.run(at);
      translated.system.core().use(library);
      translated.system.run(kLateCacheEnd);
      if (!translated.ends_like(interpreted)) different.push_back(at);
    }
    CHECK(different == std::vector<Time>{});
  }
}

// ── The Cortex-M7's instruction TCM, turned off ───────────────────────

namespace {

constexpr uint32_t kItcmcr = 0xE000'EF90, kItcmOn = 0x19, kItcmOff = 0x18;  // of 4 KB
// In the ITCM: a word, a function that reports r4 and one that writes r4 at r5, which may turn off its own memory.
constexpr uint32_t kItcmWord = 0x800, kItcmReport = 0x840, kItcmStore = 0x880, kItcmValue = 0x1234'5678;
constexpr uint32_t kFaultVectors = Machine::kRam + 0x8000;

// 4 KB of ITCM at 0, below the code, and vectors in RAM.  Functions that report the word in
// the ITCM, change it, and report ITCMCR; a fault in any goes on after its call.
struct ItcmBoard {
  // `inside`: the ITCM's functions are translated, too.
  explicit ItcmBoard(const Code& program, bool inside = true, uint32_t vtor = kFaultVectors) {
    BoardSpec& board = machine.board();
    board.core.params["itcm_kb"] = int64_t{4};
    board.core.params["vtor"] = int64_t{vtor};
    for (MemorySpec& memory : board.memories) memory.size = 64 * 1024;  // snapshots are taken often
    // Reports CFSR and BFAR, clears CFSR, and returns to the stacked LR.
    machine.at(5, Code().set(0, 0xE000'ED28).set(2, Probe::kReport).load(1, 0).store(1, 0).store(1, 2).load(1, 0, 16).store(1, 2)
                      .raw({0x9905, 0x2301, 0x4399, 0x9106}).give_back());
    machine.at(11, Machine::report_number());
    const Code report = Code().set(5, Probe::kReport).store(4, 5).give_back();
    load = machine.at(100, Code().set(5, kItcmWord).load(4, 5).then(report));
    add = machine.at(101, Code().set(5, kItcmWord).load(4, 5).raw({0x3401}).store(4, 5).give_back());
    control = machine.at(102, Code().set(5, kItcmcr).load(4, 5).then(report));
    set_control = machine.at(103, Code().set(5, kItcmcr).store(4, 5).give_back());
    store = machine.at(104, Code().set(5, kItcmWord).store(4, 5).give_back());
    start = machine.at(1, Code().poke(kShcsr, 7 << 16).then(program).stay());
    spec = board;
    image = machine.image();
    ElfImage::Segment vectors = image.segments.at(0);
    vectors.address = kFaultVectors;
    image.segments.push_back(vectors);
    const auto place = [&](uint32_t address, const std::vector<uint16_t>& halfwords) {
      std::vector<uint8_t> bytes;
      for (const uint16_t half : halfwords) bytes.insert(bytes.end(), {static_cast<uint8_t>(half), static_cast<uint8_t>(half >> 8)});
      image.segments.push_back({address, bytes, true});
    };
    place(kItcmWord, {kItcmValue & 0xFFFF, kItcmValue >> 16});
    place(kItcmReport, report.halfwords);
    place(kItcmStore, Code().store(4, 5).nops(2).give_back().halfwords);
    Functions functions = {load, add, control, set_control, store, start};
    if (inside) functions.insert(functions.end(), {kItcmReport, kItcmStore});
    image = with_functions(std::move(image), functions);
  }

  // The addresses of the functions, which are the same for every program.
  static constexpr uint32_t kLoad = 0x1C00, kAdd = 0x2000, kControl = 0x2400, kSetControl = 0x2800, kStore = 0x2C00;
  static Code turn(uint32_t value) { return Code().set(4, value).then(call(kSetControl)); }

  Machine machine{"m7"};
  uint32_t load, add, control, set_control, store, start;
  BoardSpec spec;
  ElfImage image;
};

struct ItcmRun {
  explicit ItcmRun(const ItcmBoard& board) : system(board.spec, board.image, console, 0, board.machine.types()) {}
  Values values() {
    Values all;
    for (const Probe::Report& report : dynamic_cast<Probe*>(system.find("probe"))->reports) all.push_back(report.value);
    return all;
  }
  Console console;
  System system;
};

constexpr uint32_t kDataFault = 0x8200, kFetchFault = 0x0100;  // CFSR: PRECISERR and BFARVALID; IBUSERR

// Everything, each part often enough for translated code to be used and to have learnt its windows.
Code itcm_program() {
  using B = ItcmBoard;
  return in_order({call(B::kLoad, 12), call(B::kAdd, 12), call(B::kLoad), B::turn(0), call(B::kControl, 12), call(B::kLoad, 2),
                   call(B::kStore), call(kItcmReport), B::turn(7), call(B::kControl, 12), call(B::kLoad), call(kItcmReport, 2),
                   Code().set(4, 6).set(5, kItcmcr), call(kItcmStore), call(B::kControl), B::turn(1), call(B::kLoad, 12)});
}
constexpr Time kItcmEnd = 1500;

}  // namespace

TEST_CASE("arm: a Cortex-M7's instruction TCM can be turned off, and has its contents when it is on again") {
  using B = ItcmBoard;
  const auto run = [](const Code& program, Time slice) {
    const ItcmBoard board(program);
    CHECK(Values{board.load, board.add, board.control, board.set_control, board.store} ==
          Values{B::kLoad, B::kAdd, B::kControl, B::kSetControl, B::kStore});
    ItcmRun run(board);
    while (run.system.now() < kItcmEnd) run.system.run(std::min(kItcmEnd, run.system.now() + slice));
    CHECK(run.console.problem == "");
    // A debugger sees the memory all the time.
    CHECK(run.system.bus().peek(kItcmWord, 4).has_value());
    return run.values();
  };
  for (const Time slice : {kItcmEnd, Time{1}, Time{7}}) {
    CAPTURE(slice);
    // Loads, stores and instructions there fault; the size stays, and the other bits are kept.
    CHECK(run(in_order({call(B::kLoad), call(B::kControl), B::turn(0xFFFF'FFF8), call(B::kControl), call(B::kLoad), call(B::kStore),
                        call(kItcmReport), B::turn(7), call(B::kControl), call(B::kLoad), call(kItcmReport)}), slice) ==
          Values{kItcmValue, kItcmOn, kItcmOff, kDataFault, kItcmWord, kDataFault, kItcmWord, kFetchFault, kItcmWord,
                 kItcmOn | 6, kItcmValue, kItcmValue});
    // Code there that turns it off gets no further.
    CHECK(run(in_order({Code().set(4, 0).set(5, kItcmcr), call(kItcmStore), call(B::kControl)}), slice) ==
          Values{kFetchFault, 0, kItcmOff});
  }
}

TEST_CASE("arm: ignored faults of a disabled instruction TCM don't let the next access through") {
  // CCR.BFHFNMIGN and FAULTMASK: loads read as zero, stores do nothing.
  const Code program = in_order({Code().poke(kCcr, 0x4'0300), ItcmBoard::turn(0), Code().raw({0xB671}), call(ItcmBoard::kLoad, 3),
                                 Code().set(4, 9), call(ItcmBoard::kStore, 3), ItcmBoard::turn(1), call(ItcmBoard::kLoad)});
  ItcmRun run{ItcmBoard(program)};
  run.system.run(kItcmEnd);
  CHECK(run.values() == Values{0, 0, 0, kItcmValue});
  CHECK(run.console.problem == "");
}

TEST_CASE("arm: a loop that may be skipped doesn't count in a disabled instruction TCM") {
  // FAULTMASK and CCR.BFHFNMIGN again.  The turns are counted in r6, and in a word that is 0 and stays so:
  // LDR r7, [r2], which makes it a loop that may wait; LDR r4, [r5]; ADDS r4, #1; STR r4, [r5]; B.
  constexpr uint32_t kZero = 0xA00;
  const Code program = in_order({Code().poke(kCcr, 0x4'0300), ItcmBoard::turn(0),
                                 Code().raw({0xB671}).set(5, kZero).set(6, 0).set(2, kSystControl)
                                     .raw({0x3601, 0x6817, 0x682C, 0x3401, 0x602C, 0xE7F9})});
  const ItcmBoard board(program);
  ItcmRun skipping(board), plain(board);
  plain.system.core().skip_loops(false);
  skipping.system.run(100'000), plain.system.run(100'000);
  CHECK(skipping.system.core().read_register(6) > 15'000);
  CHECK(skipping.system.bus().peek(kZero, 4) == 0u);
  CHECK(skipping.system.save() == plain.system.save());
}

TEST_CASE("arm: exceptions don't find their vectors in a disabled instruction TCM") {
  ItcmRun run{ItcmBoard(in_order({ItcmBoard::turn(0), Code().raw({0xDF00})}), true, 0)};  // SVC
  run.system.run(kItcmEnd);
  CHECK(run.system.stopped());
  CHECK(run.values() == Values{});  // SVC's handler would report
  CHECK(run.console.problem.find("lockup") != std::string::npos);
}

TEST_CASE("arm: a reset turns the instruction TCM on") {
  // The reset vectors are in it, and a word in RAM counts the starts.
  const Code count = Code().set(2, Machine::kRam).load(3, 2).raw({0x3301}).store(3, 2);
  const Code program = Code(count).then(call(ItcmBoard::kControl)).then(call(ItcmBoard::kLoad)).then(ItcmBoard::turn(6))
                           .then(call(ItcmBoard::kControl)).set(2, Machine::kRam).load(3, 2)
                           .raw({0x2B02, 0xD008}).poke(0xE000'ED0C, 0x05FA'0004).stay();
  ItcmRun run{ItcmBoard(program, true, 0)};
  run.system.run(kItcmEnd);
  CHECK(run.console.problem == "");
  CHECK(run.values() == Values{kItcmOn, kItcmValue, kItcmOff | 6, kItcmOn, kItcmValue, kItcmOff | 6});
}

TEST_CASE("arm: a snapshot has whether the instruction TCM is on") {
  const ItcmBoard board(itcm_program());
  ItcmRun whole(board);
  whole.system.run(kItcmEnd);
  std::vector<Time> different;
  for (Time at = 1; at < kItcmEnd; at += 13) {
    ItcmRun first(board), second(board);
    first.system.run(at);
    second.system.run(kItcmEnd - at);  // it may be on in one and off in the other, and has been used
    second.system.restore(first.system.save());
    first.system.run(kItcmEnd), second.system.run(kItcmEnd);
    if (first.system.save() != whole.system.save() || second.system.save() != whole.system.save()) different.push_back(at);
  }
  CHECK(different == std::vector<Time>{});
}

TEST_CASE("translate: Arm code finds the instruction TCM off and on at the same instruction") {
  if (!can_translate()) return;
  for (const bool inside : {false, true}) {
    CAPTURE(inside);
    const ItcmBoard board(itcm_program(), inside);
    ItcmRun whole(board);
    const auto translation = translation_of(whole.system);
    REQUIRE(translation->failure() == "");
    const auto library = translation->poll(0);
    REQUIRE(library != nullptr);
    whole.system.run(kItcmEnd);
    CHECK(whole.values().size() > 60);
    CHECK(whole.console.problem == "");
    for (const Time slice : {Time{1}, Time{7}, Time{100}, kItcmEnd}) {
      CAPTURE(slice);
      ItcmRun interpreted(board), translated(board);
      translated.system.core().use(library);
      check_same(interpreted.system, translated.system, slice, kItcmEnd);
      CHECK(translated.values() == whole.values());
      CHECK(translated.console.problem == "");
    }
    // It may be ready at any time, and go on from another's snapshot.
    std::vector<Time> different;
    for (Time at = 1; at < kItcmEnd; at += 29) {
      ItcmRun first(board), second(board);
      second.system.core().use(library);
      second.system.run(kItcmEnd - at);
      first.system.run(at);
      second.system.restore(first.system.save());
      first.system.core().use(library);
      first.system.run(kItcmEnd), second.system.run(kItcmEnd);
      if (first.system.save() != whole.system.save() || second.system.save() != whole.system.save()) different.push_back(at);
    }
    CHECK(different == std::vector<Time>{});
  }
}

// ── What isn't modelled is refused ────────────────────────────────────

TEST_CASE("arm: what can't be done stops the machine and says so") {
  const auto problem = [](const std::string& core, const Code& code) {
    Machine m(core);
    m.at(1, code);
    m.start();
    m.run(1000);
    CHECK(m.system().stopped());
    return m.console.problem;
  };
  CHECK(problem("m3", Code().poke(0xE000'ED0C, 0x05FA'0001)).find("VECTRESET") != std::string::npos);
  CHECK(problem("m3", Code().poke(kDemcr, 1 << 18)).find("MON_STEP") != std::string::npos);
  CHECK(problem("m7", Code().poke(0xE000'EF98, 0)).find("AHBPCR") != std::string::npos);
  CHECK(problem("m3", Code().raw({0xE8B0, 0x0003})).find("unpredictable") != std::string::npos);  // LDM r0!, {r0, r1}
  CHECK(problem("m3", Code().raw({0x2077, 0xBEAB})).find("semihosting operation 0x77") != std::string::npos);
}

TEST_CASE("arm: a board can't ask a core for what it doesn't have") {
  const auto refused = [](const std::string& core, const std::string& name, const Param& value) {
    Machine m(core);
    m.board().core.params[name] = value;
    CHECK_THROWS_AS(m.start(), std::invalid_argument);
  };
  refused("m3", "fpu", std::string("sp"));
  refused("m4", "fpu", std::string("dp"));
  refused("m0", "bitband", true);
  refused("m3", "security", true);
  refused("m3", "priority_bits", int64_t{9});
  refused("m3", "priority_bits", true);
  refused("m4", "mpu", int64_t{8});
}

// ── Consoles ──────────────────────────────────────────────────────────

TEST_CASE("arm: semihosting prints and ends with a status") {
  Machine m("m3");
  const uint32_t ram = Machine::kRam;
  m.at(1, Code().poke(ram, 0x0A'6948).set(1, ram).raw({0x2004, 0xBEAB})  // SYS_WRITE0 "Hi\n"
              .poke(ram + 16, 0x20026).poke(ram + 20, 7).set(1, ram + 16).raw({0x2020, 0xBEAB}).stay());
  m.start();
  m.run(1000);
  CHECK(m.console.text == "Hi\n");
  CHECK(m.system().status() == 7);
}

TEST_CASE("arm: ITM stimulus port 0 is a console") {
  Machine m("m4");
  Code code = Code().poke(kDemcr, 1 << 24).poke(0xE000'0E80, 1).poke(0xE000'0E00, 1);
  for (const char c : std::string("ITM\n")) code.set(0, static_cast<uint32_t>(c)).set(1, 0xE000'0000).raw({0x7008});
  m.at(1, code.finish());
  m.start();
  m.run(1000);
  CHECK(m.console.text == "ITM\n");
}

TEST_CASE("arm: the Stellaris UART receives into its FIFO and interrupts") {
  constexpr uint32_t kUart = 0x4000'C000;
  Machine m("m3");
  // Echoes what it receives, plus one.
  m.at(1, Code().poke(kIser, 1 << 5).poke(kUart + 0x30, 0x301).poke(kUart + 0x2C, 0x70).poke(kUart + 0x38, 0x50)
              .wait_for_interrupt().back(1));
  m.at(16 + 5, Code().set(1, kUart).load(0, 1).raw({0x3001}).store(0, 1).load(2, 1, 0x18).raw({0x06D2, 0xD5F9})
                   .give_back());
  m.board().peripherals = arm::lm3s6965evb().peripherals;
  System& system = m.start();
  const auto run_until = [&](Time end) {
    while (system.now() < end) system.run(end);
  };
  run_until(1000);
  CHECK(system.next_event() == kNever);
  system.receive("uart0", {'H', 'A', 'L'});
  run_until(2000);
  CHECK(m.console.text == "IBM");
  CHECK(system.next_event() == kNever);
}

// ── Debugging ─────────────────────────────────────────────────────────

TEST_CASE("arm: registers are GDB's, in its order") {
  const auto names = [](const std::string& core) {
    Machine m(core);
    std::string names;
    for (const Core::Register& r : m.start().core().registers()) names += (names.empty() ? "" : " ") + r.name;
    return names;
  };
  const std::string general = "r0 r1 r2 r3 r4 r5 r6 r7 r8 r9 r10 r11 r12 sp lr pc xpsr";
  const std::string fp = " d0 d1 d2 d3 d4 d5 d6 d7 d8 d9 d10 d11 d12 d13 d14 d15 fpscr";
  CHECK(names("m0") == general + " msp psp primask control");
  CHECK(names("m3") == general + " msp psp primask control basepri faultmask");
  CHECK(names("m4") == general + fp + " msp psp primask control basepri faultmask");
  CHECK(names("m33") == general + fp + " msp psp primask control basepri faultmask msplim psplim"
                                       " msp_ns psp_ns primask_ns control_ns basepri_ns faultmask_ns msplim_ns psplim_ns"
                                       " msp_s psp_s primask_s control_s basepri_s faultmask_s msplim_s psplim_s");
}

TEST_CASE("arm: a debugger's registers are the program's") {
  Machine m("m4");
  m.at(1, Code().raw({0x3001}).back(1));  // r0 += 1 for ever
  Core& core = m.start().core();
  m.run(100);
  CHECK(value_of(core, "r0") == 50);
  CHECK(value_of(core, "sp") == Machine::kStack);
  CHECK(value_of(core, "msp") == Machine::kStack);
  CHECK(value_of(core, "xpsr") == 0x0100'0000);
  core.write_register(0, 1000);
  core.write_register(register_index(core, "d3"), 0x1122'3344'5566'7788);
  core.write_register(register_index(core, "basepri"), 0x40);
  CHECK(value_of(core, "d3") == 0x1122'3344'5566'7788);
  CHECK(value_of(core, "basepri") == 0x40);
  m.run(200);
  CHECK(value_of(core, "r0") == 1050);
}

TEST_CASE("arm: a breakpoint stops before its instruction, each time, and costs no time") {
  Machine m("m4");
  const uint32_t start = m.at(1, Code().raw({0x3001, 0x3102}).back(2));  // r0 += 1, r1 += 2
  System& system = m.start();
  m.run(300);  // decoded and running
  system.core().set_breakpoint(start + 2, true);
  for (uint32_t n = 1; n <= 3; ++n) {
    CHECK(system.run(1000) == System::Stop::Breakpoint);
    CHECK(system.core().pc() == start + 2);
    CHECK(value_of(system.core(), "r0") == 100 + n);
    CHECK(value_of(system.core(), "r1") == 2 * (100 + n - 1));
    CHECK(system.now() == 300 + 1 + 3 * (static_cast<Time>(n) - 1));
  }
  system.core().set_breakpoint(start + 2, false);
  CHECK(system.run(3000) == System::Stop::Horizon);
  CHECK(value_of(system.core(), "r0") == 1000);
}

// ── Code that changes ─────────────────────────────────────────────────

TEST_CASE("arm: code in RAM runs as it was last written") {
  const uint32_t ram = Machine::kRam + 0x100;
  // Writes "MOVS r0, #n; BX LR" and calls it, for n = 0 to 9.
  Machine m("m3");
  m.at(1, Code().set(4, ram).set(5, 0x4770'2000).set(6, Probe::kReport).set(7, ram | 1)
              .store(5, 4).raw({0xF3BF, 0x8F4F, 0xF3BF, 0x8F6F, 0x47B8}).store(0, 6).raw({0x3501, 0x2809, 0xD1F5}).stay());
  m.start();
  m.run(1000);
  CHECK(m.values() == Values{0, 1, 2, 3, 4, 5, 6, 7, 8, 9});
}

TEST_CASE("arm: code changed from outside, by DMA or a remapping, runs as it is now") {
  const uint32_t ram = Machine::kRam + 0x400, other = Machine::kRam + 0x800;
  const auto code = [](uint8_t value) { return std::vector<uint8_t>{value, 0x20, 0xFD, 0xE7}; };  // r0 = value, again
  Machine m("m3");
  m.at(1, Code().set(0, ram | 1).raw({0x4700}));
  System& system = m.start();
  const auto r0 = [&] {
    m.run(system.now() + 100);
    return system.core().read_register(0);
  };
  system.bus().load(ram, code(1));
  system.bus().load(other, code(4));
  CHECK(r0() == 1);
  system.bus().load(ram, code(2));
  CHECK(r0() == 2);
  system.bus().write_block(ram, code(3));
  CHECK(r0() == 3);
  system.bus().map_alias(ram, other, 0x400);
  CHECK(r0() == 4);
  // Through the other address of the same memory.
  system.bus().load(other, code(5));
  CHECK(r0() == 5);
}

TEST_CASE("arm: an instruction across two pages follows a change of its second half") {
  const uint32_t at = Machine::kRam + 0x7FE;
  Machine m("m3");
  // MOVW r0, #n in the last halfword of a page; then back.
  m.at(1, Code().set(0, at | 1).raw({0x4700}));
  System& system = m.start();
  system.bus().load(at, std::vector<uint8_t>{0x40, 0xF2, 0x11, 0x00, 0xFC, 0xE7});
  m.run(100);
  CHECK(system.core().read_register(0) == 0x11);
  system.bus().load(at + 2, std::vector<uint8_t>{0x22});
  m.run(200);
  CHECK(system.core().read_register(0) == 0x22);
}

TEST_CASE("arm: what the MPU allows follows its registers, to settings seen before and new ones") {
  constexpr uint32_t kPages = Machine::kRam + 0x8000, kPage = 0x1000, kRbar = 0xE000'ED9C, kMmfar = 0xE000'ED34;
  for (const uint32_t pages : {2, 3, 40}) {  // fewer than a core remembers, and more
    for (const Time slice : {0, 1, 7}) {
      CAPTURE(pages);
      CAPTURE(slice);
      Machine m("m4");
      // Each turn takes one page away, then reads that and the next, which the turn before had taken or read.
      m.at(1, Code().poke(kShcsr, 1 << 16).poke(kRbar + 4, 11 << 1 | 1).poke(kRbar - 8, 5)
                  .set(1, kPage).set(2, kPages + pages * kPage).set(4, kRbar).set(5, kPages).set(6, kPages).set(7, 200)
                  .raw({0x1873}).store(6, 4).load(0, 6).load(0, 3)           // r3 = r6 + r1
                  .raw({0x001E, 0x4293, 0xD100, 0x002E, 0x3F01, 0xD1F5})     // r6 = r3 == r2 ? r5 : r3; until --r7 is 0
                  .stay());
      m.at(4, Code().raw({0x9806, 0x3002, 0x9006})  // go on after the load
                  .set(1, kMmfar).load(0, 1).set(1, Probe::kReport).store(0, 1).give_back());
      m.start();
      m.run(10'000, slice);
      Values expected;
      for (uint32_t turn = 0; turn < 200; ++turn) expected.push_back(kPages + turn % pages * kPage);
      CHECK(m.values() == expected);
    }
  }
}

TEST_CASE("arm: a block may cross pages, and faults where the MPU forbids the second") {
  constexpr uint32_t kSecond = Machine::kRam + 0x8400, kRbar = 0xE000'ED9C, kMmfar = 0xE000'ED34;
  constexpr uint16_t kStoreFour = 0xC50F, kLoadFour = 0xCD0F;  // STMIA/LDMIA r5!, {r0-r3}
  for (uint32_t before = 0; before <= 4; ++before) {  // words in the first page
    CAPTURE(before);
    const uint32_t base = kSecond - 4 * before;
    Machine m("m4");
    Code code;
    Values expected;
    const auto registers = [&](uint32_t from) {
      for (uint32_t r = 0; r < 4; ++r) code.set(r, from + r);
      code.set(5, base);
    };
    const auto round = [&](uint32_t from) {
      registers(from);
      code.raw({kStoreFour});
      registers(0);
      code.raw({kLoadFour}).set(6, Probe::kReport);
      for (uint32_t r = 0; r < 4; ++r) code.store(r, 6);
      code.store(5, 6);
      expected.insert(expected.end(), {from, from + 1, from + 2, from + 3, base + 16});
    };
    round(10);  // through the bus at first, then directly
    round(20);
    code.poke(kShcsr, 1 << 16).poke(kRbar, kSecond).poke(kRbar + 4, 9 << 1 | 1).poke(kRbar - 8, 5);
    for (const uint16_t access : {kLoadFour, kLoadFour, kStoreFour, kStoreFour}) {
      registers(30);
      code.raw({access}).set(6, Probe::kReport).store(5, 6);
      if (before < 4) expected.push_back(kSecond);  // from the handler
      expected.push_back(before < 4 ? base : base + 16);
    }
    m.at(1, code.stay());
    m.at(4, Code().raw({0x9806, 0x3002, 0x9006})  // go on after the access
                .set(1, kMmfar).load(0, 1).set(1, Probe::kReport).store(0, 1).give_back());
    m.start();
    m.run(10'000);
    CHECK(m.values() == expected);
  }
}

// ── Snapshots ─────────────────────────────────────────────────────────

TEST_CASE("arm: a snapshot at any time continues as the original did") {
  for (const auto& [core, name] : {std::pair{"m4", "freertos"}, {"m33", "trustzone-m33"}, {"m0", "exceptions-m0"}}) {
    CAPTURE(name);
    const ElfImage image = load_elf(arm_data(std::string(name) + ".elf"));
    BoardSpec board = plain_board(core);
    board.core.hz = 25'000'000;
    Console console;
    System original(board, image, console);
    // Where the run ends, for snapshots spread over it.
    run_to_end(original, 0, board.core.hz);
    const Time end = original.now();
    const std::vector<uint8_t> last = original.save();
    for (int part = 1; part < 8; ++part) {
      CAPTURE(part);
      Console before, after;
      System first(board, image, before);
      first.run(end * part / 8);
      const std::vector<uint8_t> snapshot = first.save();
      System second(board, image, after);
      second.run(end * part / 16);  // somewhere else entirely, with code decoded
      after.text.clear();
      second.restore(snapshot);
      CHECK(difference(second.save(), snapshot) == "");
      run_to_end(second, 0, board.core.hz);
      CHECK(second.now() == end);
      CHECK(before.text + after.text == console.text);
      CHECK(difference(second.save(), last) == "");
    }
  }
}
