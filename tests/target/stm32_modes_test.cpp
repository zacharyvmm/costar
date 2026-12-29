// The low-power modes of the F0, F1, F3, G0, G4, L0, L4 and WB, as firmware goes through
// them: what goes on in each, what ends it, and what is left afterwards (modes.hpp).
#include <doctest/doctest.h>

#include "stm32_guest.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kScr = 0xE000'ED10, kSleepDeep = 4;
constexpr uint32_t kRounds = Guest::kWords, kClock = Guest::kWords + 4;
constexpr uint32_t kMarker = 0xCAFE'0001;

// How a family's PWR and RTC are used.
struct Family {
  std::string board;
  unsigned irq = 0;          // the RTC's wake-up, or the F1's alarm
  unsigned line = 0;         // of EXTI
  std::vector<uint32_t> stops;  // PWR's mode bits for each stop mode
  uint32_t standby = 0;
  std::optional<uint32_t> shutdown;
  uint32_t second_sram = 0;  // what RRS keeps
  uint32_t rrs = 0;

  bool is_f1() const { return board == "nucleo_f103rb"; }
  bool is_l0() const { return board == "nucleo_l073rz"; }
  bool has_simple_pwr() const { return is_f1() || is_l0() || board.starts_with("nucleo_f"); }
};

const Family kFamilies[] = {
    {"nucleo_f103rb", 41, 17, {0, 1}, 2, {}, 0, 0},
    {"nucleo_f072rb", 2, 20, {0, 1}, 2, {}, 0, 0},
    {"nucleo_f091rc", 2, 20, {0, 1}, 2, {}, 0, 0},
    {"nucleo_f303re", 3, 20, {0, 1}, 2, {}, 0, 0},
    {"nucleo_l073rz", 2, 20, {0, 1}, 2, {}, 0, 0},
    {"nucleo_l476rg", 3, 20, {0, 1, 2}, 3, 4, 0x1000'0000, 1u << 8},
    {"nucleo_l432kc", 3, 20, {0, 1, 2}, 3, 4, 0x1000'0000, 1u << 8},
    {"nucleo_wb55rg", 3, 19, {0, 1, 2}, 3, 4, 0x2003'0000, 1u << 9},
    {"nucleo_g071rb", 2, 19, {0, 1}, 3, 4, 0x2000'0000, 1u << 8},
    {"nucleo_g0b1re", 2, 19, {0, 1}, 3, 4, 0x2000'0000, 1u << 8},
    {"nucleo_g474re", 3, 20, {0, 1}, 3, 4, 0x2001'4000, 1u << 8},
};

enum class Slow { Lsi, Lse };

// Names of registers that the families have in common.
std::string pwr_control(const Family& family) { return family.has_simple_pwr() ? "pwr.CR" : "pwr.CR1"; }
std::string kept_word(const Family& family, unsigned n) {
  return family.is_f1() ? "bkp.DR" + std::to_string(n + 1) : (family.board.starts_with("nucleo_g") ? "tamp.BKP" : "rtc.BKP") + std::to_string(n) + "R";
}

void switch_on(Guest& guest, const Family& family) {
  if (family.is_f1()) guest.clock({"pwr", "bkp", "gpioa"}); else guest.clock({"pwr", "rtc", "gpioa"});
  guest.store(pwr_control(family), 1u << 8);  // DBP
}

// A slow oscillator, and the RTC on it.
void start_slow_clock(Guest& guest, const Family& family, Slow clock) {
  const std::string backup = family.is_l0() ? "rcc.CSR" : "rcc.BDCR";
  if (clock == Slow::Lsi) guest.store("rcc.CSR", 1).await("rcc.CSR", 2, 2);
  const unsigned lse = family.is_l0() ? 8 : 0;
  const uint32_t keeps = clock == Slow::Lse ? 1u << lse : family.is_l0() ? 1 : 0;
  if (clock == Slow::Lse) guest.store(backup, 1u << lse).await(backup, 2u << lse, 2u << lse);
  const uint32_t source = clock == Slow::Lse ? 1 : 2;
  guest.store(backup, keeps | (family.is_l0() ? source << 16 | 1u << 18 : source << 8 | 1u << 15));
}

void set_f1_alarm(Guest& guest) {
  guest.await("rtc.CRL", 1u << 5, 1u << 5).store("rtc.CRL", 1u << 4);  // RTOFF, CNF
  guest.store("rtc.PRLL", 39).store("rtc.CNTH", 0).store("rtc.CNTL", 0).store("rtc.ALRH", 0).store("rtc.ALRL", 9);
  guest.store("rtc.CRL", 0).await("rtc.CRL", 1u << 5, 1u << 5);
}

void clear_rtc_event(Guest& guest, const Family& family) {
  if (family.is_f1()) {
    set_f1_alarm(guest);
  } else if (guest.has("rtc.SCR")) {
    guest.store("rtc.SCR", 1u << 2);
  } else {
    guest.store("rtc.ISR", ~(1u << 10 | 1u << 7));
  }
}

// An event about every 10 ms from now on.
void start_rtc(Guest& guest, const Family& family, Slow clock) {
  start_slow_clock(guest, family, clock);
  clear_rtc_event(guest, family);
  if (family.is_f1()) return;
  const std::string status = guest.has("rtc.ICSR") ? "rtc.ICSR" : "rtc.ISR";
  guest.store("rtc.WPR", 0xCA).store("rtc.WPR", 0x53).store("rtc.CR", 0).await(status, 4, 4);
  guest.store("rtc.WUTR", 19).store("rtc.CR", 1u << 10 | 1u << 14);  // RTCCLK / 16
}

// EXTI's register for the first 32 lines: IMR, IMR1.
std::string exti(Guest& guest, const std::string& name) { return guest.has("exti." + name + "1") ? "exti." + name + "1" : "exti." + name; }
bool has_edges(const Family& family) { return !family.board.starts_with("nucleo_g0"); }

void let_rtc_interrupt(Guest& guest, const Family& family) {
  guest.store(exti(guest, "IMR"), 1u << family.line);
  if (has_edges(family)) guest.store(exti(guest, "RTSR"), 1u << family.line);
  guest.enable_irq(family.irq);
}

void sleep_deeply(Guest& guest, const Family& family, uint32_t mode) {
  guest.store(pwr_control(family), 1u << 8 | mode).store(kScr, kSleepDeep);
}

}  // namespace

// ── Stop modes ────────────────────────────────────────────────────────

// The interrupt's first access is a write to a port, whose bus stood still until the RTC's
// event, and has to run again before the first instruction.
TEST_CASE("stm32 modes: an RTC's event ends each stop mode, with the bus clocks on before the interrupt runs") {
  for (const Family& family : kFamilies) {
    for (const uint32_t mode : family.stops) {
      for (const Slow clock : {Slow::Lsi, Slow::Lse}) {
        CAPTURE(family.board);
        CAPTURE(mode);
        CAPTURE((clock == Slow::Lse));
        Guest guest(family.board);
        const uint32_t output = guest.address("gpioa.ODR");
        switch_on(guest, family);
        start_rtc(guest, family, clock);
        let_rtc_interrupt(guest, family);
        sleep_deeply(guest, family, mode);
        guest.in(Guest::Interrupt).add(output, 1).copy(guest.address("rcc.CFGR"), kClock).add(kRounds, 1);
        clear_rtc_event(guest, family);
        if (has_edges(family)) guest.store(exti(guest, "PR"), 1u << family.line);

        Guest::Machine machine;
        run_every_way(guest, machine, 65'000'000);
        CHECK(machine.word(kRounds) >= 5);
        CHECK(machine.word(kRounds) <= 8);
        CHECK(machine.word(output) == machine.word(kRounds));
        CHECK((machine.word(kClock) & 0xC) == (family.board == "nucleo_g474re" ? 4 : 0));  // SWS: HSI, or MSI
      }
    }
  }
}

// A timer counts, a byte is sent, memory is copied and SPI is busy when each stop begins, and none
// of it gets on until the RTC's event ends that.
TEST_CASE("stm32 modes: what stop mode interrupts goes on after it, the same in every way of running") {
  constexpr uint32_t kCount = Guest::kWords + 8, kLeft = Guest::kWords + 12, kFlags = Guest::kWords + 16, kSent = Guest::kWords + 20;
  for (const Family& family : kFamilies) {
    CAPTURE(family.board);
    Guest guest(family.board);
    const std::string usart = family.board == "nucleo_wb55rg" ? "usart1" : "usart2";
    guest.clock({"tim2", usart, "dma1", "spi1"});
    switch_on(guest, family);
    start_rtc(guest, family, Slow::Lse);
    let_rtc_interrupt(guest, family);
    guest.store("tim2.PSC", 7).store("tim2.ARR", 0xFFFF).store("tim2.EGR", 1).store("tim2.CR1", 1);
    const bool old = guest.has(usart + ".DR");
    guest.store(usart + ".BRR", 1667).store(usart + ".CR1", old ? 1u << 13 | 1u << 3 : 1u << 3 | 1);
    guest.store("spi1.CR1", 1u << 2 | 7u << 3 | 1u << 8 | 1u << 9).store("spi1.CR1", 1u << 2 | 7u << 3 | 1u << 8 | 1u << 9 | 1u << 6);
    guest.store("dma1.CPAR1", 0x0800'0000).store("dma1.CMAR1", 0x2000'0400).store("dma1.CNDTR1", 2000);
    guest.store("dma1.CCR1", 1u << 14 | 1u << 7 | 1u << 6 | 1);
    guest.store(usart + (old ? ".DR" : ".TDR"), 'A').store("spi1.DR", 0x5A);
    sleep_deeply(guest, family, family.stops.back());

    // The second event looks at what became of it.
    guest.in(Guest::Interrupt).add(kRounds, 1);
    guest.copy(guest.address("tim2.CNT"), kCount).copy(guest.address("dma1.CNDTR1"), kLeft).copy(guest.address("spi1.SR"), kFlags);
    guest.copy(guest.address(usart + (old ? ".SR" : ".ISR")), kSent);
    clear_rtc_event(guest, family);
    if (has_edges(family)) guest.store(exti(guest, "PR"), 1u << family.line);

    Guest::Machine first;
    guest.start(first);
    first.run(3'000'000);
    REQUIRE(first.word(kRounds) == 0);
    while (first.word(kSent) == 0) first.run(first.system->now() + 1'000'000);
    CHECK(first.word(kCount) < 5'000);  // of 10 ms: 2000 a millisecond at 16 MHz, less at a lower speed
    CHECK(first.word(kLeft) > 0);
    CHECK((first.word(kFlags) & 1u << 7) != 0);   // BSY
    CHECK((first.word(kSent) & 1u << 6) == 0);    // TC

    Guest::Machine machine;
    run_every_way(guest, machine, 65'000'000);
    CHECK(machine.word(kRounds) >= 5);
  }
}

// ── Standby and shutdown ──────────────────────────────────────────────

namespace {

// Each start leaves in the words that a reset keeps: 0 how many there were, 1 PWR's flags,
// 2 RCC's, 3 and 4 a word of each memory; and goes to `mode` again, with an RTC's event in 10 ms.
void restart_into(Guest& guest, const Family& family, uint32_t mode, Slow clock, bool keeps_memory, bool with_rtc = true) {
  const std::string flags = family.has_simple_pwr() ? "pwr.CSR" : guest.has("pwr.EXTSCR") ? "pwr.EXTSCR" : "pwr.SR1";
  const uint32_t second = family.second_sram != 0 ? family.second_sram + 0x400 : Guest::kWords;
  switch_on(guest, family);
  if (family.is_f1() || family.has_simple_pwr()) start_slow_clock(guest, family, clock);  // the RTC's registers have to have a clock
  guest.add(guest.address(kept_word(family, 0)), 1);
  guest.copy(guest.address(flags), guest.address(kept_word(family, 1)));
  guest.copy(guest.address("rcc.CSR"), guest.address(kept_word(family, 2)));
  guest.copy(Guest::kWords + 0x40, guest.address(kept_word(family, 3))).copy(second, guest.address(kept_word(family, 4)));
  guest.store(Guest::kWords + 0x40, kMarker).store(second, kMarker);
  if (with_rtc) start_rtc(guest, family, clock);
  if (keeps_memory) guest.store("pwr.CR3", 1u << 15 | family.rrs);
  if (family.has_simple_pwr()) mode |= 1u << 2 | 1u << 3;  // CWUF, CSBF
  sleep_deeply(guest, family, mode);
}

uint32_t kept(Guest& guest, Guest::Machine& machine, const Family& family, unsigned n) { return machine.word(guest.address(kept_word(family, n))); }

}  // namespace

TEST_CASE("stm32 modes: an RTC's event ends standby by a reset, on either slow clock") {
  for (const Family& family : kFamilies) {
    for (const Slow clock : {Slow::Lsi, Slow::Lse}) {
      for (const bool keeps_memory : {false, true}) {
        if (keeps_memory && family.rrs == 0) continue;
        CAPTURE(family.board);
        CAPTURE((clock == Slow::Lse));
        CAPTURE(keeps_memory);
        Guest guest(family.board);
        restart_into(guest, family, family.standby, clock, keeps_memory);
        Guest::Machine machine;
        run_every_way(guest, machine, 65'000'000);
        CHECK(kept(guest, machine, family, 0) >= 5);
        CHECK(kept(guest, machine, family, 0) <= 9);
        const uint32_t flags = kept(guest, machine, family, 1);
        CHECK((flags & (family.has_simple_pwr() ? 1u << 1 : 1u << 8)) != 0);  // SBF, C1SBF
        const uint32_t marker = family.is_f1() ? kMarker & 0xFFFF : kMarker;
        const bool g0_keeps_all = keeps_memory && family.board.starts_with("nucleo_g0");
        CHECK((kept(guest, machine, family, 3) == marker) == g0_keeps_all);
        CHECK((kept(guest, machine, family, 4) == marker) == keeps_memory);
      }
    }
  }
}

// RM0351, table 23, and the like: in shutdown mode nothing but the LSE goes on.
TEST_CASE("stm32 modes: an RTC's event ends shutdown on the LSE; on the LSI, which is off, there is none") {
  for (const Family& family : kFamilies) {
    if (!family.shutdown) continue;
    for (const Slow clock : {Slow::Lsi, Slow::Lse}) {
      CAPTURE(family.board);
      CAPTURE((clock == Slow::Lse));
      Guest guest(family.board);
      restart_into(guest, family, *family.shutdown, clock, false);
      Guest::Machine machine;
      if (clock == Slow::Lsi) {
        guest.start(machine);
        machine.run(500'000'000);
        CHECK(kept(guest, machine, family, 0) == 1);
        CHECK(machine.system->next_event() == kNever);
        continue;
      }
      run_every_way(guest, machine, 65'000'000);
      CHECK(kept(guest, machine, family, 0) >= 5);
      CHECK(kept(guest, machine, family, 0) <= 8);
      CHECK((kept(guest, machine, family, 1) & 1u << 8) == 0);  // no SBF
      CHECK(kept(guest, machine, family, 4) != kMarker);
    }
  }
}

// ── The independent watchdog ──────────────────────────────────────────

namespace {

struct WatchdogRun {
  uint32_t starts, cause;
};
// A watchdog of about 12 ms that nobody feeds, in a mode with no other event.
WatchdogRun run_watchdog(const Family& family, uint32_t mode, const TestBoard::Change& change = {}) {
  Guest guest(family.board, change);
  restart_into(guest, family, mode, Slow::Lse, false, false);
  guest.store("iwdg.KR", 0xCCCC).store("iwdg.KR", 0x5555).store("iwdg.PR", 0).store("iwdg.RLR", 100).await("iwdg.SR", 3, 0);
  guest.store("iwdg.KR", 0xAAAA);
  Guest::Machine machine;
  if (change || family.shutdown == mode) {
    guest.start(machine);
    machine.run(65'000'000);
  } else {
    run_every_way(guest, machine, 65'000'000);
  }
  return {kept(guest, machine, family, 0), kept(guest, machine, family, 2)};
}

}  // namespace

TEST_CASE("stm32 modes: the independent watchdog goes on in stop and standby, and stands still in shutdown") {
  for (const Family& family : kFamilies) {
    std::vector<uint32_t> modes = family.stops;
    modes.push_back(family.standby);
    if (family.shutdown) modes.push_back(*family.shutdown);
    for (const uint32_t mode : modes) {
      CAPTURE(family.board);
      CAPTURE(mode);
      const WatchdogRun run = run_watchdog(family, mode);
      if (family.shutdown == mode) {
        CHECK(run.starts == 1);
        continue;
      }
      CHECK(run.starts >= 3);
      CHECK(run.starts <= 8);
      if (!family.is_f1()) CHECK((run.cause & 1u << 29) != 0);  // IWDGRSTF; a word of the F1's has 16 bits
    }
  }
}

// IWDG_STOP and IWDG_STDBY
TEST_CASE("stm32 modes: option bytes make the independent watchdog stand still in stop or standby") {
  for (const Family& family : kFamilies) {
    if (family.has_simple_pwr()) continue;
    for (const bool in_standby : {false, true}) {
      CAPTURE(family.board);
      CAPTURE(in_standby);
      const uint32_t frozen = in_standby ? 1u << 18 : 1u << 17;
      const uint32_t options = TestBoard(family.board).read("flash.OPTR");
      const TestBoard::Change change = [&](BoardSpec& board) {
        part_of(board, "flash").params["reset_OPTR"] = int64_t{options & ~frozen};
      };
      CHECK(run_watchdog(family, family.standby, change).starts == (in_standby ? 1 : run_watchdog(family, family.standby).starts));
      CHECK(run_watchdog(family, family.stops[0], change).starts == (in_standby ? run_watchdog(family, family.stops[0]).starts : 1));
    }
  }
}

// ── Option bytes that firmware loads ──────────────────────────────────

// By the core's own instructions, through the reset that loads them: first with the banks as they
// are delivered, then with one.
TEST_CASE("stm32g4 modes: firmware makes one bank of two, and erases a page of it") {
  constexpr uint32_t kBusy = 1u << 16, kTwoBanks = 1u << 22;
  constexpr uint32_t kPage1 = 0x0800'1000;
  const uint32_t options = TestBoard("nucleo_g474re").read("flash.OPTR");
  Guest guest("nucleo_g474re");
  guest.store("flash.KEYR", 0x4567'0123).store("flash.KEYR", 0xCDEF'89AB);
  guest.later_if("flash.OPTR", kTwoBanks, 0);
  const auto program = [&](uint32_t address) {
    guest.store("flash.CR", 1).store(address, kMarker).store(address + 4, kMarker).await("flash.SR", kBusy, 0).store("flash.CR", 0);
  };
  program(kPage1);
  program(kPage1 + 0x800);
  guest.store("flash.CR", 1u << 1 | 3u << 3).store("flash.CR", 1u << 1 | 3u << 3 | 1u << 16).await("flash.SR", kBusy, 0);
  guest.store("flash.OPTKEYR", 0x0819'2A3B).store("flash.OPTKEYR", 0x4C5D'6E7F).store("flash.OPTR", options & ~kTwoBanks);
  guest.store("flash.CR", 1u << 17).await("flash.SR", kBusy, 0);
  guest.copy(kPage1, Guest::kWords).copy(kPage1 + 0x800, Guest::kWords + 4);
  guest.store("flash.CR", 1u << 27);
  guest.in(Guest::Later);
  program(kPage1 + 0x800);
  guest.store("flash.CR", 1u << 1 | 1u << 3).store("flash.CR", 1u << 1 | 1u << 3 | 1u << 16).await("flash.SR", kBusy, 0);
  guest.copy(kPage1, Guest::kWords + 8).copy(kPage1 + 0x800, Guest::kWords + 12).copy(guest.address("flash.SR"), Guest::kWords + 16);

  Guest::Machine machine;
  run_every_way(guest, machine, 90'000'000);
  CHECK(machine.word(Guest::kWords) == kMarker);
  CHECK(machine.word(Guest::kWords + 4) == 0xFFFF'FFFF);  // page 3 of the 2 KB ones
  CHECK(machine.word(Guest::kWords + 8) == 0xFFFF'FFFF);
  CHECK(machine.word(Guest::kWords + 12) == 0xFFFF'FFFF);
  CHECK(machine.word(Guest::kWords + 16) == 0);
}

// ── Resets instead of modes, and what they leave ──────────────────────

namespace {

const Family& family_of(const std::string& board) { return *std::ranges::find(kFamilies, board, &Family::board); }

// The part of the options in which each family has nRST_STOP, nRST_STDBY and nRST_SHDW.
struct ResetOptions {
  std::string board, reg;
  unsigned first;
};

void switch_on(TestBoard& board, const Family& family) {
  board.clock({"pwr"});
  board.write(pwr_control(family), 1u << 8);
}
void pull_reset(TestBoard& board) {
  board.system().hold_in_reset(true);
  board.system().hold_in_reset(false);
  board.run_us(1);
}
// By WKUP2 of an L4: PC13, the button, which is low when pressed.
void press_button(TestBoard& board) {
  board.input("gpioc", 0, 0);
  board.run_us(1);
}
// Whether the core lost what it had.
bool sleeps_by_reset(TestBoard& board, const Family& family, uint32_t mode) {
  board.write(pwr_control(family), 1u << 8 | mode | (family.has_simple_pwr() ? 3u << 2 : 0));
  const unsigned before = board.core().resets;
  board.sleep_deeply();
  return board.core().resets != before;
}

}  // namespace

TEST_CASE("stm32 modes: nRST_STOP, nRST_STDBY and nRST_SHDW make a mode a reset") {
  for (const ResetOptions& o : {ResetOptions{"nucleo_f103rb", "OBR", 3}, ResetOptions{"nucleo_f072rb", "OBR", 9}, ResetOptions{"nucleo_f303re", "OBR", 9},
                                ResetOptions{"nucleo_l073rz", "OPTR", 21}, ResetOptions{"nucleo_l476rg", "OPTR", 12}, ResetOptions{"nucleo_wb55rg", "OPTR", 12},
                                ResetOptions{"nucleo_g071rb", "OPTR", 13}, ResetOptions{"nucleo_g474re", "OPTR", 12}}) {
    const Family& family = family_of(o.board);
    std::vector<uint32_t> modes = {family.stops[0], family.standby};
    if (family.shutdown) modes.push_back(*family.shutdown);
    const uint32_t options = TestBoard(o.board).read("flash." + o.reg);
    for (unsigned forbidden = 0; forbidden < modes.size(); ++forbidden) {
      for (unsigned chosen = 0; chosen < modes.size(); ++chosen) {
        CAPTURE(o.board);
        CAPTURE(forbidden);
        CAPTURE(chosen);
        TestBoard board(o.board, [&](BoardSpec& spec) { part_of(spec, "flash").params["reset_" + o.reg] = int64_t{options & ~(1u << (o.first + forbidden))}; });
        switch_on(board, family);
        CHECK(sleeps_by_reset(board, family, modes[chosen]) == (chosen == forbidden));
        CHECK(((board.peek("rcc.CSR") & 1u << 31) != 0) == (chosen == forbidden));  // LPWRRSTF
      }
    }
  }
}

TEST_CASE("stm32 modes: PWR's flag of standby stays through a reset, until firmware or a power-on clears it") {
  for (const Family& family : kFamilies) {
    CAPTURE(family.board);
    const bool is_wb = family.board == "nucleo_wb55rg";
    const std::string reg = family.has_simple_pwr() ? "pwr.CSR" : is_wb ? "pwr.EXTSCR" : "pwr.SR1";
    const uint32_t flag = family.has_simple_pwr() ? 1u << 1 : 1u << 8;
    const auto flagged = [&](TestBoard& board) {
      switch_on(board, family);
      return (board.read(reg) & flag) != 0;
    };
    TestBoard board(family.board);
    CHECK_FALSE(flagged(board));
    CHECK_FALSE(sleeps_by_reset(board, family, family.standby));
    pull_reset(board);
    CHECK(flagged(board));
    board.write("iwdg.KR", 0xCCCC);
    board.run_ms(1000);
    CHECK(flagged(board));
    if (family.has_simple_pwr()) board.set("pwr.CR", 1u << 3); else if (is_wb) board.write(reg, 1); else board.write("pwr.SCR", 1u << 8);
    CHECK_FALSE(flagged(board));
  }
}

// "An additional wakeup event is detected if the WKUP pin is enabled (by setting the EWUP bit) when the
// WKUP pin level is already high" (PWR_CSR: RM0367, p. 171; RM0091, p. 94; RM0316, p. 111; RM0008, p. 79).
TEST_CASE("stm32 modes: a wake-up pin that is high when it is enabled is an event, and the chip doesn't stay in standby") {
  constexpr uint32_t kWoke = 1, kEnable = 1u << 8, kClear = 1u << 2;
  for (const char* name : {"nucleo_l073rz", "nucleo_f072rb", "nucleo_f091rc", "nucleo_f303re", "nucleo_f103rb"}) {
    for (const bool high : {false, true}) {
      CAPTURE(name);
      CAPTURE(high);
      const Family family = family_of(name);
      TestBoard board(name);
      switch_on(board, family);
      board.input("gpioa", 0, high ? 1 : 0);
      CHECK((board.read("pwr.CSR") & kWoke) == 0);
      board.set("pwr.CSR", kEnable);
      CHECK((board.read("pwr.CSR") & kWoke) == (high ? kWoke : 0));
      // It is on already: no other event.
      board.set(pwr_control(family), kClear);
      board.set("pwr.CSR", kEnable);
      CHECK((board.read("pwr.CSR") & kWoke) == 0);
      board.clear("pwr.CSR", kEnable);
      board.set("pwr.CSR", kEnable);
      board.write(pwr_control(family), 1u << 8 | family.standby);
      board.sleep_deeply();
      CHECK(board.core().resets == (high ? 2 : 1));
    }
  }
}

TEST_CASE("stm32l4 modes: an RTC on the LSI stands still in shutdown, and goes on after it") {
  TestBoard board("nucleo_l476rg");
  switch_on(board, family_of("nucleo_l476rg"));
  board.set("rcc.CSR", 1);
  board.wait("rcc.CSR", 2, 2);
  board.set("rcc.BDCR", 2u << 8 | 1u << 15);
  board.run_ms(3000);
  const auto seconds = [&] { return board.peek("rtc.TR"); };
  CHECK(seconds() == 2);
  board.set("pwr.CR3", 1u << 1);
  board.set("pwr.CR4", 1u << 1);
  board.write("pwr.SCR", 0x1F);
  CHECK_FALSE(sleeps_by_reset(board, family_of("nucleo_l476rg"), 4));
  board.run_ms(10'000);
  CHECK(seconds() <= 3);
  press_button(board);
  REQUIRE(board.core().resets == 2);
  CHECK((board.read("rcc.CSR") & 1u << 27) != 0);  // as after a power-on
  board.run_ms(3000);
  CHECK(seconds() >= 5);
  CHECK(seconds() <= 6);
}

TEST_CASE("stm32 modes: a mode that the G0 and G4 don't have stops the machine") {
  for (const char* name : {"nucleo_g071rb", "nucleo_g0b1re", "nucleo_g474re"}) {
    CAPTURE(name);
    TestBoard board(name);
    switch_on(board, family_of(name));
    sleeps_by_reset(board, family_of(name), 2);
    CHECK(board.unsupported("LPMS"));
  }
}

// RM0351, PWR_CR1: "If LPR bit is set, Stop 2 mode cannot be selected and Stop 1 mode shall be entered instead of Stop 2."
TEST_CASE("stm32l4 modes: from low-power run, stop 2 is stop 1, in which a USART goes on") {
  for (const bool low_power_run : {false, true}) {
    CAPTURE(low_power_run);
    TestBoard board("nucleo_l476rg");
    switch_on(board, family_of("nucleo_l476rg"));
    board.clock({"usart2"});
    board.set("rcc.CR", 1u << 8 | 1u << 9);  // HSION, HSIKERON
    board.wait("rcc.CR", 1u << 10, 1u << 10);
    board.write("rcc.CCIPR", 2u << 2);
    board.write("usart2.BRR", 16'000'000 / 115'200);
    board.write("usart2.CR1", 1u << 5 | 1u << 2 | 1u << 1 | 1);
    board.run_ms(1);
    sleeps_by_reset(board, family_of("nucleo_l476rg"), 2 | (low_power_run ? 1u << 14 : 0));
    board.receive("usart2", {'!'});
    board.run_ms(3);
    CHECK(board.irq(38) == low_power_run);
  }
}

// RM0434, PWR_EXTSCR: C1STOPF is bit 9; and C1CSSF, bit 0, clears both flags.
TEST_CASE("stm32 modes: a UART's wake interrupt comes once for a wake, and not for the bytes after it") {
  constexpr uint32_t kSystemControl = 0xE000'ED10, kWakeup = 1u << 20, kReceived = 1u << 5;
  constexpr uint32_t kCount = Guest::kWords, kStatus = kCount + 4, kByte = kCount + 8;
  for (const auto& [name, line] : {std::pair{"nucleo_l476rg", 38u}, std::pair{"nucleo_g071rb", 28u}}) {
    CAPTURE(name);
    Guest guest(name);
    guest.clock({"usart2", "pwr"}).store("rcc.CR", 0x100u | 1).await("rcc.CR", 1u << 10, 1u << 10);  // HSI
    if (std::string(name) == "nucleo_l476rg") guest.store("rcc.CFGR", 1u << 15);                     // STOPWUCK
    guest.store("rcc.CCIPR", 2u << 2).store("exti.IMR1", ~0u).store("exti.IMR2", ~0u);
    guest.store("usart2.BRR", 139)  // 115200
        .store("usart2.CR3", 2u << 20 | 1u << 22)
        .store("usart2.CR1", 1u << 2 | 1u << 1 | 1)
        .enable_irq(line)
        .store(kSystemControl, 4)
        .sleep()
        .store(kSystemControl, 0)
        .await("usart2.ISR", kReceived, kReceived)
        .copy(guest.address("usart2.RDR"), kByte);
    guest.in(Guest::Interrupt).add(kCount, 1).copy(guest.address("usart2.ISR"), kStatus).store("usart2.ICR", kWakeup);
    Guest::Machine machine;
    guest.start(machine);
    machine.run(1'000'000);
    REQUIRE(machine.system->core().sleeps_deeply());
    machine.system->receive("usart2", {0x11});
    machine.run(1'050'000);
    CHECK(machine.word(kCount) == 1);
    CHECK((machine.word(kStatus) & (kWakeup | kReceived)) == kWakeup);
    machine.run(1'200'000);
    CHECK(machine.word(kByte) == 0x11);
    machine.system->receive("usart2", {0x22});
    machine.run(1'400'000);
    CHECK(machine.word(kCount) == 1);
  }
}

TEST_CASE("stm32wb modes: the first core's flags of stop and standby") {
  TestBoard board("nucleo_wb55rg");
  switch_on(board, family_of("nucleo_wb55rg"));
  sleeps_by_reset(board, family_of("nucleo_wb55rg"), 1);
  board.sleep_deeply(false);
  CHECK((board.read("pwr.EXTSCR") & 0x700) == 1u << 9);
  board.write("pwr.EXTSCR", 1u << 1);  // the second core's
  CHECK((board.read("pwr.EXTSCR") & 0x700) == 1u << 9);
  board.write("pwr.EXTSCR", 1);
  CHECK((board.read("pwr.EXTSCR") & 0x700) == 0);
}

// RM0351, RCC_CSR.MSISRANGE: the MSI's range after standby.
TEST_CASE("stm32l4 modes: the MSI has MSISRANGE's speed after standby, and 4 MHz after any other reset") {
  TestBoard board("nucleo_l476rg");
  switch_on(board, family_of("nucleo_l476rg"));
  board.set("rcc.CR", 1u << 3);                                               // MSIRGSEL
  board.write("rcc.CSR", (board.read("rcc.CSR") & ~0xF00u) | 5u << 8);  // 2 MHz
  board.set("pwr.CR3", 1u << 1);
  board.set("pwr.CR4", 1u << 1);
  board.write("pwr.SCR", 0x1F);
  sleeps_by_reset(board, family_of("nucleo_l476rg"), 3);
  press_button(board);
  CHECK(board.core().resets == 2);
  CHECK(board.core_hz() == 2'000'000);
  pull_reset(board);
  CHECK(board.core_hz() == 4'000'000);
}

TEST_CASE("stm32 modes: loading the option bytes is a reset with a cause of its own") {
  struct Case {
    std::string board, control;
    uint32_t load;
  };
  for (const Case& c : {Case{"nucleo_f072rb", "CR", 1u << 13}, Case{"nucleo_f303re", "CR", 1u << 13}, Case{"nucleo_l073rz", "PECR", 1u << 18},
                        Case{"nucleo_l476rg", "CR", 1u << 27}, Case{"nucleo_g071rb", "CR", 1u << 27}, Case{"nucleo_wb55rg", "CR", 1u << 27}}) {
    CAPTURE(c.board);
    TestBoard board(c.board);
    if (c.control == "PECR") {
      board.write("flash.PEKEYR", 0x89AB'CDEF);
      board.write("flash.PEKEYR", 0x0203'0405);
      board.write("flash.OPTKEYR", 0xFBEA'D9C8);
      board.write("flash.OPTKEYR", 0x2425'2627);
    } else {
      board.write("flash.KEYR", 0x4567'0123);
      board.write("flash.KEYR", 0xCDEF'89AB);
      board.write("flash.OPTKEYR", board.has("flash.OPTR") ? 0x0819'2A3B : 0x4567'0123);
      board.write("flash.OPTKEYR", board.has("flash.OPTR") ? 0x4C5D'6E7F : 0xCDEF'89AB);
    }
    CHECK((board.read("rcc.CSR") & 1u << 25) == 0);
    board.set("flash." + c.control, c.load);
    board.run_us(1);
    CHECK(board.core().resets == 2);
    CHECK((board.read("rcc.CSR") & 1u << 25) != 0);  // OBLRSTF
  }
}

// ── A CAN controller's time ───────────────────────────────────────────

TEST_CASE("stm32 fdcan: a reset by its bus forgets the wrap of the timestamps that was acknowledged") {
  constexpr uint32_t kWrapped = 1u << 13;  // TSW
  TestBoard board("nucleo_g474re");
  board.clock({"fdcan1"});
  board.write("rcc.CCIPR", 2u << 24);
  const auto start = [&] {
    board.write("fdcan1.CCCR", 1);
    board.write("fdcan1.CCCR", 3);
    board.write("fdcan1.TSCC", 1);
    board.write("fdcan1.CCCR", 0);
  };
  start();
  board.run_ms(1000);
  CHECK((board.read("fdcan1.IR") & kWrapped) != 0);
  board.write("fdcan1.IR", kWrapped);
  CHECK((board.read("fdcan1.IR") & kWrapped) == 0);
  board.set("rcc.APB1RSTR1", 1u << 25);
  board.clear("rcc.APB1RSTR1", 1u << 25);
  CHECK((board.read("fdcan1.IR") & kWrapped) == 0);
  start();
  CHECK((board.read("fdcan1.IR") & kWrapped) == 0);
}
