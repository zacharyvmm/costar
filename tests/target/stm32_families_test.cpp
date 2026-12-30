// The boards of the F0, F3, G0, G4, L0, L4 and WB families: clocks, flash, shared
// interrupts and low power.
#include <doctest/doctest.h>

#include "costar_i2c.h"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kKey1 = 0x4567'0123, kKey2 = 0xCDEF'89AB;

// What each family's firmware does for the highest speed its RC oscillator or
// crystal gives, and that speed.
struct FullSpeed {
  std::string board;
  std::vector<std::pair<std::string, uint32_t>> writes;  // to set bits
  std::string ready_register;
  uint32_t ready;
  uint32_t switch_to, switched, status_mask;
  uint64_t hz;
};
const FullSpeed kFullSpeeds[] = {
    {"nucleo_l476rg", {{"rcc.PLLCFGR", 1 | 40u << 8 | 1u << 24}, {"rcc.CR", 1u << 24}, {"flash.ACR", 4}}, "rcc.CR", 1u << 25, 3, 0xC, 0xC, 80'000'000},
    {"nucleo_l432kc", {{"rcc.PLLCFGR", 1 | 40u << 8 | 1u << 24}, {"rcc.CR", 1u << 24}, {"flash.ACR", 4}}, "rcc.CR", 1u << 25, 3, 0xC, 0xC, 80'000'000},
    {"nucleo_g071rb", {{"rcc.PLLCFGR", 2 | 8u << 8 | 1u << 28 | 1u << 29}, {"rcc.CR", 1u << 24}, {"flash.ACR", 2}}, "rcc.CR", 1u << 25, 2, 0x10, 0x38, 64'000'000},
    {"nucleo_g0b1re", {{"rcc.PLLCFGR", 2 | 8u << 8 | 1u << 28 | 1u << 29}, {"rcc.CR", 1u << 24}, {"flash.ACR", 2}}, "rcc.CR", 1u << 25, 2, 0x10, 0x38, 64'000'000},
    {"nucleo_l073rz", {{"rcc.CR", 1}, {"rcc.CFGR", 1u << 18 | 1u << 22}, {"rcc.CR", 1u << 24}, {"flash.ACR", 1}}, "rcc.CR", 1u << 25, 3, 0xC, 0xC, 32'000'000},
    {"nucleo_f072rb", {{"rcc.CFGR", 10u << 18}, {"rcc.CR", 1u << 24}, {"flash.ACR", 1}}, "rcc.CR", 1u << 25, 2, 8, 0xC, 48'000'000},
    {"nucleo_f091rc", {{"rcc.CFGR", 10u << 18}, {"rcc.CR", 1u << 24}, {"flash.ACR", 1}}, "rcc.CR", 1u << 25, 2, 8, 0xC, 48'000'000},
    {"nucleo_f303re", {{"rcc.CFGR", 14u << 18 | 4u << 8}, {"rcc.CR", 1u << 24}, {"flash.ACR", 2}}, "rcc.CR", 1u << 25, 2, 8, 0xC, 64'000'000},
    {"nucleo_g474re", {{"rcc.PLLCFGR", 2 | 3u << 4 | 85u << 8 | 1u << 24}, {"rcc.CR", 1u << 24}, {"flash.ACR", 4}}, "rcc.CR", 1u << 25, 3, 0xC, 0xC, 170'000'000},
    {"nucleo_wb55rg", {{"rcc.CR", 1u << 8}, {"rcc.PLLCFGR", 2 | 1u << 4 | 16u << 8 | 1u << 28 | 1u << 29}, {"rcc.CR", 1u << 24}, {"flash.ACR", 3}}, "rcc.CR", 1u << 25, 3, 0xC, 0xC, 64'000'000},
};

void run_at_full_speed(TestBoard& board, const FullSpeed& speed) {
  for (const auto& [reg, bits] : speed.writes) {
    // A field that isn't 0 after a reset (PLLCFGR) is written as it is.
    if (reg == "rcc.PLLCFGR") board.write(reg, bits); else board.set(reg, bits);
    board.run_us(100);
  }
  board.wait(speed.ready_register, speed.ready, speed.ready);
  board.set("rcc.CFGR", speed.switch_to);
  board.wait("rcc.CFGR", speed.status_mask, speed.switched);
}

void unlock_flash(TestBoard& board) {
  board.write("flash.KEYR", kKey1);
  board.write("flash.KEYR", kKey2);
}

// The RTC's wake-up timer, on the LSI, after `ticks` + 1 of its cycles divided by 8.
void wake_up_after(TestBoard& board, uint32_t ticks) {
  board.clock({"pwr"});
  board.set("pwr.CR1", 1u << 8);
  board.set("rcc.CSR", 1);
  board.run_ms(1);
  board.set("rcc.BDCR", 2u << 8 | 1u << 15);
  board.write("rtc.WPR", 0xCA);
  board.write("rtc.WPR", 0x53);
  board.write("rtc.CR", 0);
  board.run_ms(1);
  board.write("rtc.WUTR", ticks);
  board.write("rtc.CR", 1u << 10 | 1u << 14 | 1);  // WUTE, WUTIE, RTCCLK / 8
}

// The boards whose RTC, clocked by RTCSEL in BDCR, has the registers of `rtc`.
struct RtcBoard {
  std::string board, dbp;  // PWR's register with DBP
};

// The RTC runs on the clock that RTCSEL chooses, at `per_second` of its ticks a second.
void start_calendar(TestBoard& board, const std::string& dbp, uint32_t rtcsel, uint32_t per_second) {
  board.clock({"pwr", "rtc"});
  board.set(dbp, 1u << 8);
  const bool is_l0 = dbp == "pwr.CR" && board.has("rcc.IOPENR");
  board.set(is_l0 ? "rcc.CSR" : "rcc.BDCR", is_l0 ? rtcsel << 16 | 1u << 18 : rtcsel << 8 | 1u << 15);
  const std::string status = board.has("rtc.ICSR") ? "rtc.ICSR" : "rtc.ISR";
  board.write("rtc.WPR", 0xCA);
  board.write("rtc.WPR", 0x53);
  board.set(status, 1u << 7);
  board.wait(status, 1u << 6, 1u << 6, 1000);
  board.write("rtc.PRER", per_second / 125 - 1);
  board.write("rtc.PRER", 124u << 16 | (per_second / 125 - 1));
  board.write("rtc.TR", 0);
  board.write("rtc.DR", 0x24'0101 | 1u << 13);
  board.clear(status, 1u << 7);
  board.write("rtc.WPR", 0xFF);
}

}  // namespace

TEST_CASE("stm32: F0, F1 and F3 clock control ignores reserved and read-only bits") {
  for (const char* name : {"nucleo_f072rb", "nucleo_f091rc", "nucleo_f103rb", "nucleo_f303re"}) {
    CAPTURE(name);
    TestBoard board(name);
    const uint32_t reset = board.read("rcc.CR");
    board.write("rcc.CR", reset | 0xFEF2'FF04u);  // reserved bits, HSICAL and the ready flags
    CHECK(board.read("rcc.CR") == reset);
    board.write("rcc.CR", 1 | 5u << 3 | 1u << 18);
    CHECK(board.read("rcc.CR") == ((reset & 0xFF03u) | 5u << 3 | 1u << 18));
  }
}

TEST_CASE("stm32 families: each runs at its full speed, with the wait states that it needs") {
  for (const FullSpeed& speed : kFullSpeeds) {
    CAPTURE(speed.board);
    TestBoard board(speed.board);
    run_at_full_speed(board, speed);
    CHECK(board.core_hz() == speed.hz);
    CHECK(board.warnings() == 0);
  }
}

// ── The L4's clocks ───────────────────────────────────────────────────

TEST_CASE("stm32l4 rcc: the MSI's ranges, and its discipline by the LSE") {
  TestBoard board("nucleo_l476rg");
  CHECK(board.core_hz() == 4'000'000);
  board.write("rcc.CR", (board.read("rcc.CR") & ~0xF0u) | 8u << 4 | 1u << 3);  // MSIRANGE, MSIRGSEL
  CHECK(board.core_hz() == 16'000'000);
  board.clock({"pwr"});
  board.set("pwr.CR1", 1u << 8);
  board.set("rcc.BDCR", 1);
  board.wait("rcc.BDCR", 2, 2);
  board.set("rcc.CR", 1u << 2);  // MSIPLLEN
  board.run_ms(1);
  CHECK(board.core_hz() == doctest::Approx(15'990'784).epsilon(0.0001));
}

TEST_CASE("stm32l4 rcc: a part may have a clock of its own") {
  TestBoard board("nucleo_l476rg");
  board.clock({"usart2", "gpioa"});
  board.set("rcc.CR", 1u << 8);
  board.wait("rcc.CR", 1u << 10, 1u << 10);
  board.write("rcc.CCIPR", 2u << 2);  // USART2 from the HSI: 16 MHz, while APB1 has 4
  board.write("usart2.BRR", 16'000'000 / 115'200);
  board.write("usart2.CR1", 1u << 3 | 1);
  board.write("usart2.TDR", 'x');
  CHECK(board.wait("usart2.ISR", 1u << 6, 1u << 6) == doctest::Approx(86'800).epsilon(0.02));
  CHECK(board.bytes("usart2") == Frame{'x'});
}

// ── The 48 MHz oscillator's trimming ──────────────────────────────────

// The HSI48 and the LSE run, and the clock recovery system has its bus clock.
void start_recovery_clocks(TestBoard& board) {
  board.clock({"pwr", "crs"});
  board.set("pwr.CR1", 1u << 8);
  board.set("rcc.BDCR", 1);
  board.wait("rcc.BDCR", 2, 2);
  board.set("rcc.CRRCR", 1);
  board.wait("rcc.CRRCR", 2, 2);
}

constexpr uint32_t kByLse = 1u << 28, kByUsb = 2u << 28;
constexpr uint32_t kCountOn = 1u << 5, kTrimsItself = 1u << 6;

TEST_CASE("stm32 crs: the LSE finds the 48 MHz oscillator right") {
  TestBoard board("nucleo_g474re");
  start_recovery_clocks(board);
  CHECK(board.read("crs.CR") == 0x4000);
  CHECK(board.read("crs.CFGR") == 0x2022'BB7F);
  board.write("crs.CFGR", kByLse | 3u << 16 | 1464);  // 48 MHz / 32768 Hz
  board.write("crs.CR", 0x4000 | kCountOn | kTrimsItself | 1);
  CHECK_FALSE(board.irq(75));
  board.run_us(70);  // the second pulse is the first with something to judge
  CHECK(board.irq(75));
  CHECK((board.read("crs.ISR") & 0x707) == 1);
  board.write("crs.ICR", 1);
  CHECK_FALSE(board.irq(75));
  board.run_us(31);
  CHECK(board.irq(75));

  board.run_ms(5'000);
  CHECK((board.read("crs.ISR") & 0x707) == 1);
  CHECK((board.read("crs.ISR") >> 16) <= 1);
  CHECK(board.read("crs.CR") == (0x4000 | kCountOn | kTrimsItself | 1));
  board.write("crs.CFGR", 0);
  CHECK(board.warnings("CFGR is written while the counter is enabled") == 1);
  CHECK(board.read("crs.CFGR") == (kByLse | 3u << 16 | 1464));
}

TEST_CASE("stm32 crs: a count that does not suit the pulses moves TRIM, or is an error") {
  TestBoard board("nucleo_l432kc");
  start_recovery_clocks(board);
  const auto start = [&](uint32_t count, uint32_t limit, uint32_t control) {
    board.write("crs.CR", 0x2000);
    board.write("crs.ICR", 0xF);
    board.write("crs.CFGR", kByLse | limit << 16 | count);
    board.write("crs.CR", 0x2000 | kCountOn | control);
  };
  const auto trim = [&] { return board.read("crs.CR") >> 8 & 0x3F; };

  start(1460, 2, kTrimsItself);  // 4 or 5 cycles too many: between 1 and 3 times the limit
  board.run_us(100);
  CHECK((board.read("crs.ISR") & 0x70F) == (1 | 8));
  CHECK((board.read("crs.ISR") & 1u << 15) == 0);
  CHECK(trim() < 32);
  CHECK(trim() >= 29);
  board.run_ms(10);
  CHECK(trim() == 0);
  CHECK((board.read("crs.ISR") & 0x704) == (4 | 1u << 10));  // ERRF, TRIMOVF

  start(1475, 2, kTrimsItself);  // 10 or 11 too few: two steps at a time
  board.run_ms(10);
  CHECK(trim() == 63);
  CHECK((board.read("crs.ISR") & 0x2) == 2);
  CHECK((board.read("crs.ISR") & 1u << 15) != 0);

  start(10'000, 2, 1u << 2);
  board.run_us(100);
  CHECK(board.irq(82));
  CHECK((board.read("crs.ISR") & 0x70F) == (4 | 1u << 8));  // SYNCERR
  CHECK(trim() == 32);
  start(100, 1, 1u << 2);
  CHECK_FALSE(board.irq(82));
  board.run_us(40);
  CHECK(board.irq(82));
  CHECK((board.read("crs.ISR") & 0x70F) == (4 | 8 | 1u << 9));  // SYNCMISS
}

TEST_CASE("stm32 crs: without a USB host only software gives pulses") {
  TestBoard board("nucleo_g0b1re");
  board.clock({"crs", "syscfg"});
  board.set("rcc.CR", 1u << 22);
  board.wait("rcc.CR", 1u << 23, 1u << 23);
  board.write("crs.CFGR", kByUsb | 34u << 16 | 47'999);
  board.write("crs.CR", 0x4000 | kCountOn | kTrimsItself | 1u << 3);
  board.run_ms(10);
  CHECK(board.read("crs.ISR") == 0);
  board.set("crs.CR", 1u << 7);
  CHECK((board.read("crs.CR") & 1u << 7) == 0);
  board.run_us(990);
  CHECK_FALSE(board.irq(4));
  board.run_us(11);
  CHECK(board.irq(4));
  CHECK(board.read("syscfg.ITLINE4") == 2);
  CHECK(board.read("crs.ISR") == 8);  // ESYNCF
  board.write("crs.CR", 0x4000);
  board.write("crs.CFGR", 47'999);
  board.write("crs.CR", 0x4000 | kCountOn);
  CHECK(board.unsupported("CRS_SYNC"));
}

// ── Flash ─────────────────────────────────────────────────────────────

TEST_CASE("stm32l4 flash: double words, pages in two banks, and what goes wrong") {
  TestBoard board("nucleo_l476rg");
  const uint32_t page = 0x0808'0800;  // the second one of bank 2
  unlock_flash(board);
  board.write("flash.CR", 1);
  board.write(page, 0x1111'2222);
  CHECK(board.read(page) == 0xFFFF'FFFF);  // half of a double word
  board.write(page + 4, 0x3333'4444);
  CHECK((board.read("flash.SR") & 1u << 16) != 0);
  CHECK(board.wait("flash.SR", 1u << 16, 0) == doctest::Approx(82'000).epsilon(0.01));
  CHECK(board.read(page) == 0x1111'2222);
  CHECK(board.read(page + 4) == 0x3333'4444);

  board.write(page, 1);
  board.write(page + 4, 1);
  CHECK((board.read("flash.SR") & 1u << 3) != 0);  // PROGERR: not erased
  board.write("flash.SR", 1u << 3);
  board.write(page + 8, 1, 2);
  CHECK((board.read("flash.SR") & 1u << 6) != 0);  // SIZERR
  board.write("flash.SR", 1u << 6);

  board.write("flash.CR", 1u << 1 | 1u << 3 | 1u << 11 | 1u << 16);  // PER, page 1, BKER, STRT
  board.wait("flash.SR", 1u << 16, 0);
  CHECK(board.read(page) == 0xFFFF'FFFF);
  CHECK((board.read("flash.SR") & 0xC3FA) == 0);
}

TEST_CASE("stm32g0 flash: one bank, and its interrupt") {
  TestBoard board("nucleo_g071rb");
  unlock_flash(board);
  board.write("flash.CR", 1 | 1u << 24);
  board.write(0x0801'F800, 1);
  board.write(0x0801'F804, 2);
  board.wait("flash.SR", 1u << 16, 0);
  CHECK(board.irq(3));
  board.write("flash.SR", 1);
  CHECK_FALSE(board.irq(3));
  board.write("flash.CR", 1u << 1 | 63u << 3 | 1u << 16);
  board.wait("flash.SR", 1u << 16, 0);
  CHECK(board.read(0x0801'F800) == 0xFFFF'FFFF);
}

TEST_CASE("stm32l0 flash: erased is 0, and the EEPROM takes any bytes") {
  TestBoard board("nucleo_l073rz");
  const uint32_t page = 0x0802'0000, eeprom = 0x0808'0000;
  CHECK(board.read(page) == 0);
  CHECK(board.read(eeprom) == 0);
  board.write(eeprom, 7, 1);
  CHECK(board.warnings("locked") == 1);
  board.write("flash.SR", 0x100);
  board.write("flash.PEKEYR", 0x89AB'CDEF);
  board.write("flash.PEKEYR", 0x0203'0405);
  board.write(eeprom + 1, 0x5A, 1);
  CHECK((board.read("flash.SR") & 1) == 1);
  board.wait("flash.SR", 1, 0);
  board.write(eeprom + 1, 0xA5, 1);
  board.wait("flash.SR", 1, 0);
  CHECK(board.read(eeprom) == 0xA500);

  board.write("flash.PRGKEYR", 0x8C9D'AEBF);
  board.write("flash.PRGKEYR", 0x1314'1516);
  board.write(page, 0x1234'5678);
  board.wait("flash.SR", 1, 0);
  CHECK(board.read(page) == 0x1234'5678);
  board.write(page, 0x1);
  CHECK((board.read("flash.SR") & 1u << 16) != 0);  // NOTZEROERR
  board.write("flash.SR", 1u << 16);
  board.write("flash.PECR", 1u << 9 | 1u << 3);  // ERASE, PROG
  board.write(page, 0);
  board.wait("flash.SR", 1, 0);
  CHECK(board.read(page) == 0);
}

// ── Shared interrupts ─────────────────────────────────────────────────

TEST_CASE("stm32g0 syscfg: which of a line's parts wants an interrupt") {
  TestBoard board("nucleo_g071rb");
  board.clock({"usart3", "usart4", "syscfg"});
  CHECK_FALSE(board.irq(29));
  board.write("usart4.CR1", 1u << 7 | 1u << 3 | 1);  // TXEIE
  CHECK(board.irq(29));
  CHECK(board.read("syscfg.ITLINE29") == 2);
  board.write("usart3.CR1", 1u << 7 | 1u << 3 | 1);
  CHECK(board.read("syscfg.ITLINE29") == 3);
  board.write("usart4.CR1", 1u << 3 | 1);
  CHECK(board.irq(29));
  CHECK(board.read("syscfg.ITLINE29") == 1);
  board.write("usart3.CR1", 1);
  CHECK_FALSE(board.irq(29));
}

TEST_CASE("stm32g0 exti: the port is chosen in EXTI itself, and edges have their own flags") {
  TestBoard board("nucleo_g071rb");
  board.clock({"gpioc"});
  board.write("exti.EXTICR4", 2u << 8);  // line 13: port C
  board.write("exti.IMR1", 1u << 13);
  board.write("exti.FTSR1", 1u << 13);
  board.write("exti.RTSR1", 1u << 13);
  board.input("gpioc", 0, 0);
  CHECK(board.irq(7));
  CHECK(board.read("exti.FPR1") == 1u << 13);
  CHECK(board.read("exti.RPR1") == 0);
  board.write("exti.FPR1", 1u << 13);
  CHECK_FALSE(board.irq(7));
  board.input("gpioc", 0, 1u << 13);
  CHECK(board.read("exti.RPR1") == 1u << 13);
}

// ── Low power ─────────────────────────────────────────────────────────

TEST_CASE("stm32l4 pwr: the RTC ends stop 2, and the chip goes on at the MSI") {
  TestBoard board("nucleo_l476rg");
  run_at_full_speed(board, kFullSpeeds[0]);
  board.clock({"tim2"});
  board.write("tim2.CR1", 1);
  wake_up_after(board, 39);  // 10 ms of a 32 kHz LSI
  board.write("exti.IMR1", 1u << 20);
  board.write("exti.RTSR1", 1u << 20);
  board.write("pwr.CR1", 1u << 8 | 2);  // stop 2
  board.sleep_deeply();
  const uint32_t count = board.peek("tim2.CNT");
  board.run_ms(5);
  CHECK(board.core().clock_stopped);
  CHECK_FALSE(board.irq(3));
  CHECK(board.peek("tim2.CNT") == count);
  board.run_ms(6);
  CHECK(board.irq(3));
  board.sleep_deeply(false);
  CHECK_FALSE(board.core().clock_stopped);
  CHECK((board.read("rcc.CFGR") & 0xC) == 0);         // the MSI
  CHECK((board.read("rcc.CR") & 1u << 24) == 0);  // the PLL is off
  CHECK(board.core_hz() == 4'000'000);
  CHECK(board.core().resets == 1);
}

TEST_CASE("stm32l4 pwr: standby keeps the backup domain, and SRAM2 if it is asked to") {
  for (const bool keeps : {false, true}) {
    CAPTURE(keeps);
    TestBoard board("nucleo_l476rg");
    board.write(0x2000'0000, 0xCAFE'0001);
    board.write(0x1000'0000, 0xCAFE'0002);
    wake_up_after(board, 39);
    board.write("rtc.BKP3R", 0xCAFE'0003);
    if (keeps) board.set("pwr.CR3", 1u << 8);  // RRS
    board.write("pwr.CR1", 1u << 8 | 3);
    board.write("rtc.ISR", 0);
    board.sleep_deeply();
    board.run_ms(5);
    CHECK(board.core().resets == 1);
    board.run_ms(6);
    REQUIRE(board.core().resets == 2);
    board.clock({"pwr"});
    CHECK((board.read("pwr.SR1") & (1u << 8 | 1u << 15)) == (1u << 8 | 1u << 15));  // SBF, WUFI
    CHECK(board.read(0x2000'0000) != 0xCAFE'0001);
    CHECK((board.read(0x1000'0000) == 0xCAFE'0002) == keeps);
    CHECK(board.read("rtc.BKP3R") == 0xCAFE'0003);
    CHECK(board.core_hz() == 4'000'000);
  }
}

TEST_CASE("stm32l4 pwr: a wake-up pin ends shutdown, which leaves no standby flag") {
  TestBoard board("nucleo_l476rg");
  board.clock({"pwr"});
  board.set("pwr.CR3", 1u << 1);  // WKUP2: PC13
  board.set("pwr.CR4", 1u << 1);  // falling
  board.write("pwr.SCR", 0x1F);
  board.write("pwr.CR1", 4);
  board.sleep_deeply();
  board.run_ms(100);
  CHECK(board.core().resets == 1);
  board.input("gpioc", 0, 0);
  board.run_ns(1);
  CHECK(board.core().resets == 2);
  board.clock({"pwr"});
  CHECK((board.read("pwr.SR1") & 1u << 8) == 0);
}

TEST_CASE("stm32l4: an LPUART on the LSE receives in stop mode") {
  TestBoard board("nucleo_l476rg");
  board.clock({"pwr", "lpuart1"});
  board.set("pwr.CR1", 1u << 8);
  board.set("rcc.BDCR", 1);
  board.wait("rcc.BDCR", 2, 2);
  board.write("rcc.CCIPR", 3u << 10);
  board.write("lpuart1.BRR", 256 * 32'768 / 9'600);
  board.write("lpuart1.CR1", 1u << 5 | 1u << 2 | 1u << 1 | 1);  // RXNEIE, RE, UESM, UE
  board.write("exti.IMR1", 1u << 31);
  board.run_ms(1);
  board.sleep_deeply();
  board.receive("lpuart1", {'!'});
  board.run_ms(3);
  CHECK(board.irq(70));
  board.sleep_deeply(false);
  CHECK((board.read("lpuart1.RDR") & 0xFF) == '!');
}

TEST_CASE("stm32 families: a pin wakes each from stop mode") {
  struct Case {
    std::string board, ports, clock;
    unsigned irq;
  };
  for (const Case& c : {Case{"nucleo_f072rb", "syscfg.EXTICR4", "syscfg", 7}, Case{"nucleo_f303re", "syscfg.EXTICR4", "syscfg", 40},
                        Case{"nucleo_l073rz", "syscfg.EXTICR4", "syscfg", 7}, Case{"nucleo_g474re", "syscfg.EXTICR4", "syscfg", 40},
                        Case{"nucleo_wb55rg", "syscfg.EXTICR4", "syscfg", 40}}) {
    CAPTURE(c.board);
    TestBoard board(c.board);
    board.clock({"gpioc", c.clock});
    board.input("gpioc", 0, 0);
    board.write(c.ports, 2u << 4);
    board.write("exti.IMR1", 1u << 13);
    board.write("exti.RTSR1", 1u << 13);
    board.sleep_deeply();
    CHECK(board.core().clock_stopped);
    board.run_ms(10);
    board.input("gpioc", 0, 1u << 13);
    CHECK(board.irq(c.irq));
    board.sleep_deeply(false);
    CHECK_FALSE(board.core().clock_stopped);
  }
}

// ── Clocks through stop modes and resets ──────────────────────────────

TEST_CASE("stm32 families: an RTC on the HSE stands still in stop mode, where that is off") {
  for (const RtcBoard& c : {RtcBoard{"nucleo_l476rg", "pwr.CR1"}, {"nucleo_g071rb", "pwr.CR1"}, {"nucleo_g474re", "pwr.CR1"},
                            {"nucleo_wb55rg", "pwr.CR1"}, {"nucleo_l073rz", "pwr.CR"}, {"nucleo_f072rb", "pwr.CR"},
                            {"nucleo_f303re", "pwr.CR"}}) {
    CAPTURE(c.board);
    TestBoard board(c.board, [](BoardSpec& spec) { part_of(spec, "rcc").params["hse_hz"] = int64_t{8'000'000}; });
    board.set("rcc.CR", 1u << 16);
    board.wait("rcc.CR", 1u << 17, 1u << 17);
    start_calendar(board, c.dbp, 3, 8'000'000 / (c.board == "nucleo_l073rz" ? 2 : 32));
    board.run_ms(3'000);
    CHECK(board.peek("rtc.TR") == 3);
    if (c.board == "nucleo_l476rg") board.set("pwr.CR1", 2);  // stop 2
    board.sleep_deeply();
    REQUIRE(board.core().clock_stopped);
    board.run_ms(10'000);
    CHECK(board.peek("rtc.TR") == 3);
    board.sleep_deeply(false);
    board.run_ms(1'000);
    CHECK(board.peek("rtc.TR") == 3);  // the HSE is still off
    board.set("rcc.CR", 1u << 16);
    board.run_ms(2'100);
    CHECK(board.peek("rtc.TR") == 5);
  }
}

// RM0351, "RTC clock": "When the RTC clock is LSE or LSI, the RTC remains clocked and functional
// under system reset."  The same in RM0394, RM0440, RM0434 and RM0444.
TEST_CASE("stm32 families: the L4's, G4's, WB's and G0's RTC keeps the LSI on through a reset") {
  for (const char* name : {"nucleo_l476rg", "nucleo_l432kc", "nucleo_g071rb", "nucleo_g0b1re", "nucleo_g474re", "nucleo_wb55rg"}) {
    CAPTURE(name);
    TestBoard board(name);
    board.set("rcc.CSR", 1);
    board.wait("rcc.CSR", 2, 2);
    start_calendar(board, "pwr.CR1", 2, 32'000);
    board.run_ms(3'000);
    CHECK(board.peek("rtc.TR") == 3);
    board.system().reset();
    CHECK((board.read("rcc.CSR") & 3) == 2);  // LSIRDY without LSION
    board.run_ms(4'000);
    CHECK(board.peek("rtc.TR") == 7);
    // It is the RTC that asks for it.
    board.clock({"pwr"});
    board.set("pwr.CR1", 1u << 8);
    board.set("rcc.BDCR", 1u << 16);
    CHECK((board.read("rcc.CSR") & 3) == 0);
  }
}

// RM0367, "LSI clock": "The LSI oscillator is stopped by system reset".  RM0091 and RM0316 promise
// a running RTC for the LSE alone.
TEST_CASE("stm32 families: the L0's, F0's and F3's RTC stops at a reset if it is on the LSI") {
  for (const char* name : {"nucleo_l073rz", "nucleo_f072rb", "nucleo_f091rc", "nucleo_f303re"}) {
    CAPTURE(name);
    TestBoard board(name);
    const uint32_t lsi_hz = std::string(name) == "nucleo_l073rz" ? 37'000 : 40'000;
    board.set("rcc.CSR", 1);
    board.wait("rcc.CSR", 2, 2);
    start_calendar(board, "pwr.CR", 2, lsi_hz);
    board.run_ms(3'000);
    CHECK(board.peek("rtc.TR") == 3);
    board.system().reset();
    CHECK((board.read("rcc.CSR") & 3) == 0);
    board.run_ms(4'000);
    CHECK(board.peek("rtc.TR") == 3);
    board.set("rcc.CSR", 1);
    board.run_ms(2'100);
    CHECK(board.peek("rtc.TR") == 5);
  }
}

TEST_CASE("stm32 families: stop mode switches the HSI48 off, and its enable bit with it") {
  struct Case {
    std::string board, reg;
    uint32_t on, ready;
  };
  for (const Case& c : {Case{"nucleo_l432kc", "rcc.CRRCR", 1, 2}, Case{"nucleo_g474re", "rcc.CRRCR", 1, 2}, Case{"nucleo_wb55rg", "rcc.CRRCR", 1, 2},
                        Case{"nucleo_g0b1re", "rcc.CR", 1u << 22, 1u << 23}, Case{"nucleo_f072rb", "rcc.CR2", 1u << 16, 1u << 17}}) {
    CAPTURE(c.board);
    TestBoard board(c.board);
    board.set(c.reg, c.on);
    board.wait(c.reg, c.ready, c.ready);
    board.sleep_deeply();
    board.run_ms(1);
    board.sleep_deeply(false);
    CHECK((board.read(c.reg) & (c.on | c.ready)) == 0);
    board.set(c.reg, c.on);
    board.wait(c.reg, c.ready, c.ready);
  }
}

// ── Clocks that RCC knows by a part's name ────────────────────────────

TEST_CASE("stm32f3 rcc: each pair of converters has a prescaler of its own") {
  TestBoard board("nucleo_f303re");
  run_at_full_speed(board, kFullSpeeds[7]);
  board.clock({"adc1", "adc3"});
  // ADC12PRES: the PLL's 64 MHz; ADC34PRES: divided by 8.
  board.write("rcc.CFGR2", 16u << 4 | 20u << 9);
  const auto conversion_time = [&](const std::string& adc) {
    board.write(adc + ".CR", 0);
    board.write(adc + ".CR", 1u << 28);  // the voltage regulator
    board.run_us(10);
    board.set(adc + ".CR", 1);
    board.wait(adc + ".ISR", 1, 1);
    board.write(adc + ".SQR1", 1u << 6);
    board.write(adc + ".SMPR1", 7u << 3);  // 601.5 cycles, and 12.5 to convert
    board.set(adc + ".CR", 1u << 2);
    return board.wait(adc + ".ISR", 1u << 2, 1u << 2);
  };
  for (const char* adc : {"adc1", "adc2"}) CHECK_MESSAGE(conversion_time(adc) == doctest::Approx(614 * 1000 / 64).epsilon(0.02), adc);
  for (const char* adc : {"adc3", "adc4"}) CHECK_MESSAGE(conversion_time(adc) == doctest::Approx(614 * 1000 / 8).epsilon(0.02), adc);
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 rcc: a board with a part whose clock no rule tells is refused") {
  struct Case {
    std::string board, type, part, rcc = {};
  };
  for (const Case& c : {Case{"nucleo_f103rb", "stm32-adc", "adc9"}, Case{"nucleo_f303re", "stm32-adc-v3", "adc9"},
                        Case{"nucleo_f072rb", "stm32-usart-v2", "usart9"}, Case{"nucleo_l073rz", "stm32-i2c-v2", "i2c9"},
                        Case{"nucleo_l476rg", "stm32-adc-v3", "adc9"}, Case{"nucleo_l476rg", "stm32-fdcan", "fdcan1"},
                        Case{"nucleo_g474re", "stm32-lptim", "lptim9"}, Case{"nucleo_wb55rg", "stm32-usart-v2", "usart9"},
                        Case{"nucleo_g071rb", "stm32-usart-v2", "usart9"}, Case{"nucleo_g071rb", "stm32-fdcan", "fdcan1"},
                        Case{"nucleo_f446re", "stm32-adc", "adc9", "stm32-rcc-f7"},
                        Case{"nucleo_f446re", "stm32-sdmmc-v2", "sdmmc3", "stm32-rcc-f7"},
                        Case{"nucleo_f446re", "stm32-usart-v2", "usart9", "stm32-rcc-h7"}}) {
    CAPTURE(c.board);
    CAPTURE(c.part);
    const auto with_part = [&](BoardSpec& spec) {
      if (!c.rcc.empty()) part_of(spec, "rcc").type = c.rcc, part_of(spec, "rcc").params.clear();
      spec.peripherals.push_back({.type = c.type, .name = c.part, .base = 0x4800'F000, .size = 0x400, .params = {{"clock", std::string("apb1:31")}}});
      if (c.type == "stm32-fdcan") spec.peripherals.back().params["ram"] = int64_t{0x2000'0000};
    };
    std::string said;
    try {
      TestBoard board(c.board, with_part);
    } catch (const std::invalid_argument& error) {
      said = error.what();
    }
    CHECK_MESSAGE(said.find("which clock " + c.part) != std::string::npos, said);
  }
}

// RM0444, 5.4.22: CCIPR2, with USART3SEL and LPUART2SEL in CCIPR, is of the G0B1 and G0C1.
TEST_CASE("stm32g0 rcc: a G071 has the clocks of its parts without CCIPR2") {
  TestBoard g071("nucleo_g071rb"), g0b1("nucleo_g0b1re");
  CHECK_FALSE(g071.has("rcc.CCIPR2"));
  CHECK(g0b1.has("rcc.CCIPR2"));
}

TEST_CASE("stm32f1 flash: a second bank with registers of its own isn't modelled, and says so") {
  const auto larger = [](BoardSpec& spec) {
    part_of(spec, "flash").params["size_kb"] = int64_t{1024};
    part_of(spec, "flash_array").size = 0x10'0000;
  };
  CHECK_THROWS_WITH_AS(TestBoard("nucleo_f103rb", larger), doctest::Contains("second bank"), std::invalid_argument);
}

TEST_CASE("stm32l4 rcc: I2C4's clock is chosen in CCIPR2, where the chip has them") {
  TestBoard board("nucleo_l476rg", [](BoardSpec& spec) {
    part_of(spec, "rcc").params["ccipr2"] = true;
    PeripheralSpec fourth = part_of(spec, "i2c3");
    fourth.name = "i2c4";
    fourth.base = 0x4000'8400;
    fourth.params["clock"] = std::string("apb1h:1");
    fourth.irqs = {83, 84};
    spec.peripherals.push_back(fourth);
  });
  board.set("rcc.CR", 1u << 8);  // HSI, 16 MHz; the bus has the MSI's 4 MHz
  board.wait("rcc.CR", 1u << 10, 1u << 10);
  board.clock({"i2c4"});
  // How long an address takes that no device has.
  board.answer("i2c4", [](const Frame& request) { return std::vector<Frame>{{request[0], request[1], request[2], COSTAR_I2C_NACK_ADDRESS}}; });
  const auto address_time = [&](uint32_t choice) {
    board.write("rcc.CCIPR2", choice);
    board.write("i2c4.CR1", 0);
    board.write("i2c4.TIMINGR", 99u << 8 | 99);
    board.write("i2c4.CR1", 1);
    board.write("i2c4.CR2", 0x55u << 1 | 1u << 25 | 1u << 13);
    return board.wait("i2c4.ISR", 1u << 5, 1u << 5);
  };
  const double on_bus = static_cast<double>(address_time(0));
  CHECK(on_bus / static_cast<double>(address_time(2)) == doctest::Approx(4).epsilon(0.05));
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32wb rng: it may run on the LSI") {
  TestBoard board("nucleo_wb55rg");
  board.set("rcc.CSR", 1);
  board.wait("rcc.CSR", 2, 2);
  board.set("rcc.CCIPR", 1u << 30);  // RNGSEL
  board.clock({"rng"});
  board.write("rng.CR", 1u << 2);
  CHECK(board.wait("rng.SR", 1, 1) == doctest::Approx(40 * 1e9 / 32'000).epsilon(0.01));
  CHECK(board.warnings() == 0);
}

// ── Protected flash ───────────────────────────────────────────────────

namespace {

void unlock_options(TestBoard& board) {
  board.write("flash.OPTKEYR", 0x0819'2A3B);
  board.write("flash.OPTKEYR", 0x4C5D'6E7F);
}

constexpr uint32_t kErase1 = 1u << 2, kErase2 = 1u << 15, kEraseStart = 1u << 16, kWriteProtected = 1u << 4;
constexpr uint32_t kPageErase = 1u << 1, kSequenceError = 1u << 7;
constexpr uint32_t kBusy1 = 1u << 16, kBusy2 = 1u << 17, kConfigBusy = 1u << 18;

void end_operation(TestBoard& board) { board.wait("flash.SR", kBusy1 | kBusy2, 0); }

// What the option registers were given goes to the option bytes, and from there to the chip.
void load_options(TestBoard& board) {
  board.write("flash.CR", 1u << 17);  // OPTSTRT
  end_operation(board);
  board.write("flash.CR", 1u << 27);  // OBL_LAUNCH
  board.run_us(1);
  unlock_flash(board);
}

void set_option(TestBoard& board, const std::string& reg, uint32_t value) {
  unlock_flash(board);
  unlock_options(board);
  board.write(reg, value);
  load_options(board);
}

void program(TestBoard& board, uint32_t address, uint32_t value) {
  board.write("flash.CR", 1);
  board.write(address, value);
  board.write(address + 4, value);
  end_operation(board);
  board.write("flash.CR", 0);
}

}  // namespace

// RM0351, "Flash main memory erase sequences": "If the bank to erase or if one of the banks to erase
// contains a write-protected area (by WRP or PCROP), WRPERR is set and the mass erase request is
// aborted (for both banks if both are selected)."
TEST_CASE("stm32 flash: a mass erase with a protected page does nothing, in any bank") {
  struct Case {
    std::string board;
    uint32_t page_size, second_bank;  // 0: one bank
  };
  for (const Case& c : {Case{"nucleo_l476rg", 0x800, 0x8'0000}, Case{"nucleo_l432kc", 0x800, 0}, Case{"nucleo_g071rb", 0x800, 0},
                        Case{"nucleo_g0b1re", 0x800, 0x4'0000}, Case{"nucleo_g474re", 0x800, 0x4'0000}, Case{"nucleo_wb55rg", 0x1000, 0}}) {
    for (const bool in_second : {false, true}) {
      if (in_second && c.second_bank == 0) continue;
      CAPTURE(c.board);
      CAPTURE(in_second);
      TestBoard board(c.board);
      unlock_flash(board);
      board.write("flash.CR", 1u << 30 | 1);
      std::vector<uint32_t> pages = {0x0800'0000 + 5 * c.page_size};
      if (c.second_bank != 0) pages.push_back(pages[0] + c.second_bank);
      for (const uint32_t page : pages) {
        board.write(page, 0x1111'2222);
        board.write(page + 4, 0x3333'4444);
        end_operation(board);
      }
      unlock_options(board);
      board.write(in_second ? "flash.WRP2BR" : "flash.WRP1BR", 7u << 16 | 7);  // another page than those
      load_options(board);
      const uint32_t both = kErase1 | (c.second_bank != 0 ? kErase2 : 0);
      board.write("flash.CR", both);
      board.write("flash.CR", both | kEraseStart);
      CHECK(board.read("flash.SR") == kWriteProtected);  // and it isn't busy
      for (const uint32_t page : pages) CHECK(board.read(page) == 0x1111'2222);
      board.write("flash.SR", kWriteProtected);

      board.write("flash.CR", (in_second ? kErase2 : kErase1) | kEraseStart);
      CHECK(board.read("flash.SR") == kWriteProtected);
      CHECK(board.read(pages[in_second ? 1 : 0]) == 0x1111'2222);
      board.write("flash.SR", kWriteProtected);
      if (c.second_bank == 0) continue;
      // The bank without a protected page.
      board.write("flash.CR", (in_second ? kErase1 : kErase2) | kEraseStart);
      end_operation(board);
      CHECK(board.read("flash.SR") == 0);
      CHECK(board.read(pages[in_second ? 0 : 1]) == 0xFFFF'FFFF);
      CHECK(board.read(pages[in_second ? 1 : 0]) == 0x1111'2222);
    }
  }
}

TEST_CASE("stm32 flash: a protected page is neither programmed nor erased") {
  for (const char* name : {"nucleo_l476rg", "nucleo_g071rb", "nucleo_wb55rg"}) {
    CAPTURE(name);
    TestBoard board(name);
    unlock_flash(board);
    unlock_options(board);
    board.write("flash.WRP1AR", 2u << 16 | 2);
    load_options(board);
    const uint32_t page = 0x0800'0000 + 2 * (std::string(name) == "nucleo_wb55rg" ? 0x1000 : 0x800);
    board.write("flash.CR", 1);
    board.write(page, 1);
    board.write(page + 4, 2);
    CHECK(board.read("flash.SR") == kWriteProtected);
    CHECK(board.read(page) == 0xFFFF'FFFF);
    board.write("flash.SR", kWriteProtected);
    board.write("flash.CR", 1u << 1 | 2u << 3 | kEraseStart);
    CHECK(board.read("flash.SR") == kWriteProtected);
  }
}

TEST_CASE("stm32l4 flash: code protection isn't modelled, and says so") {
  TestBoard board("nucleo_l476rg");
  unlock_flash(board);
  unlock_options(board);
  board.write("flash.PCROP2SR", 0x100);
  CHECK_FALSE(board.system().stopped());
  board.write("flash.PCROP2ER", 0x1FF);
  CHECK_FALSE(board.system().stopped());
  board.write("flash.CR", 1u << 17);  // OPTSTRT
  CHECK(board.unsupported("PCROP"));
}

// ── What the option bytes make of the flash ───────────────────────────

// RM0440, 3.3.1: with DBANK = 0 a G4's 512 KB are 128 pages of 4 KB.
TEST_CASE("stm32g4 flash: with DBANK = 0 there is one bank of pages twice as large") {
  TestBoard board("nucleo_g474re");
  constexpr uint32_t kTwoBanks = 1u << 22;
  const uint32_t options = board.read("flash.OPTR");
  REQUIRE((options & kTwoBanks) != 0);
  unlock_flash(board);
  const uint32_t page1[] = {0x0800'1000, 0x0800'1FF8}, others[] = {0x0800'0800, 0x0800'2000, 0x0804'0800};
  for (const uint32_t address : page1) program(board, address, 0x1111'2222);
  for (const uint32_t address : others) program(board, address, 0x3333'4444);

  // Programmed but not loaded, they change nothing yet.
  unlock_options(board);
  board.write("flash.OPTR", options & ~kTwoBanks);
  board.write("flash.CR", 1u << 17);
  end_operation(board);
  board.write("flash.CR", kPageErase | 0u << 3 | kEraseStart);
  end_operation(board);
  CHECK(board.read(0x0800'1000) == 0x1111'2222);

  board.write("flash.CR", 1u << 27);
  board.run_us(1);
  CHECK((board.read("flash.OPTR") & kTwoBanks) == 0);
  unlock_flash(board);
  board.write("flash.CR", kPageErase | 1u << 3 | kEraseStart);
  end_operation(board);
  CHECK(board.read("flash.SR") == 0);
  for (const uint32_t address : page1) CHECK(board.read(address) == 0xFFFF'FFFF);
  for (const uint32_t address : others) CHECK(board.read(address) == 0x3333'4444);
  board.write("flash.CR", kPageErase | 127u << 3 | kEraseStart);  // the last
  end_operation(board);
  CHECK(board.read("flash.SR") == 0);

  // "When DBANK = 0, if only the MERA or the MERB bit is set, PGSERR is set and no erase operation is performed."
  for (const uint32_t one : {kErase1, kErase2}) {
    board.write("flash.CR", one | kEraseStart);
    CHECK(board.read("flash.SR") == kSequenceError);
    board.write("flash.SR", kSequenceError);
  }
  CHECK(board.read(others[0]) == 0x3333'4444);
  board.write("flash.CR", kErase1 | kErase2 | kEraseStart);
  end_operation(board);
  for (const uint32_t address : others) CHECK(board.read(address) == 0xFFFF'FFFF);
}

// RM0440, 3.5.4: with DBANK = 0 all four areas are of the one bank, in its 4 KB pages.
TEST_CASE("stm32g4 flash: with DBANK = 0 every area of write protection counts in 4 KB pages") {
  for (const char* area : {"flash.WRP1AR", "flash.WRP1BR", "flash.WRP2AR", "flash.WRP2BR"}) {
    CAPTURE(area);
    TestBoard board("nucleo_g474re");
    unlock_flash(board);
    unlock_options(board);
    board.write("flash.OPTR", board.read("flash.OPTR") & ~(1u << 22));
    board.write(area, 3u << 16 | 3);
    load_options(board);
    for (const auto& [address, is_protected] : {std::pair{0x0800'2FF8u, false}, {0x0800'3000u, true}, {0x0800'3FF8u, true}, {0x0800'4000u, false}, {0x0804'1800u, false}}) {
      CAPTURE(address);
      program(board, address, 5);
      CHECK(board.read("flash.SR") == (is_protected ? kWriteProtected : 0));
      CHECK(board.read(address) == (is_protected ? 0xFFFF'FFFF : 5));
      board.write("flash.SR", kWriteProtected);
    }
    board.write("flash.CR", kPageErase | 3u << 3 | kEraseStart);
    CHECK(board.read("flash.SR") == kWriteProtected);
    board.write("flash.SR", kWriteProtected);
    board.write("flash.CR", kErase1 | kErase2 | kEraseStart);
    CHECK(board.read("flash.SR") == kWriteProtected);
  }
}

// RM0444, FLASH_SR: BSY1 and BSY2 are of an operation in bank 1 and in bank 2.
TEST_CASE("stm32g0 flash: each bank of a G0B1 has a busy flag") {
  struct Case {
    uint32_t control, busy;
  };
  constexpr uint32_t kBank2 = 1u << 13;
  for (const auto& [control, busy] : {Case{kErase1, kBusy1}, Case{kErase2, kBusy2}, Case{kErase1 | kErase2, kBusy1 | kBusy2},
                                      Case{kPageErase | 5u << 3, kBusy1}, Case{kPageErase | 5u << 3 | kBank2, kBusy2}}) {
    CAPTURE(control);
    TestBoard board("nucleo_g0b1re");
    unlock_flash(board);
    board.write("flash.CR", control);
    CHECK(board.read("flash.SR") == 0);
    board.write("flash.CR", control | kEraseStart);
    CHECK(board.read("flash.SR") == (busy | kConfigBusy));
    end_operation(board);
    CHECK(board.read("flash.SR") == 0);
  }
  TestBoard board("nucleo_g0b1re");
  unlock_flash(board);
  for (const auto& [address, busy] : {std::pair{0x0803'F000u, kBusy1}, {0x0804'0000u, kBusy2}}) {
    board.write("flash.CR", 1);
    board.write(address, 1);
    CHECK(board.read("flash.SR") == kConfigBusy);  // waits for the second word
    board.write(address + 4, 2);
    CHECK(board.read("flash.SR") == (busy | kConfigBusy));
    end_operation(board);
  }
}

// RM0351, table 9: with DUALBANK = 0 the pages of a smaller L4's second half are the only bank's.
TEST_CASE("stm32l4 flash: 512 KB are one bank with DUALBANK = 0") {
  const auto halve = [](BoardSpec& spec) {
    part_of(spec, "flash").params["size_kb"] = int64_t{512};
    part_of(spec, "flash_array").size = 0x8'0000;
  };
  for (const bool two : {true, false}) {
    CAPTURE(two);
    TestBoard board("nucleo_l476rg", halve);
    set_option(board, "flash.OPTR", two ? board.read("flash.OPTR") | 1u << 21 : board.read("flash.OPTR") & ~(1u << 21));
    program(board, 0x0804'0000, 7);
    board.write("flash.CR", kPageErase | (two ? 1u << 11 : 128u << 3) | kEraseStart);
    end_operation(board);
    CHECK(board.read("flash.SR") == 0);
    CHECK(board.read(0x0804'0000) == 0xFFFF'FFFF);
    program(board, 0x0804'0000, 7);
    board.write("flash.CR", kErase1 | kEraseStart);
    end_operation(board);
    CHECK(board.read(0x0804'0000) == (two ? 7 : 0xFFFF'FFFF));
  }
}

// RM0444, 3.4.1: "When the option registers are read, they return the content which was loaded at last OBL."
TEST_CASE("stm32 flash: the option bytes act, and on the G0 and WB are read, once they are loaded") {
  for (const char* name : {"nucleo_l476rg", "nucleo_g474re", "nucleo_g071rb", "nucleo_g0b1re", "nucleo_wb55rg"}) {
    CAPTURE(name);
    const bool reads_loaded = std::string(name).starts_with("nucleo_g0") || std::string(name) == "nucleo_wb55rg";
    TestBoard board(name);
    unlock_flash(board);
    unlock_options(board);
    const uint32_t before = board.read("flash.WRP1AR");
    board.write("flash.WRP1AR", 6u << 16 | 6);
    CHECK(board.read("flash.WRP1AR") == (reads_loaded ? before : 6u << 16 | 6));
    const uint32_t page = 0x0800'0000 + 6 * (std::string(name) == "nucleo_wb55rg" ? 0x1000 : 0x800);
    program(board, page, 1);
    CHECK(board.read("flash.SR") == 0);
    board.write("flash.CR", 1u << 17);
    end_operation(board);
    program(board, page + 8, 1);
    CHECK(board.read("flash.SR") == 0);
    board.write("flash.CR", 1u << 27);
    board.run_us(1);
    unlock_flash(board);
    CHECK((board.read("flash.WRP1AR") & 0x7F'007F) == (6u << 16 | 6));
    program(board, page + 16, 1);
    CHECK(board.read("flash.SR") == kWriteProtected);
  }
}

// "PGSERR is set if ... in the page erase sequence: PG, FSTPG, MER1 and MER2 are not cleared when PER is set", and so on.
TEST_CASE("stm32 flash: two operations at once are none") {
  for (const char* name : {"nucleo_l476rg", "nucleo_g474re", "nucleo_g071rb", "nucleo_wb55rg"}) {
    CAPTURE(name);
    TestBoard board(name);
    unlock_flash(board);
    program(board, 0x0800'5000, 9);
    for (const uint32_t control : {kPageErase | kErase1, kPageErase | 1u, kErase1 | 1u}) {
      CAPTURE(control);
      board.write("flash.CR", control | kEraseStart);
      CHECK(board.read("flash.SR") == kSequenceError);
      board.write("flash.SR", kSequenceError);
    }
    board.write("flash.CR", kPageErase | 1);
    board.write(0x0800'6000, 1);
    CHECK((board.read("flash.SR") & kSequenceError) != 0);
    CHECK(board.read(0x0800'5000) == 9);
    CHECK(board.read(0x0800'6000) == 0xFFFF'FFFF);
  }
}

TEST_CASE("stm32 flash: exchanged banks and watchdogs from the option bytes aren't modelled, and say so") {
  struct Case {
    std::string board;
    uint32_t cleared, set;
  };
  for (const Case& c : {Case{"nucleo_l476rg", 0, 1u << 20}, Case{"nucleo_g474re", 0, 1u << 20}, Case{"nucleo_g0b1re", 1u << 20, 0},
                        Case{"nucleo_l476rg", 1u << 16, 0}, Case{"nucleo_wb55rg", 1u << 19, 0}}) {
    CAPTURE(c.board);
    TestBoard board(c.board);
    unlock_flash(board);
    unlock_options(board);
    board.write("flash.OPTR", (board.read("flash.OPTR") & ~c.cleared) | c.set);
    board.write("flash.CR", 1u << 17);
    end_operation(board);
    CHECK_FALSE(board.system().stopped());
    board.write("flash.CR", 1u << 27);
    board.run_us(1);
    CHECK(board.unsupported("option bytes"));
  }
}

// The time of an operation that ends after the last time there is.
TEST_CASE("stm32 flash: an operation just before the end of time stays busy") {
  struct Case {
    std::string board;
    unsigned width;
  };
  for (const Case& c : {Case{"nucleo_f103rb", 2}, Case{"nucleo_f072rb", 2}, Case{"nucleo_l476rg", 4},
                        Case{"nucleo_g071rb", 4}}) {
    CAPTURE(c.board);
    TestBoard board(c.board);
    board.system().run(kNever - 10'000);
    REQUIRE(board.now() >= kNever - 10'000);
    REQUIRE(board.now() < kNever - 5'000);
    unlock_flash(board);
    board.write("flash.CR", 1);
    board.write(0x0800'8000, 0x55AA, c.width);
    if (c.width == 4) board.write(0x0800'8004, 0x55AA, c.width);
    CHECK((board.read("flash.SR") & (c.width == 4 ? kBusy1 : 1)) != 0);
  }
}

// ── Locks ─────────────────────────────────────────────────────────────

// FLASH_CR.OBL_LAUNCH: "It cannot be written if OPTLOCK is set."
TEST_CASE("stm32 flash: the option bytes' part of CR is behind their lock") {
  constexpr uint32_t kLoad = 1u << 27, kLocked = 1u << 30;
  for (const char* name : {"nucleo_l476rg", "nucleo_g071rb", "nucleo_g474re", "nucleo_wb55rg"}) {
    CAPTURE(name);
    TestBoard board(name);
    unlock_options(board);  // before CR itself: that isn't enough
    unlock_flash(board);
    CHECK((board.read("flash.CR") & kLocked) != 0);
    board.write("flash.CR", kLoad);
    board.run_us(1);
    CHECK(board.core().resets == 1);
    board.write("flash.CR", 1u << 17);  // OPTSTRT
    CHECK((board.read("flash.SR") & 1u << 16) == 0);
    unlock_options(board);
    CHECK((board.read("flash.CR") & kLocked) == 0);
    board.write("flash.CR", kLoad);
    board.run_us(1);
    CHECK(board.core().resets == 2);
  }
}

TEST_CASE("stm32l0 flash: the option bytes are loaded again only behind their lock") {
  TestBoard board("nucleo_l073rz");
  board.write("flash.PEKEYR", 0x89AB'CDEF);
  board.write("flash.PEKEYR", 0x0203'0405);
  board.set("flash.PECR", 1u << 18);
  board.run_us(1);
  CHECK(board.core().resets == 1);
  board.write("flash.OPTKEYR", 0xFBEA'D9C8);
  board.write("flash.OPTKEYR", 0x2425'2627);
  board.set("flash.PECR", 1u << 18);
  board.run_us(1);
  CHECK(board.core().resets == 2);
}

TEST_CASE("stm32 flash: OPTWRE takes both keys, one after the other") {
  for (const char* name : {"nucleo_f103rb", "nucleo_f072rb", "nucleo_f303re"}) {
    CAPTURE(name);
    TestBoard board(name);
    unlock_flash(board);
    board.write("flash.OPTKEYR", kKey2);
    CHECK((board.read("flash.CR") & 1u << 9) == 0);
    board.write("flash.OPTKEYR", kKey1);
    board.write("flash.OPTKEYR", kKey2);
    CHECK((board.read("flash.CR") & 1u << 9) != 0);
  }
}

TEST_CASE("stm32g4 rtc: a write to the locked CR changes nothing, tamper stamps included") {
  constexpr uint32_t kStampOnTamper = 1u << 25, kStamped = 1u << 3;
  for (const bool wanted : {false, true}) {
    CAPTURE(wanted);
    TestBoard board("nucleo_g474re");
    board.set("rcc.CSR", 1);
    board.wait("rcc.CSR", 2, 2);
    start_calendar(board, "pwr.CR1", 2, 32'000);
    board.write("rtc.WPR", 0xCA);
    board.write("rtc.WPR", 0x53);
    board.write("rtc.CR", wanted ? kStampOnTamper : 0);
    board.write("rtc.WPR", 0xFF);
    board.write("rtc.CR", wanted ? 0 : kStampOnTamper);  // rejected
    CHECK(board.read("rtc.CR") == (wanted ? kStampOnTamper : 0));
    board.clear("pwr.CR1", 1u << 8);
    board.write("rtc.WPR", 0xCA);
    board.write("rtc.WPR", 0x53);
    board.write("rtc.CR", wanted ? 0 : kStampOnTamper);  // so is this, by DBP
    board.set("pwr.CR1", 1u << 8);
    board.write("tamp.CR1", 2);  // input 2: PA0, a rising edge
    board.input("gpioa", 16, 1);
    CHECK(board.read("tamp.SR") == 2);
    CHECK((board.read("rtc.SR") & kStamped) == (wanted ? kStamped : 0));
  }
}
