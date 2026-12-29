// The STM32F103 of boards/: the parts that only the F1 has, and those of later chips in
// the form that the F1 has them.
#include <doctest/doctest.h>

#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kBackupWritable = 1u << 8;

TestBoard f103() { return TestBoard("nucleo_f103rb"); }

void backup_access(TestBoard& board) {
  board.clock({"pwr", "bkp"});
  board.set("pwr.CR", kBackupWritable);
}

// The RTC from the LSE, counting every `period` of its ticks.
void start_rtc(TestBoard& board, uint32_t period) {
  backup_access(board);
  board.set("rcc.BDCR", 1);  // LSEON
  board.wait("rcc.BDCR", 2, 2);
  board.set("rcc.BDCR", 1u << 8 | 1u << 15);
  board.set("rtc.CRL", 1u << 4);  // CNF
  board.write("rtc.PRLL", period - 1);
  board.write("rtc.PRLH", 0);
  board.clear("rtc.CRL", 1u << 4);
  board.wait("rtc.CRL", 1u << 5, 1u << 5);
}

void set_alarm(TestBoard& board, uint32_t count) {
  board.set("rtc.CRL", 1u << 4);
  board.write("rtc.ALRH", count >> 16);
  board.write("rtc.ALRL", count & 0xFFFF);
  board.clear("rtc.CRL", 1u << 4);
  board.wait("rtc.CRL", 1u << 5, 1u << 5);
}

void erase_page(TestBoard& board, uint32_t address) {
  board.write("flash.CR", 1u << 1);
  board.write("flash.AR", address);
  board.set("flash.CR", 1u << 6);
}

}  // namespace

// ── Clocks ────────────────────────────────────────────────────────────

TEST_CASE("stm32f1 rcc: 72 MHz from an 8 MHz crystal") {
  TestBoard board = f103();
  board.set("rcc.CR", 1u << 16);
  board.wait("rcc.CR", 1u << 17, 1u << 17);
  board.write("flash.ACR", 0x32);
  board.write("rcc.CFGR", 1u << 16 | 7u << 18 | 4u << 8);  // HSE, times 9, APB1 / 2
  board.set("rcc.CR", 1u << 24);
  board.wait("rcc.CR", 1u << 25, 1u << 25);
  board.set("rcc.CFGR", 2);
  board.wait("rcc.CFGR", 0xC, 0x8);
  CHECK(board.core_hz() == 72'000'000);

  // TIM2's clock is twice APB1's 36 MHz: 7200 ticks are 100 us.
  board.clock({"tim2"});
  board.write("tim2.ARR", 7199);
  board.write("tim2.DIER", 1);
  board.write("tim2.CR1", 1);
  board.run_us(99);
  CHECK_FALSE(board.irq(28));
  board.run_us(2);
  CHECK(board.irq(28));
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32f1 rcc: without wait states, 72 MHz are too fast for the flash") {
  TestBoard board = f103();
  board.set("rcc.CR", 1u << 16);
  board.wait("rcc.CR", 1u << 17, 1u << 17);
  board.write("rcc.CFGR", 1u << 16 | 7u << 18 | 4u << 8);
  board.set("rcc.CR", 1u << 24);
  board.wait("rcc.CR", 1u << 25, 1u << 25);
  board.set("rcc.CFGR", 2);
  board.wait("rcc.CFGR", 0xC, 0x8);
  CHECK(board.warnings("wait states") == 1);
}

// ── Pins ──────────────────────────────────────────────────────────────

TEST_CASE("stm32f1 gpio: four bits configure each pin") {
  TestBoard board = f103();
  board.clock({"gpioa", "gpioc"});
  CHECK(board.read("gpioa.CRL") == 0x4444'4444);
  board.write("gpioa.CRL", 0x4424'4444);  // PA5: push-pull output, 2 MHz
  board.write("gpioa.BSRR", 1u << 5);
  CHECK(board.output("gpioa", 1) == 1u << 5);
  CHECK((board.read("gpioa.IDR") & 1u << 5) != 0);
  board.write("gpioa.BSRR", 1u << 21 | 1u << 6);
  CHECK(board.output("gpioa", 1) == 0);
  CHECK(board.read("gpioa.ODR") == 1u << 6);
  board.write("gpioa.BRR", 1u << 6);
  CHECK(board.read("gpioa.ODR") == 0);

  // An input with a pull resistor, which ODR turns up or down.
  board.write("gpioa.CRL", 0x4444'4448);
  CHECK((board.read("gpioa.IDR") & 1) == 0);
  board.write("gpioa.BSRR", 1);
  CHECK((board.read("gpioa.IDR") & 1) == 1);
  board.write("gpioa.CRL", 0x4444'4440);  // analog: reads 0
  CHECK((board.read("gpioa.IDR") & 1) == 0);
  CHECK((board.read("gpioc.IDR") & 1u << 13) != 0);  // the button is not pressed
}

TEST_CASE("stm32f1 gpio: an open-drain output only pulls low") {
  TestBoard board = f103();
  board.clock({"gpiob"});
  board.write("gpiob.CRL", 0x4644'4444);  // PB6: open drain
  board.write("gpiob.BSRR", 1u << 6);
  board.input("gpiob", 0, 0);
  CHECK((board.read("gpiob.IDR") & 1u << 6) == 0);  // something else holds it low
  board.input("gpiob", 0, 1u << 6);
  CHECK((board.read("gpiob.IDR") & 1u << 6) != 0);
  board.write("gpiob.BRR", 1u << 6);
  CHECK((board.read("gpiob.IDR") & 1u << 6) == 0);
}

TEST_CASE("stm32f1 gpio: wired machines are told what drives each pin") {
  TestBoard board = f103();
  board.clock({"gpioa"});
  board.write("gpioa.CRL", 0x4488'4422);  // PA0, PA1: outputs; PA4, PA5: inputs with pull resistors
  board.write("gpioa.CRH", 0x4444'4442);  // PA8: output
  board.write("gpioa.BSRR", 1u << 1 | 1u << 5 | 1u << 8);
  CHECK(board.drive("gpioa") == PinDrive{.driven = 0x103, .high = 0x102, .pull_up = 0x20, .pull_down = 0x10});
}

TEST_CASE("stm32f1 gpio: a locked pin keeps its configuration") {
  TestBoard board = f103();
  board.clock({"gpioa"});
  for (const uint32_t key : {1u << 16 | 1, 1u, 1u << 16 | 1}) board.write("gpioa.LCKR", key);
  board.read("gpioa.LCKR");
  CHECK(board.read("gpioa.LCKR") == (1u << 16 | 1));
  board.write("gpioa.CRL", 0x4444'4433);
  CHECK(board.read("gpioa.CRL") == 0x4444'4434);
}

TEST_CASE("stm32f1 afio: it chooses the port of an EXTI line") {
  TestBoard board = f103();
  board.clock({"afio", "gpioa", "gpioc"});
  board.write("afio.EXTICR4", 2u << 4);  // line 13: port C
  board.write("exti.IMR1", 1u << 13);
  board.write("exti.FTSR1", 1u << 13);
  board.input("gpioa", 0, 1u << 13);
  board.input("gpioa", 0, 0);
  CHECK_FALSE(board.irq(40));
  board.input("gpioc", 0, 0);
  CHECK(board.irq(40));
  CHECK(board.read("exti.PR1") == 1u << 13);
  board.write("exti.PR1", 1u << 13);
  CHECK_FALSE(board.irq(40));
  board.write("afio.MAPR", 2u << 24 | 1u << 2);  // SWJ_CFG: ST's examples wait for what they wrote
  CHECK(board.read("afio.MAPR") == (2u << 24 | 1u << 2));
}

// ── Flash ─────────────────────────────────────────────────────────────

TEST_CASE("stm32f1 flash: halfwords are programmed, pages erased") {
  TestBoard board = f103();
  const uint32_t page = 0x0801'FC00;  // the last
  board.write("flash.KEYR", 0x4567'0123);
  board.write("flash.KEYR", 0xCDEF'89AB);
  CHECK(board.read("flash.CR") == 0);
  board.write("flash.CR", 1 | 1u << 12);
  board.write(page, 0x1234, 2);
  CHECK((board.read("flash.SR") & 1) == 1);
  CHECK_FALSE(board.irq(4));
  board.wait("flash.SR", 1, 0);
  CHECK(board.irq(4));  // EOPIE
  CHECK(board.read("flash.SR") == 1u << 5);
  board.write("flash.SR", 1u << 5);
  CHECK_FALSE(board.irq(4));
  CHECK(board.read(page) == 0xFFFF'1234);

  // Only an erased halfword, or 0, can be written.
  board.write(page, 0x1200, 2);
  CHECK(board.read("flash.SR") == 1u << 2);
  CHECK(board.read(page) == 0xFFFF'1234);
  board.write("flash.SR", 1u << 2);
  board.write(page, 0, 2);
  board.wait("flash.SR", 1, 0);
  CHECK(board.read(page) == 0xFFFF'0000);

  erase_page(board, page + 10);
  CHECK(board.wait("flash.SR", 1, 0) == doctest::Approx(20'000'000).epsilon(0.01));
  CHECK(board.read(page) == 0xFFFF'FFFF);
}

TEST_CASE("stm32f1 flash: only halfwords, and only while it is unlocked") {
  TestBoard board = f103();
  board.write(0x0801'0000, 0x55, 2);
  CHECK(board.warnings("PG") == 1);
  CHECK(board.read(0x0801'0000) == 0xFFFF'FFFF);
  board.write("flash.KEYR", 0x4567'0123);
  board.write("flash.KEYR", 0xCDEF'89AB);
  board.write("flash.CR", 1);
  board.write(0x0801'0000, 0x55, 4);
  CHECK(board.warnings("halfwords") == 1);
  CHECK(board.read("flash.SR") == 1u << 2);
  board.write("flash.CR", 1u << 7);
  board.write("flash.KEYR", 1);
  board.write("flash.KEYR", 0x4567'0123);
  board.write("flash.KEYR", 0xCDEF'89AB);
  CHECK(board.read("flash.CR") == 1u << 7);  // until the next reset
}

// ── ADC ───────────────────────────────────────────────────────────────

TEST_CASE("stm32f1 adc: calibration, and a conversion that software starts") {
  TestBoard board = f103();
  board.clock({"adc1"});
  board.write("adc1.CR2", 1);
  board.run_us(1);
  board.set("adc1.CR2", 1u << 2);  // CAL
  CHECK(board.wait("adc1.CR2", 1u << 2, 0) > 0);
  board.input("adc1", 5, 1650);
  board.write("adc1.SQR3", 5);
  board.set("adc1.CR2", 7u << 17 | 1u << 20);  // SWSTART, EXTTRIG
  board.set("adc1.CR2", 1u << 22);
  // 14 cycles of 4 MHz.
  CHECK(board.wait("adc1.SR", 2, 2, 100, 10) == doctest::Approx(3500).epsilon(0.05));
  CHECK((board.read("adc1.DR") & 0xFFFF) == doctest::Approx(2048).epsilon(0.001));

  board.set("adc1.CR2", 1u << 23);  // TSVREFE
  board.write("adc1.SQR3", 17);
  board.set("adc1.CR2", 1u << 22);
  board.wait("adc1.SR", 2, 2);
  CHECK((board.read("adc1.DR") & 0xFFFF) == doctest::Approx(4095 * 1200 / 3300).epsilon(0.002));
}

TEST_CASE("stm32f1 adc: writing ADON again starts a conversion, and DMA takes a sequence") {
  TestBoard board = f103();
  board.clock({"adc1", "dma1"});
  board.input("adc1", 1, 1000);
  board.input("adc1", 2, 2000);
  board.write("dma1.CPAR1", board.address("adc1.DR"));
  board.write("dma1.CMAR1", 0x2000'0000);
  board.write("dma1.CNDTR1", 2);
  board.write("dma1.CCR1", 1 | 1u << 1 | 1u << 7 | 1u << 8 | 1u << 10);
  board.write("adc1.CR1", 1u << 8);
  board.write("adc1.SQR1", 1u << 20);
  board.write("adc1.SQR3", 1 | 2u << 5);
  board.write("adc1.CR2", 1 | 1u << 8);
  CHECK((board.read("adc1.SR") & 2) == 0);
  board.write("adc1.CR2", 1 | 1u << 8);
  board.run_us(10);
  CHECK(board.irq(11));
  CHECK(board.read(0x2000'0000, 2) == doctest::Approx(1241).epsilon(0.002));
  CHECK(board.read(0x2000'0002, 2) == doctest::Approx(2482).epsilon(0.002));
}

// ── RTC and backup registers ──────────────────────────────────────────

TEST_CASE("stm32f1 rtc: a counter of seconds, with an alarm on its own EXTI line") {
  TestBoard board = f103();
  start_rtc(board, 32'768);
  board.write("rtc.CRH", 1);  // SECIE
  const uint32_t first = board.read("rtc.CNTL");
  board.run_ms(1000);
  CHECK(board.read("rtc.CNTL") == first + 1);
  CHECK(board.irq(3));
  board.clear("rtc.CRL", 1);
  CHECK_FALSE(board.irq(3));
  board.run_ms(1000);
  CHECK(board.irq_edges(3) == 2);

  board.write("rtc.CRH", 0);
  set_alarm(board, first + 5);
  board.write("exti.IMR1", 1u << 17);
  board.write("exti.RTSR1", 1u << 17);
  board.run_ms(2500);
  CHECK_FALSE(board.irq(41));
  board.run_ms(1000);
  CHECK(board.irq(41));
  CHECK((board.read("rtc.CRL") & 2) != 0);
}

TEST_CASE("stm32f1 rtc: settings need CNF and access to the backup domain") {
  TestBoard board = f103();
  board.write("rtc.PRLL", 1);
  CHECK(board.warnings("DBP") == 1);
  start_rtc(board, 0x8000);
  board.write("rtc.CNTL", 5);
  CHECK(board.warnings("CNF") == 1);
  board.set("rtc.CRL", 1u << 4);
  board.write("rtc.CNTH", 0x1234);
  board.write("rtc.CNTL", 0x5678);
  CHECK(board.read("rtc.CNTH") == 0);  // not yet
  board.clear("rtc.CRL", 1u << 4);
  board.wait("rtc.CRL", 1u << 5, 1u << 5);
  CHECK(board.read("rtc.CNTH") == 0x1234);
  CHECK(board.read("rtc.CNTL") == 0x5678);
}

TEST_CASE("stm32f1 rtc: its status is said to stay until settings are taken, or the next second") {
  TestBoard board = f103();
  start_rtc(board, 32'768);
  board.set("rtc.CRL", 1u << 4);
  board.write("rtc.ALRL", 0x1234);
  board.clear("rtc.CRL", 1u << 4);
  const auto status = [&] { return board.system().find("rtc")->steady(4, 4).value(); };
  const Time now = board.system().now();
  CHECK((status().value & 1u << 5) == 0);          // RTOFF
  CHECK(status().until > now);
  CHECK(status().until <= now + 4 * 30'518);       // 3 ticks
  board.wait("rtc.CRL", 1u << 5, 1u << 5);
  CHECK(status().until > now + 900'000'000);
}

TEST_CASE("stm32f1 bkp: the calibration leaves out some of the RTC's ticks, and its alarm may be years away") {
  TestBoard board = f103();
  start_rtc(board, 1);
  board.write("bkp.RTCCR", 127);  // of every 2^20
  const auto count = [&] { return board.read("rtc.CNTH") << 16 | board.read("rtc.CNTL"); };
  const uint32_t before = count();
  board.run_ms(32'000);
  const uint32_t passed = count() - before;
  CHECK(passed >= (1u << 20) - 128);
  CHECK(passed <= (1u << 20) - 126);
  // An alarm comes with its count all the same.
  set_alarm(board, count() + 32'768);
  board.run_ms(990);
  CHECK((board.read("rtc.CRL") & 2) == 0);
  board.run_ms(20);
  CHECK((board.read("rtc.CRL") & 2) != 0);
}

TEST_CASE("stm32f1 bkp: the registers and the clock survive a reset") {
  TestBoard board = f103();
  start_rtc(board, 32'768);
  board.write("bkp.DR1", 0xCAFE);
  board.write("bkp.DR10", 0x1'BEEF);
  board.run_ms(3000);
  const uint32_t count = board.read("rtc.CNTL");
  CHECK(count >= 2);
  board.write("iwdg.KR", 0x5555);
  board.write("iwdg.RLR", 1);
  board.write("iwdg.KR", 0xCCCC);
  board.run_ms(50);
  CHECK(board.core().resets == 2);
  CHECK((board.read("rcc.CSR") & 1u << 29) != 0);  // IWDGRSTF
  backup_access(board);
  CHECK(board.read("bkp.DR1") == 0xCAFE);
  CHECK(board.read("bkp.DR10") == 0xBEEF);
  board.run_ms(1000);
  CHECK(board.read("rtc.CNTL") >= count + 1);
}

TEST_CASE("stm32f1 bkp: tampering clears the backup registers") {
  TestBoard board = f103();
  backup_access(board);
  board.write("bkp.DR3", 42);
  board.write("bkp.CSR", 1u << 2);  // TPIE
  board.write("bkp.CR", 3);         // PC13, active low
  CHECK(board.read("bkp.DR3") == 42);
  board.input("gpioc", 0, 0);
  CHECK(board.read("bkp.DR3") == 0);
  CHECK(board.irq(2));
  CHECK((board.read("bkp.CSR") & 3u << 8) == 3u << 8);
  board.write("bkp.CSR", 3);
  CHECK_FALSE(board.irq(2));
}

// ── Low power ─────────────────────────────────────────────────────────

TEST_CASE("stm32f1 pwr: stop mode stops the bus clocks, and leaves the chip on the HSI") {
  TestBoard board = f103();
  board.set("rcc.CR", 1u << 16);
  board.wait("rcc.CR", 1u << 17, 1u << 17);
  board.set("rcc.CFGR", 1);
  board.clock({"pwr", "tim2", "afio", "gpioc"});
  board.write("tim2.CR1", 1);
  board.write("afio.EXTICR4", 2u << 4);
  board.write("exti.IMR1", 1u << 13);
  board.write("exti.FTSR1", 1u << 13);
  board.run_us(1);
  board.sleep_deeply();
  CHECK(board.core().clock_stopped);
  const uint32_t count = board.peek("tim2.CNT");
  board.run_ms(5);
  CHECK(board.peek("tim2.CNT") == count);
  board.input("gpioc", 0, 0);
  CHECK(board.irq(40));  // the core wakes
  board.sleep_deeply(false);
  CHECK_FALSE(board.core().clock_stopped);
  CHECK((board.read("rcc.CFGR") & 0xF) == 0);
  CHECK((board.read("rcc.CR") & 1u << 16) == 0);
  board.run_us(10);
  CHECK(board.read("tim2.CNT") == doctest::Approx(count + 80).epsilon(0.05));
  CHECK(board.core_hz() == 8'000'000);
}

TEST_CASE("stm32f1 pwr: a wake-up pin ends standby with a reset, and SRAM is lost") {
  TestBoard board = f103();
  board.write(0x2000'0100, 0x1234'5678);
  backup_access(board);
  board.write("bkp.DR2", 7);
  board.write("pwr.CR", kBackupWritable | 1u << 1 | 1u << 2);  // PDDS, CWUF
  board.write("pwr.CSR", 1u << 8);                             // EWUP
  board.sleep_deeply();
  board.run_ms(10);
  CHECK(board.core().resets == 1);
  board.input("gpioa", 0, 1);
  board.run_ns(1);
  CHECK(board.core().resets == 2);
  CHECK(board.read(0x2000'0100) != 0x1234'5678);
  board.clock({"pwr", "bkp"});
  CHECK((board.read("pwr.CSR") & 3) == 3);  // WUF, SBF
  CHECK(board.read("bkp.DR2") == 7);
  board.write("pwr.CR", 3u << 2);
  CHECK((board.read("pwr.CSR") & 3) == 0);
}

TEST_CASE("stm32f1 exti: an event wakes the core without an interrupt") {
  TestBoard board = f103();
  board.clock({"afio", "gpioc"});
  board.write("afio.EXTICR4", 2u << 4);
  board.write("exti.EMR1", 1u << 13);
  board.write("exti.FTSR1", 1u << 13);
  board.input("gpioc", 0, 0);
  CHECK(board.core().events == 1);
  CHECK_FALSE(board.irq(40));
}

// ── The other parts, as this chip has them ────────────────────────────

TEST_CASE("stm32f1: the parts it shares with the F4") {
  TestBoard board = f103();
  board.clock({"usart2", "gpioa"});
  board.write("usart2.BRR", 8'000'000 / 115'200);
  board.write("usart2.CR1", 1u << 13 | 1u << 3 | 1u << 2);
  board.write("usart2.DR", 'A');
  board.run_us(100);
  CHECK(board.bytes("usart2") == Frame{'A'});
  CHECK(board.read("dbgmcu.IDCODE") == 0x2003'6410);
  CHECK(board.read(0x1FFF'F7E0, 2) == 128);  // KB of flash
}

TEST_CASE("stm32 blue pill: half the flash") {
  const BoardSpec board = shipped_board("stm32_min_dev");
  CHECK(board.memories[0].size == 64 * 1024);
}
