// STM32 parts that the others depend on: RCC, PWR, FLASH, GPIO, SYSCFG and
// EXTI, DMA, and what all models do with bad accesses.  Section numbers are
// those of RM0090 (rev 19).
#include <doctest/doctest.h>

#include <cstring>

#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

// ── Accesses a chip ignores ───────────────────────────────────────────

TEST_CASE("stm32: a part with its clock off reads 0, takes no writes, and says so once") {
  TestBoard board;
  board.write("tim2.ARR", 100);
  board.write("tim2.ARR", 200);
  CHECK(board.read("tim2.ARR") == 0);
  CHECK(board.warnings("tim2: writes ARR with its clock off") == 1);
  CHECK(board.warnings() == 1);
  board.clock({"tim2"});
  CHECK(board.read("tim2.ARR") == 0xFFFF'FFFF);
  CHECK(board.warnings() == 1);
  // Each time the clock goes off is a new chance to get it wrong.
  board.clear("rcc.APB1ENR", 1);
  CHECK(board.read("tim2.ARR") == 0);
  CHECK(board.warnings("with its clock off") == 2);
}

TEST_CASE("stm32: an offset without a register is reported") {
  TestBoard board;
  CHECK(board.read(0x4002'3800 + 0x3FC) == 0);
  CHECK(board.warnings("rcc: reads offset 0x3fc, where it has no register") == 1);
}

TEST_CASE("stm32: a part of the chip that isn't modelled stops the machine") {
  TestBoard board;
  board.write(0x5000'0000, 1);
  CHECK(board.unsupported("usb_otg_fs: firmware writes offset 0x000"));
}

TEST_CASE("stm32: narrow accesses reach their part of a register") {
  TestBoard board;
  board.clock({"gpiod"});
  board.write(board.address("gpiod.MODER") + 3, 0x55, 1);
  CHECK(board.read("gpiod.MODER") == 0x5500'0000);
  CHECK(board.read(board.address("gpiod.MODER") + 2, 2) == 0x5500);
}

TEST_CASE("stm32: trace_registers traces accesses by name") {
  TestBoard board("stm32f4_disco", [](BoardSpec& b) { part_of(b, "crc").params["trace_registers"] = true; });
  board.clock({"crc"});
  board.write("crc.DR", 1);
  board.read("crc.DR");
  const auto traces = board.take_traces();
  REQUIRE(traces.size() == 2);
  CHECK(traces[0] == "register: crc.DR write");
  CHECK(traces[1] == "register: crc.DR read");
}

// ── RCC (ch. 7) ───────────────────────────────────────────────────────

TEST_CASE("stm32 rcc: the clock tree at 168 MHz") {
  TestBoard board;
  CHECK(board.read("rcc.CR") == 0x83);
  CHECK(board.read("rcc.PLLCFGR") == 0x2400'3010);
  run_at_168_mhz(board);
  CHECK(board.warnings() == 0);
  // TIM2 is on APB1, divided by 4: it counts at 2 x 42 MHz; TIM1 at 168 MHz.
  board.clock({"tim1", "tim2"});
  board.write("tim1.CR1", 1);
  board.write("tim2.CR1", 1);
  board.run_us(100);
  CHECK(board.read("tim1.CNT") == doctest::Approx(16'800).epsilon(0.001));
  CHECK(board.read("tim2.CNT") == doctest::Approx(8'400).epsilon(0.001));
}

TEST_CASE("stm32 rcc: oscillators take time to start, and tell by interrupt") {
  TestBoard board;
  board.write("rcc.CIR", 1u << 11);  // HSERDYIE
  board.set("rcc.CR", 1u << 16);
  CHECK((board.read("rcc.CR") >> 17 & 1) == 0);
  CHECK(board.wait("rcc.CR", 1u << 17, 1u << 17) == doctest::Approx(2e6).epsilon(0.01));
  CHECK(board.irq(5));
  CHECK((board.read("rcc.CIR") & 0x7F) == 1u << 3);
  board.set("rcc.CIR", 1u << 19);
  CHECK_FALSE(board.irq(5));
}

TEST_CASE("stm32 rcc: what the hardware refuses or can't do is reported") {
  TestBoard board;
  SUBCASE("the clock in use can't be switched off") {
    board.write("rcc.CR", 0);
    CHECK((board.read("rcc.CR") & 3) == 3);
    CHECK(board.warnings("switches off the clock the system runs on") == 1);
  }
  SUBCASE("a board without a crystal") {
    TestBoard bare("stm32f4_disco", [](BoardSpec& b) { part_of(b, "rcc").params["hse_hz"] = int64_t{0}; });
    bare.set("rcc.CR", 1u << 16);
    bare.run_ms(10);
    CHECK((bare.read("rcc.CR") >> 17 & 1) == 0);
    CHECK(bare.warnings("HSE is switched on, but the board has none") == 1);
  }
  SUBCASE("too few flash wait states") {
    board.set("rcc.CR", 1u << 24);  // the PLL's reset configuration: 96 MHz
    board.write("rcc.CFGR", 2);
    board.run_ms(1);
    CHECK(board.warnings("flash wait states: too few") == 1);
  }
  SUBCASE("a PLL input that is too fast") {
    board.write("rcc.PLLCFGR", 2 | 50u << 6 | 4u << 24);
    board.set("rcc.CR", 1u << 24);
    CHECK(board.warnings("the PLL's input is 8000000 Hz") == 1);
  }
}

TEST_CASE("stm32 rcc: reset bits reset a part") {
  TestBoard board;
  board.clock({"tim3"});
  board.write("tim3.PSC", 7);
  board.set("rcc.APB1RSTR", 1u << 1);
  board.clear("rcc.APB1RSTR", 1u << 1);
  CHECK(board.read("tim3.PSC") == 0);
}

TEST_CASE("stm32 rcc: CSR says why the chip was reset") {
  TestBoard board;
  CHECK((board.read("rcc.CSR") >> 24) == 0x0E);  // power-on, pin and brown-out
  board.set("rcc.CSR", 1u << 24);
  CHECK((board.read("rcc.CSR") >> 24) == 0);
  board.system().reset();
  CHECK((board.read("rcc.CSR") >> 24) == 0x14);  // software, and the pin the chip pulls low
}

TEST_CASE("stm32 rcc: lines that parts share are ORed") {
  TestBoard board;
  board.clock({"tim1", "tim10"});
  for (const char* timer : {"tim1", "tim10"}) {
    board.write(std::string(timer) + ".DIER", 1);
    board.write(std::string(timer) + ".EGR", 1);
  }
  CHECK(board.irq(25));
  board.write("tim1.SR", 0);
  CHECK(board.irq(25));
  board.write("tim10.SR", 0);
  CHECK_FALSE(board.irq(25));
}

// ── PWR (ch. 5) ───────────────────────────────────────────────────────

TEST_CASE("stm32 pwr: the backup domain is protected until DBP is set") {
  TestBoard board("nucleo_f429zi");
  board.set("rcc.BDCR", 1);
  CHECK(board.read("rcc.BDCR") == 0);
  CHECK(board.warnings("backup domain is protected") == 1);
  board.clock({"pwr"});
  CHECK(board.read("pwr.CR") == 0xC000);
  board.set("pwr.CR", 1u << 8);
  board.set("rcc.BDCR", 1);
  CHECK(board.wait("rcc.BDCR", 2, 2) > 0);
}

TEST_CASE("stm32 pwr: over-drive is ready in two steps on the F429") {
  TestBoard board("nucleo_f429zi");
  board.clock({"pwr"});
  board.set("pwr.CR", 1u << 16);
  board.wait("pwr.CSR", 1u << 16, 1u << 16);
  board.set("pwr.CR", 1u << 17);
  board.wait("pwr.CSR", 1u << 17, 1u << 17);
}

// ── FLASH (ch. 3) ─────────────────────────────────────────────────────

namespace {

void unlock_flash(TestBoard& board) {
  board.write("flash.KEYR", 0x4567'0123);
  board.write("flash.KEYR", 0xCDEF'89AB);
}

}  // namespace

TEST_CASE("stm32 flash: programming takes keys, PG, the right size and time") {
  TestBoard board;
  CHECK(board.read("flash.CR") == 0x8000'0000);
  unlock_flash(board);
  CHECK(board.read("flash.CR") == 0);
  board.write("flash.CR", 1 | 2u << 8);  // PG, words
  board.write(0x0802'0000, 0x1234'5678);
  CHECK((board.read("flash.SR") >> 16 & 1) == 1);
  CHECK(board.wait("flash.SR", 1u << 16, 0) == doctest::Approx(16'000).epsilon(0.02));
  CHECK(board.read(0x0802'0000) == 0x1234'5678);
  // Programming only clears bits.
  board.write(0x0802'0000, 0xFFFF'0000);
  board.wait("flash.SR", 1u << 16, 0);
  CHECK(board.read(0x0802'0000) == 0x1234'0000);
  CHECK((board.read("flash.SR") & 0xF2) == 0);
}

TEST_CASE("stm32 flash: errors") {
  TestBoard board;
  SUBCASE("a store without PG") {
    unlock_flash(board);
    board.write(0x0800'0000, 0);
    CHECK((board.read("flash.SR") & 0x80) != 0);  // PGSERR
    CHECK(board.read(0x0800'0000) == 0xFFFF'FFFF);
  }
  SUBCASE("the wrong width") {
    unlock_flash(board);
    board.write("flash.CR", 1 | 2u << 8);
    board.write(0x0800'0000, 0, 1);
    CHECK((board.read("flash.SR") & 0x40) != 0);  // PGPERR
  }
  SUBCASE("a wrong key locks it until reset") {
    board.write("flash.KEYR", 1);
    unlock_flash(board);
    CHECK((board.read("flash.CR") >> 31) == 1);
    board.system().reset();
    unlock_flash(board);
    CHECK((board.read("flash.CR") >> 31) == 0);
  }
}

TEST_CASE("stm32 flash: option bytes protect sectors; modes that aren't modelled stop the machine") {
  TestBoard board;
  const auto program = [&](uint32_t options) {
    board.write("flash.OPTKEYR", 0x0819'2A3B);
    board.write("flash.OPTKEYR", 0x4C5D'6E7F);
    board.write("flash.OPTCR", options);
    board.write("flash.OPTCR", options | 2);  // OPTSTRT
  };
  program(0x0FFE'AAEC);  // sector 0
  CHECK_FALSE(board.unsupported("option bytes"));
  CHECK((board.read("flash.OPTCR") >> 16 & 0xFFF) == 0xFFE);
  SUBCASE("a hardware watchdog") { program(0x0FFF'AACC); }
  SUBCASE("a boot from bank 2") { program(0x0FFF'AAFC); }
  SUBCASE("read-out protection of sectors") { program(0x8FFF'AAEC); }
  CHECK(board.unsupported("option bytes"));
}

TEST_CASE("stm32 flash: a sector erase sets the whole sector to 1s, and only it") {
  TestBoard board;
  unlock_flash(board);
  board.write("flash.CR", 1 | 2u << 8);
  for (const uint32_t address : {0x0800'FFFCu, 0x0801'0000u, 0x0801'FFFCu, 0x0802'0000u}) {
    board.write(address, 0);
    board.wait("flash.SR", 1u << 16, 0);
  }
  board.write("flash.CR", 2 | 4u << 3 | 2u << 8 | 1u << 24);  // sector 4: 64 KB at 0x08010000
  board.set("flash.CR", 1u << 16);
  const Time took = board.wait("flash.SR", 1u << 16, 0, 5'000'000, 100'000);
  CHECK(took > 200'000'000);
  CHECK(took < 1'500'000'000);
  CHECK((board.read("flash.SR") & 1) == 1);  // EOP, with its interrupt on
  CHECK(board.irq(4));
  board.write("flash.SR", 1);
  CHECK_FALSE(board.irq(4));
  CHECK(board.read(0x0800'FFFC) == 0);
  CHECK(board.read(0x0801'0000) == 0xFFFF'FFFF);
  CHECK(board.read(0x0801'FFFC) == 0xFFFF'FFFF);
  CHECK(board.read(0x0802'0000) == 0);
}

// ── GPIO (ch. 8), SYSCFG (ch. 9) and EXTI (ch. 12) ────────────────────

TEST_CASE("stm32 gpio: outputs, inputs and pulls") {
  TestBoard board;
  CHECK(board.output("gpiod", 1) == 0);
  board.clock({"gpioa", "gpiod"});
  board.write("gpiod.MODER", 1u << 24);  // PD12 output
  board.write("gpiod.BSRR", 1u << 12);
  CHECK(board.output("gpiod", 1) == 1u << 12);
  CHECK(board.read("gpiod.IDR") == 1u << 12);
  board.write("gpiod.BSRR", 1u << 28);
  CHECK(board.output("gpiod", 1) == 0);

  CHECK((board.read("gpioa.IDR") & 1) == 0);
  board.input("gpioa", 0, 1);
  CHECK((board.read("gpioa.IDR") & 1) == 1);
  board.input("gpioa", 16 + 0, 0);  // the pin's own register
  CHECK((board.read("gpioa.IDR") & 1) == 0);
  board.input("gpioa", 16 + 0, 2);  // let go: the pull decides
  board.set("gpioa.PUPDR", 1);
  CHECK((board.read("gpioa.IDR") & 1) == 1);
}

TEST_CASE("stm32 gpio: the lock sequence freezes a pin's configuration") {
  TestBoard board;
  board.clock({"gpioc"});
  for (const uint32_t value : {1u << 16 | 8, 8u, 1u << 16 | 8}) board.write("gpioc.LCKR", value);
  board.read("gpioc.LCKR");
  CHECK(board.read("gpioc.LCKR") == (1u << 16 | 8));
  board.write("gpioc.MODER", 0xFF);
  CHECK(board.read("gpioc.MODER") == 0x3F);
}

TEST_CASE("stm32 exti: the edges of a pin that SYSCFG selects") {
  TestBoard board;
  board.clock({"gpioa", "gpiob", "syscfg"});
  board.write("exti.IMR", 1);
  board.write("exti.RTSR", 1);
  board.input("gpiob", 0, 1);
  CHECK_FALSE(board.irq(6));  // line 0 looks at PA0
  board.input("gpioa", 0, 1);
  CHECK(board.irq(6));
  CHECK(board.read("exti.PR") == 1);
  board.write("exti.PR", 1);
  CHECK_FALSE(board.irq(6));
  board.input("gpioa", 0, 0);
  CHECK_FALSE(board.irq(6));  // falling edges are off

  board.write("syscfg.EXTICR1", 1);
  board.input("gpiob", 0, 0);
  board.input("gpiob", 0, 1);
  CHECK(board.irq(6));
}

TEST_CASE("stm32 exti: lines 5 to 9 share an interrupt; software can trigger one") {
  TestBoard board;
  board.write("exti.IMR", 0x3E0);
  board.write("exti.SWIER", 1u << 7);
  CHECK(board.irq(23));
  board.write("exti.PR", 1u << 7);
  CHECK_FALSE(board.irq(23));
  CHECK(board.read("exti.SWIER") == 0);
}

TEST_CASE("stm32 syscfg: MEM_MODE shows SRAM or flash at address 0") {
  TestBoard board;
  board.clock({"syscfg"});
  board.write(0x2000'0000, 0xCAFE);
  CHECK(board.read(0u) == 0xFFFF'FFFF);
  board.write("syscfg.MEMRMP", 3);
  CHECK(board.read(0u) == 0xCAFE);
}

// ── DMA (ch. 10) ──────────────────────────────────────────────────────

namespace {

void fill(TestBoard& board, uint32_t address, uint32_t words) {
  for (uint32_t i = 0; i < words; ++i) board.write(address + 4 * i, 0x0101'0101 * (i + 1));
}

}  // namespace

TEST_CASE("stm32 dma: memory to memory, on DMA2 only") {
  TestBoard board;
  board.clock({"dma1", "dma2"});
  fill(board, 0x2000'0000, 64);
  board.write("dma2.S0PAR", 0x2000'0000);
  board.write("dma2.S0M0AR", 0x2000'1000);
  board.write("dma2.S0NDTR", 64);
  board.write("dma2.S0FCR", 0x7);
  const uint32_t control = 2u << 6 | 1u << 9 | 1u << 10 | 2u << 11 | 2u << 13 | 1u << 4;  // both increment, words, TCIE
  board.write("dma2.S0CR", control | 1);
  CHECK((board.read("dma2.S0CR") & 1) == 1);
  board.run_us(100);
  CHECK((board.read("dma2.S0CR") & 1) == 0);
  CHECK((board.read("dma2.LISR") & 0x20) != 0);
  CHECK((board.read("dma2.LISR") & 0x10) != 0);  // half way, too
  CHECK(board.irq(56));
  board.write("dma2.LIFCR", 0x3D);
  CHECK_FALSE(board.irq(56));
  for (uint32_t i = 0; i < 64; ++i) CHECK(board.read(0x2000'1000 + 4 * i) == 0x0101'0101 * (i + 1));

  board.write("dma1.S0NDTR", 1);
  board.write("dma1.S0CR", control | 1);
  CHECK((board.read("dma1.S0CR") & 1) == 0);
  CHECK(board.warnings("cannot copy from memory to memory") == 1);
}

TEST_CASE("stm32 dma: circular transfers, half and full, to a peripheral") {
  TestBoard board;
  board.clock({"dma1", "usart2"});
  fill(board, 0x2000'0000, 1);
  board.write(0x2000'0000, 0x4443'4241);
  board.write("usart2.BRR", 16);  // 1 Mbit/s
  board.write("usart2.CR3", 1u << 7);
  board.write("usart2.CR1", 1u << 13 | 1u << 3);
  board.write("dma1.S6PAR", board.address("usart2.DR"));
  board.write("dma1.S6M0AR", 0x2000'0000);
  board.write("dma1.S6NDTR", 4);
  board.write("dma1.S6CR", 4u << 25 | 1u << 10 | 1u << 8 | 1u << 6 | 1);
  board.run_us(100);
  const Frame bytes = board.bytes("usart2");
  REQUIRE(bytes.size() >= 9);
  CHECK(std::string(bytes.begin(), bytes.begin() + 9) == "ABCDABCDA");
  CHECK((board.read("dma1.HISR") >> 16 & 0x30) == 0x30);
  CHECK((board.read("dma1.S6CR") & 1) == 1);
}

TEST_CASE("stm32 dma: double buffer mode changes target") {
  TestBoard board;
  board.clock({"dma1", "usart2"});
  board.write("usart2.BRR", 16);
  board.write("usart2.CR3", 1u << 6);
  board.write("usart2.CR1", 1u << 13 | 1u << 2);
  board.write("dma1.S5PAR", board.address("usart2.DR"));
  board.write("dma1.S5M0AR", 0x2000'0000);
  board.write("dma1.S5M1AR", 0x2000'0100);
  board.write("dma1.S5NDTR", 2);
  board.write("dma1.S5CR", 4u << 25 | 1u << 18 | 1u << 10 | 1);
  board.receive("usart2", {1, 2, 3});
  board.run_us(100);
  CHECK((board.read("dma1.S5CR") >> 19 & 1) == 1);
  CHECK(board.read(0x2000'0000, 2) == 0x0201);
  CHECK(board.read(0x2000'0100, 1) == 3);
  CHECK(board.read("dma1.S5NDTR") == 1);
  // The buffer that isn't in use may be moved.
  board.write("dma1.S5M0AR", 0x2000'0200);
  CHECK(board.read("dma1.S5M0AR") == 0x2000'0200);
}

TEST_CASE("stm32 dma: a request that its transfers never end stops the machine") {
  TestBoard board;
  board.clock({"dma2", "usart1"});
  board.write("dma2.S7PAR", 0x2000'0100);  // not USART1_DR: TXE stays
  board.write("dma2.S7M0AR", 0x2000'0000);
  board.write("dma2.S7NDTR", 16);
  board.write("dma2.S7CR", 4u << 25 | 1u << 10 | 1u << 8 | 1u << 6 | 1);  // channel 4, circular, to the peripheral
  board.write("usart1.BRR", 139);
  board.write("usart1.CR3", 1u << 7);  // DMAT
  board.write("usart1.CR1", 1u << 13 | 1u << 3);
  board.run_us(1);
  CHECK(board.unsupported("dma2: stream 7"));
}

TEST_CASE("stm32 dma: a copy goes on when its clock comes back") {
  TestBoard board;
  board.clock({"dma2"});
  board.write(0x2000'0000, 0x1234'5678);
  board.write("dma2.S0PAR", 0x2000'0000);
  board.write("dma2.S0M0AR", 0x2000'1000);
  board.write("dma2.S0NDTR", 256);
  board.write("dma2.S0FCR", 7);
  board.write("dma2.S0CR", 2u << 13 | 2u << 11 | 1u << 10 | 1u << 9 | 2u << 6 | 1);
  board.clear("rcc.AHB1ENR", 1u << 22);
  board.run_us(100);
  CHECK(board.read(0x2000'1000) == 0);
  board.clock({"dma2"});
  board.run_us(100);
  CHECK(board.read(0x2000'1000) == 0x1234'5678);
  CHECK((board.read("dma2.LISR") & 1u << 5) != 0);
}

TEST_CASE("stm32 dma: an address where nothing answers is a transfer error") {
  TestBoard board;
  board.clock({"dma2"});
  board.write("dma2.S1PAR", 0x6000'0000);
  board.write("dma2.S1M0AR", 0x2000'0000);
  board.write("dma2.S1NDTR", 4);
  board.write("dma2.S1CR", 2u << 6 | 1u << 2 | 1);
  board.run_us(10);
  CHECK((board.read("dma2.LISR") >> 6 & 0x8) != 0);
  CHECK(board.irq(57));
  CHECK(board.warnings("an address where nothing answers") == 1);
}

// ── CRC (ch. 4), RNG (ch. 24), DBGMCU, device information ─────────────

TEST_CASE("stm32 crc: the Ethernet polynomial over words") {
  TestBoard board;
  board.clock({"crc"});
  board.write("crc.DR", 0x3132'3334);  // CRC-32/MPEG-2 of "1234"
  uint32_t crc = 0xFFFF'FFFF;
  for (const char c : std::string("1234")) {
    crc ^= static_cast<uint32_t>(static_cast<uint8_t>(c)) << 24;
    for (int i = 0; i < 8; ++i) crc = (crc >> 31) != 0 ? crc << 1 ^ 0x04C1'1DB7 : crc << 1;
  }
  CHECK(board.read("crc.DR") == crc);
  board.write("crc.CR", 1);
  CHECK(board.read("crc.DR") == 0xFFFF'FFFF);
  board.write("crc.IDR", 0x1FF);
  CHECK(board.read("crc.IDR") == 0xFF);
}

TEST_CASE("stm32 rng: words that depend only on the seed, at 40 cycles of 48 MHz") {
  const auto words = [](uint32_t seed) {
    TestBoard board;
    run_at_168_mhz(board);
    board.input("rng", 0, seed);
    board.clock({"rng"});
    board.write("rng.CR", 1u << 2);
    const Time took = board.wait("rng.SR", 1, 1, 100, 10);
    CHECK(took == doctest::Approx(833).epsilon(0.05));
    std::vector<uint32_t> all;
    for (int i = 0; i < 4; ++i) {
      board.wait("rng.SR", 1, 1);
      all.push_back(board.read("rng.DR"));
    }
    return all;
  };
  const auto first = words(1);
  CHECK(first == words(1));
  CHECK(first != words(2));
  CHECK(first[0] != first[1]);
}

TEST_CASE("stm32 rng: without the 48 MHz clock there is a clock error") {
  TestBoard board;
  board.clock({"rng"});
  board.write("rng.CR", 1u << 2 | 1u << 3);
  CHECK((board.read("rng.SR") & 0x22) == 0x22);
  CHECK(board.irq(80));
  CHECK(board.warnings("its 48 MHz clock is not") == 1);
}

TEST_CASE("stm32: what the chip is") {
  const std::map<std::string, std::pair<uint32_t, uint32_t>> kChips{{"stm32f4_disco", {0x413, 1024}},
                                                                    {"nucleo_f401re", {0x433, 512}},
                                                                    {"nucleo_f411re", {0x431, 512}},
                                                                    {"nucleo_f429zi", {0x419, 2048}},
                                                                    {"nucleo_f446re", {0x421, 512}}};
  for (const auto& [name, chip] : kChips) {
    TestBoard board(name);
    CHECK((board.read("dbgmcu.IDCODE") & 0xFFF) == chip.first);
    CHECK(board.read(0x1FFF'7A22, 2) == chip.second);
    CHECK(board.read(0x1FFF'7A10) == 1);  // the unique identifier's low word
  }
}
