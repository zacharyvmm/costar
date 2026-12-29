// What only the F7 and H7 have: their clocks, power and flash, the H7's DMA
// controllers in its domains, and its SPI, FDCAN, SDMMC, Ethernet and QUADSPI.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <exception>
#include <format>
#include <string>
#include <utility>
#include <vector>

#include "costar/target/stm32/eth_frame.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kAxiSram = 0x2400'0000, kDtcm = 0x2000'0000, kD2Sram = 0x3000'0000, kSram4 = 0x3800'0000;

// 480 MHz from the 8 MHz HSE, HCLK at 240 and the APBs at 120; PLL1Q gives 120 MHz.
void run_at_480_mhz(TestBoard& board) {
  board.set("rcc.CR", 1u << 16);
  board.wait("rcc.CR", 1u << 17, 1u << 17);
  board.write("rcc.PLLCKSELR", 2 | 4u << 4);
  board.write("rcc.PLL1DIVR", 479 | 1u << 9 | 7u << 16 | 1u << 24);
  board.write("rcc.PLLCFGR", 1u << 2 | 7u << 16);
  board.set("rcc.CR", 1u << 24);
  board.wait("rcc.CR", 1u << 25, 1u << 25);
  board.write("flash.ACR", 0x24);
  board.write("rcc.D1CFGR", 8 | 4u << 4);
  board.write("rcc.D2CFGR", 4u << 4 | 4u << 8);
  board.write("rcc.D3CFGR", 4u << 4);
  board.write("rcc.CFGR", 3);
  board.wait("rcc.CFGR", 7u << 3, 3u << 3);
}

void store(TestBoard& board, uint32_t address, const Frame& bytes) {
  for (size_t i = 0; i < bytes.size(); ++i) board.write(address + static_cast<uint32_t>(i), bytes[i], 1);
}

Frame load(TestBoard& board, uint32_t address, size_t size) {
  Frame bytes;
  for (size_t i = 0; i < size; ++i) bytes.push_back(static_cast<uint8_t>(board.read(address + static_cast<uint32_t>(i), 1)));
  return bytes;
}

Frame counting(size_t size) {
  Frame bytes;
  for (size_t i = 0; i < size; ++i) bytes.push_back(static_cast<uint8_t>(i * 7 + 1));
  return bytes;
}

}  // namespace

// ── F7 ────────────────────────────────────────────────────────────────

TEST_CASE("stm32f7 rcc: 216 MHz with over-drive, and clocks of their own for the USARTs") {
  TestBoard board("nucleo_f767zi");
  CHECK(board.core_hz() == 16'000'000);
  board.clock({"pwr", "usart3"});
  board.set("rcc.CR", 1u << 16);
  board.wait("rcc.CR", 1u << 17, 1u << 17);
  board.write("rcc.PLLCFGR", 4 | 216u << 6 | 1u << 22 | 9u << 24 | 2u << 28);
  board.set("rcc.CR", 1u << 24);
  board.wait("rcc.CR", 1u << 25, 1u << 25);
  board.set("pwr.CR1", 1u << 16);
  board.wait("pwr.CSR1", 1u << 16, 1u << 16);
  board.set("pwr.CR1", 1u << 17);
  board.wait("pwr.CSR1", 1u << 17, 1u << 17);
  board.write("flash.ACR", 7);
  board.write("rcc.CFGR", 5u << 10 | 4u << 13);
  board.set("rcc.CFGR", 2);
  board.wait("rcc.CFGR", 0xC, 0x8);
  CHECK(board.core_hz() == 216'000'000);

  board.write("rcc.DCKCFGR2", 2u << 4);  // USART3 on the HSI, while its bus has 54 MHz
  board.write("usart3.BRR", 16'000'000 / 1'000'000);
  board.write("usart3.CR1", 1u << 3 | 1);
  board.write("usart3.TDR", 'x');
  CHECK(board.wait("usart3.ISR", 1u << 6, 1u << 6) == doctest::Approx(10'000).epsilon(0.02));
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32f7 flash: a sector is erased and programmed, and seen at both of its addresses") {
  TestBoard board("nucleo_f746zg");
  const uint32_t sector = 0x0804'0000;  // the F746's sector 5 of 256 KB
  board.write("flash.KEYR", 0x4567'0123);
  board.write("flash.KEYR", 0xCDEF'89AB);
  board.write("flash.CR", 1 | 2u << 8);
  board.write(sector, 0x1234'5678);
  board.wait("flash.SR", 1u << 16, 0);
  CHECK(board.read(sector) == 0x1234'5678);
  CHECK(board.read(0x0024'0000) == 0x1234'5678);  // on the ITCM bus
  board.write("flash.CR", 2 | 5u << 3 | 2u << 8);
  board.set("flash.CR", 1u << 16);
  board.wait("flash.SR", 1u << 16, 0, 10'000'000, 1'000'000);
  CHECK(board.read(sector) == 0xFFFF'FFFF);
}

TEST_CASE("stm32f7 flash: erasing a sector takes all of it and nothing of its neighbours") {
  struct Case {
    const char* board;
    uint32_t number, offset, size_kb;
  };
  for (const auto& [name, number, offset, size_kb] :
       {Case{"nucleo_f746zg", 1, 0x8000, 32}, Case{"nucleo_f746zg", 4, 0x2'0000, 128}, Case{"nucleo_f746zg", 6, 0x8'0000, 256},
        Case{"nucleo_f767zi", 1, 0x8000, 32}, Case{"nucleo_f767zi", 4, 0x2'0000, 128}, Case{"nucleo_f767zi", 10, 0x18'0000, 256}}) {
    CAPTURE(name);
    CAPTURE(number);
    TestBoard board(name);
    board.write("flash.KEYR", 0x4567'0123);
    board.write("flash.KEYR", 0xCDEF'89AB);
    const uint32_t first = 0x0800'0000 + offset, last = first + (size_kb << 10) - 4;
    const std::array<uint32_t, 4> marks = {first - 4, first, last, last + 4};
    for (const uint32_t mark : marks) {
      board.write("flash.CR", 1 | 2u << 8);
      board.write(mark, 0x1234'5678);
      board.wait("flash.SR", 1u << 16, 0);
    }
    board.write("flash.CR", 2 | number << 3 | 2u << 8);
    board.set("flash.CR", 1u << 16);
    board.wait("flash.SR", 1u << 16, 0, 10'000'000, 1'000'000);
    CHECK(board.read(marks[0]) == 0x1234'5678);
    CHECK(board.read(marks[1]) == 0xFFFF'FFFF);
    CHECK(board.read(marks[2]) == 0xFFFF'FFFF);
    CHECK(board.read(marks[3]) == 0x1234'5678);
  }
}

namespace {

// One word by a stream of DMA1 or DMA2, memory to memory or (`from_peripheral`) for a request
// that is there at once.  LISR's TCIF0 (8) and TEIF0 (2).
uint32_t copy_word(TestBoard& board, const std::string& dma, uint32_t from, uint32_t to) {
  board.write(dma + ".LIFCR", 0x3F);
  board.write(dma + ".S0PAR", from);
  board.write(dma + ".S0M0AR", to);
  board.write(dma + ".S0NDTR", 1);
  board.write(dma + ".S0FCR", 7);
  board.write(dma + ".S0CR", 2u << 6 | 2u << 11 | 2u << 13 | 1);
  board.run_us(10);
  return board.read(dma + ".LISR") >> 2 & 0xA;
}

}  // namespace

TEST_CASE("stm32f7 dma: the ITCM RAM is the core's alone, the DTCM and the flash's other address aren't") {
  for (const char* const name : {"nucleo_f746zg", "nucleo_f767zi"}) {
    CAPTURE(name);
    TestBoard board(name);
    board.clock({"dma2"});
    const uint32_t itcm = 0x100, sram = 0x2003'0000, flash_itcm = 0x0020'0000, backup_sram = 0x4002'4000;
    board.write(itcm, 0x1234'5678);
    board.write(kDtcm, 0x8765'4321);
    CHECK(copy_word(board, "dma2", itcm, sram) == 2);
    CHECK(board.read(sram) == 0);
    CHECK(copy_word(board, "dma2", kDtcm, itcm) == 2);
    CHECK(board.read(itcm) == 0x1234'5678);
    CHECK(copy_word(board, "dma2", kDtcm, sram) == 8);
    CHECK(board.read(sram) == 0x8765'4321);
    CHECK(copy_word(board, "dma2", flash_itcm, sram) == 8);
    CHECK(board.read(sram) == board.read(0x0800'0000));
    CHECK(copy_word(board, "dma2", backup_sram, sram) == 8);
  }
}

TEST_CASE("stm32f7 dma: DMA1's peripheral port goes to APB1, and its memory port to no peripheral") {
  TestBoard board("nucleo_f767zi");
  board.clock({"dma1", "tim6", "gpioa"});
  board.write("tim6.ARR", 15);
  board.write("tim6.DIER", 1u << 8);
  board.write("tim6.CR1", 1);
  const uint32_t sram = 0x2003'0000;
  // TIM6's update has channel 7 of stream 1.
  const auto on_update = [&](uint32_t peripheral, uint32_t memory) {
    board.write("dma1.S1CR", 0);
    board.write("dma1.LIFCR", 0xF40);
    board.write("dma1.S1PAR", peripheral);
    board.write("dma1.S1M0AR", memory);
    board.write("dma1.S1NDTR", 1);
    board.write("dma1.S1CR", 7u << 25 | 2u << 11 | 2u << 13 | 1);
    board.run_us(10);
    return board.read("dma1.LISR") >> 8 & 0xA;
  };
  CHECK(on_update(board.address("tim6.ARR"), sram) == 8);
  CHECK(board.read(sram) == 15);
  CHECK(on_update(board.address("tim6.ARR"), kDtcm) == 8);
  CHECK(on_update(board.address("tim6.ARR"), 0x100) == 2);
  CHECK(on_update(board.address("gpioa.IDR"), sram) == 2);
  CHECK(on_update(sram, sram + 4) == 2);
  CHECK(on_update(board.address("tim6.ARR"), board.address("tim6.CNT")) == 2);
}

TEST_CASE("stm32f7 tim: TIM5 measures the LSI through its option register") {
  TestBoard board("nucleo_f767zi");
  board.set("rcc.CSR", 1);
  board.wait("rcc.CSR", 2, 2);
  board.clock({"tim5"});
  board.write("tim5.OR", 1u << 6);
  board.write("tim5.CCMR2", 1u << 8 | 3u << 10);  // every 8th edge
  board.write("tim5.CCER", 1u << 12);
  board.write("tim5.CR1", 1);
  board.wait("tim5.SR", 1u << 4, 1u << 4, 1'000'000, 1000);
  const uint32_t first = board.read("tim5.CCR4");
  board.wait("tim5.SR", 1u << 4, 1u << 4, 1'000'000, 1000);
  CHECK(board.read("tim5.CCR4") - first == 16'000'000 / 32'000 * 8);
}

namespace {

struct InnerTimer {
  const char* board;
  const char* timer;
};

}  // namespace

TEST_CASE("stm32 tim: channels 5 and 6 of the advanced timers set their flags, with nothing to show outside") {
  constexpr uint32_t kCompare5 = 1u << 16, kCompare6 = 1u << 17, kCompare1 = 2, kUpdate = 1;
  for (const auto& [name, timer] : {InnerTimer{"nucleo_f746zg", "tim1"}, InnerTimer{"nucleo_f767zi", "tim1"},
                                    InnerTimer{"nucleo_f767zi", "tim8"}, InnerTimer{"nucleo_h743zi", "tim1"},
                                    InnerTimer{"nucleo_h743zi", "tim8"}, InnerTimer{"nucleo_g474re", "tim1"},
                                    InnerTimer{"nucleo_l476rg", "tim1"}}) {
    CAPTURE(name);
    CAPTURE(timer);
    TestBoard board(name);
    board.clock({timer});
    const std::string tim = std::string(timer) + ".";
    board.write(tim + "PSC", 999);
    board.write(tim + "ARR", 99);
    board.write(tim + "EGR", 1);
    board.write(tim + "SR", 0);
    board.write(tim + "CCR1", 50);
    board.write(tim + "CCR5", 5);
    board.write(tim + "CCR6", 70);
    board.write(tim + "CCER", 1u << 16 | 1u << 20);
    REQUIRE_FALSE(board.unsupported(""));  // which would stop time
    board.write(tim + "CR1", 1);
    const auto run_to = [&](uint32_t count) { board.wait(tim + "CNT", 0xFFFF, count, 100'000, 500); };
    const uint32_t flags = kCompare5 | kCompare6 | kCompare1 | kUpdate;
    run_to(4);
    CHECK((board.read(tim + "SR") & flags) == 0);
    run_to(5);
    CHECK((board.read(tim + "SR") & flags) == kCompare5);
    board.write(tim + "SR", ~kCompare5);
    run_to(69);
    CHECK((board.read(tim + "SR") & flags) == kCompare1);
    run_to(71);
    CHECK((board.read(tim + "SR") & flags) == (kCompare1 | kCompare6));
    board.write(tim + "SR", 0);

    // With OC6PE a new value waits for the update.
    board.write(tim + "CCMR3", 1u << 11);
    board.write(tim + "CCR6", 80);
    run_to(90);
    CHECK((board.read(tim + "SR") & kCompare6) == 0);
    run_to(75);
    board.write(tim + "SR", 0);
    run_to(82);
    CHECK((board.read(tim + "SR") & flags) == kCompare6);

    // A counter that nobody looks at for many periods has passed them as well.
    board.write(tim + "SR", 0);
    board.run_ms(1000);
    CHECK((board.read(tim + "SR") & flags) == flags);
    CHECK(board.core().lines.empty());
    board.write(tim + "CCR5", 1u << 29 | 5);
    CHECK(board.unsupported("CCR5.GC5C1"));
  }
}

TEST_CASE("stm32f7 tim: TIM9 and TIM12 have no CR2") {
  TestBoard board("nucleo_f767zi");
  const auto has_control2 = [&](const std::string& timer) {
    const stm32::Registers& all = dynamic_cast<stm32::Model&>(*board.system().find(timer)).registers();
    return std::ranges::any_of(all, [](const stm32::Register& r) { return r.offset == 4; });
  };
  for (const char* const timer : {"tim9", "tim10", "tim11", "tim12", "tim13", "tim14"}) CHECK_FALSE(has_control2(timer));
  for (const char* const timer : {"tim1", "tim2", "tim3", "tim4", "tim5", "tim6", "tim7", "tim8"}) CHECK(has_control2(timer));
}

TEST_CASE("stm32f7 adc: TIM2's trigger output is number 11, and TIM6's 13") {
  TestBoard board("nucleo_f746zg");
  board.clock({"adc1", "tim2", "tim6"});
  board.input("adc1", 4, 1650);
  board.write("adc1.SQR3", 4);
  for (const auto& [timer, number] : {std::pair<std::string, uint32_t>{"tim2", 11}, {"tim6", 13}}) {
    board.write("adc1.CR2", number << 24 | 1u << 28 | 1);
    board.write(timer + ".CR2", 2u << 4);  // TRGO: the update
    board.write(timer + ".ARR", 1600 - 1);
    board.write("adc1.SR", 0);
    board.run_us(200);
    CHECK((board.read("adc1.SR") & 2) == 0);
    board.write(timer + ".CR1", 1);
    board.run_us(110);
    CHECK((board.read("adc1.SR") & 2) != 0);
    CHECK(board.read("adc1.DR") == 2048);
    board.write(timer + ".CR1", 0);
  }
}

// ── H7: external memory ───────────────────────────────────────────────

TEST_CASE("stm32h7 fmc: startup code closes the first bank, but there is no memory to open") {
  TestBoard board("nucleo_h743zi");
  board.clock({"fmc"});
  CHECK(board.read("fmc.BCR1") == 0x30DB);
  board.write("fmc.BCR1", 0x30D2);
  CHECK(board.read("fmc.BCR1") == 0x30D2);
  CHECK(board.warnings() == 0);
  board.write("fmc.BCR1", 0x8000'30DB);
  CHECK(board.unsupported("external memory (BCR1)"));
}

// ── H7: the AXI interconnect ──────────────────────────────────────────

TEST_CASE("stm32h7 axi: TARG7_FN_MOD keeps its two override bits until a reset") {
  constexpr uint32_t kTarg7FnMod = 0x5100'8108;
  for (const char* const name : {"nucleo_h743zi", "nucleo_h753zi"}) {
    CAPTURE(name);
    TestBoard board(name);
    CHECK(board.read(kTarg7FnMod) == 0);
    board.write(kTarg7FnMod, board.read(kTarg7FnMod) | 1);  // as Hubris and NuttX do
    CHECK(board.read(kTarg7FnMod) == 1);
    const auto limited = board.system().save();
    board.write(kTarg7FnMod, 0xFFFF'FFFF);
    CHECK(board.read(kTarg7FnMod) == 3);  // the others are reserved
    board.system().restore(limited);
    CHECK(board.read(kTarg7FnMod) == 1);
    board.system().reset();
    CHECK(board.read(kTarg7FnMod) == 0);
    CHECK(board.warnings() == 0);
    CHECK_FALSE(board.unsupported(""));
  }
}

TEST_CASE("stm32h7 axi: the registers around TARG7_FN_MOD still stop the machine") {
  struct Case {
    uint32_t address;
    const char* part;
  };
  // The block's first and last word, TARG7_FN_MOD2, both neighbours, and TARG1's and INI1's FN_MOD.
  for (const auto& [address, part] : {Case{0x5100'0000, "axi:"}, Case{0x5100'2108, "axi:"}, Case{0x5100'8024, "axi:"},
                                      Case{0x5100'8104, "axi:"}, Case{0x5100'810C, "axi_after_targ7:"},
                                      Case{0x5104'2108, "axi_after_targ7:"}, Case{0x510F'FFFC, "axi_after_targ7:"}}) {
    for (const char* const name : {"nucleo_h743zi", "nucleo_h753zi"}) {
      for (const bool writes : {false, true}) {
        CAPTURE(name);
        CAPTURE(address);
        CAPTURE(writes);
        TestBoard board(name);
        if (writes) board.write(address, 1); else board.read(address);
        CHECK(board.unsupported(part));
      }
    }
  }
}

// ── H7: clocks and flash ──────────────────────────────────────────────

TEST_CASE("stm32h7 rcc: 480 MHz, and what the domains get of it") {
  TestBoard board("nucleo_h743zi");
  CHECK(board.core_hz() == 64'000'000);
  run_at_480_mhz(board);
  CHECK(board.core_hz() == 480'000'000);
  board.clock({"tim2", "tim1", "usart3"});
  for (const std::string timer : {"tim1", "tim2"}) {
    board.write(timer + ".ARR", 0xFFFF);
    board.write(timer + ".CR1", 1);
    const uint32_t before = board.read(timer + ".CNT");
    board.run_us(100);
    CHECK(board.read(timer + ".CNT") - before == 24'000);  // twice the APB clock
  }
  board.write("usart3.BRR", 120);
  board.write("usart3.CR1", 1u << 3 | 1);
  board.write("usart3.TDR", 'x');
  CHECK(board.wait("usart3.ISR", 1u << 6, 1u << 6) == doctest::Approx(10'000).epsilon(0.02));
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32h7 rcc: a PLL's fraction, and a core clock that its flash wait states don't allow") {
  TestBoard board("nucleo_h743zi");
  board.write("rcc.PLLCKSELR", 0 | 32u << 4);  // 2 MHz of the HSI
  board.write("rcc.PLL1DIVR", 199 | 1u << 9);
  board.write("rcc.PLL1FRACR", 4096u << 3);  // times 200.5
  board.write("rcc.PLLCFGR", 1 | 1u << 2 | 1u << 16);
  board.set("rcc.CR", 1u << 24);
  board.wait("rcc.CR", 1u << 25, 1u << 25);
  board.write("rcc.CFGR", 3);
  board.wait("rcc.CFGR", 7u << 3, 3u << 3);
  CHECK(board.core_hz() == 200'500'000);
  CHECK(board.warnings("wait states") == 0);
  board.write("flash.ACR", 1);
  CHECK(board.warnings("wait states") == 1);
}

TEST_CASE("stm32h7 rcc: PLL2 and PLL3 have rates of their own, and a snapshot while they start") {
  TestBoard board("nucleo_h743zi");
  board.clock({"usart1", "usart2"});
  board.write("rcc.PLLCKSELR", 32u << 12 | 16u << 20);  // 2 MHz and 4 MHz of the HSI
  board.write("rcc.PLL2DIVR", 99 | 2u << 16);
  board.write("rcc.PLL2FRACR", 4096u << 3);  // times 100.5, by 3: 67 MHz
  board.write("rcc.PLL3DIVR", 59 | 4u << 16);
  board.write("rcc.PLL3FRACR", 1024u << 3);  // times 60.125, by 5: 48.1 MHz
  board.write("rcc.PLLCFGR", 1u << 4 | 1u << 8 | 1u << 20 | 1u << 23);
  board.write("rcc.D2CCIP2R", 1u << 3 | 2);  // USART1 on PLL2Q, USART2 on PLL3Q
  board.write("usart1.BRR", 670);
  board.write("usart2.BRR", 481);
  for (const std::string usart : {"usart1", "usart2"}) board.write(usart + ".CR1", 1u << 3 | 1);
  const auto send = [&](const std::string& usart) {
    board.write(usart + ".ICR", 1u << 6);
    board.write(usart + ".TDR", 0x55);
    return board.wait(usart + ".ISR", 1u << 6, 1u << 6, 1000, 10);
  };
  const auto start_up = [&] {
    std::vector<Time> times;
    times.push_back(board.wait("rcc.CR", 1u << 27, 1u << 27, 1000, 10));
    board.set("rcc.CR", 1u << 28);
    times.push_back(board.wait("rcc.CR", 1u << 29, 1u << 29, 1000, 10));
    times.push_back(send("usart1"));
    times.push_back(send("usart2"));
    return times;
  };
  board.set("rcc.CR", 1u << 26);
  board.run_us(5);
  CHECK((board.read("rcc.CR") & 1u << 27) == 0);
  const std::vector<uint8_t> starting = board.system().save();
  const std::vector<Time> first = start_up();
  CHECK(first[2] == doctest::Approx(100'000).epsilon(0.001));
  CHECK(first[3] == doctest::Approx(100'000).epsilon(0.001));
  const std::vector<uint8_t> end = board.system().save();
  board.system().restore(starting);
  CHECK(start_up() == first);
  CHECK(board.system().save() == end);
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32h7 flash: words of 256 bits, in two banks that work side by side") {
  TestBoard board("nucleo_h743zi");
  const uint32_t first = 0x0802'0000, second = 0x0810'0000;
  for (const std::string bank : {"1", "2"}) {
    board.write("flash.KEYR" + bank, 0x4567'0123);
    board.write("flash.KEYR" + bank, 0xCDEF'89AB);
  }
  board.write("flash.CR2", 1u << 2 | 3u << 4);  // SER, sector 0
  board.set("flash.CR2", 1u << 7);
  CHECK((board.read("flash.SR2") & 1) == 1);

  board.write("flash.CR1", 1u << 1 | 3u << 4 | 1u << 16);  // PG, EOPIE
  for (uint32_t i = 0; i < 7; ++i) board.write(first + 4 * i, 0x1000 + i);
  CHECK((board.read("flash.SR1") & 3) == 2);  // the write buffer waits for the rest
  CHECK(board.read(first) == 0xFFFF'FFFF);
  board.write(first + 28, 0x1007);
  CHECK((board.read("flash.SR1") & 1) == 1);
  CHECK(board.wait("flash.SR1", 1, 0, 1000) == doctest::Approx(100'000).epsilon(0.01));
  for (uint32_t i = 0; i < 8; ++i) CHECK(board.read(first + 4 * i) == 0x1000 + i);
  CHECK(board.irq(4));
  board.write("flash.CCR1", 1u << 16);
  CHECK_FALSE(board.irq(4));
  CHECK((board.read("flash.SR2") & 1) == 1);  // still erasing
  board.wait("flash.SR2", 1, 0, 2'000'000, 1'000'000);

  board.write("flash.CR2", 1u << 1);
  board.write(second, 0xAB, 1);
  board.set("flash.CR2", 1u << 6);  // FW: the rest is ones
  board.wait("flash.SR2", 1, 0);
  CHECK(board.read(second) == 0xFFFF'FFAB);
  CHECK(board.warnings() == 0);

  for (uint32_t i = 0; i < 8; ++i) board.write(first + 4 * i, 0);
  CHECK(board.warnings("programmed again without an erase") == 1);
}

TEST_CASE("stm32h7: registers for which vendors' files have no reset value start as RM0433 says") {
  TestBoard board("nucleo_h743zi");
  board.clock({"fdcan_ccu"});
  CHECK(board.read("exti.IMR1") == 0xFFC0'0000);  // the lines that a part drives directly
  CHECK(board.read("exti.IMR2") == 0xFFF5'FFFF);
  CHECK(board.read("exti.IMR3") == 0x018B'FFFF);
  CHECK(board.read("fdcan_ccu.CCFG") == 4);
  CHECK(board.read("fdcan_ccu.CSTAT") == 0x0203'FFFF);
}

TEST_CASE("stm32h7 hsem: a lock is taken in two steps or one, and its release interrupts") {
  TestBoard board("nucleo_h743zi");
  board.clock({"hsem"});
  board.write("hsem.C1IER", 1u << 5);
  board.write("hsem.R5", 1u << 31 | 3u << 8 | 7);
  CHECK(board.read("hsem.R5") == (1u << 31 | 3u << 8 | 7));
  board.write("hsem.R5", 1u << 31 | 3u << 8 | 8);  // another process: too late
  CHECK(board.read("hsem.R5") == (1u << 31 | 3u << 8 | 7));
  CHECK(board.read("hsem.RLR5") == (1u << 31 | 3u << 8 | 7));
  board.write("hsem.R5", 3u << 8 | 8);  // and it can't free it
  CHECK(board.read("hsem.R5") != 0);
  CHECK_FALSE(board.irq(125));
  board.write("hsem.R5", 3u << 8 | 7);
  CHECK(board.read("hsem.R5") == 0);
  CHECK(board.irq(125));
  board.write("hsem.C1ICR", 1u << 5);
  CHECK_FALSE(board.irq(125));
  CHECK(board.read("hsem.RLR5") == (1u << 31 | 3u << 8));  // in one step, as process 0
}

// ── H7: SPI and the DMA controllers ───────────────────────────────────

namespace {

struct SpiBoard : TestBoard {
  SpiBoard() : TestBoard("nucleo_h743zi", [](BoardSpec& b) { part_of(b, "spi1").params["loopback"] = true; }) {
    run_at_480_mhz(*this);
    clock({"spi1", "dma1"});
  }
  // As the master, with NSS by software, of 8 bits at 120 MHz / 8.
  void start(uint32_t size, uint32_t config = 0) {
    write("spi1.CFG1", 7 | 7u << 16 | 2u << 28 | config);
    write("spi1.CFG2", 1u << 22 | 1u << 26);
    write("spi1.CR2", size);
    write("spi1.CR1", 1u << 12);
    write("spi1.CR1", 1u << 12 | 1);
  }
};

}  // namespace

TEST_CASE("stm32 spi v3: a transfer of known length ends itself") {
  SpiBoard board;
  board.start(5);
  board.write("spi1.IER", 1u << 3);
  board.write("spi1.TXDR", 0x4433'2211);
  board.write("spi1.TXDR", 0x55, 1);
  CHECK((board.read("spi1.SR") & 1u << 4) != 0);  // TXTF: all of TSIZE is in the FIFO
  CHECK((board.read("spi1.SR") & 1u << 1) == 0);  // and there's no room for more
  board.set("spi1.CR1", 1u << 9);
  CHECK(board.wait("spi1.SR", 1u << 3, 1u << 3, 100, 10) == doctest::Approx(5 * 8 * 1000 / 15).epsilon(0.02));
  CHECK(board.irq(35));
  CHECK((board.read("spi1.CR1") & 1u << 9) == 0);
  CHECK((board.read("spi1.SR") & 1u << 15) != 0);  // RXWNE
  CHECK(board.read("spi1.RXDR") == 0x4433'2211);
  CHECK(board.read("spi1.RXDR", 1) == 0x55);
  CHECK((board.read("spi1.SR") & 1) == 0);
  board.write("spi1.IFCR", 0xFF8);
  CHECK_FALSE(board.irq(35));
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 spi v3: by DMA from the AXI SRAM, with a CRC after the data") {
  SpiBoard board;
  const Frame sent = counting(100);
  store(board, kAxiSram, sent);
  const uint32_t stream = 1u << 10;                 // MINC
  board.write("dmamux1.C0CR", 37);                  // spi1_rx
  board.write("dmamux1.C1CR", 38);                  // spi1_tx
  board.write("dma1.S0PAR", board.address("spi1.RXDR"));
  board.write("dma1.S0M0AR", kAxiSram + 0x100);
  board.write("dma1.S0NDTR", 100);
  board.write("dma1.S0CR", stream | 1);
  board.write("dma1.S1PAR", board.address("spi1.TXDR"));
  board.write("dma1.S1M0AR", kAxiSram);
  board.write("dma1.S1NDTR", 100);
  board.write("dma1.S1CR", stream | 1u << 6 | 1);
  board.start(100, 1u << 14 | 1u << 15 | 1u << 22);
  board.set("spi1.CR1", 1u << 9);
  board.wait("spi1.SR", 1u << 3, 1u << 3, 1000);
  board.run_us(1);
  CHECK(load(board, kAxiSram + 0x100, 100) == sent);
  CHECK((board.read("spi1.SR") & (1u << 7 | 1u << 6)) == 0);  // neither a wrong CRC nor an overrun
  CHECK(board.read("spi1.TXCRC") == board.read("spi1.RXCRC"));
  CHECK((board.read("dma1.S0CR") & 1) == 0);
}

TEST_CASE("stm32 spi v3: the FIFO holds as many data frames as their bytes let it") {
  struct Case {
    uint32_t bits, held;  // in the 16 bytes of SPI1
  };
  for (const auto& [bits, held] : {Case{4, 16}, Case{8, 16}, Case{9, 8}, Case{16, 8}, Case{17, 5}, Case{24, 5}, Case{25, 4}, Case{32, 4}}) {
    CAPTURE(bits);
    const unsigned width = bits > 16 ? 4 : bits > 8 ? 2 : 1;
    constexpr uint32_t kOverrun = 1u << 6, kEnd = 1u << 3, kPacketIn = 1, kWordIn = 1u << 15;
    // One frame more than fits is the first to be lost.
    for (const uint32_t size : {held, held + 1}) {
      CAPTURE(size);
      SpiBoard board;
      board.write("spi1.CFG1", (bits - 1) | 7u << 16 | 2u << 28);
      board.write("spi1.CFG2", 1u << 22 | 1u << 26);
      board.write("spi1.CR2", size);
      board.write("spi1.CR1", 1u << 12);
      board.write("spi1.CR1", 1u << 12 | 1);
      board.set("spi1.CR1", 1u << 9);
      const uint32_t mask = bits == 32 ? ~0u : (1u << bits) - 1;
      for (uint32_t i = 0; i < size; ++i) {
        board.wait("spi1.SR", 2, 2, 100);  // TXP
        board.write("spi1.TXDR", (0x89AB'CDEF * (i + 1)) & mask, width);
      }
      board.wait("spi1.SR", kEnd, kEnd, 100);
      CHECK(((board.read("spi1.SR") & kOverrun) != 0) == (size > held));
      CHECK((board.read("spi1.SR") & kWordIn) != 0);
      for (uint32_t i = 0; i < held; ++i) {
        CHECK((board.read("spi1.SR") & kPacketIn) != 0);
        CHECK(board.read("spi1.RXDR", width) == ((0x89AB'CDEF * (i + 1)) & mask));
      }
      CHECK((board.read("spi1.SR") & (kPacketIn | kWordIn)) == 0);
    }
    // And before the transfer starts, the transmitter takes as many.
    SpiBoard board;
    board.write("spi1.CFG1", (bits - 1) | 7u << 16 | 2u << 28);
    board.write("spi1.CFG2", 1u << 22 | 1u << 26);
    board.write("spi1.CR1", 1u << 12);
    board.write("spi1.CR1", 1u << 12 | 1);
    for (uint32_t i = 0; i < held; ++i) {
      CHECK((board.read("spi1.SR") & 2) != 0);
      board.write("spi1.TXDR", i, width);
    }
    CHECK((board.read("spi1.SR") & 2) == 0);
    CHECK(board.warnings() == 0);
  }
}

TEST_CASE("stm32 spi v3: the last packet, if it is shorter, is asked for as soon as it fits") {
  constexpr uint32_t kPacketOf8 = 7u << 5, kRoom = 2, kPacketIn = 1, kBoth = 4, kAllLoaded = 1u << 4, kEnd = 1u << 3;
  const Time frame = 8 * 1000 / 15;  // ns, of 8 bits at 15 MHz
  SpiBoard board;
  board.start(17, kPacketOf8);
  board.write("spi1.IER", kRoom | kBoth | kEnd);
  for (uint32_t i = 0; i < 16; i += 4) board.write("spi1.TXDR", 0x0403'0201 + 0x0404'0404 * (i / 4));
  CHECK((board.read("spi1.SR") & kRoom) == 0);
  CHECK_FALSE(board.irq(35));
  board.set("spi1.CR1", 1u << 9);
  // The first frame leaves the FIFO as it starts.
  CHECK(board.wait("spi1.SR", kRoom, kRoom, 100, 10) < frame);
  CHECK(board.irq(35));
  board.write("spi1.TXDR", 17, 1);
  CHECK((board.read("spi1.SR") & (kRoom | kAllLoaded)) == kAllLoaded);
  CHECK(board.read("spi1.IER") == kEnd);  // TXPIE and DXPIE go with TXTF
  board.run_ns(8 * frame + 100);
  CHECK((board.read("spi1.SR") & kPacketIn) != 0);
  for (int i = 0; i < 2; ++i) board.read("spi1.RXDR");
  board.wait("spi1.SR", kPacketIn, kPacketIn, 100);
  for (int i = 0; i < 2; ++i) board.read("spi1.RXDR");
  board.wait("spi1.SR", kEnd, kEnd, 100);
  // The rest is less than a packet: RXP doesn't tell of it, RXPLVL does.
  CHECK((board.read("spi1.SR") & kPacketIn) == 0);
  CHECK((board.read("spi1.SR") >> 13 & 3) == 1);
  CHECK(board.read("spi1.RXDR", 1) == 17);
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 spi v3: DMA in packets moves the shorter last one too") {
  SpiBoard board;
  const Frame sent = counting(21);
  store(board, kAxiSram, sent);
  const uint32_t stream = 1u << 10;                 // MINC
  board.write("dmamux1.C0CR", 37);                  // spi1_rx
  board.write("dmamux1.C1CR", 38);                  // spi1_tx
  board.write("dma1.S0PAR", board.address("spi1.RXDR"));
  board.write("dma1.S0M0AR", kAxiSram + 0x100);
  board.write("dma1.S0NDTR", 21);
  board.write("dma1.S0CR", stream | 1);
  board.write("dma1.S1PAR", board.address("spi1.TXDR"));
  board.write("dma1.S1M0AR", kAxiSram);
  board.write("dma1.S1NDTR", 21);
  board.write("dma1.S1CR", stream | 1u << 6 | 1);
  board.start(21, 7u << 5 | 1u << 14 | 1u << 15);
  board.set("spi1.CR1", 1u << 9);
  // Without a gap between the frames: the FIFO never runs empty.
  CHECK(board.wait("spi1.SR", 1u << 3, 1u << 3, 1000, 10) == doctest::Approx(21 * 8 * 1000 / 15).epsilon(0.02));
  board.run_us(1);
  CHECK(load(board, kAxiSram + 0x100, 21) == sent);
}

TEST_CASE("stm32h7 dma: the DTCM is out of reach of DMA1, and all but SRAM4 of BDMA's") {
  TestBoard board("nucleo_h743zi");
  board.clock({"dma2", "bdma1"});
  const auto copy = [&](uint32_t from, uint32_t to) {
    board.write("dma2.LIFCR", 0x3F);
    board.write("dma2.S0PAR", from);
    board.write("dma2.S0M0AR", to);
    board.write("dma2.S0NDTR", 4);
    board.write("dma2.S0FCR", 7);
    board.write("dma2.S0CR", 2u << 6 | 1u << 9 | 1u << 10 | 2u << 11 | 2u << 13 | 1);  // memory to memory, words
    board.run_us(10);
    return board.read("dma2.LISR") >> 2 & 0xE;  // TCIF, HTIF, TEIF
  };
  board.write(kD2Sram, 0x1234'5678);
  CHECK((copy(kD2Sram, kAxiSram) & 0xA) == 8);
  CHECK(board.read(kAxiSram) == 0x1234'5678);
  CHECK((copy(kDtcm, kAxiSram) & 0xA) == 2);

  const auto copy_in_d3 = [&](uint32_t from, uint32_t to) {
    board.write("bdma1.IFCR", 0xF);
    board.write("bdma1.CCR1", 0);
    board.write("bdma1.CPAR1", from);
    board.write("bdma1.CMAR1", to);
    board.write("bdma1.CNDTR1", 4);
    board.write("bdma1.CCR1", 1u << 14 | 1u << 7 | 1u << 6 | 2u << 8 | 2u << 10 | 1);
    board.run_us(10);
    return board.read("bdma1.ISR") & 0xA;  // TCIF1, TEIF1
  };
  board.write(kSram4, 0x8765'4321);
  CHECK(copy_in_d3(kSram4, kSram4 + 0x100) == 2);
  CHECK(board.read(kSram4 + 0x100) == 0x8765'4321);
  CHECK(copy_in_d3(kAxiSram, kSram4) == 8);
}

TEST_CASE("stm32h7 dmamux: its generators' signals aren't the EXTI lines") {
  TestBoard board("nucleo_h743zi");
  board.clock({"dma1", "gpioa", "syscfg"});
  board.write(board.address("gpioa.MODER"), 0xFFFF'FFFC);
  board.write("exti.RTSR1", 1);
  board.write("dma1.S0PAR", board.address("gpioa.IDR"));
  board.write("dma1.S0M0AR", kAxiSram);
  board.write("dma1.S0NDTR", 8);
  board.write("dma1.S0CR", 1u << 10 | 2u << 11 | 2u << 13 | 1);
  board.write("dmamux1.C0CR", 5);                        // the fifth generator
  board.write("dmamux1.RG4CR", 6 | 1u << 16 | 1u << 17);  // signal 6 is EXTI0
  board.input("gpioa", 16, 1);
  board.run_us(1);
  CHECK(board.read("dma1.S0NDTR") == 7);
  CHECK((board.read(kAxiSram) & 1) == 1);
  board.write("dmamux1.RG4CR", 3 | 1u << 16 | 1u << 17);  // LPTIM1's output
  CHECK(board.unsupported("signal 3"));
}

TEST_CASE("stm32h7 mdma: a software request copies a block from the DTCM, which it can reach") {
  TestBoard board("nucleo_h743zi");
  board.clock({"mdma"});
  const Frame data = counting(1000);
  store(board, kDtcm, data);
  board.write("mdma.C3SAR", kDtcm);
  board.write("mdma.C3DAR", kAxiSram);
  board.write("mdma.C3BNDTR", 1000);
  board.write("mdma.C3TBR", 1u << 16);  // SBUS: by the AHB bus
  // Both addresses go up by words, 128 bytes a buffer; one request is for the whole block.
  board.write("mdma.C3TCR", 2 | 2u << 2 | 2u << 4 | 2u << 6 | 2u << 8 | 2u << 10 | 127u << 18 | 1u << 28 | 1u << 30);
  board.write("mdma.C3CR", 1u << 2 | 1);
  board.run_us(100);
  CHECK(board.read("mdma.C3BNDTR") == 1000);
  board.write("mdma.C3CR", 1u << 2 | 1 | 1u << 16);
  board.wait("mdma.C3ISR", 2, 2, 100);
  CHECK(load(board, kAxiSram, 1000) == data);
  CHECK(board.read(kAxiSram + 1000) == 0);
  CHECK(board.irq(122));
  CHECK(board.read("mdma.GISR0") == 1u << 3);
  CHECK((board.read("mdma.C3CR") & 1) == 0);
  board.write("mdma.C3IFCR", 0x1F);
  CHECK_FALSE(board.irq(122));
}

TEST_CASE("stm32h7 mdma: the end of a DMA stream starts a list, which clears its cause") {
  TestBoard board("nucleo_h743zi");
  board.clock({"mdma", "dma1", "dma2"});
  board.write(kD2Sram, 0x1111'1111);
  board.write(kD2Sram + 0x10, 0x2222'2222);
  // The list's second element, which goes on to nothing.
  const uint32_t element = kAxiSram + 0x1000;
  const uint32_t control = 2 | 2u << 2 | 2u << 4 | 2u << 6 | 2u << 8 | 2u << 10 | 3u << 18 | 3u << 28;
  const std::vector<uint32_t> next = {control, 4, kD2Sram + 0x10, kDtcm + 4, 0, 0, 8 | 1u << 17, 0, 0, 0};
  for (uint32_t i = 0; i < next.size(); ++i) board.write(element + 4 * i, next[i]);
  board.write("mdma.C0TCR", control);
  board.write("mdma.C0BNDTR", 4);
  board.write("mdma.C0SAR", kD2Sram);
  board.write("mdma.C0DAR", kDtcm);
  board.write("mdma.C0LAR", element);
  board.write("mdma.C0TBR", 8 | 1u << 17);  // dma2_stream0_tc; the destination is on the AHB bus
  board.write("mdma.C0MAR", board.address("dma2.LIFCR"));
  board.write("mdma.C0MDR", 1u << 5);
  board.write("mdma.C0CR", 1);
  board.run_us(10);
  CHECK(board.read(kDtcm) == 0);

  board.write("dma2.S0PAR", kD2Sram + 0x20);
  board.write("dma2.S0M0AR", kD2Sram + 0x30);
  board.write("dma2.S0NDTR", 1);
  board.write("dma2.S0CR", 2u << 6 | 2u << 11 | 2u << 13 | 1);
  board.run_us(10);
  CHECK(board.read(kDtcm) == 0x1111'1111);
  CHECK(board.read(kDtcm + 4) == 0x2222'2222);
  CHECK((board.read("dma2.LISR") & 1u << 5) == 0);
  CHECK((board.read("mdma.C0ISR") & 0x1F) == 0x1E);
}

namespace {

constexpr uint32_t kMdmaError = 1, kMdmaAllDone = 2, kMdmaRepeatsDone = 4, kMdmaBlockDone = 8, kMdmaBufferDone = 16;

struct MdmaBoard : TestBoard {
  MdmaBoard() : TestBoard("nucleo_h743zi") { clock({"mdma"}); }
  // Items of 2^`size` bytes, both addresses going up; one request does everything (TRGM).
  static uint32_t control(uint32_t size) {
    return 2 | 2u << 2 | size << 4 | size << 6 | size << 8 | size << 10 | 127u << 18 | 3u << 28 | 1u << 30;
  }
  uint32_t copy(uint32_t from, uint32_t to, uint32_t bytes, uint32_t buses, uint32_t size = 2, uint32_t list = 0) {
    write("mdma.C0CR", 0);
    write("mdma.C0IFCR", 0x1F);
    write("mdma.C0TCR", control(size));
    write("mdma.C0BNDTR", bytes);
    write("mdma.C0SAR", from);
    write("mdma.C0DAR", to);
    write("mdma.C0TBR", buses);
    write("mdma.C0LAR", list);
    write("mdma.C0CR", 1);
    write("mdma.C0CR", 1 | 1u << 16);
    run_us(20);
    return read("mdma.C0ISR") & 0x1F;
  }
};

}  // namespace

TEST_CASE("stm32h7 mdma: each of its two buses reaches what is on it") {
  MdmaBoard board;
  constexpr uint32_t kSourceOnAhb = 1u << 16, kDestinationOnAhb = 1u << 17, kItcm = 0x100, kDone = 0x1E;
  constexpr uint32_t kWriting = 1u << 7;
  board.write(kDtcm, 0x1234'5678);
  board.write(kItcm, 0x8765'4321);
  board.write(kAxiSram + 4, 0x5555'5555);

  CHECK(board.copy(kDtcm, kAxiSram, 4, 0) == kMdmaError);
  CHECK(board.read("mdma.C0ESR") == 0);
  CHECK(board.read(kAxiSram) == 0);
  CHECK((board.read("mdma.C0CR") & 1) == 0);
  CHECK(board.copy(kItcm, kAxiSram, 4, 0) == kMdmaError);
  CHECK(board.copy(kAxiSram + 4, kDtcm, 4, 0) == kMdmaError);
  CHECK(board.read("mdma.C0ESR") == kWriting);
  CHECK(board.read(kDtcm) == 0x1234'5678);
  CHECK(board.copy(kAxiSram + 4, kAxiSram, 4, kSourceOnAhb) == kMdmaError);
  CHECK(board.read("mdma.C0ESR") == 4);  // the low bits of the address
  board.write("mdma.C0IFCR", 1);
  CHECK(board.read("mdma.C0ESR") == 0);
  CHECK(board.copy(kAxiSram + 4, kAxiSram, 4, kDestinationOnAhb) == kMdmaError);
  CHECK(board.read("mdma.C0ESR") == kWriting);

  CHECK(board.copy(kDtcm, kAxiSram, 4, kSourceOnAhb) == kDone);
  CHECK(board.read(kAxiSram) == 0x1234'5678);
  CHECK(board.copy(kItcm, kDtcm, 4, kSourceOnAhb | kDestinationOnAhb) == kDone);
  CHECK(board.read(kDtcm) == 0x8765'4321);
  CHECK(board.copy(kAxiSram, kSram4, 4, 0) == kDone);
  CHECK(board.copy(kAxiSram, kD2Sram, 4, 0) == kDone);

  // The AHB bus is 32 bits wide.
  CHECK(board.copy(kDtcm, kAxiSram, 8, kSourceOnAhb, 3) == kMdmaError);
  CHECK(board.copy(kAxiSram, kDtcm, 8, kDestinationOnAhb, 3) == kMdmaError);
  CHECK(board.copy(kAxiSram, kD2Sram, 8, 0, 3) == kDone);
  // AHB2 is out of the AXI port's reach.
  board.clock({"rng"});
  CHECK(board.copy(board.address("rng.CR"), kAxiSram, 4, 0) == kMdmaError);

  // A list is read over AXI.
  CHECK(board.copy(kAxiSram, kD2Sram, 4, 0, 2, kDtcm + 0x100) == (kMdmaError | 0x1C));
  CHECK(board.read("mdma.C0ESR") == 1u << 8);
  // An address and a block have to go with the size of the data.
  CHECK(board.copy(kAxiSram + 2, kD2Sram, 4, 0) == kMdmaError);
  CHECK(board.read("mdma.C0ESR") == (1u << 10 | 2));
  CHECK(board.copy(kAxiSram, kD2Sram, 6, 0) == kMdmaError);
  CHECK(board.read("mdma.C0ESR") == (1u << 11 | 4));  // the last item
}

TEST_CASE("stm32h7 mdma: nothing is done for a block of zero bytes") {
  MdmaBoard board;
  board.write(kAxiSram, 0xA5A5'A5A5);
  CHECK(board.copy(kAxiSram, kD2Sram, 0, 0) == 0);
  CHECK(board.read(kD2Sram) == 0);
  CHECK(board.read("mdma.C0BNDTR") == 0);
  CHECK(board.read("mdma.C0SAR") == kAxiSram);
  CHECK((board.read("mdma.C0CR") & 1) == 1);
  CHECK((board.read("mdma.C0ISR") & 1u << 16) != 0);  // the request waits
  // Repeating nothing is nothing.
  CHECK(board.copy(kAxiSram, kD2Sram, 3u << 20, 0) == 0);
  CHECK(board.read("mdma.C0BNDTR") == 3u << 20);
  CHECK(board.read(kD2Sram) == 0);

  // Another channel, of a lower priority by its number, isn't held up.
  board.write("mdma.C1TCR", MdmaBoard::control(2));
  board.write("mdma.C1BNDTR", 4);
  board.write("mdma.C1SAR", kAxiSram);
  board.write("mdma.C1DAR", kD2Sram + 0x20);
  board.write("mdma.C1CR", 1);
  board.write("mdma.C1CR", 1 | 1u << 16);
  board.run_us(1);
  CHECK(board.read(kD2Sram + 0x20) == 0xA5A5'A5A5);
}

TEST_CASE("stm32h7 mdma: blocks are repeated, and a list that loads a block of zero bytes stops there") {
  MdmaBoard board;
  for (uint32_t i = 0; i < 3; ++i) board.write(kAxiSram + 4 * i, 0x1111'1111 * (i + 1));
  const uint32_t element = kAxiSram + 0x1000;
  const std::vector<uint32_t> next = {MdmaBoard::control(2), 0, kAxiSram, kD2Sram + 0x100, 0, 0, 0, 0, 0, 0};
  for (uint32_t i = 0; i < next.size(); ++i) board.write(element + 4 * i, next[i]);
  // Three blocks of a word, the destination going on by 4 bytes more after each.
  board.write("mdma.C0BRUR", 4u << 16);
  CHECK(board.copy(kAxiSram, kD2Sram, 4 | 2u << 20, 0, 2, element) == (kMdmaRepeatsDone | kMdmaBlockDone | kMdmaBufferDone));
  CHECK(board.read(kD2Sram) == 0x1111'1111);
  CHECK(board.read(kD2Sram + 8) == 0x2222'2222);
  CHECK(board.read(kD2Sram + 16) == 0x3333'3333);
  CHECK(board.read(kD2Sram + 0x100) == 0);
  CHECK(board.read("mdma.C0BNDTR") == 0);
  CHECK(board.read("mdma.C0DAR") == kD2Sram + 0x100);
  CHECK((board.read("mdma.C0CR") & 1) == 1);  // on, and not done
  CHECK((board.read("mdma.C0ISR") & kMdmaAllDone) == 0);
}

// ── H7: ADC ───────────────────────────────────────────────────────────

TEST_CASE("stm32h7 adc: 16 bits, from a channel that is connected first") {
  TestBoard board("nucleo_h743zi");
  board.clock({"adc1"});
  board.write("adc_common.CCR", 1u << 16);  // the system clock, 64 MHz
  board.write("adc1.CR", 1u << 28);
  board.run_us(10);
  board.write("adc1.ISR", 1);
  board.set("adc1.CR", 1);
  board.wait("adc1.ISR", 1, 1);
  board.input("adc1", 4, 1650);
  board.write("adc1.PCSEL", 1u << 4);
  board.write("adc1.SQR1", 4u << 6);
  board.set("adc1.CR", 1u << 2);
  board.wait("adc1.ISR", 4, 4, 100);
  CHECK(board.read("adc1.DR") == 32768);
  board.write("adc1.CFGR", 2u << 2);  // 12 bits
  board.set("adc1.CR", 1u << 2);
  board.wait("adc1.ISR", 4, 4, 100);
  CHECK(board.read("adc1.DR") == 2048);

  // The DMA in one-shot mode: a channel that is enabled again is served again, without a
  // write to CFGR; one that goes round is not.
  board.clock({"dma1"});
  board.write("adc1.CFGR", 2u << 2 | 1);
  board.write("dmamux1.C0CR", 9);  // adc1
  board.write("dma1.S0PAR", board.address("adc1.DR"));
  const auto convert = [&](uint32_t circular) {
    board.write("dma1.LIFCR", 0x3D);
    board.write("dma1.S0M0AR", kAxiSram);
    board.write("dma1.S0NDTR", 1);
    board.write("dma1.S0CR", 1u << 13 | 1u << 11 | circular | 1);
    board.write(kAxiSram, 0);
    board.set("adc1.CR", 1u << 2);
    board.run_us(20);
    return board.read(kAxiSram);
  };
  CHECK(convert(0) == 2048);
  CHECK(convert(0) == 2048);
  CHECK(convert(1u << 8) == 2048);
  board.write(kAxiSram, 0);
  board.set("adc1.CR", 1u << 2);
  board.run_us(20);
  CHECK(board.read(kAxiSram) == 0);
}

TEST_CASE("stm32h7 adc: a fixed divider by two follows both of its clocks") {
  constexpr uint32_t kSynchronous = 1u << 16, kPrescaler = 1u << 18;
  constexpr uint32_t kDivideAhb = 8, kDivideCore = 8u << 8;  // HPRE and D1CPRE: by 2
  struct Case {
    uint32_t d1cfgr, common;
    double mhz;  // of the converter
  };
  // The system clock and the peripheral clock are both the HSI of 64 MHz.
  const std::vector<Case> cases = {
      {0, 1 * kSynchronous, 32},
      {0, 2 * kSynchronous, 16},
      {0, 3 * kSynchronous, 8},
      {0, 1 * kSynchronous | 5 * kPrescaler, 32},  // PRESC is of the other clock
      {kDivideAhb, 1 * kSynchronous, 16},
      {kDivideAhb + 3, 1 * kSynchronous, 16},       // HCLK is a 16th, this clock still a half
      {kDivideAhb, 3 * kSynchronous, 4},
      {kDivideCore, 1 * kSynchronous, 32},          // it is the clock before the core's divider
      {0, 0, 32},
      {0, 1 * kPrescaler, 16},
      {0, 7 * kPrescaler, 2},
      {kDivideAhb, 1 * kPrescaler, 16},
  };
  for (const Case& c : cases) {
    CAPTURE(c.d1cfgr);
    CAPTURE(c.common);
    TestBoard board("nucleo_h743zi");
    board.write("rcc.D1CFGR", c.d1cfgr);
    board.write("rcc.D3CCIPR", 2u << 16);  // ADCSEL: per_ck
    for (const std::string adc : {"adc1", "adc3"}) {
      CAPTURE(adc);
      board.clock({adc});
      board.write(adc == "adc1" ? "adc_common.CCR" : "adc3_common.CCR", c.common);
      board.write(adc + ".CR", 1u << 28);
      board.run_us(10);
      board.set(adc + ".CR", 1);
      board.wait(adc + ".ISR", 1, 1);
      board.write(adc + ".PCSEL", 1);
      board.set(adc + ".CR", 1u << 2);
      // The shortest conversion of 16 bits: 1.5 + 8.5 clocks.
      const Time took = board.wait(adc + ".ISR", 4, 4, 100, 1), nominal = static_cast<Time>(10'000 / c.mhz);
      CHECK(took >= nominal);
      CHECK(took <= nominal + 40);  // time goes on by whole cycles of the core
    }
  }
}

// ── H7: QUADSPI ───────────────────────────────────────────────────────

namespace {

struct FlashBoard : TestBoard {
  FlashBoard() : TestBoard("nucleo_h743zi", [](BoardSpec& b) { part_of(b, "quadspi").params["flash"] = std::string("n25q128a"); }) {
    clock({"quadspi"});
    write("quadspi.DCR", 23u << 16);           // 16 MB
    write("quadspi.CR", 1 | 1u << 24 | 3u << 8);  // 64 MHz / 2, FTF at 4 bytes
  }
  void finish() {
    wait("quadspi.SR", 2, 2);
    write("quadspi.FCR", 2);
  }
  // An instruction alone, or with an address.
  void instruct(uint32_t opcode) {
    write("quadspi.CCR", opcode | 1u << 8);
    finish();
  }
  void instruct(uint32_t opcode, uint32_t address) {
    write("quadspi.CCR", opcode | 1u << 8 | 1u << 10 | 2u << 12);
    write("quadspi.AR", address);
    finish();
  }
  // Poll the status register until WIP is clear.
  Time until_written() {
    const Time start = now();
    write("quadspi.PSMKR", 1);
    write("quadspi.PSMAR", 0);
    write("quadspi.PIR", 0x10);
    write("quadspi.DLR", 0);
    set("quadspi.CR", 1u << 22);
    write("quadspi.CCR", 0x05 | 1u << 8 | 1u << 24 | 2u << 26);
    wait("quadspi.SR", 8, 8, 1'000'000, 1000);
    write("quadspi.FCR", 8);
    return now() - start;
  }
};

}  // namespace

TEST_CASE("stm32 quadspi: the flash chip is erased, programmed, read by four lines and mapped") {
  FlashBoard board;
  board.write("quadspi.DLR", 2);
  board.write("quadspi.CCR", 0x9F | 1u << 8 | 1u << 24 | 1u << 26);
  board.finish();
  CHECK((board.read("quadspi.DR", 1) | board.read("quadspi.DR", 1) << 8 | board.read("quadspi.DR", 1) << 16) == 0x18BA20);

  board.instruct(0x06);
  board.instruct(0x20, 0x1000);
  CHECK(board.until_written() == doctest::Approx(250'000'000).epsilon(0.01));
  board.instruct(0x06);
  board.write("quadspi.DLR", 7);
  board.write("quadspi.CCR", 0x32 | 1u << 8 | 1u << 10 | 2u << 12 | 3u << 24);  // four lines for the data
  board.write("quadspi.AR", 0x1010);
  board.write("quadspi.DR", 0x4433'2211);
  board.write("quadspi.DR", 0x8877'6655);
  board.finish();
  board.until_written();

  board.write("quadspi.DLR", 11);
  board.write("quadspi.CCR", 0x6B | 1u << 8 | 1u << 10 | 2u << 12 | 8u << 18 | 3u << 24 | 1u << 26);
  board.write("quadspi.AR", 0x1010);
  board.wait("quadspi.SR", 4, 4);
  CHECK(board.read("quadspi.DR") == 0x4433'2211);
  board.wait("quadspi.SR", 4, 4);
  CHECK(board.read("quadspi.DR") == 0x8877'6655);
  board.finish();
  CHECK(board.read("quadspi.DR") == 0xFFFF'FFFF);

  board.write("quadspi.CCR", 0x6B | 1u << 8 | 1u << 10 | 2u << 12 | 8u << 18 | 3u << 24 | 3u << 26);
  CHECK(board.read(0x9000'1010) == 0x4433'2211);
  CHECK(board.read(0x9000'1015, 1) == 0x66);
  CHECK(board.warnings() == 0);

  // DMA2 reads it there as well, and BDMA has no way out of D3.
  board.clock({"dma2", "bdma1"});
  CHECK(copy_word(board, "dma2", 0x9000'1010, kAxiSram) == 8);
  CHECK(board.read(kAxiSram) == 0x4433'2211);
  board.write("bdma1.CPAR1", 0x9000'1010);
  board.write("bdma1.CMAR1", kSram4);
  board.write("bdma1.CNDTR1", 1);
  board.write("bdma1.CCR1", 1u << 14 | 2u << 8 | 2u << 10 | 1);
  board.run_us(10);
  CHECK((board.read("bdma1.ISR") & 0xA) == 8);  // TEIF1
  CHECK(board.read(kSram4) == 0);
}

TEST_CASE("stm32 quadspi: a command with the wrong dummy cycles reads ones, and says why") {
  FlashBoard board;
  board.write("quadspi.DLR", 3);
  board.write("quadspi.CCR", 0x0B | 1u << 8 | 1u << 10 | 2u << 12 | 6u << 18 | 1u << 24 | 1u << 26);
  board.write("quadspi.AR", 0);
  board.finish();
  CHECK(board.read("quadspi.DR") == 0xFFFF'FFFF);
  CHECK(board.warnings("dummy cycles") == 1);
}

// ── H7: FDCAN ─────────────────────────────────────────────────────────

namespace {

constexpr uint32_t kCanRam = 0x4000'AC00;

// 500 kbit/s of the 8 MHz HSE, with a filter, a FIFO of 3 elements of 8 bytes and a transmit FIFO of 2.
struct CanBoard : TestBoard {
  explicit CanBoard(uint32_t modes = 0, uint32_t test = 0) : TestBoard("nucleo_h743zi") {
    set("rcc.CR", 1u << 16);
    wait("rcc.CR", 1u << 17, 1u << 17);
    clock({"fdcan1"});
    write("fdcan1.CCCR", 1);
    write("fdcan1.CCCR", 3);
    write("fdcan1.CCCR", 3 | modes);
    if (test != 0) write("fdcan1.TEST", test);
    write("fdcan1.NBTP", 3u << 25 | 12u << 8 | 1);  // 16 quanta of one clock
    write("fdcan1.DBTP", 4u << 8 | 1u << 4 | 1);    // 8
    write("fdcan1.GFC", 2u << 2 | 2u << 4);         // what no filter takes is rejected
    write("fdcan1.SIDFC", 0 | 1u << 16);
    write(kCanRam, 2u << 30 | 1u << 27 | 0x120u << 16 | 0x7F0);  // 0x120 to 0x12F go to FIFO 0
    write("fdcan1.RXF0C", 0x100 | 3u << 16);
    write("fdcan1.TXBC", 0x200 | 2u << 24);
    write("fdcan1.RXESC", 7);  // 64 bytes
    write("fdcan1.TXESC", 7);
    write("fdcan1.IE", 1 | 1u << 9);
    write("fdcan1.TXBTIE", 3);
    write("fdcan1.ILE", 1);
    clear("fdcan1.CCCR", 1);
    run_us(30);  // eleven recessive bits
  }
  void transmit(uint32_t id, uint32_t control, std::initializer_list<uint32_t> data) {
    const uint32_t put = read("fdcan1.TXFQS") >> 16 & 0x1F, element = kCanRam + 0x200 + put * 72;
    write(element, id << 18);
    write(element + 4, control);
    uint32_t at = element + 8;
    for (const uint32_t word : data) write(at, word), at += 4;
    write("fdcan1.TXBAR", 1u << put);
  }
};

}  // namespace

TEST_CASE("stm32 fdcan: a frame is sent, and takes its time on the bus") {
  CanBoard board;
  board.transmit(0x123, 4u << 16, {0x4433'2211});
  CHECK((board.read("fdcan1.TXFQS") & 7) == 1);
  board.wait("fdcan1.TXBRP", 1, 0, 1000);
  REQUIRE(board.sent("fdcan1").size() == 1);
  CHECK(board.sent("fdcan1")[0].frame == Frame{0, 0, 0x01, 0x23, 4, 0x11, 0x22, 0x33, 0x44});
  const Time took = board.now() - board.sent("fdcan1")[0].at;
  CHECK(took >= 79 * 2'000);  // 47 bits, 32 of data, and stuffed ones
  CHECK(took <= 95 * 2'000);
  CHECK(board.irq(19));
  board.write("fdcan1.IR", 1u << 9);
  CHECK_FALSE(board.irq(19));
  CHECK((board.read("fdcan1.TXFQS") & 7) == 2);
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 fdcan: received frames pass the filter into the FIFO, which can overflow") {
  CanBoard board;
  board.receive("fdcan1", {0, 0, 0x02, 0x00, 1, 0xAA});
  CHECK((board.read("fdcan1.RXF0S") & 0x7F) == 0);
  for (uint8_t i = 0; i < 3; ++i) board.receive("fdcan1", {0, 0, 0x01, static_cast<uint8_t>(0x20 + i), 2, i, 9});
  CHECK(board.irq(19));
  CHECK((board.read("fdcan1.RXF0S") & 0x100'007F) == 0x100'0003);  // full
  board.receive("fdcan1", {0, 0, 0x01, 0x25, 0});
  CHECK((board.read("fdcan1.RXF0S") & 1u << 25) != 0);
  CHECK(board.read(kCanRam + 0x100) == 0x120u << 18);
  CHECK(board.read(kCanRam + 0x100 + 72) == 0x121u << 18);
  CHECK((board.read(kCanRam + 0x104) & 0xFFFF'0000) == 2u << 16);  // filter 0, 2 bytes
  CHECK((board.read(kCanRam + 0x108) & 0xFFFF) == 0x0900);
  board.write("fdcan1.RXF0A", 1);  // the first two
  CHECK((board.read("fdcan1.RXF0S") & 0x7F) == 1);
  CHECK((board.read("fdcan1.RXF0S") >> 8 & 0x3F) == 2);
}

TEST_CASE("stm32 fdcan: 64 bytes at a higher rate, looped back inside the controller") {
  CanBoard board(1u << 5 | 1u << 7 | 1u << 8 | 1u << 9, 1u << 4);  // MON and LBCK
  board.transmit(0x12A, 15u << 16 | 1u << 20 | 1u << 21, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16});
  board.wait("fdcan1.RXF0S", 0x7F, 1, 1000);
  CHECK(board.sent("fdcan1").empty());
  CHECK((board.read(kCanRam + 0x104) >> 16 & 0x3F) == 0x3F);  // FDF, BRS, 64 bytes
  CHECK(board.read(kCanRam + 0x108 + 60) == 16);
}

TEST_CASE("stm32 fdcan: two controllers keep to their own parts of the message RAM") {
  TestBoard board("nucleo_h743zi");
  board.set("rcc.CR", 1u << 16);
  board.wait("rcc.CR", 1u << 17, 1u << 17);
  board.clock({"fdcan1", "fdcan2"});
  for (uint32_t at = 0; at < 0x1000; at += 4) board.write(kCanRam + at, 0xEEEE'EEEE);
  // Each has a filter, a FIFO of 2 elements of 8 bytes and a transmit buffer in 0x400 bytes.
  const auto set_up = [&](const std::string& can, uint32_t offset, uint32_t id) {
    board.write(can + ".CCCR", 1);
    board.write(can + ".CCCR", 3);
    board.write(can + ".NBTP", 3u << 25 | 12u << 8 | 1);
    board.write(can + ".GFC", 2u << 2 | 2u << 4);
    board.write(can + ".SIDFC", offset | 1u << 16);
    board.write(kCanRam + offset, 2u << 30 | 1u << 27 | id << 16 | 0x7FF);
    board.write(can + ".RXF0C", (offset + 0x100) | 2u << 16);
    board.write(can + ".TXBC", (offset + 0x200) | 1u << 24);
    board.write(can + ".IE", 1);
    board.write(can + ".ILE", 1);
    board.clear(can + ".CCCR", 1);
  };
  set_up("fdcan1", 0x000, 0x111);
  set_up("fdcan2", 0x800, 0x222);
  board.run_us(30);
  const auto ram = [&](uint32_t offset, uint32_t size) {
    std::vector<uint32_t> words;
    for (uint32_t at = 0; at < size; at += 4) words.push_back(board.read(kCanRam + offset + at));
    return words;
  };
  constexpr unsigned kLine1 = 19, kLine2 = 20;

  // Only the second one's filter takes it, though both get it.
  const std::vector<uint32_t> first = ram(0, 0x800);
  for (const char* const can : {"fdcan1", "fdcan2"}) board.receive(can, {0, 0, 0x02, 0x22, 2, 0xAB, 0xCD});
  CHECK(ram(0, 0x800) == first);
  CHECK_FALSE(board.irq(kLine1));
  CHECK(board.irq(kLine2));
  CHECK((board.read("fdcan1.RXF0S") & 0x7F) == 0);
  CHECK((board.read("fdcan2.RXF0S") & 0x7F) == 1);
  CHECK(board.read(kCanRam + 0x900) == 0x222u << 18);
  CHECK((board.read(kCanRam + 0x908) & 0xFFFF) == 0xCDAB);
  CHECK(board.read(kCanRam + 0x910) == 0xEEEE'EEEE);  // the FIFO's next element
  board.write("fdcan2.IR", 1);

  const std::vector<uint32_t> second = ram(0x800, 0x800);
  for (const char* const can : {"fdcan1", "fdcan2"}) board.receive(can, {0, 0, 0x01, 0x11, 1, 0x77});
  CHECK(ram(0x800, 0x800) == second);
  CHECK(board.irq(kLine1));
  CHECK_FALSE(board.irq(kLine2));
  CHECK(board.read(kCanRam + 0x100) == 0x111u << 18);

  // Both send at once, each from its own buffer.
  for (const uint32_t offset : {0x000u, 0x800u}) {
    board.write(kCanRam + offset + 0x200, (0x300 + (offset >> 11)) << 18);
    board.write(kCanRam + offset + 0x204, 1u << 16);
    board.write(kCanRam + offset + 0x208, 0x10 + (offset >> 11));
  }
  board.write("fdcan1.TXBAR", 1);
  board.write("fdcan2.TXBAR", 1);
  board.wait("fdcan1.TXBRP", 1, 0, 1000);
  board.wait("fdcan2.TXBRP", 1, 0, 1000);
  REQUIRE(board.sent("fdcan1").size() == 1);
  REQUIRE(board.sent("fdcan2").size() == 1);
  CHECK(board.sent("fdcan1")[0].frame == Frame{0, 0, 0x03, 0x00, 1, 0x10});
  CHECK(board.sent("fdcan2")[0].frame == Frame{0, 0, 0x03, 0x01, 1, 0x11});
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 fdcan: two FIFOs of which one ends with the message RAM go round without touching anything else") {
  TestBoard board("nucleo_h743zi");
  board.set("rcc.CR", 1u << 16);
  board.wait("rcc.CR", 1u << 17, 1u << 17);
  board.clock({"fdcan1", "fdcan2"});
  constexpr uint32_t kRamSize = 0x2800, kElement = 16, kElements = 3, kSentinel = 0xEEEE'EEEE;
  for (uint32_t at = 0; at < kRamSize; at += 4) board.write(kCanRam + at, kSentinel);
  struct Fifo {
    std::string can;
    uint32_t filter, start, id;
    unsigned line;
  };
  const std::array<Fifo, 2> fifos = {Fifo{"fdcan1", 0, 0x100, 0x111, 19}, Fifo{"fdcan2", 4, kRamSize - kElements * kElement, 0x222, 20}};
  for (const Fifo& f : fifos) {
    board.write(f.can + ".CCCR", 1);
    board.write(f.can + ".CCCR", 3);
    board.write(f.can + ".NBTP", 3u << 25 | 12u << 8 | 1);
    board.write(f.can + ".GFC", 2u << 2 | 2u << 4);
    board.write(f.can + ".SIDFC", f.filter | 1u << 16);
    board.write(kCanRam + f.filter, 2u << 30 | 1u << 27 | f.id << 16 | 0x7FF);
    board.write(f.can + ".RXF0C", f.start | kElements << 16);
    board.write(f.can + ".IE", 1);
    board.write(f.can + ".ILE", 1);
    board.clear(f.can + ".CCCR", 1);
  }
  board.run_us(30);
  for (uint32_t n = 0; n < 2 * kElements + 1; ++n) {
    CAPTURE(n);
    for (const Fifo& f : fifos) {
      CAPTURE(f.can);
      const Fifo& other = f.can == fifos[0].can ? fifos[1] : fifos[0];
      board.receive(f.can, {0, 0, static_cast<uint8_t>(f.id >> 8), static_cast<uint8_t>(f.id), 8, static_cast<uint8_t>(n), 1, 2, 3, 4, 5, 6, 7});
      CHECK(board.irq(f.line));
      CHECK_FALSE(board.irq(other.line));
      const uint32_t place = n % kElements, element = kCanRam + f.start + place * kElement;
      CHECK((board.read(f.can + ".RXF0S") & 0x3F7F) == (1 | place << 8));  // one, and where
      CHECK(board.read(element) == f.id << 18);
      CHECK(board.read(element + 8) == (0x0302'0100 | n));
      CHECK(board.read(element + 12) == 0x0706'0504);
      board.write(f.can + ".IR", 1);
      board.write(f.can + ".RXF0A", place);
    }
  }
  for (uint32_t at = 8; at < kRamSize; at += 4) {
    if (std::ranges::none_of(fifos, [&](const Fifo& f) { return at >= f.start && at < f.start + kElements * kElement; })) {
      CHECK(board.read(kCanRam + at) == kSentinel);
    }
  }
  CHECK(board.warnings() == 0);
}

// ── H7: SDMMC ─────────────────────────────────────────────────────────

namespace {

constexpr uint32_t kShort = 1u << 8, kShortWithoutCrc = 2u << 8, kLong = 3u << 8, kWithData = 1u << 6, kStops = 1u << 7;

struct CardBoard : TestBoard {
  explicit CardBoard(const std::string& part = "sdmmc1")
      : TestBoard("nucleo_h743zi", [&](BoardSpec& b) { part_of(b, part).params["card_mb"] = int64_t{64}; }), host(part + ".") {
    run_at_480_mhz(*this);
    clock({part});
    write(host + "POWER", 3);
    write(host + "CLKCR", 150);  // 400 kHz of PLL1Q's 120 MHz
    CHECK(command(0, 0, 0) == 0x80);
    CHECK(command(8, 0x1AA, kShort) == 0x40);
    do {
      CHECK(command(55, 0, kShort) == 0x40);
      CHECK(command(41, 0x4010'0000, kShortWithoutCrc) == 0x40);
    } while (read(host + "RESP1") >> 31 == 0);
    CHECK(command(2, 0, kLong) == 0x40);
    CHECK(command(3, 0, kShort) == 0x40);
    card = read(host + "RESP1") & 0xFFFF'0000;
    CHECK(command(7, card, kShort) == 0x40);
    CHECK(command(55, card, kShort) == 0x40);
    CHECK(command(6, 2, kShort) == 0x40);
    write(host + "CLKCR", 3 | 1u << 14);  // 20 MHz, 4 lines
    write(host + "DTIMER", 0x00FF'FFFF);
  }
  uint32_t command(uint32_t index, uint32_t argument, uint32_t options) {
    write(host + "ICR", 0x1FE0'0FFF);
    write(host + "ARG", argument);
    write(host + "CMD", index | options | 1u << 12);
    while ((read(host + "STA") & 0xC5) == 0) run_us(1);
    return read(host + "STA") & 0xC5;
  }
  // Two blocks by the controller's own DMA.
  void transfer(uint32_t index, uint32_t buffer, uint32_t direction) {
    write(host + "DCTRL", 0);
    write(host + "DLEN", 1024);
    write(host + "DCTRL", 9u << 4 | direction);
    write(host + "IDMABASE0", buffer);
    write(host + "IDMACTRL", 1);
    CHECK(command(index, 100, kShort | kWithData) == 0x40);
    wait(host + "STA", 1u << 8, 1u << 8, 10'000, 1000);
    CHECK(command(12, 0, kShort | kStops) == 0x40);
    write(host + "IDMACTRL", 0);
    do {
      CHECK(command(13, card, kShort) == 0x40);
    } while ((read(host + "RESP1") >> 9 & 0xF) != 4);
  }
  std::string host;
  uint32_t card = 0;
};

}  // namespace

TEST_CASE("stm32 sdmmc v2: blocks are written and read back by its own DMA") {
  CardBoard board;
  const Frame data = counting(1024);
  store(board, kAxiSram, data);
  board.transfer(25, kAxiSram, 0);
  board.transfer(18, kAxiSram + 0x800, 2);
  CHECK(load(board, kAxiSram + 0x800, 1024) == data);
  CHECK(board.read(kAxiSram + 0xC00) == 0);
  CHECK(board.warnings() == 0);
}

// A loop that polls BUSYD0 is skipped until then, and nothing else comes at that time.
TEST_CASE("stm32 sdmmc v2: the status says until when the card is busy") {
  CardBoard board;
  board.write("sdmmc1.DLEN", 512);
  board.write("sdmmc1.DCTRL", 9u << 4);
  board.write("sdmmc1.IDMABASE0", kAxiSram);
  board.write("sdmmc1.IDMACTRL", 1);
  CHECK(board.command(24, 100, kShort | kWithData) == 0x40);
  board.wait("sdmmc1.STA", 1u << 8, 1u << 8, 10'000, 1000);
  constexpr uint32_t kBusy = 1u << 20;
  const uint32_t status = board.address("sdmmc1.STA");
  const auto said = board.system().bus().steady(status, 4);
  REQUIRE(said);
  CHECK((said->value & kBusy) != 0);
  REQUIRE(said->until < board.now() + 1'000'000);
  board.run_ns(said->until - board.now() - 100);
  CHECK(board.read(status) == said->value);
  board.run_ns(200);
  CHECK((board.read(status) & kBusy) == 0);
}

TEST_CASE("stm32 sdmmc v2: the card takes a block length of up to 512 bytes") {
  CardBoard board;
  const uint32_t block_length_error = 1u << 29;
  CHECK(board.command(16, 64, kShort) == 0x40);
  CHECK((board.read("sdmmc1.RESP1") & block_length_error) == 0);
  CHECK(board.command(16, 1024, kShort) == 0x40);
  CHECK((board.read("sdmmc1.RESP1") & block_length_error) != 0);
}

TEST_CASE("stm32 sdmmc v2: DTEN clears itself, so one transfer follows another") {
  CardBoard board;
  for (int i = 0; i < 2; ++i) {
    board.write("sdmmc1.DLEN", 8);
    CHECK(board.command(55, board.card, kShort) == 0x40);
    board.write("sdmmc1.DCTRL", 3u << 4 | 2 | 1);
    CHECK(board.command(51, 0, kShort) == 0x40);  // the card's configuration register
    board.wait("sdmmc1.STA", 1u << 8, 1u << 8, 10'000, 1000);
    CHECK((board.read("sdmmc1.DCTRL") & 1) == 0);
    CHECK((board.read("sdmmc1.FIFO") >> 8 & 0xF) == 5);  // 1 and 4 data lines
    board.read("sdmmc1.FIFO");
  }
}

TEST_CASE("stm32 sdmmc v2: SDMMC1's DMA has no way out of its domain") {
  CardBoard board;
  board.write("sdmmc1.DLEN", 512);
  board.write("sdmmc1.DCTRL", 9u << 4 | 2);
  board.write("sdmmc1.IDMABASE0", kD2Sram);
  board.write("sdmmc1.IDMACTRL", 1);
  board.command(17, 0, kShort | kWithData);
  board.wait("sdmmc1.STA", 1u << 27, 1u << 27, 10'000, 1000);  // IDMATE
  CHECK(board.read(kD2Sram) == 0);
}

TEST_CASE("stm32 sdmmc v2: SDMMC2's DMA reaches SRAM4, but not the peripherals of its own domain") {
  constexpr uint32_t kDmaError = 1u << 27, kDataEnd = 1u << 8, kCanRam = 0x4000'AC00;
  for (const auto& [buffer, flag] : {std::pair{kSram4, kDataEnd}, std::pair{kCanRam, kDmaError}}) {
    CardBoard board("sdmmc2");
    board.write("sdmmc2.DLEN", 512);
    board.write("sdmmc2.DCTRL", 9u << 4 | 2);
    board.write("sdmmc2.IDMABASE0", buffer);
    board.write("sdmmc2.IDMACTRL", 1);
    board.command(17, 0, kShort | kWithData);
    board.wait("sdmmc2.STA", flag, flag, 10'000, 1000);
    CHECK((board.read("sdmmc2.STA") & (kDataEnd | kDmaError)) == flag);
  }
}

// ── H7: Window watchdog ───────────────────────────────────────────────

TEST_CASE("stm32h7 wwdg: its clock is divided by up to 128") {
  TestBoard board("nucleo_h743zi");
  board.clock({"wwdg"});
  const unsigned resets = board.core().resets;
  // 64 MHz / 4096 / 128: 8.192 ms a step
  board.write("wwdg.CFR", 0x7F | 7u << 11 | 1u << 9);
  board.write("wwdg.CR", 0x80 | 0x42);
  board.run_ms(16);
  CHECK_FALSE(board.irq(0));
  board.run_ms(1);
  CHECK(board.irq(0));
  CHECK(board.core().resets == resets);
  board.run_ms(8);
  CHECK(board.core().resets == resets + 1);
}

// ── H7: Ethernet ──────────────────────────────────────────────────────

namespace {

constexpr uint32_t kTx = kD2Sram, kRx = kD2Sram + 0x100, kTxData = kD2Sram + 0x1000, kRxData = kD2Sram + 0x2000;
const Frame kUs{2, 0, 0, 0, 0, 1}, kBroadcast(6, 0xFF), kOther{2, 0, 0, 0, 0, 9};

// Rings of 4 descriptors to send and 4 to receive, of which 3 are the DMA's.
struct EthBoard : TestBoard {
  EthBoard() : TestBoard("nucleo_h743zi", [](BoardSpec& b) { part_of(b, "eth").params["link_up_ms"] = int64_t{1}; }) {
    run_at_480_mhz(*this);
    set("rcc.AHB1ENR", 7u << 15);
    set("eth.DMAMR", 1);
    wait("eth.DMAMR", 1, 0);
    run_ms(2);
    write("eth.MACA0HR", 0x0100);
    write("eth.MACA0LR", 0x0000'0002);
    for (uint32_t i = 0; i < 4; ++i) give(i);
    write("eth.DMACTxDLAR", kTx);
    write("eth.DMACTxRLR", 3);
    write("eth.DMACRxDLAR", kRx);
    write("eth.DMACRxRLR", 3);
    write("eth.DMACIER", 1u << 15 | 1u << 14 | 1u << 7 | 1u << 6 | 1);
    write("eth.MACCR", 1u << 27 | 1u << 14 | 1u << 13 | 3);  // checksums, 100 Mbit/s, full duplex
    write("eth.DMACTxCR", 1);
    write("eth.DMACRxCR", 1536u << 1 | 1);
    write("eth.DMACRxDTPR", kRx + 3 * 16);
  }
  void give(uint32_t descriptor) {
    write(kRx + 16 * descriptor, kRxData + 0x800 * descriptor);
    write(kRx + 16 * descriptor + 8, 0);
    write(kRx + 16 * descriptor + 12, 1u << 31 | 1u << 30 | 1u << 24);
  }
};

// A UDP packet without checksums.
Frame udp(const Frame& to) {
  Frame frame = to;
  for (const int byte : {2, 0, 0, 0, 0, 1, 8, 0,
                             0x45, 0, 0, 32, 0, 1, 0, 0, 64, 17, 0, 0, 10, 0, 0, 1, 10, 0, 0, 2,
                             0x12, 0x34, 0x56, 0x78, 0, 12, 0, 0, 1, 2, 3, 4}) {
    frame.push_back(static_cast<uint8_t>(byte));
  }
  return frame;
}

}  // namespace

TEST_CASE("stm32 eth v2: a frame in two buffers goes out with its checksums") {
  EthBoard board;
  const Frame frame = udp(kBroadcast);
  store(board, kTxData, frame);
  board.write(kTx, kTxData);
  board.write(kTx + 4, kTxData + 14);
  board.write(kTx + 8, 1u << 31 | 14 | (static_cast<uint32_t>(frame.size()) - 14) << 16);
  board.write(kTx + 12, 1u << 31 | 3u << 28 | 3u << 16 | static_cast<uint32_t>(frame.size()));
  board.write("eth.DMACTxDTPR", kTx + 16);
  REQUIRE(board.sent("eth").size() == 1);
  const Frame sent = board.sent("eth")[0].frame;
  REQUIRE(sent.size() == frame.size());
  const auto ip = stm32::find_ip(sent);
  REQUIRE(ip.has_value());
  CHECK(stm32::header_checksum_good(sent, *ip));
  CHECK(stm32::payload_checksum_good(sent, *ip));
  CHECK((board.read(kTx + 12) >> 31) == 1);
  board.run_us(7);
  CHECK((board.read(kTx + 12) >> 31) == 0);
  CHECK(board.irq(61));
  board.write("eth.DMACSR", 0xFFFF);
  CHECK_FALSE(board.irq(61));
}

TEST_CASE("stm32 eth v2: its DMA reaches nothing in D3, nor the DTCM or D2's peripherals") {
  constexpr uint32_t kFatalBusError = 1u << 12;
  const auto send_from = [](uint32_t buffer) {
    EthBoard board;
    board.write(kTx, buffer);
    board.write(kTx + 8, 60);
    board.write(kTx + 12, 1u << 31 | 3u << 28 | 60);
    board.write("eth.DMACTxDTPR", kTx + 16);
    board.run_us(10);
    CHECK(board.sent("eth").size() == ((board.read("eth.DMACSR") & kFatalBusError) != 0 ? 0 : 1));
    return (board.read("eth.DMACSR") & kFatalBusError) == 0;
  };
  CHECK(send_from(kD2Sram + 0x1000));
  CHECK(send_from(kAxiSram));
  CHECK_FALSE(send_from(kSram4));
  CHECK_FALSE(send_from(0x3880'0000));              // the backup SRAM, by AN4891
  CHECK_FALSE(send_from(0x5802'0000));              // AHB4: GPIOA
  CHECK_FALSE(send_from(kDtcm));
  CHECK_FALSE(send_from(0x4000'AC00));  // FDCAN's message RAM
}

TEST_CASE("stm32 eth v2: the MAC puts its address in the frames it sends") {
  EthBoard board;
  board.write("eth.MACA1HR", 0x0700);
  board.write("eth.MACA1LR", 0x0000'0002);
  const Frame second{2, 0, 0, 0, 0, 7};
  uint32_t place = 0;
  const auto send = [&](const Frame& frame, uint32_t for_this) {
    store(board, kTxData, frame);
    const uint32_t descriptor = kTx + 16 * place++;
    const auto size = static_cast<uint32_t>(frame.size());
    board.write(descriptor, kTxData);
    board.write(descriptor + 4, 0);
    board.write(descriptor + 8, size);
    board.write(descriptor + 12, 1u << 31 | 3u << 28 | for_this << 23 | size);
    board.write("eth.DMACTxDTPR", descriptor + 16);
    board.run_us(10);
    return board.sent("eth").back().frame;
  };
  const auto with_source = [](Frame frame, const Frame& source) {
    std::ranges::copy(source, frame.begin() + 6);
    return frame;
  };
  const Frame whole = with_source(udp(kBroadcast), kOther);
  Frame without = whole;
  without.erase(without.begin() + 6, without.begin() + 12);

  CHECK(send(whole, 0) == whole);
  CHECK(send(without, 1) == with_source(whole, kUs));  // the descriptor asks for this frame
  CHECK(send(whole, 6) == with_source(whole, second));
}

TEST_CASE("stm32 eth v2: MACCR.SARC goes for every frame, whatever its descriptor says") {
  EthBoard board;
  const Frame frame = [] { Frame f = udp(kBroadcast); f[11] = 9; return f; }();
  Frame ours = frame;
  std::ranges::copy(kUs, ours.begin() + 6);
  board.set("eth.MACCR", 3u << 28);  // replace, as ST's HAL has it
  store(board, kTxData, frame);
  board.write(kTx, kTxData);
  board.write(kTx + 8, static_cast<uint32_t>(frame.size()));
  board.write(kTx + 12, 1u << 31 | 3u << 28 | 1u << 23 | static_cast<uint32_t>(frame.size()));
  board.write("eth.DMACTxDTPR", kTx + 16);
  REQUIRE(board.sent("eth").size() == 1);
  CHECK(board.sent("eth")[0].frame == ours);
}

TEST_CASE("stm32 eth v2: a tail that moves while a frame is on the wire, over the ring's end and a snapshot") {
  EthBoard board;
  const auto queue = [&](uint32_t descriptor, uint8_t mark) {
    const uint32_t data = kTxData + 0x100 * descriptor, at = kTx + 16 * descriptor;
    Frame frame = kBroadcast;
    frame.resize(60, mark);
    store(board, data, frame);
    board.write(at, data);
    board.write(at + 4, 0);
    board.write(at + 8, 60);
    board.write(at + 12, 1u << 31 | 3u << 28 | 60);
  };
  const auto owned = [&] {
    uint32_t bits = 0;
    for (uint32_t i = 0; i < 4; ++i) bits |= (board.read(kTx + 16 * i + 12) >> 31) << i;
    return bits;
  };
  const auto tail = [&](uint32_t descriptor) { board.write("eth.DMACTxDTPR", kTx + 16 * descriptor); };
  const auto marks = [&] {
    std::vector<int> all;
    for (const TestBoard::Sent& sent : board.sent("eth")) all.push_back(sent.frame.at(20));
    return all;
  };
  queue(0, 1), queue(1, 2), queue(2, 3);
  tail(3);
  board.run_us(100);
  CHECK(marks() == std::vector<int>{1, 2, 3});
  CHECK(owned() == 0);

  // The last of the ring goes on the wire; then two more, at its beginning, are given.
  board.sent("eth").clear();
  queue(3, 4);
  tail(0);
  board.run_us(1);
  CHECK(owned() == 0b1000);
  queue(0, 5), queue(1, 6);
  tail(2);
  CHECK(marks() == std::vector<int>{4});
  CHECK(owned() == 0b1011);
  const std::vector<uint8_t> middle = board.system().save();
  const auto finish = [&] {
    std::vector<uint32_t> steps;
    for (int i = 0; i < 40; ++i) board.run_us(1), steps.push_back(owned());
    return steps;
  };
  const std::vector<uint32_t> steps = finish();
  CHECK(marks() == std::vector<int>{4, 5, 6});
  CHECK(steps.back() == 0);
  CHECK(std::ranges::find(steps, 0b0011u) != steps.end());  // they are given back in order
  CHECK(std::ranges::find(steps, 0b0010u) != steps.end());
  const std::vector<uint8_t> end = board.system().save();

  board.system().restore(middle);
  board.sent("eth").clear();
  CHECK(finish() == steps);
  CHECK(marks() == std::vector<int>{5, 6});  // the first was on its way already
  CHECK(board.system().save() == end);
}

TEST_CASE("stm32 eth v2: a frame in two descriptors over the ring's end, with a tail that moves and a snapshot") {
  EthBoard board;
  const auto queue = [&](uint32_t place, uint32_t buffer, uint32_t size, uint32_t flags) {
    const uint32_t at = kTx + 16 * place;
    board.write(at, buffer);
    board.write(at + 4, 0);
    board.write(at + 8, size);
    board.write(at + 12, 1u << 31 | flags);
  };
  constexpr uint32_t kFirst = 1u << 29, kLast = 1u << 28, kChecksums = 3u << 16;
  const auto tail = [&](uint32_t place) { board.write("eth.DMACTxDTPR", kTx + 16 * place); };
  const auto owned = [&] {
    uint32_t bits = 0;
    for (uint32_t i = 0; i < 4; ++i) bits |= (board.read(kTx + 16 * i + 12) >> 31) << i;
    return bits;
  };
  const Frame split = udp(kBroadcast);
  const auto size = static_cast<uint32_t>(split.size());
  Frame plain = kBroadcast;
  plain.resize(60, 7);
  store(board, kTxData, plain);
  store(board, kTxData + 0x100, split);
  for (uint32_t i = 0; i < 3; ++i) queue(i, kTxData, 60, kFirst | kLast);
  tail(3);
  board.run_us(100);
  REQUIRE(owned() == 0);
  board.sent("eth").clear();

  // Its head is in the ring's last descriptor, the rest in the first; another frame comes after it.
  queue(3, kTxData + 0x100, 20, kFirst | kChecksums | size);
  queue(0, kTxData + 0x100 + 20, size - 20, kLast);
  tail(1);
  board.run_us(1);
  queue(1, kTxData, 60, kFirst | kLast);
  tail(2);
  REQUIRE(board.sent("eth").size() == 1);
  const Frame sent = board.sent("eth")[0].frame;
  const auto ip = stm32::find_ip(sent);
  REQUIRE(ip.has_value());
  CHECK(stm32::header_checksum_good(sent, *ip));
  CHECK(stm32::payload_checksum_good(sent, *ip));
  Frame expected = split;
  for (const size_t at : {24u, 25u, 40u, 41u}) expected.at(at) = sent.at(at);  // the checksums
  CHECK(sent == expected);
  CHECK(owned() == 0b0011);  // the first one is read already

  const std::vector<uint8_t> middle = board.system().save();
  const auto finish = [&] {
    std::vector<uint32_t> steps;
    for (int i = 0; i < 30; ++i) board.run_us(1), steps.push_back(owned());
    CHECK(board.sent("eth").back().frame == plain);
    return steps;
  };
  const std::vector<uint32_t> steps = finish();
  std::vector<uint32_t> changes = steps;
  changes.erase(std::unique(changes.begin(), changes.end()), changes.end());
  CHECK(changes == std::vector<uint32_t>{0b0011, 0b0010, 0});
  const std::vector<uint8_t> end = board.system().save();
  board.system().restore(middle);
  board.sent("eth").clear();
  CHECK(finish() == steps);
  CHECK(board.sent("eth").size() == 1);
  CHECK(board.system().save() == end);
}

TEST_CASE("stm32 eth v2: received frames are filtered, checked, and stored on the ring") {
  EthBoard board;
  board.receive("eth", udp(kOther));
  CHECK_FALSE(board.irq(61));
  Frame frame = udp(kUs);
  const auto ip = stm32::find_ip(frame);
  stm32::insert_header_checksum(frame, *ip);
  stm32::insert_payload_checksum(frame, *ip, true);
  board.receive("eth", frame);
  CHECK(board.irq(61));
  const uint32_t status = board.read(kRx + 12);
  CHECK((status >> 28) == 3);  // the CPU's, first and last
  CHECK((status & 0x7FFF) == 64);
  CHECK((board.read(kRx + 4) & 0xFF) == 0x11);  // UDP on IPv4, without an error
  CHECK(load(board, kRxData, frame.size()) == frame);

  for (int i = 0; i < 3; ++i) board.receive("eth", frame);  // the third finds no descriptor
  CHECK((board.read("eth.DMACSR") & 1u << 7) != 0);
  CHECK((board.read(kRx + 3 * 16 + 12) >> 31) == 1);
  board.give(0);
  board.write("eth.DMACRxDTPR", kRx);
  CHECK((board.read(kRx + 3 * 16 + 12) >> 31) == 0);
}

TEST_CASE("stm32 eth v2: without its clock a frame and an MDIO access stand still, and what arrives is lost") {
  for (const bool snapshots : {false, true}) {
    CAPTURE(snapshots);
    auto board = std::make_unique<EthBoard>();
    const auto hop = [&] {
      if (!snapshots) return;
      auto other = std::make_unique<EthBoard>();
      other->run_us(3);
      other->system().restore(board->system().save());
      other->core().lines = board->core().lines;
      board = std::move(other);
    };
    const auto pause = [&] {
      hop();
      board->stop_clock("eth");
      hop();
      board->run_ms(5);
      hop();
    };
    Frame frame = udp(kBroadcast);
    stm32::insert_header_checksum(frame, *stm32::find_ip(frame));
    store(*board, kTxData, frame);
    board->write(kTx, kTxData);
    board->write(kTx + 8, 1u << 31 | static_cast<uint32_t>(frame.size()));
    board->write(kTx + 12, 1u << 31 | 3u << 28 | static_cast<uint32_t>(frame.size()));
    board->write("eth.MACSSIR", 5u << 16);
    board->write("eth.MACTSCR", 1u | 1u << 9);  // the time counts by 5 ns each cycle of 240 MHz
    board->write("eth.DMACTxDTPR", kTx + 16);   // 6.72 us on the wire
    board->write("eth.MACMDIOAR", 2u << 16 | 4u << 8 | 3u << 2 | 1);  // 64 bits of 2.35 MHz: 27.2 us
    board->run_us(4);
    const uint32_t time = board->read("eth.MACSTNR");
    CHECK(time > 0);
    pause();
    CHECK((board->read(kTx + 12) >> 31) == 1);
    CHECK_FALSE(board->irq(61));
    board->receive("eth", frame);
    CHECK((board->read(kRx + 12) >> 31) == 1);
    board->clock({"eth"});
    CHECK(board->read("eth.MACSTNR") == doctest::Approx(time).epsilon(0.01));
    board->run_ns(2'600);
    CHECK((board->read(kTx + 12) >> 31) == 1);
    board->run_ns(200);
    CHECK((board->read(kTx + 12) >> 31) == 0);
    CHECK(board->irq(61));
    CHECK((board->read("eth.MACMDIOAR") & 1) == 1);
    board->run_us(20);
    CHECK((board->read("eth.MACMDIOAR") & 1) == 1);
    board->run_us(2);
    CHECK((board->read("eth.MACMDIOAR") & 1) == 0);
    CHECK(board->read("eth.MACMDIODR") == 0x0007);
    // The lost frame has used no descriptor.
    board->run_ms(1);
    CHECK((board->read(kRx + 12) >> 31) == 1);
    board->receive("eth", frame);
    CHECK((board->read(kRx + 12) >> 31) == 0);
    CHECK(load(*board, kRxData, frame.size()) == frame);

    // RIWT: 128 * 256 cycles after a frame without IOC, 137 us.
    board->write("eth.DMACSR", 0xFFFF);
    board->write(kRx + 16 + 12, 1u << 31 | 1u << 24);
    board->write("eth.DMACRxIWTR", 128);
    board->receive("eth", frame);
    REQUIRE((board->read(kRx + 16 + 12) >> 31) == 0);
    board->run_us(100);
    CHECK_FALSE(board->irq(61));
    pause();
    CHECK_FALSE(board->irq(61));
    board->clock({"eth"});
    board->run_us(30);
    CHECK_FALSE(board->irq(61));
    board->run_us(10);
    CHECK(board->irq(61));
  }
}

TEST_CASE("stm32 eth v2: the PHY answers on MDIO") {
  EthBoard board;
  const auto mdio = [&](uint32_t reg) {
    board.write("eth.MACMDIOAR", reg << 16 | 4u << 8 | 3u << 2 | 1);
    board.wait("eth.MACMDIOAR", 1, 0);
    return board.read("eth.MACMDIODR");
  };
  CHECK(mdio(2) == 0x0007);
  CHECK(mdio(3) == 0xC131);
  CHECK((mdio(1) & 4) == 4);
  board.input("eth-phy", 0, 1);
  CHECK((mdio(1) & 4) == 0);
}

// ── All of it ─────────────────────────────────────────────────────────

TEST_CASE("stm32 f7 and h7: a snapshot in the middle of transfers goes on as the original") {
  SpiBoard board;
  board.start(5);
  board.write("spi1.TXDR", 0x4433'2211);
  board.write("spi1.TXDR", 0x55, 1);
  board.set("spi1.CR1", 1u << 9);
  board.run_us(1);
  const std::vector<uint8_t> middle = board.system().save();
  board.run_us(5);
  const std::vector<uint8_t> end = board.system().save();
  board.system().restore(middle);
  board.run_us(5);
  CHECK(board.system().save() == end);
}

TEST_CASE("stm32: a part's damaged state asks for no more memory than it has bytes, wherever it is damaged") {
  constexpr uint64_t kMany = uint64_t{1} << 56;
  for (const char* name : {"nucleo_f767zi", "nucleo_h743zi", "nucleo_g474re"}) {
    TestBoard board(name);
    for (const PeripheralSpec& spec : shipped_board(name).peripherals) {
      Peripheral* part = board.system().find(spec.name);
      if (part == nullptr) continue;
      StateIo saving;
      part->state(saving);
      const std::vector<uint8_t> whole = saving.take();
      // From the end: where a count isn't checked, the first one that is wrong is too large for any
      // memory, and the test stops before those that would fill it.
      for (size_t end = whole.size(); end >= sizeof kMany; --end) {
        const size_t at = end - sizeof kMany;
        std::vector<uint8_t> damaged = whole;
        std::memcpy(damaged.data() + at, &kMany, sizeof kMany);
        std::string error;
        try {
          StateIo restoring(damaged);
          part->state(restoring);
        } catch (const std::exception& e) {
          error = e.what();
        }
        const bool as_expected = error.empty() || error.find("too short") != std::string::npos || error == "snapshot: damaged";
        if (!as_expected) FAIL(std::format("{}'s {}, at byte {}: {}", name, spec.name, at, error));
      }
      StateIo restoring(whole);
      part->state(restoring);
    }
  }
}
