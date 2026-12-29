// STM32 parts that measure time: timers, watchdogs, RTC, ADC and DAC.
#include <doctest/doctest.h>

#include <compare>
#include <set>
#include <string>
#include <vector>

#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kOn = 1;


}  // namespace

// ── Timers (ch. 17-20) ────────────────────────────────────────────────

TEST_CASE("stm32 tim: a basic timer's update period is (PSC+1)(ARR+1) clocks") {
  TestBoard board;
  board.clock({"tim6"});
  board.write("tim6.PSC", 15);
  board.write("tim6.ARR", 99);
  board.write("tim6.EGR", 1);  // loads the prescaler
  CHECK((board.read("tim6.SR") & 1) == 1);
  board.write("tim6.SR", 0);
  board.write("tim6.DIER", 1);
  board.write("tim6.CR1", kOn);
  board.run_us(99);
  CHECK_FALSE(board.irq(54));
  board.run_us(1);
  board.run_ns(100);
  CHECK(board.irq(54));
  board.write("tim6.SR", 0);
  CHECK_FALSE(board.irq(54));
  board.run_us(1000);
  CHECK(board.irq_edges(54) == 2);
}

TEST_CASE("stm32 tim: a preloaded ARR takes effect at the update") {
  TestBoard board;
  board.clock({"tim3"});
  board.write("tim3.PSC", 15);
  board.write("tim3.ARR", 9);
  board.write("tim3.EGR", 1);
  board.write("tim3.CR1", kOn | 1u << 7);  // ARPE
  board.run_us(5);
  board.write("tim3.ARR", 19);
  board.run_us(6);
  CHECK(board.read("tim3.CNT") == 1);  // it wrapped at 10
  board.run_us(10);
  CHECK(board.read("tim3.CNT") == 11);
}

TEST_CASE("stm32 tim: PWM on a timer's device, in nanoseconds") {
  TestBoard board;
  board.clock({"tim4"});
  board.write("tim4.PSC", 15);
  board.write("tim4.ARR", 99);
  board.write("tim4.CCR1", 25);
  board.write("tim4.CCMR1", 6u << 4 | 1u << 3);  // PWM mode 1, preload
  board.write("tim4.CCER", 1);
  board.write("tim4.EGR", 1);
  board.write("tim4.CR1", kOn);
  CHECK(board.output("tim4", 0) == 100'000);
  CHECK(board.output("tim4", 1) == 25'000);
  CHECK(board.output("tim4", 2) == 0);
  board.write("tim4.CCR1", 50);
  board.run_us(200);
  CHECK(board.output("tim4", 1) == 50'000);
  board.write("tim4.CCER", 3);
  CHECK(board.output("tim4", 2) == 1);  // active low
  board.write("tim4.CCER", 0);
  CHECK(board.output("tim4", 0) == 0);
}

TEST_CASE("stm32 tim: an output that a match turns on or off changes at the match") {
  TestBoard board;
  board.clock({"tim3"});
  board.write("tim3.PSC", 16'000 - 1);  // 1 kHz
  board.write("tim3.ARR", 0xFFFF);
  board.write("tim3.CCR1", 100);
  board.write("tim3.EGR", 1);
  board.write("tim3.CCMR1", 1u << 4);  // set on match
  board.write("tim3.CCER", 1);
  board.write("tim3.CR1", 1);
  board.run_ms(99);
  CHECK(board.output("tim3", 1) == 0);
  board.run_ms(2);
  CHECK(board.output("tim3", 1) == board.output("tim3", 0));
  board.write("tim3.CCMR1", 2u << 4);  // clear on match
  board.write("tim3.CCR1", 200);
  board.write("tim3.EGR", 1);
  board.run_ms(199);
  CHECK(board.output("tim3", 1) != 0);
  board.run_ms(2);
  CHECK(board.output("tim3", 1) == 0);
}

TEST_CASE("stm32 tim: the outputs of an advanced timer need MOE") {
  TestBoard board;
  board.clock({"tim1"});
  board.write("tim1.ARR", 159);
  board.write("tim1.CCR1", 80);
  board.write("tim1.CCMR1", 6u << 4);
  board.write("tim1.CCER", 1);
  board.write("tim1.CR1", kOn);
  CHECK(board.output("tim1", 1) == 0);
  board.write("tim1.BDTR", 1u << 15);
  CHECK(board.output("tim1", 0) == 10'000);
  CHECK(board.output("tim1", 1) == 5'000);
  // A break takes the outputs away.
  board.write("tim1.BDTR", 1u << 15 | 1u << 12 | 1u << 13);  // BKE, active high
  board.write("tim1.DIER", 1u << 7);
  board.input("tim1", 21, 1);
  CHECK((board.read("tim1.BDTR") >> 15 & 1) == 0);
  CHECK(board.irq(24));
  CHECK(board.output("tim1", 1) == 0);
}

TEST_CASE("stm32 tim: input capture stamps edges, and counts what is missed") {
  TestBoard board;
  board.clock({"tim2"});
  board.write("tim2.PSC", 15);
  board.write("tim2.EGR", 1);
  board.write("tim2.SR", 0);
  board.write("tim2.CCMR1", 1);
  board.write("tim2.CCER", 1);
  board.write("tim2.DIER", 2);
  board.write("tim2.CR1", kOn);
  board.run_us(1234);
  board.input("tim2", 16, 1);
  CHECK(board.irq(28));
  CHECK(board.read("tim2.CCR1") == 1234);
  CHECK_FALSE(board.irq(28));  // reading CCR1 clears CC1IF
  board.input("tim2", 16, 0);  // a falling edge
  CHECK_FALSE(board.irq(28));
  board.input("tim2", 16, 1);
  board.input("tim2", 16, 0);
  board.input("tim2", 16, 1);
  CHECK((board.read("tim2.SR") >> 9 & 1) == 1);  // CC1OF
}

TEST_CASE("stm32 tim: PWM input: one edge captures the period and starts it again") {
  TestBoard board;
  board.clock({"tim4"});
  board.write("tim4.CCMR1", 2 | 1u << 8);   // both channels capture TI2
  board.write("tim4.CCER", 3 | 1u << 4);    // the falling edge, the rising edge
  board.write("tim4.SMCR", 6u << 4 | 4);    // TI2 resets the counter
  board.write("tim4.CR1", kOn);
  for (int period = 0; period < 3; ++period) {
    board.input("tim4", 17, 1);
    board.run_us(40);
    board.input("tim4", 17, 0);
    board.run_us(60);
  }
  CHECK(board.read("tim4.CCR1") == 40 * 16);
  CHECK(board.read("tim4.CCR2") == 100 * 16);
}

TEST_CASE("stm32 tim: TIM5 measures the LSI") {
  TestBoard board;
  board.clock({"tim5"});
  board.set("rcc.CSR", 1);  // LSION
  board.wait("rcc.CSR", 2, 2);
  board.write("tim5.OR", 1u << 6);             // TI4 is the LSI
  board.write("tim5.CCMR2", 1u << 8 | 3u << 10);  // capture every 8th edge
  board.write("tim5.CCER", 1u << 12);
  board.write("tim5.CR1", kOn);
  board.run_us(260);
  const uint32_t first = board.read("tim5.CCR4");
  board.run_us(250);
  CHECK(board.read("tim5.CCR4") - first == 16'000'000 / 32'000 * 8);
}

TEST_CASE("stm32 tim: preloaded outputs change together, at a commutation event") {
  TestBoard board;
  board.clock({"tim1"});
  board.write("tim1.ARR", 159);
  board.write("tim1.CCR1", 80);
  board.write("tim1.CCR2", 40);
  board.write("tim1.CCMR1", 6u << 4 | 6u << 12);
  board.write("tim1.CCER", 1);
  board.write("tim1.BDTR", 1u << 15);
  board.write("tim1.CR1", kOn);
  board.write("tim1.CR2", 1);  // CCPC
  CHECK(board.output("tim1", 1) == 5'000);
  board.write("tim1.CCER", 1u << 4);
  CHECK(board.output("tim1", 1) == 5'000);
  CHECK(board.output("tim1", 4) == 0);
  board.write("tim1.DIER", 1u << 5);
  board.write("tim1.EGR", 1u << 5);  // COMG
  CHECK(board.irq(26));
  CHECK(board.output("tim1", 1) == 0);
  CHECK(board.output("tim1", 4) == 2'500);
}

TEST_CASE("stm32 tim: hall sensors: TI1 is the XOR of three pins") {
  TestBoard board;
  board.clock({"tim3"});
  board.write("tim3.PSC", 15);
  board.write("tim3.EGR", 1);
  board.write("tim3.SR", 0);
  board.write("tim3.CR2", 1u << 7);           // TI1S
  board.write("tim3.SMCR", 4u << 4 | 4);      // reset at every edge of TI1
  board.write("tim3.CCMR1", 3);               // capture TRC
  board.write("tim3.CCER", 1);
  board.write("tim3.CR1", kOn);
  board.run_us(100);
  board.input("tim3", 16, 1);
  board.run_us(250);
  board.input("tim3", 18, 1);  // the XOR falls: TI1F_ED sees both edges
  CHECK(board.read("tim3.CCR1") == 250);
  board.run_us(70);
  board.input("tim3", 17, 1);
  CHECK(board.read("tim3.CCR1") == 70);
}

TEST_CASE("stm32 tim: one-pulse mode stops at the update") {
  TestBoard board;
  board.clock({"tim3"});
  board.write("tim3.ARR", 159);
  board.write("tim3.CR1", kOn | 1u << 3);
  board.run_us(9);
  CHECK((board.read("tim3.CR1") & 1) == 1);
  board.run_us(2);
  CHECK((board.read("tim3.CR1") & 1) == 0);
  CHECK(board.read("tim3.CNT") == 0);
}

TEST_CASE("stm32 tim: an encoder counts both ways, and wraps") {
  TestBoard board;
  board.clock({"tim4"});
  board.write("tim4.CCMR1", 0x0101);
  board.write("tim4.SMCR", 3);
  board.write("tim4.CR1", kOn);
  // TI1 leads TI2: up.
  for (int turn = 0; turn < 3; ++turn) {
    board.input("tim4", 16, 1);
    board.input("tim4", 17, 1);
    board.input("tim4", 16, 0);
    board.input("tim4", 17, 0);
  }
  CHECK(board.read("tim4.CNT") == 12);
  CHECK((board.read("tim4.CR1") >> 4 & 1) == 0);
  board.input("tim4", 17, 1);
  CHECK(board.read("tim4.CNT") == 11);
  CHECK((board.read("tim4.CR1") >> 4 & 1) == 1);  // DIR
  board.input("tim4", 22, 1000);
  CHECK(board.read("tim4.CNT") == 1011);
  board.input("tim4", 22, static_cast<uint32_t>(-20));
  CHECK(board.read("tim4.CNT") == 0x1'0000 + 11 - 20);
}

TEST_CASE("stm32 tim: centre-aligned and down-counting") {
  TestBoard board;
  board.clock({"tim3"});
  board.write("tim3.PSC", 15);
  board.write("tim3.ARR", 10);
  board.write("tim3.EGR", 1);
  board.write("tim3.SR", 0);
  board.write("tim3.CR1", kOn | 1u << 5);
  board.run_us(10);
  CHECK(board.read("tim3.CNT") == 10);
  board.run_us(3);
  CHECK(board.read("tim3.CNT") == 7);
  CHECK((board.read("tim3.CR1") >> 4 & 1) == 1);
  board.run_us(9);
  CHECK(board.read("tim3.CNT") == 2);
  board.write("tim3.CR1", 0);
  board.write("tim3.CR1", 1u << 4);
  board.write("tim3.CNT", 5);
  board.write("tim3.SR", 0);
  board.write("tim3.CR1", kOn | 1u << 4);
  board.run_us(5);
  CHECK(board.read("tim3.CNT") == 0);
  CHECK((board.read("tim3.SR") & 1) == 0);
  board.run_us(1);
  CHECK(board.read("tim3.CNT") == 10);
  CHECK((board.read("tim3.SR") & 1) == 1);
}

TEST_CASE("stm32 tim: a master's update clocks a slave") {
  TestBoard board;
  board.clock({"tim2", "tim3"});
  board.write("tim2.ARR", 159);  // 10 us
  board.write("tim2.CR2", 2u << 4);  // TRGO = update
  board.write("tim3.SMCR", 1u << 4 | 7);  // ITR1 = TIM2, external clock mode 1
  board.write("tim3.CR1", kOn);
  board.write("tim2.CR1", kOn);
  board.run_us(1005);
  CHECK(board.read("tim3.CNT") == 100);
}

TEST_CASE("stm32 tim: with CNT above ARR it counts to its maximum first, however long nobody looks") {
  const auto count_after = [](bool looks) {
    TestBoard board;
    board.clock({"tim3"});
    board.write("tim3.PSC", 15);
    board.write("tim3.ARR", 99);
    board.write("tim3.EGR", 1);
    board.write("tim3.CNT", 65'000);
    board.write("tim3.CR1", kOn);
    for (int i = 0; i < 10; ++i) {
      board.run_us(1'000);
      if (looks) board.read("tim3.CNT");
    }
    return board.read("tim3.CNT");
  };
  // 536 us to the maximum, then periods of 100.
  CHECK(count_after(true) == (10'000 - 536) % 100);
  CHECK(count_after(false) == (10'000 - 536) % 100);
}

TEST_CASE("stm32 tim: two timers may start each other, but not reset each other for ever") {
  TestBoard board;
  board.clock({"tim2", "tim3"});
  const auto join = [&board](uint32_t output, uint32_t mode) {
    for (const char* timer : {"tim2", "tim3"}) board.write(timer + std::string(".CR2"), output << 4);
    board.write("tim2.SMCR", 2u << 4 | mode);  // ITR2: TIM3
    board.write("tim3.SMCR", 1u << 4 | mode);  // ITR1: TIM2
  };
  SUBCASE("start") {
    join(1, 6);  // TRGO: CEN; trigger mode
    board.write("tim2.CR1", kOn);
    CHECK((board.read("tim3.CR1") & kOn) != 0);
    CHECK_FALSE(board.unsupported(""));
  }
  SUBCASE("reset") {
    join(0, 4);  // TRGO: a reset; reset mode
    board.write("tim2.EGR", 1);
    CHECK(board.unsupported("in a ring"));
  }
}

TEST_CASE("stm32 tim: a slave may start to listen after its master runs") {
  TestBoard board;
  board.clock({"tim2", "tim3"});
  board.write("tim2.ARR", 1'599);       // 100 us
  board.write("tim2.CR2", 2u << 4);     // TRGO at updates
  board.write("tim2.CR1", kOn);
  board.write("tim3.CR1", kOn);
  board.write("tim3.SMCR", 1u << 4);    // ITR1: TIM2; no slave mode yet
  SUBCASE("by interrupt") {
    board.write("tim3.DIER", 1u << 6);  // TIE
    board.run_us(150);
    CHECK(board.irq(29));
  }
  SUBCASE("by capture") {
    board.write("tim3.CCMR1", 3);       // CC1S: TRC
    board.write("tim3.CCER", 1);
    board.run_us(150);
    CHECK((board.read("tim3.SR") & 2) != 0);
    CHECK(board.read("tim3.CCR1") == 1'600);
  }
}

TEST_CASE("stm32 tim: whoever starts to listen to a timer hears only what comes") {
  TestBoard board;
  board.clock({"tim2", "tim3", "adc1", "dac1"});
  board.write("tim2.ARR", 1'599);    // 100 us
  board.write("tim2.CR2", 2u << 4);  // TRGO at updates
  board.write("tim2.CR1", kOn);
  SUBCASE("a slave") {
    board.write("tim3.CR1", kOn);
    board.run_us(1'050);
    board.write("tim3.CNT", 0);
    board.write("tim3.SMCR", 1u << 4 | 7);  // counts TIM2's updates
    CHECK(board.read("tim3.CNT") == 0);
    board.run_us(100);
    CHECK(board.read("tim3.CNT") == 1);
  }
  SUBCASE("the ADC") {
    board.write("adc1.CR2", kOn);
    board.run_us(1'050);
    board.write("adc1.CR2", kOn | 1u << 28 | 6u << 24);
    CHECK((board.read("adc1.SR") & 1u << 4) == 0);  // STRT
    board.run_us(100);
    CHECK((board.read("adc1.SR") & 1u << 4) != 0);
  }
  SUBCASE("the DAC") {
    board.write("dac1.DHR12R1", 0x800);
    board.run_us(1'050);
    board.write("dac1.CR", kOn | 1u << 2 | 4u << 3);
    CHECK(board.read("dac1.DOR1") == 0);
    board.run_us(100);
    CHECK(board.read("dac1.DOR1") == 0x800);
  }
}

TEST_CASE("stm32 tim: the repetition counter thins out updates") {
  TestBoard board;
  board.clock({"tim1"});
  board.write("tim1.ARR", 15);
  board.write("tim1.RCR", 9);
  board.write("tim1.EGR", 1);
  board.write("tim1.SR", 0);
  board.write("tim1.DIER", 1);
  board.write("tim1.CR1", kOn);
  board.run_ns(9'900);
  CHECK(board.irq_edges(25) == 0);
  board.run_ns(200);
  CHECK(board.irq_edges(25) == 1);
}

TEST_CASE("stm32 tim: centre-aligned with ARR below the counter turns round at the counter's maximum") {
  TestBoard board;
  std::string timer;
  uint32_t top = 0;
  SUBCASE("16 bits") { timer = "tim3", top = 0xFFFF; }
  SUBCASE("32 bits") { timer = "tim2", top = 0xFFFF'FFFF; }
  board.clock({timer});
  board.write(timer + ".ARR", 100);
  board.write(timer + ".CNT", top - 15);
  board.write(timer + ".DIER", 1);
  board.write(timer + ".CR1", kOn | 3u << 5);
  board.run_us(2);  // 32 counts
  CHECK((board.read(timer + ".SR") & 1) == 1);
  CHECK((board.read(timer + ".CR1") & 1u << 4) != 0);  // down
  const uint32_t count = board.read(timer + ".CNT");
  CHECK(count <= top);
  CHECK(count > top - 32);
  // At its very top, and then edge-aligned.
  for (Time ns = 10; ns <= 200; ns += 20) {
    board.write(timer + ".CR1", 0);
    board.write(timer + ".CNT", top);
    board.write(timer + ".CR1", 3u << 5);
    board.write(timer + ".CR1", kOn | 3u << 5);
    board.run_ns(ns);
    board.write(timer + ".CR1", 0);
    board.write(timer + ".CR1", kOn);
    board.run_us(2);
    CHECK(board.read(timer + ".CNT") <= 100);
  }
}

TEST_CASE("stm32 tim: the three centre-aligned modes, with every kind of compare value on every channel") {
  // RM0410 figure 226 and SR.CCxIF, and the same in the other manuals; DIR has turned at both ends.
  constexpr uint32_t kTop = 8, kInside = 3;
  struct Match {
    uint32_t count;
    bool down;
    auto operator<=>(const Match&) const = default;
  };
  constexpr Match kAtTop{kTop, true}, kAtBottom{0, false}, kGoingUp{kInside, false}, kGoingDown{kInside, true};
  struct Case {
    uint32_t mode, compare;
    std::set<Match> matches;  // of each period
  };
  const std::vector<Case> cases = {
      {1, 0, {}},          {1, kInside, {kGoingDown}},           {1, kTop, {kAtTop}}, {1, kTop + 4, {kAtTop}},
      {2, 0, {kAtBottom}}, {2, kInside, {kGoingUp}},             {2, kTop, {}},       {2, kTop + 4, {kAtTop}},
      {3, 0, {kAtBottom}}, {3, kInside, {kGoingUp, kGoingDown}}, {3, kTop, {kAtTop}}, {3, kTop + 4, {kAtTop}},
  };
  struct Timers {
    const char* board;
    std::vector<std::string> names;
    unsigned channels;
  };
  const Timers timers[] = {{"stm32f4_disco", {"tim1", "tim3"}, 4}, {"nucleo_f746zg", {"tim1", "tim8"}, 6},
                           {"nucleo_f767zi", {"tim1", "tim2"}, 6}, {"nucleo_h743zi", {"tim1", "tim8"}, 6},
                           {"nucleo_g474re", {"tim1", "tim3"}, 6}, {"nucleo_l476rg", {"tim1", "tim8"}, 6},
                           {"nucleo_f103rb", {"tim1", "tim2"}, 4}};
  const auto flag = [](unsigned channel) { return channel < 4 ? 2u << channel : 1u << (12 + channel); };
  for (const auto& [name, names, channels] : timers) {
    for (const std::string& timer : names) {
      for (const auto& [mode, compare, matches] : cases) {
        CAPTURE(name);
        CAPTURE(timer);
        CAPTURE(mode);
        CAPTURE(compare);
        TestBoard board(name);
        board.clock({timer});
        const std::string tim = timer + ".";
        const unsigned count = board.has(tim + "CCR5") ? channels : 4;
        uint32_t flags = 0;
        for (unsigned channel = 0; channel < count; ++channel) {
          flags |= flag(channel);
          board.write(tim + "CCR" + std::to_string(channel + 1), compare);
        }
        board.write(tim + "PSC", 999);
        board.write(tim + "ARR", kTop);
        board.write(tim + "EGR", 1);
        board.write(tim + "CR1", mode << 5);
        board.write(tim + "CR1", mode << 5 | kOn);
        const Time tick = 1'000'000'000'000 / board.core_hz();
        board.run_ns(tick * 2 * kTop);
        board.write(tim + "SR", 0);
        std::set<Match> seen;
        const Time end = board.now() + tick * 2 * kTop;
        while (board.now() < end) {
          board.run_ns(tick / 4);
          const uint32_t set = board.read(tim + "SR") & flags;
          if (set == 0) continue;
          CHECK(set == flags);  // the channels do it alike
          seen.insert({board.read(tim + "CNT"), (board.read(tim + "CR1") & 1u << 4) != 0});
          board.write(tim + "SR", 0);
        }
        CHECK((seen == matches));
        // However long nobody looks.
        board.run_ns(100 * tick * kTop);
        CHECK((board.read(tim + "SR") & flags) == (matches.empty() ? 0 : flags));
      }
    }
  }
}

TEST_CASE("stm32 tim: a DMA burst whose base is DMAR itself reads 0") {
  TestBoard board;
  board.clock({"tim3"});
  board.write("tim3.DCR", 0x4C / 4);
  CHECK(board.read("tim3.DMAR") == 0);
}

// ── Watchdogs (ch. 21, 22) ────────────────────────────────────────────

TEST_CASE("stm32 iwdg: resets the chip unless it is reloaded") {
  TestBoard board;
  board.write("iwdg.KR", 0x5555);
  board.write("iwdg.PR", 1);      // LSI / 8 = 4 kHz
  board.write("iwdg.RLR", 40);    // 10 ms
  board.write("iwdg.KR", 0xCCCC);
  for (int i = 0; i < 5; ++i) {
    board.run_ms(8);
    board.write("iwdg.KR", 0xAAAA);
  }
  CHECK((board.read("rcc.CSR") >> 29 & 1) == 0);
  board.run_ms(12);
  CHECK((board.read("rcc.CSR") >> 29 & 1) == 1);
  board.run_ms(50);  // it doesn't run after the reset
  CHECK((board.read("iwdg.RLR") & 0xFFF) == 0xFFF);
}

TEST_CASE("stm32 wwdg: early wake-up, then reset; too early a refresh resets too") {
  TestBoard board;
  board.clock({"wwdg"});
  // PCLK1 / 4096 / 8 at 16 MHz: 2.048 ms a step
  SUBCASE("too late") {
    board.write("wwdg.CFR", 0x7F | 3u << 7 | 1u << 9);
    board.write("wwdg.CR", 0x80 | 0x44);
    board.run_ms(8);
    CHECK_FALSE(board.irq(0));
    board.run_ms(1);
    CHECK(board.irq(0));
    board.run_ms(2);
    CHECK((board.read("rcc.CSR") >> 30 & 1) == 1);
  }
  SUBCASE("too early") {
    board.write("wwdg.CFR", 0x50 | 3u << 7);
    board.write("wwdg.CR", 0x80 | 0x7F);
    board.run_ms(5);
    board.write("wwdg.CR", 0x7F);
    board.run_us(1);
    CHECK((board.read("rcc.CSR") >> 30 & 1) == 1);
  }
}

// ── RTC (ch. 26) ──────────────────────────────────────────────────────

namespace {

void start_rtc(TestBoard& board) {
  board.clock({"pwr"});
  board.set("pwr.CR", 1u << 8);
  board.set("rcc.BDCR", 1);
  board.wait("rcc.BDCR", 2, 2);
  board.set("rcc.BDCR", 1u << 8 | 1u << 15);
  board.write("rtc.WPR", 0xCA);
  board.write("rtc.WPR", 0x53);
}

void set_time(TestBoard& board, uint32_t time, uint32_t date) {
  board.set("rtc.ISR", 1u << 7);
  board.wait("rtc.ISR", 1u << 6, 1u << 6, 1000);
  board.write("rtc.PRER", 0xFF);
  board.write("rtc.PRER", 0x7F << 16 | 0xFF);
  board.write("rtc.TR", time);
  board.write("rtc.DR", date);
  board.clear("rtc.ISR", 1u << 7);
}

}  // namespace

TEST_CASE("stm32 rtc: the calendar goes over midnight, a month and a leap year") {
  TestBoard board("nucleo_f446re");
  start_rtc(board);
  set_time(board, 0x235958, 0x24'0228 | 3u << 13);  // Wed 28 Feb 2024, 23:59:58
  board.run_ms(2100);
  board.run_us(200);
  board.read("rtc.SSR");
  CHECK(board.read("rtc.TR") == 0);
  CHECK(board.read("rtc.DR") == (0x24'0229 | 4u << 13));
  // A reset leaves it running.
  board.system().reset();
  board.run_ms(24 * 3600 * 1000);
  board.read("rtc.TR");
  CHECK(board.read("rtc.DR") == (0x24'0301 | 5u << 13));
}

TEST_CASE("stm32 rtc: the 0th day of no month has alarms, and ends at midnight") {
  TestBoard board("nucleo_f446re");
  start_rtc(board);
  set_time(board, 0x235958, 0);
  board.write("rtc.ALRMAR", 0x23'5959);  // the date too: 0
  board.set("rtc.CR", 1u << 8);
  CHECK((board.read("rtc.DR") & 0xFF'1FFF) == 0);
  board.run_ms(1100);
  CHECK((board.read("rtc.ISR") >> 8 & 1) == 1);
  board.run_ms(1000);
  board.read("rtc.TR");
  CHECK((board.read("rtc.DR") & 0xFF'1FFF) == 0x0101);
}

TEST_CASE("stm32 rtc: registers are write protected") {
  TestBoard board("nucleo_f446re");
  start_rtc(board);
  board.write("rtc.WPR", 0xFF);
  board.write("rtc.ALRMAR", 1);
  CHECK(board.read("rtc.ALRMAR") == 0);
}

TEST_CASE("stm32 rtc: the F4's CR ends at bit 23") {
  TestBoard board("nucleo_f446re");
  start_rtc(board);
  board.write("rtc.CR", 0xFF00'0040);
  CHECK(board.read("rtc.CR") == 0x40);
}

TEST_CASE("stm32 rtc: alarm A and the wake-up timer interrupt through EXTI") {
  TestBoard board("nucleo_f446re");
  start_rtc(board);
  set_time(board, 0x120000, 0x24'0101 | 1u << 13);
  board.write("exti.IMR", 1u << 17 | 1u << 22);
  board.write("exti.RTSR", 1u << 17 | 1u << 22);

  board.write("rtc.ALRMAR", 1u << 31 | 1u << 23 | 1u << 15 | 0x05);  // seconds = 5
  board.set("rtc.CR", 1u << 8 | 1u << 12);
  board.run_ms(4900);
  CHECK_FALSE(board.irq(41));
  board.run_ms(200);
  CHECK(board.irq(41));
  CHECK((board.read("rtc.ISR") >> 8 & 1) == 1);

  board.write("rtc.WUTR", 1023);  // RTCCLK / 16: 0.5 s
  board.set("rtc.CR", 1u << 10 | 1u << 14);
  board.run_ms(490);
  CHECK_FALSE(board.irq(3));
  board.run_ms(20);
  CHECK(board.irq(3));
  board.clear("rtc.ISR", 1u << 10);
  board.write("exti.PR", 1u << 22);
  CHECK_FALSE(board.irq(3));
  board.run_ms(500);
  CHECK(board.irq(3));
}

TEST_CASE("stm32 rtc: backup registers survive a reset, but not BDRST") {
  TestBoard board("nucleo_f446re");
  start_rtc(board);
  board.write("rtc.BKP3R", 0x1234'5678);
  board.system().reset();
  CHECK(board.read("rtc.BKP3R") == 0x1234'5678);
  board.clock({"pwr"});
  board.set("pwr.CR", 1u << 8);
  board.set("rcc.BDCR", 1u << 16);
  board.clear("rcc.BDCR", 1u << 16);
  CHECK(board.peek("rtc.BKP3R") == 0);
}

TEST_CASE("stm32 rtc: tampering clears the backup registers and stamps the time") {
  TestBoard board("nucleo_f429zi");
  start_rtc(board);
  set_time(board, 0x120000, 0x24'0315 | 5u << 13);
  board.write("exti.IMR", 1u << 21);
  board.write("exti.RTSR", 1u << 21);
  board.write("rtc.BKP0R", 0x1234);
  board.write("rtc.TAFCR", 1u << 7 | 1u << 2 | 1);  // TAMPTS, TAMPIE, TAMP1E: a rising edge
  board.run_ms(3000);
  CHECK(board.read("rtc.BKP0R") == 0x1234);
  board.input("gpioc", 16 + 13, 1);
  CHECK(board.irq(2));
  CHECK((board.read("rtc.ISR") >> 13 & 3) == 1);
  CHECK(board.read("rtc.BKP0R") == 0);
  CHECK((board.read("rtc.ISR") >> 11 & 3) == 1);  // TSF
  CHECK(board.read("rtc.TSTR") >= 0x120002);
  CHECK(board.read("rtc.TSTR") <= 0x120003);
  CHECK(board.read("rtc.TSDR") == (0x0315 | 5u << 13));
  board.clear("rtc.ISR", 1u << 11 | 1u << 13);
  CHECK(board.read("rtc.TSTR") == 0);
}

TEST_CASE("stm32 rtc: a filtered tamper input needs samples at its level") {
  TestBoard board("nucleo_f429zi");
  start_rtc(board);
  // Four samples (TAMPFLT) at 32768 / 256 Hz (TAMPFREQ) of a high level.
  board.write("rtc.TAFCR", 2u << 11 | 7u << 8 | 1u << 1 | 1);
  board.input("gpioc", 16 + 13, 1);
  board.run_ms(20);
  board.input("gpioc", 16 + 13, 0);
  board.run_ms(20);
  CHECK((board.read("rtc.ISR") >> 13 & 1) == 0);
  board.input("gpioc", 16 + 13, 1);
  board.run_ms(33);
  CHECK((board.read("rtc.ISR") >> 13 & 1) == 1);
}

TEST_CASE("stm32 rtc: a time stamp by a pin's edge, and one that is missed") {
  TestBoard board("nucleo_f429zi");
  start_rtc(board);
  set_time(board, 0x010000, 0x24'0101 | 1u << 13);
  board.set("rtc.CR", 1u << 3 | 1u << 11);  // TSEDGE: falling, TSE
  board.input("gpioc", 16 + 13, 1);
  CHECK((board.read("rtc.ISR") >> 11 & 3) == 0);
  board.input("gpioc", 16 + 13, 0);
  CHECK((board.read("rtc.ISR") >> 11 & 3) == 1);
  CHECK(board.read("rtc.TSTR") == 0x010000);
  board.input("gpioc", 16 + 13, 1);
  board.input("gpioc", 16 + 13, 0);
  CHECK((board.read("rtc.ISR") >> 11 & 3) == 3);  // TSOVF
}

// ── ADC (ch. 13) and DAC (ch. 14) ─────────────────────────────────────

TEST_CASE("stm32 adc: a conversion takes the sampling time and 12 cycles") {
  TestBoard board;
  board.clock({"adc1"});
  board.input("adc1", 3, 1650);
  board.write("adc1.SQR3", 3);
  board.write("adc1.CR2", 1);
  board.set("adc1.CR2", 1u << 30);
  // ADCCLK = 8 MHz: 3 + 12 cycles
  CHECK(board.wait("adc1.SR", 2, 2, 100, 10) == doctest::Approx(1875).epsilon(0.05));
  CHECK(board.read("adc1.DR") == doctest::Approx(2048).epsilon(0.001));
  CHECK((board.read("adc1.SR") & 2) == 0);  // reading DR clears EOC
}

TEST_CASE("stm32 adc: resolution, alignment and the internal channels") {
  TestBoard board;
  board.clock({"adc1"});
  board.write("adc_common.CCR", 1u << 23);  // TSVREFE
  board.write("adc1.SQR3", 17);
  board.write("adc1.CR2", 1);
  board.set("adc1.CR2", 1u << 30);
  board.wait("adc1.SR", 2, 2);
  CHECK(board.read("adc1.DR") == doctest::Approx(4095 * 1210 / 3300).epsilon(0.002));
  board.input("adc1", 0, 3300);
  board.write("adc1.SQR3", 0);
  board.write("adc1.CR1", 2u << 24);  // 8 bits
  board.set("adc1.CR2", 1u << 30);
  board.wait("adc1.SR", 2, 2);
  CHECK(board.read("adc1.DR") == 255);
}

TEST_CASE("stm32 adc: a channel that does not exist reads 0, with a warning") {
  TestBoard board;
  board.clock({"adc1"});
  board.write("adc1.SQR3", 31);
  board.write("adc1.CR2", 1);
  board.set("adc1.CR2", 1u << 30);
  board.run_us(10);
  CHECK((board.read("adc1.SR") & 2) == 2);
  CHECK(board.read("adc1.DR") == 0);
  CHECK(board.warnings("converts channel 31") == 1);
}

TEST_CASE("stm32 adc: a scan through DMA, continuously") {
  TestBoard board;
  board.clock({"adc1", "dma2"});
  for (uint32_t c = 0; c < 3; ++c) board.input("adc1", c, 1000 * (c + 1));
  board.write("dma2.S0PAR", board.address("adc1.DR"));
  board.write("dma2.S0M0AR", 0x2000'0000);
  board.write("dma2.S0NDTR", 6);
  board.write("dma2.S0CR", 1u << 13 | 1u << 11 | 1u << 10 | 1);
  board.write("adc1.SQR1", 2u << 20);
  board.write("adc1.SQR3", 0 | 1u << 5 | 2u << 10);
  board.write("adc1.CR1", 1u << 8);
  board.write("adc1.CR2", 1 | 2 | 1u << 8);
  board.set("adc1.CR2", 1u << 30);
  board.run_us(50);
  CHECK((board.read("dma2.LISR") & 0x20) != 0);
  for (uint32_t i = 0; i < 6; ++i) {
    CHECK(board.read(0x2000'0000 + 2 * i, 2) == doctest::Approx(4095.0 * 1000 * (i % 3 + 1) / 3300).epsilon(0.002));
  }
}

TEST_CASE("stm32 adc: injected channels and the analog watchdog") {
  TestBoard board;
  board.clock({"adc1"});
  board.input("adc1", 5, 3000);
  board.write("adc1.JSQR", 5u << 15);
  board.write("adc1.HTR", 2000);
  board.write("adc1.CR1", 1u << 22 | 1u << 6 | 1u << 7);
  board.write("adc1.CR2", 1);
  board.set("adc1.CR2", 1u << 22);
  board.run_us(10);
  CHECK((board.read("adc1.SR") & 5) == 5);  // AWD and JEOC
  CHECK(board.irq(18));
  CHECK(board.read("adc1.JDR1") == doctest::Approx(4095.0 * 3000 / 3300).epsilon(0.002));
}

TEST_CASE("stm32 adc: a timer's trigger starts conversions") {
  TestBoard board;
  board.clock({"adc1", "tim3"});
  board.write("adc1.CR1", 1u << 5);
  board.write("adc1.CR2", 1 | 8u << 24 | 1u << 28);  // TIM3_TRGO, rising
  board.write("tim3.ARR", 1599);  // 100 us
  board.write("tim3.CR2", 2u << 4);
  board.write("tim3.CR1", kOn);
  for (int i = 0; i < 3; ++i) {
    board.run_us(100);
    board.run_us(5);
    CHECK(board.irq(18));
    board.read("adc1.DR");
    board.run_ns(100);
  }
}

TEST_CASE("stm32 dac: outputs in millivolts") {
  TestBoard board;
  board.clock({"dac1"});
  board.write("dac1.CR", 1);
  board.write("dac1.DHR12R1", 2048);
  board.run_us(1);
  CHECK(board.output("dac1", 0) == doctest::Approx(1650).epsilon(0.001));
  board.write("dac1.CR", 1 | 1u << 16);
  board.write("dac1.DHR8R2", 255);
  board.run_us(1);
  CHECK(board.output("dac1", 1) == doctest::Approx(3300).epsilon(0.01));
}
