// The comparators of the STM32WB55: voltages from outside on one side, CSR.VALUE, the
// device's outputs and EXTI's interrupt on the other.
#include <memory>
#include <string>

#include "stm32_board.hpp"

using namespace costar::target;

namespace {

constexpr unsigned kIrq = 22;
constexpr uint32_t kLine1 = 1u << 20, kLine2 = 1u << 21;
// The device's registers
constexpr uint32_t kA0 = 0, kA1 = 1, kA2 = 2, kA3 = 3, kA4 = 4, kA5 = 5, kA9 = 9, kB2 = 18, kB3 = 19, kB4 = 20, kB6 = 22, kB7 = 23, kC4 = 36,
                   kC5 = 37, kOut1 = 128, kOut2 = 129, kFollowsPin = ~0u;
// CSR
constexpr uint32_t kOn = 1, kWindow = 1u << 9, kInverted = 1u << 15, kBridge = 1u << 22, kScaler = 1u << 23, kValue = 1u << 30, kLock = 1u << 31;
constexpr uint32_t minus(uint32_t selection, uint32_t extended = 0) { return selection << 4 | extended << 25; }
constexpr uint32_t plus(uint32_t selection) { return selection << 7; }
constexpr uint32_t hysteresis(uint32_t level) { return level << 16; }
constexpr uint32_t kHalf = minus(1) | kScaler | kBridge;  // of VREFINT: 606 mV

struct CompBoard : TestBoard {
  CompBoard() : TestBoard("nucleo_wb55rg") {}
  void volts(uint32_t pin, uint32_t millivolts) { input("comp", pin, millivolts); }
  bool high(int n) { return (read("comp.COMP" + std::to_string(n) + "_CSR") & kValue) != 0; }
  // The least voltage at `pin` with which the output of COMP1 is high.
  uint32_t threshold(uint32_t pin) {
    for (uint32_t mv = 0; mv < 3300; ++mv) {
      volts(pin, mv);
      if (high(1)) return mv;
    }
    return ~0u;
  }
};

}  // namespace

TEST_CASE("stm32 comp: compares with parts of the internal reference") {
  CompBoard board;
  CHECK(board.read("comp.COMP1_CSR") == 0);
  board.volts(kC5, 3000);
  CHECK_FALSE(board.high(1));  // it is off

  const uint32_t expected[] = {303, 606, 909, 1212};
  for (uint32_t tap = 0; tap < 4; ++tap) {
    board.write("comp.COMP1_CSR", kOn | minus(tap) | kScaler | kBridge);
    CHECK(board.threshold(kC5) == expected[tap] + 1);
    // Without the bridge each tap has all of it.
    board.write("comp.COMP1_CSR", kOn | minus(tap) | kScaler);
    CHECK(board.threshold(kC5) == 1213);
  }
  // The other comparator's bits switch the scaler and the bridge on as well.
  board.write("comp.COMP2_CSR", kScaler | kBridge);
  board.write("comp.COMP1_CSR", kOn | minus(0));
  CHECK(board.threshold(kC5) == 304);
  CHECK(board.warnings("SCALEN") == 0);
  board.write("comp.COMP2_CSR", 0);
  CHECK(board.warnings("SCALEN") == 1);
}

TEST_CASE("stm32 comp: every input pin of both") {
  struct Side {
    std::string csr;
    std::vector<uint32_t> plus, minus;
  };
  const Side sides[] = {{"comp.COMP1_CSR", {kC5, kB2, kA1}, {kA9, kC4, kA0, kA4, kA5}},
                        {"comp.COMP2_CSR", {kB4, kB6, kA3}, {kB3, kB7, kA2, kA4, kA5}}};
  for (int n = 0; n < 2; ++n) {
    const Side& side = sides[n];
    for (uint32_t p = 0; p < 3; ++p) {
      for (uint32_t m = 0; m < 5; ++m) {
        CAPTURE(n);
        CAPTURE(p);
        CAPTURE(m);
        CompBoard board;
        board.write(side.csr, kOn | plus(p) | (m == 0 ? minus(6) : minus(7, m - 1)));
        board.volts(side.minus[m], 1000);
        board.volts(side.plus[p], 1000);  // PB4 has a pull-up after a reset
        CHECK_FALSE(board.high(n + 1));
        board.volts(side.plus[p], 1001);
        CHECK(board.high(n + 1));
        CHECK_FALSE(board.high(2 - n));
        board.volts(side.minus[m], 1001);
        CHECK_FALSE(board.high(n + 1));
      }
    }
  }
}

TEST_CASE("stm32 comp: hysteresis is below the threshold") {
  const uint32_t widths[] = {0, 8, 15, 27};
  for (uint32_t level = 0; level < 4; ++level) {
    CompBoard board;
    board.write("comp.COMP1_CSR", kOn | kHalf | hysteresis(level));
    board.volts(kC5, 606);
    CHECK_FALSE(board.high(1));
    board.volts(kC5, 607);
    CHECK(board.high(1));
    board.volts(kC5, 606 - widths[level] + 1);
    CHECK(board.high(1));
    board.volts(kC5, 606 - widths[level]);
    CHECK_FALSE(board.high(1));
    board.volts(kC5, 606);
    CHECK_FALSE(board.high(1));
  }
}

TEST_CASE("stm32 comp: polarity, and the device's outputs") {
  CompBoard board;
  board.write("comp.COMP1_CSR", kInverted | kHalf);
  CHECK_FALSE(board.high(1));  // off
  board.write("comp.COMP1_CSR", kOn | kInverted | kHalf);
  CHECK(board.high(1));
  CHECK(board.output("comp", kOut1) == 1);
  board.volts(kC5, 700);
  CHECK_FALSE(board.high(1));
  CHECK(board.output("comp", kOut1) == 0);
  CHECK(board.output("comp", kOut2) == 0);
}

TEST_CASE("stm32 comp: window mode gives both the pin of COMP1") {
  CompBoard board;
  board.write("comp.COMP1_CSR", kOn | plus(1) | minus(3) | kScaler | kBridge);
  board.write("comp.COMP2_CSR", kOn | kWindow | minus(0) | plus(2));
  CHECK((board.read("comp.COMP2_CSR") & kWindow) != 0);
  const auto outputs = [&](uint32_t mv) {
    board.volts(kB2, mv);
    return std::pair(board.high(1), board.high(2));
  };
  CHECK(outputs(200) == std::pair(false, false));
  CHECK(outputs(700) == std::pair(false, true));
  CHECK(outputs(1300) == std::pair(true, true));
  board.clear("comp.COMP2_CSR", kWindow);
  CHECK_FALSE(board.high(2));
  board.set("comp.COMP1_CSR", kWindow);  // only COMP2 has it
  CHECK((board.read("comp.COMP1_CSR") & kWindow) == 0);
}

TEST_CASE("stm32 comp: the edges of its output interrupt through EXTI") {
  CompBoard board;
  board.write("exti.RTSR1", kLine1);
  board.write("exti.FTSR1", kLine2);
  board.write("exti.IMR1", kLine1 | kLine2);
  board.write("comp.COMP1_CSR", kOn | kHalf);
  board.write("comp.COMP2_CSR", kOn | kHalf);
  CHECK_FALSE(board.irq(kIrq));

  board.volts(kC5, 1000);
  CHECK(board.irq(kIrq));
  CHECK(board.read("exti.PR1") == kLine1);
  board.write("exti.PR1", kLine1);
  CHECK_FALSE(board.irq(kIrq));
  board.volts(kC5, 1100);  // no edge
  board.volts(kC5, 0);     // not this one
  CHECK_FALSE(board.irq(kIrq));

  board.volts(kB4, 1000);
  CHECK_FALSE(board.irq(kIrq));
  board.volts(kB4, 0);
  CHECK(board.irq(kIrq));
  CHECK(board.read("exti.PR1") == kLine2);
  board.write("exti.PR1", kLine2);

  // Switching it on is an edge too, if the input is high already.
  board.write("comp.COMP1_CSR", 0);
  board.volts(kC5, 1000);
  CHECK_FALSE(board.irq(kIrq));
  board.write("comp.COMP1_CSR", kOn | kHalf);
  CHECK(board.irq(kIrq));
}

TEST_CASE("stm32 comp: a pin without a voltage has its digital level") {
  CompBoard board;
  board.write("comp.COMP1_CSR", kOn | kHalf);
  CHECK_FALSE(board.high(1));
  board.input("gpioc", 16 + 5, 1);  // driven from outside, though the pin is analog
  CHECK(board.high(1));
  board.input("gpioc", 16 + 5, 0);
  CHECK_FALSE(board.high(1));

  board.volts(kC5, 607);  // comes before the level
  CHECK(board.high(1));
  board.volts(kC5, kFollowsPin);
  CHECK_FALSE(board.high(1));

  // The chip's own output, as COMP1's minus input.
  board.clock({"gpioa"});
  board.write("comp.COMP1_CSR", kOn | minus(7, 1));  // PA0
  board.volts(kC5, 2000);
  CHECK(board.high(1));
  board.write("gpioa.BSRR", 1);
  board.write("gpioa.MODER", (board.read("gpioa.MODER") & ~3u) | 1);
  CHECK_FALSE(board.high(1));
}

TEST_CASE("stm32 comp: a locked comparator keeps its settings until a reset") {
  CompBoard board;
  board.write("comp.COMP1_CSR", kOn | kHalf | kLock);
  board.write("comp.COMP1_CSR", 0);
  CHECK(board.read("comp.COMP1_CSR") == (kOn | kHalf | kLock));
  board.volts(kC5, 1000);
  CHECK(board.high(1));  // it goes on
  board.write("comp.COMP2_CSR", kOn);
  CHECK((board.read("comp.COMP2_CSR") & kOn) != 0);  // the other isn't locked

  board.system().find("comp")->reset();
  CHECK(board.read("comp.COMP1_CSR") == 0);
  CHECK(board.output("comp", kOut1) == 0);
  board.write("comp.COMP1_CSR", kOn | kHalf);
  CHECK(board.high(1));  // the voltage outside stayed
}

TEST_CASE("stm32 comp: reserved bits, narrow writes and snapshots") {
  CompBoard board;
  board.write("comp.COMP1_CSR", ~(kLock | kOn));
  CHECK(board.read("comp.COMP1_CSR") == 0x06DF'81FC);  // VALUE is read-only

  board.write("comp.COMP1_CSR", kOn | kHalf | hysteresis(3));
  board.volts(kC5, 1000);
  board.write(board.address("comp.COMP1_CSR") + 3, 0, 1);  // VALUE isn't written back
  board.volts(kC5, 590);
  CHECK(board.high(1));

  CompBoard other;
  other.system().restore(board.system().save());
  CHECK(other.high(1));  // which only the hysteresis explains
  other.volts(kC5, 579);
  CHECK_FALSE(other.high(1));
}

TEST_CASE("stm32 comp: what it can't do stops the machine") {
  const auto stops = [](uint32_t control, const char* why) {
    CompBoard board;
    board.write("comp.COMP1_CSR", control);
    CHECK_MESSAGE(board.unsupported(why), why);
  };
  stops(kOn | kHalf | 1u << 18, "BLANKING");
  stops(kOn | minus(4), "INMSEL 4");
  stops(kOn | minus(5), "INMSEL 5");
  stops(kOn | kHalf | plus(3), "INPSEL 3");

  CompBoard board;
  board.write("comp.COMP1_CSR", minus(4) | plus(3));  // off: nothing is compared
  CHECK_FALSE(board.system().stopped());
  board.volts(64, 1000);  // PE0
  CHECK(board.warnings("no pin of a comparator") == 1);
}

TEST_CASE("stm32 comp: mistakes in the board file") {
  const auto fails = [](const char* key, const Param& value) {
    CHECK_THROWS_AS(TestBoard("nucleo_wb55rg", [&](BoardSpec& b) { part_of(b, "comp").params[key] = value; }), std::invalid_argument);
  };
  fails("plus1", std::string("gpioc.16"));
  fails("plus1", std::string("tim1.3"));
  fails("plus1", std::string("gpioc.5 gpiob.2 gpioa.1 gpioa.2"));
  fails("minus2", std::string(""));
  fails("exti_lines", std::string("20"));
  fails("exti_lines", std::string("20 x"));
  fails("vdd_mv", int64_t{-1});
}
