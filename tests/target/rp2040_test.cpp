// The RP2040's peripherals, on the shipped board, driven by register accesses.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <format>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "costar_i2c.h"
#include "costar_uart.h"
#include "costar_spi.h"
#include "dice.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kRam = 0x2000'1000, kFlip = 0x1000, kSet = 0x2000, kClear = 0x3000;
constexpr uint32_t bit(unsigned n) { return 1u << n; }

// A Raspberry Pi Pico with its clocks as the Pico SDK sets them: 125 MHz, and a
// tick each microsecond.
struct PicoBoard : TestBoard {
  explicit PicoBoard(const Change& change = {}, bool start = true) : TestBoard("rpi_pico", change) {
    if (!start) return;
    write("resets.RESET", 0);
    write("xosc.CTRL", 0xFABAA0);
    wait("xosc.STATUS", bit(31), bit(31));
    write("clocks.CLK_REF_CTRL", 2);
    pll("pll_sys", 125, 6, 2);
    pll("pll_usb", 100, 5, 5);
    write("clocks.CLK_SYS_CTRL", 1);
    write("clocks.CLK_PERI_CTRL", bit(11));
    write("clocks.CLK_USB_CTRL", bit(11));
    write("clocks.CLK_ADC_CTRL", bit(11));
    write("clocks.CLK_RTC_DIV", 1024 << 8);  // 46875 Hz
    write("clocks.CLK_RTC_CTRL", bit(11));
    write("watchdog.TICK", bit(9) | 12);
  }
  void pll(const std::string& name, uint32_t multiplier, uint32_t first, uint32_t second) {
    write(name + ".FBDIV_INT", multiplier);
    write(name + ".PWR", 0);
    write(name + ".PRIM", first << 16 | second << 12);
    wait(name + ".CS", bit(31), bit(31));
  }
  void function(unsigned pin, uint32_t function) { write("gpio.GPIO" + std::to_string(pin) + "_CTRL", function); }
  void program(const std::vector<uint32_t>& instructions, unsigned at = 0) {
    for (const uint32_t instruction : instructions) write("pio0.INSTR_MEM" + std::to_string(at++), instruction);
  }
  uint32_t level(unsigned pin) { return read("sio.GPIO_IN") >> pin & 1; }
  void run_cycles(unsigned count) { run_ns(8 * count); }
  // For stories: what firmware has read, and when.
  void note(const std::string& what, uint32_t value) { seen.push_back(std::format("{} {}={:x}", now(), what, value)); }
  std::vector<std::string> seen;
  // What the ROM's function `number` leaves in r0 to r3 (rom.cpp).
  std::array<uint32_t, 4> rom(uint32_t number, std::array<uint32_t, 4> r) {
    constexpr uint32_t kRom = 0x40FF'0000;
    for (uint32_t i = 0; i < 4; ++i) write(kRom + 4 * i, r[i]);
    write(kRom + 16, number);
    for (uint32_t i = 0; i < 4; ++i) r[i] = read(kRom + 4 * i);
    return r;
  }
};

// Plays `steps` steps of a story, straight and from a snapshot after each
// `every`th step: the machine has to end the same, to the last bit.
void check_snapshots(unsigned steps, unsigned every, const std::function<void(PicoBoard&, unsigned step)>& play) {
  const auto story = [&](unsigned snapshot_at) {
    auto board = std::make_unique<PicoBoard>();
    for (unsigned step = 0; step < steps; ++step) {
      if (step == snapshot_at) {
        const std::vector<uint8_t> saved = board->system().save();
        board = std::make_unique<PicoBoard>(TestBoard::Change{}, false);
        board->system().restore(saved);
      }
      play(*board, step);
    }
    return board->system().save();
  };
  const std::vector<uint8_t> straight = story(steps);
  for (unsigned at = every; at < steps; at += every) {
    CAPTURE(at);
    CHECK(story(at) == straight);
  }
}

}  // namespace

TEST_CASE("rp2040: a register's aliases flip, set and clear bits, and narrow writes fill the word") {
  PicoBoard board;
  const uint32_t scratch = board.address("watchdog.SCRATCH0"), date = board.address("rtc.SETUP_0");
  board.write(scratch, 0x0F0F);
  board.write(scratch + kSet, 0x30);
  board.write(scratch + kClear, 0x03);
  board.write(scratch + kFlip, 0x1100);
  CHECK(board.read(scratch) == 0x1E3C);
  CHECK(board.read(scratch + kFlip) == 0x1E3C);
  board.write(scratch + 1, 0xAB, 1);
  CHECK(board.read(scratch) == 0xABABABAB);
  CHECK(board.read(scratch + 2, 2) == 0xABAB);
  board.write(date, ~0u);
  CHECK(board.read(date) == 0xFFFF1F);  // the rest doesn't exist
}

TEST_CASE("rp2040 resets: a part in reset ignores accesses, and starts anew") {
  PicoBoard board({}, false);
  CHECK(board.read("resets.RESET") == 0x1FFFFFF);
  CHECK(board.read("resets.RESET_DONE") == 0);
  board.write("uart0.UARTIBRD", 5);
  CHECK(board.read("uart0.UARTIBRD") == 0);
  CHECK(board.warnings("uart0") == 1);
  board.write(board.address("resets.RESET") + kClear, bit(22));
  CHECK(board.read("resets.RESET_DONE") == bit(22));
  board.write("uart0.UARTIBRD", 5);
  CHECK(board.read("uart0.UARTIBRD") == 5);
  board.write(board.address("resets.RESET") + kSet, bit(22));
  board.write(board.address("resets.RESET") + kClear, bit(22));
  CHECK(board.read("uart0.UARTIBRD") == 0);
}

TEST_CASE("rp2040 clocks: from the crystal and the PLLs") {
  const auto khz = [](PicoBoard& board, uint32_t source) {  // as the frequency counter has it
    board.write("clocks.FC0_SRC", source);
    board.wait("clocks.FC0_STATUS", bit(4), bit(4));
    return board.read("clocks.FC0_RESULT") >> 5;
  };
  PicoBoard fresh({}, false);
  CHECK(khz(fresh, 9) == 6'500);  // clk_sys, from the ring oscillator
  PicoBoard started;
  CHECK(khz(started, 1) == 125'000);
  CHECK(khz(started, 2) == 48'000);
  CHECK(khz(started, 5) == 12'000);
  CHECK(khz(started, 9) == 125'000);
  CHECK(started.read("clocks.CLK_SYS_SELECTED") == 2);
  CHECK(started.read("clocks.CLK_REF_SELECTED") == 4);
}

TEST_CASE("rp2040 clocks: resus runs clk_sys from clk_ref when its PLL stops, until it is cleared") {
  constexpr uint32_t kClearBit = bit(16), kEnableBit = bit(8);
  PicoBoard board;
  const uint32_t control = board.address("clocks.CLK_SYS_RESUS_CTRL");
  const auto sys_khz = [&] {
    board.write("clocks.FC0_SRC", 9);
    return board.read("clocks.FC0_RESULT") >> 5;
  };
  // As the Pico SDK's clocks_enable_resus() does it.
  board.write("clocks.INTE", 1);
  board.write(control, kEnableBit | 6);
  CHECK(board.read("clocks.CLK_SYS_RESUS_STATUS") == 0);
  CHECK_FALSE(board.irq(17));

  board.write("pll_sys.PWR", 0x2D);
  CHECK_FALSE(board.system().stopped());
  CHECK(board.read("clocks.CLK_SYS_RESUS_STATUS") == 1);
  CHECK(board.read("clocks.INTR") == 1);
  CHECK(board.read("clocks.INTS") == 1);
  CHECK(board.irq(17));
  CHECK(sys_khz() == 12'000);
  CHECK(board.read("clocks.CLK_SYS_CTRL") == 1);  // still what firmware chose
  CHECK(board.read("clocks.CLK_SYS_SELECTED") == 1);
  board.write("clocks.INTE", 0);
  CHECK_FALSE(board.irq(17));
  CHECK(board.read("clocks.INTR") == 1);
  board.write("clocks.INTE", 1);
  CHECK(board.irq(17));

  // The PLL's return alone doesn't end it.
  board.write("clocks.CLK_SYS_CTRL", 0);
  board.pll("pll_sys", 125, 6, 2);
  CHECK(board.irq(17));
  CHECK(sys_khz() == 12'000);
  board.write(control + kSet, kClearBit);
  board.write(control + kClear, kClearBit);
  CHECK(board.read("clocks.CLK_SYS_RESUS_STATUS") == 0);
  CHECK_FALSE(board.irq(17));
  board.write("clocks.CLK_SYS_CTRL", 1);
  CHECK(sys_khz() == 125'000);
  CHECK(board.read("clocks.CLK_SYS_SELECTED") == 2);

  board.write("pll_sys.PWR", 0x2D);  // and once more
  CHECK(board.irq(17));
  CHECK(sys_khz() == 12'000);
  CHECK_FALSE(board.system().stopped());
}

TEST_CASE("rp2040 clocks: resus is forced, or comes for a clk_sys too slow for its timeout") {
  PicoBoard board;
  board.write("clocks.CLK_SYS_RESUS_CTRL", bit(12) | 0xFF);
  CHECK(board.read("clocks.CLK_SYS_RESUS_STATUS") == 1);
  CHECK_FALSE(board.irq(17));  // not enabled
  board.write("clocks.CLK_SYS_RESUS_CTRL", 0xFF);
  CHECK(board.read("clocks.CLK_SYS_RESUS_STATUS") == 1);
  board.write("clocks.CLK_SYS_RESUS_CTRL", bit(16) | 0xFF);
  CHECK(board.read("clocks.CLK_SYS_RESUS_STATUS") == 0);
  CHECK(board.read("clocks.CLK_SYS_SELECTED") == 2);

  board.write("clocks.CLK_SYS_DIV", 125 << 8);  // 1 MHz, clk_ref being 12 MHz
  board.write("clocks.CLK_SYS_RESUS_CTRL", bit(8) | 24);
  CHECK(board.read("clocks.CLK_SYS_RESUS_STATUS") == 0);
  board.write("clocks.CLK_SYS_RESUS_CTRL", bit(8) | 6);
  CHECK(board.read("clocks.CLK_SYS_RESUS_STATUS") == 1);
  CHECK_FALSE(board.system().stopped());
}

TEST_CASE("rp2040 clocks: a clk_sys that stops is unsupported without resus, or with clk_ref stopped too") {
  PicoBoard without;
  without.write("pll_sys.PWR", 0x2D);
  CHECK(without.unsupported("clk_sys"));

  PicoBoard both;
  both.write("clocks.CLK_SYS_RESUS_CTRL", bit(8) | 0xFF);
  both.write("xosc.CTRL", 0xD1EAA0);  // the crystal, of clk_ref and the PLL
  CHECK(both.unsupported("clk_sys"));

  PicoBoard uncured;  // cleared before clk_sys has a clock again
  uncured.write("clocks.CLK_SYS_RESUS_CTRL", bit(8) | 0xFF);
  uncured.write("pll_sys.PWR", 0x2D);
  CHECK_FALSE(uncured.system().stopped());
  uncured.write("clocks.CLK_SYS_RESUS_CTRL", bit(16) | bit(8) | 0xFF);
  CHECK(uncured.unsupported("clk_sys"));
}

TEST_CASE("rp2040 clocks: a snapshot keeps a resus") {
  check_snapshots(7, 1, [](PicoBoard& board, unsigned step) {
    switch (step) {
      case 0: board.write("clocks.INTE", 1); break;
      case 1: board.write("clocks.CLK_SYS_RESUS_CTRL", bit(8) | 6); break;
      case 2: board.write("pll_sys.PWR", 0x2D); break;
      case 3: board.write("clocks.CLK_PERI_DIV", 0); break;  // looks at every clock again
      case 4: board.write("clocks.CLK_SYS_CTRL", 0); break;
      case 5: board.write("clocks.CLK_SYS_RESUS_CTRL", bit(16) | bit(8) | 6); break;
      default: board.write("clocks.CLK_SYS_RESUS_CTRL", bit(8) | 6);
    }
    board.run_us(1);
  });
}

TEST_CASE("rp2040 timer: 64 bits read in two halves, and four alarms") {
  PicoBoard board;
  board.write("timer.TIMELW", 0xFFFF'FFF0);
  board.write("timer.TIMEHW", 7);
  const Time start = board.now();
  board.write("timer.INTE", 0xF);
  board.write("timer.ALARM2", 5);  // past the low half's end
  board.write("timer.ALARM0", 0xFFFF'FFF8);
  CHECK(board.read("timer.ARMED") == 5);
  board.run_until(start + 7'900);
  CHECK_FALSE(board.irq(0));
  board.run_until(start + 8'100);
  CHECK(board.irq(0));
  CHECK(board.irq(0, 1));  // the other core too
  CHECK(board.read("timer.ARMED") == 4);
  board.write("timer.INTR", 1);
  CHECK_FALSE(board.irq(0));
  const uint32_t low = board.read("timer.TIMELR");
  board.run_until(start + 30'000);
  CHECK(low == 0xFFFF'FFF8);
  CHECK(board.read("timer.TIMEHR") == 7);  // as it was with the low half
  CHECK(board.irq(2));
  CHECK(board.read("timer.TIMERAWH") == 8);
  board.write("timer.ALARM3", 100);
  board.write("timer.ARMED", bit(3));  // disarms
  board.run_us(200);
  CHECK_FALSE(board.irq(3));
}

TEST_CASE("rp2040 rtc: the calendar over the end of a leap year's February, and its alarm") {
  PicoBoard board;
  board.write("rtc.CLKDIV_M1", 46874);
  board.write("rtc.SETUP_0", 2024u << 12 | 2 << 8 | 28);
  board.write("rtc.SETUP_1", 3u << 24 | 23 << 16 | 59 << 8 | 58);
  board.write("rtc.CTRL", 1 | bit(4));
  board.write("rtc.IRQ_SETUP_1", 1 | bit(28));  // a second of 1
  board.write("rtc.INTE", 1);
  board.write("rtc.IRQ_SETUP_0", bit(28));
  board.run_ms(2'500);
  CHECK(board.read("rtc.RTC_0") == (4u << 24 | 0));
  CHECK(board.read("rtc.RTC_1") == (2024u << 12 | 2 << 8 | 29));
  CHECK_FALSE(board.irq(25));
  board.run_ms(1'000);
  CHECK(board.irq(25));
  constexpr uint32_t kSetAlias = 0x2000, kClearAlias = 0x3000, kIrqSetup0 = 0x4005'C010;
  CHECK((board.read(kIrqSetup0) & bit(29)) != 0);  // MATCH_ACTIVE follows MATCH_ENA
  board.write(kIrqSetup0 + kClearAlias, bit(28));
  CHECK((board.read(kIrqSetup0) & bit(29)) == 0);
  CHECK_FALSE(board.irq(25));
  board.write(kIrqSetup0 + kSetAlias, bit(28));
  CHECK((board.read(kIrqSetup0) & bit(29)) != 0);
}

TEST_CASE("rp2040 watchdog: counts down, keeps its scratch, and resets what is chosen") {
  PicoBoard board;
  board.write("watchdog.SCRATCH3", 1234);
  board.write("uart0.UARTIBRD", 7);
  board.write("uart1.UARTIBRD", 8);
  board.write("resets.WDSEL", bit(22));  // uart0 alone
  board.write("watchdog.LOAD", 2000);    // 1 ms: it counts twice for each tick
  board.write("watchdog.CTRL", bit(30));
  board.run_us(900);
  CHECK(board.read("uart0.UARTIBRD") == 7);
  board.write("watchdog.LOAD", 2000);
  board.run_us(900);
  CHECK(board.read("uart0.UARTIBRD") == 7);
  board.run_us(200);
  CHECK(board.read("uart0.UARTIBRD") == 0);
  CHECK(board.read("uart1.UARTIBRD") == 8);
  CHECK(board.read("watchdog.REASON") == 1);
  CHECK(board.read("watchdog.SCRATCH3") == 1234);
}

TEST_CASE("rp2040 gpio: outputs, pulls, the outside, overrides and jumpers") {
  PicoBoard board([](BoardSpec& spec) { part_of(spec, "gpio").params["jumpers"] = std::string("2:3"); });
  board.function(2, 5);
  board.write("sio.GPIO_OE_SET", bit(2));
  board.write("sio.GPIO_OUT_SET", bit(2));
  CHECK((board.output("gpio", 1) & bit(2)) != 0);
  CHECK(board.level(3) == 1);
  board.write("sio.GPIO_OUT_XOR", bit(2));
  CHECK(board.level(3) == 0);
  board.write("gpio.GPIO2_CTRL", 5 | 1 << 8);  // inverted
  CHECK(board.level(3) == 1);
  // Pin 7 starts with a pull-down.
  CHECK(board.level(7) == 0);
  board.write("pads_bank0.GPIO7", 0x48);
  CHECK(board.level(7) == 1);
  board.input("gpio", 16 + 7, 0);
  CHECK(board.level(7) == 0);
  board.input("gpio", 16 + 7, 2);
  CHECK(board.level(7) == 1);
  board.write("pads_bank0.GPIO7", 0x08);  // its input is off
  CHECK(board.level(7) == 0);
}

TEST_CASE("rp2040 gpio: what is outside drives a pin or pulls it, and a jumper takes that along") {
  constexpr uint32_t kLow = 0, kHigh = 1, kNothing = 2, kPulledLow = 3, kPulledHigh = 4;
  constexpr uint32_t kNoPulls = 0x40, kPullsDown = 0x44, kPullsUp = 0x48, kKeeps = 0x4C;
  PicoBoard board([](BoardSpec& spec) { part_of(spec, "gpio").params["jumpers"] = std::string("2:3"); });
  const auto outside = [&](unsigned pin, uint32_t what) { board.input("gpio", 16 + pin, what); };

  board.write("pads_bank0.GPIO7", kNoPulls);
  outside(7, kPulledHigh);
  CHECK(board.level(7) == 1);
  outside(7, kPulledLow);
  CHECK(board.level(7) == 0);
  board.write("pads_bank0.GPIO7", kPullsUp);  // of two that disagree, low wins
  CHECK(board.level(7) == 0);
  outside(7, kNothing);
  CHECK(board.level(7) == 1);
  board.write("pads_bank0.GPIO7", kPullsDown);
  outside(7, kHigh);
  CHECK(board.level(7) == 1);

  // A pin that the chip drives has its own level, whatever is outside.
  board.function(7, 5);
  board.write("sio.GPIO_OE_SET", bit(7));
  CHECK(board.level(7) == 0);
  board.write("sio.GPIO_OE_CLR", bit(7));
  CHECK(board.level(7) == 1);

  // With both pulls a pad keeps its level, until something else decides.
  board.write("pads_bank0.GPIO7", kKeeps);
  outside(7, kNothing);
  CHECK(board.level(7) == 1);
  outside(7, kPulledLow);
  CHECK(board.level(7) == 0);
  outside(7, kNothing);
  CHECK(board.level(7) == 0);
  outside(7, kPulledHigh);
  CHECK(board.level(7) == 1);

  board.write("pads_bank0.GPIO2", kNoPulls);
  board.write("pads_bank0.GPIO3", kNoPulls);
  outside(2, kPulledHigh);
  CHECK(board.level(3) == 1);
  outside(3, kLow);
  CHECK(board.level(2) == 0);
  outside(3, kPulledLow);
  CHECK(board.level(2) == 0);
  outside(2, kHigh);
  CHECK(board.level(3) == 1);

  // Register 0 drives all of them.
  board.input("gpio", 0, bit(7) | bit(2) | bit(3));
  outside(7, kPulledLow);
  CHECK(board.level(7) == 0);
  CHECK(board.level(2) == 1);
}

TEST_CASE("rp2040 gpio: each core has its own pin interrupts") {
  PicoBoard board;
  board.write("gpio.PROC0_INTE1", bit(4 * 1 + 3));  // GPIO 9 rises
  board.write("gpio.PROC1_INTE1", bit(4 * 1 + 0));  // GPIO 9 is low
  CHECK_FALSE(board.irq(13));
  CHECK(board.irq(13, 1));
  board.input("gpio", 16 + 9, 1);
  CHECK(board.irq(13));
  CHECK_FALSE(board.irq(13, 1));
  board.input("gpio", 16 + 9, 0);
  CHECK(board.irq(13));  // until it is cleared
  board.write("gpio.INTR1", bit(4 * 1 + 3));
  CHECK_FALSE(board.irq(13));
  CHECK(board.irq(13, 1));
}

TEST_CASE("rp2040 uart: bytes at the baud rate, FIFOs and the receive timeout") {
  PicoBoard board;
  board.write("uart0.UARTIBRD", 67);
  board.write("uart0.UARTFBRD", 52);
  board.write("uart0.UARTLCR_H", 0x70);
  board.write("uart0.UARTCR", 0x301);
  const Time start = board.now();
  for (const char c : std::string("Pico")) board.write("uart0.UARTDR", static_cast<uint8_t>(c));
  board.wait("uart0.UARTFR", bit(3), 0);
  CHECK(board.bytes("uart0") == Frame{'P', 'i', 'c', 'o'});
  CHECK(board.sent("uart0")[3].at - start == doctest::Approx(4 * 86'800).epsilon(0.001));
  board.write("uart0.UARTIMSC", bit(4) | bit(6));
  board.receive("uart0", {1, 2, 3});
  board.run_us(300);
  CHECK_FALSE(board.irq(20));
  board.run_us(300);
  CHECK(board.irq(20));  // 32 bit times after the last
  CHECK(board.read("uart0.UARTMIS") == bit(6));
  CHECK(board.read("uart0.UARTDR") == 1);
  CHECK(board.read("uart0.UARTDR") == 2);
  CHECK(board.irq(20));
  CHECK(board.read("uart0.UARTDR") == 3);
  CHECK_FALSE(board.irq(20));
  board.write("uart0.UARTIFLS", 0);  // four of 32
  board.receive("uart0", {1, 2, 3, 4});
  board.run_us(360);
  CHECK(board.read("uart0.UARTMIS") == bit(4));
}

TEST_CASE("rp2040 uart: what is wrong with a byte is beside it") {
  PicoBoard board;
  board.write("uart0.UARTIBRD", 67);
  board.write("uart0.UARTLCR_H", 0x72);  // even parity
  board.write("uart0.UARTCR", 0x301);
  board.write("uart0.UARTIMSC", bit(7) | bit(8) | bit(9));
  board.receive("uart0", {0x41});
  board.receive("uart0", {0x42}, COSTAR_UART_PARITY);
  board.receive("uart0", {0x43}, COSTAR_UART_FRAMING);
  board.receive("uart0", {0}, COSTAR_UART_BREAK);
  board.receive("uart0", {0x44}, COSTAR_UART_OVERRUN);
  board.receive("uart0", {0x45});
  board.run_us(150);
  CHECK_FALSE(board.irq(20));
  board.run_us(600);
  CHECK(board.irq(20));
  CHECK(board.read("uart0.UARTMIS") == (bit(7) | bit(8) | bit(9)));
  for (const uint32_t expected : {0x41u, 0x242u, 0x143u, 0x500u, 0x845u}) CHECK(board.read("uart0.UARTDR") == expected);
  CHECK(board.read("uart0.UARTRSR") == 0xF);
}

TEST_CASE("rp2040: the RUN pin resets what a watchdog leaves, and firmware can tell") {
  PicoBoard board;
  CHECK(board.read("vreg.CHIP_RESET") == bit(8));
  board.write("watchdog.SCRATCH0", 0xCAFE);
  board.system().hold_in_reset(true);
  board.run_us(10);
  board.system().hold_in_reset(false);
  CHECK(board.read("vreg.CHIP_RESET") == bit(16));
  CHECK(board.read("watchdog.SCRATCH0") == 0);
}

TEST_CASE("rp2040 spi: data frames as requests, and the chip select's pin") {
  PicoBoard board([](BoardSpec& spec) { part_of(spec, "spi0").params["cs"] = std::string("17"); });
  board.answer("spi0", [](const Frame& request) -> std::vector<Frame> {
    if (request.size() <= COSTAR_SPI_REQUEST_HEADER) return {};
    return {{request[0], request[1], COSTAR_SPI_OK, static_cast<uint8_t>(request[COSTAR_SPI_REQUEST_HEADER] + 1)}};
  });
  board.function(17, 5);
  board.write("sio.GPIO_OUT_SET", bit(17));
  board.write("sio.GPIO_OE_SET", bit(17));
  board.write("spi0.SSPCPSR", 2);
  board.write("spi0.SSPCR0", 7 | 4 << 8);  // 8 bits at 12.5 MHz
  board.write("spi0.SSPCR1", 2);
  board.write("sio.GPIO_OUT_CLR", bit(17));
  const Time start = board.now();
  board.write("spi0.SSPDR", 0x10);
  board.write("spi0.SSPDR", 0x20);
  board.wait("spi0.SSPSR", bit(4), 0, 100, 8);
  CHECK(board.now() - start == doctest::Approx(1280).epsilon(0.02));
  CHECK(board.read("spi0.SSPDR") == 0x11);
  CHECK(board.read("spi0.SSPDR") == 0x21);
  board.write("sio.GPIO_OUT_SET", bit(17));
  const auto& sent = board.sent("spi0");
  REQUIRE(sent.size() == 3);
  CHECK((sent[0].frame[2] & COSTAR_SPI_SELECT) != 0);
  CHECK((sent[1].frame[2] & COSTAR_SPI_SELECT) == 0);
  CHECK((sent[2].frame[2] & COSTAR_SPI_DESELECT) != 0);
}

namespace {
// spi_init() and spi_set_slave(): 8 bits.
void listen_on_spi(PicoBoard& board, uint32_t format = 7) {
  board.write("spi0.SSPCPSR", 2);
  board.write("spi0.SSPCR0", format);
  board.write("spi0.SSPCR1", 2);
  board.write("spi0.SSPCR1", 0);
  board.write("spi0.SSPCR1", 4);
  board.write("spi0.SSPCR1", 6);
}
// `out` in one request, whose answer is to have as many bytes.
Frame spi_request(uint8_t tag, const Frame& out) {
  Frame request{0, tag, 0, 0, static_cast<uint8_t>(out.size()), 0, static_cast<uint8_t>(out.size())};
  request.insert(request.end(), out.begin(), out.end());
  return request;
}
}  // namespace

TEST_CASE("rp2040 spi: a slave answers as the last data frame begins, and has what came in as each ends") {
  PicoBoard board;
  listen_on_spi(board);
  for (const uint32_t out : {0xA1, 0xA2, 0xA3}) board.write("spi0.SSPDR", out);
  const auto received = [&] { return (board.read("spi0.SSPSR") & bit(2)) != 0; };

  Time start = board.now();
  board.receive("spi0", spi_request(1, {0x11}));
  REQUIRE(board.sent("spi0").size() == 1);
  CHECK(board.sent("spi0")[0].at == start);
  CHECK(board.sent("spi0")[0].frame == Frame{0, 1, COSTAR_SPI_OK, 0xA1});
  board.write("spi0.SSPDR", 0xA4);  // too late for this one
  board.run_ns(7'900);              // slave_hz: 1 MHz
  CHECK_FALSE(received());
  board.run_ns(200);
  CHECK(received());
  CHECK(board.read("spi0.SSPDR") == 0x11);

  start = board.now();
  board.receive("spi0", spi_request(2, {0x12, 0x13}));
  CHECK(board.sent("spi0").size() == 1);
  board.run_ns(8'100);
  REQUIRE(board.sent("spi0").size() == 2);
  CHECK(board.sent("spi0")[1].at == start + 8'000);
  CHECK(board.sent("spi0")[1].frame == Frame{0, 2, COSTAR_SPI_OK, 0xA2, 0xA3});
  CHECK(board.read("spi0.SSPDR") == 0x12);
  CHECK_FALSE(received());

  // A faster master: the next data frame shows that the last one has ended.
  board.receive("spi0", spi_request(3, {0x14}));
  REQUIRE(board.sent("spi0").size() == 3);
  CHECK(board.sent("spi0")[2].frame.back() == 0xA4);
  CHECK(board.read("spi0.SSPDR") == 0x13);
  CHECK_FALSE(received());
  board.run_ns(8'100);
  CHECK(board.read("spi0.SSPDR") == 0x14);

  board.write("spi0.SSPDR", 0xA5);
  board.write("spi0.SSPCR1", 6 | bit(3));  // SOD: it doesn't drive the line
  board.receive("spi0", spi_request(4, {0x15}));
  CHECK(board.sent("spi0")[3].frame.back() == 0xFF);
  CHECK(board.warnings() == 0);
}

TEST_CASE("rp2040 spi: a slave that is turned off answers with 1s, in the middle of a request too") {
  PicoBoard board;
  listen_on_spi(board);
  board.write("spi0.SSPDR", 0xA1);
  board.receive("spi0", spi_request(1, {1, 2, 3}));
  board.run_ns(100);
  board.write("spi0.SSPCR1", 4);
  board.run_us(10);
  REQUIRE(board.sent("spi0").size() == 1);
  CHECK(board.sent("spi0")[0].frame == Frame{0, 1, COSTAR_SPI_OK, 0xA1, 0xFF, 0xFF});
  CHECK(board.warnings() == 0);
  board.receive("spi0", spi_request(2, {4}));
  REQUIRE(board.sent("spi0").size() == 2);
  CHECK(board.sent("spi0")[1].frame == Frame{0, 2, COSTAR_SPI_OK, 0xFF});
  CHECK(board.warnings("lost") == 1);

  board.write("spi0.SSPCR1", 6);
  board.receive("spi0", spi_request(3, {1, 2}));
  board.write("resets.RESET", bit(16));
  REQUIRE(board.sent("spi0").size() == 3);
  CHECK(board.sent("spi0")[2].frame[1] == 3);
  CHECK(board.sent("spi0")[2].frame.size() == 5);
}

TEST_CASE("rp2040 spi: the end of the chip select ends a slave's request, with the data frame it is in") {
  PicoBoard board;
  listen_on_spi(board);
  for (const uint32_t out : {0xA1, 0xA2, 0xA3}) board.write("spi0.SSPDR", out);
  board.receive("spi0", spi_request(1, {0x11, 0x22, 0x33}));
  board.run_us(10);  // slave_hz: 1 MHz
  CHECK(board.read("spi0.SSPDR") == 0x11);
  CHECK(board.sent("spi0").empty());
  board.receive("spi0", {0, 2, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
  REQUIRE(board.sent("spi0").size() == 1);  // nobody waits for the other's answer
  CHECK(board.sent("spi0")[0].frame == Frame{0, 2, COSTAR_SPI_OK});

  board.receive("spi0", spi_request(3, {0x44}));
  REQUIRE(board.sent("spi0").size() == 2);
  CHECK(board.sent("spi0")[1].frame == Frame{0, 3, COSTAR_SPI_OK, 0xA3});
  board.run_us(25);
  CHECK(board.read("spi0.SSPDR") == 0x44);
  CHECK((board.read("spi0.SSPSR") & (bit(2) | bit(4))) == 0);  // RNE, BSY

  // After the last data frame has begun, the request has its answer, and chip select goes up at its end.
  board.receive("spi0", spi_request(4, {0x55}));
  board.receive("spi0", {0, 5, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
  CHECK(board.read("spi0.SSPDR") == 0x55);
  CHECK(board.sent("spi0").size() == 4);
  CHECK(board.warnings() == 0);
}

TEST_CASE("rp2040 spi: what would lose data stops the machine") {
  PicoBoard sizes;
  listen_on_spi(sizes, 15);
  sizes.receive("spi0", spi_request(1, {1}));
  CHECK(sizes.unsupported("another size"));

  PicoBoard late;
  late.write("spi0.SSPCPSR", 2);
  late.write("spi0.SSPCR0", 7);
  late.write("spi0.SSPCR1", 2);
  late.write("spi0.SSPDR", 1);
  late.run_us(5);
  CHECK(late.read("spi0.SSPDR") == 0xFF);
  REQUIRE_FALSE(late.sent("spi0").empty());
  late.receive("spi0", {0, late.sent("spi0")[0].frame[1], COSTAR_SPI_OK, 5});
  CHECK(late.unsupported("too long"));
}

TEST_CASE("rp2040: a snapshot in the middle of a SPI slave's request, a break, or a wait for RTS goes on the same") {
  check_snapshots(24, 1, [](PicoBoard& board, unsigned step) {
    if (step == 0) {
      listen_on_spi(board);
      for (uint32_t i = 0; i < 6; ++i) board.write("spi0.SSPDR", 0xA0 + i);
      for (const char* uart : {"uart0", "uart1"}) {
        board.write(std::string(uart) + ".UARTIBRD", 67);
        board.write(std::string(uart) + ".UARTLCR_H", 0x60);
      }
      board.write("uart0.UARTCR", 0x301);
      board.write("uart1.UARTCR", 0x301 | bit(14));
      board.receive("uart1", {1, 2, 3});
    }
    if (step == 1) board.receive("spi0", spi_request(1, {1, 2, 3, 4}));
    if (step == 2) board.write("uart0.UARTLCR_H", 0x61);
    if (step == 20) board.write("uart0.UARTLCR_H", 0x60);
    if (step == 21) board.note("data", board.read("uart1.UARTDR"));
    board.run_us(12);
  });
}

TEST_CASE("rp2040 adc: one input, then all in turn into the FIFO") {
  PicoBoard board;
  board.input("adc", 0, 1650);
  board.input("adc", 1, 825);
  board.input("adc", 4, 706);  // the sensor: 27 degrees
  board.write("adc.CS", 1);
  board.write("adc.CS", 1 | bit(2));
  const Time took = board.wait("adc.CS", bit(8), bit(8));
  CHECK(took == doctest::Approx(2000).epsilon(0.06));
  CHECK(board.read("adc.RESULT") == 2048);
  board.write("adc.FCS", 1 | 3u << 24);
  board.write("adc.INTE", 1);
  board.write("adc.CS", 1 | bit(1) | bit(3) | 0x13u << 16);  // inputs 0, 1 and 4
  board.run_us(5);
  CHECK_FALSE(board.irq(22));
  board.run_ns(1'500);
  CHECK(board.irq(22));
  board.write("adc.CS", 1);
  CHECK(board.read("adc.FIFO") == 2048);
  CHECK(board.read("adc.FIFO") == 1024);
  CHECK(board.read("adc.FIFO") == 876);
}

TEST_CASE("rp2040 pwm: what its outputs show, and its wrap") {
  PicoBoard board;
  board.function(4, 4);  // slice 2, A
  board.write("pwm.CH2_DIV", 125 << 4);
  board.write("pwm.CH2_TOP", 999);
  board.write("pwm.CH2_CC", 250);
  board.write("pwm.INTE", bit(2));
  board.write("pwm.CH2_CSR", 1);
  CHECK(board.output("pwm", 3 * 4) == 1'000'000);
  CHECK(board.output("pwm", 3 * 4 + 1) == 250'000);
  board.run_us(200);
  CHECK(board.level(4) == 1);
  CHECK(board.read("pwm.CH2_CTR") == doctest::Approx(200).epsilon(0.01));
  board.run_us(100);
  CHECK(board.level(4) == 0);
  CHECK_FALSE(board.irq(4));
  board.write("pwm.CH2_CC", 500);
  CHECK(board.output("pwm", 3 * 4 + 1) == 250'000);  // until it wraps
  board.run_us(701);
  CHECK(board.irq(4));
  CHECK(board.output("pwm", 3 * 4 + 1) == 500'000);
  board.write("pwm.INTR", bit(2));
  CHECK_FALSE(board.irq(4));
}

TEST_CASE("rp2040 dma: copies, rings, byte swaps, the sniffer and a chain") {
  PicoBoard board;
  for (uint32_t i = 0; i < 9; ++i) board.write(kRam + i, '1' + i, 1);
  board.write("dma.SNIFF_CTRL", 1);  // CRC-32, channel 0
  board.write("dma.SNIFF_DATA", ~0u);
  board.write("dma.INTE1", 3);
  board.write("dma.CH1_READ_ADDR", kRam);
  board.write("dma.CH1_WRITE_ADDR", kRam + 0x100);
  board.write("dma.CH1_TRANS_COUNT", 2);
  board.write("dma.CH1_AL1_CTRL", 1 | 2 << 2 | bit(4) | bit(5) | 1 << 11 | 63 << 15 | bit(22));  // waits for the chain
  board.write("dma.CH0_READ_ADDR", kRam);
  board.write("dma.CH0_WRITE_ADDR", kRam + 0x84);
  board.write("dma.CH0_TRANS_COUNT", 9);
  board.write("dma.CH0_CTRL_TRIG", 1 | bit(4) | bit(5) | bit(10) | 3 << 6 | 1 << 11 | 63 << 15 | bit(23));
  CHECK((board.read("dma.CH0_CTRL_TRIG") & bit(24)) != 0);
  board.run_us(1);
  CHECK(board.read("dma.SNIFF_DATA") == 0x0376'E6E7);  // CRC-32/MPEG-2 of "123456789"
  CHECK(board.read("dma.INTR") == 3);
  CHECK(board.irq(12));
  CHECK_FALSE(board.irq(11));
  CHECK(board.read(kRam + 0x84) == 0x3433'3239);  // the ring's first byte is at 0x80, so the ninth
                                                   // came to where the first was
  CHECK(board.read(kRam + 0x100) == 0x3132'3334);
  CHECK(board.read(kRam + 0x104) == 0x3536'3738);
  board.write("dma.INTS1", 3);
  CHECK_FALSE(board.irq(12));
}

TEST_CASE("rp2040 dma: paced by a timer and by a part's requests, and stopped") {
  PicoBoard board;
  board.write(kRam, 0x5555);
  board.write("dma.TIMER0", 1 << 16 | 125);  // one each microsecond
  board.write("dma.CH3_READ_ADDR", kRam);
  board.write("dma.CH3_WRITE_ADDR", kRam + 0x100);
  board.write("dma.CH3_TRANS_COUNT", 100);
  board.write("dma.CH3_CTRL_TRIG", 1 | 2 << 2 | bit(5) | 3 << 11 | 59 << 15);
  board.run_us(50);
  CHECK(board.read("dma.CH3_TRANS_COUNT") == doctest::Approx(50).epsilon(0.03));
  board.write("dma.CHAN_ABORT", bit(3));
  CHECK((board.read("dma.CH3_CTRL_TRIG") & bit(24)) == 0);
  // To UART0, as it has room.
  board.write("uart0.UARTIBRD", 67);
  board.write("uart0.UARTLCR_H", 0x70);
  board.write("uart0.UARTCR", 0x301);
  board.write("uart0.UARTDMACR", 2);
  board.write("dma.CH4_READ_ADDR", kRam);
  board.write("dma.CH4_WRITE_ADDR", board.address("uart0.UARTDR"));
  board.write("dma.CH4_TRANS_COUNT", 50);
  board.write("dma.CH4_CTRL_TRIG", 1 | 4 << 11 | 20 << 15);
  board.run_us(10);
  CHECK(board.read("dma.CH4_TRANS_COUNT") == 50 - 33);  // the FIFO and the shift register
  board.run_ms(5);
  CHECK(board.bytes("uart0") == Frame(50, 0x55));
}

TEST_CASE("rp2040 pio: side-set, delays and dividers make a pin's edges at their time") {
  PicoBoard board;
  // loop: set pins, 1 side 0 [3]; set pins, 0 side 1 [1]
  board.program({0xE301, 0xF100});
  board.function(5, 6);
  board.function(6, 6);
  board.write("pio0.SM0_EXECCTRL", 1 << 12);
  board.write("pio0.SM0_PINCTRL", 2 << 26 | 5 << 5);
  board.write("pio0.SM0_INSTR", 0xE083);  // set pindirs, 3
  CHECK(board.read("pio0.DBG_PADOE") == 0);
  board.run_cycles(1);
  CHECK(board.read("pio0.DBG_PADOE") == 0x60);
  board.write("pio0.SM0_PINCTRL", 1u << 29 | 1 << 26 | 5 << 5 | 6 << 10);
  board.write("pio0.SM0_CLKDIV", 125 << 16);  // 1 us
  board.write("pio0.CTRL", 1);
  std::string seen;
  for (int i = 0; i < 12; ++i) {
    board.run_ns(i == 0 ? 500 : 1000);
    seen += static_cast<char>('0' + board.level(5) + 2 * board.level(6));
  }
  CHECK(seen == "111122111122");
}

TEST_CASE("rp2040 pio: FIFOs, autopull and autopush, interrupt flags and stalls") {
  PicoBoard board;
  // 0: out x, 8; 1: mov isr, ~x; 2: push; 3: irq wait 0; wraps to 0
  board.program({0x6028, 0xA0C9, 0x8020, 0xC020});
  board.write("pio0.SM2_EXECCTRL", 3 << 12);
  board.write("pio0.SM2_SHIFTCTRL", 1 << 19 | 1 << 17 | 16u << 25);  // right, autopull at 16
  board.write("pio0.IRQ0_INTE", bit(8));
  board.write("pio0.CTRL", bit(2));
  board.run_us(2);
  CHECK((board.read("pio0.FDEBUG") & bit(24 + 2)) != 0);  // stalls without data
  board.write("pio0.TXF2", 0xFF'1234);
  board.run_us(2);
  CHECK(board.read("pio0.RXF2") == ~0x34u);
  CHECK(board.irq(7));
  CHECK(board.read("pio0.SM2_ADDR") == 3);
  board.write("pio0.IRQ", 1);
  board.run_us(2);
  CHECK(board.irq(7));
  CHECK(board.read("pio0.RXF2") == ~0x12u);
  board.write("pio0.IRQ", 1);
  board.run_us(2);
  CHECK_FALSE(board.irq(7));  // the rest of the word is dropped
  CHECK(board.read("pio0.SM2_ADDR") == 0);
  CHECK(board.read("pio0.FLEVEL") == 0);
}

TEST_CASE("rp2040 pio: a program that waits for a pin notices it after three cycles, and its own pin follows in one") {
  PicoBoard board;
  board.program({0x2089, 0xE001});  // wait 1 gpio 9; set pins, 1
  board.program({0x0002}, 2);
  board.function(5, 6);
  board.write("pio0.SM0_PINCTRL", 1 << 26 | 5 << 5);
  board.write("pio0.SM0_INSTR", 0xE081);
  board.write("pio0.CTRL", 1);
  board.run_us(3);
  CHECK(board.level(5) == 0);
  board.input("gpio", 16 + 9, 1);
  board.run_ns(5 * 8 - 1);  // three cycles, SET in the next, and its register
  CHECK(board.level(5) == 0);
  board.run_ns(2);
  CHECK(board.level(5) == 1);
}

TEST_CASE("rp2040 sio: spinlocks, the divider and the interpolators") {
  PicoBoard board;
  CHECK(board.read("sio.SPINLOCK7") == bit(7));
  CHECK(board.read("sio.SPINLOCK7") == 0);
  CHECK(board.read("sio.SPINLOCK_ST") == bit(7));
  board.write("sio.SPINLOCK7", 1);
  CHECK(board.read("sio.SPINLOCK_ST") == 0);

  board.write("sio.DIV_SDIVIDEND", static_cast<uint32_t>(-100));
  board.write("sio.DIV_SDIVISOR", 7);
  CHECK(board.read("sio.DIV_CSR") == 2);  // busy for eight cycles
  board.run_cycles(7);
  CHECK(board.read("sio.DIV_CSR") == 2);
  board.run_cycles(1);
  CHECK(board.read("sio.DIV_CSR") == 3);
  CHECK(static_cast<int32_t>(board.read("sio.DIV_REMAINDER")) == -2);
  CHECK(static_cast<int32_t>(board.read("sio.DIV_QUOTIENT")) == -14);
  CHECK(board.read("sio.DIV_CSR") == 1);
  board.write("sio.DIV_UDIVIDEND", 5);
  board.write("sio.DIV_UDIVISOR", 0);
  CHECK(board.read("sio.DIV_QUOTIENT") == ~0u);
  CHECK(board.read("sio.DIV_REMAINDER") == 5);
  board.write("sio.DIV_UDIVISOR", 2);
  board.run_cycles(5);
  board.write("sio.DIV_UDIVISOR", 1);  // starts again
  board.run_cycles(5);
  CHECK((board.read("sio.DIV_CSR") & 1) == 0);
  board.write("sio.DIV_QUOTIENT", 9);  // as an interrupt handler puts back what it found
  CHECK(board.read("sio.DIV_CSR") == 3);
  CHECK(board.read("sio.DIV_QUOTIENT") == 9);

  // The datasheet's times table, and a texture's address from two coordinates.
  board.write("sio.INTERP0_ACCUM0", 0);
  board.write("sio.INTERP0_BASE0", 9);
  board.write("sio.INTERP0_CTRL_LANE0", 31 << 10);
  for (uint32_t i = 1; i <= 5; ++i) CHECK(board.read("sio.INTERP0_POP_LANE0") == 9 * i);
  board.write("sio.INTERP1_CTRL_LANE0", 16 | 0 << 5 | 7 << 10);
  board.write("sio.INTERP1_CTRL_LANE1", 8 | 8 << 5 | 15 << 10);
  board.write("sio.INTERP1_ACCUM0", 0x0012'8000);
  board.write("sio.INTERP1_ACCUM1", 0x0034'8000);
  board.write("sio.INTERP1_BASE2", 0x1000);
  CHECK(board.read("sio.INTERP1_PEEK_FULL") == 0x1000 + 0x12 + 0x3400);
  // Blending a quarter of the way.
  board.write("sio.INTERP0_CTRL_LANE0", bit(21));
  board.write("sio.INTERP0_CTRL_LANE1", 7 << 10);
  board.write("sio.INTERP0_BASE0", 100);
  board.write("sio.INTERP0_BASE1", 200);
  board.write("sio.INTERP0_ACCUM1", 64);
  CHECK(board.read("sio.INTERP0_PEEK_LANE1") == 125);
}

TEST_CASE("rp2040 i2c: a master writes, starts again and reads, and a refused address aborts") {
  PicoBoard board;
  Frame written;
  // A part at 0x42 that counts up in what it gives.
  board.answer("i2c0", [&, next = uint8_t{0x80}](const Frame& request) mutable -> std::vector<Frame> {
    Frame reply{request[0], request[1], request[2], COSTAR_I2C_ACK};
    if (request[1] != 0x42) return reply[3] = COSTAR_I2C_NACK_ADDRESS, std::vector<Frame>{reply};
    for (size_t at = COSTAR_I2C_REQUEST_HEADER; at < request.size();) {
      const size_t length = static_cast<size_t>(request[at + 1] << 8 | request[at + 2]);
      const bool reads = (request[at] & COSTAR_I2C_MSG_READ) != 0;
      at += COSTAR_I2C_MESSAGE_HEADER;
      if (reads) {
        for (size_t i = 0; i < length; ++i) reply.push_back(next++);
      } else {
        written.insert(written.end(), request.begin() + static_cast<long>(at),
                       request.begin() + static_cast<long>(at + length));
        at += length;
      }
    }
    return {reply};
  });
  board.write("i2c0.IC_ENABLE", 0);
  board.write("i2c0.IC_CON", 0x165);  // a master, fast, restarts, TX_EMPTY when done
  board.write("i2c0.IC_FS_SCL_HCNT", 125);
  board.write("i2c0.IC_FS_SCL_LCNT", 187);
  board.write("i2c0.IC_TAR", 0x42);
  board.write("i2c0.IC_ENABLE", 1);
  const Time start = board.now();
  board.write("i2c0.IC_DATA_CMD", 0x5A);
  board.write("i2c0.IC_DATA_CMD", bit(8) | bit(10));
  board.write("i2c0.IC_DATA_CMD", bit(8) | bit(9));
  board.wait("i2c0.IC_RAW_INTR_STAT", bit(9), bit(9));
  CHECK(board.now() - start == doctest::Approx(47 * 2'500).epsilon(0.1));  // five bytes at 400 kHz
  CHECK(written == Frame{0x5A});
  CHECK(board.read("i2c0.IC_RXFLR") == 2);
  CHECK(board.read("i2c0.IC_DATA_CMD") == 0x80);
  CHECK(board.read("i2c0.IC_DATA_CMD") == 0x81);
  board.read("i2c0.IC_CLR_INTR");
  board.write("i2c0.IC_ENABLE", 0);
  board.write("i2c0.IC_TAR", 0x43);
  board.write("i2c0.IC_ENABLE", 1);
  board.write("i2c0.IC_INTR_MASK", bit(6));
  board.write("i2c0.IC_DATA_CMD", 0x5A | bit(9));
  board.run_us(50);
  CHECK(board.irq(23));
  CHECK((board.read("i2c0.IC_TX_ABRT_SOURCE") & 1) != 0);
  board.read("i2c0.IC_CLR_TX_ABRT");
  CHECK_FALSE(board.irq(23));
}

TEST_CASE("rp2040 i2c: a master leaves another one's request for its own address unacknowledged") {
  PicoBoard board;
  board.write("i2c0.IC_SAR", 0x54);
  board.write("i2c0.IC_CON", 0x63);  // a master only
  board.write("i2c0.IC_ENABLE", 1);
  board.receive("i2c0", {0, 0x54, 7, COSTAR_I2C_MSG_HOLD, 0, 0});
  REQUIRE(board.sent("i2c0").size() == 1);
  CHECK(board.sent("i2c0")[0].frame == Frame{0, 0x54, 7, COSTAR_I2C_NACK_ADDRESS});
}

TEST_CASE("rp2040: what has no model stops the machine with a message") {
  PicoBoard usb;
  usb.write(0x5011'0040, 1);
  CHECK(usb.unsupported("usb"));
  PicoBoard nmi;
  nmi.write("syscfg.PROC0_NMI_MASK", 1);
  CHECK(nmi.unsupported("NMI"));
}

TEST_CASE("rp2040 usb: firmware may power it down, but not turn it on") {
  PicoBoard board;
  board.write("usb.SIE_CTRL", bit(18));
  CHECK(board.read("usb.SIE_CTRL") == bit(18));
  CHECK_FALSE(board.system().stopped());
  board.write("usb.MAIN_CTRL", 1);
  CHECK(board.unsupported("usb"));
}

TEST_CASE("rp2040: a part's time starts when RESETS lets it go, with the clocks there are then") {
  PicoBoard board;
  board.write("resets.RESET", bit(21));
  board.write("watchdog.TICK", 1u << 9 | 1);
  board.run_us(100);
  board.write("resets.RESET", 0);
  CHECK(board.read("timer.TIMERAWL") == 0);
  board.run_us(100);
  CHECK(board.read("timer.TIMERAWL") > 0);
}

// ── The PIO's time ────────────────────────────────────────────────────

TEST_CASE("rp2040 pio: a countdown has come as far as its cycles, whoever looks") {
  PicoBoard board;
  board.program({0x0040, 0x0001, 0xC000, 0x0003});  // jmp x-- 0; jmp 1; irq 0; jmp 3
  board.write("pio0.SM0_INSTR", 0xE03F);            // set x, 31
  board.write("pio0.SM1_INSTR", 0x0002);
  board.write("pio0.CTRL", 3);
  const auto x = [&] {
    board.write("pio0.SM0_INSTR", 0xA0C1);  // mov isr, x
    board.write("pio0.SM0_INSTR", 0x8020);  // push
    return board.read("pio0.RXF0");
  };
  board.run_cycles(1);
  CHECK(board.read("pio0.IRQ") == 1);
  CHECK(x() == 30);
  board.run_cycles(1);
  CHECK(x() == 29);
  board.run_cycles(20);
  CHECK(x() == 9);
  board.run_cycles(9);
  CHECK(board.read("pio0.SM0_ADDR") == 0);
  CHECK(x() == 0);
  board.run_cycles(1);
  CHECK(board.read("pio0.SM0_ADDR") == 1);
}

TEST_CASE("rp2040 pio: autopull fills the OSR while another instruction stalls") {
  PicoBoard board;
  board.program({0x2089, 0x0001});  // wait 1 gpio 9; jmp 1
  board.write("pio0.SM0_SHIFTCTRL", 1 << 17);
  board.write("pio0.CTRL", 1);
  board.run_us(1);
  for (uint32_t i = 0; i < 5; ++i) {
    board.write("pio0.TXF0", i);
    board.run_cycles(2);
  }
  CHECK(board.read("pio0.FLEVEL") == 4);
  CHECK((board.read("pio0.FDEBUG") & bit(16)) == 0);  // no word was lost
  CHECK(board.read("pio0.SM0_ADDR") == 0);
}

TEST_CASE("rp2040 pio: SMn_INSTR has no delay, and leaves the program's cycles as they are") {
  PicoBoard board;
  board.program(std::vector<uint32_t>(32, 0xA042));  // nop
  board.write("pio0.SM0_CLKDIV", 4 << 16);
  board.write("pio0.CTRL", 1);
  board.run_cycles(40);
  const uint32_t before = board.read("pio0.SM0_ADDR");
  board.write("pio0.SM0_INSTR", 0xBF42);  // nop [31]
  board.run_cycles(40);
  CHECK(board.read("pio0.SM0_ADDR") == before + 10);
  // One that EXEC starts has its delay.
  board.write("pio0.SM0_INSTR", 0xE03F);  // set x, 31
  board.write("pio0.SM0_INSTR", 0xA0C1);
  board.write("pio0.INSTR_MEM31", 0xA0C1);
  PicoBoard other;
  other.program({0xA0E1, 0x60F0, 0xA042});  // mov osr, x; out exec, 16; nop
  other.write("pio0.SM0_SHIFTCTRL", 1 << 19);
  other.write("pio0.SM0_EXECCTRL", 2 << 7 | 2 << 12);
  other.write("pio0.SM0_INSTR", 0xE02A);  // set x, 10: a jump to 10
  other.write("pio0.CTRL", 1);
  other.run_cycles(3);
  CHECK(other.read("pio0.SM0_ADDR") == 10);
}

TEST_CASE("rp2040 pio: a machine that was off for a while is still in step with the others") {
  PicoBoard board;
  board.program(std::vector<uint32_t>(32, 0xA042));
  for (const char* const reg : {"pio0.SM0_CLKDIV", "pio0.SM1_CLKDIV"}) board.write(reg, 4 << 16 | 0x80 << 8);  // 4.5
  board.write("pio0.CTRL", 0xF03);
  board.run_cycles(20);
  board.write("pio0.CTRL", 1);
  board.run_cycles(6);
  board.write("pio0.CTRL", 3);
  uint32_t first = board.read("pio0.SM0_ADDR"), second = board.read("pio0.SM1_ADDR");
  for (int i = 0; i < 40; ++i) {
    CAPTURE(i);
    board.run_cycles(1);
    const uint32_t now_first = board.read("pio0.SM0_ADDR"), now_second = board.read("pio0.SM1_ADDR");
    CHECK((now_first != first) == (now_second != second));
    first = now_first, second = now_second;
  }
}

TEST_CASE("rp2040 pio: what is left of a delay waits while the machine is off") {
  PicoBoard board;
  board.program({0xA942, 0xA042, 0xA042});  // nop [9]; nop; nop
  board.write("pio0.CTRL", 1);
  board.run_cycles(4);
  CHECK(board.read("pio0.SM0_ADDR") == 1);
  board.write("pio0.CTRL", 0);
  board.run_cycles(100);
  board.write("pio0.CTRL", 1);
  board.run_cycles(6);
  CHECK(board.read("pio0.SM0_ADDR") == 1);
  board.run_cycles(1);
  CHECK(board.read("pio0.SM0_ADDR") == 2);
}

TEST_CASE("rp2040 pio: a snapshot in any cycle goes on the same") {
  // mov exec, x (which waits for GPIO 9); in y, 8 side 1: into a FIFO of eight words, until it is full
  check_snapshots(140, 3, [](PicoBoard& board, unsigned step) {
    if (step == 0) {
      board.program({0xA081, 0x5048});
      board.function(5, 6);
      board.write("pio0.SM0_EXECCTRL", 1 << 12);
      board.write("pio0.TXF0", 0x2089);
      board.write("pio0.SM0_INSTR", 0x80A0);  // pull
      board.write("pio0.SM0_INSTR", 0xA027);  // mov x, osr
      board.write("pio0.SM0_SHIFTCTRL", 1u << 31 | 8 << 20 | 1 << 16);
      board.write("pio0.SM0_PINCTRL", 1u << 29 | 5 << 10);
      board.write("pio0.SM0_CLKDIV", 1 << 16 | 0x40 << 8);
      board.write("pio0.SM0_INSTR", 0xE040 | 21);  // set y, 21
      board.write("pio0.CTRL", 1);
    }
    if (step == 1) board.write("pio0.SM0_INSTR", 0x2089);  // stalls, too
    if (step == 40) board.input("gpio", 16 + 9, 1);
    if (step == 110) CHECK((board.read("pio0.FSTAT") & 1) != 0);
    if (step == 110) board.read("pio0.RXF0");
    board.run_cycles(1);
  });
}

// ── DMA, item by item ─────────────────────────────────────────────────

namespace {
constexpr uint32_t kCopyWords = 1 | 2 << 2 | bit(4) | bit(5) | 63 << 15;  // both addresses count up, unpaced
void start_copy(PicoBoard& board, unsigned channel, uint32_t from, uint32_t to, uint32_t count, uint32_t control) {
  const std::string name = "dma.CH" + std::to_string(channel) + "_";
  board.write(name + "READ_ADDR", from);
  board.write(name + "WRITE_ADDR", to);
  board.write(name + "TRANS_COUNT", count);
  board.write(name + "CTRL_TRIG", control | channel << 11);
}
}  // namespace

TEST_CASE("rp2040 dma: a copy has come as far as its cycles, whoever looks, stores or stops it") {
  for (const uint32_t swap : {0u, bit(22)}) {
    PicoBoard board;
    const uint32_t from = kRam, to = kRam + 0x400;
    for (uint32_t i = 0; i < 64; ++i) board.write(from + 4 * i, 0x0101'0101 * (i + 1));
    start_copy(board, 0, from, to, 64, kCopyWords | swap);
    board.run_cycles(1);
    const uint32_t first = 64 - board.read("dma.CH0_TRANS_COUNT");
    CHECK(first <= 2);
    for (uint32_t done = first; done < 40; ++done) {
      CAPTURE(done);
      CHECK(board.read("dma.CH0_TRANS_COUNT") == 64 - done);
      CHECK(board.read("dma.CH0_READ_ADDR") == from + 4 * done);
      CHECK(board.read("dma.CH0_WRITE_ADDR") == to + 4 * done);
      CHECK((board.read("dma.CH0_CTRL_TRIG") & bit(24)) != 0);
      if (done > 0) CHECK(board.read(to + 4 * (done - 1)) == (done == 22 ? 0xDDDD'DDDD : 0x0101'0101 * done));
      CHECK(board.read(to + 4 * done) == 0);
      if (done == 20) board.write(from + 4 * 21, 0xDDDD'DDDD);  // a store between two items
      if (done == 20) board.write(from + 4 * 19, 0);            // and one that comes too late
      board.run_cycles(1);
    }
    CHECK(board.read(to + 4 * 19) == 0x0101'0101 * 20);
    CHECK(board.read(to + 4 * 21) == 0xDDDD'DDDD);
    board.write("dma.CHAN_ABORT", 1);
    board.run_us(1);
    CHECK(board.read("dma.CH0_TRANS_COUNT") == 24);
    CHECK(board.read(to + 4 * 40) == 0);
  }
}

TEST_CASE("rp2040 dma: a copy that nobody watches takes as long, and does the same") {
  const auto play = [](Time step) {
    PicoBoard board;
    for (uint32_t i = 0; i < 500; ++i) board.write(kRam + 4 * i, i * 0x9E37'79B9);
    board.write("dma.INTE0", 1);
    // A ring of 512 bytes from its middle on, swapped.
    start_copy(board, 0, kRam, kRam + 0x1100, 500, kCopyWords | bit(22) | 9 << 6 | bit(10));
    const Time start = board.now();
    while (!board.irq(11)) board.run_ns(step);
    CHECK(board.now() - start >= 500 * 8);
    CHECK(board.now() - start < 505 * 8 + step);
    board.run_until(start + 10'000);
    return board.system().save();
  };
  const std::vector<uint8_t> watched = play(8);
  CHECK(play(10'000) == watched);
  CHECK(play(1'000) == watched);
}

TEST_CASE("rp2040 dma: one channel of low priority goes in each round of the high ones") {
  PicoBoard board;
  constexpr uint32_t kHigh = bit(1);
  for (unsigned n = 0; n < 4; ++n) board.write("dma.CH" + std::to_string(n) + "_TRANS_COUNT", 1024);
  start_copy(board, 0, kRam, kRam + 0x1000, 1024, (kCopyWords | kHigh) & ~1u);
  start_copy(board, 1, kRam, kRam + 0x2000, 1024, kCopyWords & ~1u);
  start_copy(board, 2, kRam, kRam + 0x3000, 1024, (kCopyWords | kHigh) & ~1u);
  start_copy(board, 3, kRam, kRam + 0x4000, 1024, kCopyWords & ~1u);
  for (unsigned n = 0; n < 4; ++n) board.set("dma.CH" + std::to_string(n) + "_AL1_CTRL", 1);
  board.write("dma.MULTI_CHAN_TRIGGER", 0xF);
  board.run_cycles(600);
  const auto moved = [&](unsigned n) { return 1024 - board.read("dma.CH" + std::to_string(n) + "_TRANS_COUNT"); };
  CHECK(moved(0) == doctest::Approx(200).epsilon(0.02));
  CHECK(moved(2) == doctest::Approx(200).epsilon(0.02));
  CHECK(moved(1) == doctest::Approx(100).epsilon(0.03));
  CHECK(moved(3) == doctest::Approx(100).epsilon(0.03));
}

TEST_CASE("rp2040 dma: the sniffer sees the data as the channel's byte swap leaves it") {
  for (const bool both : {false, true}) {
    CAPTURE(both);
    PicoBoard board;
    board.write(kRam, 0x1234, 2);
    board.write("dma.SNIFF_CTRL", 1 | 0xF << 5 | (both ? bit(9) : 0));  // a sum of channel 0
    start_copy(board, 0, kRam, kRam + 0x100, 1, 1 | 1 << 2 | 63 << 15 | bit(22) | bit(23));
    board.run_us(1);
    CHECK(board.read(kRam + 0x100, 2) == 0x3412);
    CHECK(board.read("dma.SNIFF_DATA") == (both ? 0x1234 : 0x3412));
  }
}

TEST_CASE("rp2040 dma: a pacing timer counts clk_sys, whatever other clocks do and however many use it") {
  PicoBoard board;
  board.write("dma.TIMER0", 1 << 16 | 1250);  // one each 10 us
  start_copy(board, 0, kRam, kRam + 0x100, 3, (kCopyWords & ~(63u << 15)) | 59 << 15);
  start_copy(board, 1, kRam, kRam + 0x200, 3, (kCopyWords & ~(63u << 15)) | 59 << 15);
  board.run_us(5);
  board.write("clocks.CLK_ADC_CTRL", 0);
  board.run_us(6);
  CHECK(board.read("dma.CH0_TRANS_COUNT") == 2);
  CHECK(board.read("dma.CH1_TRANS_COUNT") == 2);  // each tick is for both
  board.write("clocks.CLK_SYS_DIV", 2 << 8);      // 1 us into the second interval: 9 at half the speed
  board.run_us(17);
  CHECK(board.read("dma.CH0_TRANS_COUNT") == 2);
  board.run_us(2);
  CHECK(board.read("dma.CH0_TRANS_COUNT") == 1);
}

// ── The ROM's results ─────────────────────────────────────────────────

TEST_CASE("rp2040 rom: sincos gives the sine and then the cosine, as the SDK takes them") {
  PicoBoard board;
  constexpr uint32_t kSine = 16, kSineAndCosine = 18, kDouble = 32, kOne = 0x3F80'0000, kOneHigh = 0x3FF0'0000;
  CHECK(board.rom(kSine, {0, 0xDEAD'BEEF, 7, 8}) == std::array<uint32_t, 4>{0, kOne, 7, 8});
  CHECK(board.rom(kSineAndCosine, {0, 0xDEAD'BEEF, 7, 8}) == std::array<uint32_t, 4>{0, kOne, 7, 8});
  CHECK(board.rom(kDouble + kSineAndCosine, {0, 0, 7, 8}) == std::array<uint32_t, 4>{0, 0, 0, kOneHigh});
  CHECK(board.rom(kDouble + kSine, {0, 0, 7, 8}) == std::array<uint32_t, 4>{0, 0, 7, 8});
}

TEST_CASE("rp2040 rom: at the smallest normal number, results are flushed where the ROM's routines do") {
  PicoBoard board;
  constexpr uint32_t kMultiply = 2, kFromFix = 12, kFromUfix = 14, kFromUfix64 = 26, kToOther = 31, kDouble = 32;
  constexpr uint32_t kLeast = 0x0080'0000, kSign = 0x8000'0000;
  CHECK(board.rom(kMultiply, {kLeast, 0x3F7F'FFFF, 0, 0})[0] == kLeast);
  CHECK(board.rom(kMultiply, {kLeast | kSign, 0x3F7F'FFFF, 0, 0})[0] == (kLeast | kSign));
  CHECK(board.rom(kMultiply, {kLeast, 0x3F7F'FFFE, 0, 0})[0] == 0);
  CHECK(board.rom(kMultiply, {1, 0x7F00'0000, 0, 0})[0] == 0);  // an argument below it is 0
  CHECK(board.rom(kDouble + kToOther, {0xE000'0000, 0x380F'FFFF, 0, 0})[0] == kLeast);  // 0x1.fffffep-127
  CHECK(board.rom(kDouble + kToOther, {0xC000'0000, 0x380F'FFFF, 0, 0})[0] == 0);
  CHECK(board.rom(kFromUfix, {0xFF'FFFF, 150, 0, 0})[0] == kLeast);
  CHECK(board.rom(kFromUfix, {0xFF'FFFE, 150, 0, 0})[0] == 0);
  CHECK(board.rom(kFromFix, {~0u, 200, 0, 0})[0] == 0);
  // In double precision it is flushed first.
  CHECK(board.rom(kDouble + kFromUfix64, {~0u, ~0u, 1086, 0}) == std::array<uint32_t, 4>{0, 0, 1086, 0});
  CHECK(board.rom(kDouble + kFromUfix64, {~0u, ~0u, 1085, 0})[1] == 0x0020'0000);
}

// ── What a watchdog resets ────────────────────────────────────────────

TEST_CASE("rp2040 watchdog: PSM.WDSEL chooses the chip, with or without its oscillators, or a core") {
  const auto fire = [](PicoBoard& board, uint32_t chosen) {
    board.write("uart0.UARTIBRD", 67);
    board.write("uart1.UARTIBRD", 68);
    board.write("resets.WDSEL", bit(23));  // uart1
    board.write("psm.WDSEL", chosen);
    board.write("watchdog.CTRL", bit(31));
    board.run_us(1);
  };
  PicoBoard core;
  fire(core, bit(16));
  CHECK(core.read("uart0.UARTIBRD") == 67);
  CHECK(core.read("uart1.UARTIBRD") == 0);
  CHECK(core.read("psm.DONE") == 0x1FFFF);
  CHECK(core.read("psm.WDSEL") == bit(16));
  CHECK_FALSE(core.system().stopped());
  for (const uint32_t chosen : {0x1FFFFu, 0x1FFFCu, 0x4u, 0x2u}) {  // what follows them is reset too
    CAPTURE(chosen);
    PicoBoard chip;
    fire(chip, chosen);
    CHECK(chip.read("resets.RESET") == 0x1FFFFFF);
    CHECK(chip.read("psm.WDSEL") == 0);
    const bool keeps_crystal = (chosen & 3) == 0;
    CHECK(((chip.read("xosc.STATUS") & bit(31)) != 0) == keeps_crystal);
    CHECK((chip.read("xosc.CTRL") == 0xFABAA0) == keeps_crystal);
    chip.write("watchdog.CTRL", bit(31));  // now for RESETS.WDSEL, which is 0
    chip.run_us(1);
    CHECK(((chip.read("xosc.STATUS") & bit(31)) != 0) == keeps_crystal);
    chip.system().hold_in_reset(true);
    chip.system().hold_in_reset(false);
    CHECK(chip.read("xosc.STATUS") == 0);
  }
  PicoBoard other;
  fire(other, bit(12));
  CHECK(other.unsupported("WDSEL"));
}

// ── What PSM turns off ────────────────────────────────────────────────

namespace {
constexpr uint32_t kSioStage = bit(14), kProc0Stage = bit(15), kProc1Stage = bit(16), kAllStages = 0x1FFFF;
}

TEST_CASE("rp2040 psm: firmware resets SIO and core 1 from core 0, as embassy-rp does before main()") {
  PicoBoard board;
  const auto resets = [&](unsigned core) { return dynamic_cast<SleepingCore&>(board.system().core(core)).resets; };
  board.write("uart0.UARTIBRD", 67);
  board.function(2, 5);
  CHECK(board.read("sio.SPINLOCK31") == bit(31));  // a critical section that a reset cut short
  board.write("sio.GPIO_OUT", bit(2));
  board.write("sio.GPIO_OE", bit(2));
  board.write("sio.GPIO_HI_OUT", 1);
  board.write("sio.DIV_UDIVIDEND", 100);
  board.write("sio.DIV_UDIVISOR", 7);
  board.write("sio.INTERP0_BASE0", 9);
  board.write("sio.INTERP1_CTRL_LANE0", bit(15));
  for (int i = 0; i < 9; ++i) board.write("sio.FIFO_WR", 5);  // one too many
  CHECK((board.read("sio.FIFO_ST") & 6) == 4);
  CHECK(board.irq(15, 0));
  CHECK(board.irq(16, 1));
  CHECK(board.level(2) == 1);
  const unsigned first = resets(0), second = resets(1);

  board.write("psm.FRCE_ON", kProc0Stage);
  CHECK(board.read("psm.DONE") == kAllStages);
  board.write("psm.FRCE_OFF", kSioStage | kProc1Stage);
  CHECK(board.read("psm.FRCE_OFF") == (kSioStage | kProc1Stage));
  CHECK(board.read("psm.DONE") == (kAllStages & ~(kSioStage | kProc1Stage)));
  CHECK_FALSE(board.system().in_reset(0));
  CHECK(board.system().in_reset(1));
  CHECK((board.output("gpio", 1) & bit(2)) == 0);  // the pin is let go at once
  CHECK_FALSE(board.irq(15, 0));
  CHECK(board.warnings("sio") == 0);
  board.write("sio.GPIO_OE", bit(2));  // lost, and a bug
  CHECK(board.warnings("sio") == 1);

  board.write("psm.FRCE_OFF", 0);
  CHECK(board.read("psm.DONE") == kAllStages);
  board.write("psm.FRCE_ON", 0);
  CHECK(board.read("psm.DONE") == kAllStages);
  CHECK_FALSE(board.system().in_reset(0));
  CHECK_FALSE(board.system().in_reset(1));
  CHECK(resets(0) == first);
  CHECK(resets(1) == second + 1);
  CHECK_FALSE(board.irq(16, 1));

  for (const char* const name : {"SPINLOCK_ST", "GPIO_OUT", "GPIO_OE", "GPIO_HI_OUT", "DIV_UDIVIDEND", "DIV_UDIVISOR",
                                 "DIV_QUOTIENT", "INTERP0_BASE0", "INTERP1_CTRL_LANE0"}) {
    CAPTURE(name);
    CHECK(board.read(std::string("sio.") + name) == 0);
  }
  CHECK(board.read("sio.FIFO_ST") == 2);
  CHECK(board.read("sio.DIV_CSR") == 1);
  CHECK(board.read("sio.SPINLOCK31") == bit(31));
  CHECK(board.read("uart0.UARTIBRD") == 67);  // nothing else was reset
  CHECK(board.read("gpio.GPIO2_CTRL") == 5);
  CHECK_FALSE(board.system().stopped());
}

TEST_CASE("rp2040 psm: a stage follows the one before it into reset, unless it is forced on") {
  struct Case {
    uint32_t on, off, in_reset;
  };
  for (const Case& it : {
           Case{0, kSioStage, kSioStage | kProc0Stage | kProc1Stage},
           Case{0, kProc0Stage, kProc0Stage | kProc1Stage},
           Case{0, kProc1Stage, kProc1Stage},
           Case{kProc0Stage, kSioStage, kSioStage},  // core 1 follows core 0, which runs
           Case{kProc1Stage, kSioStage, kSioStage | kProc0Stage},
           Case{kProc1Stage, kProc0Stage, kProc0Stage},
           Case{kAllStages, kSioStage | kProc1Stage, kSioStage | kProc1Stage},  // off wins
           Case{kAllStages, 0, 0},
       }) {
    CAPTURE(it.on);
    CAPTURE(it.off);
    PicoBoard board;
    const auto check = [&](uint32_t in_reset) {
      CHECK(board.read("psm.DONE") == (kAllStages & ~in_reset));
      CHECK(board.system().in_reset(0) == ((in_reset & kProc0Stage) != 0));
      CHECK(board.system().in_reset(1) == ((in_reset & kProc1Stage) != 0));
    };
    board.write("psm.FRCE_ON", it.on);
    check(0);
    board.write(board.address("psm.FRCE_OFF") + kSet, it.off);
    check(it.in_reset);
    board.write(board.address("psm.FRCE_OFF") + kClear, it.off);
    check(0);
  }

  PicoBoard board;  // FRCE_ON is let go too early
  board.write("psm.FRCE_ON", kProc0Stage);
  board.write("psm.FRCE_OFF", kSioStage);
  CHECK_FALSE(board.system().in_reset(0));
  board.write("psm.FRCE_ON", 0);
  CHECK(board.system().in_reset(0));
  CHECK(board.system().in_reset(1));
  // A watchdog that resets core 1 doesn't start it while the chain holds it.
  board.write("psm.WDSEL", kProc1Stage);
  board.write("watchdog.CTRL", bit(31));
  CHECK(board.system().in_reset(1));
  CHECK_FALSE(board.system().stopped());
}

TEST_CASE("rp2040 psm: turning anything before SIO off isn't supported") {
  for (unsigned stage = 0; stage < 14; ++stage) {
    CAPTURE(stage);
    PicoBoard board;
    board.write("psm.FRCE_ON", kAllStages);
    board.write("psm.FRCE_OFF", bit(stage) | kProc1Stage);
    CHECK(board.unsupported("FRCE_OFF"));
    CHECK_FALSE(board.system().in_reset(1));
  }
}

// ── Peripherals ───────────────────────────────────────────────────────

TEST_CASE("rp2040 pwm: a gate that is high already counts from the start") {
  for (const bool function_first : {true, false}) {
    CAPTURE(function_first);
    PicoBoard board;
    board.input("gpio", 16 + 1, 1);
    if (function_first) board.function(1, 4);  // slice 0's B
    board.write("pwm.CH0_CSR", 1 | 1 << 4);
    if (!function_first) board.function(1, 4);
    board.run_us(1);
    CHECK(board.read("pwm.CH0_CTR") == doctest::Approx(125).epsilon(0.02));
    board.input("gpio", 16 + 1, 0);
    const uint32_t stopped = board.read("pwm.CH0_CTR");
    board.run_us(1);
    CHECK(board.read("pwm.CH0_CTR") == stopped);
  }
  PicoBoard edges;  // a level isn't one
  edges.input("gpio", 16 + 1, 1);
  edges.function(1, 4);
  edges.write("pwm.CH0_CSR", 1 | 2 << 4);
  edges.run_us(1);
  CHECK(edges.read("pwm.CH0_CTR") == 0);
}

namespace {
void set_up_ssi(PicoBoard& board) {
  board.write("ssi.SSIENR", 0);
  board.write("ssi.CTRLR0", 7 << 16);  // eight bits, both ways
  board.write("ssi.BAUDR", 4);
  board.write("ssi.SER", 0);
  board.write("ssi.SSIENR", 1);
}
}  // namespace

TEST_CASE("rp2040 ssi: frames wait for a slave to be selected") {
  PicoBoard board;
  set_up_ssi(board);
  board.write("ssi.DR0", 0x9F);
  board.write("ssi.DR0", 0);
  board.run_us(2);
  CHECK(board.read("ssi.TXFLR") == 2);
  CHECK(board.read("ssi.RXFLR") == 0);
  CHECK((board.read("ssi.SR") & 1) == 0);
  board.write("ssi.SER", 1);
  board.run_us(2);
  CHECK(board.read("ssi.TXFLR") == 0);
  CHECK(board.read("ssi.RXFLR") == 2);
  board.read("ssi.DR0");
  CHECK(board.read("ssi.DR0") == 0xEF);  // the part's manufacturer
}

TEST_CASE("rp2040 ssi: a snapshot at any moment of a flash command goes on the same") {
  constexpr unsigned kProgrammed = 60;
  const auto step = [](PicoBoard& board, unsigned n) {
    if (n == 0) {
      set_up_ssi(board);
      board.write("ssi.SER", 1);
      board.write("ssi.DR0", 0x06);  // write enable
    }
    if (n == 10) {
      for (const uint32_t byte : {0x02, 0x00, 0x10, 0x00, 0xA5}) board.write("ssi.DR0", byte);
    }
    if (n >= kProgrammed && n % 10 == 0) board.write("ssi.DR0", 0x05), board.write("ssi.DR0", 0);  // status
    board.run_ns(n < kProgrammed ? 64 : 50'000);
    if (n >= kProgrammed) {
      while (board.read("ssi.RXFLR") != 0) board.read("ssi.DR0");
    }
  };
  check_snapshots(100, 7, step);
  PicoBoard board;
  for (unsigned n = 0; n < 100; ++n) step(board, n);
  CHECK(board.read(0x1000'1000, 1) == 0xA5);
}

TEST_CASE("rp2040 timer: a snapshot between the halves of a read keeps the latch, over the low half's end") {
  check_snapshots(6, 1, [](PicoBoard& board, unsigned step) {
    switch (step) {
      case 0:
        board.write("timer.TIMELW", 0xFFFF'FFF0);
        board.write("timer.TIMEHW", 7);
        board.write("timer.INTE", 1);
        board.write("timer.ALARM0", 2);
        break;
      case 1: board.run_ns(15'100); break;
      case 2: CHECK(board.read("timer.TIMELR") == 0xFFFF'FFFF); break;
      case 3: board.run_us(5); break;
      case 4: CHECK(board.read("timer.TIMEHR") == 7); break;
      default:
        CHECK(board.read("timer.TIMERAWH") == 8);
        CHECK(board.read("timer.INTS") == 1);
        CHECK(board.read("timer.TIMELR") == 4);
        CHECK(board.read("timer.TIMEHR") == 8);
    }
  });
}

TEST_CASE("rp2040 i2c: a slave's bytes that the master doesn't take are flushed") {
  const auto listen = [](PicoBoard& board) {
    board.write("i2c0.IC_SAR", 0x54);
    board.write("i2c0.IC_CON", 0);  // a slave
    board.write("i2c0.IC_ENABLE", 1);
  };
  const auto cause = [](PicoBoard& board) { return board.read("i2c0.IC_TX_ABRT_SOURCE"); };
  const auto raw = [](PicoBoard& board, unsigned n) { return board.read("i2c0.IC_RAW_INTR_STAT") >> n & 1; };
  constexpr uint32_t kFlushed = bit(13);
  constexpr uint8_t kReads = COSTAR_I2C_MSG_READ, kStops = COSTAR_I2C_MSG_STOP, kHolds = COSTAR_I2C_MSG_HOLD;
  {
    PicoBoard board;
    listen(board);
    board.receive("i2c0", {0, 0x54, 1, static_cast<uint8_t>(kReads | kStops), 0, 1});
    board.run_us(150);
    CHECK(raw(board, 5) == 1);  // RD_REQ
    board.write("i2c0.IC_DATA_CMD", 0x65);
    board.write("i2c0.IC_DATA_CMD", 0x66);
    board.run_us(150);
    REQUIRE(board.sent("i2c0").size() == 1);
    CHECK(board.sent("i2c0")[0].frame == Frame{0, 0x54, 1, COSTAR_I2C_ACK, 0x65});
    CHECK(raw(board, 7) == 1);  // RX_DONE
    CHECK(raw(board, 6) == 1);  // TX_ABRT
    CHECK(cause(board) == (kFlushed | 1u << 23));
    board.write("i2c0.IC_DATA_CMD", 0x67);
    CHECK(board.read("i2c0.IC_TXFLR") == 0);  // until the abort is cleared
    board.read("i2c0.IC_CLR_TX_ABRT");
    CHECK(cause(board) == 0);
    board.write("i2c0.IC_DATA_CMD", 0x68);
    CHECK(board.read("i2c0.IC_TXFLR") == 1);
    // That is stale when the next read begins.
    board.receive("i2c0", {0, 0x54, 2, static_cast<uint8_t>(kReads | kStops), 0, 1});
    board.run_us(250);
    CHECK(board.sent("i2c0").size() == 1);
    CHECK(raw(board, 6) == 1);
    CHECK(cause(board) == (kFlushed | 1u << 23));
    board.read("i2c0.IC_CLR_INTR");
    board.write("i2c0.IC_DATA_CMD", 0x69);
    board.run_us(150);
    REQUIRE(board.sent("i2c0").size() == 2);
    CHECK(board.sent("i2c0")[1].frame == Frame{0, 0x54, 2, COSTAR_I2C_ACK, 0x69});
    CHECK(raw(board, 6) == 0);
  }
  {  // One byte in each request: which was the last shows when it stops.
    PicoBoard board;
    listen(board);
    board.receive("i2c0", {0, 0x54, 1, static_cast<uint8_t>(kReads | kHolds), 0, 1});
    board.run_us(150);
    board.write("i2c0.IC_DATA_CMD", 0x65);
    board.write("i2c0.IC_DATA_CMD", 0x66);
    board.write("i2c0.IC_DATA_CMD", 0x67);
    board.run_us(150);
    CHECK(raw(board, 7) == 0);
    board.receive("i2c0", {0, 0x54, 2, static_cast<uint8_t>(kReads | kHolds), 0, 1});
    board.run_us(150);
    REQUIRE(board.sent("i2c0").size() == 2);
    CHECK(board.sent("i2c0")[1].frame.back() == 0x66);
    CHECK(raw(board, 6) == 0);
    CHECK(board.read("i2c0.IC_TXFLR") == 1);
    board.receive("i2c0", {0, 0x54, 3, kStops, 0, 0});
    board.run_us(50);
    CHECK(raw(board, 7) == 1);
    CHECK(raw(board, 6) == 1);
    CHECK(board.read("i2c0.IC_TXFLR") == 0);
  }
  {  // A command to read is a master's.
    PicoBoard board;
    listen(board);
    board.receive("i2c0", {0, 0x54, 1, static_cast<uint8_t>(kReads | kStops), 0, 1});
    board.run_us(150);
    board.write("i2c0.IC_DATA_CMD", bit(8));
    CHECK(raw(board, 6) == 1);
    CHECK((cause(board) & bit(15)) != 0);
    CHECK(board.sent("i2c0").empty());
  }
}

TEST_CASE("rp2040 i2c: a slave that is turned off or reset, or that the master gives up on, lets go of the bus") {
  constexpr uint8_t kReads = COSTAR_I2C_MSG_READ, kStops = COSTAR_I2C_MSG_STOP, kHolds = COSTAR_I2C_MSG_HOLD;
  enum How { TurnedOff, Reset, ChipReset, GivenUp };
  for (const How how : {TurnedOff, Reset, ChipReset, GivenUp}) {
    for (const bool reads : {true, false}) {
      CAPTURE(static_cast<int>(how));
      CAPTURE(reads);
      PicoBoard board;
      const auto listen = [&] {
        board.write("i2c0.IC_SAR", 0x54);
        board.write("i2c0.IC_CON", bit(9));  // a slave, which stretches the clock while its FIFO is full
        board.write("i2c0.IC_ENABLE", 1);
      };
      listen();
      if (!reads) {
        Frame fills{0, 0x54, 1, kHolds, 0, 16};
        fills.resize(fills.size() + 16);
        board.receive("i2c0", fills);
        board.run_us(1'700);
        board.receive("i2c0", {0, 0x54, 2, kHolds, 0, 1, 7});
      } else {
        board.receive("i2c0", {0, 0x54, 1, kHolds | kReads, 0, 0});
        board.run_us(150);
        board.receive("i2c0", {0, 0x54, 2, kHolds | kReads, 0, 2});
      }
      board.run_us(500);
      REQUIRE(board.sent("i2c0").size() == 1);  // the clock is stretched
      if (how == TurnedOff) board.write("i2c0.IC_ENABLE", 0);
      if (how == Reset) board.write("resets.RESET", bit(3));
      if (how == ChipReset) board.system().hold_in_reset(true);
      if (how == GivenUp) board.receive("i2c0", {0, 0x54, 3, kStops, 0, 0});
      if (how == GivenUp) {
        CHECK(board.sent("i2c0").size() == 1);
        CHECK((board.read("i2c0.IC_RAW_INTR_STAT") & bit(9)) != 0);  // STOP_DET
        CHECK((board.read("i2c0.IC_STATUS") & bit(6)) == 0);
        if (!reads) continue;
        board.receive("i2c0", {0, 0x54, 4, kHolds | kReads, 0, 0});  // it answers again
        board.run_us(150);
        REQUIRE(board.sent("i2c0").size() == 2);
        CHECK(board.sent("i2c0")[1].frame == Frame{0, 0x54, 4, COSTAR_I2C_ACK});
      } else {
        REQUIRE(board.sent("i2c0").size() == 2);  // and nothing but the answer: a slave sends no stop
        CHECK(board.sent("i2c0")[1].frame == (reads ? Frame{0, 0x54, 2, COSTAR_I2C_ACK, 0xFF, 0xFF}
                                                    : Frame{0, 0x54, 2, COSTAR_I2C_NACK_DATA}));
      }
    }
  }
}

TEST_CASE("rp2040 i2c: a master keeps the bus between two bytes while IC_ENABLE is off, and lets go in the middle of one") {
  constexpr uint8_t kReads = COSTAR_I2C_MSG_READ, kStops = COSTAR_I2C_MSG_STOP, kHolds = COSTAR_I2C_MSG_HOLD,
                    kRestarts = COSTAR_I2C_MSG_RESTART;
  constexpr uint32_t kStop = bit(9), kRestart = bit(10), kRead = bit(8);
  const auto start = [](PicoBoard& board) {
    board.answer("i2c0", [](const Frame& f) {
      Frame reply{f[0], f[1], f[2], COSTAR_I2C_ACK};
      if ((f[3] & kReads) != 0 && f[5] != 0) reply.push_back(0x77);
      return std::vector<Frame>{reply};
    });
  };
  const auto call = [](PicoBoard& board, std::initializer_list<uint32_t> commands) {  // of the SDK
    board.write("i2c0.IC_ENABLE", 0);
    board.write("i2c0.IC_TAR", 0x50);
    board.write("i2c0.IC_ENABLE", 1);
    for (const uint32_t command : commands) board.write("i2c0.IC_DATA_CMD", command);
    board.run_us(400);
  };
  // What went over the bus: flags, and the bytes of each request.
  const auto wire = [](PicoBoard& board) {
    std::string all;
    for (const auto& sent : board.sent("i2c0")) {
      all += (sent.frame[3] & kStops) != 0 ? "P " : sent.frame[5] == 0 ? (sent.frame[3] & kRestarts) != 0 ? "R " : "S "
             : (sent.frame[3] & kReads) != 0 ? "r " : std::format("{:x} ", sent.frame[6]);
      CHECK(((sent.frame[3] & kHolds) != 0) == ((sent.frame[3] & kStops) == 0));
    }
    return all;
  };
  {  // two bursts, and then a register's address and its value
    PicoBoard board;
    start(board);
    call(board, {1, 2});
    CHECK((board.read("i2c0.IC_STATUS") & bit(5)) != 0);
    call(board, {3});
    call(board, {kRestart | 4});
    call(board, {kRestart | kRead | kStop});
    CHECK(wire(board) == "S 1 2 3 R 4 R r P ");
    CHECK(board.read("i2c0.IC_DATA_CMD") % 256 == 0x77);
    CHECK((board.read("i2c0.IC_STATUS") & bit(5)) == 0);
  }
  {  // from a snapshot while it is off
    PicoBoard board;
    start(board);
    call(board, {1});
    board.write("i2c0.IC_ENABLE", 0);
    PicoBoard other(TestBoard::Change{}, false);
    start(other);
    other.system().restore(board.system().save());
    call(other, {2 | kStop});
    CHECK(wire(other) == "2 P ");
  }
  // What ends it: a reset, a slave's role, and firmware that gives up a byte.
  enum How { Reset, OffAndReset, ChipReset, BecomesSlave, InTheMiddle, Unanswered, ByAbort };
  for (const How how : {Reset, OffAndReset, ChipReset, BecomesSlave, InTheMiddle, Unanswered, ByAbort}) {
    CAPTURE(static_cast<int>(how));
    PicoBoard board;
    start(board);
    call(board, {1});
    if (how == Unanswered) board.answer("i2c0", [](const Frame&) { return std::vector<Frame>{}; });
    if (how == InTheMiddle || how == Unanswered) board.write("i2c0.IC_DATA_CMD", 2);
    if (how == InTheMiddle) board.run_ns(1000);
    if (how == Unanswered) board.run_us(5000);
    if (how != Reset && how != ByAbort) board.write("i2c0.IC_ENABLE", 0);
    if (how == Reset || how == OffAndReset) board.write("resets.RESET", bit(3));
    if (how == ChipReset) board.system().hold_in_reset(true);
    if (how == BecomesSlave) board.write("i2c0.IC_CON", bit(9));
    if (how == ByAbort) board.write("i2c0.IC_ENABLE", 3), board.run_us(50);
    CHECK(wire(board) == (how == InTheMiddle || how == Unanswered ? "S 1 2 P " : "S 1 P "));
    if (how == InTheMiddle || how == Unanswered || how == ByAbort) {
      start(board);
      call(board, {3 | kStop});
      CHECK(wire(board).ends_with(" P S 3 P "));
    }
  }
}

TEST_CASE("rp2040 i2c: a master that is reset ends its transaction, and a slave has none to end") {
  PicoBoard master;
  master.answer("i2c0", [](const Frame& f) { return std::vector<Frame>{{f[0], f[1], f[2], COSTAR_I2C_ACK}}; });
  master.write("i2c0.IC_ENABLE", 1);
  master.write("i2c0.IC_DATA_CMD", 1);
  master.run_us(100);
  master.write("resets.RESET", bit(3));
  CHECK((master.sent("i2c0").back().frame[3] & COSTAR_I2C_MSG_STOP) != 0);

  PicoBoard slave;
  slave.write("i2c0.IC_SAR", 0x54);
  slave.write("i2c0.IC_CON", 0);
  slave.write("i2c0.IC_ENABLE", 1);
  slave.receive("i2c0", {0, 0x54, 1, COSTAR_I2C_MSG_HOLD, 0, 0});
  slave.run_us(150);
  slave.write("resets.RESET", bit(3));
  slave.write("resets.RESET", 0);
  CHECK(slave.sent("i2c0").size() == 1);
}

namespace {
struct UartBreaks : PicoBoard {
  UartBreaks(uint32_t line = 0x70) : line_(line) {
    write("uart0.UARTIBRD", 67);
    write("uart0.UARTFBRD", 52);  // 115200 baud: a bit takes 8.68 us
    write("uart0.UARTLCR_H", line);
    write("uart0.UARTCR", 0x301);
  }
  // uart_set_break(): the UART is off while UARTLCR_H changes.
  void set_break(bool on) {
    write(address("uart0.UARTCR") + kClear, 0x301);
    run_us(15'000'000 / 115'200 + 1);
    write("uart0.UARTLCR_H", line_ | (on ? 1 : 0));
    write("uart0.UARTCR", 0x301);
  }
  void low_for(Time ns) {
    write("uart0.UARTLCR_H", line_ | 1);
    run_ns(ns);
    write("uart0.UARTLCR_H", line_);
  }
  uint32_t line_;
};
constexpr uint32_t break_of(uint32_t bits) { return COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(bits); }
}  // namespace

TEST_CASE("rp2040 uart: a reset of the chip ends a break") {
  UartBreaks board;
  board.write("uart0.UARTLCR_H", 0x71);
  board.run_us(45);  // five bits
  board.system().hold_in_reset(true);
  REQUIRE(board.sent("uart0").size() == 1);
  CHECK(board.sent("uart0")[0].frame == Frame{0xF0});  // a start bit, and four of data
}

TEST_CASE("rp2040 uart: a break as MicroPython's sendbreak() makes it goes out once, between the bytes around it") {
  UartBreaks board;
  board.write("uart0.UARTDR", 'a');
  board.wait("uart0.UARTFR", bit(3), 0);
  board.set_break(true);
  const Time start = board.now();
  board.run_us(13'000'000 / 115'200 + 1);
  board.set_break(false);
  board.write("uart0.UARTDR", 'b');
  board.run_us(200);
  const auto& sent = board.sent("uart0");
  const auto& flags = board.sent_flags("uart0");
  REQUIRE(sent.size() == 3);
  CHECK(sent[0].frame == Frame{'a'});
  CHECK(sent[1].frame == Frame{0});
  CHECK(flags[1] == break_of(13));
  CHECK(sent[1].at - start == doctest::Approx(112'850).epsilon(0.001));
  CHECK(sent[2].frame == Frame{'b'});
  CHECK(flags[2] == 0);
  CHECK(board.warnings() == 0);
}

TEST_CASE("rp2040 uart: how long the line is low says what the other side gets") {
  constexpr Time kBit = 8'681;
  UartBreaks board;
  const auto low_for = [&](Time ns) {
    const size_t before = board.sent("uart0").size();
    board.low_for(ns);
    board.run_us(20);
    REQUIRE(board.sent("uart0").size() <= before + 1);
    return board.sent("uart0").size() == before ? std::pair{Frame{}, 0u}
                                                : std::pair{board.sent("uart0")[before].frame, board.sent_flags("uart0")[before]};
  };
  CHECK(low_for(200'000) == std::pair{Frame{0}, break_of(13)});  // as soon as it is known
  CHECK(low_for(10 * kBit + 100) == std::pair{Frame{0}, break_of(10)});  // at its end
  CHECK(low_for(9 * kBit + 100) == std::pair{Frame{0}, 0u});             // a start bit and eight zeros
  CHECK(low_for(4 * kBit + 100) == std::pair{Frame{0xF8}, 0u});
  CHECK(low_for(1'000) == std::pair{Frame{}, 0u});

  UartBreaks even(0x76);  // the parity bit of no 1s is 0, so eleven bits are a break
  even.low_for(10 * kBit + 100);
  even.run_us(20);
  REQUIRE(even.sent("uart0").size() == 1);
  CHECK(even.sent_flags("uart0")[0] == 0);
  even.low_for(3 * kBit + 100);  // 0xFC: six 1s, and the line is high for the parity bit
  CHECK(even.sent("uart0")[1].frame == Frame{0xFC});
  CHECK(even.sent_flags("uart0")[1] == COSTAR_UART_PARITY);
}

TEST_CASE("rp2040 uart: a break waits for the byte before it, and the FIFO for the break") {
  UartBreaks board;
  for (const uint8_t byte : {1, 2, 3}) board.write("uart0.UARTDR", byte);
  board.write("uart0.UARTLCR_H", 0x71);
  board.run_us(500);
  REQUIRE(board.sent("uart0").size() == 2);
  CHECK(board.sent_flags("uart0")[1] == break_of(13));
  board.write("uart0.UARTLCR_H", 0x70);
  board.run_us(200);
  CHECK(board.bytes("uart0") == Frame{1, 0, 2, 3});

  UartBreaks reset;
  reset.write("uart0.UARTLCR_H", 0x71);
  reset.run_us(100);
  reset.write("resets.RESET", bit(22));  // the line goes high
  REQUIRE(reset.sent("uart0").size() == 1);
  CHECK(reset.sent_flags("uart0")[0] == break_of(11));

  UartBreaks loop;
  loop.write("uart0.UARTCR", 0x301 | bit(7));
  loop.low_for(200'000);
  CHECK(loop.sent("uart0").empty());
  CHECK(loop.read("uart0.UARTDR") == 0x500);  // BE and FE
  CHECK((loop.read("uart0.UARTFR") & bit(4)) != 0);
}

TEST_CASE("rp2040 uart: with RTS on, bytes wait while the FIFO is full") {
  for (const bool flow : {true, false}) {
    CAPTURE(flow);
    UartBreaks board;
    board.write("uart0.UARTCR", 0x301 | (flow ? bit(14) : 0));
    Frame many(40);
    for (size_t i = 0; i < many.size(); ++i) many[i] = static_cast<uint8_t>(i);
    board.receive("uart0", many);
    board.run_ms(5);
    CHECK(((board.read("uart0.UARTRIS") & bit(10)) != 0) == !flow);  // an overrun
    Frame got;
    while ((board.read("uart0.UARTFR") & bit(4)) == 0) {
      got.push_back(static_cast<uint8_t>(board.read("uart0.UARTDR")));
      board.run_us(100);
    }
    CHECK((got == many) == flow);
  }
}

TEST_CASE("rp2040 uart: DMAONERR stops the receiver's requests until the error is cleared") {
  for (const bool stops : {false, true}) {
    CAPTURE(stops);
    PicoBoard board;
    board.write("uart0.UARTIBRD", 67);
    board.write("uart0.UARTLCR_H", 0x70);
    board.write("uart0.UARTCR", 0x301);
    board.write("uart0.UARTIMSC", bit(7));
    board.write("uart0.UARTDMACR", 1 | (stops ? bit(2) : 0));
    start_copy(board, 0, board.address("uart0.UARTDR"), kRam, 1, 1 | 1 << 2 | 21 << 15);
    board.receive("uart0", {0x43}, COSTAR_UART_FRAMING);
    board.run_us(200);
    CHECK(board.irq(20));
    CHECK(board.read("dma.CH0_TRANS_COUNT") == (stops ? 1 : 0));
    board.write("uart0.UARTICR", bit(7));
    board.run_us(1);
    CHECK(board.read("dma.CH0_TRANS_COUNT") == 0);
    CHECK(board.read(kRam, 2) == 0x143);
  }
}

TEST_CASE("rp2040 adc: DIV counts anew when it is written, and EN lets repeated conversions start") {
  PicoBoard board;
  board.input("adc", 0, 1650);
  board.write("adc.FCS", 1);
  board.write("adc.DIV", 9599 << 8);  // 200 us
  board.write("adc.CS", bit(3));      // START_MANY, and EN after it
  board.run_us(5);
  CHECK((board.read("adc.FCS") >> 16 & 7) == 0);
  board.write("adc.CS", 1 | bit(3));
  board.run_us(10);
  CHECK((board.read("adc.FCS") >> 16 & 7) == 1);
  board.write("adc.DIV", 95 << 8);  // 2 us
  board.run_us(1);
  CHECK((board.read("adc.FCS") >> 16 & 7) == 1);
  board.run_ns(3'100);  // starts after 2 us, and takes 2 more
  CHECK((board.read("adc.FCS") >> 16 & 7) == 2);
  board.run_us(2);
  CHECK((board.read("adc.FCS") >> 16 & 7) == 3);
  board.write("adc.DIV", 9599 << 8);  // doesn't stop the one under way
  board.run_us(10);
  CHECK((board.read("adc.FCS") >> 16 & 7) == 4);
}

TEST_CASE("rp2040: a write through an alias of I2C, SPI, UART and SSI reads the register first") {
  PicoBoard board;
  board.write("uart0.UARTIBRD", 67);
  board.write("uart0.UARTLCR_H", 0x70);
  board.write("uart0.UARTCR", 0x381);  // loopback
  board.write("uart0.UARTDR", 0x40);
  board.write("uart0.UARTDR", 0x41);
  board.run_us(400);
  board.write(board.address("uart0.UARTDR") + kSet, 0x03);  // takes 0x40, and sends 0x43
  board.run_us(200);
  CHECK(board.read("uart0.UARTDR") == 0x41);
  CHECK(board.read("uart0.UARTDR") == 0x43);
  board.write("i2c0.IC_CON", 0);
  board.write("i2c0.IC_SAR", 0x54);
  board.write("i2c0.IC_ENABLE", 1);
  board.receive("i2c0", {0, 0x54, 1, COSTAR_I2C_MSG_STOP, 0, 2, 1, 2});
  board.run_us(400);
  CHECK(board.read("i2c0.IC_RXFLR") == 2);
  board.write(board.address("i2c0.IC_DATA_CMD") + kSet, 0);
  CHECK(board.read("i2c0.IC_RXFLR") == 1);
  CHECK((board.read("i2c0.IC_RAW_INTR_STAT") & bit(9)) != 0);
  board.write(board.address("i2c0.IC_CLR_STOP_DET") + kClear, 0);
  CHECK((board.read("i2c0.IC_RAW_INTR_STAT") & bit(9)) == 0);
  // The others flip, set and clear bits in themselves.
  board.write("adc.FCS", 1);
  board.write("adc.CS", 1);
  board.write("adc.CS", 1 | bit(2));
  board.run_us(3);
  board.write(board.address("adc.FIFO") + kSet, 1);
  CHECK((board.read("adc.FCS") >> 16 & 7) == 1);
}

TEST_CASE("rp2040 spi: a part that refuses a request stops the machine, with or without data in its answer") {
  for (const bool with_data : {false, true}) {
    PicoBoard board([](BoardSpec& spec) { part_of(spec, "spi0").params["cs"] = std::string("low"); });
    board.answer("spi0", [&](const Frame& request) -> std::vector<Frame> {
      Frame reply{request[0], request[1], COSTAR_SPI_BAD_REQUEST};
      if (with_data) reply.push_back(0);
      return {reply};
    });
    board.write("spi0.SSPCPSR", 2);
    board.write("spi0.SSPCR0", 7);
    board.write("spi0.SSPCR1", 2);
    board.write("spi0.SSPDR", 1);
    board.run_us(1);
    CHECK(board.unsupported("refused"));
  }
}

// ── What a batch or a skipped cycle once got wrong ────────────────────

TEST_CASE("rp2040 dma: two words that start the XIP stream go there in two cycles") {
  const auto play = [](Time slice) {
    PicoBoard board;
    board.write(kRam, 0x1000'0000);  // STREAM_ADDR
    board.write(kRam + 4, 4);        // STREAM_CTR
    start_copy(board, 0, kRam, board.address("xip.STREAM_ADDR"), 2, kCopyWords);
    std::vector<uint32_t> words;
    const Time start = board.now();
    for (const Time look : {260, 268, 516, 524, 780}) {  // a word takes 256 ns
      while (board.now() < start + look) board.run_until(std::min(start + look, board.now() + slice));
      words.push_back(board.read("xip.STAT") | board.read("xip.STREAM_CTR") << 8);
    }
    return words;
  };
  const std::vector<uint32_t> expected = {3 | 4 << 8, 1 | 3 << 8, 1 | 3 << 8, 5 | 2 << 8, 5 | 2 << 8};
  CHECK(play(8) == expected);
  CHECK(play(1'000) == expected);
}

TEST_CASE("rp2040 dma: a copy onto itself through an alias goes word by word") {
  const auto twice = [](BoardSpec& board) {
    board.aliases.push_back({.base = 0x2100'0000, .target = 0x2000'0000, .size = 0x42000});
  };
  for (const uint32_t alias : {0u, 0x0100'0000u}) {
    CAPTURE(alias);
    PicoBoard board(twice);
    for (uint32_t i = 0; i < 9; ++i) board.write(kRam + 4 * i, 0x11 * (i + 1));
    start_copy(board, 0, kRam, kRam + alias + 4, 8, kCopyWords);
    board.run_us(10);
    for (uint32_t i = 0; i < 9; ++i) CHECK(board.read(kRam + 4 * i) == 0x11);
  }
}

TEST_CASE("rp2040 dma: a snapshot anywhere, with a paced channel between the last items of a copy") {
  check_snapshots(80, 1, [](PicoBoard& board, unsigned step) {
    if (step == 0) {
      for (uint32_t i = 0; i < 64; ++i) board.write(kRam + 4 * i, i * 0x9E37'79B9);
      board.write("dma.INTE0", 3);
      board.write("dma.TIMER0", 1 << 16 | 7);
      start_copy(board, 0, kRam, kRam + 0x400, 9, (kCopyWords & ~(63u << 15)) | 59 << 15);
      start_copy(board, 1, kRam, kRam + 0x800, 55, kCopyWords);
    }
    if (step == 79) CHECK(board.read("dma.INTR") == 3);
    board.run_cycles(1);
  });
}

TEST_CASE("rp2040 pio: what EXEC has queued waits while the machine is off, and isn't SMn_INSTR's") {
  PicoBoard board;
  board.program({0xA081, 0x0001});          // mov exec, x; jmp 1
  board.write("pio0.TXF0", 0xC000);         // irq 0
  board.write("pio0.SM0_INSTR", 0x80A0);    // pull
  board.write("pio0.SM0_INSTR", 0xA027);    // mov x, osr
  board.write("pio0.CTRL", 1);
  while (board.read("pio0.SM0_ADDR") == 0) board.run_cycles(1);
  CHECK(board.read("pio0.IRQ") == 0);
  board.write("pio0.CTRL", 0);
  board.run_us(1);
  CHECK(board.read("pio0.IRQ") == 0);
  board.write("pio0.SM0_INSTR", 0xE040);  // set y, 0: does its work, and leaves the other in place
  board.write("pio0.CTRL", 1);
  board.run_cycles(3);
  CHECK(board.read("pio0.IRQ") == 1);

  // EXECCTRL.EXEC_STALLED is about SMn_INSTR.
  board.write("pio0.CTRL", 0x10);
  board.write("pio0.TXF0", 0x20C7);       // wait 1 irq 7
  board.write("pio0.SM0_INSTR", 0x80A0);
  board.write("pio0.SM0_INSTR", 0xA027);
  board.write("pio0.SM0_INSTR", 0x0000);  // jmp 0
  board.write("pio0.CTRL", 1);
  board.run_us(1);
  CHECK((board.read("pio0.SM0_EXECCTRL") & bit(31)) == 0);
  CHECK(board.read("pio0.SM0_INSTR") == 0x0001);  // the one that the program counter is at
  board.write("pio0.SM0_INSTR", 0x20C6);          // wait 1 irq 6: stalls in the place of the other
  CHECK((board.read("pio0.SM0_EXECCTRL") & bit(31)) != 0);
  board.write("pio0.IRQ_FORCE", bit(6));
  board.run_cycles(2);
  CHECK((board.read("pio0.SM0_EXECCTRL") & bit(31)) == 0);
}

TEST_CASE("rp2040 pio: IRQ WAIT ends if another machine clears its flag in the very cycle that sets it") {
  PicoBoard board;
  board.program({0xC020, 0xC001, 0x0002, 0xC040, 0x0004});  // irq wait 0; irq 1; jmp 2; irq clear 0; jmp 4
  board.write("pio0.SM1_INSTR", 0x0003);
  board.run_us(1);
  board.write("pio0.CTRL", 3);
  board.run_us(1);
  CHECK(board.read("pio0.IRQ") == 2);
}

TEST_CASE("rp2040 pio: an instruction that waits for PWM's edge has it, wherever it came from") {
  // When the flag comes: wait 1 gpio 0, irq 0.
  const auto play = [](const std::string& source, Time slice) {
    PicoBoard board;
    board.function(0, 4);
    board.write("pwm.CH0_TOP", 199);
    board.write("pwm.CH0_CC", 100);
    board.write("pwm.CH0_CTR", 100);  // low for 100 cycles
    board.write("pwm.CH0_CSR", 1);
    const uint32_t wait = 0x2080, flag = 0xC000;
    if (source == "program") board.program({wait, flag, 0x0002});
    if (source == "mov exec") board.program({0xA081, flag, 0x0002});
    if (source == "out exec") board.program({0x60F0, flag, 0x0002});
    if (source == "SMn_INSTR") board.program({flag, 0x0001});
    board.write("pio0.TXF0", wait | wait << 16);
    board.write("pio0.SM0_INSTR", 0x80A0);  // pull
    if (source == "mov exec") board.write("pio0.SM0_INSTR", 0xA027);  // mov x, osr
    if (source == "SMn_INSTR") board.write("pio0.SM0_INSTR", wait);
    board.write("pio0.IRQ0_INTE", bit(8));
    const Time start = board.now();
    board.write("pio0.CTRL", 1);
    while (!board.irq(7) && board.now() < start + 5'000) board.run_ns(slice);
    return board.now() - start;
  };
  for (const std::string source : {"program", "mov exec", "out exec", "SMn_INSTR"}) {
    CAPTURE(source);
    const Time at = play(source, 8);
    CHECK(at >= 8 * 100);
    CHECK(at <= 8 * 106);
    CHECK(play(source, 2'000) == 2'000);  // nothing between looks at the pin
  }
}

TEST_CASE("rp2040 pio: SMn_INSTR sees PWM's pins of late, whether or not anything has followed them") {
  // On the second board another machine reads pins all the time, so every edge comes to the PIO.
  std::array<PicoBoard, 2> boards;
  for (PicoBoard& board : boards) {
    for (const unsigned pin : {0, 1}) board.function(pin, 4);
    board.write("pwm.CH0_TOP", 6);
    board.write("pwm.CH0_CC", 3 | 5 << 16);
    board.write("pwm.CH0_CSR", 1);
    board.write("pio0.INPUT_SYNC_BYPASS", 2);
    board.program({0xA020, 0x0001});  // mov x, pins; jmp 1
    board.write("pio0.SM1_EXECCTRL", 0);  // wraps to the first at once
  }
  boards[0].program({0xA042});  // nop
  Dice dice(5);
  std::array<std::vector<uint32_t>, 2> was;  // at the end of each cycle
  uint32_t seen = 0, bypassed = 2;
  for (unsigned step = 0; step < 400; ++step) {
    CAPTURE(step);
    const auto [what, value, more_cycles] = dice.draw(12, 8, 5);
    CAPTURE(what);
    CAPTURE(value);
    if (what == 5) bypassed = value & 3;
    for (size_t n = 0; n < 2; ++n) {
      CAPTURE(n);
      PicoBoard& board = boards[n];
      board.write("pio0.CTRL", 2);
      if (what == 0) board.write("pwm.CH0_CC", value | (7 - value) << 16);
      if (what == 1) board.write("pwm.CH0_CSR", 1 | (value & 6) << 1);
      if (what == 2) board.write("pwm.CH0_CTR", value);
      if (what == 3) board.write("gpio.GPIO0_CTRL", value < 4 ? 4 : 5);
      if (what == 4) board.write("pwm.CH0_DIV", 0x10 + value);
      if (what == 5) board.write("pio0.INPUT_SYNC_BYPASS", value);
      board.write("pio0.SM0_INSTR", 0xA0C0);  // mov isr, pins
      board.write("pio0.SM0_INSTR", 0x8020);  // push
      const uint32_t levels = board.read("pio0.RXF0") & 3;
      if (const size_t now = was[n].size(); now >= 3) {
        CHECK(levels == ((was[n][now - 1] & bypassed) | (was[n][now - 3] & ~bypassed)));
        seen |= 1u << levels;
      }
      for (unsigned i = 0; i <= more_cycles; ++i) {
        board.run_ns(7);
        was[n].push_back(board.read("sio.GPIO_IN") & 3);
        board.run_ns(1);
      }
    }
  }
  CHECK(seen == 0xF);
}

TEST_CASE("rp2040 pio: a machine sees its own pin after two cycles, or four through the synchroniser") {
  for (const bool bypassed : {false, true}) {
    CAPTURE(bypassed);
    PicoBoard board;
    // set pins, 1; then in each cycle jmp pin, to a place of its own
    board.program({0xE001, 0x00D1, 0x00D2, 0x00D3, 0x00D4, 0x00D5, 0x00D6});
    board.program({0x0011, 0x0012, 0x0013, 0x0014, 0x0015, 0x0016}, 17);
    board.function(5, 6);
    board.write("pio0.INPUT_SYNC_BYPASS", bypassed ? bit(5) : 0);
    board.write("pio0.SM0_PINCTRL", 1 << 26 | 5 << 5);
    board.write("pio0.SM0_EXECCTRL", 5 << 24 | 31 << 12);
    board.write("pio0.SM0_INSTR", 0xE081);  // set pindirs, 1
    board.run_us(1);
    board.write("pio0.CTRL", 1);
    board.run_us(1);
    CHECK(board.read("pio0.SM0_ADDR") == 16 + (bypassed ? 2 : 4));
  }
}

TEST_CASE("rp2040 pio: side-set comes with an instruction's first try only") {
  PicoBoard board;
  board.program({0x3089, 0x0001});  // wait 1 gpio 9 side 1; jmp 1 side 0
  board.function(5, 6);
  board.write("pio0.SM0_PINCTRL", 1 << 29 | 5 << 10 | 1 << 26 | 5 << 5);
  board.write("pio0.SM0_INSTR", 0xE081);
  board.write("pio0.CTRL", 1);
  board.run_us(1);
  CHECK(board.level(5) == 1);
  board.write("pio0.SM1_PINCTRL", 1 << 26 | 5 << 5);
  board.write("pio0.SM1_INSTR", 0xE000);  // another machine sets it low
  board.run_us(1);
  CHECK(board.level(5) == 0);
  board.write("pio0.FDEBUG", 0);  // the first looks once more at what it waits for
  board.run_us(1);
  CHECK(board.level(5) == 0);
}

TEST_CASE("rp2040 pio: a snapshot between OUT EXEC and the instruction that it starts") {
  check_snapshots(40, 1, [](PicoBoard& board, unsigned step) {
    if (step == 0) {
      board.program({0x60F0, 0xE001, 0xE000});  // out exec, 16; set pins, 1; set pins, 0
      board.function(5, 6);
      board.write("pio0.SM0_EXECCTRL", 2 << 12);
      board.write("pio0.SM0_PINCTRL", 1 << 26 | 5 << 5);
      board.write("pio0.SM0_SHIFTCTRL", 1 << 19 | 1 << 17);
      board.write("pio0.SM0_INSTR", 0xE081);
      for (int i = 0; i < 4; ++i) board.write("pio0.TXF0", 0xA342'A342);  // nop [3], twice
      board.write("pio0.CTRL", 1);
    }
    if (step == 20) board.write("pio0.CTRL", 0);
    if (step == 24) board.write("pio0.CTRL", 1);
    board.run_cycles(1);
  });
}

TEST_CASE("rp2040 pwm: a program that reads a pin sees PWM's reset") {
  PicoBoard board;
  board.program({0x2020, 0xC000, 0x0002});  // wait 0 gpio 0; irq 0
  board.function(0, 4);
  board.write("pwm.CH0_TOP", 0xFFFF);
  board.write("pwm.CH0_CC", 0xFFFF);
  board.write("pwm.CH0_CSR", 1);
  board.write("pio0.CTRL", 1);
  board.run_us(1);
  CHECK(board.read("pio0.IRQ") == 0);
  board.write("resets.RESET", bit(14));
  board.run_us(1);
  CHECK(board.read("pio0.IRQ") == 1);
}

TEST_CASE("rp2040 pwm: turning a slice off takes in a new level and TOP, whichever register does it") {
  for (const bool by_csr : {false, true}) {
    CAPTURE(by_csr);
    PicoBoard board;
    board.function(0, 4);
    board.write("pwm.CH0_TOP", 99);
    board.write("pwm.CH0_CC", 50);
    board.write("pwm.CH0_CSR", 1);
    board.run_cycles(30);
    CHECK(board.level(0) == 1);
    board.write("pwm.CH0_CC", 0);
    board.write("pwm.CH0_TOP", 9);
    CHECK(board.level(0) == 1);  // until the counter wraps
    if (by_csr) {
      board.write("pwm.CH0_CSR", 0);
    } else {
      board.write("pwm.EN", 0);
    }
    CHECK(board.level(0) == 0);
    CHECK(board.read("pwm.CH0_CSR") == 0);
    board.write("pwm.CH0_CTR", 0);
    board.write("pwm.CH0_CSR", 1);
    board.run_cycles(12);
    CHECK(board.read("pwm.CH0_CTR") == 2);
  }
  // The same for both, whatever the slice does.
  for (const uint32_t control : {0u, 2u, 0xCu, 0x10u, 0x20u, 0x32u}) {
    CAPTURE(control);
    std::array<std::vector<uint32_t>, 2> seen;
    for (const bool by_csr : {false, true}) {
      PicoBoard board;
      board.function(0, 4);
      board.function(1, 4);
      board.write("pwm.CH0_DIV", 0x18);
      board.write("pwm.CH0_TOP", 20);
      const auto enable = [&](uint32_t on) {
        by_csr ? board.write("pwm.CH0_CSR", control | on) : board.write("pwm.EN", on);
        for (unsigned i = 0; i < 40; ++i) {
          board.run_cycles(1);
          seen[by_csr].push_back(board.read("pwm.CH0_CTR") | board.level(0) << 16 | board.read("pwm.INTR") << 24);
        }
      };
      board.write("pwm.CH0_CSR", control);
      board.input("gpio", 16 + 1, 1);
      enable(1);
      board.write("pwm.CH0_CC", 5 | 7 << 16);
      enable(0);
      board.write("pwm.CH0_CC", 2 | 3 << 16);
      enable(1);
    }
    CHECK(seen[0] == seen[1]);
  }
}

TEST_CASE("rp2040 pwm: the counter is right however long nobody has looked") {
  constexpr uint64_t kLongest = (uint64_t{1} << 61) - 1;  // cycles of 8 ns that a Time holds: 2^64 ns
  struct Slice {
    uint32_t top, divider, control;
  };
  for (const Slice& slice : {Slice{100, 0x10, 1}, Slice{100, 0x10, 3}, Slice{0, 0x10, 1}, Slice{0xFFFF, 0x10, 1},
                             Slice{0xFFFF, 0, 3}, Slice{99, 0x13, 1}, Slice{4321, 0xFFF, 3}, Slice{6, 0x25, 3}}) {
    for (const uint64_t cycles : {uint64_t{5}, uint64_t{12'345'678'901}, (uint64_t{1} << 59) + 101, kLongest - 10'000}) {
      CAPTURE(slice.top);
      CAPTURE(slice.divider);
      CAPTURE(slice.control);
      CAPTURE(cycles);
      PicoBoard board;
      board.write("pwm.CH3_TOP", slice.top);
      board.write("pwm.CH3_DIV", slice.divider);
      const Time start = board.now();
      board.write("pwm.CH3_CSR", slice.control);
      if (cycles > 1'000) {
        board.run_cycles(500);
        CHECK(board.read("pwm.CH3_CTR") < 501);  // somebody looks early, and then not for long
      }
      board.run_until(start + 8 * cycles);
      // In 1/16 cycles, by long division: 16 * cycles has too many bits.
      const uint64_t divider = slice.divider == 0 ? 0x1000 : slice.divider;
      const uint64_t counts = uint64_t{slice.top + 1} * ((slice.control & 2) != 0 ? 2 : 1), whole = counts * divider;
      uint64_t rest = cycles % whole;
      for (unsigned i = 0; i < 4; ++i) rest = 2 * rest % whole;
      const uint64_t count = (rest + 15) % whole / divider;
      CHECK(board.read("pwm.CH3_CTR") == (count <= slice.top ? count : 2 * slice.top + 1 - count));
      CHECK((board.read("pwm.INTR") >> 3 & 1) == (cycles > 1'000'000'000 || whole <= 16 * cycles ? 1 : 0));
      // And from there on.
      const uint32_t before = board.read("pwm.CH3_CTR");
      board.write("pwm.CH3_CSR", slice.control & ~1u);
      CHECK(board.read("pwm.CH3_CTR") == before);
    }
  }
}

TEST_CASE("rp2040 pwm: an edge isn't lost if something else asks for its events at the same instant") {
  PicoBoard board;
  board.program({0x2000, 0xC000, 0x0002});  // wait 0 gpio 0; irq 0
  board.function(0, 4);
  board.write("pwm.CH0_TOP", 199);
  board.write("pwm.CH0_CC", 100);
  board.write("pwm.CH0_CSR", 1);
  board.write("pio0.CTRL", 1);
  board.run_cycles(100);  // the edge is due now
  start_copy(board, 0, kRam, kRam + 0x100, 1, (kCopyWords & ~(63u << 15)) | 24 << 15);  // at slice 0's wrap
  board.run_cycles(10);
  CHECK(board.read("pio0.IRQ") == 1);
}

TEST_CASE("rp2040 pwm: a new period shows when it comes, whoever asks for PWM's events at the same instant") {
  PicoBoard board;
  board.function(0, 4);
  board.write("pwm.CH0_TOP", 199);
  board.write("pwm.CH0_CC", 100);
  board.write("pwm.CH0_CSR", 1);
  board.write("pwm.CH0_TOP", 99);
  board.run_cycles(200);  // it comes now
  CHECK(board.output("pwm", 0) == 200 * 8);
  board.write("pwm.INTE", 1);
  CHECK(board.output("pwm", 0) == 100 * 8);
  board.write("pwm.CH0_TOP", 49);
  board.run_cycles(100);
  board.program({0x2080});  // wait 1 gpio 0
  board.write("pio0.CTRL", 1);
  CHECK(board.output("pwm", 0) == 50 * 8);
}

TEST_CASE("rp2040 pwm: a program that starts periods later than PWM sees its next edge") {
  PicoBoard board;
  board.program({0x2080, 0xC000, 0x0002});  // wait 1 gpio 0; irq 0
  board.function(0, 4);
  board.write("pwm.CH0_TOP", 199);
  board.write("pwm.CH0_CC", 100);
  board.write("pwm.CH0_CSR", 1);
  board.run_cycles(5 * 200 + 150);  // low, for 50 cycles more
  board.write("pio0.CTRL", 1);
  board.run_cycles(40);
  CHECK(board.read("pio0.IRQ") == 0);
  board.run_cycles(20);
  CHECK(board.read("pio0.IRQ") == 1);
}

TEST_CASE("rp2040 pwm: a pin still has its edges after the counter was set beyond TOP") {
  PicoBoard board;
  board.program({0x2080, 0x2000, 0xC000, 0x0003});  // wait 1 gpio 0; wait 0 gpio 0; irq 0
  board.function(0, 4);
  board.write("pwm.CH0_TOP", 9);
  board.write("pwm.CH0_CC", 5);
  board.write("pwm.CH0_CSR", 1);
  board.write("pio0.CTRL", 1);
  board.write("pwm.CH0_CTR", 10);
  board.run_cycles(40);
  CHECK(board.read("pio0.IRQ") == 1);
}

TEST_CASE("rp2040 gpio: an interrupt for PWM's edge comes with the first one after it was enabled") {
  PicoBoard board;
  board.function(0, 4);
  board.write("pwm.CH0_TOP", 199);
  board.write("pwm.CH0_CC", 100);
  board.write("pwm.CH0_CSR", 1);  // high now, for 100 cycles
  board.run_cycles(20);
  CHECK((board.read("gpio.INTR0") & 3) == 2);  // the level
  board.write("gpio.INTR0", 0xC);
  board.write("gpio.PROC0_INTE0", 0xC);  // either edge
  CHECK_FALSE(board.irq(13));
  board.run_cycles(70);
  CHECK_FALSE(board.irq(13));
  board.run_cycles(20);
  CHECK(board.irq(13));
  CHECK((board.read("gpio.INTR0") & 0xF) == (4 | 1));
}

TEST_CASE("rp2040 gpio: INTR has PWM's edges for firmware that polls it, whatever else pins do") {
  std::vector<std::vector<uint32_t>> seen;
  for (const bool others : {false, true}) {
    PicoBoard board;
    board.function(0, 4);
    board.function(1, 5);
    board.write("sio.GPIO_OE", 2);
    board.write("pwm.CH0_TOP", 99);
    board.write("pwm.CH0_CC", 50);
    board.write("pwm.CH0_CSR", 1);
    std::vector<uint32_t>& all = seen.emplace_back();
    for (unsigned i = 0; i < 40; ++i) {
      if (others) board.write("sio.GPIO_OUT_XOR", 2);
      board.run_cycles(7);
      if (i < 20) continue;
      all.push_back(board.read("gpio.INTR0") & 0xF);
      board.write("gpio.INTR0", 0xF);
    }
    // From cycle 140 on it falls at 150 and 250, and rises at 200.
    std::vector<uint32_t> expected(20, 0);
    for (unsigned i = 0; i < 20; ++i) {
      const unsigned from = 7 * (20 + i), to = from + 7;
      expected[i] = to % 100 < 50 ? 2 : 1;
      if (i != 0 && from / 50 != to / 50) expected[i] |= to % 100 < 50 ? 8 : 4;
    }
    CHECK(all == expected);
  }
  CHECK(seen[0] == seen[1]);
}

TEST_CASE("rp2040 timer: both cores read its halves over the low one's end, with an alarm there") {
  check_snapshots(24, 1, [](PicoBoard& board, unsigned step) {
    if (step == 0) {
      board.write("timer.TIMELW", 0xFFFF'FFFA);
      board.write("timer.TIMEHW", 0);
      board.write("timer.INTE", 1);
      board.write("timer.ALARM0", 2);
    }
    const uint32_t low = board.address("timer.TIMELR"), high = board.address("timer.TIMEHR");
    System& system = board.system();
    uint32_t value = 0;
    REQUIRE(system.bus(step % 2).read(step % 4 < 2 ? low : high, 4, value));
    if (step == 23) CHECK(board.read("timer.INTR") == 1);
    board.run_ns(600);
  });
}

// ── What nobody has followed ──────────────────────────────────────────

namespace {

// What a machine sees of a pin at this instant: mov isr, pins; push.
uint32_t sampled(PicoBoard& board, unsigned pin) {
  board.write("pio0.SM0_INSTR", 0xA0C0);
  board.write("pio0.SM0_INSTR", 0x8020);
  return board.read("pio0.RXF0") >> pin & 1;
}
// Whether every edge comes to PIO1 as it happens: jmp pin.
void follow_pins(PicoBoard& board, bool on) {
  board.write("pio1.INSTR_MEM0", 0x00C0);
  board.write("pio1.CTRL", on ? 1 : 0);
}
std::unique_ptr<PicoBoard> restored(PicoBoard& board) {
  auto other = std::make_unique<PicoBoard>(TestBoard::Change{}, false);
  other->take_events();
  other->system().restore(board.system().save());
  CHECK(other->take_events().empty());  // it tells nobody
  return other;
}

}  // namespace

TEST_CASE("rp2040 gpio: a board that is restored has the pads' settings") {
  PicoBoard board;
  board.input("gpio", 16 + 7, 1);
  board.write("pads_bank0.GPIO7", 0);     // no input, no pulls
  board.write("pads_bank0.GPIO8", 0x48);  // a pull-up
  board.input("gpio", 16 + 8, 0);
  CHECK((board.read("sio.GPIO_IN") >> 7 & 3) == 0);
  const std::unique_ptr<PicoBoard> other = restored(board);
  CHECK((other->read("sio.GPIO_IN") >> 7 & 3) == 0);
  for (PicoBoard* const one : {&board, other.get()}) {
    one->input("gpio", 16 + 8, 2);  // let go of
    CHECK((one->read("sio.GPIO_IN") >> 7 & 3) == 2);
  }
  CHECK(other->system().save() == board.system().save());
}

TEST_CASE("rp2040 pwm: a wrap asks for an item at its own time, and never later") {
  // When the word arrives, if the channel begins to wait for wraps at cycle 250.
  const auto play = [](bool looks, bool other_request) {
    PicoBoard board;
    board.write("pwm.CH0_TOP", 199);
    board.write("pwm.CH0_CSR", 1);
    board.write(kRam, 0xABCD);
    board.write("dma.TIMER0", 1 << 16 | 0xFFFF);
    const uint32_t control = kCopyWords & ~(63u << 15);
    if (other_request) start_copy(board, 0, kRam, kRam + 0x100, 1, control | 59 << 15);
    board.run_cycles(250);
    if (looks) board.read("pwm.CH0_CTR");
    if (other_request) board.write("dma.CH0_AL1_CTRL", control | 24 << 15);
    if (!other_request) start_copy(board, 0, kRam, kRam + 0x100, 1, control | 24 << 15);
    unsigned cycle = 250;
    for (; board.read(kRam + 0x100) == 0 && cycle < 1000; ++cycle) board.run_cycles(1);
    CHECK((board.read("pwm.INTR") & 1) == 1);
    return cycle;
  };
  for (const bool other_request : {false, true}) {
    CAPTURE(other_request);
    CHECK(play(false, other_request) == play(true, other_request));
    CHECK(play(false, other_request) >= 400);
    CHECK(play(false, other_request) <= 402);
  }
}

TEST_CASE("rp2040 pwm: a fractional divider counts in whole cycles, for the counter, pins and requests") {
  for (const uint32_t divider : {0x18u, 0x1Fu, 0x2Bu, 0x11u}) {  // sixteenths
    CAPTURE(divider);
    PicoBoard board;
    board.function(0, 4);
    board.write("dma.CH0_READ_ADDR", kRam);
    board.write("dma.CH0_WRITE_ADDR", kRam + 0x100);
    board.write("dma.CH0_TRANS_COUNT", 1000);
    board.write("pwm.CH0_DIV", divider);
    board.write("pwm.CH0_TOP", 3);
    board.write("pwm.CH0_CC", 1);
    board.write("dma.CH0_CTRL_TRIG", 1 | 2 << 2 | 24 << 15);
    board.write("pwm.CH0_CSR", 1);
    uint32_t items = 0, wraps = 0;
    for (unsigned ns = 0; ns < 8 * 200; ++ns) {
      CAPTURE(ns);
      const unsigned cycle = ns / 8;
      unsigned counts = 0;  // enables until now: one falls due within a cycle, and comes in it
      while ((counts + 1) * divider / 16 <= cycle) ++counts;
      REQUIRE(board.read("pwm.CH0_CTR") == counts % 4);
      REQUIRE(board.level(0) == (counts % 4 == 0 ? 1 : 0));
      board.run_ns(1);
      const uint32_t moved = 1000 - board.read("dma.CH0_TRANS_COUNT");
      if (moved != items) {
        CHECK(moved == items + 1);
        CHECK((ns + 1) % 8 <= 1);  // with the wrap, or with the next cycle
        ++wraps;
      }
      items = moved;
    }
    CHECK(wraps >= 200 * 16 / (4 * divider) - 1);
  }
}

TEST_CASE("rp2040 pwm: a fractional divider's wraps come at the start of a cycle, while nobody looks at it") {
  for (const uint32_t divider : {0x18u, 0x1Fu, 0x2Bu, 0x11u}) {  // sixteenths
    CAPTURE(divider);
    PicoBoard board;
    // Each wrap brings a word, whose lowest bit PIO0 puts on pin 16.
    board.program({0x80A0, 0x6001, 0x0000});  // pull; out pins, 1; jmp 0
    board.write("pio0.SM0_PINCTRL", 1 << 26 | 16 << 5);
    board.write("pio0.SM0_INSTR", 0xE081);  // set pindirs, 1
    board.write("pio0.SM0_PINCTRL", 1 << 20 | 16);
    board.function(16, 6);
    board.write("pio0.CTRL", 1);
    for (uint32_t i = 0; i < 64; ++i) board.write(kRam + 4 * i, 1 - i % 2);
    start_copy(board, 0, kRam, board.address("pio0.TXF0"), 64, (kCopyWords & ~(63u << 15 | 1u << 5)) | 24 << 15);
    board.write("pwm.CH0_DIV", divider);
    board.write("pwm.CH0_TOP", 6);
    board.take_events();
    const Time start = board.now();
    board.write("pwm.CH0_CSR", 1);
    board.run_cycles(200);
    std::vector<Time> edges;
    for (const std::string& event : board.take_events()) {
      if (event.find(" gpio.1=") != std::string::npos) edges.push_back(std::stoull(event) - start);
    }
    REQUIRE(edges.size() >= 200 * 16 / (7 * divider) - 1);
    for (size_t i = 0; i < edges.size(); ++i) {
      CAPTURE(i);
      CHECK(edges[i] - edges[0] == 8 * ((i + 1) * 7 * divider / 16 - 7 * divider / 16));
    }
  }
}

TEST_CASE("rp2040 pio: SMn_INSTR sees PWM's pins from before a reset, whether or not anything has followed them") {
  for (const unsigned part : {14u, 5u, 8u}) {  // PWM, IO_BANK0, PADS_BANK0
    CAPTURE(part);
    for (unsigned after = 0; after < 5; ++after) {
      CAPTURE(after);
      for (const bool followed : {false, true}) {
        CAPTURE(followed);
        PicoBoard board;
        board.function(0, 4);
        // PWM drives the pin high, or low but for the pad, which only pulls it up.
        board.write("pads_bank0.GPIO0", part == 8 ? 0xC8 : 0x44);
        board.write("pwm.CH0_CSR", part == 8 ? 1 : 1 | bit(2));
        follow_pins(board, followed);
        board.run_cycles(20);
        const uint32_t before = board.level(0);
        board.write("resets.RESET", bit(part));
        const uint32_t now = board.level(0);
        board.run_cycles(after);
        CHECK(before == 1);
        CHECK(now == 0);
        CHECK(sampled(board, 0) == (after < 3 ? 1 : 0));
      }
    }
  }
}

TEST_CASE("rp2040 pio: SMn_INSTR sees a level from outside on PWM's pin after the synchroniser") {
  for (const bool followed : {false, true}) {
    CAPTURE(followed);
    PicoBoard board;
    board.function(1, 4);
    board.write("pwm.CH0_CSR", 1 | 1 << 4);  // B is an input
    follow_pins(board, followed);
    board.input("gpio", 17, 0);
    board.run_cycles(20);
    board.input("gpio", 17, 1);
    CHECK(sampled(board, 1) == 0);
    board.run_cycles(2);
    CHECK(sampled(board, 1) == 0);
    board.run_cycles(1);
    CHECK(sampled(board, 1) == 1);
  }
}

TEST_CASE("rp2040 gpio: a pad with both pulls keeps the level that PWM leaves it with") {
  for (const unsigned cycles : {3u, 7u}) {
    CAPTURE(cycles);
    PicoBoard board;
    board.write("pwm.CH0_TOP", 9);
    board.write("pwm.CH0_CC", 5 << 16);
    board.function(1, 4);
    board.write("pads_bank0.GPIO1", 0x4C);
    board.write("pwm.CH0_CSR", 1);
    board.run_cycles(10 + cycles);
    board.write("pwm.CH0_CSR", 1 | 1 << 4);  // B is an input
    board.run_cycles(10);
    CHECK((board.read("sio.GPIO_IN") >> 1 & 1) == (cycles < 5 ? 1 : 0));
  }
}

TEST_CASE("rp2040 pio: SMn_INSTR leaves an instruction that waits as far as it was") {
  for (const std::string source : {"program", "mov exec", "out exec"}) {
    CAPTURE(source);
    PicoBoard board;
    const uint32_t wait = 0xC020, next = 0xC001;  // irq wait 0; irq 1
    if (source == "program") board.program({wait, next, 0x0002});
    if (source == "mov exec") board.program({0xA081, next, 0x0002});
    if (source == "out exec") board.program({0x60F0, next, 0x0002});
    board.write("pio0.TXF0", wait);
    board.write("pio0.SM0_INSTR", 0x80A0);  // pull
    board.write("pio0.SM0_INSTR", 0xA027);  // mov x, osr
    board.write("pio0.CTRL", 1);
    board.run_cycles(10);
    CHECK(board.read("pio0.IRQ") == 1);
    board.write("pio0.SM0_INSTR", 0xA042);  // nop
    board.write("pio0.IRQ", 1);  // before the machine's next cycle, in which it would set the flag again
    board.run_cycles(10);
    CHECK(board.read("pio0.IRQ") == 2);
  }
  // But a jump away from it begins the next one anew.
  PicoBoard board;
  board.program({0xC020, 0x0001, 0xC021, 0x0003});  // irq wait 0; ...; irq wait 1
  board.write("pio0.CTRL", 1);
  board.run_cycles(10);
  board.write("pio0.SM0_INSTR", 0x0002);
  board.run_cycles(10);
  CHECK(board.read("pio0.IRQ") == 3);
}

TEST_CASE("rp2040 gpio: INTR has the edge that a pin's wiring makes, whether or not anything follows PWM's pins") {
  for (const bool followed : {false, true}) {
    CAPTURE(followed);
    PicoBoard board;
    board.function(0, 4);
    follow_pins(board, followed);
    board.run_cycles(10);
    board.write("gpio.INTR0", 0xF);
    board.write("gpio.GPIO0_CTRL", 4 | 3 << 8);  // high instead of PWM's low
    CHECK((board.read("gpio.INTR0") & 0xF) == 0b1010);
  }
}

TEST_CASE("rp2040 gpio: a reset of IO_BANK0 ends its interrupt") {
  PicoBoard board;
  board.write("gpio.PROC0_INTF0", 1);
  CHECK(board.irq(13));
  board.write("resets.RESET", bit(5));
  CHECK_FALSE(board.irq(13));
  board.write("resets.RESET", 0);
  CHECK_FALSE(board.irq(13));
  board.write("gpio.PROC0_INTF0", 1);
  CHECK(board.irq(13));
}

// ── Stories with random numbers ───────────────────────────────────────

namespace {

struct Act {
  unsigned cycle;
  std::function<void(PicoBoard&)> what;
};
// The state in the end, and on the way what came out and what firmware read, and when.
struct Played {
  Time start = 0;
  std::vector<uint8_t> state;
  std::vector<std::string> events, seen;
  bool operator==(const Played&) const = default;
};
struct How {
  Time slice = 0;                                   // ns; 0: at once from each act to the next
  Time snapshot_at = kNever;                        // ns from the start; from there a second board goes on in its state
  std::function<void(PicoBoard&)> each_cycle = {};  // called in every one, after what is due and the acts
};
Played play_story(const std::vector<Act>& acts, unsigned cycles, const TestBoard::Change& change, const How& how) {
  auto board = std::make_unique<PicoBoard>(change);
  Played played;
  const auto take = [&] {
    std::ranges::move(board->take_events(), std::back_inserter(played.events));
    std::ranges::move(board->seen, std::back_inserter(played.seen));
  };
  const Time start = played.start = board->now();
  const Time swaps_at = how.snapshot_at == kNever ? kNever : start + how.snapshot_at;
  bool swapped = false;
  const auto run_until = [&](Time at) {
    while (!board->system().stopped() && board->now() < at) {
      const Time next = how.slice == 0 ? at : std::min(at, board->now() + how.slice);
      board->run_until(!swapped && board->now() < swaps_at ? std::min(next, swaps_at) : next);
      if (swapped || board->now() < swaps_at) continue;
      swapped = true;
      const std::vector<uint8_t> saved = board->system().save();
      take();
      board = std::make_unique<PicoBoard>(change, false);
      board->system().restore(saved);
    }
  };
  size_t next = 0;
  for (unsigned cycle = 0; cycle <= cycles; ++cycle) {
    const bool acts_now = next < acts.size() && acts[next].cycle == cycle;
    if (!acts_now && !how.each_cycle && cycle != cycles) continue;
    const Time at = start + 8 * Time{cycle};
    run_until(at);
    for (; next < acts.size() && acts[next].cycle == cycle; ++next) acts[next].what(*board);
    if (how.each_cycle && cycle < cycles) {
      run_until(at + 1);  // what is due at `at` comes first, as without this
      how.each_cycle(*board);
    }
  }
  take();
  played.state = board->system().save();
  return played;
}

}  // namespace

// ── The PIO against itself, cycle by cycle ────────────────────────────

namespace {

// What firmware and the outside do, and when, beginning with random programs for PIO0.
struct Story : protected Dice {
  using Dice::Dice;

  std::vector<Act> acts;

 protected:
  void write(unsigned cycle, const std::string& reg, uint32_t value) {
    acts.push_back({cycle, [reg, value](PicoBoard& board) { board.write(reg, value); }});
  }

  // Of kind 2 only instructions that EXEC or SMn_INSTR starts can look at pins, of kind 3 only the latter's.
  void program(uint32_t kind) {
    for (unsigned at = 0; at < 32; ++at) {
      uint32_t next = instruction();
      while ((kind >= 2 && reads_pins(next)) || (kind == 3 && starts_another(next))) next = instruction();
      if (below(8) == 0) {
        const auto [y, delay] = draw(2, 4);
        next = 0x0040 | y << 6 | delay << 8 | at;  // jmp x-- or y--, to itself
      }
      write(0, "pio0.INSTR_MEM" + std::to_string(at), next);
    }
  }

  uint32_t instruction() {
    const uint32_t any = bits() & 0xFFFF, rest = any & 0x1F00;  // side-set and delay
    const uint32_t delay = below(3) == 0 ? rest : rest & 0x1300;
    switch (below(14)) {
      case 0: return 0xA080 | delay | below(8);       // mov exec
      case 1: return 0x60E0 | delay | below(2) << 4;  // out exec
      case 2: {  // wait for a pin
        const auto [level, source, index] = draw(2, 2, 16);
        return 0x2000 | delay | level << 7 | source << 5 | index;
      }
      case 3: return 0xE000 | delay | (any & 0x9F);  // set pins or pindirs
      case 4: return 0x0000 | delay | (any & 0xFF);  // jmp
      case 5: return 0xC000 | delay | (any & 0x77);  // irq: sets a flag, clears it, or waits until it is
      case 6: return 0x4000 | delay | (any & 0x1F);  // in pins
      case 7: return 0x00C0 | delay | (any & 0x1F);  // jmp pin
      case 8: return 0xE000 | delay | (any & 0x3F) | (below(2) + 1) << 5;  // set x or y
      case 9: return 0x2040 | delay | (any & 0x97);  // wait for a flag
      default: return (any & ~0x1F00u) | delay;
    }
  }

  static bool starts_another(uint32_t instruction) {  // EXEC
    const uint32_t kind = instruction >> 13, field = instruction >> 5 & 7;
    return (kind == 5 && field == 4) || (kind == 3 && field == 7);
  }
  static bool reads_pins(uint32_t instruction) {
    const uint32_t kind = instruction >> 13, field = instruction >> 5 & 7;
    return (kind == 0 && field == 6) || (kind == 1 && (field & 3) < 2) || (kind == 2 && field == 0) ||
           (kind == 5 && (instruction & 7) == 0);
  }

  // `plain`: without side-set, autopush and autopull.
  void machine(unsigned cycle, unsigned n, bool plain = false) {
    const std::string name = "pio0.SM" + std::to_string(n);
    static constexpr std::array<uint32_t, 5> kDividers = {0x100, 0x100, 0x140, 0x200, 0x380};
    write(cycle, name + "_CLKDIV", kDividers[below(5)] << 8);
    const uint32_t bottom = below(32), top = below(32), jump = below(16), rest = bits();
    write(cycle, name + "_EXECCTRL", (rest & 0x6000'001F) | bottom << 7 | top << 12 | jump << 24);
    const uint32_t shifts = below(4) == 0 ? 0xFFFF'0000 : 0x3FFF'0000;
    write(cycle, name + "_SHIFTCTRL", bits() & shifts & (plain ? ~0x3'0000u : ~0u));
    const uint32_t side = below(3), sets = below(6), outs = below(9), in = below(16);
    const uint32_t side_base = 4 + below(8), set_base = 4 + below(8), out_base = 4 + below(8);
    write(cycle, name + "_PINCTRL",
          (plain ? 0 : side) << 29 | sets << 26 | outs << 20 | in << 15 | side_base << 10 | set_base << 5 | out_base);
  }
};

// A PIO that runs a random program.
struct PioStory : Story {
  static constexpr unsigned kCycles = 600;

  explicit PioStory(unsigned seed) : Story(seed) {
    program(below(4));
    // Pins 0 to 3 are PWM's, 4 to 11 the PIO's, 12 to 15 the outside's.  A jumper takes 11 to 12.
    for (unsigned pin = 0; pin < 12; ++pin) write(0, "gpio.GPIO" + std::to_string(pin) + "_CTRL", pin < 4 ? 4 : 6);
    for (unsigned slice = 0; slice < 2; ++slice) {
      const std::string name = "pwm.CH" + std::to_string(slice);
      const uint32_t top = 3 + below(40);
      write(0, name + "_TOP", top);
      const uint32_t first = below(top + 2);
      write(0, name + "_CC", first | below(top + 2) << 16);
      write(0, name + "_DIV", 0x10 + below(40));
      write(0, name + "_CSR", 1 | below(8) << 1);
    }
    write(0, "pio0.INPUT_SYNC_BYPASS", bits());
    for (unsigned n = 0; n < 4; ++n) machine(0, n);
    // DMA fills the first FIFO, and empties it.
    for (unsigned i = 0; i < 64; ++i) {
      const uint32_t half = instruction(), word = half | instruction() << 16;
      acts.push_back({0, [i, word](PicoBoard& board) { board.write(kRam + 4 * i, word); }});
    }
    acts.push_back({0, [](PicoBoard& board) {
      const uint32_t fifos = board.address("pio0.TXF0");
      const auto start = [&](const std::string& channel, uint32_t from, uint32_t to, uint32_t control) {
        board.write("dma." + channel + "_READ_ADDR", from);
        board.write("dma." + channel + "_WRITE_ADDR", to);
        board.write("dma." + channel + "_TRANS_COUNT", 64);
        board.write("dma." + channel + "_CTRL_TRIG", 1 | 2 << 2 | control);
      };
      start("CH0", kRam, fifos, bit(4));                                       // DREQ 0
      start("CH1", fifos + 0x10, kRam + 0x400, bit(5) | 4 << 15 | 1 << 11);  // DREQ 4
    }});
    write(0, "pio0.IRQ0_INTE", bits() & 0xFFF);
    write(0, "pio0.CTRL", 0xF0 | (bits() & 0xF));
    unsigned at = 1;
    while ((at += 1 + below(24)) < kCycles) act(at);
    // So that all have looked at the counters, the pins' last levels and what they wait for in the same cycle.
    acts.push_back({kCycles, [](PicoBoard& board) { board.read("pwm.CH0_CTR"); }});
    write(kCycles, "gpio.INTR0", 0);
    write(kCycles, "pio0.FDEBUG", 0);
  }

  Played play(const How& how) const { return play_story(acts, kCycles, jumper, how); }
  // With a write in each cycle, which has nothing to do but keeps the PIO from skipping any.
  Played play_each_cycle() const {
    return play({.slice = 8, .each_cycle = [](PicoBoard& board) { board.write("pio0.FDEBUG", 0); }});
  }

 private:
  static void jumper(BoardSpec& board) { part_of(board, "gpio").params["jumpers"] = std::string("11:12"); }

  void act(unsigned cycle) {
    const unsigned n = below(4);
    const std::string of = std::to_string(n);
    switch (below(13)) {
      case 0:
      case 1: return write(cycle, "pio0.CTRL", below(3) == 0 ? bits() & 0xFFF : bits() & 0xF);
      case 2:
      case 3: return write(cycle, "pio0.SM" + of + "_INSTR", instruction());
      case 4: return write(cycle, "pio0.IRQ", bits() & 0xFF);
      case 5: return write(cycle, "pio0.IRQ_FORCE", bit(below(8)));
      case 6: {
        const uint32_t first = instruction();
        return write(cycle, "pio0.TXF" + of, first | instruction() << 16);
      }
      case 7: acts.push_back({cycle, [of](PicoBoard& board) { board.read("pio0.RXF" + of); }}); return;
      case 8: {
        const uint32_t pin = 12 + below(4), level = below(3);
        acts.push_back({cycle, [pin, level](PicoBoard& board) { board.input("gpio", 16 + pin, level); }});
        return;
      }
      case 9: {
        const uint32_t at = below(32), next = instruction();
        return write(cycle, "pio0.INSTR_MEM" + std::to_string(at), reads_pins(next) || starts_another(next) ? 0xA042 : next);
      }
      case 10: {
        const uint32_t slice = below(2), what = below(4);
        const std::string name = "pwm.CH" + std::to_string(slice);
        if (what == 0) return write(cycle, name + "_CSR", bits() & 0xF);
        if (what == 1) return write(cycle, name + "_CTR", below(8));
        if (what == 2) return write(cycle, name + "_TOP", 3 + below(40));
        const uint32_t first = below(20);
        return write(cycle, name + "_CC", first | below(20) << 16);
      }
      case 11: {
        const uint32_t pin = below(12);
        static constexpr std::array<uint32_t, 3> kFunctions = {4, 5, 6};
        return write(cycle, "gpio.GPIO" + std::to_string(pin) + "_CTRL", kFunctions[below(3)]);
      }
      default: return machine(cycle, n);
    }
  }
};

}  // namespace

TEST_CASE("rp2040 pio: random programs do the same in any slices, and from a snapshot") {
  for (unsigned seed = 577; seed < 599; ++seed) {  // an earlier version failed with the first and the last
    CAPTURE(seed);
    const PioStory story(seed);
    const Played expected = story.play_each_cycle();
    CHECK(expected.events.size() > 1);
    CHECK((story.play({.slice = 8}) == expected));
    CHECK((story.play({}) == expected));
    CHECK((story.play({.slice = 117}) == expected));
    CHECK((story.play({.snapshot_at = 8 * (1 + seed * 37 % (PioStory::kCycles - 1))}) == expected));
  }
}

// ── DMA against itself, beat by beat ──────────────────────────────────

namespace {

// Random channels on memory that is there twice, next to registers that do something at an access.
struct DmaStory : private Dice {
  static constexpr unsigned kCycles = 1200, kChannels = 5;
  static constexpr uint32_t kMemory = 0x2000'4000, kAliased = 0x0100'0000, kUsbMemory = 0x5010'0000;

  explicit DmaStory(unsigned seed) : Dice(seed), used_(1 + below(kChannels)) {
    for (uint32_t i = 0; i < 0x400; ++i) store(0, kMemory + 4 * i, bits(), 4);
    for (uint32_t i = 0; i < 32; ++i) store(0, kUsbMemory + 0xF80 + 4 * i, bits(), 4);
    const uint32_t slow = 2 + below(30);
    write(0, "dma.TIMER0", 1 << 16 | slow);
    write(0, "dma.TIMER1", 3 << 16 | 7);
    static constexpr std::array<uint32_t, 6> kSums = {0, 1, 2, 3, 0xE, 0xF};
    const auto [sniffed, sum, swaps] = draw(kChannels, 6u, 2u);
    write(0, "dma.SNIFF_CTRL", 1 | sniffed << 1 | kSums[sum] << 5 | swaps << 9);
    for (unsigned n = 0; n < used_; ++n) channel(0, n);
    unsigned at = 1;
    while ((at += 1 + below(160)) < kCycles) act(at);
  }

  Played play(const How& how) const { return play_story(acts, kCycles, twice, how); }

  std::vector<Act> acts;

 private:
  static void twice(BoardSpec& board) {
    board.aliases.push_back({.base = 0x2000'0000 + kAliased, .target = 0x2000'0000, .size = 0x42000});
  }

  void store(unsigned cycle, uint32_t address, uint32_t value, unsigned width) {
    acts.push_back({cycle, [=](PicoBoard& board) { board.write(address, value, width); }});
  }
  void write(unsigned cycle, const std::string& reg, uint32_t value) {
    acts.push_back({cycle, [reg, value](PicoBoard& board) { board.write(reg, value); }});
  }

  uint32_t memory() {
    const uint32_t alias = below(2) * kAliased;
    return kMemory + alias + below(0x200);
  }
  uint32_t source() {
    switch (below(20)) {
      case 0: return 0x1000'0000 + below(4) * 0x100'0000;  // flash
      case 1: return kUsbMemory + 0xF80 + below(0x7C);
      case 2: return 0x5040'0000;  // the streaming FIFO
      case 3: return 0x1400'0008 + 4 * below(4);  // XIP: STAT, and the counters of its cache
      case 4: return 0x5000'0438;  // SNIFF_DATA
      case 5: return below(4) == 0 ? 0x6000'0000 : 0x100;  // nothing, or the ROM
      default: return memory();
    }
  }
  uint32_t target() {
    switch (below(20)) {
      case 0: return 0x1400'0014 + 4 * below(2);  // XIP: STREAM_ADDR and STREAM_CTR
      case 1: return kUsbMemory + 0xF80 + below(0x7C);
      case 2: return kUsbMemory + 0xFF0;  // up to its end, or around in a ring
      case 3: return 0x5000'0438;
      case 4: return 0x5020'0010 + 4 * below(4);  // PIO0's FIFOs
      case 5: return below(4) == 0 ? 0x6000'0000 : 0x4005'800C;  // nothing, or the watchdog's SCRATCH0
      default: return memory();
    }
  }

  void channel(unsigned cycle, unsigned n) {
    const std::string name = "dma.CH" + std::to_string(n) + "_";
    static constexpr std::array<uint32_t, 8> kRequests = {63, 63, 63, 63, 63, 59, 60, 37};  // unpaced, timers, XIP's FIFO
    const auto [high, size, moves, moves_too, rings] = draw(2, 3, 8, 8, 2);
    uint32_t control = 1 | high << 1 | size << 2 | (moves != 0 ? bit(4) : 0) | (moves_too != 0 ? bit(5) : 0);
    if (rings == 0) {
      const auto [length, writes] = draw(9, 2);
      control |= (2 + length) << 6 | writes << 10;
    }
    const auto [next, request, quiet, swaps, sniffed] = draw(kChannels, 8u, 2u, 4u, 2u);
    control |= next << 11 | kRequests[request] << 15 | quiet << 21 | (swaps == 0 ? bit(22) : 0) | sniffed << 23;
    const uint32_t most = below(3) == 0 ? 300 : 24;
    const uint32_t from = source(), to = target(), count = 1 + below(most);
    write(cycle, name + "READ_ADDR", from);
    write(cycle, name + "WRITE_ADDR", to);
    write(cycle, name + "TRANS_COUNT", count);
    write(cycle, name + "CTRL_TRIG", control);
  }

  void act(unsigned cycle) {
    const std::string channel_name = "dma.CH" + std::to_string(below(used_)) + "_";
    switch (below(8)) {
      case 0: return write(cycle, "dma.CHAN_ABORT", 1u << below(kChannels));
      case 1: return write(cycle, "dma.MULTI_CHAN_TRIGGER", below(1u << kChannels));
      case 2: acts.push_back({cycle, [=](PicoBoard& board) { board.read(channel_name + "TRANS_COUNT"); }}); return;
      case 3: return write(cycle, "clocks.CLK_SYS_DIV", (1 + below(3)) << 8);
      case 4: {
        const uint32_t address = memory() & ~3u;
        return store(cycle, address, bits(), 4);
      }
      default: return channel(cycle, below(used_));
    }
  }

  const uint32_t used_;  // channels: only one that is alone moves items before their time
};

}  // namespace

TEST_CASE("rp2040 dma: random channels do the same in any slices, and from a snapshot") {
  for (unsigned seed = 20; seed < 30; ++seed) {  // some fail if a copy goes on past a ring's end, or overlaps in an alias
    CAPTURE(seed);
    const DmaStory story(seed);
    const Played expected = story.play({.slice = 8});
    CHECK((story.play({}) == expected));
    CHECK((story.play({.slice = 203}) == expected));
    CHECK((story.play({.snapshot_at = 8 * (1 + seed * 37 % (DmaStory::kCycles - 1))}) == expected));
  }
}

// ── PWM, PIO, GPIO and DMA together, whether or not somebody looks ────

namespace {

// Random settings of all four, which firmware goes on changing, and what it reads of them.
//
// Pins 0 to 3 are slices 0's and 1's, 12 to 15 those of 6 and 7, whose B can be inputs from outside, and 4 to
// 11 PIO0's.  Whenever DMA has fed one of PIO1's first machines, that turns pin 16, 17 or 18: so each
// item shows at its time, and nothing has looked at PWM.
struct ChipStory : Story {
  static constexpr unsigned kCycles = 500;
  static constexpr std::array<unsigned, 4> kSlices = {0, 1, 6, 7};
  static constexpr uint32_t kMovIsrPins = 0xA0C0, kPush = 0x8000, kNothing = 0xA042;  // mov y, y

  explicit ChipStory(unsigned seed) : Story(seed), jumpered_(below(4) == 0), odd_clock_(below(8) == 0) {
    program(below(8) == 0 ? below(2) : 2 + below(2));  // in most, nothing follows the pins
    functions(0);
    for (const unsigned slice : kSlices) pwm(0, slice);
    write(0, "pio0.INPUT_SYNC_BYPASS", bits());
    for (unsigned n = 0; n < 4; ++n) machine(0, n, /*plain=*/n < 2);
    recorders();
    write(0, "dma.TIMER0", 1 << 16 | (2 + below(20)));
    write(0, "dma.TIMER1", 3 << 16 | 7);
    for (unsigned i = 0; i < 16; ++i) {
      const auto [first, second] = draw(20, 20);
      store(kBeats + 4 * i, i & 1);
      store(kCompares + 4 * i, first | second << 16);
    }
    for (unsigned n = 0; n < 3; ++n) channel(0, n);
    write(0, "pio0.CTRL", 0xF0 | (bits() & 0xF));
    for (unsigned at = 1; at < kCycles; at += 1 + below(16)) act(at);
    std::erase_if(acts, [](const Act& act) { return act.cycle >= kCycles; });
    std::ranges::stable_sort(acts, {}, &Act::cycle);
    for (const unsigned slice : kSlices) read(kCycles, "pwm.CH" + std::to_string(slice) + "_CTR");
    acts.push_back({kCycles, show_registers});
  }

  // At once from each act to the next, and nobody follows PWM's pins but who does in the story.
  Played play(const How& how = {}) const { return play_story(acts, kCycles, wiring(), how); }
  // One of PIO1's machines follows all pins.  None changes within a cycle.
  Played play_watched() const {
    std::vector<Act> all = acts;
    const auto watch = [](PicoBoard& board) {
      board.write("pio1.INSTR_MEM31", 0xA020);  // mov x, pins
      board.write("pio1.SM3_EXECCTRL", 31 << 12 | 31 << 7);
      board.write("pio1.SM3_INSTR", 31);
      board.write("pio1.CTRL", 0xF);
    };
    all.insert(std::ranges::upper_bound(all, 0u, {}, &Act::cycle), {0, watch});
    return play_story(all, kCycles, wiring(), {.slice = 8, .each_cycle = [odd = odd_clock_](PicoBoard& board) {
      const uint32_t before = board.read("sio.GPIO_IN");
      board.run_ns(6);
      if (!odd && board.read("sio.GPIO_IN") != before) board.note("changes within a cycle", before);
    }});
  }
  // In each cycle, PIO0's first machines get an instruction that does nothing.  Adds the DMA items
  // that a PWM's wraps have asked for to `by_wraps`.
  Played play_with_nothing_forced(unsigned& by_wraps) const {
    return play({.each_cycle = [&by_wraps, left = std::array<uint32_t, 3>{}](PicoBoard& board) mutable {
      for (unsigned n = 0; n < 3; ++n) {
        const std::string name = "dma.CH" + std::to_string(n) + "_";
        const uint32_t request = board.peek(name + "AL1_CTRL") >> 15 & 0x3F;
        const uint32_t before = std::exchange(left[n], board.peek(name + "TRANS_COUNT"));
        if (request >= 24 && request < 32 && before == left[n] + 1) ++by_wraps;
      }
      for (const std::string name : {"pio0.SM0_", "pio0.SM1_"}) {
        if (board.peek(name + "EXECCTRL") >> 31 == 0) board.write(name + "INSTR", kNothing);
      }
    }});
  }

  // clk_sys has cycles of 8, 16 or 32 ns.
  bool has_whole_cycles() const { return !odd_clock_; }

 private:
  static constexpr uint32_t kBeats = kRam, kCompares = kRam + 0x100, kCopies = kRam + 0x200;

  TestBoard::Change wiring() const {
    return [jumpered = jumpered_](BoardSpec& board) {
      if (jumpered) part_of(board, "gpio").params["jumpers"] = std::string("1:13");
    };
  }
  static void show_registers(PicoBoard& board) {
    for (const std::string part : {"pwm", "pio0", "dma", "gpio", "pads_bank0"}) {
      for (const rp2040::Register& r : dynamic_cast<rp2040::Model&>(*board.system().find(part)).registers()) {
        board.note(part + "." + r.name, board.peek(part + "." + r.name));
      }
    }
    for (const std::string reg : {"sio.GPIO_IN", "pio1.FLEVEL", "pio1.FDEBUG"}) board.note(reg, board.peek(reg));
    for (unsigned i = 0; i < 64; ++i) board.note("copy", board.read(kCopies + 4 * i));
  }

  void store(uint32_t address, uint32_t value) {
    acts.push_back({0, [=](PicoBoard& board) { board.write(address, value); }});
  }
  void read(unsigned cycle, const std::string& reg) {
    acts.push_back({cycle, [reg](PicoBoard& board) { board.note(reg, board.read(reg)); }});
  }
  // What a machine sees of the pins at this instant.
  void sample(unsigned cycle) {
    const std::string n = std::to_string(below(4));
    write(cycle, "pio0.SM" + n + "_INSTR", kMovIsrPins);
    write(cycle, "pio0.SM" + n + "_INSTR", kPush);
    read(cycle, "pio0.RXF" + n);
  }

  void functions(unsigned cycle) {
    for (unsigned pin = 0; pin < 19; ++pin) {
      write(cycle, "gpio.GPIO" + std::to_string(pin) + "_CTRL", pin >= 16 ? 7 : pin >= 4 && pin < 12 ? 6 : 4);
    }
  }
  void pwm(unsigned cycle, unsigned slice) {
    const std::string name = "pwm.CH" + std::to_string(slice);
    write(cycle, name + "_DIV", divider());
    write(cycle, name + "_TOP", below(4) == 0 ? below(4) : below(60));
    write(cycle, name + "_CC", compares());
    write(cycle, name + "_CSR", control());
  }
  uint32_t divider() {
    static constexpr std::array<uint32_t, 5> kDividers = {0x10, 0x18, 0x14, 0x2B, 0x20};
    const auto [which, any] = draw(8, 80);
    return which < 5 ? kDividers[which] : 0x10 + any;
  }
  uint32_t compares() {
    const auto [first, second] = draw(30, 30);
    return first | second << 16;
  }
  uint32_t control() {  // on, and in some free-running, correct in phase, inverted
    const auto [how, gated, mode] = draw(8, 4, 4);
    return 1 | how << 1 | (gated == 0 ? mode << 4 : 0);
  }

  // PIO1: pull; out pins, 1.
  void recorders() {
    write(0, "pio1.INSTR_MEM0", 0x80A0);
    write(0, "pio1.INSTR_MEM1", 0x6001);
    for (unsigned n = 0; n < 3; ++n) {
      const std::string name = "pio1.SM" + std::to_string(n);
      write(0, name + "_EXECCTRL", 1 << 12);
      write(0, name + "_SHIFTCTRL", 3 << 18);
      write(0, name + "_PINCTRL", 1 << 26 | (16 + n) << 5);
      write(0, name + "_INSTR", 0xE081);  // set pindirs, 1
      write(0, name + "_PINCTRL", 1 << 20 | (16 + n));
    }
    write(0, "pio1.CTRL", 7);
  }
  uint32_t request() {  // a PWM's wrap, or a pacing timer
    const auto [which, slice] = draw(5, 4);
    return which < 3 ? 24 + kSlices[slice] : 56 + which;
  }
  void channel(unsigned cycle, unsigned n) {
    const std::string name = "dma.CH" + std::to_string(n) + "_", to = std::to_string(n);
    const auto [kind, slice, count, next] = draw(4, 4, 24, 8);
    const std::string counter = "pwm.CH" + std::to_string(kSlices[slice]);
    // In some: new compares for PWM, or copies of a counter.
    const uint32_t from = kind == 0 ? kCompares : kBeats;
    const uint32_t moves = kind == 1 ? bit(5) : bit(4) | 6 << 6;
    acts.push_back({cycle, [=](PicoBoard& board) {
      board.write(name + "READ_ADDR", kind == 1 ? board.address(counter + "_CTR") : from);
      board.write(name + "WRITE_ADDR", kind == 0   ? board.address(counter + "_CC")
                                       : kind == 1 ? kCopies + 0x40 * n
                                                   : board.address("pio1.TXF" + to));
    }});
    write(cycle, name + "TRANS_COUNT", 1 + (kind == 1 ? count % 16 : count));
    write(cycle, name + "CTRL_TRIG", 1 | 2 << 2 | moves | (next < 3 ? next : n) << 11 | request() << 15);
  }

  void act(unsigned cycle) {
    const unsigned slice = kSlices[below(4)];
    const std::string of_slice = "pwm.CH" + std::to_string(slice), machine_name = "pio0.SM" + std::to_string(below(4));
    switch (below(24)) {
      case 0: return write(cycle, of_slice + "_CSR", control() | (below(2) << 6 << below(2)));  // PH_RET or PH_ADV
      case 1: return write(cycle, of_slice + "_CTR", below(30));
      case 2: return write(cycle, of_slice + "_TOP", below(60));
      case 3: return write(cycle, of_slice + "_CC", compares());
      case 4: return write(cycle, of_slice + "_DIV", divider());
      case 5: return write(cycle, "pwm.EN", 0xC3 & ~(below(3) == 0 ? bit(slice) : 0));
      case 6: return write(cycle, "pwm.INTR", bits() & 0xFF);
      case 7: return read(cycle, of_slice + "_CTR");
      case 8: return read(cycle, "pwm.INTR");
      case 9: return read(cycle, "sio.GPIO_IN");
      case 10:
      case 11: return sample(cycle);
      case 12:
      case 13: return channel(cycle, below(3));
      case 14: {  // another request for a channel that may run
        const auto [n, next] = draw(3, 3);
        return write(cycle, "dma.CH" + std::to_string(n) + "_AL1_CTRL", 1 | 2 << 2 | bit(4) | 6 << 6 | next << 11 | request() << 15);
      }
      case 15: return write(cycle, "dma.TIMER0", (1 + below(3)) << 16 | (2 + below(20)));
      case 16: {  // the outside, on any pin of PWM's too
        static constexpr std::array<uint32_t, 6> kPins = {0, 1, 12, 13, 14, 15};
        const auto [pin, level] = draw(6, 3);
        acts.push_back({cycle, [=](PicoBoard& board) { board.input("gpio", 16 + kPins[pin], level); }});
        return below(2) == 0 ? sample(cycle + below(4)) : void();
      }
      case 17: {  // another function, or an override
        const auto [pin, function, how, in] = draw(16, 3, 4, 4);
        write(cycle, "gpio.GPIO" + std::to_string(pin) + "_CTRL", (4 + function) | how << 8 | (in == 0 ? 1 << 16 : 0));
        return sample(cycle);
      }
      case 18: {  // pulls, the input's and the output's enable
        const auto [pin, pulls, off] = draw(16, 4, 4);
        const uint32_t enables = off == 0 ? 0 : off == 1 ? 0xC0 : 0x40;
        return write(cycle, "pads_bank0.GPIO" + std::to_string(pin), pulls << 2 | enables);
      }
      case 19: return reset(cycle);
      case 20: return write(cycle, machine_name + "_INSTR", instruction());
      case 21: return write(cycle, "pio0.CTRL", below(3) == 0 ? bits() & 0xFFF : bits() & 0xF);
      case 22: {
        const auto [what, flags, fifo] = draw(4, 256, 4);
        if (what == 0) return write(cycle, "pio0.IRQ_FORCE", flags);
        if (what == 1) return write(cycle, "pio0.IRQ", flags);
        const uint32_t first = instruction();
        return write(cycle, "pio0.TXF" + std::to_string(fifo), first | instruction() << 16);
      }
      default: {
        const auto [what, value] = draw(4, 256);
        if (what == 0) return write(cycle, "gpio.PROC0_INTE0", below(2) == 0 ? value : 0);
        if (what == 1) return read(cycle, "gpio.INTR0");
        if (what == 2) return write(cycle, "gpio.INTR0", 0xCCCC'CCCC);
        static constexpr std::array<uint32_t, 4> kOdd = {0x100, 0x180, 0x300, 0x133};
        return write(cycle, "clocks.CLK_SYS_DIV", odd_clock_ ? kOdd[value % 4] : 0x100 << value % 3);
      }
    }
  }
  // One of the parts, which gets settings again later.
  void reset(unsigned cycle) {
    static constexpr std::array<unsigned, 3> kParts = {5, 8, 14};  // IO_BANK0, PADS_BANK0, PWM
    const auto [which, lasts, then] = draw(3, 6, 3);
    write(cycle, "resets.RESET", bit(kParts[which]));
    sample(cycle + then);
    const unsigned at = cycle + then + lasts;
    write(at, "resets.RESET", 0);
    if (which == 0) functions(at);
    if (which == 2) {
      for (const unsigned slice : kSlices) pwm(at, slice);
    }
  }

  const bool jumpered_, odd_clock_;
};

}  // namespace

// The values that each output takes on, and when.  Of one instant only the last counts: the parts take
// that instant's turns in an order that depends on who waits for something then.
static std::map<std::string, std::map<Time, std::string>> outputs(const std::vector<std::string>& events) {
  std::map<std::string, std::map<Time, std::string>> all;
  for (const std::string& event : events) {
    const size_t space = event.find(' '), equals = event.find('=');
    all[event.substr(space + 1, equals - space - 1)][std::stoull(event)] = event.substr(equals + 1);
  }
  for (auto& [output, values] : all) {
    std::string before;
    std::erase_if(values, [&before](const auto& value) { return std::exchange(before, value.second) == value.second; });
  }
  return all;
}

TEST_CASE("rp2040: random PWM, PIO, GPIO and DMA do the same whether or not anybody looks, and from a snapshot") {
  std::vector<unsigned> seeds = {35, 59, 67, 87, 109, 118, 172};  // the first with some rare cases
  for (unsigned seed = 1; seed <= 20; ++seed) seeds.push_back(seed);
  unsigned by_wraps = 0;
  for (const unsigned seed : seeds) {
    CAPTURE(seed);
    const ChipStory story(seed);
    const Played expected = story.play(), watched = story.play_watched(), forced = story.play_with_nothing_forced(by_wraps);
    CHECK(expected.events.size() > 1);
    CHECK((outputs(watched.events) == outputs(expected.events)));
    CHECK((watched.seen == expected.seen));
    CHECK((outputs(forced.events) == outputs(expected.events)));
    CHECK((forced.seen == expected.seen));
    CHECK((story.play({.slice = 1 + seed * 7 % 60}) == expected));
    CHECK((story.play({.snapshot_at = 1 + seed * 1013 % (8 * ChipStory::kCycles - 1)}) == expected));
    if (!story.has_whole_cycles()) continue;
    CHECK(std::ranges::all_of(expected.events, [&](const std::string& event) {
      return (std::stoull(event) - expected.start) % 8 == 0;
    }));
  }
  CHECK(by_wraps > 100);  // or all of them would do without, and be the same
}
