// The peripherals of the RISC-V boards: what they send and when, their
// interrupts, and the clocks they run off.  The test is the bus master; the
// core sleeps, at 1 GHz on `virt`, so that a cycle is a nanosecond.
#include <doctest/doctest.h>

#include <format>
#include <map>

#include "costar/devices.hpp"
#include "costar/target/board_file.hpp"
#include "costar_uart.h"
#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

BoardSpec hifive1_with_ram() {
  BoardSpec spec = load_board(COSTAR_BOARDS_DIR "/hifive1.toml");
  for (MemorySpec& memory : spec.memories) {
    if (memory.name == "dtim") memory.size = 0x1'0000;
  }
  return spec;
}

struct Bench : Machine {
  explicit Bench(const BoardSpec& spec = board()) : Machine(Program()({kWfi, kSelf}), spec) { run(10); }

  void write(uint32_t address, uint32_t value, unsigned width = 4) { REQUIRE(system.bus().write(address, width, value)); }
  uint32_t read(uint32_t address, unsigned width = 4) {
    uint32_t value = 0;
    REQUIRE(system.bus().read(address, width, value));
    return value;
  }
  // The PLIC's pending bit of `source`, taken from its register.
  bool pending(uint32_t source) { return (word(kPlic + 0x1000 + source / 32 * 4) >> source % 32 & 1) != 0; }
  std::vector<std::string> sent(const std::string& device) {
    std::vector<std::string> events;
    for (const std::string& event : out.events) {
      if (event.find(" " + device) != std::string::npos) events.push_back(event);
    }
    return events;
  }
};

constexpr uint32_t kCoreTimer = 0x7000'3000, kTimerLoad = kCoreTimer, kTimerValue = kCoreTimer + 0x04,
                   kTimerControl = kCoreTimer + 0x08, kTimerPrescale = kCoreTimer + 0x0C, kTimerClear = kCoreTimer + 0x10,
                   kTimerRaw = kCoreTimer + 0x14, kTimerMasked = kCoreTimer + 0x18;
constexpr unsigned kCoreTimerIrq = 30;

// `virt` with a CoreTimer; at 1 GHz one of its clocks is a nanosecond.
BoardSpec with_coretimer(int64_t hz = 1'000'000'000) {
  BoardSpec spec = board();
  spec.peripherals.push_back({.type = "miv-coretimer", .name = "timer0", .base = kCoreTimer, .size = 0x1000,
                              .irqs = {kCoreTimerIrq}, .params = {{"clock_hz", hz}}});
  return spec;
}

struct CoreTimerBench : Bench {
  explicit CoreTimerBench(int64_t hz = 1'000'000'000) : Bench(with_coretimer(hz)) {
    write(kPlic + 4 * kCoreTimerIrq, 1);
    write(kPlic + 0x2000, 1u << kCoreTimerIrq);
  }
  // Takes the interrupt at the PLIC and completes it: 0 if there is none, and
  // it is there again at once while the timer's line is high.
  uint32_t take() {
    const uint32_t source = read(kPlic + 0x20'0004);
    write(kPlic + 0x20'0004, source);
    return source;
  }
  uint32_t count() { return read(kTimerValue); }
};

constexpr uint32_t kGpio = 0x1001'2000, kUart0 = 0x1001'3000, kPwm0 = 0x1001'5000, kPrci = 0x1000'8000, kAon = 0x1000'0000;

}  // namespace

TEST_CASE("Mi-V: both CoreTimers interrupt at fixed priority, timer0 wins a tie") {
  Bench bench(load_board(COSTAR_BOARDS_DIR "/miv.toml"));
  constexpr uint32_t plic = 0x4000'0000, claim = plic + 0x20'0004;
  bench.write(plic + 0x2000, 3u << 30);
  bench.write(plic + 30 * 4, 0);  // neither write changes a priority
  bench.write(plic + 31 * 4, 7);
  CHECK(bench.read(plic) == 0);
  CHECK(bench.read(plic + 30 * 4) == 1);
  CHECK(bench.read(plic + 31 * 4) == 1);
  for (const uint32_t base : {0x7000'3000u, 0x7000'4000u}) {
    bench.write(base, 33);
    bench.write(base + 8, 7);  // one shot, interrupt enabled
  }
  bench.run(2000);
  CHECK(bench.read(claim) == 30);
  CHECK(bench.read(claim) == 31);
  CHECK(bench.read(claim) == 0);
}

TEST_CASE("NS16550: bytes go out a byte time apart, and the line status says so") {
  Bench bench;
  bench.write(kUart + 3, 0x83, 1);  // divisor latch, 8 bits
  bench.write(kUart, 2, 1);
  bench.write(kUart + 3, 0x03, 1);
  bench.write(kUart + 2, 0x01, 1);  // FIFOs
  const Time start = bench.system.now();
  for (const uint32_t byte : {0x41, 0x42, 0x43}) bench.write(kUart, byte, 1);
  CHECK((bench.read(kUart + 5, 1) & 0x60) == 0);
  // 10 bits of 16 * 2 clocks at 3.6864 MHz are 86.8 us.
  constexpr Time kByte = 86'806;
  bench.run(start + 3 * kByte - 10);
  CHECK((bench.read(kUart + 5, 1) & 0x60) == 0x20);  // the last is in the shift register
  bench.run(start + 3 * kByte + 10);
  CHECK((bench.read(kUart + 5, 1) & 0x60) == 0x60);
  CHECK(bench.sent("uart0") == std::vector<std::string>{std::format("{} uart0 tx 41", start),
                                                        std::format("{} uart0 tx 42", start + kByte),
                                                        std::format("{} uart0 tx 43", start + 2 * kByte)});
}

TEST_CASE("NS16550: the receive trigger, its timeout and overruns") {
  Bench bench;
  bench.write(kUart + 3, 0x03, 1);
  bench.write(kUart + 2, 0x41, 1);  // FIFOs, trigger at 4
  bench.write(kUart + 1, 0x05, 1);  // received, line errors
  constexpr Time kByte = 43'403;
  const auto id = [&] { return bench.read(kUart + 2, 1) & 0xF; };
  bench.system.receive("uart0", {1, 2, 3});
  bench.run(bench.system.now() + 3 * kByte);
  CHECK(id() == 1);  // none
  CHECK(!bench.pending(10));
  bench.run(bench.system.now() + 4 * kByte);
  CHECK(id() == 12);  // timeout
  CHECK(bench.pending(10));
  for (uint32_t expected : {1, 2, 3}) CHECK(bench.read(kUart, 1) == expected);
  CHECK(id() == 1);

  bench.system.receive("uart0", Frame(17, 9));
  bench.run(bench.system.now() + 4 * kByte);
  CHECK(id() == 4);
  bench.run(bench.system.now() + 20 * kByte);
  CHECK(id() == 6);
  CHECK((bench.read(kUart + 5, 1) & 3) == 3);  // data, overrun
  CHECK((bench.read(kUart + 5, 1) & 3) == 1);
}

TEST_CASE("NS16550: LSR has what was wrong with the byte that is next") {
  Bench bench;
  bench.write(kUart + 3, 0x1B, 1);  // even parity
  bench.write(kUart + 2, 0x01, 1);
  bench.system.receive("uart0", {1});
  bench.system.receive("uart0", {2}, COSTAR_UART_FRAMING);
  bench.system.receive("uart0", {3}, COSTAR_UART_PARITY);
  bench.system.receive("uart0", {0}, COSTAR_UART_BREAK);
  bench.run(bench.system.now() + 5 * 50'000);
  const auto next = [&] {
    const uint32_t status = bench.read(kUart + 5, 1) & 0x1F;
    return status << 8 | bench.read(kUart, 1);
  };
  CHECK(next() == 0x0101);
  CHECK(next() == 0x0902);
  CHECK(next() == 0x0503);
  CHECK(next() == 0x1900);
  CHECK((bench.read(kUart + 5, 1) & 0x1F) == 0);
}

TEST_CASE("what a UART can't do stops the machine") {
  Bench loopback, breaks;
  loopback.write(kUart + 4, 0x10, 1);
  CHECK(loopback.system.stopped());
  breaks.write(kUart + 3, 0x43, 1);
  CHECK(breaks.system.stopped());
}

TEST_CASE("SiFive UART: divisor, watermarks and a FIFO of 8") {
  Bench bench(hifive1_with_ram());
  bench.write(kUart0 + 0x18, 143);         // 14.4 MHz / 144 = 100000 baud
  bench.write(kUart0 + 0x08, 1 << 16 | 1);  // interrupt when empty
  bench.write(kUart0 + 0x10, 1);
  CHECK(bench.pending(3));
  const Time start = bench.system.now();
  for (uint32_t byte = 0; byte < 10; ++byte) bench.write(kUart0, byte);
  CHECK(bench.read(kUart0) == 1u << 31);  // one is on the line, 8 wait, one was lost
  bench.run(start + milliseconds(2));
  const std::vector<std::string> sent = bench.sent("uart0");
  REQUIRE(sent.size() == 9);
  CHECK(sent[0] == std::format("{} uart0 tx 00", start));
  CHECK(sent[8] == std::format("{} uart0 tx 08", start + 8 * 100'000));

  bench.write(kUart0 + 0x0C, 1);
  bench.system.receive("uart0", {0x55});
  CHECK(bench.read(kUart0 + 4) == 0x55);
  // It tells of nothing that is wrong with a byte, but one that is lost isn't there.
  bench.system.receive("uart0", {0x56}, COSTAR_UART_OVERRUN);
  bench.run(bench.system.now() + milliseconds(1));
  bench.system.receive("uart0", {0x57}, COSTAR_UART_FRAMING);
  bench.run(bench.system.now() + milliseconds(1));
  CHECK(bench.read(kUart0 + 4) == 0x57);
  CHECK(bench.read(kUart0 + 4) == 1u << 31);
}

TEST_CASE("SiFive PRCI: the PLL sets the clock of the core and its peripherals") {
  Bench bench(hifive1_with_ram());
  // 16 MHz / 2 * 80 / 2 = 320 MHz.
  bench.write(kPrci + 0x08, 1 << 16 | 1 << 17 | 1 << 10 | 39 << 4 | 1);
  const uint64_t cycles = bench.system.core().cycles();
  const Time start = bench.system.now();
  bench.run(start + 1'000'000);
  CHECK(bench.system.core().cycles() - cycles == 320'000);
  bench.write(kUart0 + 0x08, 1);
  bench.write(kUart0 + 0x18, 319);  // a megabaud
  const Time sending = bench.system.now();
  bench.write(kUart0, 1), bench.write(kUart0, 2);
  bench.run(sending + 20'000);
  CHECK(bench.sent("uart0").back() == std::format("{} uart0 tx 02", sending + 10'000));
  bench.write(kPrci + 0x04, 0);  // the crystal that the core runs off
  CHECK(bench.system.stopped());
}

TEST_CASE("SiFive GPIO: outputs, inputs, pull-ups and edges") {
  Bench bench(hifive1_with_ram());
  bench.write(kGpio + 0x08, 1 << 5);
  bench.write(kGpio + 0x0C, 1 << 5);
  CHECK(bench.sent("gpio0").back().ends_with("gpio0[1]=32"));
  bench.write(kGpio + 0x04, 1 << 9 | 1 << 10);  // inputs
  bench.write(kGpio + 0x10, 1 << 9);            // pull-up
  CHECK(bench.read(kGpio) == 1 << 9);
  bench.write(kGpio + 0x20, 1 << 9);  // falling edges of pin 9: interrupt 17
  CHECK(!bench.pending(17));
  bench.system.input("gpio0", 32 + 9, 0);
  CHECK(bench.pending(17));
  CHECK(bench.read(kGpio) == 0);
  bench.system.input("gpio0", 32 + 9, 2);  // let go: the pull-up again
  CHECK(bench.read(kGpio) == 1 << 9);
}

TEST_CASE("SiFive GPIO: a resistor outside is weaker than a driver, and as good as the pin's own") {
  Bench bench(hifive1_with_ram());
  bench.write(kGpio + 0x04, 1 << 9);
  const auto level = [&](uint32_t outside) {
    bench.system.input("gpio0", 32 + 9, outside);
    return bench.read(kGpio) >> 9 & 1;
  };
  CHECK(level(static_cast<uint32_t>(Level::PulledHigh)) == 1);
  CHECK(level(static_cast<uint32_t>(Level::PulledLow)) == 0);
  bench.write(kGpio + 0x10, 1 << 9);  // pull-up
  CHECK(level(static_cast<uint32_t>(Level::PulledLow)) == 0);
  CHECK(level(static_cast<uint32_t>(Level::Floating)) == 1);
  bench.write(kGpio + 0x0C, 1 << 9);  // driven high, then low
  bench.write(kGpio + 0x08, 1 << 9);
  CHECK(level(static_cast<uint32_t>(Level::PulledLow)) == 1);
  bench.write(kGpio + 0x0C, 0);
  CHECK(level(static_cast<uint32_t>(Level::PulledHigh)) == 0);
}

TEST_CASE("SiFive PWM: period and pulse for the outside, and interrupts at the comparators") {
  Bench bench(hifive1_with_ram());
  const Time start = bench.system.now();
  bench.write(kPwm0 + 0x20, 143);  // period of 144 cycles: 10 us
  bench.write(kPwm0 + 0x24, 36);
  bench.write(kPwm0, 1 << 12 | 1 << 9);
  const std::vector<std::string> shown = bench.sent("pwm0");
  std::map<std::string, std::string> last;
  for (const std::string& event : shown) {
    const size_t equals = event.find('=');
    last[event.substr(event.find("pwm0"), equals - event.find("pwm0"))] = event.substr(equals + 1);
  }
  CHECK(last["pwm0[3]"] == "10000");
  CHECK(last["pwm0[4]"] == "7500");
  CHECK(!bench.pending(41));
  bench.run(start + 2'400 - 70);  // which may end a cycle later
  CHECK(!bench.pending(41));
  bench.run(start + 2'600);
  CHECK(bench.pending(41));
  bench.write(kPwm0, 1 << 16);  // centred: unsupported
  CHECK(bench.system.stopped());
}

namespace {

constexpr uint32_t kPwmScaled = 0x10, kPwmCompare = 0x20;
constexpr uint32_t kPwmSticky = 1 << 8, kPwmZero = 1 << 9, kPwmDeglitch = 1 << 10, kPwmRuns = 1 << 12;

// PWM0 at 14.4 MHz: a cycle is 69.4 ns, its comparators have 8 bits and interrupt
// at 40 to 43.  A run may end two cycles late.
struct PwmBench : Bench {
  PwmBench() : Bench(hifive1_with_ram()) {}
  void compare(unsigned n, uint32_t value) { write(kPwm0 + kPwmCompare + 4 * n, value); }
  void start(uint32_t config) {
    begun = system.now();
    write(kPwm0, config);
  }
  void run_to_cycle(uint64_t cycle) { run(begun + cycle * 1'000'000'000 / 14'400'000 + 1); }
  uint32_t high() { return read(kPwm0) >> 28; }

  Time begun = 0;
};

}  // namespace

TEST_CASE("SiFive PWM: sticky interrupts stay until firmware clears them in pwmcfg") {
  PwmBench bench;
  bench.compare(0, 143);
  bench.compare(1, 36);
  bench.compare(2, 200);  // never reached
  constexpr uint32_t kConfig = kPwmRuns | kPwmZero | kPwmSticky;
  bench.start(kConfig);
  bench.run_to_cycle(32);
  CHECK(bench.high() == 0);
  bench.run_to_cycle(40);
  CHECK(bench.high() == 0b0010);
  CHECK(bench.pending(41));
  CHECK(!bench.pending(40));
  // Comparator 0 is high for one cycle in 144, which nobody looks at.
  bench.run_to_cycle(150);
  CHECK(bench.read(kPwm0 + kPwmScaled) < 36);
  CHECK(bench.high() == 0b0011);
  CHECK(bench.pending(40));
  bench.write(kPwm0, kConfig | 0b0010u << 28);  // clears one
  CHECK(bench.high() == 0b0010);
  bench.write(kPwm0, kConfig);
  CHECK(bench.high() == 0);
  bench.run_to_cycle(144 + 40);
  CHECK(bench.high() == 0b0010);
  bench.write(kPwm0, kConfig);  // while the count is past it: it is set again
  CHECK(bench.high() == 0b0010);
  bench.write(kPwm0, 1u << 28 | kConfig);  // firmware may set one
  CHECK(bench.high() == 0b0011);
  bench.compare(1, 140);
  CHECK(bench.high() == 0b0011);
  bench.write(kPwm0, kConfig & ~kPwmSticky);
  CHECK(bench.high() == 0);
}

TEST_CASE("SiFive PWM: a deglitched interrupt doesn't fall before the counter starts over") {
  PwmBench bench;
  bench.compare(0, 143);
  bench.compare(1, 36);
  bench.start(kPwmRuns | kPwmZero | kPwmDeglitch);
  bench.run_to_cycle(50);
  CHECK(bench.high() == 0b0010);
  bench.compare(1, 100);
  CHECK(bench.high() == 0b0010);
  bench.run_to_cycle(138);
  CHECK(bench.high() == 0b0010);
  bench.run_to_cycle(150);
  CHECK(bench.high() == 0);
  bench.run_to_cycle(144 + 95);
  CHECK(bench.high() == 0);
  bench.run_to_cycle(144 + 105);
  CHECK(bench.high() == 0b0010);
  bench.compare(0, 50);  // the count is past it: a new period
  CHECK(bench.read(kPwm0 + kPwmScaled) == 0);
  CHECK(bench.high() == 0);
}

TEST_CASE("SiFive PWM: without pwmzerocmp a period is the comparators' whole range") {
  PwmBench bench;
  bench.compare(1, 0x80);
  for (const uint32_t mode : {0u, kPwmDeglitch}) {
    bench.write(kPwm0 + 0x08, 0);
    bench.start(kPwmRuns | mode);
    bench.run_to_cycle(0x90);
    CHECK(bench.high() == 0b0010);
    bench.run_to_cycle(0x110);
    CHECK(bench.high() == 0);
    bench.run_to_cycle(0x190);
    CHECK(bench.high() == 0b0010);
  }
}

TEST_CASE("SiFive PWM: slices of time and a snapshot change nothing about sticky interrupts") {
  const auto begin = [](PwmBench& bench) {
    bench.compare(0, 143);
    bench.compare(1, 36);
    bench.start(kPwmRuns | kPwmZero | kPwmSticky);
  };
  PwmBench whole, sliced, second;
  for (PwmBench* bench : {&whole, &sliced}) begin(*bench);
  constexpr Time kEnd = 30'000;
  whole.run(kEnd);
  for (Time at = 1'000; at < kEnd; at += 700) {
    sliced.run(at);
    sliced.high();
    if (at == 3'800) second.system.restore(sliced.system.save());
  }
  sliced.run(kEnd);
  second.run(kEnd);
  CHECK(sliced.system.save() == whole.system.save());
  CHECK(second.system.save() == whole.system.save());
  CHECK(second.high() == 0b0011);
}

TEST_CASE("SiFive AON: the watchdog resets the chip unless it is fed") {
  Bench bench(hifive1_with_ram());
  const auto unlocked = [&](uint32_t offset, uint32_t value) {
    bench.write(kAon + 0x1C, 0x51F15E);
    bench.write(kAon + offset, value);
  };
  unlocked(0x20, 32);                // compare: about 1 ms
  unlocked(0x00, 1 << 8 | 1 << 12);  // reset, always counting
  bench.write(kAon + 0x80, 1234);    // backup registers lose their value with the chip's reset
  const Time start = bench.system.now();
  bench.run(start + 900'000);
  unlocked(0x18, 0xD09F00D);
  bench.run(start + 1'800'000);
  CHECK(bench.sent("watchdog").empty());
  bench.run(start + 2'000'000);
  CHECK(bench.sent("watchdog").size() == 1);
  CHECK(bench.read(kAon) == 0);

  unlocked(0x148, 1);  // pmusleep
  CHECK(bench.system.stopped());
}

// ── The FE310's SPI and I2C ───────────────────────────────────────────

namespace {

constexpr uint32_t kSpi1 = 0x1002'4000, kI2c0 = 0x1001'6000;
constexpr uint32_t kSpiTransmit = 0x48, kSpiReceive = 0x4C, kSpiSelectMode = 0x18, kSpiEmpty = 1u << 31;
constexpr uint32_t kI2cControl = 0x08, kI2cData = 0x0C, kI2cCommand = 0x10;

// The bytes of the last frame sent on a device.
std::string last_frame(Bench& bench, const std::string& device) {
  const std::vector<std::string> all = bench.sent(device);
  REQUIRE_FALSE(all.empty());
  return all.back().substr(all.back().find(device) + device.size() + 1);
}

}  // namespace

TEST_CASE("SiFive SPI: a byte is a request, and HOLD keeps the part selected") {
  Bench bench(hifive1_with_ram());
  const uint64_t hz = 14'400'000;
  bench.write(kSpi1 + 0x70, 2);  // interrupt on received data
  bench.write(kSpi1 + kSpiSelectMode, 2);
  const Time start = bench.system.now();
  bench.write(kSpi1 + kSpiTransmit, 0x9F);
  bench.write(kSpi1 + kSpiTransmit, 0x00);
  CHECK(last_frame(bench, "spi1") == "tx 00 01 01 00 01 00 01 9f");
  CHECK(bench.read(kSpi1 + kSpiReceive) == kSpiEmpty);
  bench.system.receive("spi1", {0, 1, 0, 0xAA});
  // 8 bits of 8 clocks.
  bench.run(start + 64'000'000'000ull / hz - 100);
  CHECK_FALSE(bench.pending(6));
  bench.run(start + 64'000'000'000ull / hz + 100);
  CHECK(bench.pending(6));
  CHECK(bench.read(kSpi1 + kSpiReceive) == 0xAA);
  CHECK(last_frame(bench, "spi1") == "tx 00 02 00 00 01 00 01 00");  // the same transaction
  bench.system.receive("spi1", {0, 2, 0, 0x55});
  bench.run(start + 2 * 64'000'000'000ull / hz + 200);
  CHECK(bench.read(kSpi1 + kSpiReceive) == 0x55);
  bench.write(kSpi1 + kSpiSelectMode, 0);
  CHECK(last_frame(bench, "spi1") == "tx 00 03 02 00 00 00 00");
  bench.write(kSpi1 + kSpiTransmit, 0x01);
  CHECK(last_frame(bench, "spi1") == "tx 00 04 03 00 01 00 01 01");  // AUTO: alone
  bench.write(kSpi1 + 0x40, 8 << 16 | 2);  // quad
  CHECK(bench.system.stopped());
}

TEST_CASE("SiFive SPI: txdata takes a byte, as Freedom Metal writes it") {
  Bench bench(hifive1_with_ram());
  const Time start = bench.system.now();
  bench.write(kSpi1 + kSpiTransmit, 0x55, 1);
  CHECK(last_frame(bench, "spi1") == "tx 00 01 03 00 01 00 01 55");
  bench.system.receive("spi1", {0, 1, 0, 0xA5});
  for (uint32_t byte = 0; byte < 8; ++byte) {
    CHECK(bench.read(kSpi1 + kSpiTransmit) == 0);
    bench.write(kSpi1 + kSpiTransmit, byte, 1);
  }
  CHECK(bench.read(kSpi1 + kSpiTransmit) == 1u << 31);  // full
  bench.run(start + 5'000);                             // a byte is 4.4 us
  CHECK(bench.read(kSpi1 + kSpiReceive) == 0xA5);
  CHECK(!bench.system.stopped());
  bench.write(kSpi1 + kSpiSelectMode, 2, 1);  // other registers are words
  CHECK(bench.system.stopped());
}

TEST_CASE("OpenCores I2C: a register read, command by command") {
  Bench bench(hifive1_with_ram());
  bench.write(kI2c0, 28, 1);  // 14.4 MHz / (5 * 29) is 100 kHz
  bench.write(kI2c0 + 4, 0, 1);
  bench.write(kI2c0 + kI2cControl, 0xC0, 1);
  uint8_t tag = 0;
  const auto command = [&](uint32_t bits, std::string request, Frame answer, int bit_count) {
    const Time start = bench.system.now();
    bench.write(kI2c0 + kI2cCommand, bits, 1);
    CHECK(last_frame(bench, "i2c0") == std::format("tx 00 48 {:02x} {}", ++tag, request));
    CHECK((bench.read(kI2c0 + kI2cCommand, 1) & 2) != 0);  // in progress
    Frame reply{0, 0x48, tag, 0};
    reply.insert(reply.end(), answer.begin(), answer.end());
    bench.system.receive("i2c0", reply);
    bench.run(start + bit_count * 10'070 - 200);
    CHECK((bench.read(kI2c0 + kI2cCommand, 1) & 2) != 0);
    bench.run(start + bit_count * 10'070 + 200);
    CHECK(bench.pending(52));
    bench.write(kI2c0 + kI2cCommand, 1, 1);
  };
  bench.write(kI2c0 + kI2cData, 0x48 << 1, 1);
  command(0x90, "08 00 00", {}, 10);
  bench.write(kI2c0 + kI2cData, 0x05, 1);
  command(0x10, "08 00 01 05", {}, 9);
  bench.write(kI2c0 + kI2cData, 0x48 << 1 | 1, 1);
  command(0x90, "0d 00 00", {}, 10);
  // The last byte: not acknowledged, then a stop.
  const Time start = bench.system.now();
  bench.write(kI2c0 + kI2cCommand, 0x68, 1);
  CHECK(last_frame(bench, "i2c0") == "tx 00 48 04 09 00 01");
  bench.system.receive("i2c0", {0, 0x48, 4, 0, 0x7E});
  bench.run(start + 9 * 10'070 + 200);
  CHECK(last_frame(bench, "i2c0") == "tx 00 48 05 03 00 00");
  bench.system.receive("i2c0", {0, 0x48, 5, 0});
  bench.run(start + 11 * 10'070);
  CHECK(bench.read(kI2c0 + kI2cData, 1) == 0x7E);
  CHECK((bench.read(kI2c0 + kI2cCommand, 1) & 0x43) == 1);  // done, and the bus is free

  // Nobody at an address: the bit says so.
  bench.write(kI2c0 + kI2cData, 0x20 << 1, 1);
  bench.write(kI2c0 + kI2cCommand, 0x90, 1);
  bench.system.receive("i2c0", {0, 0x20, 6, 1});
  bench.run(bench.system.now() + 11 * 10'070);
  CHECK((bench.read(kI2c0 + kI2cCommand, 1) & 0x80) != 0);
}

TEST_CASE("CoreTimer: a period is load + 1 counts, and the interrupt stays until it is cleared") {
  CoreTimerBench bench;
  CHECK(bench.read(kTimerLoad) == 0);
  CHECK(bench.count() == 0xFFFF'FFFF);
  CHECK(bench.read(kTimerControl) == 0);
  bench.write(kTimerPrescale, 4);  // 32 clocks
  bench.write(kTimerLoad, 9);
  bench.write(kTimerControl, 3);
  const Time start = bench.system.now();
  CHECK(bench.count() == 9);
  bench.run(start + 31);
  CHECK(bench.count() == 9);
  bench.run(start + 32);
  CHECK(bench.count() == 8);
  bench.run(start + 9 * 32 - 1);
  CHECK(bench.count() == 1);
  CHECK(bench.take() == 0);
  bench.run(start + 9 * 32);
  CHECK(bench.count() == 0);
  CHECK(bench.read(kTimerRaw) == 1);
  CHECK(bench.read(kTimerMasked) == 1);
  CHECK(bench.take() == kCoreTimerIrq);
  CHECK(bench.take() == kCoreTimerIrq);  // the line is still high
  bench.write(kTimerClear, 0);           // any value does
  CHECK(bench.read(kTimerRaw) == 0);
  CHECK(bench.take() == kCoreTimerIrq);  // was pending
  CHECK(bench.take() == 0);

  bench.run(start + 10 * 32);
  CHECK(bench.count() == 9);
  bench.run(start + 19 * 32 - 1);
  CHECK(bench.take() == 0);
  bench.run(start + 19 * 32);
  CHECK(bench.take() == kCoreTimerIrq);
  // Nobody clears it for several periods: the count goes on.
  bench.run(start + 53 * 32);
  CHECK(bench.count() == 6);
  bench.write(kTimerClear, 1);
  while (bench.take() != 0) {
  }
  bench.run(start + 59 * 32 - 1);
  CHECK(bench.take() == 0);
  bench.run(start + 59 * 32);
  CHECK(bench.take() == kCoreTimerIrq);
}

TEST_CASE("CoreTimer: one-shot stops at 0 until a load, or until it isn't one-shot any more") {
  CoreTimerBench bench;
  bench.write(kTimerLoad, 5);  // 2 clocks per count
  bench.write(kTimerControl, 7);
  Time start = bench.system.now();
  bench.run(start + 10);
  CHECK(bench.take() == kCoreTimerIrq);
  bench.write(kTimerClear, 1);
  bench.take();
  bench.run(start + 1000);
  CHECK(bench.count() == 0);
  CHECK(bench.read(kTimerControl) == 7);  // still enabled
  CHECK(bench.take() == 0);

  bench.write(kTimerLoad, 3);
  start = bench.system.now();
  bench.run(start + 5);
  CHECK(bench.count() == 1);
  CHECK(bench.take() == 0);
  bench.run(start + 6);
  CHECK(bench.take() == kCoreTimerIrq);
  bench.write(kTimerClear, 1);
  bench.take();

  bench.write(kTimerControl, 3);
  CHECK(bench.count() == 3);
  bench.run(bench.system.now() + 6);
  CHECK(bench.take() == kCoreTimerIrq);
}

TEST_CASE("CoreTimer: stopping keeps the count, and the prescaler runs on") {
  CoreTimerBench bench;
  bench.write(kTimerPrescale, 5);  // 64 clocks
  bench.write(kTimerLoad, 100);
  const Time start = bench.system.now();
  bench.run(start + 1000);
  CHECK(bench.count() == 100);
  bench.write(kTimerControl, 1);
  bench.run(start + 1023);
  CHECK(bench.count() == 100);
  bench.run(start + 1024);  // 16 * 64
  CHECK(bench.count() == 99);
  bench.write(kTimerControl, 0);
  bench.run(start + 5000);
  CHECK(bench.count() == 99);
  bench.write(kTimerControl, 1);
  bench.run(start + 5056);  // 79 * 64
  CHECK(bench.count() == 98);
  // Another prescaler goes on from there.
  bench.write(kTimerPrescale, 0);
  bench.run(start + 5066);
  CHECK(bench.count() == 93);
  // A load while it runs starts both over.
  bench.write(kTimerPrescale, 5);
  bench.write(kTimerLoad, 50);
  CHECK(bench.count() == 50);
  bench.run(start + 5066 + 63);
  CHECK(bench.count() == 50);
  bench.run(start + 5066 + 64);
  CHECK(bench.count() == 49);
}

TEST_CASE("CoreTimer: the interrupt is remembered while it is disabled") {
  CoreTimerBench bench;
  bench.write(kTimerLoad, 5);
  bench.write(kTimerControl, 1);
  bench.run(bench.system.now() + 10);
  CHECK(bench.read(kTimerRaw) == 1);
  CHECK(bench.read(kTimerMasked) == 0);
  CHECK(bench.take() == 0);
  bench.write(kTimerControl, 2);  // off, but its interrupt is on
  CHECK(bench.read(kTimerMasked) == 1);
  CHECK(bench.take() == kCoreTimerIrq);
  bench.write(kTimerControl, 0);
  CHECK(bench.read(kTimerRaw) == 1);
  bench.take();
  CHECK(bench.take() == 0);
}

TEST_CASE("CoreTimer: a load of 0 interrupts once") {
  CoreTimerBench bench;
  bench.write(kTimerControl, 3);
  bench.write(kTimerLoad, 0);
  CHECK(bench.take() == kCoreTimerIrq);
  bench.write(kTimerClear, 1);
  bench.take();
  bench.run(bench.system.now() + 10'000);
  bench.write(kTimerLoad, 0);
  CHECK(bench.count() == 0);
  CHECK(bench.read(kTimerRaw) == 0);
  CHECK(bench.take() == 0);
}

TEST_CASE("CoreTimer: prescalers from 9 on divide by 1024, and read-only registers stay") {
  CoreTimerBench bench;
  bench.write(kTimerPrescale, 0xFFFF'FFFF);
  CHECK(bench.read(kTimerPrescale) == 15);
  bench.write(kTimerLoad, 7);
  bench.write(kTimerControl, 0xFFFF'FFF9);
  CHECK(bench.read(kTimerControl) == 1);
  const Time start = bench.system.now();
  for (const uint32_t offset : {kTimerValue, kTimerRaw, kTimerMasked}) bench.write(offset, 1);
  bench.run(start + 1023);
  CHECK(bench.count() == 7);
  bench.run(start + 1024);
  CHECK(bench.count() == 6);
  CHECK(bench.read(kTimerRaw) == 0);
  CHECK(bench.read(kTimerClear) == 0);
  bench.write(kCoreTimer + 0x20, 0);
  CHECK(bench.system.stopped());
}

TEST_CASE("CoreTimer: the FreeRTOS demo's timer, at the Mi-V's 66 MHz") {
  CoreTimerBench bench(66'000'000);
  bench.write(kTimerPrescale, 8);  // 512 clocks
  bench.write(kTimerLoad, 42'000);
  bench.write(kTimerControl, 3);
  const Time start = bench.system.now();
  constexpr Time kFirst = 325'818'181, kPeriod = 325'825'939;  // 42000 and 42001 counts
  bench.run(start + kFirst - 100);
  CHECK(bench.take() == 0);
  bench.run(start + kFirst + 100);
  CHECK(bench.take() == kCoreTimerIrq);
  bench.write(kTimerClear, 1);
  bench.take();
  bench.run(start + kFirst + kPeriod - 100);
  CHECK(bench.take() == 0);
  bench.run(start + kFirst + kPeriod + 100);
  CHECK(bench.take() == kCoreTimerIrq);
}

TEST_CASE("CoreTimer: slices of time and a snapshot change nothing") {
  const auto begin = [](CoreTimerBench& bench) {
    bench.write(kTimerPrescale, 2);
    bench.write(kTimerLoad, 99);
    bench.write(kTimerControl, 3);
  };
  constexpr Time kEnd = 2'000;
  CoreTimerBench whole, sliced, first, second;
  for (CoreTimerBench* bench : {&whole, &sliced, &first}) begin(*bench);
  whole.run(kEnd);
  for (Time at = 100; at < kEnd; at += 7) {
    sliced.run(at);
    sliced.count();
  }
  sliced.run(kEnd);
  CHECK(sliced.system.save() == whole.system.save());

  first.run(500);
  second.system.restore(first.system.save());
  CHECK(second.count() == first.count());
  second.run(kEnd);
  CHECK(second.system.save() == whole.system.save());
  CHECK(second.count() == whole.count());
  CHECK(second.take() == kCoreTimerIrq);
}

TEST_CASE("CoreTimer: a board file's mistakes") {
  CHECK_THROWS_AS(Bench{with_coretimer(0)}, std::invalid_argument);
  BoardSpec two = with_coretimer();
  two.peripherals.back().irqs = {30, 31};
  CHECK_THROWS_AS(Bench{two}, std::invalid_argument);
  BoardSpec misspelt = with_coretimer();
  misspelt.peripherals.back().params = {{"hz", int64_t{1}}};
  CHECK_THROWS_AS(Bench{misspelt}, std::invalid_argument);
}

TEST_CASE("the shipped file of QEMU's virt machine is the one that tests change") {
  const BoardSpec file = load_board(COSTAR_BOARDS_DIR "/qemu_virt_riscv32.toml"), code = riscv::qemu_virt();
  CHECK(file.name == code.name);
  CHECK(file.core.type == code.core.type);
  CHECK(file.core.hz == code.core.hz);
  CHECK(file.core.irq_lines == code.core.irq_lines);
  CHECK(file.core.params == code.core.params);
  REQUIRE(file.memories.size() == 1);
  CHECK(file.memories[0].size == code.memories[0].size);
  REQUIRE(file.peripherals.size() == code.peripherals.size());
  for (size_t n = 0; n < file.peripherals.size(); ++n) {
    CHECK(file.peripherals[n].name == code.peripherals[n].name);
    CHECK(file.peripherals[n].type == code.peripherals[n].type);
    CHECK(file.peripherals[n].base == code.peripherals[n].base);
    CHECK(file.peripherals[n].size == code.peripherals[n].size);
    CHECK(file.peripherals[n].irqs == code.peripherals[n].irqs);
    CHECK(file.peripherals[n].params == code.peripherals[n].params);
  }
}
