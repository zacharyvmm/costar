// The peripherals of the RISC-V boards: what they send and when, their
// interrupts, and the clocks they run off.  The test is the bus master; the
// core sleeps, at 1 GHz on `virt`, so that a cycle is a nanosecond.
#include <doctest/doctest.h>

#include <map>

#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

BoardSpec hifive1_with_ram() {
  BoardSpec spec = riscv::hifive1();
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

constexpr uint32_t kGpio = 0x1001'2000, kUart0 = 0x1001'3000, kPwm0 = 0x1001'5000, kPrci = 0x1000'8000, kAon = 0x1000'0000;

}  // namespace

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
