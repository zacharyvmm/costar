// CoreUARTapb, as on the Mi-V boards that FreeRTOS's Renode demo is for: 66 MHz
// and 115200 baud.  The test is the bus master, but for one case that runs the
// demo's way to send and receive.  The core runs at 1 GHz, so that a cycle is a
// nanosecond.
#include <doctest/doctest.h>

#include <format>
#include <stdexcept>

#include "costar_uart.h"
#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

constexpr uint32_t kBase = 0x7000'1000;
constexpr uint32_t kTxdata = 0x00, kRxdata = 0x04, kCtrl1 = 0x08, kCtrl2 = 0x0C, kStatus = 0x10, kCtrl3 = 0x14;
constexpr uint32_t kTxrdy = 1, kRxrdy = 2, kParityErr = 4, kOverflow = 8, kFramingErr = 0x10;
constexpr uint32_t kEightBits = 1, kEven = 2, kOdd = 6;
constexpr uint32_t kBaudValue = 34;  // the demo's BAUD_VALUE_115200

// Of that many bits, rounded up.
constexpr Time bit_times(uint64_t bits, uint64_t baud_value = kBaudValue) {
  return (bits * 16 * (baud_value + 1) * 1'000'000'000 + 65'999'999) / 66'000'000;
}
constexpr Time kByte = bit_times(10);

BoardSpec miv_board(Params params = {{"clock_hz", int64_t{66'000'000}}}, std::vector<unsigned> irqs = {}) {
  BoardSpec spec = board();
  spec.peripherals.push_back(
      {.type = "miv-coreuart", .name = "uart", .base = kBase, .size = 0x18, .irqs = std::move(irqs), .params = std::move(params)});
  return spec;
}

struct Bench : Machine {
  explicit Bench(const Program& program = Program()({kWfi, kSelf})) : Machine(program, miv_board()) { run(10); }

  void write(uint32_t offset, uint32_t value, unsigned width = 1) {
    REQUIRE(system.bus().write(kBase + offset, width, value));
  }
  uint32_t read(uint32_t offset, unsigned width = 1) {
    uint32_t value = 0;
    REQUIRE(system.bus().read(kBase + offset, width, value));
    return value;
  }
  // As the demo's UART_init().
  void init(uint32_t line = kEightBits, uint32_t baud_value = kBaudValue) {
    write(kCtrl1, baud_value & 0xFF);
    write(kCtrl2, line | baud_value >> 8 << 3);
  }
  void pass(Time time) { run(system.now() + time); }
};

std::string tx(Time at, uint32_t byte) { return std::format("{} uart tx {:02x}", at, byte); }

using Events = std::vector<std::string>;

}  // namespace

TEST_CASE("CoreUART: registers after a reset, and what can be written") {
  Bench bench;
  for (const uint32_t offset : {kTxdata, kRxdata, kCtrl1, kCtrl2, kCtrl3}) CHECK(bench.read(offset) == 0);
  CHECK(bench.read(kStatus) == kTxrdy);
  for (const uint32_t offset : {kRxdata, kCtrl1, kCtrl2, kStatus, kCtrl3}) bench.write(offset, 0xFFFF'FFFF, 4);
  CHECK(bench.read(kRxdata) == 0);
  CHECK(bench.read(kCtrl1, 4) == 0xFF);
  CHECK(bench.read(kCtrl2, 4) == 0xFF);
  CHECK(bench.read(kStatus, 4) == kTxrdy);
  CHECK(bench.read(kCtrl3, 4) == 7);
  CHECK(bench.out.events.empty());
  CHECK_FALSE(bench.system.stopped());
}

TEST_CASE("CoreUART: a byte waits behind the one that is sent, and TXRDY says so") {
  Bench bench;
  bench.init();
  const Time start = bench.system.now();
  bench.write(kTxdata, 'A');
  CHECK(bench.read(kStatus) == kTxrdy);
  bench.write(kTxdata, 'B');
  CHECK(bench.read(kStatus) == 0);
  bench.run(start + kByte - 10);
  CHECK(bench.read(kStatus) == 0);
  bench.run(start + kByte + 10);
  CHECK(bench.read(kStatus) == kTxrdy);
  CHECK(bench.out.events == Events{tx(start, 'A'), tx(start + kByte, 'B')});
  // Without a look at TXRDY, the last byte written is the one that is sent.
  bench.write(kTxdata, 'C');
  bench.write(kTxdata, 'D');
  bench.pass(3 * kByte);
  CHECK(bench.out.events == Events{tx(start, 'A'), tx(start + kByte, 'B'), tx(start + 2 * kByte, 'D')});
}

TEST_CASE("CoreUART: how long a byte takes") {
  // Whether a byte is still being sent shows in when the next one goes out.
  const auto time = [](uint32_t line, uint32_t baud_value, uint32_t eighths) {
    Bench bench;
    bench.init(line, baud_value);
    bench.write(kCtrl3, eighths);
    const Time start = bench.system.now();
    bench.write(kTxdata, 0xC1);
    bench.write(kTxdata, 0xC2);
    bench.pass(50'000'000);
    REQUIRE(bench.out.events.size() == 2);
    // 7 bits: the highest one isn't sent.
    CHECK(bench.out.events[0] == tx(start, (line & kEightBits) != 0 ? 0xC1 : 0x41));
    return static_cast<Time>(std::stoull(bench.out.events[1])) - start;
  };
  CHECK(time(kEightBits, kBaudValue, 0) == bit_times(10));
  CHECK(time(kEightBits | kEven, kBaudValue, 0) == bit_times(11));
  CHECK(time(kEightBits | kOdd, kBaudValue, 0) == bit_times(11));
  CHECK(time(0, kBaudValue, 0) == bit_times(9));
  CHECK(time(kEven, kBaudValue, 0) == bit_times(10));
  CHECK(time(kEightBits, 0x1ABC, 0) == bit_times(10, 0x1ABC));  // 13 bits, of which 5 are in CTRL2
  CHECK(time(kEightBits, 1, 4) == 6'061);                       // 10 bits of 16 * 2.5 clocks
}

TEST_CASE("CoreUART: bytes are received at the receiver's rate, and reading takes them") {
  Bench bench;
  bench.init();
  bench.system.receive("uart", {0x81, 0x82});
  CHECK(bench.read(kStatus) == (kTxrdy | kRxrdy));
  CHECK(bench.word(kBase + kRxdata) == 0x81);  // a debugger's look takes nothing
  CHECK(bench.read(kStatus) == (kTxrdy | kRxrdy));
  CHECK(bench.read(kRxdata) == 0x81);
  CHECK(bench.read(kStatus) == kTxrdy);
  bench.pass(kByte - 10);
  CHECK(bench.read(kStatus) == kTxrdy);
  bench.pass(20);
  CHECK(bench.read(kStatus) == (kTxrdy | kRxrdy));
  CHECK(bench.read(kRxdata) == 0x82);

  bench.init(0);  // 7 bits
  bench.pass(kByte);
  bench.system.receive("uart", {0x83});
  CHECK(bench.read(kRxdata) == 0x03);
}

TEST_CASE("CoreUART: a byte that finds the last one unread is lost") {
  Bench bench;
  bench.init();
  bench.system.receive("uart", {1, 2, 3});
  bench.pass(3 * kByte);
  CHECK(bench.read(kStatus) == (kTxrdy | kRxrdy | kOverflow));
  CHECK(bench.read(kRxdata) == 1);
  CHECK(bench.read(kStatus) == kTxrdy);
  bench.system.receive("uart", {4});
  CHECK(bench.read(kStatus) == (kTxrdy | kRxrdy));
  CHECK(bench.read(kRxdata) == 4);
}

TEST_CASE("CoreUART: what was wrong with a byte is in STATUS until it is read") {
  Bench bench;
  // STATUS without TXRDY, and the byte.
  const auto received = [&](uint32_t line, uint8_t byte, uint32_t flags) {
    bench.init(line);
    bench.pass(2 * kByte);
    bench.system.receive("uart", {byte}, flags);
    const uint32_t status = bench.read(kStatus) & ~kTxrdy;
    const uint32_t data = bench.read(kRxdata);
    CHECK(bench.read(kStatus) == kTxrdy);
    return status << 8 | data;
  };
  CHECK(received(kEightBits, 5, COSTAR_UART_FRAMING) == ((kRxrdy | kFramingErr) << 8 | 5));
  CHECK(received(kEightBits | kEven, 5, COSTAR_UART_PARITY) == ((kRxrdy | kParityErr) << 8 | 5));
  CHECK(received(kEightBits, 5, COSTAR_UART_PARITY) == (kRxrdy << 8 | 5));  // it doesn't look at parity
  CHECK(received(kEightBits, 5, COSTAR_UART_NOISE) == (kRxrdy << 8 | 5));
  // All bits of a break are 0, so its parity is even.
  CHECK(received(kEightBits | kEven, 0, COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(13)) == (kRxrdy | kFramingErr) << 8);
  CHECK(received(kEightBits | kOdd, 0, COSTAR_UART_BREAK) == (kRxrdy | kFramingErr | kParityErr) << 8);

  bench.pass(2 * kByte);
  bench.system.receive("uart", {9}, COSTAR_UART_OVERRUN);
  CHECK(bench.read(kStatus) == (kTxrdy | kOverflow));
  bench.read(kRxdata);
  CHECK(bench.read(kStatus) == kTxrdy);
}

TEST_CASE("CoreUART: firmware that polls sends a text and an echo") {
  constexpr Reg uart = s0;
  constexpr auto andi = [](Reg rd, Reg rs1, int32_t imm) { return i_type(0x13, 7, rd, rs1, imm); };
  Program program;
  const auto send = [&](Reg byte) {
    program({lbu(t0, uart, kStatus), andi(t0, t0, kTxrdy), beq(t0, zero, -8), sb(byte, uart, kTxdata)});
  };
  program.li(uart, kBase);
  program({addi(t0, zero, kBaudValue), sb(t0, uart, kCtrl1), addi(t0, zero, kEightBits), sb(t0, uart, kCtrl2)});
  for (const char letter : {'B', 'l', 'i', 'n', 'k'}) {
    program({addi(t1, zero, letter)});
    send(t1);
  }
  program({lbu(t0, uart, kStatus), andi(t0, t0, kRxrdy), beq(t0, zero, -8), lbu(t1, uart, kRxdata)});
  send(t1);
  program({kWfi, kSelf});

  Bench bench(program);
  bench.run(1'000'000);
  bench.system.receive("uart", {'x'});
  bench.run(1'100'000);
  std::string text;
  std::vector<Time> times;
  for (const std::string& event : bench.out.events) {
    times.push_back(std::stoull(event));
    text += static_cast<char>(std::stoul(event.substr(event.rfind(' ')), nullptr, 16));
  }
  CHECK(text == "Blinkx");
  REQUIRE(times.size() == 6);
  // Each goes out as the one before it ends, but for a cycle.
  for (size_t i = 1; i < 5; ++i) CHECK(times[i] - times[0] - i * kByte <= i);
  CHECK(times[5] >= 1'000'000);
  CHECK(times[5] < 1'001'000);
}

TEST_CASE("CoreUART: a snapshot in the middle of bytes, and a reset") {
  Bench bench;
  bench.init(kEightBits | kEven);
  bench.write(kCtrl3, 3);
  bench.write(kTxdata, 'A');
  bench.write(kTxdata, 'B');
  bench.system.receive("uart", {1, 2, 3}, COSTAR_UART_PARITY);
  bench.pass(kByte / 2);
  const std::vector<uint8_t> saved = bench.system.save();

  Bench other;
  other.system.restore(saved);
  CHECK(other.system.save() == saved);
  bench.out.events.clear();
  other.out.events.clear();
  for (Bench* one : {&bench, &other}) {
    CHECK(one->read(kCtrl1) == kBaudValue);
    CHECK(one->read(kCtrl2) == (kEightBits | kEven));
    CHECK(one->read(kCtrl3) == 3);
    CHECK(one->read(kStatus) == (kRxrdy | kParityErr));
    CHECK(one->read(kRxdata) == 1);
    one->pass(4 * kByte);
    CHECK(one->read(kStatus) == (kTxrdy | kRxrdy | kParityErr | kOverflow));
    CHECK(one->read(kRxdata) == 2);
  }
  CHECK(bench.out.events.size() == 1);
  CHECK(bench.out.events == other.out.events);
  CHECK(bench.system.save() == other.system.save());
}

TEST_CASE("CoreUART: what it can't do is an error") {
  Bench reads, writes;
  reads.read(kStatus + 1);
  CHECK(reads.system.stopped());
  writes.write(kCtrl1 + 2, 1, 2);
  CHECK(writes.system.stopped());

  const auto build = [](const BoardSpec& spec) { Machine(Program()({kSelf}), spec); };
  CHECK_NOTHROW(build(miv_board({})));
  CHECK_THROWS_AS(build(miv_board({{"clock_hz", int64_t{0}}})), std::invalid_argument);
  CHECK_THROWS_AS(build(miv_board({{"wrong", int64_t{1}}})), std::invalid_argument);
  CHECK_THROWS_AS(build(miv_board({}, {5})), std::invalid_argument);
}
