// LiteX's UART and timer.  The test is the bus master, but for two cases that
// take their interrupts as firmware does.  The core runs at 1 GHz, so that a
// cycle is a nanosecond.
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
constexpr unsigned kLine = 5;

using Events = std::vector<std::string>;

BoardSpec with(const std::string& type, Params params, std::vector<unsigned> irqs = {kLine}) {
  BoardSpec spec = board();
  // Without the PLIC, which latches, the lines are bits of mip from 16 on.
  std::erase_if(spec.peripherals, [](const PeripheralSpec& one) { return one.type == "riscv-plic"; });
  spec.peripherals.push_back({.type = type, .name = "part", .base = kBase, .size = 0x100, .irqs = std::move(irqs),
                              .params = std::move(params)});
  return spec;
}

struct Bench : Machine {
  Bench(const std::string& type, Params params, const Program& program = Program()({kWfi, kSelf}))
      : Machine(program, with(type, std::move(params))) {
    run(10);
  }

  void write(uint32_t offset, uint32_t value, unsigned width = 4) {
    REQUIRE(system.bus().write(kBase + offset, width, value));
  }
  uint32_t read(uint32_t offset, unsigned width = 4) {
    uint32_t value = 0;
    REQUIRE(system.bus().read(kBase + offset, width, value));
    return value;
  }
  void pass(Time time) { run(system.now() + time); }
  // The level of its line.
  bool irq() { return (named("mip") >> (16 + kLine) & 1) != 0; }
};

// ── The UART ──────────────────────────────────────────────────────────

constexpr uint32_t kRxtx = 0x00, kTxfull = 0x04, kRxempty = 0x08, kStatus = 0x0C, kPending = 0x10, kEnable = 0x14,
                   kTxempty = 0x18, kRxfull = 0x1C;
constexpr uint32_t kTx = 1, kRx = 2;
constexpr Time kByte = 10'000;

struct Uart : Bench {
  explicit Uart(const std::string& events, Params params = {}) : Bench("litex-uart", with_events(std::move(params), events)) {}
  static Params with_events(Params params, const std::string& events) {
    params["baud"] = int64_t{1'000'000};
    params["events"] = events;
    return params;
  }
};

std::string tx(Time at, uint32_t byte) { return std::format("{} part tx {:02x}", at, byte); }

// ── The timer, with 32-bit CSRs ───────────────────────────────────────

constexpr uint32_t kLoad = 0x00, kReload = 0x04, kEn = 0x08, kUpdate = 0x0C, kValue = 0x10, kZeroStatus = 0x14,
                   kZeroPending = 0x18, kZeroEnable = 0x1C, kUptimeLatch = 0x20, kUptimeCycles = 0x24;

struct Timer : Bench {
  explicit Timer(const std::string& events = "rising", Params params = {})
      : Bench("litex-timer", with_events(std::move(params), events)) {}
  static Params with_events(Params params, const std::string& events) {
    params.try_emplace("clock_hz", int64_t{100'000'000});  // a clock is 10 ns
    params["events"] = events;
    return params;
  }
  void start(uint32_t load, uint32_t reload) {
    write(kEn, 0);
    write(kReload, reload);
    write(kLoad, load);
    write(kEn, 1);
    write(kZeroPending, 1);
  }
  uint32_t value() {
    write(kUpdate, 1);
    return read(kValue);
  }
};

}  // namespace

TEST_CASE("LiteX UART: registers after a reset, for each kind of event") {
  for (const auto& [events, status, pending] : {std::tuple{"falling", kRx, 0u}, {"rising", kTx, kTx}, {"level", kTx, kTx}}) {
    CAPTURE(events);
    Uart uart(events);
    for (const uint32_t offset : {kRxtx, kTxfull, kEnable, kRxfull}) CHECK(uart.read(offset) == 0);
    CHECK(uart.read(kRxempty) == 1);
    CHECK(uart.read(kTxempty) == 1);
    CHECK(uart.read(kStatus) == status);
    CHECK(uart.read(kPending) == pending);
    CHECK_FALSE(uart.irq());
  }
}

TEST_CASE("LiteX UART: a depth's worth of bytes waits behind the one that is sent, and more are lost") {
  Uart uart("rising", {{"tx_fifo_depth", int64_t{2}}});
  uart.write(kPending, kTx);
  const Time start = uart.system.now();
  for (const uint32_t byte : {'A', 'B'}) uart.write(kRxtx, byte);
  CHECK(uart.read(kTxfull) == 0);
  uart.write(kRxtx, 'C');
  CHECK(uart.read(kTxfull) == 1);
  uart.write(kRxtx, 'D');
  CHECK(uart.read(kPending) == 0);
  uart.run(start + kByte - 1);
  CHECK(uart.read(kTxfull) == 1);
  uart.run(start + kByte + 1);
  CHECK(uart.read(kTxfull) == 0);
  CHECK(uart.read(kPending) == kTx);
  uart.run(start + 3 * kByte - 1);
  CHECK(uart.read(kTxempty) == 0);  // until the last stop bit has ended
  uart.run(start + 3 * kByte + 1);
  CHECK(uart.read(kTxempty) == 1);
  CHECK(uart.out.events == Events{tx(start, 'A'), tx(start + kByte, 'B'), tx(start + 2 * kByte, 'C')});
}

TEST_CASE("LiteX UART: clearing the receive event takes the byte, reading doesn't") {
  Uart uart("falling");
  uart.write(kEnable, kRx);
  uart.system.receive("part", {0x81, 0x82});
  CHECK(uart.read(kRxempty) == 0);
  CHECK(uart.read(kPending) == kRx);
  CHECK(uart.irq());
  CHECK(uart.read(kRxtx) == 0x81);
  CHECK(uart.read(kRxtx) == 0x81);
  uart.pass(kByte + 1);
  uart.write(kPending, kRx);
  // An edge is no longer pending, though there is another byte.
  CHECK(uart.read(kPending) == 0);
  CHECK_FALSE(uart.irq());
  CHECK(uart.read(kRxempty) == 0);
  CHECK(uart.read(kRxtx) == 0x82);
  uart.write(kPending, kRx);
  CHECK(uart.read(kRxempty) == 1);
  uart.write(kPending, kRx);  // nothing to take
  uart.pass(kByte);
  uart.system.receive("part", {0x83});
  CHECK(uart.read(kPending) == kRx);
  CHECK(uart.read(kRxtx) == 0x83);
}

TEST_CASE("LiteX UART: rx_fifo_rx_we") {
  Uart uart("rising", {{"rx_fifo_rx_we", true}});
  uart.system.receive("part", {1, 2, 3});
  uart.pass(3 * kByte);
  CHECK(uart.word(kBase + kRxtx) == 1);  // a debugger's look takes nothing
  CHECK(uart.read(kRxtx) == 1);
  uart.write(kPending, kRx);
  CHECK(uart.read(kRxtx) == 3);
  CHECK(uart.read(kRxempty) == 1);
}

TEST_CASE("LiteX UART: level events follow the FIFOs, whatever is cleared") {
  Uart uart("level", {{"tx_fifo_depth", int64_t{1}}});
  uart.write(kEnable, kTx);
  CHECK(uart.irq());
  uart.write(kPending, kTx);
  CHECK(uart.read(kPending) == kTx);
  uart.write(kRxtx, 'A');
  uart.write(kRxtx, 'B');
  CHECK(uart.read(kPending) == 0);
  CHECK_FALSE(uart.irq());
  uart.pass(kByte + 1);
  CHECK(uart.irq());
  uart.write(kEnable, kRx);
  CHECK_FALSE(uart.irq());
  uart.system.receive("part", {1, 2});
  uart.pass(kByte + 1);
  uart.write(kPending, kRx);
  CHECK(uart.irq());
  uart.write(kPending, kRx);
  CHECK_FALSE(uart.irq());
}

TEST_CASE("LiteX UART: bytes that are lost") {
  Uart uart("rising", {{"rx_fifo_depth", int64_t{1}}});
  uart.system.receive("part", {1, 2, 3});
  uart.pass(3 * kByte);
  CHECK(uart.read(kRxfull) == 1);
  for (const uint32_t byte : {1, 2}) {
    CHECK(uart.read(kRxtx) == byte);
    uart.write(kPending, kRx);
  }
  CHECK(uart.read(kRxempty) == 1);
  for (const uint32_t flags : {COSTAR_UART_FRAMING, COSTAR_UART_BREAK, COSTAR_UART_OVERRUN}) {
    uart.system.receive("part", {4}, flags);
    uart.pass(2 * kByte);
    CHECK(uart.read(kRxempty) == 1);
  }
  uart.system.receive("part", {5}, COSTAR_UART_PARITY);  // it doesn't look at parity
  CHECK(uart.read(kRxtx) == 5);
}

TEST_CASE("LiteX UART: firmware echoes from its interrupt handler") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(s0, kBase);
  program({addi(t0, zero, kRx), sw(t0, s0, kEnable)});
  program.li(t0, 1u << (16 + kLine))({csrw(kMie, t0), addi(t0, zero, 8), csrrs(zero, kMstatus, t0), kWfi, 0xFFDF'F06F /* j .-4 */});
  program.at(kHandler)({lw(t0, s0, kRxtx), addi(t0, t0, 1), sw(t0, s0, kRxtx), addi(t0, zero, kRx), sw(t0, s0, kPending)});
  program({lw(t0, s0, kRxempty), beq(t0, zero, -24), kMret});
  Bench bench("litex-uart", Uart::with_events({}, "falling"), program);
  bench.run(10'000);
  bench.system.receive("part", {'a', 'b'});
  bench.run(100'000);
  bench.system.receive("part", {'x'});
  bench.run(200'000);
  std::string text;
  for (const std::string& event : bench.out.events) {
    text += static_cast<char>(std::stoul(event.substr(event.rfind(' ')), nullptr, 16));
  }
  CHECK(text == "bcy");
  CHECK_FALSE(bench.system.stopped());
}

TEST_CASE("LiteX timer: one shot") {
  Timer timer;
  CHECK(timer.read(kZeroPending) == 1);  // it starts at 0
  timer.start(100, 0);
  timer.write(kZeroEnable, 1);
  const Time start = timer.system.now();
  CHECK(timer.value() == 100);
  CHECK(timer.read(kZeroStatus) == 0);
  timer.run(start + 400);
  CHECK(timer.read(kValue) == 100);  // a copy
  CHECK(timer.value() == 60);
  timer.run(start + 989);
  CHECK_FALSE(timer.irq());
  timer.run(start + 1'001);
  CHECK(timer.irq());
  CHECK(timer.read(kZeroStatus) == 1);
  timer.write(kZeroPending, 1);
  CHECK_FALSE(timer.irq());
  timer.pass(100'000);
  CHECK(timer.value() == 0);
  CHECK(timer.read(kZeroPending) == 0);
  // Off, it holds LOAD.
  timer.write(kEn, 0);
  CHECK(timer.value() == 100);
  timer.write(kLoad, 7);
  CHECK(timer.value() == 7);
  timer.pass(1'000);
  CHECK(timer.value() == 7);
}

TEST_CASE("LiteX timer: a period has RELOAD + 1 clocks") {
  Timer timer;
  timer.start(0, 99);
  const Time start = timer.system.now();
  for (const uint32_t period : {1, 2, 3}) {
    CAPTURE(period);
    timer.run(start + period * 1'000 - 11);
    CHECK(timer.read(kZeroPending) == 0);
    timer.run(start + period * 1'000 + 1);
    CHECK(timer.read(kZeroPending) == 1);
    CHECK(timer.read(kZeroStatus) == 1);
    timer.run(start + period * 1'000 + 15);
    CHECK(timer.value() == 99);
    CHECK(timer.read(kZeroStatus) == 0);
    timer.write(kZeroPending, 1);
  }
}

TEST_CASE("LiteX timer: before 2021.12 a reset is no event, and STATUS is the inverse") {
  Timer timer("falling");
  CHECK(timer.read(kZeroPending) == 0);
  CHECK(timer.read(kZeroStatus) == 0);
  timer.start(10, 0);
  CHECK(timer.read(kZeroStatus) == 1);
  timer.pass(200);
  CHECK(timer.read(kZeroStatus) == 0);
  CHECK(timer.read(kZeroPending) == 1);
}

TEST_CASE("LiteX timer: LOAD 0 while it is off is an event") {
  Timer timer;
  timer.write(kZeroPending, 1);
  timer.write(kLoad, 5);
  CHECK(timer.read(kZeroPending) == 0);
  timer.write(kLoad, 0);
  CHECK(timer.read(kZeroPending) == 1);
}

TEST_CASE("LiteX timer: CSRs of 8 bits, the high byte first") {
  Timer timer("rising", {{"csr_data_width", int64_t{8}}, {"uptime", true}});
  for (uint32_t i = 0; i < 4; ++i) {
    timer.write(4 * i, 0x12345678 >> (24 - 8 * i));
    timer.write(0x10 + 4 * i, 0x9ABCDEF0 >> (24 - 8 * i));
  }
  timer.write(0x24, 0);  // whatever is written
  for (uint32_t i = 0; i < 4; ++i) {
    CHECK(timer.read(4 * i) == (0x12345678 >> (24 - 8 * i) & 0xFF));
    CHECK(timer.read(0x10 + 4 * i) == (0x9ABCDEF0 >> (24 - 8 * i) & 0xFF));
    CHECK(timer.read(0x28 + 4 * i) == (0x12345678 >> (24 - 8 * i) & 0xFF));
  }
  CHECK(timer.read(0x3C) == 1);  // EV_PENDING
  timer.run(0x1234 * 10 + 5);
  timer.write(0x44, 1);
  CHECK(timer.read(0x5C) == 0);
  CHECK(timer.read(0x60) == 0x12);
  CHECK(timer.read(0x64) == 0x34);
  CHECK_FALSE(timer.system.stopped());
}

TEST_CASE("LiteX timer: uptime") {
  Timer timer("rising", {{"uptime", true}, {"clock_hz", int64_t{1'000'000'000}}});
  timer.run(5'000'000'000);
  timer.write(kUptimeLatch, 1);
  timer.pass(100);
  CHECK(timer.read(kUptimeCycles) == 5'000'000'000 >> 32);
  CHECK(timer.read(kUptimeCycles + 4) == (5'000'000'000 & 0xFFFF'FFFF));
}

TEST_CASE("LiteX timer: a loop that waits for the event ends on time") {
  Program program;
  program.li(s0, kBase)({addi(t0, zero, 1000), sw(t0, s0, kLoad), addi(t0, zero, 1), sw(t0, s0, kEn), sw(t0, s0, kZeroPending)});
  program({lw(t0, s0, kZeroPending), beq(t0, zero, -4), csrr(s1, kMcycle), kWfi, kSelf});
  Bench bench("litex-timer", Timer::with_events({}, "rising"), program);
  bench.run(50'000);
  CHECK(bench.x(s1) >= 10'000);
  CHECK(bench.x(s1) < 10'030);
}

TEST_CASE("LiteX: snapshots") {
  Uart uart("rising"), other_uart("rising");
  uart.write(kRxtx, 'A');
  uart.write(kRxtx, 'B');
  uart.system.receive("part", {1, 2});
  uart.pass(kByte / 2);
  const std::vector<uint8_t> uart_saved = uart.system.save();
  other_uart.system.restore(uart_saved);
  CHECK(other_uart.system.save() == uart_saved);
  uart.out.events.clear();
  other_uart.out.events.clear();
  for (Uart* one : {&uart, &other_uart}) one->pass(3 * kByte);
  CHECK(uart.out.events.size() == 1);
  CHECK(uart.out.events == other_uart.out.events);
  CHECK(uart.system.save() == other_uart.system.save());

  Timer timer, other_timer;
  timer.start(50, 80);
  timer.pass(300);
  other_timer.system.restore(timer.system.save());
  for (Timer* one : {&timer, &other_timer}) {
    one->pass(400);
    CHECK(one->read(kZeroPending) == 1);
  }
  CHECK(timer.value() == other_timer.value());
}

TEST_CASE("LiteX: narrow accesses") {
  Timer timer;
  timer.write(kLoad, 0x12345678);
  CHECK(timer.read(kLoad, 1) == 0x78);
  CHECK(timer.read(kLoad + 2, 2) == 0x1234);
  timer.write(kEn, 1, 1);  // it has one bit
  CHECK(timer.read(kEn) == 1);
  CHECK_FALSE(timer.system.stopped());
  timer.write(kLoad, 1, 1);
  CHECK(timer.system.stopped());

  Timer past;
  past.read(kUptimeLatch);  // it has none
  CHECK(past.system.stopped());
}

TEST_CASE("LiteX: parameters that can't be") {
  const auto build = [](const std::string& type, Params params, std::vector<unsigned> irqs = {}) {
    Machine(Program()({kSelf}), with(type, std::move(params), std::move(irqs)));
  };
  CHECK_NOTHROW(build("litex-uart", {}));
  CHECK_NOTHROW(build("litex-timer", {}));
  CHECK_THROWS_AS(build("litex-uart", {{"baud", int64_t{0}}}), std::invalid_argument);
  CHECK_THROWS_AS(build("litex-uart", {{"rx_fifo_depth", int64_t{0}}}), std::invalid_argument);
  CHECK_THROWS_AS(build("litex-uart", {{"events", "both"}}), std::invalid_argument);
  CHECK_THROWS_AS(build("litex-uart", {}, {1, 2}), std::invalid_argument);
  CHECK_THROWS_AS(build("litex-timer", {{"events", "level"}}), std::invalid_argument);
  CHECK_THROWS_AS(build("litex-timer", {{"csr_data_width", int64_t{16}}}), std::invalid_argument);
  CHECK_THROWS_AS(build("litex-timer", {{"clock_hz", int64_t{0}}}), std::invalid_argument);
  CHECK_THROWS_AS(build("litex-timer", {{"wrong", int64_t{1}}}), std::invalid_argument);
}
