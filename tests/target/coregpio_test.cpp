// CoreGPIO as on Mi-V boards.  The test is the bus master, but for one case that
// takes the interrupt as firmware does.  The core runs at 1 GHz, so that a cycle is
// a nanosecond.
#include <doctest/doctest.h>

#include <stdexcept>

#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

constexpr uint32_t kBase = 0x7000'2000;
constexpr uint32_t kInterrupts = 0x80, kInputs = 0x90, kOutputs = 0xA0;
constexpr uint32_t kOutput = 5, kInput = 2, kInOut = 3, kEnabled = 8;  // GPIO_OUTPUT_MODE and so on of the driver
constexpr uint32_t kHigh = 0 << 5, kLow = 1 << 5, kRising = 2 << 5, kFalling = 3 << 5, kBoth = 4 << 5, kInvalid = 5 << 5;
constexpr unsigned kLine = 5;

BoardSpec with(Params params, std::vector<unsigned> irqs) {
  BoardSpec spec = board();
  // Without the PLIC, which latches, the lines are bits of mip from 16 on.
  std::erase_if(spec.peripherals, [](const PeripheralSpec& one) { return one.type == "riscv-plic"; });
  spec.peripherals.push_back({.type = "coregpio", .name = "port", .base = kBase, .size = 0x100, .irqs = std::move(irqs),
                              .params = std::move(params)});
  return spec;
}

struct Bench : Machine {
  explicit Bench(Params params = {}, std::vector<unsigned> irqs = {kLine}, const Program& program = Program()({kWfi, kSelf}))
      : Machine(program, with(std::move(params), std::move(irqs))) {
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
  void config(unsigned pin, uint32_t value) { write(4 * pin, value); }
  void pin(unsigned pin, Level level) { system.input("port", 32 + pin, static_cast<uint32_t>(level)); }
  bool irq(unsigned line = kLine) { return (named("mip") >> (16 + line) & 1) != 0; }
};

}  // namespace

TEST_CASE("CoreGPIO: outputs need their register and their buffer") {
  Bench bench;
  bench.write(kOutputs, 0xFFFF'0003);
  CHECK(bench.read(kOutputs) == 0xFFFF'0003);
  CHECK(bench.out.events.empty());
  bench.config(0, 1);  // no buffer
  bench.config(1, 4);  // no register
  CHECK(bench.out.events.empty());
  bench.config(0, kOutput);
  REQUIRE(!bench.out.events.empty());
  CHECK(bench.out.events.back().ends_with("port[1]=1"));
  bench.config(31, kOutput);
  CHECK(bench.out.events.back().ends_with("port[1]=2147483649"));
  bench.write(kOutputs, 0);
  CHECK(bench.out.events.back().ends_with("port[1]=0"));
}

TEST_CASE("CoreGPIO: the input register shows the pins whose input is on") {
  Bench bench;
  bench.system.input("port", 0, 0x8000'0003);
  CHECK(bench.read(kInputs) == 0);
  bench.config(0, kInput);
  bench.config(31, kInput);
  CHECK(bench.read(kInputs) == 0x8000'0001);
  bench.write(kInputs, 0);  // read-only
  CHECK(bench.read(kInputs) == 0x8000'0001);
  bench.pin(0, Level::Low);
  CHECK(bench.read(kInputs) == 0x8000'0000);
  bench.config(31, 0);
  CHECK(bench.read(kInputs) == 0);
}

TEST_CASE("CoreGPIO: the driver's byte accesses, and a pin that is input and output") {
  Bench bench;
  bench.config(3, 0xFFFF'FF00 | kInOut);
  CHECK(bench.read(4 * 3) == kInOut);  // 8 bits
  bench.pin(3, Level::High);
  CHECK(bench.read(kInputs) == 8);
  bench.pin(3, Level::Floating);
  bench.write(kOutputs, 8);
  CHECK(bench.read(kInputs) == 0);
  bench.write(4 * 3, bench.read(4 * 3, 1) | 4, 1);  // GPIO_drive_inout(): the buffer
  CHECK(bench.read(4 * 3) == (kInOut | 4));
  CHECK(bench.read(kInputs) == 8);
}

TEST_CASE("CoreGPIO: types of interrupts") {
  Bench bench;
  // Whether it interrupts at that edge, and still does once that is cleared.
  const auto after = [&](uint32_t type, bool rises) {
    bench.config(4, 0);
    bench.pin(4, rises ? Level::Low : Level::High);
    bench.config(4, kInput | kEnabled | type);
    CHECK(bench.irq() == (type == (rises ? kLow : kHigh)));
    bench.pin(4, rises ? Level::High : Level::Low);
    const bool wants = bench.irq();
    CHECK(bench.read(kInterrupts) == (wants ? 1u << 4 : 0));
    bench.write(kInterrupts, ~(1u << 4));  // of other pins
    CHECK(bench.irq() == wants);
    bench.write(kInterrupts, 1 << 4);
    return std::pair(wants, bench.irq());
  };
  const std::pair never(false, false), once(true, false), stays(true, true);
  CHECK(after(kHigh, true) == stays);
  CHECK(after(kHigh, false) == never);
  CHECK(after(kLow, true) == never);
  CHECK(after(kLow, false) == stays);
  CHECK(after(kRising, true) == once);
  CHECK(after(kRising, false) == never);
  CHECK(after(kFalling, true) == never);
  CHECK(after(kFalling, false) == once);
  CHECK(after(kBoth, true) == once);
  CHECK(after(kBoth, false) == once);
  CHECK(after(kInvalid, true) == never);
  CHECK(after(kInvalid, false) == never);
}

TEST_CASE("CoreGPIO: an enabled interrupt remembers edges of any type, a disabled one none") {
  Bench bench;
  bench.config(0, kInput | kRising);
  bench.pin(0, Level::High);
  bench.config(0, kInput | kRising | kEnabled);
  CHECK(!bench.irq());
  bench.pin(0, Level::Low);
  CHECK(!bench.irq());
  bench.config(0, kInput | kFalling | kEnabled);
  CHECK(bench.irq());
  bench.config(0, kInput | kFalling);
  CHECK(!bench.irq());
  bench.config(0, kInput | kFalling | kEnabled);
  CHECK(!bench.irq());
}

TEST_CASE("CoreGPIO: one interrupt for all pins, or one for each") {
  SUBCASE("one") {
    Bench bench;
    bench.config(0, kEnabled | kRising);  // the input register needn't be on
    bench.config(1, kEnabled | kRising);
    bench.system.input("port", 0, 3);
    CHECK(bench.read(kInterrupts) == 3);
    bench.write(kInterrupts, 1);
    CHECK(bench.irq());
    bench.write(kInterrupts, 2);
    CHECK(!bench.irq());
  }
  SUBCASE("each") {
    Bench bench({{"pins", int64_t{2}}}, {5, 7});
    bench.config(1, kEnabled | kRising);
    bench.system.input("port", 0, 3);
    CHECK(!bench.irq(5));
    CHECK(bench.irq(7));
  }
}

TEST_CASE("CoreGPIO: resistors on the board, and fewer pins") {
  Bench bench({{"pins", int64_t{8}}, {"pulled_up", int64_t{0x81}}});
  for (unsigned pin = 0; pin < 8; ++pin) bench.config(pin, kInput);
  CHECK(bench.read(kInputs) == 0x81);
  bench.pin(0, Level::Low);
  CHECK(bench.read(kInputs) == 0x80);
  bench.pin(0, Level::Floating);
  CHECK(bench.read(kInputs) == 0x81);
  bench.write(kOutputs, ~0u);
  CHECK(bench.read(kOutputs) == 0xFF);
  bench.write(4 * 8, 1);  // no such pin
  CHECK(bench.system.stopped());

  CHECK_THROWS_AS(Bench({{"pins", int64_t{33}}}), std::invalid_argument);
  CHECK_THROWS_AS(Bench({{"pins", int64_t{4}}, {"pulled_up", int64_t{0x10}}}), std::invalid_argument);
  CHECK_THROWS_AS(Bench({}, {5, 6}), std::invalid_argument);
}

TEST_CASE("CoreGPIO: what isn't modelled stops the machine") {
  SUBCASE("a register of the 8-bit and 16-bit versions") {
    Bench bench;
    bench.write(kInterrupts + 4, 1);
    CHECK(bench.system.stopped());
  }
  SUBCASE("a narrow write to the output register") {
    Bench bench;
    bench.write(kOutputs, 1, 1);
    CHECK(bench.system.stopped());
  }
}

TEST_CASE("CoreGPIO: firmware takes the interrupt, and clears it") {
  Program program;
  program.li(t0, kHandler)({csrw(kMtvec, t0)}).li(s0, kBase).li(t0, kInput | kEnabled | kFalling)({sw(t0, s0, 0)});
  program.li(t0, 1u << (16 + kLine))({csrw(kMie, t0), addi(t0, zero, 8), csrrs(zero, kMstatus, t0), kWfi, beq(zero, zero, -4)});
  program.at(kHandler)({addi(s1, s1, 1), lw(a0, s0, kInterrupts), addi(t1, zero, 1), sw(t1, s0, kInterrupts), kMret});
  Bench bench({{"pulled_up", int64_t{1}}}, {kLine}, program);
  bench.run(1'000);
  CHECK(bench.x(s1) == 0);
  bench.pin(0, Level::Low);
  bench.run(2'000);
  CHECK(bench.x(s1) == 1);
  CHECK(bench.x(a0) == 1);
  bench.pin(0, Level::Floating);
  bench.run(3'000);
  CHECK(bench.x(s1) == 1);
}

TEST_CASE("CoreGPIO: a snapshot holds all of it") {
  Bench first, second;
  first.config(0, kInput | kEnabled | kRising);
  first.config(1, kOutput);
  first.write(kOutputs, 2);
  first.pin(0, Level::High);
  first.pin(0, Level::Low);
  second.system.restore(first.system.save());
  for (Bench* bench : {&first, &second}) {
    CHECK(bench->irq());
    CHECK(bench->read(kInterrupts) == 1);
    CHECK(bench->read(kOutputs) == 2);
    bench->write(kInterrupts, 1);
    CHECK(!bench->irq());
    bench->pin(0, Level::High);
    CHECK(bench->irq());
  }
}
