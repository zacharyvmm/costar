// Andes' peripherals and the ET171's system controller.  As in
// riscv_peripherals_test.cpp the test is the bus master, and the core sleeps.
#include <doctest/doctest.h>

#include <algorithm>
#include <string>

#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

constexpr uint32_t kSources = 0xE400'0000, kSoftware = 0xE640'0000, kTimer = 0xE600'0000, kSmu = 0xF010'0000,
                   kPit = 0xF040'0000, kWdt = 0xF050'0000, kGpio = 0xF070'0000;
constexpr uint32_t kPriority = 4, kPending = 0x1000, kEnable = 0x2000, kThreshold = 0x20'0000, kClaim = 0x20'0004;
constexpr uint32_t kPitIrq = 22, kGpioIrq = 21;
constexpr uint32_t kMeip = 1u << 11, kMtip = 1u << 7, kMsip = 1u << 3;
constexpr Time kMs = 1'000'000;

// The APB runs at 1 MHz: 12 MHz over 12, as the ET171's start-up code divides.
constexpr int64_t kOscillator = 12'000'000;
constexpr uint32_t kDivideBy12 = 0x23;

BoardSpec andes_board(const std::string& jumpers = "") {
  BoardSpec spec = board();
  std::erase_if(spec.peripherals, [](const PeripheralSpec& part) { return part.name == "plic" || part.name == "clint"; });
  const Params plic = {{"sources", int64_t{1023}}, {"priority_bits", int64_t{8}}};
  for (PeripheralSpec part : std::initializer_list<PeripheralSpec>{
           {.type = "andes-nceplic100", .name = "plic", .base = kSources, .size = 0x200'0000, .params = plic},
           {.type = "andes-plic-sw", .name = "plic_sw", .base = kSoftware, .size = 0x40'0000, .params = plic},
           {.type = "andes-plmt100", .name = "clint", .base = kTimer, .size = 0x1000},
           {.type = "egis-et171-aosmu", .name = "aosmu", .base = kSmu, .size = 0x1000,
            .params = {{"osc_hz", kOscillator}, {"apb", std::string("clint pit0 wdt")}}},
           {.type = "andes-atcpit100", .name = "pit0", .base = kPit, .size = 0x1000, .irqs = {kPitIrq}},
           {.type = "andes-atcwdt200", .name = "wdt", .base = kWdt, .size = 0x1000, .params = {{"smu", std::string("aosmu")}}},
           {.type = "andes-atcgpio100", .name = "gpio0", .base = kGpio, .size = 0x1000, .irqs = {kGpioIrq},
            .params = {{"jumpers", jumpers}}}}) {
    spec.peripherals.push_back(std::move(part));
  }
  return spec;
}

struct Bench : Machine {
  explicit Bench(const BoardSpec& spec = andes_board()) : Machine(Program()({kWfi, kSelf}), spec) {
    run(10);
    write(kSmu + 0x04, kDivideBy12);
  }
  void write(uint32_t address, uint32_t value) { REQUIRE(system.bus().write(address, 4, value)); }
  uint32_t read(uint32_t address) {
    uint32_t value = 0;
    REQUIRE(system.bus().read(address, 4, value));
    return value;
  }
  void pass(Time time) { run(system.now() + time); }
  uint32_t mip() { return static_cast<uint32_t>(named("mip")); }
  void take_from_plic(uint32_t source) {
    write(kSources + kPriority * source, 1);
    write(kSources + kEnable + source / 32 * 4, 1u << source % 32);
  }
  size_t resets() {
    return static_cast<size_t>(std::ranges::count_if(
        out.events, [](const std::string& event) { return event.find("watchdog") != std::string::npos; }));
  }
};

}  // namespace

TEST_CASE("NCEPLIC100: firmware sets pending bits, and each PLIC has its own interrupt") {
  Bench bench;
  for (const auto& [plic, interrupt] : {std::pair(kSources, kMeip), std::pair(kSoftware, kMsip)}) {
    CHECK(bench.read(plic + 0x1080) == 0);              // all by level
    CHECK(bench.read(plic + 0x1100) == (1u << 16 | 1023));  // targets, sources
    bench.write(plic + kPriority * 33, 200);
    bench.write(plic + kEnable + 4, 2);
    bench.write(plic + kPending + 4, 2);
    CHECK(bench.read(plic + kPending + 4) == 2);
    CHECK(bench.mip() == interrupt);
    bench.write(plic + kThreshold, 200);
    CHECK(bench.mip() == 0);
    bench.write(plic + kThreshold, 199);
    CHECK(bench.read(plic + kClaim) == 33);
    CHECK(bench.mip() == 0);
    bench.write(plic + kClaim, 33);
    CHECK(bench.read(plic + kPending + 4) == 0);
  }
  bench.write(kSources + kPending, 1);  // there is no source 0
  CHECK(bench.read(kSources + kPending) == 0);
}

TEST_CASE("a PLIC that isn't Andes' ignores writes to its pending bits") {
  Machine machine(Program()({kWfi, kSelf}));
  machine.run(10);
  REQUIRE(machine.system.bus().write(kPlic + 0x1000, 4, 2));
  CHECK(machine.word(kPlic + 0x1000) == 0);
}

TEST_CASE("PLMT: mtime runs at the APB clock and keeps its count when that changes") {
  Bench bench;
  bench.write(kTimer, 0);
  bench.write(kTimer + 4, 0);
  bench.pass(kMs);
  CHECK(bench.read(kTimer) == 1000);
  bench.write(kSmu + 0x04, kDivideBy12 + 2);  // the APB's divider: 3, not 2
  bench.pass(3 * kMs);
  CHECK(bench.read(kTimer) == doctest::Approx(3000).epsilon(0.001));
  const uint32_t now = bench.read(kTimer);
  bench.write(kTimer + 8, now + 1000);
  bench.write(kTimer + 12, 0);
  bench.pass(kMs + kMs / 2 - 10'000);
  CHECK(bench.mip() == 0);
  bench.pass(20'000);
  CHECK(bench.mip() == kMtip);
  bench.write(kTimer + 12, 1);
  CHECK(bench.mip() == 0);
}

TEST_CASE("ATCPIT100: a 32-bit timer interrupts every reload + 1 clocks") {
  Bench bench;
  bench.take_from_plic(kPitIrq);
  bench.write(kPit + 0x20, 0x9);  // 32 bits, APB clock
  bench.write(kPit + 0x24, 999);
  bench.write(kPit + 0x14, 1);
  bench.write(kPit + 0x1C, 1);
  CHECK(bench.read(kPit + 0x28) == 999);
  bench.pass(kMs - 2000);
  CHECK(bench.read(kPit + 0x18) == 0);
  bench.pass(4000);
  CHECK(bench.read(kPit + 0x18) == 1);
  CHECK(bench.mip() == kMeip);
  CHECK(bench.read(kPit + 0x28) == doctest::Approx(998).epsilon(0.003));
  // Rounds that pass while the bit is set aren't lost to the count.
  bench.pass(3 * kMs);
  CHECK(bench.read(kPit + 0x28) == doctest::Approx(998).epsilon(0.003));
  bench.write(kPit + 0x18, 1);
  CHECK(bench.read(kPit + 0x18) == 0);
  bench.pass(kMs);
  CHECK(bench.read(kPit + 0x18) == 1);
  // Stopped, it holds its count, and starts from the new reload value.
  bench.write(kPit + 0x24, 99);
  bench.write(kPit + 0x1C, 0);
  const uint32_t held = bench.read(kPit + 0x28);
  bench.pass(kMs);
  CHECK(bench.read(kPit + 0x28) == held);
  bench.write(kPit + 0x1C, 1);
  CHECK(bench.read(kPit + 0x28) == 99);
}

TEST_CASE("ATCPIT100: a channel is also two timers or four, and may use the external clock") {
  Bench bench;
  bench.write(kPit + 0x30, 0xA);  // channel 1: 16 bits, APB clock
  bench.write(kPit + 0x34, 1999u << 16 | 999);
  bench.write(kPit + 0x40, 0x3);  // channel 2: 8 bits, 32768 Hz
  bench.write(kPit + 0x44, 0xFF'7F'3F'1F);
  bench.write(kPit + 0x1C, 0xF30);
  bench.pass(kMs - 2000);
  CHECK(bench.read(kPit + 0x18) == 0x100);  // 32 clocks of 30.5 us
  bench.pass(4000);
  CHECK(bench.read(kPit + 0x18) == 0x110);
  bench.pass(kMs);
  CHECK(bench.read(kPit + 0x18) == 0x330);
  bench.pass(6 * kMs);
  CHECK(bench.read(kPit + 0x18) == 0xF30);
}

TEST_CASE("ATCWDT200: two stages of the external clock, then a reset that the ET171 remembers") {
  constexpr uint32_t control = kWdt + 0x10, restart = kWdt + 0x14, unlock = kWdt + 0x18, status = kWdt + 0x1C;
  Bench bench;
  CHECK((bench.read(kSmu + 0x1C) & 0x7000) == 0x2000);  // power on
  bench.write(control, 0x9);
  CHECK(bench.read(control) == 0);  // it is locked
  bench.write(unlock, 0x5AA5);
  bench.write(control, 0x9);  // 2^6 and 2^7 clocks: 1.95 and 3.9 ms
  CHECK(bench.read(control) == 9);
  bench.pass(kMs);
  CHECK(bench.read(status) == 0);
  bench.pass(kMs);
  CHECK(bench.read(status) == 1);
  bench.pass(3 * kMs);
  bench.write(unlock, 0x5AA5);
  bench.write(restart, 0xCAFE);
  bench.pass(5 * kMs);
  CHECK(bench.resets() == 0);
  bench.write(restart, 0xCAFE);  // locked again: no food
  bench.pass(kMs);
  CHECK(bench.resets() == 1);
  CHECK(bench.read(control) == 0);
  CHECK((bench.read(kSmu + 0x1C) & 0x7000) == 0x1000);  // the watchdog
}

TEST_CASE("ATCGPIO100: modes of the interrupts, on pins that a jumper joins") {
  constexpr uint32_t in = kGpio + 0x20, direction = kGpio + 0x28, clear = kGpio + 0x2C, set = kGpio + 0x30,
                     enable = kGpio + 0x50, mode0 = kGpio + 0x54, status = kGpio + 0x64;
  Bench bench(andes_board("4:5"));
  bench.take_from_plic(kGpioIrq);
  bench.write(direction, 1 << 4);
  CHECK(bench.read(in) == 0);
  bench.write(set, 1 << 4);
  CHECK(bench.read(in) == 0x30);
  bench.write(enable, 1 << 5);
  const auto after = [&](uint32_t mode, bool high) {
    bench.write(high ? clear : set, 1 << 4);
    bench.write(mode0, mode << 20);
    bench.write(status, ~0u);
    bench.write(high ? set : clear, 1 << 4);
    return bench.read(status) != 0;
  };
  CHECK(after(6, true));  // rising
  CHECK(bench.mip() == kMeip);
  CHECK_FALSE(after(6, false));
  CHECK(after(5, false));  // falling
  CHECK_FALSE(after(5, true));
  CHECK(after(7, true));  // both
  CHECK(after(7, false));
  CHECK(after(3, false));  // low
  bench.write(status, ~0u);
  CHECK(bench.read(status) == 1 << 5);  // it still is
  bench.write(set, 1 << 4);
  bench.write(status, ~0u);
  CHECK(bench.read(status) == 0);
}

TEST_CASE("ATCGPIO100: pulls, and levels from outside") {
  Bench bench;
  bench.write(kGpio + 0x44, 1 << 1);  // pin 0 is pulled up, pin 1 down
  bench.write(kGpio + 0x40, 3);
  CHECK(bench.read(kGpio + 0x20) == 1);
  bench.system.input("gpio0", 0, 2);
  CHECK(bench.read(kGpio + 0x20) == 2);
}

TEST_CASE("Andes: a snapshot holds all of it") {
  const auto prepare = [](Bench& bench) {
    bench.write(kPit + 0x20, 0x9);
    bench.write(kPit + 0x24, 700);
    bench.write(kPit + 0x1C, 1);
    bench.write(kWdt + 0x18, 0x5AA5);
    bench.write(kWdt + 0x10, 0x9);
    bench.write(kTimer + 8, 5000);
    bench.write(kTimer + 12, 0);
    bench.write(kGpio + 0x28, 3);
    bench.write(kGpio + 0x24, 1);
    bench.pass(2 * kMs);
  };
  Bench first, second;
  prepare(first);
  second.system.restore(first.system.save());
  first.pass(8 * kMs);
  second.pass(8 * kMs);
  CHECK(first.system.save() == second.system.save());
}
