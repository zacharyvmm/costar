// The shipped boards connected to each other: GPIO wires, reset pins.

#include <doctest/doctest.h>

#include <algorithm>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "costar/lin.hpp"
#include "costar/scenario.hpp"
#include "costar/session.hpp"
#include "costar/world.hpp"
#include "register_script.hpp"

using namespace costar;

namespace {

constexpr uint32_t kRccAhb1 = 0x4002'3830, kRccCsr = 0x4002'3874;
constexpr uint32_t kGpioB = 0x4002'0400, kModer = 0x00, kOtyper = 0x04, kPupdr = 0x0C, kIdr = 0x10, kBsrr = 0x18;
constexpr uint32_t kP0 = 0x5000'0000, kIn = 0x510, kDirSet = 0x518, kOutSet = 0x508, kOutClr = 0x50C, kPinCnf = 0x700;

std::vector<TraceRecord> of(const World& world, uint32_t machine, const std::string& label) {
  std::vector<TraceRecord> found;
  for (const TraceRecord& r : world.trace().records()) {
    if (r.machine == machine && r.label == label) found.push_back(r);
  }
  return found;
}

}  // namespace

TEST_CASE("links: a pin of an STM32 interrupts nobody, but an nRF sees each edge after the wire's delay") {
  RegisterScript stm32, nrf(0);
  stm32.write(kRccAhb1, 1u << 1).write(kGpioB + kModer, 0x280 | 1u << 10);
  for (int i = 0; i < 3; ++i) stm32.write(kGpioB + kBsrr, 1u << 5).write(kGpioB + kBsrr, 1u << 21);
  stm32.write(kGpioB + kBsrr, 1u << 5);
  nrf.write(kP0 + kPinCnf + 4 * 11, 0).wait(kP0 + kIn, 1u << 11, 1u << 11).wait(kP0 + kIn, 1u << 11, 0);
  nrf.write(kP0 + kDirSet, 1u << 3).write(kP0 + kOutSet, 1u << 3);
  for (const Time delay : {Time{100}, Time{1000}, Time{12345}}) {
    CAPTURE(delay);
    const Scenario scenario =
        parse_scenario(machine("stm", stm32.file(), "nucleo_f411re") + machine("nrf", nrf.file(), "nrf52840dk") +
                           "[[gpio]]\nname = \"line\"\nfrom = \"stm.gpiob.5\"\nto = \"nrf.gpio0.11\"\ndelay_ns = " +
                           std::to_string(delay) + "\n",
                       "test.toml");
    World world;
    build_world(scenario, world);
    world.run_until(milliseconds(1));
    CHECK(warnings(world) == "");
    const std::vector<TraceRecord> sent = of(world, 0, "pin"), seen = of(world, 1, "set");
    REQUIRE(sent.size() == 8);  // the first when PB5 becomes an output
    REQUIRE(seen.size() == sent.size());
    for (size_t i = 0; i < sent.size(); ++i) {
      CHECK(seen[i].at == sent[i].at + delay);
      CHECK(seen[i].text == "gpio0[27]=" + std::to_string(sent[i].value));
    }
    CHECK(of(world, 1, "reg").back().text == "gpio0[1]=8");

    // Slices and snapshots change nothing.
    World sliced;
    build_world(scenario, sliced);
    for (Time at = 777; at < milliseconds(1); at += 7777) {
      sliced.run_until(at);
      if (at % 5 == 0) {
        World restored;
        build_world(scenario, restored);
        restored.restore(sliced.save(), sliced.trace().records());
        restored.run_until(milliseconds(1));
        CHECK(restored.trace().records() == world.trace().records());
      }
    }
    sliced.run_until(milliseconds(1));
    CHECK(sliced.trace().records() == world.trace().records());
  }
}

TEST_CASE("links: open-drain pins of two chips share a line with one's own pull-up") {
  RegisterScript stm32, nrf(0);
  // PB5: open drain, let go, with the chip's pull-up; pulled low once the nRF did and let go.
  stm32.write(kRccAhb1, 1u << 1).write(kGpioB + kOtyper, 1u << 5).write(kGpioB + kBsrr, 1u << 5);
  stm32.write(kGpioB + kModer, 0x280 | 1u << 10).write(kGpioB + kPupdr, 0x100 | 1u << 10);
  stm32.wait(kGpioB + kIdr, 1u << 5, 0).read(kGpioB + kIdr, 0).wait(kGpioB + kIdr, 1u << 5, 1u << 5).read(kGpioB + kIdr, 1);
  stm32.write(kGpioB + kBsrr, 1u << 21);
  // P0.11: S0D1, an output that only pulls low.
  nrf.write(kP0 + kOutSet, 1u << 11).write(kP0 + kPinCnf + 4 * 11, 1 | 6u << 8);
  nrf.wait(kP0 + kIn, 1u << 11, 1u << 11);
  for (int i = 0; i < 20; ++i) nrf.read(kP0 + kIn, 4);  // longer than the STM32 takes to look
  nrf.write(kP0 + kOutClr, 1u << 11).wait(kP0 + kIn, 1u << 11, 0);
  for (int i = 0; i < 20; ++i) nrf.read(kP0 + kIn, 4);
  nrf.write(kP0 + kOutSet, 1u << 11).wait(kP0 + kIn, 1u << 11, 1u << 11).wait(kP0 + kIn, 1u << 11, 0);
  nrf.read(kP0 + kIn, 5);
  const Scenario scenario =
      parse_scenario(machine("stm", stm32.file(), "nucleo_f411re") + machine("nrf", nrf.file(), "nrf52840dk") +
                         "[[gpio]]\nname = \"line\"\npins = [\"stm.gpiob.5\", \"nrf.gpio0.11\"]\n",
                     "test.toml");
  World world;
  build_world(scenario, world);
  world.run_until(milliseconds(1));
  CHECK(warnings(world) == "");
  CHECK((ram_word(world, 0, 0) & 1u << 5) == 0);
  CHECK((ram_word(world, 0, 1) & 1u << 5) != 0);
  CHECK((ram_word(world, 1, 5) & 1u << 11) == 0);
  std::string levels;
  for (const TraceRecord& r : world.trace().records()) {
    if (r.label == "pin") levels += std::to_string(r.machine) + *r.text + " ";
  }
  CHECK(levels == "0line=1 1line=0 1line=1 0line=0 ");
  CHECK(of(world, 0, "contention").empty());
}

TEST_CASE("links: two chips' pins on a wire read the same level, whatever pulls each has") {
  // STM32: PB5's PUPDR and nRF: P0.11's PULL, for none, up and down.
  const uint32_t pupdr[] = {0, 1, 2}, pull[] = {0, 3, 1};
  for (const std::string pulled : {"none", "up", "down"}) {
    for (unsigned a = 0; a < 3; ++a) {
      for (unsigned b = 0; b < 3; ++b) {
        CAPTURE(pulled);
        CAPTURE(a);
        CAPTURE(b);
        RegisterScript stm32, nrf(0);
        stm32.write(kRccAhb1, 1u << 1).write(kGpioB + kPupdr, 0x100 | pupdr[a] << 10).read(kGpioB + kIdr, 0);
        nrf.write(kP0 + kPinCnf + 4 * 11, pull[b] << 2).read(kP0 + kIn, 0);
        for (int i = 0; i < 200; ++i) stm32.read(kGpioB + kIdr, 1), nrf.read(kP0 + kIn, 1);
        const Scenario scenario = parse_scenario(
            machine("stm", stm32.file(), "nucleo_f411re") + machine("nrf", nrf.file(), "nrf52840dk") +
                "[[gpio]]\npins = [\"stm.gpiob.5\", \"nrf.gpio0.11\"]\npull = \"" + pulled + "\"\ndelay_us = 20\n",
            "test.toml");
        World world;
        build_world(scenario, world);
        world.run_until(milliseconds(1));
        CHECK(warnings(world) == "");
        const bool down = a == 2 || b == 2 || pulled == "down", up = a == 1 || b == 1 || pulled == "up";
        CHECK((ram_word(world, 0, 1) >> 5 & 1) == (up && !down));
        CHECK((ram_word(world, 1, 1) >> 11 & 1) == (up && !down));
        // Its own pull and the wire's count at once, the other chip's after the delay.
        CHECK((ram_word(world, 0, 0) >> 5 & 1) == (pulled == "up" ? a != 2 : pulled == "none" && a == 1));
      }
    }
  }
}

TEST_CASE("links: edges within one quantum all arrive, in their order and as far apart, and restore from anywhere") {
  RegisterScript stm32, nrf(0);
  stm32.write(kRccAhb1, 1u << 1).write(kGpioB + kModer, 0x280 | 1u << 10);
  for (int i = 0; i < 5; ++i) stm32.write(kGpioB + kBsrr, 1u << 5).write(kGpioB + kBsrr, 1u << 21);
  nrf.write(kP0 + kPinCnf + 4 * 11, 0);
  for (int i = 0; i < 50; ++i) nrf.read(kP0 + kIn, 1);
  for (const std::string delay : {"", "delay_us = 3\n"}) {
    CAPTURE(delay);
    const Scenario scenario =
        parse_scenario(machine("stm", stm32.file(), "nucleo_f411re") + machine("nrf", nrf.file(), "nrf52840dk") +
                           "[[gpio]]\nname = \"line\"\nfrom = \"stm.gpiob.5\"\nto = \"nrf.gpio0.11\"\n" + delay,
                       "test.toml");
    const Time quantum = microseconds(20);
    World world;
    build_world(scenario, world);
    world.set_quantum(quantum);
    world.run_until(microseconds(200));
    const std::vector<TraceRecord> sent = of(world, 0, "pin"), seen = of(world, 1, "set");
    REQUIRE(sent.size() == 11);
    REQUIRE(seen.size() == sent.size());
    for (size_t i = 0; i < sent.size(); ++i) {
      CHECK(seen[i].at == sent[i].at + (delay.empty() ? quantum : microseconds(3)));
      CHECK(seen[i].text == "gpio0[27]=" + std::to_string(sent[i].value));
    }
    CHECK((ram_word(world, 1, 1) >> 11 & 1) == 0);
    // Between an edge and its arrival, too.
    for (const TraceRecord& edge : sent) {
      for (const Time at : {edge.at, edge.at + 1, edge.at + microseconds(1)}) {
        World first, then;
        build_world(scenario, first);
        build_world(scenario, then);
        first.set_quantum(quantum);
        then.set_quantum(quantum);
        first.run_until(at);
        then.restore(first.save(), first.trace().records());
        then.run_until(microseconds(200));
        CHECK(then.trace().records() == world.trace().records());
      }
    }
  }
}

TEST_CASE("links: a wire whose delay is 0 is one without a delay") {
  RegisterScript stm32, nrf(0);
  stm32.write(kRccAhb1, 1u << 1).write(kGpioB + kModer, 0x280 | 1u << 10);
  for (int i = 0; i < 3; ++i) stm32.write(kGpioB + kBsrr, 1u << 5).write(kGpioB + kBsrr, 1u << 21);
  nrf.write(kP0 + kPinCnf + 4 * 11, 0);
  for (int i = 0; i < 50; ++i) nrf.read(kP0 + kIn, 1);
  const std::string boards = machine("stm", stm32.file(), "nucleo_f411re") + machine("nrf", nrf.file(), "nrf52840dk");
  const auto run = [&](const std::string& delay, World& world) {
    build_world(parse_scenario(boards + "[[gpio]]\nname = \"line\"\nfrom = \"stm.gpiob.5\"\nto = \"nrf.gpio0.11\"\n" + delay, "test.toml"), world);
    world.run_until(milliseconds(1));
  };
  World none;
  run("", none);
  const std::vector<TraceRecord> sent = of(none, 0, "pin"), seen = of(none, 1, "set");
  REQUIRE(sent.size() == 7);
  REQUIRE(seen.size() == sent.size());
  for (size_t i = 0; i < sent.size(); ++i) CHECK(seen[i].at == sent[i].at + kDefaultQuantum);
  for (const std::string delay : {"delay_ms = 0\n", "delay_us = 0\n", "delay_ns = 0\n"}) {
    World zero;
    run(delay, zero);
    CHECK(zero.trace().records() == none.trace().records());
  }
}

TEST_CASE("links: another quantum counts from when it is set") {
  RegisterScript stm32, nrf(0);
  stm32.write(kRccAhb1, 1u << 1).write(kGpioB + kModer, 0x280 | 1u << 10);
  // Far enough apart that none is on its way when the next is made.
  for (uint32_t i = 0; i < 20; ++i) {
    stm32.write(kGpioB + kBsrr, 1u << (i % 2 == 0 ? 5 : 21));
    for (int n = 0; n < 60; ++n) stm32.read(kGpioB + kIdr, 1);
  }
  for (int i = 0; i < 4000; ++i) nrf.read(kP0 + kIn, 1);
  const std::string boards = machine("stm", stm32.file(), "nucleo_f411re") + machine("nrf", nrf.file(), "nrf52840dk");
  World world;
  build_world(parse_scenario(boards + "[[gpio]]\nname = \"line\"\nfrom = \"stm.gpiob.5\"\nto = \"nrf.gpio0.11\"\n", "test.toml"), world);
  world.set_quantum(microseconds(20));
  world.run_until(microseconds(100));
  world.set_quantum(microseconds(1));
  world.run_until(microseconds(400));
  const std::vector<TraceRecord> sent = of(world, 0, "pin"), seen = of(world, 1, "set");
  REQUIRE(sent.size() > 5);
  REQUIRE(seen.size() == sent.size());
  CHECK(sent[1].at + microseconds(20) < sent[2].at);
  CHECK(seen.front().at == sent.front().at + microseconds(20));
  CHECK(seen.back().at == sent.back().at + microseconds(1));
}

TEST_CASE("links: a pin resets another board, which keeps its RAM and learns why it starts") {
  RegisterScript boss(0), stm32;
  boss.write(kP0 + kOutSet, 1u << 4).write(kP0 + kDirSet, 1u << 4);
  for (int i = 0; i < 20; ++i) boss.read(kP0 + kIn, 1);
  boss.write(kP0 + kOutClr, 1u << 4);
  for (int i = 0; i < 20; ++i) boss.read(kP0 + kIn, 1);
  boss.write(kP0 + kOutSet, 1u << 4);
  // Drives PB6, copies the reset flags to a word of RAM and clears them.
  stm32.write(kRccAhb1, 1u << 1).write(kGpioB + kBsrr, 1u << 6).write(kGpioB + kModer, 0x280 | 1u << 12).read(kRccCsr, 2);
  stm32.write(kRccCsr, 1u << 24);
  const Scenario scenario =
      parse_scenario(machine("boss", boss.file(), "nrf52840dk") + machine("mcu", stm32.file(), "nucleo_f411re") + R"(
[[gpio]]
name = "nrst"
from = "boss.gpio0.4"
resets = ["mcu"]
pull = "up"
delay_ns = 200
[[gpio]]
name = "alive"
from = "mcu.gpiob.6"
to = "boss.gpio0.5"
pull = "down"
[[input]]
at_ns = 100
target = "mcu"
symbol = "0x20000100"
write_hex = "01020304"
)",
                     "test.toml");
  World world;
  build_world(scenario, world);
  world.run_until(milliseconds(1));
  CHECK(warnings(world) == "");
  const std::vector<TraceRecord> resets = of(world, 1, "reset"), lines = of(world, 0, "pin");
  REQUIRE(resets.size() == 2);
  CHECK(resets[0].value == 0);
  CHECK(resets[1].value == 1);
  CHECK(resets[1].at - resets[0].at == lines.back().at - lines[lines.size() - 2].at);
  CHECK(world.machine(1).read_variable("0x20000100", 0, 4) == Frame{1, 2, 3, 4});
  CHECK((ram_word(world, 1, 2) >> 24) == 0x04);  // PINRSTF only
  // Its own pin let go while it was held, and came back.
  std::string alive;
  for (const TraceRecord& r : of(world, 1, "pin")) {
    const bool at_once = r.at >= resets[0].at && r.at < resets[0].at + 63;  // within a cycle
    alive += *r.text + (r.at < resets[0].at ? "@before " : at_once ? "@low " : "@after ");
  }
  CHECK(alive == "alive=1@before alive=0@low alive=1@after ");

  Session session(scenario, {});
  session.run(milliseconds(1));
  session.stopped().get();
  session.seek(resets[0].at + 100);
  CHECK(session.read_variable(1, "0x20000100", 0, 4) == Frame{1, 2, 3, 4});
}

namespace {

constexpr uint32_t kRccApb1 = 0x4002'3840, kCan1 = 0x4000'6400;
constexpr uint32_t kMcr = 0x00, kMsr = 0x04, kTsr = 0x08, kRf0r = 0x0C, kEsr = 0x18, kBtr = 0x1C, kTi0r = 0x180, kRi0r = 0x1B0;

// A bxCAN controller at 500 kbit/s from the 16 MHz that the chip starts with,
// which takes every frame.
void start_can(RegisterScript& script) {
  script.write(kRccApb1, 1u << 25 | 1u << 28).write(kCan1 + kMcr, 1).wait(kCan1 + kMsr, 1, 1);
  script.write(kCan1 + kBtr, 1 | 12u << 16 | 1u << 20);  // 2 * (1 + 13 + 2) clocks a bit
  script.write(kCan1 + 0x20C, 1).write(kCan1 + 0x21C, 1).write(kCan1 + 0x200, 0x2A1C'0E00);
  script.write(kCan1 + kMcr, 1u << 6).wait(kCan1 + kMsr, 1, 0);  // ABOM
}

void send(RegisterScript& script, uint32_t id, uint32_t data) {
  script.write(kCan1 + kTi0r + 4, 4).write(kCan1 + kTi0r + 8, data).write(kCan1 + kTi0r, id << 21 | 1);
}

}  // namespace

TEST_CASE("links: bxCAN controllers arbitrate, and one alone has its error counter say so") {
  RegisterScript urgent, other, alone;
  for (RegisterScript* script : {&urgent, &other, &alone}) start_can(*script);
  send(urgent, 0x100, 0x1111'1111);
  urgent.wait(kCan1 + kTsr, 3, 3).read(kCan1 + kTsr, 0).wait(kCan1 + kRf0r, 3, 1).read(kCan1 + kRi0r + 8, 1);
  send(other, 0x200, 0x2222'2222);
  other.wait(kCan1 + kTsr, 3, 3).read(kCan1 + kTsr, 0).wait(kCan1 + kRf0r, 3, 1).read(kCan1 + kRi0r + 8, 1);
  send(alone, 0x300, 0);
  alone.wait(kCan1 + kEsr, 2, 2).read(kCan1 + kEsr, 0).read(kCan1 + kTsr, 1);
  const std::string board = "stm32f4_disco";
  const Scenario scenario = parse_scenario(
      machine("a", urgent.file(), board) + machine("b", other.file(), board) + machine("c", alone.file(), board) +
          "[[machine]]\nname = \"off\"\ndevices = [{ name = \"can\", kind = \"channel\" }]\n" +
          "[[can]]\nendpoints = [\"a.can1\", \"b.can1\"]\nbits_per_second = 500000\n"
          "[[can]]\nendpoints = [\"c.can1\", \"off.can\"]\nbits_per_second = 500000\nfaults = [{ kind = \"drop\" }]\n",
      "test.toml");
  World world;
  build_world(scenario, world);
  world.run_until(milliseconds(10));
  CHECK(warnings(world) == "");
  CHECK(ram_word(world, 0, 1) == 0x2222'2222);
  CHECK(ram_word(world, 1, 1) == 0x1111'1111);
  CHECK((ram_word(world, 0, 0) & 0xF) == 3);  // sent, at once
  CHECK((ram_word(world, 1, 0) & 0x3) == 3);
  const uint32_t errors = ram_word(world, 2, 0);
  CHECK((errors >> 16 & 0xFF) == 128);
  CHECK((errors >> 4 & 7) == 3);  // acknowledgement
  CHECK((errors & 7) == 3);       // warning and passive
  bool lost = false;
  for (const TraceRecord& r : of(world, 1, "can")) lost |= (*r.text).find("lost arbitration") != std::string::npos;
  CHECK(lost);

  World sliced;
  build_world(scenario, sliced);
  for (Time at = 33'333; at < milliseconds(1); at += 77'777) {
    sliced.run_until(at);
    World restored;
    build_world(scenario, restored);
    restored.restore(sliced.save(), sliced.trace().records());
    restored.run_until(milliseconds(10));
    CHECK(restored.trace().records() == world.trace().records());
  }
}

TEST_CASE("links: a CAN bus doesn't hold back a machine that has nothing to do with it, nor trip over it") {
  RegisterScript first, second, busy(0);
  for (RegisterScript* script : {&first, &second}) start_can(*script);
  send(first, 0x100, 0x1111'1111);
  first.wait(kCan1 + kRf0r, 3, 1).read(kCan1 + kRi0r + 8, 1);
  second.wait(kCan1 + kRf0r, 3, 1).read(kCan1 + kRi0r + 8, 1);
  send(second, 0x200, 0x2222'2222);
  for (int i = 0; i < 3000; ++i) busy.read(kP0 + kIn, 0);
  const std::string board = "stm32f4_disco";
  const std::string nodes = machine("a", first.file(), board) + machine("b", second.file(), board);
  const std::string bus = "[[can]]\nendpoints = [\"a.can1\", \"b.can1\"]\nbits_per_second = 500000\n";
  const auto nodes_records = [](const World& world) {
    std::vector<TraceRecord> found;
    for (const TraceRecord& r : world.trace().records()) {
      if (r.machine < 2) found.push_back(r);
    }
    return found;
  };
  World alone;
  build_world(parse_scenario(nodes + bus, "test.toml"), alone);
  alone.run_until(milliseconds(5));
  CHECK(ram_word(alone, 0, 1) == 0x2222'2222);
  CHECK(ram_word(alone, 1, 1) == 0x1111'1111);

  const Scenario scenario = parse_scenario(nodes + machine("busy", busy.file(), "nrf52840dk") + bus, "test.toml");
  std::optional<std::vector<TraceRecord>> once;
  for (const Time quantum : {microseconds(1), microseconds(10), milliseconds(1)}) {
    for (const Time slice : {Time{777}, Time{33'333}, milliseconds(5)}) {
      CAPTURE(quantum);
      CAPTURE(slice);
      World world;
      build_world(scenario, world);
      world.set_quantum(quantum);
      for (Time at = slice; at < milliseconds(5); at += slice) world.run_until(at);
      world.run_until(milliseconds(5));
      CHECK(warnings(world) == "");
      CHECK(nodes_records(world) == nodes_records(alone));
      if (!once) once = world.trace().records();
      CHECK(world.trace().records() == *once);
    }
  }
}

namespace {

constexpr uint32_t kUsart2 = 0x4000'4400, kSr = 0x00, kDr = 0x04, kBrr = 0x08, kCr1 = 0x0C, kCr2 = 0x10;

// A USART in LIN mode, with this divider of the 16 MHz that the chip starts with.
void start_lin(RegisterScript& script, uint32_t divider) {
  script.write(kRccApb1, 1u << 17).write(kUsart2 + kBrr, divider).write(kUsart2 + kCr2, 1u << 14);
  script.write(kUsart2 + kCr1, 1u << 13 | 1u << 3 | 1u << 2);
}
// One after another, as soon as there is room.
void send_bytes(RegisterScript& script, const Frame& bytes) {
  for (const uint8_t byte : bytes) script.wait(kUsart2 + kSr, 1u << 7, 1u << 7).write(kUsart2 + kDr, byte);
}

}  // namespace

TEST_CASE("links: boards on a LIN bus command and answer, whether they are slower or faster than the bus") {
  const uint8_t id = lin_protected_id(0x10);
  const Frame response{1, 2, lin_checksum(0x10, {1, 2}, false)};
  for (const bool commands : {true, false}) {
    for (const bool stays_awake : {true, false}) {
      // 19200 bit/s are 833.3 clocks a bit.
      for (const uint32_t divider : {817u, 832u, 833u, 834u, 836u, 840u, 850u}) {
        CAPTURE(commands);
        CAPTURE(stays_awake);
        CAPTURE(divider);
        RegisterScript board;
        start_lin(board, divider);
        if (commands) {
          board.write(kUsart2 + kCr1, 1u << 13 | 1u << 3 | 1u << 2 | 1);  // a break
          send_bytes(board, {0x55, id});
        } else {
          for (uint32_t n = 0; n < 3; ++n) board.wait(kUsart2 + kSr, 1u << 5, 1u << 5).read(kUsart2 + kDr, n);
        }
        send_bytes(board, response);
        if (stays_awake) {
          for (int i = 0; i < 4000; ++i) board.read(kUsart2 + kSr, 5);
        }
        const std::string frames = commands ? "" : "frames = [{ id = 16, length = 2, every_ms = 50 }]\n";
        const Scenario scenario = parse_scenario(
            machine("mcu", board.file(), "stm32f4_disco") + "[[lin]]\nname = \"lin1\"\nendpoints = [\"mcu.usart2\"]\n" + frames, "test.toml");
        World world;
        build_world(scenario, world);
        world.run_until(milliseconds(20));
        CHECK(warnings(world) == "");
        const std::vector<TraceRecord> heard = of(world, 1, "lin");
        REQUIRE(heard.size() == 1);
        CHECK(heard[0].text == "0x10 [2] 01 02");
        World sliced;
        build_world(scenario, sliced);
        for (Time at = 0; at < milliseconds(20); at += 333'333) sliced.run_until(at);
        sliced.run_until(milliseconds(20));
        CHECK(sliced.trace().records() == world.trace().records());
      }
    }
  }
}

namespace {

// SPI1 of a chip, with DMA and a chip select on port B, as the HAL's HAL_SPI_TransmitReceive()
// and HAL_SPI_TransmitReceive_DMA() use them.  A turn is what one access of the data register holds.
class SpiFirmware {
 public:
  SpiFirmware(const std::string& board, bool wide, bool master) : first_(board == "nucleo_f411re"), master_(master) {
    const bool g0 = board == "nucleo_g071rb", l4 = board == "nucleo_l476rg";
    gpio_ = first_ ? 0x4002'0400 : g0 ? 0x5000'0400 : 0x4800'0400;
    dma_ = first_ ? 0x4002'6400 : 0x4002'0000;
    pin_ = g0 ? 0 : 6;
    mask_ = first_ && !wide ? 0xFF : 0xFFFF;
    if (first_) {
      script_.write(0x4002'3830, 1u << 22 | 1u << 1).write(0x4002'3844, 1u << 12);
    } else if (g0) {
      script_.write(0x4002'1038, 0x101).write(0x4002'1034, 2).write(0x4002'1040, 1u << 12);
    } else {
      script_.write(0x4002'1048, l4 ? 0x101 : 0x105).write(0x4002'104C, 2).write(0x4002'1060, 1u << 12);
    }
    if (l4) script_.write(dma_ + 0xA8, 0x110);
    else if (!first_) script_.write(0x4002'0804, g0 ? 16 : 10).write(0x4002'0808, g0 ? 17 : 11);
    // On the newer SPI two frames of 8 bits go in one access.
    control2_ = first_ ? 0 : wide ? 0xF00 : 0x700;
    script_.write(kSpi + 4, control2_);
    const uint32_t control = (first_ && wide ? 1u << 11 : 0) | 1u << 9 | (master ? 1u << 8 | 6u << 3 | 1u << 2 : 0);
    if (master) {
      script_.write(gpio_ + 0x18, 1u << pin_).write(gpio_, ~(2u << 2 * pin_));
      script_.write(kSpi, control);
      for (int i = 0; i < 150; ++i) script_.read(gpio_ + 0x10, 100);  // the slave gets ready
    }
    script_.write(kSpi, control | 1u << 6);
  }

  void select(bool on) { script_.write(gpio_ + 0x18, on ? 1u << (pin_ + 16) : 1u << pin_); }
  void put(uint32_t data) { script_.write(kSpi + 0x0C, data & mask_); }
  void take(uint32_t word) { script_.wait(kSpi + 8, 1, 1).read(kSpi + 0x0C, word); }
  void finish() { script_.wait(kSpi + 8, 1u << 7, 0); }  // BSY

  // Turns from kOut and to kIn, in the background; a slave's go on for good.
  void start_dma(const std::vector<uint32_t>& data) {
    const unsigned bytes = mask_ == 0xFF ? 1 : 2, count = static_cast<unsigned>(data.size());
    std::vector<uint32_t> words((bytes * count + 3) / 4, 0);
    for (unsigned i = 0; i < count; ++i) words[i * bytes / 4] |= (data[i] & mask_) << 8 * (i * bytes % 4);
    for (uint32_t i = 0; i < words.size(); ++i) script_.write(kOut + 4 * i, words[i]);
    for (const bool out : {false, true}) {
      const uint32_t channel = dma_ + (first_ ? out ? 0x58 : 0x10 : out ? 0x30 : 0x1C);
      const uint32_t sizes = bytes - 1;
      const uint32_t setting = first_ ? 3u << 25 | sizes << 13 | sizes << 11 | 1u << 10 | (out ? 1u << 6 : 0) | (master_ ? 0 : 1u << 8)
                                      : sizes << 10 | sizes << 8 | 1u << 7 | (out ? 1u << 4 : 0) | (master_ ? 0 : 1u << 5);
      script_.write(channel + 4, count).write(channel + 8, kSpi + 0x0C).write(channel + 12, out ? kOut : kIn);
      script_.write(channel, setting | 1);
    }
    script_.write(kSpi + 4, control2_ | 3);
  }
  void finish_dma() {
    const uint32_t complete = 1u << 5 | (first_ ? 1u << 27 : 1u << 9);
    script_.wait(dma_, complete, complete);
    finish();
    script_.write(kSpi + 4, control2_);
    script_.write(dma_ + (first_ ? 0x10 : 0x1C), 0).write(dma_ + (first_ ? 0x58 : 0x30), 0);
    script_.write(dma_ + (first_ ? 8 : 4), first_ ? 0x0F40'003D : 0xFF0);
  }
  void copy_received(uint32_t word) { script_.read(kIn, word); }

  uint32_t mask() const { return mask_; }
  std::filesystem::path file() { return script_.file(); }

  static constexpr uint32_t kSpi = 0x4001'3000, kOut = kRam + 0x200, kIn = kRam + 0x300;

 private:
  RegisterScript script_;
  bool first_, master_;
  uint32_t gpio_ = 0, dma_ = 0, pin_ = 0, mask_ = 0, control2_ = 0;
};

}  // namespace

// The master raises its chip select after a transaction and starts the next one at once.
TEST_CASE("links: transactions on SPI between two boards follow each other at once, each with its chip select") {
  const std::pair<std::string, std::string> pairs[] = {{"nucleo_g071rb", "nucleo_g474re"}, {"nucleo_l476rg", "nucleo_l476rg"},
                                                       {"nucleo_g474re", "nucleo_g071rb"}, {"nucleo_f411re", "nucleo_f411re"}};
  constexpr uint32_t kTransactions = 3, kTurns = 2, kAll = kTransactions * kTurns;
  std::vector<uint32_t> asked, answered;
  for (uint32_t i = 0; i < kAll; ++i) asked.push_back(0xA1B2 + 0x0305 * i), answered.push_back(0x5C4D + 0x0207 * i);
  for (const auto& [first, second] : pairs) {
    for (const bool wide : {false, true}) {
      for (const bool dma : {false, true}) {
        INFO(first, " to ", second, wide ? ", 16 bits" : ", 8 bits", dma ? ", DMA" : "");
        SpiFirmware master(first, wide, true), slave(second, wide, false);
        for (uint32_t t = 0; t < kTransactions; ++t) {
          master.select(true);
          if (dma) {
            master.start_dma({asked.begin() + t * kTurns, asked.begin() + (t + 1) * kTurns});
            master.finish_dma();
          } else {
            for (uint32_t i = t * kTurns; i < (t + 1) * kTurns; ++i) master.put(asked[i]), master.take(i);
            master.finish();
          }
          master.select(false);
          if (dma) master.copy_received(t);
        }
        if (dma) {
          slave.start_dma(answered);
        } else {
          slave.put(answered[0]);
          for (uint32_t i = 0; i < kAll; ++i) {
            slave.take(i);
            if (i + 1 < kAll) slave.put(answered[i + 1]);
          }
        }
        const Scenario scenario = parse_scenario(machine("master", master.file(), first) + machine("slave", slave.file(), second) +
                                                     "[[wire]]\nendpoints = [\"master.spi1\", \"slave.spi1\"]\nlatency_ns = 1000\n",
                                                 "test.toml");
        World world;
        build_world(scenario, world);
        world.run_until(milliseconds(20));
        CHECK(warnings(world) == "");
        // By polling each turn is in a word of its own; DMA packs them, the master's by transaction.
        const uint32_t size = !dma ? 4 : master.mask() == 0xFF ? 1 : 2;
        const auto turns = [&](uint32_t of, const std::string& at, uint32_t gap) {
          std::vector<uint32_t> found;
          for (uint32_t i = 0; i < kAll; ++i) {
            const Frame data = world.machine(of).read_variable(at, i * size + i / kTurns * gap, size);
            found.push_back(data[0] | (size > 1 ? data[1] << 8 : 0));
          }
          return found;
        };
        std::vector<uint32_t> to_slave = asked, to_master = answered;
        for (uint32_t& data : to_slave) data &= master.mask();
        for (uint32_t& data : to_master) data &= master.mask();
        CHECK(turns(0, "0x20000000", dma ? 4 - kTurns * size : 0) == to_master);
        CHECK(turns(1, dma ? "0x20000300" : "0x20000000", 0) == to_slave);
      }
    }
  }
}
