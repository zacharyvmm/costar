#include <doctest/doctest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "costar/scenario.hpp"
#include "costar/world.hpp"
#include "costar_gpio.h"

using namespace costar;

namespace {

const std::string kMachines = R"(
[[machine]]
name = "a"
devices = [{ name = "gpio", kind = "registers" }]
[[machine]]
name = "b"
devices = [{ name = "gpio", kind = "registers" }, { name = "lamp", kind = "registers" }]
)";

struct Bench {
  Scenario scenario;
  World world;
  explicit Bench(const std::string& wires) : scenario(parse_scenario(kMachines + wires, "gpio.toml")) {
    build_world(scenario, world);
  }
  Bench& set(Time at, uint32_t machine, uint32_t reg, uint32_t value, const std::string& device = "gpio") {
    world.at(at, machine, [this, machine, reg, value, device] { world.machine(machine).set_register(device, reg, value); });
    return *this;
  }
  uint32_t inputs(uint32_t machine) { return world.machine(machine).reg_read(0, COSTAR_GPIO_INPUTS); }
  // The records with this label, one a line.
  std::string records(const std::string& label, uint32_t machine = ~0u) const {
    std::string all;
    for (const TraceRecord& r : world.trace().records()) {
      if (r.label == label && (machine == ~0u || r.machine == machine)) all += format(r) + "\n";
    }
    return all;
  }
};

std::string error_of(const std::string& wires) {
  try {
    parse_scenario(kMachines + wires, "gpio.toml");
  } catch (const std::exception& error) {
    return error.what();
  }
  return "";
}

}  // namespace

TEST_CASE("gpio: an output drives an input on another machine, after its delay") {
  Bench bench(R"(
[[gpio]]
from = "a.gpio.3"
to = ["b.gpio.5", "b.lamp[7]"]
delay_us = 2
)");
  bench.set(1000, 0, COSTAR_GPIO_OUTPUTS, 1u << 3).set(1500, 0, COSTAR_GPIO_OUTPUTS, 0);
  bench.world.run_until(milliseconds(1));
  CHECK(bench.records("set", 1) ==
        "3000 m1 set gpio[0]=32\n3000 m1 set lamp[7]=1\n3500 m1 set gpio[0]=0\n3500 m1 set lamp[7]=0\n");
}

TEST_CASE("gpio: without a delay, machines that don't run ahead see an edge at once, and inverted if asked to") {
  Bench bench("[[gpio]]\nfrom = \"a.gpio.0\"\nto = \"b.gpio.0\"\ninvert = true\npull = \"down\"\nname = \"cs\"\n");
  bench.world.run_until(10);
  CHECK(bench.inputs(1) == 1);  // from the start
  bench.set(1000, 0, COSTAR_GPIO_OUTPUTS, 1);
  bench.world.run_until(1000);
  CHECK(bench.inputs(1) == 0);
  CHECK(bench.records("pin") == "1000 m0 pin cs=1\n");
}

TEST_CASE("gpio: open-drain pins and a pull-up make a wired AND") {
  Bench bench(R"(
[[gpio]]
name = "irq"
pins = [{ pin = "a.gpio.1", open_drain = true }, { pin = "b.gpio.2", open_drain = true }]
pull = "up"
)");
  const auto run = [&](Time until, uint32_t a, uint32_t b) {
    bench.world.run_until(until);
    CHECK(bench.inputs(0) == a << 1);
    CHECK(bench.inputs(1) == b << 2);
  };
  bench.set(0, 0, COSTAR_GPIO_DRIVEN, 2).set(0, 1, COSTAR_GPIO_DRIVEN, 4);
  bench.set(0, 0, COSTAR_GPIO_OUTPUTS, 2).set(0, 1, COSTAR_GPIO_OUTPUTS, 4);
  run(5, 1, 1);
  bench.set(10, 0, COSTAR_GPIO_OUTPUTS, 0);
  run(10, 0, 0);
  bench.set(20, 1, COSTAR_GPIO_OUTPUTS, 0).set(30, 0, COSTAR_GPIO_OUTPUTS, 2);
  run(30, 0, 0);
  bench.set(40, 1, COSTAR_GPIO_OUTPUTS, 4);
  run(40, 1, 1);
  CHECK(bench.records("pin").ends_with("10 m0 pin irq=0\n40 m1 pin irq=1\n"));
  CHECK(bench.records("contention").empty());
}

TEST_CASE("gpio: every port on a wire reads the level that all the pulls make, its own and a listener's included") {
  const auto level = [](uint32_t a, uint32_t b) {  // 0: no pull, 1: up, 2: down
    return a != 2 && b != 2 && (a == 1 || b == 1) ? 1u : 0u;
  };
  for (const std::string wire : {"pins = [\"a.gpio.0\", \"b.gpio.0\"]\n", "from = \"a.gpio.0\"\nto = [\"b.gpio.0\", \"b.lamp[0]\"]\n"}) {
    CAPTURE(wire);
    for (uint32_t a = 0; a < 3; ++a) {
      for (uint32_t b = 0; b < 3; ++b) {
        CAPTURE(a);
        CAPTURE(b);
        Bench bench("[[gpio]]\n" + wire);
        for (const uint32_t machine : {0u, 1u}) {
          const uint32_t pull = machine == 0 ? a : b;
          bench.set(10, machine, COSTAR_GPIO_DRIVEN, 0);
          bench.set(10, machine, COSTAR_GPIO_PULL_UP, pull == 1).set(10, machine, COSTAR_GPIO_PULL_DOWN, pull == 2);
        }
        bench.world.run_until(15);
        CHECK(bench.inputs(1) == level(a, b));
        if (wire.starts_with("pins")) {
          CHECK(bench.inputs(0) == level(a, b));
        } else {
          CHECK(bench.world.machine(1).reg_read(1, 0) == level(a, b));
        }
      }
    }
  }
}

TEST_CASE("gpio: what inverts stands between a listener's pull and the wire") {
  Bench bench("[[gpio]]\nname = \"n\"\nfrom = { pin = \"a.gpio.0\", open_drain = true }\nto = [\"b.gpio.0\", \"b.lamp[0]\"]\ninvert = true\n");
  bench.set(10, 1, COSTAR_GPIO_DRIVEN, 0).set(10, 1, COSTAR_GPIO_PULL_UP, 1);
  bench.world.run_until(15);
  CHECK(bench.inputs(1) == 1);  // nothing else is on its side
  CHECK(bench.world.machine(1).reg_read(1, 0) == 0);
  CHECK(bench.records("pin").empty());
  bench.set(20, 0, COSTAR_GPIO_OUTPUTS, 1).set(20, 0, COSTAR_GPIO_DRIVEN, 1).set(30, 0, COSTAR_GPIO_OUTPUTS, 0);
  bench.world.run_until(35);
  CHECK(bench.inputs(1) == 1);
  CHECK(bench.world.machine(1).reg_read(1, 0) == 1);
}

TEST_CASE("gpio: two outputs that disagree are reported, and low wins; a handover at one instant isn't") {
  Bench bench("[[gpio]]\nname = \"bus\"\npins = [\"a.gpio.0\", \"b.gpio.0\"]\n");
  bench.set(10, 0, COSTAR_GPIO_OUTPUTS, 1).set(10, 0, COSTAR_GPIO_DRIVEN, 1);
  bench.world.run_until(15);
  CHECK(bench.inputs(1) == 1);
  bench.set(20, 1, COSTAR_GPIO_DRIVEN, 1).set(20, 0, COSTAR_GPIO_DRIVEN, 0);
  bench.world.run_until(25);
  CHECK(bench.records("contention").empty());
  CHECK(bench.inputs(0) == 0);
  bench.set(30, 0, COSTAR_GPIO_DRIVEN, 1);
  bench.world.run_until(35);
  CHECK(bench.records("contention") == "30 m0 contention bus: a.gpio.0=1 b.gpio.0=0\n");
  CHECK(bench.inputs(0) == 0);
}

TEST_CASE("gpio: a machine without power lets go of its pins, and drives them again afterwards") {
  Bench bench("[[gpio]]\nfrom = \"a.gpio.0\"\nto = \"b.gpio.0\"\npull = \"up\"\n");
  bench.set(10, 0, COSTAR_GPIO_OUTPUTS, 0).set(10, 0, COSTAR_GPIO_DRIVEN, 1);
  bench.world.run_until(15);
  CHECK(bench.inputs(1) == 0);
  bench.world.at(20, 0, [&] { bench.world.machine(0).power_off(); });
  bench.world.run_until(25);
  CHECK(bench.inputs(1) == 1);
  bench.world.at(30, 0, [&] { bench.world.machine(0).power_on(); });
  bench.world.run_until(35);
  CHECK(bench.inputs(1) == 0);
}

TEST_CASE("gpio: contacts bounce before they settle, the same way in every run with one seed") {
  const auto edges = [](const std::string& seed) {
    Bench bench("[[gpio]]\nfrom = \"a.gpio.0\"\nto = \"b.gpio.0\"\nbounce = { time_us = 100, edges = 4, seed = " + seed + " }\n");
    bench.set(microseconds(10), 0, COSTAR_GPIO_OUTPUTS, 1).set(microseconds(500), 0, COSTAR_GPIO_OUTPUTS, 0);
    // Released again while the contacts still bounce: they settle on that.
    bench.set(microseconds(900), 0, COSTAR_GPIO_OUTPUTS, 1).set(microseconds(910), 0, COSTAR_GPIO_OUTPUTS, 0);
    bench.world.run_until(microseconds(400));
    CHECK(bench.inputs(1) == 1);
    bench.world.run_until(milliseconds(2));
    CHECK(bench.inputs(1) == 0);
    std::vector<Time> times;
    for (const TraceRecord& r : bench.world.trace().records()) {
      if (r.label == "set" && r.machine == 1) times.push_back(r.at);
    }
    return times;
  };
  const std::vector<Time> once = edges("1");
  CHECK(std::ranges::count_if(once, [](Time at) { return at <= microseconds(110); }) == 9);
  CHECK(std::ranges::none_of(once, [](Time at) { return at > microseconds(110) && at < microseconds(500); }));
  CHECK(once.back() <= microseconds(1010));
  CHECK(edges("1") == once);
  CHECK(edges("2") != once);
}

TEST_CASE("gpio: contacts of different machines bounce differently") {
  Bench bench("[[gpio]]\nfrom = \"a.gpio.0\"\nto = \"b.lamp[0]\"\nbounce = { time_us = 100 }\n"
              "[[gpio]]\nfrom = \"b.gpio.0\"\nto = \"a.gpio.1\"\nbounce = { time_us = 100 }\n");
  bench.set(0, 0, COSTAR_GPIO_OUTPUTS, 1).set(0, 1, COSTAR_GPIO_OUTPUTS, 1);
  bench.world.run_until(milliseconds(1));
  std::vector<Time> times[2];
  for (const TraceRecord& r : bench.world.trace().records()) {
    if (r.label == "set" && r.at != 0) times[r.machine].push_back(r.at);
  }
  CHECK(times[0].size() > 5);
  CHECK(times[1].size() > 5);
  CHECK(times[0] != times[1]);
}

TEST_CASE("gpio: a first level of 0 drives the wire, whoever writes it") {
  const std::string to = "pull = \"up\"\nname = \"n\"\nto = \"b.gpio.3\"\nresets = [\"b\"]\n";
  for (const std::string from : {"a.gpio.0", "a.gpio[9]"}) {
    for (const bool by_model : {false, true}) {
      CAPTURE(from);
      CAPTURE(by_model);
      Bench bench("[[gpio]]\nfrom = \"" + from + "\"\n" + to);
      const uint32_t reg = from.ends_with(']') ? 9 : uint32_t{COSTAR_GPIO_OUTPUTS};
      bench.world.run_until(10);
      CHECK(bench.inputs(1) == 1u << 3);
      bench.world.at(1000, 0, [&] {
        by_model ? bench.world.change_register({0, "gpio"}, reg, 1, 0) : bench.world.machine(0).set_register("gpio", reg, 0);
      });
      bench.world.run_until(1000);
      CHECK(bench.records("pin") == "1000 m0 pin n=0\n");
      CHECK(bench.inputs(1) == 0);
      CHECK_FALSE(bench.world.machine(1).powered());
      bench.set(2000, 0, reg, 1);
      bench.world.run_until(2000);
      CHECK(bench.world.machine(1).powered());
      // Said again, it is no news.
      bench.set(3000, 0, reg, 1);
      bench.world.run_until(3000);
      CHECK(bench.records("set", 0).find("3000") == std::string::npos);
    }
  }
  // Which pins are driven can be told by a first 0 too, and it's the outputs' that counts.
  Bench bench("[[gpio]]\nfrom = \"a.gpio.0\"\nto = \"b.gpio.3\"\npull = \"up\"\n");
  bench.set(10, 0, COSTAR_GPIO_DRIVEN, 0).set(20, 0, COSTAR_GPIO_OUTPUTS, 0);
  bench.world.run_until(30);
  CHECK(bench.inputs(1) == 1u << 3);
  bench.set(40, 0, COSTAR_GPIO_DRIVEN, 1);
  bench.world.run_until(50);
  CHECK(bench.inputs(1) == 0);
}

TEST_CASE("gpio: firmware's registers let go of a wire until they are written again, a part's keep their level") {
  for (const bool firmware : {true, false}) {
    CAPTURE(firmware);
    const std::string image = firmware ? "image = \"" LINK_NODE "\"\n" : "";
    Bench bench("[[machine]]\nname = \"node\"\n" + image +
                "devices = [{ name = \"link\", kind = \"channel\", irq = 1 }, { name = \"node\", kind = \"registers\" }]\n"
                "[[gpio]]\nname = \"n\"\nfrom = \"node.node[5]\"\nto = \"b.gpio.3\"\npull = \"down\"\n");
    bench.set(1000, 2, 5, 1, "node");
    bench.world.at(2000, 2, [&] { bench.world.machine(2).power_off(); });
    bench.world.at(3000, 2, [&] { bench.world.machine(2).power_on(); });
    bench.world.run_until(4000);
    const std::string until_off = "1000 m2 pin n=1\n2000 m2 pin n=0\n";
    CHECK(bench.records("pin") == until_off + (firmware ? "" : "3000 m2 pin n=1\n"));
    bench.set(5000, 2, 5, 1, "node");
    bench.world.run_until(6000);
    CHECK(bench.inputs(1) == 1u << 3);
  }
}

TEST_CASE("gpio: a pin holds another machine in reset") {
  Bench bench("[[gpio]]\nfrom = \"a.gpio.0\"\nresets = [\"b\"]\n");
  bench.set(10, 0, COSTAR_GPIO_OUTPUTS, 1).set(20, 0, COSTAR_GPIO_OUTPUTS, 0);
  bench.world.run_until(25);
  CHECK_FALSE(bench.world.machine(1).powered());
  // Power that comes back doesn't start a machine that is held in reset.
  bench.world.at(30, 1, [&] { bench.world.machine(1).power_off(); });
  bench.world.at(40, 1, [&] { bench.world.machine(1).power_on(); });
  bench.world.run_until(45);
  CHECK_FALSE(bench.world.machine(1).powered());
  bench.set(50, 0, COSTAR_GPIO_OUTPUTS, 1);
  bench.world.run_until(55);
  CHECK(bench.world.machine(1).powered());
  CHECK(bench.records("reset") == "20 m1 reset 0\n50 m1 reset 1\n");
}

TEST_CASE("gpio: what a wire can't be is said") {
  CHECK(error_of("[[gpio]]\nfrom = \"a.gpio.0\"\n").find("gpio 1 has nothing at its other end") != std::string::npos);
  CHECK(error_of("[[gpio]]\npins = [\"a.gpio.0\", \"a.gpio.0\"]\n").find("a pin is on it twice") != std::string::npos);
  CHECK(error_of("[[gpio]]\npins = [\"a.gpio.32\", \"b.gpio.0\"]\n").find("gpio has pins 0 to 31") != std::string::npos);
  CHECK(error_of("[[gpio]]\npins = [\"a.gpio.1\", \"b.gpio.0\"]\ninvert = true\n").find("only a wire with from and to") != std::string::npos);
  CHECK(error_of("[[gpio]]\nfrom = \"a.gpio.1\"\nto = { pin = \"b.gpio.0\", open_drain = true }\n").find("open_drain is for pins that drive") != std::string::npos);
  CHECK(error_of("[[gpio]]\npins = [\"a.gpio.1\", \"b.gpio.0\"]\nbounce = { edges = 3 }\n").find("bounce needs a time") != std::string::npos);
}
