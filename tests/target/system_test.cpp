// The clock and event loop of a target system, with a core that only counts.
#include <doctest/doctest.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "costar/target/system.hpp"
#include "fakes.hpp"

using namespace costar;
using namespace costar::target;

namespace {

// Every instruction loads from address `cycles * 4`, if a peripheral or
// memory is there.  Sleeps after `sleep_after` instructions until an IRQ.
struct CountingCore : Core {
  CountingCore(Bus& bus, uint64_t sleep_after) : bus(bus), sleep_after(sleep_after) {}
  Bus& bus;
  uint64_t sleep_after, count = 0;
  bool asleep = false, stopping = false;

  void reset(uint32_t) override { count = 0, asleep = false; }
  void run(uint64_t budget) override {
    stopping = false;
    while (budget-- > 0 && !stopping && !asleep) {
      uint32_t value;
      bus.read(static_cast<uint32_t>(count * 4), 4, value);
      asleep = ++count == sleep_after;
    }
  }
  void request_stop() override { stopping = true; }
  uint64_t cycles() const override { return count; }
  uint64_t idle_cycles() const override { return asleep ? UINT64_MAX : 0; }
  void skip(uint64_t n) override { count += n; }
  void set_irq(unsigned, bool level) override { asleep = asleep && !level; }
  const std::vector<Register>& registers() const override {
    static const std::vector<Register> none;
    return none;
  }
  uint64_t read_register(size_t) const override { return 0; }
  void write_register(size_t, uint64_t) override {}
  uint32_t pc() const override { return static_cast<uint32_t>(count * 4); }
  void set_breakpoint(uint32_t, bool) override {}
  bool at_breakpoint() const override { return false; }
  void state(StateIo& io) override { io(count, asleep); }
};

// Reading its register schedules a deadline 100 ns later, which sends a frame
// and wakes the core.
struct Alarm : Peripheral {
  using Peripheral::Peripheral;
  uint32_t fired = 0;

  uint32_t read(uint32_t, unsigned) override {
    chip_.trace("read", 0);
    chip_.schedule(*this, chip_.now() + 100);
    return 0;
  }
  void write(uint32_t, uint32_t, unsigned) override {}
  void reset() override { fired = 0; }
  void on_time() override {
    chip_.send(name(), {static_cast<uint8_t>(++fired)});
    chip_.set_irq(0, true);
    chip_.set_irq(0, false);
  }
  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }
  void state(StateIo& io) override { io(fired); }
};

// Reading its register has it reset the chip 100 ns later.
struct Watchdog : Peripheral {
  using Peripheral::Peripheral;

  uint32_t read(uint32_t, unsigned) override {
    chip_.trace("read", 0);
    chip_.schedule(*this, chip_.now() + 100);
    return 0;
  }
  void write(uint32_t, uint32_t, unsigned) override {}
  void reset() override {}
  void on_time() override { chip_.request_reset(); }
  void state(StateIo&) override {}
};

Catalog fakes() {
  Catalog types;
  types.cores["counting"] = [](Chip&, Bus& bus, const CoreSpec& spec) {
    return std::make_unique<CountingCore>(bus, static_cast<uint64_t>(std::get<int64_t>(spec.params.at("sleep_after"))));
  };
  types.peripherals["alarm"] = [](Chip& chip, const PeripheralSpec& spec) {
    return std::make_unique<Alarm>(chip, spec.name);
  };
  types.peripherals["watchdog"] = [](Chip& chip, const PeripheralSpec& spec) {
    return std::make_unique<Watchdog>(chip, spec.name);
  };
  return types;
}

BoardSpec board(uint64_t hz, int64_t sleep_after) {
  return {.name = "test",
          .core = {.type = "counting", .hz = hz, .params = {{"sleep_after", sleep_after}}},
          .memories = {{.name = "ram", .base = 0x2000'0000, .size = 0x400}},
          .peripherals = {{.type = "alarm", .name = "alarm", .base = 0x10, .size = 4}}};
}

}  // namespace

TEST_CASE("a deadline falls at its time, and the slices a run is cut into don't show") {
  // At 3 cycles per 10 ns, instruction 4 starts at 13 ns (13.33), so the
  // deadline is 113 ns: cycle 34 (113.33).
  std::vector<std::string> whole;
  for (const Time slice : {Time{1000}, Time{7}, Time{1}}) {
    Recorder out;
    const Catalog types = fakes();
    System system(board(300'000'000, 1'000'000), {}, out, 0, types);
    for (Time horizon = slice; horizon <= 1000; horizon += slice) {
      while (system.run(horizon) == System::Stop::Sent) {
      }
      CHECK(system.now() >= horizon);
      CHECK(system.now() < horizon + 4);
    }
    CHECK(out.events == std::vector<std::string>{"13 read=0 ", "113 alarm tx 01"});
  }
}

TEST_CASE("a sleeping system skips to its deadline and then waits for the outside") {
  Recorder out;
  const Catalog types = fakes();
  System system(board(1'000'000'000, 5), {}, out, 0, types);
  CHECK(system.next_event() == 0);
  CHECK(system.run(50) == System::Stop::Horizon);
  CHECK(system.now() == 50);
  CHECK(system.next_event() == 104);
  CHECK(system.run(kNever) == System::Stop::Sent);
  CHECK(system.now() == 104);
  CHECK(system.next_event() == 104);  // woken
}

TEST_CASE("a peripheral that resets the chip does so at once, though the core sleeps") {
  BoardSpec spec = board(1'000'000'000, 5);
  spec.peripherals = {{.type = "watchdog", .name = "watchdog", .base = 0x10, .size = 4}};
  const Catalog types = fakes();
  for (const Time slice : {Time{300}, Time{7}, Time{1}}) {
    Recorder out;
    System system(spec, {}, out, 0, types);
    for (Time horizon = slice; horizon <= 300; horizon += slice) system.run(horizon);
    // It reads at its fifth instruction, 4 ns after each reset.
    CHECK(out.events == std::vector<std::string>{"4 read=0 ", "108 read=0 ", "212 read=0 "});
  }
}

TEST_CASE("time does not drift over many seconds") {
  Recorder out;
  const Catalog types = fakes();
  System system(board(168'000'000, 1), {}, out, 0, types);  // asleep at once
  const Time hour = 3'600'000'000'000;
  system.run(hour);
  CHECK(system.now() == hour);
}

TEST_CASE("a snapshot continues exactly as the original") {
  const Catalog types = fakes();
  Recorder first, second;
  System system(board(300'000'000, 20), {}, first, 0, types);
  system.run(60);
  const std::vector<uint8_t> snapshot = system.save();
  first.events.clear();
  while (system.run(500) == System::Stop::Sent) {
  }
  System other(board(300'000'000, 20), {}, second, 0, types);
  other.restore(snapshot);
  second.events.clear();
  while (other.run(500) == System::Stop::Sent) {
  }
  CHECK(first.events == second.events);
  CHECK(first.events.size() == 1);
  CHECK(system.now() == other.now());
}

TEST_CASE("firmware outside the board's memory is an error") {
  Recorder out;
  const Catalog types = fakes();
  ElfImage image;
  image.segments.push_back({.address = 0x2000'03ff, .bytes = {1, 2}, .executable = false});
  CHECK_THROWS_WITH(System(board(1'000'000, 1), image, out, 0, types),
                    "firmware: 2 bytes at 0x200003ff are outside test's memory");
}
