#include <doctest/doctest.h>

#include <array>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "costar/target/bus.hpp"

using namespace costar::target;

namespace {

struct Latch : Peripheral {
  using Peripheral::Peripheral;
  uint32_t value = 0;
  unsigned reads = 0;

  uint32_t read(uint32_t offset, unsigned) override { return ++reads, value + offset; }
  void write(uint32_t, uint32_t v, unsigned) override { value = v; }
  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override { return value + offset; }
  void reset() override { value = 0; }
  void state(StateIo& io) override { io(value); }
};

// A bus alone never calls its peripherals' chip.
Chip& no_chip() {
  static std::byte nothing;
  return reinterpret_cast<Chip&>(nothing);
}

}  // namespace

TEST_CASE("the bus reads and writes memory, across pages and unaligned") {
  Bus bus;
  bus.add_memory("ram", 0x2000'0000, 0x1000, true);
  REQUIRE(bus.write(0x2000'0000, 4, 0x1122'3344));
  uint32_t value = 0;
  REQUIRE(bus.read(0x2000'0001, 2, value));
  CHECK(value == 0x2233);
  REQUIRE(bus.write(0x2000'0000 + Bus::kPageSize - 1, 4, 0xaabb'ccdd));
  REQUIRE(bus.read(0x2000'0000 + Bus::kPageSize - 1, 4, value));
  CHECK(value == 0xaabb'ccdd);
  CHECK_FALSE(bus.read(0x2000'1000, 1, value));
  CHECK_FALSE(bus.read(0x2000'0ffe, 4, value));
}

TEST_CASE("only load() changes read-only memory, and it shows through an alias") {
  Bus bus;
  bus.add_memory("flash", 0x0800'0000, 0x800, false, 0xFF);
  bus.map_alias(0, 0x0800'0000, 0x800);
  uint32_t value = 0;
  CHECK_FALSE(bus.write(0x0800'0000, 4, 1));
  REQUIRE(bus.load(0x0800'0004, std::array<uint8_t, 4>{1, 2, 3, 4}));
  REQUIRE(bus.read(4, 4, value));
  CHECK(value == 0x0403'0201);
  REQUIRE(bus.read(0, 4, value));
  CHECK(value == 0xFFFF'FFFF);
}

TEST_CASE("the bus finds peripherals and peeks without side effects") {
  Bus bus;
  Latch a(no_chip(), "a"), b(no_chip(), "b");
  bus.add_peripheral(0x4000'0400, 0x400, b);
  bus.add_peripheral(0x4000'0000, 0x400, a);
  REQUIRE(bus.write(0x4000'0400, 4, 7));
  uint32_t value = 0;
  REQUIRE(bus.read(0x4000'0404, 4, value));
  CHECK(value == 11);
  CHECK(bus.peek(0x4000'0404, 4) == 11u);
  CHECK(b.reads == 1);
  CHECK(a.value == 0);
  CHECK_FALSE(bus.read(0x4000'0402, 4, value));  // unaligned
  CHECK_FALSE(bus.read(0x4000'0800, 4, value));
}

TEST_CASE("what no model has is where neither memory nor peripherals are") {
  struct Everywhere final : Bus::Elsewhere {
    bool read(uint32_t address, unsigned, uint32_t& value) override { return asked.push_back(address), value = 5, true; }
    bool write(uint32_t address, unsigned, uint32_t) override { return asked.push_back(address), true; }
    std::optional<uint32_t> peek(uint32_t, unsigned) const override { return 5; }
    std::vector<uint32_t> asked;
  };
  constexpr uint32_t kFlashAt = 0x2000'0000, kFlashSize = 0x800;
  Bus bus;
  bus.add_memory("flash", kFlashAt, kFlashSize, false, 0xFF);
  Everywhere everywhere;
  bus.set_elsewhere(&everywhere);
  uint32_t value = 0;
  REQUIRE(bus.read(kFlashAt, 4, value));
  const uint32_t before = value;
  for (const unsigned width : {1u, 2u, 4u}) CHECK_FALSE(bus.write(kFlashAt, width, ~before));
  CHECK_FALSE(bus.write(kFlashAt + 2, 4, ~before));  // not aligned
  REQUIRE(bus.read(kFlashAt, 4, value));
  CHECK(value == before);
  // Half in memory, and half nowhere.
  const uint32_t end = kFlashAt + kFlashSize;
  CHECK_FALSE(bus.read(end - 2, 4, value));
  CHECK_FALSE(bus.write(end - 2, 4, 1));
  CHECK_FALSE(bus.peek(end - 2, 4).has_value());
  CHECK_FALSE(bus.read(kFlashAt - 2, 4, value));
  CHECK(everywhere.asked.empty());
  CHECK(bus.read(end, 4, value));
  CHECK(bus.write(end, 4, 1));
  CHECK(everywhere.asked == std::vector<uint32_t>{end, end});
}

TEST_CASE("the bus rejects overlapping ranges") {
  Bus bus;
  Latch a(no_chip(), "a"), b(no_chip(), "b");
  bus.add_memory("one", 0x2000'0000, 0x1000, true);
  CHECK_THROWS_AS(bus.add_memory("two", 0x2000'0c00, 0x1000, true), std::invalid_argument);
  bus.add_peripheral(0x4000'0000, 0x400, a);
  CHECK_THROWS_AS(bus.add_peripheral(0x4000'0200, 0x400, b), std::invalid_argument);
}

TEST_CASE("the bus reports changes the core did not make itself") {
  Bus bus;
  std::vector<uint32_t> changes;
  bus.add_memory("ram", 0x2000'0000, 0x1000, true);
  bus.on_change([&](uint32_t address, uint32_t) { changes.push_back(address); });
  bus.write_block(0x2000'0010, std::array<uint8_t, 2>{1, 2});
  *bus.direct_write(0x2000'0020, 1) = 1;
  CHECK(changes == std::vector<uint32_t>{0x2000'0010});
  // One that runs past the end changes what comes before it.
  CHECK_FALSE(bus.write_block(0x2000'0ffe, std::array<uint8_t, 4>{1, 2, 3, 4}));
  CHECK(changes == std::vector<uint32_t>{0x2000'0010, 0x2000'0ffe});
}

TEST_CASE("a bus snapshot restores memory and aliases") {
  Bus bus;
  bus.add_memory("flash", 0x0800'0000, 0x400, false, 0xFF);
  bus.add_memory("ram", 0x2000'0000, 0x400, true);
  bus.map_alias(0, 0x0800'0000, 0x400);
  bus.write(0x2000'0000, 4, 42);
  StateIo saved;
  bus.state(saved);
  const std::vector<uint8_t> snapshot = saved.take();
  bus.map_alias(0, 0x2000'0000, 0x400);
  bus.write(0x2000'0000, 4, 43);
  StateIo restored(snapshot);
  bus.state(restored);
  CHECK(bus.peek(0x2000'0000, 4) == 42u);
  CHECK(bus.peek(0, 4) == 0xFFFF'FFFFu);
}

TEST_CASE("a snapshot refuses a flag that is neither set nor clear") {
  bool flag = true;
  std::array<bool, 2> flags{false, true};
  std::optional<bool> maybe = true;
  StateIo saving;
  saving(flag, flags, maybe);
  const std::vector<uint8_t> saved = saving.take();
  CHECK(saved == std::vector<uint8_t>{1, 0, 1, 1, 1});
  flag = false, flags = {}, maybe.reset();
  StateIo restoring(saved);
  restoring(flag, flags, maybe);
  CHECK((flag && !flags[0] && flags[1] && maybe == true));
  for (size_t i = 0; i < saved.size(); ++i) {
    std::vector<uint8_t> damaged = saved;
    damaged[i] = 255;
    StateIo io(damaged);
    CHECK_THROWS_WITH(io(flag, flags, maybe), "snapshot: damaged");
  }
}
