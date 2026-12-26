#include <doctest/doctest.h>

#include <array>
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
