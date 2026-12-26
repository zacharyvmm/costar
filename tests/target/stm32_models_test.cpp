// The STM32 I2C and SPI controllers with costar's own device models: a world
// with only the parts, and the controller's frames carried there and back.
#include <doctest/doctest.h>

#include <string>
#include <vector>

#include "costar/scenario.hpp"
#include "costar/world.hpp"
#include "stm32_board.hpp"

using namespace costar;
using costar::target::TestBoard;

namespace {

// Machine 0 stands in for the chip: its channel `bus` is wired to the parts'.
struct Parts {
  explicit Parts(const std::string& models) {
    build_world(parse_scenario(R"(
[[machine]]
name = "chip"
devices = [{ name = "bus", kind = "channel" }]
[[machine]]
name = "board"
devices = [{ name = "bus", kind = "channel" }, { name = "registers", kind = "registers" },
           { name = "memory", kind = "memory", size = 256 }, { name = "flash", kind = "memory", size = 65536 }]
[[wire]]
endpoints = ["chip.bus", "board.bus"]
)" + models, "test.toml"), world);
  }

  void attach(TestBoard& board, const std::string& device) {
    board.answer(device, [this, &board](const Frame& frame) {
      world.run_until(board.now());
      world.machine(0).send("bus", frame);
      world.run_until(world.now() + 1);
      std::vector<Frame> replies;
      while (std::optional<Frame> reply = world.machine(0).receive("bus")) replies.push_back(std::move(*reply));
      return replies;
    });
  }

  World world;
};

constexpr uint32_t kOn = 1, kStart = 1u << 8, kStop = 1u << 9, kAck = 1u << 10;

void begin_i2c(TestBoard& board) {
  board.clock({"i2c1"});
  board.write("i2c1.CR2", 16);
  board.write("i2c1.CCR", 80);  // 100 kHz
  board.write("i2c1.TRISE", 17);
  board.write("i2c1.CR1", kOn);
}

// A (repeated) start and the address; false if no part answers.
bool address(TestBoard& board, uint32_t address) {
  board.set("i2c1.CR1", kStart);
  board.wait("i2c1.SR1", 1, 1);
  board.write("i2c1.DR", address);
  while ((board.read("i2c1.SR1") & 0x402) == 0) board.run_us(1);
  const bool answered = (board.read("i2c1.SR1") & 2) != 0;
  if (!answered) {
    board.clear("i2c1.SR1", 0x400);
    board.set("i2c1.CR1", kStop);
  }
  return answered;
}

void write_bytes(TestBoard& board, const std::vector<uint8_t>& bytes) {
  board.read("i2c1.SR2");
  for (const uint8_t byte : bytes) {
    board.write("i2c1.DR", byte);
    board.wait("i2c1.SR1", 4, 4);  // BTF
  }
}

uint32_t read_last_byte(TestBoard& board) {
  board.clear("i2c1.CR1", kAck);
  board.read("i2c1.SR2");
  board.set("i2c1.CR1", kStop);
  board.wait("i2c1.SR1", 0x40, 0x40);
  return board.read("i2c1.DR");
}

}  // namespace

TEST_CASE("stm32 i2c: costar's EEPROM is written, is busy, and is read back") {
  Parts parts(R"(
[[model]]
type = "i2c-eeprom"
bus = "board.bus"
address = 0x50
memory = "board.memory"
page_size = 8
write_time_us = 20
)");
  TestBoard board;
  parts.attach(board, "i2c1");
  begin_i2c(board);
  REQUIRE(address(board, 0xA0));
  write_bytes(board, {0x21, 0xC0, 0x57});
  board.set("i2c1.CR1", kStop);
  board.wait("i2c1.SR2", 2, 0);
  const auto& memory = parts.world.machine(1).devices().get<Memory>("memory").bytes;
  CHECK(memory[0x21] == 0xC0);
  CHECK(memory[0x22] == 0x57);

  int refused = 0;
  while (!address(board, 0xA0)) ++refused;  // as drivers poll for the end of a write
  CHECK(refused > 0);
  write_bytes(board, {0x22});
  REQUIRE(address(board, 0xA1));
  CHECK(read_last_byte(board) == 0x57);
  CHECK(!address(board, 0xA2));  // nobody there
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 i2c: costar's register part, a sensor, is read after a repeated start") {
  Parts parts(R"(
[[model]]
type = "i2c-registers"
bus = "board.bus"
address = 0x48
registers = "board.registers"
register_bytes = 2
)");
  parts.world.machine(1).set_register("registers", 5, 0x1234);
  TestBoard board;
  parts.attach(board, "i2c1");
  begin_i2c(board);
  REQUIRE(address(board, 0x90));
  write_bytes(board, {5});
  board.set("i2c1.CR1", kAck);
  REQUIRE(address(board, 0x91));
  board.read("i2c1.SR2");
  board.wait("i2c1.SR1", 0x40, 0x40);
  CHECK(board.read("i2c1.DR") == 0x12);
  CHECK(read_last_byte(board) == 0x34);
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 spi: costar's NOR flash gives its ID, and is programmed") {
  Parts parts(R"(
[[model]]
type = "spi-nor"
bus = "board.bus"
memory = "board.flash"
chip_select = 0
jedec_id = 0xef4010
)");
  TestBoard board("nucleo_f411re");  // its chip select 0 is PB6
  parts.attach(board, "spi1");
  board.clock({"spi1", "gpiob"});
  board.write("gpiob.BSRR", 1u << 6);
  board.write("gpiob.MODER", 0x280 | 1u << 12);
  board.write("spi1.CR1", 1u << 2 | 1u << 8 | 1u << 9 | 1u << 6 | 3u << 3);  // master, NSS by software, /16
  const auto command = [&](std::vector<uint8_t> bytes) {
    board.write("gpiob.BSRR", 1u << 22);
    for (uint8_t& byte : bytes) {
      board.write("spi1.DR", byte);
      board.wait("spi1.SR", 1, 1);
      byte = static_cast<uint8_t>(board.read("spi1.DR"));
    }
    board.write("gpiob.BSRR", 1u << 6);
    return bytes;
  };
  CHECK(command({0x9f, 0, 0, 0}) == std::vector<uint8_t>{0xff, 0xef, 0x40, 0x10});
  command({0x06});
  command({0x02, 0, 0x10, 0, 0xCA, 0xFE});
  CHECK(command({0x03, 0, 0x10, 0, 0, 0}) == std::vector<uint8_t>{0xff, 0xff, 0xff, 0xff, 0xCA, 0xFE});
  CHECK(board.warnings() == 0);
}
