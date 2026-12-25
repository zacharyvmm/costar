// The shipped STM32 boards in worlds: their peripherals against costar's
// device models and against each other, over wires.

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "costar/scenario.hpp"
#include "costar/session.hpp"
#include "costar/target/board_file.hpp"
#include "costar/world.hpp"

using namespace costar;

namespace {

constexpr uint32_t kRam = 0x2000'0000;

// Firmware that goes through a list of register accesses, for tests that need
// no compiler.  In flash: a vector table, the program, and at 0x08000100 the
// list, four words an entry: what to do, address, mask, value.
class RegisterScript {
 public:
  RegisterScript& write(uint32_t address, uint32_t value) { return add(1, address, 0, value); }
  // Reads until the masked bits are `value`.
  RegisterScript& wait(uint32_t address, uint32_t mask, uint32_t value) { return add(2, address, mask, value); }
  // Reads a register into the n-th word of RAM.
  RegisterScript& read(uint32_t address, uint32_t n) { return add(3, address, 0, kRam + 4 * n); }

  // The firmware as an ELF file, in a directory that goes with this object.
  std::filesystem::path file() {
    constexpr uint32_t kFlash = 0x0800'0000, kProgram = 0x40, kList = 0x100, kFileOffset = 0x100;
    // loop: ldmia r0!, {r1-r4}; 1: str r4, [r2]; 2: ldr r5, [r2] until
    // (r5 & r3) == r4; 3: ldr r5, [r2], str r5, [r4]; else sleep for good
    const uint16_t program[] = {0x4809, 0xc81e, 0x2901, 0xd005, 0x2902, 0xd005, 0x2903, 0xd008, 0xbf30, 0xe7fd, 0x6014,
                                0xe7f4, 0x6815, 0x401d, 0x42a5, 0xd1fb, 0xe7ef, 0x6815, 0x6025, 0xe7ec, 0x0100, 0x0800};
    std::vector<uint8_t> flash(kList + 4 * list_.size() + 16, 0);
    const uint32_t vectors[] = {kRam + 0x1000, kFlash + kProgram + 1};
    std::memcpy(flash.data(), vectors, sizeof vectors);
    std::memcpy(&flash[kProgram], program, sizeof program);
    std::memcpy(&flash[kList], list_.data(), 4 * list_.size());

    std::vector<uint8_t> elf(kFileOffset, 0);
    const auto put = [&](size_t at, uint32_t value, unsigned width) { std::memcpy(&elf[at], &value, width); };
    std::memcpy(elf.data(), "\x7f" "ELF\1\1\1", 7);
    put(16, 2, 2), put(18, 40, 2), put(20, 1, 4), put(24, kFlash + kProgram + 1, 4), put(28, 0x40, 4);
    put(40, 52, 2), put(42, 32, 2), put(44, 1, 2);
    const auto size = static_cast<uint32_t>(flash.size());
    const uint32_t segment[] = {1, kFileOffset, kFlash, kFlash, size, size, 5, 4};
    std::memcpy(&elf[0x40], segment, sizeof segment);
    elf.insert(elf.end(), flash.begin(), flash.end());

    const std::filesystem::path path = directory_.path / "script.elf";
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(elf.data()), static_cast<std::streamsize>(elf.size()));
    return path;
  }

 private:
  struct Directory {
    std::filesystem::path path;
    Directory() {
      do {
        path = std::filesystem::temp_directory_path() / ("costar-stm32-" + std::to_string(std::random_device{}()));
      } while (!std::filesystem::create_directory(path));
    }
    Directory(const Directory&) = delete;
    ~Directory() {
      std::error_code ignored;
      std::filesystem::remove_all(path, ignored);
    }
  };

  RegisterScript& add(uint32_t what, uint32_t address, uint32_t mask, uint32_t value) {
    list_.insert(list_.end(), {what, address, mask, value});
    return *this;
  }

  Directory directory_;
  std::vector<uint32_t> list_;
};

std::string machine(const std::string& name, const std::filesystem::path& firmware, const std::string& board) {
  return "[[machine]]\nname = \"" + name + "\"\nimage = \"" + firmware.string() + "\"\nboard = \"" + board + "\"\n";
}

uint32_t ram_word(World& world, uint32_t machine, uint32_t n) {
  const Frame bytes = world.machine(machine).read_variable("0x20000000", 4 * n, 4);
  uint32_t word = 0;
  std::memcpy(&word, bytes.data(), 4);
  return word;
}

std::string warnings(const World& world) {
  std::string all;
  for (const TraceRecord& r : world.trace().records()) {
    if (r.label == "warning" || r.label == "unsupported") all += format(r) + "\n";
  }
  return all;
}

constexpr uint32_t kRccAhb1 = 0x4002'3830, kRccApb1 = 0x4002'3840, kRccApb2 = 0x4002'3844;

}  // namespace

TEST_CASE("stm32 in a world: SPI reads the ID of costar's NOR flash") {
  constexpr uint32_t kSpi = 0x4001'3000, kGpioB = 0x4002'0400;
  RegisterScript firmware;
  firmware.write(kRccAhb1, 1u << 1).write(kRccApb2, 1u << 12);
  firmware.write(kGpioB + 0x18, 1u << 6).write(kGpioB, 0x280 | 1u << 12);  // PB6, the chip select, high
  firmware.write(kSpi, 1u << 2 | 1u << 8 | 1u << 9 | 1u << 3 | 1u << 6);   // master, NSS by software, 4 MHz, on
  firmware.write(kGpioB + 0x18, 1u << 22);
  const uint8_t command[] = {0x9f, 0, 0, 0};
  for (uint32_t i = 0; i < 4; ++i) {
    firmware.write(kSpi + 0x0C, command[i]).wait(kSpi + 0x08, 1, 1).read(kSpi + 0x0C, i);
  }
  firmware.write(kGpioB + 0x18, 1u << 6);

  const Scenario scenario = parse_scenario(machine("mcu", firmware.file(), "nucleo_f411re") + R"(
[[machine]]
name = "board"
devices = [{ name = "spi", kind = "channel" }, { name = "flash", kind = "memory", size = 65536 }]
[[wire]]
endpoints = ["mcu.spi1", "board.spi"]
latency_ns = 10
[[model]]
type = "spi-nor"
bus = "board.spi"
memory = "board.flash"
chip_select = 0
jedec_id = 0xef4010
)", "test.toml");
  World world;
  build_world(scenario, world);
  world.run_until(milliseconds(1));
  CHECK(warnings(world) == "");
  CHECK(ram_word(world, 0, 1) == 0xef);
  CHECK(ram_word(world, 0, 2) == 0x40);
  CHECK(ram_word(world, 0, 3) == 0x10);
}

namespace {

// Writes two bytes to costar's EEPROM and reads the second one back.  The
// scenario's ELF file is `firmware`'s.
Scenario eeprom_scenario(RegisterScript& firmware) {
  constexpr uint32_t kI2c = 0x4000'5400, kGpioB = 0x4002'0400;
  constexpr uint32_t kCr1 = kI2c, kDr = kI2c + 0x10, kSr1 = kI2c + 0x14, kSr2 = kI2c + 0x18;
  constexpr uint32_t kOn = 1, kStart = 1u << 8, kStop = 1u << 9;
  firmware.write(kRccAhb1, 1u << 1).write(kRccApb1, 1u << 21);
  firmware.write(kGpioB + 0x04, 3u << 8).write(kGpioB + 0x24, 0x44).write(kGpioB, 0x280 | 2u << 16 | 2u << 18);
  firmware.write(kI2c + 0x04, 16).write(kI2c + 0x1C, 80).write(kI2c + 0x20, 17).write(kCr1, kOn);  // 100 kHz
  const auto start = [&](uint32_t address) {
    firmware.write(kCr1, kOn | kStart).wait(kSr1, 1, 1).write(kDr, address);
    firmware.wait(kSr1, 2, 2).read(kSr2, 9);  // ADDR, cleared
  };
  start(0xA0);
  for (const uint32_t byte : {0x21, 0xC0, 0x57}) firmware.write(kDr, byte).wait(kSr1, 4, 4);  // BTF
  firmware.write(kCr1, kOn | kStop).wait(kSr2, 2, 0);
  // Back to the first byte, a repeated start, and one byte with a NACK.
  start(0xA0);
  firmware.write(kDr, 0x22).wait(kSr1, 4, 4);
  start(0xA1);
  firmware.write(kCr1, kOn | kStop).wait(kSr1, 1u << 6, 1u << 6).read(kDr, 0);

  return parse_scenario(machine("mcu", firmware.file(), "nucleo_f411re") + R"(
[[machine]]
name = "board"
devices = [{ name = "i2c", kind = "channel" }, { name = "eeprom", kind = "memory", size = 256 }]
[[wire]]
endpoints = ["mcu.i2c1", "board.i2c"]
[[model]]
type = "i2c-eeprom"
bus = "board.i2c"
address = 0x50
memory = "board.eeprom"
page_size = 8
)", "test.toml");
}

SessionStatus run(Session& session, Time until) {
  session.run(until);
  return session.stopped().get();
}

std::vector<TraceRecord> whole_trace(Session& session) {
  Session::TraceCursor cursor;
  return *session.wait_trace(cursor, std::chrono::milliseconds(0));
}

}  // namespace

TEST_CASE("stm32 in a world: I2C writes and reads costar's EEPROM") {
  RegisterScript firmware;
  const Scenario scenario = eeprom_scenario(firmware);
  World world;
  build_world(scenario, world);
  world.run_until(milliseconds(10));
  CHECK(warnings(world) == "");
  const std::vector<uint8_t>& eeprom = world.machine(1).devices().get<Memory>("eeprom").bytes;
  CHECK(eeprom[0x21] == 0xC0);
  CHECK(eeprom[0x22] == 0x57);
  CHECK(ram_word(world, 0, 0) == 0x57);
}

TEST_CASE("stm32 in a world: a snapshot in the middle of an I2C transaction goes on with it") {
  RegisterScript firmware;
  const Scenario scenario = eeprom_scenario(firmware);
  World straight;
  build_world(scenario, straight);
  straight.run_until(milliseconds(2));
  World saved;
  build_world(scenario, saved);
  for (Time at = microseconds(35); at < milliseconds(1); at += microseconds(35)) {  // most: the bus is held
    CAPTURE(at);
    saved.run_until(at);
    World restored;
    build_world(scenario, restored);
    restored.restore(saved.save(), saved.trace().records());
    restored.run_until(milliseconds(2));
    CHECK(restored.trace().records() == straight.trace().records());
    CHECK(ram_word(restored, 0, 0) == 0x57);
  }
}

TEST_CASE("stm32 in a world: CAN frames between an F407 and an F446") {
  constexpr uint32_t kCan = 0x4000'6400;
  const auto begin = [&](RegisterScript& firmware) {
    firmware.write(kRccApb1, 1u << 25).write(kCan, 1).wait(kCan + 0x04, 3, 1);
    firmware.write(kCan + 0x1C, 1u << 20 | 11u << 16 | 1);                       // 16 MHz / 2 / 16: 500 kbit/s
    firmware.write(kCan + 0x20C, 1).write(kCan + 0x21C, 1);                      // filter 0: a 32-bit mask, all pass
    firmware.write(kCan + 0x200, 28u << 8);                                      // all 28 banks are CAN1's
    firmware.write(kCan, 0).wait(kCan + 0x04, 1, 0);
  };
  const auto send = [&](RegisterScript& firmware, uint32_t id, uint32_t data) {
    firmware.write(kCan + 0x184, 4).write(kCan + 0x188, data).write(kCan + 0x180, id << 21 | 1);
  };
  const auto receive = [&](RegisterScript& firmware) {
    firmware.wait(kCan + 0x0C, 3, 1).read(kCan + 0x1B0, 0).read(kCan + 0x1B8, 1).write(kCan + 0x0C, 1u << 5);
  };
  RegisterScript first, second;
  begin(first), begin(second);
  first.wait(kCan + 0x04, 1u << 11, 1u << 11);
  send(first, 0x123, 0x11223344);
  receive(first);
  receive(second);
  send(second, 0x321, 0x55667788);

  const Scenario scenario = parse_scenario(machine("a", first.file(), "stm32f4_disco") +
                                               machine("b", second.file(), "nucleo_f446re") + R"(
[[wire]]
endpoints = ["a.can1", "b.can1"]
bits_per_second = 500_000
shared_medium = true
)", "test.toml");
  World world;
  build_world(scenario, world);
  world.run_until(milliseconds(5));
  CHECK(warnings(world) == "");
  CHECK((ram_word(world, 1, 0) >> 21) == 0x123);
  CHECK(ram_word(world, 1, 1) == 0x11223344);
  CHECK((ram_word(world, 0, 0) >> 21) == 0x321);
  CHECK(ram_word(world, 0, 1) == 0x55667788);
}

TEST_CASE("stm32 in a world: beside FreeRTOS, flash keeps its contents, and a seek equals a replay") {
  // The scenario that `costar test` compares with a golden trace.
  const std::filesystem::path data = ARM_DATA_DIR;
  const Scenario scenario = load_scenario(std::filesystem::path(COSTAR_TARGET_TEST_DATA) / "scenarios/stm32_and_freertos.toml",
                                          {data, std::filesystem::path(ECHO_IMAGE).parent_path()});
  const auto boots = [](Session& session) { return session.read_variable(0, "0x08060000", 0, 16); };
  const auto log = [](uint8_t count) {
    Frame words(16, 0xFF);
    for (uint8_t i = 0; i < count; ++i) words[4 * i] = i + 1, words[4 * i + 1] = words[4 * i + 2] = words[4 * i + 3] = 0;
    return words;
  };
  Session session(scenario, {});
  run(session, milliseconds(2));
  CHECK(boots(session) == log(1));
  run(session, milliseconds(5));  // the button
  CHECK(boots(session) == log(2));
  run(session, milliseconds(12));  // the power
  CHECK(boots(session) == log(3));

  for (const Time to : {milliseconds(11), milliseconds(7) + 300'123, milliseconds(6) + 500'000, milliseconds(3) + 77, milliseconds(1)}) {
    CAPTURE(to);
    session.seek(to);
    Session replay(scenario, {});
    run(replay, to);
    CHECK(whole_trace(session) == whole_trace(replay));
    const bool has_power = to < milliseconds(6) || to >= milliseconds(7);
    if (has_power) {
      CHECK(boots(session) == boots(replay));
      CHECK(session.read_variable(0, "0x20000000", 0, 0x4000) == replay.read_variable(0, "0x20000000", 0, 0x4000));
    }
    CHECK(session.inspect().machines[0].cpu_state == replay.inspect().machines[0].cpu_state);
    run(session, milliseconds(12));
    run(replay, milliseconds(12));
    CHECK(whole_trace(session) == whole_trace(replay));
    CHECK(boots(session) == log(3));
  }
}

TEST_CASE("stm32 in a world: flash is in keyframes too") {
  // Without an image built for the host the world can be saved: the seek
  // starts from a keyframe, not from the beginning.
  const Scenario scenario = parse_scenario(machine("mcu", std::filesystem::path(ARM_DATA_DIR) / "stm32_boots.elf", "nucleo_f401re") + R"(
[[input]]
at_ms = 30
target = "mcu"
power = "reset"
[[input]]
at_ms = 60
target = "mcu"
power = "reset"
)", "test.toml");
  Session session(scenario, {});
  run(session, milliseconds(90));
  for (const Time to : {milliseconds(75), milliseconds(45), milliseconds(15)}) {
    CAPTURE(to);
    session.seek(to);
    Session replay(scenario, {});
    run(replay, to);
    CHECK(whole_trace(session) == whole_trace(replay));
    CHECK(session.read_variable(0, "0x08060000", 0, 0x20000) == replay.read_variable(0, "0x08060000", 0, 0x20000));
    CHECK(session.read_variable(0, "0x20000000", 0, 0x18000) == replay.read_variable(0, "0x20000000", 0, 0x18000));
  }
}

TEST_CASE("stm32 in a world: the first input to a pin that is pulled up can be low") {
  const Scenario scenario = parse_scenario(machine("mcu", std::filesystem::path(ARM_DATA_DIR) / "stm32_boots.elf", "nucleo_f401re") + R"(
[[input]]  # the button, PC13
at_ms = 2
target = "mcu.gpioc"
register = 29
value = 0
[[input]]
at_ms = 3
target = "mcu.gpioc"
register = 29
value = 0  # no change
)", "test.toml");
  World world;
  build_world(scenario, world);
  world.run_until(milliseconds(5));
  CHECK(world.machine(0).read_variable("0x08060000", 0, 12) == Frame{1, 0, 0, 0, 2, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF});
  CHECK(std::ranges::count(world.trace().records(), "set", &TraceRecord::label) == 1);
}
