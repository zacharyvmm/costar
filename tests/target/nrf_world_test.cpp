// nRF52840 boards that share the air of a world: loss, collisions, and that a
// run is the same every time and from any snapshot.
#include <doctest/doctest.h>

#include <string>
#include <vector>

#include "costar/scenario.hpp"
#include "costar/world.hpp"
#include "register_script.hpp"

using namespace costar;

namespace {

constexpr uint32_t kFlash = 0;
constexpr uint32_t kClock = 0x4000'0000, kRadio = 0x4000'1000, kPpi = 0x4001'F000;
constexpr uint32_t kTimer0 = 0x4000'8000, kTimer1 = 0x4000'9000, kTimer2 = 0x4000'A000;
constexpr uint32_t kEventsDisabled = kRadio + 0x110, kEventsCrcOk = kRadio + 0x130, kEventsCrcError = kRadio + 0x134;
constexpr uint32_t kCount = 0x008, kCapture0 = 0x040, kCompare0 = 0x140, kCc0 = 0x540;
constexpr uint32_t kPacket = kRam + 0x100;
constexpr uint32_t kPackets = 40, kPeriodUs = 500;

// Advertising channel 37 of Bluetooth LE at 1 Mbit/s, and timer0 at 1 MHz.
void set_up(RegisterScript& firmware) {
  firmware.write(kClock, 1).wait(kClock + 0x100, 1, 1);  // the crystal
  firmware.write(kRadio + 0x510, 3).write(kRadio + 0x514, 8 | 1u << 8).write(kRadio + 0x518, 255 | 3u << 16 | 1u << 25);
  firmware.write(kRadio + 0x51C, 0x89BED600).write(kRadio + 0x524, 0x8E).write(kRadio + 0x530, 1);
  firmware.write(kRadio + 0x534, 3 | 1u << 8).write(kRadio + 0x538, 0x65B).write(kRadio + 0x53C, 0x555555);
  firmware.write(kRadio + 0x508, 2).write(kRadio + 0x554, 37).write(kRadio + 0x650, 1);
  firmware.write(kRadio + 0x504, kPacket);
  firmware.write(kTimer0 + 0x504, 0).write(kTimer0 + 0x508, 3).write(kTimer0 + 0x510, 4);
  firmware.write(kTimer0, 1);
}

void wait_until_us(RegisterScript& firmware, uint32_t time) {
  firmware.write(kTimer0 + kCc0, time).wait(kTimer0 + kCompare0, 1, 1).write(kTimer0 + kCompare0, 0);
}

// Sends kPackets packets, `offset` microseconds into each period.
void set_up_sender(RegisterScript& firmware, uint32_t offset) {
  set_up(firmware);
  firmware.write(kRadio + 0x200, 1u << 0 | 1u << 1);  // READY starts, END disables
  for (uint32_t n = 0; n < kPackets; ++n) {
    wait_until_us(firmware, (n + 1) * kPeriodUs + offset);
    firmware.write(kPacket, n << 24 | 0x06'0942).write(kPacket + 4, 0x02C1'0203).write(kPacket + 8, offset);
    firmware.write(kEventsDisabled, 0).write(kRadio, 1).wait(kEventsDisabled, 1, 1);
  }
}

// Counts packets with a good CRC (RAM word 0) and a bad one (1).
void set_up_receiver(RegisterScript& firmware) {
  set_up(firmware);
  const uint32_t counted[][2] = {{kEventsCrcOk, kTimer1}, {kEventsCrcError, kTimer2}};
  for (uint32_t n = 0; n < 2; ++n) {
    const auto [event, counter] = counted[n];
    firmware.write(kPpi + 0x510 + 8 * n, event).write(kPpi + 0x514 + 8 * n, counter + kCount);
    firmware.write(counter + 0x504, 1).write(counter + 0x508, 3).write(counter, 1);
  }
  firmware.write(kPpi + 0x504, 3);
  firmware.write(kRadio + 0x200, 1u << 0 | 1u << 5).write(kRadio + 0x004, 1);  // READY and END start
  wait_until_us(firmware, (kPackets + 2) * kPeriodUs);
  for (uint32_t n = 0; n < 2; ++n) {
    const uint32_t counter = counted[n][1];
    firmware.write(counter + kCapture0, 1).read(counter + kCc0, n);
  }
}

constexpr Time kEnd = microseconds((kPackets + 4) * kPeriodUs);

struct Heard {
  uint32_t good, bad;
  TraceRecords trace;
};

// Two senders and a receiver, and what the scenario says about their air.
class Boards {
 public:
  explicit Boards(uint32_t second_offset) {
    set_up_sender(first_, 0), set_up_sender(second_, second_offset);
    set_up_receiver(receiver_);
  }

  Scenario scenario(const std::string& air) {
    return parse_scenario(machine("first", first_.file(), "nrf52840dk") + machine("second", second_.file(), "nrf52840dk") +
                              machine("receiver", receiver_.file(), "nrf52840dk") +
                              "[[radio]]\nendpoints = [\"first.radio\", \"second.radio\", \"receiver.radio\"]\n" + air,
                          "test.toml");
  }

  Heard run(const std::string& air) {
    World world;
    build_world(scenario(air), world);
    world.run_until(kEnd);
    CHECK(warnings(world) == "");
    return {ram_word(world, 2, 0), ram_word(world, 2, 1), world.trace().records()};
  }

 private:
  RegisterScript first_{kFlash}, second_{kFlash}, receiver_{kFlash};
};

// Far enough to hear nothing of.
const std::string kSecondIsAway = "links = [{ from = \"second.radio\", to = \"receiver.radio\", path_loss_db = 150 }]\n";

}  // namespace

TEST_CASE("nrf in a world: packets that don't overlap all arrive") {
  const Heard heard = Boards(200).run("");
  CHECK(heard.good == 2 * kPackets);
  CHECK(heard.bad == 0);
}

TEST_CASE("nrf in a world: packets that overlap spoil each other, unless one is much stronger") {
  Boards boards(40);
  const Heard equal = boards.run("");
  CHECK(equal.good == 0);
  CHECK(equal.bad == kPackets);  // the first of each two is received, broken

  const Heard uneven = boards.run("links = [{ from = \"second.radio\", to = \"receiver.radio\", path_loss_db = 80 }]\n");
  CHECK(uneven.good == kPackets);
  CHECK(uneven.bad == 0);
}

TEST_CASE("nrf in a world: loss is the seed's, and the same in every run") {
  Boards boards(200);
  const std::string lossy = kSecondIsAway + "loss = 0.3\ncorrupt = 0.2\n";
  const Heard once = boards.run(lossy + "seed = 1\n");
  CHECK(once.good + once.bad < kPackets);
  CHECK(once.good > kPackets / 3);
  CHECK(once.bad > 0);
  const Heard again = boards.run(lossy + "seed = 1\n");
  CHECK(again.trace == once.trace);
  CHECK(again.good == once.good);
  CHECK(boards.run(lossy + "seed = 2\n").trace != once.trace);
}

TEST_CASE("nrf in a world: a fault takes the packets it matches") {
  // The packets with number 3 in them.
  const Heard heard = Boards(200).run(kSecondIsAway + "faults = [{ kind = \"drop\", match_hex = \"42 09 06 03\" }]\n");
  CHECK(heard.good == kPackets - 1);
  CHECK(heard.bad == 0);
}

TEST_CASE("nrf in a world: a snapshot in the middle of a packet goes on with it") {
  Boards boards(40);
  const Scenario scenario = boards.scenario("loss = 0.2\nseed = 5\n");
  World straight;
  build_world(scenario, straight);
  straight.run_until(kEnd);
  World saved;
  build_world(scenario, saved);
  // Through two periods, finer than a packet's parts are long.
  for (Time at = microseconds(1'350); at < microseconds(2'350); at += 37'500) {
    CAPTURE(at);
    saved.run_until(at);
    World restored;
    build_world(scenario, restored);
    restored.restore(saved.save(), saved.trace().records());
    restored.run_until(kEnd);
    CHECK(restored.trace().records() == straight.trace().records());
    CHECK(ram_word(restored, 2, 0) == ram_word(straight, 2, 0));
    CHECK(ram_word(restored, 2, 1) == ram_word(straight, 2, 1));
  }
}
