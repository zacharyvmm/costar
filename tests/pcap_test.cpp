#include <doctest/doctest.h>

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "costar/pcap.hpp"
#include "costar/scenario.hpp"
#include "costar/world.hpp"

using namespace costar;

namespace {

struct Block {
  uint32_t type;
  std::string body;
};

uint32_t number(std::string_view bytes, size_t at, size_t size = 4) {
  uint32_t value = 0;
  for (size_t i = 0; i < size; ++i) value |= uint32_t{static_cast<uint8_t>(bytes[at + i])} << 8 * i;
  return value;
}

std::vector<Block> blocks_of(std::string_view capture) {
  std::vector<Block> blocks;
  while (!capture.empty()) {
    const uint32_t length = number(capture, 4);
    REQUIRE(length % 4 == 0);
    REQUIRE(length <= capture.size());
    REQUIRE(number(capture, length - 4) == length);
    blocks.push_back({number(capture, 0), std::string(capture.substr(8, length - 12))});
    capture.remove_prefix(length);
  }
  return blocks;
}

struct Packet {
  uint32_t interface;
  Time at;
  std::string bytes;
  bool operator==(const Packet&) const = default;
};

Packet packet_of(const Block& block) {
  REQUIRE(block.type == 6);
  const std::string& body = block.body;
  return {number(body, 0), Time{number(body, 4)} << 32 | number(body, 8), body.substr(20, number(body, 12))};
}

}  // namespace

TEST_CASE("wires are captured as interfaces of their protocols") {
  const Scenario scenario = parse_scenario(R"(
name = "wires"
[[machine]]
name = "a"
devices = [{ name = "eth0", kind = "channel" }, { name = "bus", kind = "channel" }, { name = "uart", kind = "channel" }]
[[machine]]
name = "b"
devices = [{ name = "port", kind = "channel" }, { name = "can1", kind = "channel" }, { name = "uart", kind = "channel" }]
[[wire]]
endpoints = ["a.eth0", "b.port"]
[[wire]]
endpoints = ["a.bus", "b.can1"]
[[wire]]
endpoints = ["a.uart", "b.uart"]
[[input]]
at_ms = 5000
target = "b.port"
send_hex = "0102030405"
[[input]]
at_ns = 6000000001
target = "a.bus"
send_hex = "00000123 03 aabbcc"
[[input]]
at_ns = 6000000002
target = "a.bus"
send_hex = "a0000123 89 000102030405060708090a0b"
[[input]]
at_ns = 6000000003
target = "a.bus"
send_hex = "40000123 04"
[[input]]
at_ns = 7000000000
target = "a.uart"
send = "hi"
)",
                                           "test.toml");
  World world;
  build_world(scenario, world);
  world.run();
  const std::vector<Block> blocks = blocks_of(packet_capture(scenario, world.trace().records()));
  REQUIRE(blocks.size() == 4 + 5);
  CHECK(blocks[0].type == 0x0A0D0D0A);
  for (const auto& [index, link] : {std::pair{1, 1}, {2, 227}, {3, 147}}) {
    CHECK(blocks[index].type == 1);
    CHECK(number(blocks[index].body, 0, 2) == link);
  }
  CHECK(blocks[1].body.find("a.eth0 b.port") != std::string::npos);
  using namespace std::string_literals;
  CHECK(packet_of(blocks[4]) == Packet{0, 5'000'000'000, "\1\2\3\4\5"s});
  CHECK(packet_of(blocks[5]) == Packet{1, 6'000'000'001, "\0\0\1\x23\3\0\0\0\xaa\xbb\xcc"s});
  // CAN FD: a length for its DLC, and the flags (bit rate switch, FD format).
  CHECK(packet_of(blocks[6]) == Packet{1, 6'000'000'002, "\x80\0\1\x23\x0c\5\0\0\0\1\2\3\4\5\6\7\x8\x9\xa\xb"s});
  CHECK(packet_of(blocks[7]) == Packet{1, 6'000'000'003, "\x40\0\1\x23\4\0\0\0"s});  // a remote frame
  CHECK(packet_of(blocks[8]) == Packet{2, 7'000'000'000, "hi"});
}

TEST_CASE("a wire's protocol outweighs its devices' names") {
  const std::string text = R"(
name = "named"
[[machine]]
name = "a"
devices = [{ name = "can0", kind = "channel" }, { name = "x", kind = "channel" }]
[[wire]]
endpoints = ["a.can0", "a.x"]
protocol = ")";
  const auto link = [&](const std::string& protocol) {
    const Scenario scenario = parse_scenario(text + protocol + "\"\n", "test.toml");
    return number(blocks_of(PacketCapture(scenario).begin())[1].body, 0, 2);
  };
  CHECK(link("ethernet") == 1);
  CHECK(link("can") == 227);
  CHECK(link("other") == 147);
  CHECK_THROWS(link("morse"));
}
