#include <doctest/doctest.h>

#include <algorithm>
#include <bit>
#include <optional>
#include <vector>

#include "costar/wires.hpp"
#include "costar_uart.h"

using costar::Delivery;
using costar::Endpoint;
using costar::Frame;
using costar::milliseconds;
using costar::Time;
using costar::Wire;
using costar::WireFault;

namespace {

constexpr Time kMicrosecond = 1'000;

const Endpoint a{0, "can"};
const Endpoint b{1, "can"};
const Endpoint c{2, "can"};

std::vector<Time> arrival_times(const std::vector<Delivery>& deliveries) {
  std::vector<Time> out;
  for (const Delivery& d : deliveries) out.push_back(d.at);
  return out;
}

}  // namespace

TEST_CASE("a link delivers to the other end after its latency") {
  Wire wire{.endpoints = {a, b}, .latency = milliseconds(5)};
  const auto deliveries = wire.transmit(a, Frame{1, 2}, milliseconds(10));
  REQUIRE(deliveries.has_value());
  REQUIRE(deliveries->size() == 1);
  CHECK(deliveries->front().to == b);
  CHECK(deliveries->front().at == milliseconds(15));
  CHECK(deliveries->front().frame == Frame{1, 2});
}

TEST_CASE("frames take time to transmit, one after another per sender") {
  Wire wire{.endpoints = {a, b}, .bits_per_second = 1'000'000};  // 2 bytes = 16 µs
  CHECK(arrival_times(*wire.transmit(a, Frame{1, 2}, 0)) == std::vector<Time>{16 * kMicrosecond});
  CHECK(arrival_times(*wire.transmit(a, Frame{3, 4}, 0)) == std::vector<Time>{32 * kMicrosecond});
  // A different sender on a full-duplex link is not held up.
  CHECK(arrival_times(*wire.transmit(b, Frame{5, 6}, 0)) == std::vector<Time>{16 * kMicrosecond});
}

TEST_CASE("a bus reaches every other node and carries one frame at a time") {
  Wire bus{.endpoints = {a, b, c}, .bits_per_second = 1'000'000, .shared_medium = true};
  const auto first = bus.transmit(a, Frame{1, 2}, 0);
  REQUIRE(first->size() == 2);
  CHECK(first->at(0).to == b);
  CHECK(first->at(1).to == c);
  CHECK(arrival_times(*first) == std::vector<Time>{16 * kMicrosecond, 16 * kMicrosecond});
  // b sends at the same instant but must wait for the medium.
  CHECK(arrival_times(*bus.transmit(b, Frame{3, 4}, 0)) == std::vector<Time>{32 * kMicrosecond, 32 * kMicrosecond});
}

TEST_CASE("faults apply to frames sent inside their window") {
  Wire wire{.endpoints = {a, b},
            .faults = {{WireFault::Kind::Drop, milliseconds(5), milliseconds(10)},
                       {WireFault::Kind::Corrupt, milliseconds(20), milliseconds(30)}}};
  CHECK(wire.transmit(a, Frame{0x0f}, milliseconds(4))->front().frame == Frame{0x0f});
  CHECK_FALSE(wire.transmit(a, Frame{0x0f}, milliseconds(5)).has_value());
  CHECK(wire.transmit(a, Frame{0x0f}, milliseconds(10))->front().frame == Frame{0x0f});
  CHECK(wire.transmit(a, Frame{0x0f, 0x01}, milliseconds(25))->front().frame == Frame{0xf0, 0x01});
}

TEST_CASE("wire timing saturates instead of wrapping") {
  Wire fast{.endpoints = {a, b}, .bits_per_second = UINT64_MAX};
  CHECK(fast.transmit(a, Frame{1}, 0)->front().at == 1);  // 8 bits at ~1.8e19 bit/s rounds up to 1 ns
  // 4e10 bits is 4e19 bit·ns, more than 64 bits hold: 4e19 / 3e9 = 13333333333.3 ns.
  Wire wide{.endpoints = {a, b}, .bits_per_second = 3'000'000'000, .bits_per_byte = 4'000'000'000};
  CHECK(wide.transmit(a, Frame(10), 0)->front().at == 13'333'333'334);
  Wire glacial{.endpoints = {a, b}, .bits_per_second = 1, .bits_per_byte = UINT32_MAX};
  CHECK(glacial.transmit(a, Frame(5), 0)->front().at == costar::kNever);
  Wire slow{.endpoints = {a, b}, .latency = 20};
  CHECK(slow.transmit(a, Frame{1}, costar::kNever - 10)->front().at == costar::kNever);
}

TEST_CASE("wire timing is exact when bits * 10^9 needs more than 64 bits") {
  constexpr uint64_t kMax = UINT64_MAX;
  // 2^33 bytes of 2^31 bits is 2^64 bits, more than 64 bits hold, yet at
  // 2^64 - 1 bit/s they take just over a second: 10^9 + 10^9 / (2^64 - 1) ns.
  Wire fastest{.bits_per_second = kMax, .bits_per_byte = 1u << 31};
  CHECK(fastest.transmission_time(uint64_t{1} << 33) == 1'000'000'001);
  CHECK(fastest.transmission_time(uint64_t{1} << 34) == 2'000'000'001);
  // The most bits there can be, (2^64 - 1)(2^32 - 1), at 2^64 - 1 bit/s.
  Wire widest{.bits_per_second = kMax, .bits_per_byte = UINT32_MAX};
  CHECK(widest.transmission_time(kMax) == 4'294'967'295'000'000'000);
  // At 1 bit/ns: kNever - 1 ns, the longest representable time, then kNever.
  Wire gigabit{.bits_per_second = 1'000'000'000, .bits_per_byte = 1};
  CHECK(gigabit.transmission_time(kMax - 1) == costar::kNever - 1);
  CHECK(gigabit.transmission_time(kMax) == costar::kNever);
  // 2^64 bits at 10^9 bit/s: 2^64 ns.
  Wire wide{.bits_per_second = 1'000'000'000, .bits_per_byte = 1u << 31};
  CHECK(wide.transmission_time(uint64_t{1} << 33) == costar::kNever);
  // 2^64 seconds and more.
  Wire slowest{.bits_per_second = 1, .bits_per_byte = UINT32_MAX};
  CHECK(slowest.transmission_time(kMax) == costar::kNever);
  CHECK(Wire{}.transmission_time(kMax) == 0);  // no speed: no time
}

TEST_CASE("a delay fault holds back matching frames, which later ones overtake") {
  Wire wire{.endpoints = {a, b},
            .latency = milliseconds(1),
            .faults = {{.kind = WireFault::Kind::Delay, .from = milliseconds(5), .delay = milliseconds(10),
                        .match = {0x01, 0x23}}}};
  CHECK(wire.transmit(a, Frame{0x01, 0x23, 0xff}, milliseconds(4))->front().at == milliseconds(5));  // before the window
  CHECK(wire.transmit(a, Frame{0x01, 0x23, 0xff}, milliseconds(5))->front().at == milliseconds(16));
  CHECK(wire.transmit(a, Frame{0x01, 0x24, 0xff}, milliseconds(6))->front().at == milliseconds(7));  // no match
  CHECK(wire.transmit(a, Frame{0x01}, milliseconds(6))->front().at == milliseconds(7));  // too short to match
}

TEST_CASE("faults match the frame as sent, before another fault corrupts it") {
  Wire wire{.endpoints = {a, b},
            .faults = {{.kind = WireFault::Kind::Corrupt}, {.kind = WireFault::Kind::Drop, .match = {0x10}}}};
  CHECK_FALSE(wire.transmit(a, Frame{0x10, 0x00}, 0).has_value());
  CHECK(wire.transmit(a, Frame{0xef, 0x00}, 0)->front().frame == Frame{0x10, 0x00});
}

TEST_CASE("random faults are the seed's: the same again, near their rate, whatever other senders do") {
  constexpr int kFrames = 10'000;
  const auto lost = [](uint64_t seed, bool other_sends, Endpoint first = a) {
    Wire wire{.endpoints = {first, b, c}, .faults = {{.kind = WireFault::Kind::Drop, .probability = 0.1}}, .seed = seed};
    std::vector<int> numbers;
    for (int i = 0; i < kFrames; ++i) {
      if (other_sends) wire.transmit(b, Frame{0xff}, static_cast<Time>(i));
      if (!wire.transmit(first, Frame{1}, static_cast<Time>(i))) numbers.push_back(i);
    }
    return numbers;
  };
  const std::vector<int> once = lost(1, false);
  CHECK(once.size() > 900);
  CHECK(once.size() < 1100);
  CHECK(lost(1, true) == once);
  CHECK(lost(2, false) != once);
  CHECK(lost(1, false, Endpoint{7, "can"}) != once);  // another wire
}

TEST_CASE("random faults keep to their windows, and extremes are certain") {
  Wire wire{.endpoints = {a, b},
            .faults = {{.kind = WireFault::Kind::Drop, .from = 100, .until = 200, .probability = 1.0},
                       {.kind = WireFault::Kind::Corrupt, .probability = 0.0}}};
  CHECK(wire.transmit(a, Frame{1}, 99)->front().frame == Frame{1});
  CHECK_FALSE(wire.transmit(a, Frame{1}, 100).has_value());
  CHECK(wire.transmit(a, Frame{1}, 200)->front().frame == Frame{1});
}

TEST_CASE("bit flips: so many of a frame, or each bit with a probability") {
  const auto flipped = [](const Frame& frame) {
    int bits = 0;
    for (const uint8_t byte : frame) bits += std::popcount(byte);
    return bits;
  };
  Wire three{.endpoints = {a, b}, .faults = {{.kind = WireFault::Kind::Flip, .bits = 3}}};
  Wire all{.endpoints = {a, b}, .faults = {{.kind = WireFault::Kind::Flip, .bits = 100}}};
  Wire rate{.endpoints = {a, b}, .faults = {{.kind = WireFault::Kind::Flip, .bit_rate = 0.01}}};
  int total = 0;
  for (Time i = 0; i < 1000; ++i) {
    CHECK(flipped(three.transmit(a, Frame(8), i)->front().frame) == 3);
    total += flipped(rate.transmit(a, Frame(100), i)->front().frame);
  }
  CHECK(all.transmit(a, Frame(2), 0)->front().frame == Frame{0xff, 0xff});
  CHECK(total > 7'600);  // of 800000 bits
  CHECK(total < 8'400);
}

TEST_CASE("faults with rates of 0 and 1 are never and always, of frames and of a stream's bytes") {
  using Kind = WireFault::Kind;
  for (const bool byte_stream : {false, true}) {
    for (const Kind kind : {Kind::Drop, Kind::Corrupt, Kind::Delay, Kind::Flip, Kind::Duplicate, Kind::Line}) {
      if (kind == Kind::Line && !byte_stream) continue;
      CAPTURE(static_cast<int>(kind));
      const auto changes = [&](std::optional<double> probability, uint32_t bits, double bit_rate) {
        Wire whole{.endpoints = {a, b}, .byte_stream = byte_stream}, faulty = whole;
        faulty.faults = {{.kind = kind, .delay = 5, .probability = probability, .bits = bits, .bit_rate = bit_rate, .line = COSTAR_UART_NOISE}};
        const auto same = [](const Delivery& x, const Delivery& y) { return x.at == y.at && x.frame == y.frame && x.flags == y.flags; };
        const std::vector<Delivery> sent = *whole.transmit(a, {1, 2, 3}, 10);
        const std::vector<Delivery> got = faulty.transmit(a, {1, 2, 3}, 10).value_or(std::vector<Delivery>{});
        return !std::ranges::equal(sent, got, same);
      };
      CHECK_FALSE(changes(0.0, 1, 0));
      CHECK(changes(1.0, 1, 0));
      CHECK(changes(std::nullopt, 1, 0));
      if (kind != Kind::Flip) continue;
      CHECK_FALSE(changes(std::nullopt, 0, 0));
      CHECK(changes(std::nullopt, 0, 1));
      CHECK_FALSE(changes(0.0, 0, 1));
      CHECK_FALSE(changes(1.0, 0, 0));
    }
  }
}

TEST_CASE("a duplicate takes the line for as long as the frame before it") {
  Wire wire{.endpoints = {a, b}, .bits_per_second = 1'000'000, .faults = {{.kind = WireFault::Kind::Duplicate, .until = 10}}};
  CHECK(arrival_times(*wire.transmit(a, Frame{1, 2}, 0)) == std::vector<Time>{16'000, 32'000});
  CHECK(arrival_times(*wire.transmit(a, Frame{1, 2}, 20)) == std::vector<Time>{48'000});
}

TEST_CASE("on a byte stream each byte takes its chance, and the line keeps its time") {
  Wire wire{.endpoints = {a, b},
            .bits_per_second = 10'000'000,
            .bits_per_byte = 10,
            .byte_stream = true,
            .faults = {{.kind = WireFault::Kind::Drop, .probability = 0.5}}};
  size_t lost = 0;
  const Frame sent(100, 0x55);
  const auto deliveries = wire.transmit(a, sent, 0, 0, &lost);
  REQUIRE(deliveries.has_value());
  CHECK(deliveries->size() + lost == 100);
  CHECK(lost > 30);
  CHECK(lost < 70);
  for (const Delivery& d : *deliveries) CHECK(d.at % 1000 == 0);
  CHECK(wire.transmit(a, Frame(100), 0, 0, &lost)->back().at > 190'000);
}

TEST_CASE("what a UART's line does to a byte travels beside it") {
  Wire wire{.endpoints = {a, b},
            .bits_per_second = 1'000'000,
            .bits_per_byte = 10,
            .byte_stream = true,
            .faults = {{.kind = WireFault::Kind::Line, .until = 10, .line = COSTAR_UART_NOISE},
                       {.kind = WireFault::Kind::Line, .from = 10, .until = 20, .line = COSTAR_UART_BREAK}}};
  auto noisy = wire.transmit(a, Frame{0x41}, 0);
  CHECK(noisy->front().frame == Frame{0x41});
  CHECK(noisy->front().flags == COSTAR_UART_NOISE);
  auto broken = wire.transmit(a, Frame{0x41}, 10);
  CHECK(broken->front().frame == Frame{0});
  CHECK(broken->front().flags == COSTAR_UART_BREAK);
  // A break that the sender makes lasts as long as it says, and a stop bit.
  const Time before = broken->front().at;
  auto sent = wire.transmit(a, Frame{0}, 20, COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(13));
  CHECK(sent->front().at == before + 14'000);
}
