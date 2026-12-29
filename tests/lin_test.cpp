#include <doctest/doctest.h>

#include <string>

#include "costar/lin.hpp"
#include "costar/scenario.hpp"
#include "costar/world.hpp"
#include "costar_uart.h"

using namespace costar;

namespace {

const std::string kEcu = "[[machine]]\nname = \"ecu\"\ndevices = [{ name = \"uart\", kind = \"channel\" }]\n";

struct Bench {
  World world;
  explicit Bench(const std::string& lin) { build_world(parse_scenario(kEcu + lin, "lin.toml"), world); }
  std::string frames() const {
    std::string all;
    for (const TraceRecord& r : world.trace().records()) {
      if (r.label == "lin") all += *r.text + "\n";
    }
    return all;
  }
  std::string heard() {
    std::string bytes;
    while (const std::optional<Arrived> arrived = world.machine(0).receive_flagged("uart")) {
      if (arrived->flags != 0) bytes += "break" + std::to_string(COSTAR_UART_BREAK_LENGTH(arrived->flags)) + " ";
      if (arrived->flags == 0) bytes += std::to_string(arrived->frame.at(0)) + " ";
    }
    return bytes;
  }
};

const std::string kBus = "[[lin]]\nname = \"lin1\"\nendpoints = [\"ecu.uart\"]\n";

}  // namespace

TEST_CASE("lin: identifier parity and checksums are the standard's") {
  CHECK(lin_protected_id(0x00) == 0x80);
  CHECK(lin_protected_id(0x01) == 0xC1);
  CHECK(lin_protected_id(0x3C) == 0x3C);
  CHECK(lin_protected_id(0x3D) == 0x7D);
  // LIN 2.1's example.
  CHECK(lin_checksum(0x0A, {0x4A, 0x55, 0x93, 0xE5}, true) == 0xE6);
  CHECK(lin_checksum(0x01, {0x01}, false) == 0x3D);
  CHECK(lin_checksum(0x3C, {0x01}, false) == 0xFE);  // diagnostics: classic
}

TEST_CASE("lin: costar's node commands on a schedule and answers headers") {
  Bench bench(kBus + "frames = [{ id = 1, response_hex = \"0a0b\", every_ms = 20 }, { id = 2, every_ms = 20, from_ms = 10, length = 1 }]\n");
  bench.world.run_until(milliseconds(39));
  CHECK(bench.frames() == "0x01 [2] 0a 0b\n0x02 no response\n0x01 [2] 0a 0b\n0x02 no response\n");
  const std::string first = "break13 85 193 10 11 41 ", second = "break13 85 66 ";
  CHECK(bench.heard() == first + second + first + second);
}

TEST_CASE("lin: a machine answers, and gets checked") {
  Bench bench(kBus + "frames = [{ id = 5, length = 2 }]\n");
  World& world = bench.world;
  const uint8_t id = lin_protected_id(5);
  const auto answer = [&](Time at, Frame bytes) {
    world.at(at - 1'000'000, 1, [&world] { world.machine(1).deliver("send", {5}); });
    world.at(at + 2'000'000, 0, [&world, bytes] { world.machine(0).send("uart", bytes); });
  };
  answer(milliseconds(10), {1, 2, lin_checksum(5, {1, 2}, false)});
  answer(milliseconds(30), {1, 2, 3});
  answer(milliseconds(50), {1});
  world.run_until(milliseconds(100));
  CHECK(bench.frames() == "0x05 [2] 01 02\n0x05 [2] 01 02 wrong checksum 03\n0x05 [0] too short, of 2\n");
  CHECK(bench.heard().starts_with("break13 85 " + std::to_string(id) + " 1 2 "));  // it hears itself
}

TEST_CASE("lin: a machine commands; identifiers with a wrong parity are not answered") {
  Bench bench(kBus + "checksum = \"classic\"\nframes = [{ id = 7, response_hex = \"01\" }]\n");
  World& world = bench.world;
  const auto header = [&](Time at, uint8_t id, uint32_t bits = 13) {
    world.at(at, 0, [&world, id, bits] {
      world.machine(0).send("uart", {0}, COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(bits));
      world.machine(0).send("uart", {0x55, id});
    });
  };
  header(milliseconds(1), lin_protected_id(7));
  header(milliseconds(11), 7);
  header(milliseconds(21), lin_protected_id(7), 10);  // too short a break
  world.at(milliseconds(30), 1, [&world] { world.machine(1).deliver("respond", {7, 4, 5}); });
  header(milliseconds(31), lin_protected_id(7));
  world.at(milliseconds(40), 1, [&world] { world.machine(1).deliver("send", {9, 0xFF}); });
  world.run_until(milliseconds(60));
  CHECK(bench.frames() == "0x07 [1] 01\n0x07 wrong parity 0x07\n0x07 [2] 04 05\n0x09 [1] ff\n");
}

TEST_CASE("lin: what the node's receiver finds wrong with a byte spoils the frame") {
  const std::string frames = "frames = [{ id = 1, response_hex = \"0a0b\", every_ms = 20 }]\n";
  const auto of = [&](const std::string& kind, const std::string& match) {
    Bench bench(kBus + frames + "faults = [{ kind = \"" + kind + "\", match_hex = \"" + match + "\" }]\n");
    bench.world.run_until(milliseconds(19));
    return bench.frames();
  };
  CHECK(of("framing", "55") == "framing error in the sync byte\n");
  CHECK(of("noise", "55") == "noise in the sync byte\n");
  CHECK(of("parity", "55") == "parity error in the sync byte\n");
  CHECK(of("overrun", "55") == "overrun in the sync byte\n");
  CHECK(of("framing", "0a") == "0x01 [2] 0a 0b framing error in byte 1\n");
  // Only the identifier, and a break that is too short to begin a frame.
  Bench bench(kBus + frames);
  const auto send = [&](Time at, Frame bytes, uint32_t flags) {
    bench.world.at(at, 0, [&bench, bytes, flags] { bench.world.machine(0).send("uart", bytes, flags); });
  };
  const uint8_t id = lin_protected_id(1);
  send(milliseconds(12), {0}, COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(13));
  send(milliseconds(12), {0x55}, 0);
  send(milliseconds(12), {id}, COSTAR_UART_FRAMING);
  bench.world.run_until(milliseconds(19));
  CHECK(bench.frames() == "0x01 [2] 0a 0b\nframing error in the identifier\n");
}

TEST_CASE("lin: data sent with a header goes with that header, also if it goes wrong") {
  // The sync byte, the identifier, or all of the header.
  const std::string all_of_it = "{ kind = \"drop\", until_ms = 5 }";
  for (const std::string fault : {"{ kind = \"framing\", match_hex = \"55\", until_ms = 5 }", "{ kind = \"flip\", match_hex = \"55\", until_ms = 5 }",
                                  all_of_it.c_str()}) {
    CAPTURE(fault);
    Bench bench(kBus + "frames = [{ id = 1, response_hex = \"0a0b\" }]\nfaults = [" + fault + "]\n");
    const auto send = [&](Time at, Frame what) {
      bench.world.at(at, 1, [&bench, what] { bench.world.machine(1).deliver("send", what); });
    };
    send(milliseconds(1), {1, 0xEE});
    send(milliseconds(20), {1});
    send(milliseconds(40), {1, 0xDD});
    send(milliseconds(60), {1});
    bench.world.run_until(milliseconds(80));
    const std::string frames = bench.frames(), after = "0x01 [2] 0a 0b\n0x01 [1] dd\n0x01 [2] 0a 0b\n";
    CHECK(frames.size() > after.size());
    CHECK(frames.ends_with(after));
    CHECK(frames.find("ee") == std::string::npos);
  }
}

TEST_CASE("lin: snapshots in the middle of frames change nothing") {
  const std::string lin = kBus + "frames = [{ id = 1, response_hex = \"0a0b\", every_us = 7777 }]\nfaults = [{ kind = \"flip\", probability = 0.1 }, { kind = \"framing\", probability = 0.1 }]\n";
  Bench whole(lin);
  whole.world.run_until(milliseconds(50));
  CHECK(whole.frames().find("wrong") != std::string::npos);
  CHECK(whole.frames().find("framing error in byte") != std::string::npos);
  for (Time at = 500'000; at < milliseconds(50); at += 3'333'333) {
    Bench first(lin), then(lin);
    first.world.run_until(at);
    then.world.restore(first.world.save(), first.world.trace().records());
    then.world.run_until(milliseconds(50));
    CHECK(then.world.trace().records() == whole.world.trace().records());
  }
}

TEST_CASE("lin: what a scenario can't say") {
  const auto rejected = [](const std::string& lin, const std::string& why) {
    std::string error;
    try {
      parse_scenario(kEcu + lin, "lin.toml");
    } catch (const std::exception& e) {
      error = e.what();
    }
    CHECK_MESSAGE(error.find(why) != std::string::npos, error);
  };
  rejected("[[lin]]\nendpoints = [\"ecu.uart\"]\n", "name");
  rejected("[[lin]]\nname = \"l\"\nendpoints = [\"ecu.uart\", \"ecu.uart\"]\n", "endpoints list ecu.uart twice");
  rejected("[[lin]]\nname = \"ecu\"\nendpoints = [\"ecu.uart\"]\n", "a machine has this name");
  rejected(kBus + "checksum = \"none\"\n", "checksum must be classic or enhanced");
  rejected(kBus + "frames = [{ id = 64 }]\n", "id");
  rejected(kBus + "frames = [{ id = 1, from_ms = 1 }]\n", "from goes with every");
}
