#pragma once

#include <algorithm>
#include <format>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "costar/target/system.hpp"

namespace costar::target {

// A file of tests/target/arm/data.
inline std::string arm_data(const std::string& name) { return ARM_DATA_DIR "/" + name; }

inline std::vector<uint8_t> read_bytes(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("can't read " + path);
  return {std::istreambuf_iterator<char>(file), {}};
}

// The memory of the machines QEMU ran the test images on, and no more.
// `core` is "m0", "m4", ... .
inline BoardSpec plain_board(const std::string& core) {
  const bool v8 = core == "m33";
  const bool small = core == "m0" || core == "m0plus" || core == "m23";
  const uint32_t code = v8 ? 0x1000'0000 : 0, ram = v8 ? 0x3800'0000 : 0x2000'0000;
  BoardSpec board;
  board.name = "plain-" + core;
  board.core = {.type = "cortex-" + core, .hz = 100'000'000};
  board.memories = {{"code", code, small ? 256u << 10 : 4u << 20, true}, {"ram", ram, small ? 16u << 10 : 4u << 20, true}};
  Params& params = board.core.params;
  if (core == "m4") params["fpu"] = std::string("sp");
  if (core == "m7") params["fpu"] = std::string("dp");
  if (!small) params["priority_bits"] = int64_t{8};
  if (core == "m3" || core == "m4") params["bitband"] = true;
  if (!v8) return board;

  // As the AN505: bit 28 of an address says that it is Secure, gateways may
  // be at 0x1xxxxxxx and 0x3xxxxxxx, and both halves show the same memory.
  // The registers of its memory gates do nothing here.
  params["fpu"] = std::string("sp");
  params["vtor"] = int64_t{code};
  std::string attribution;
  for (unsigned n = 0; n < 16; ++n) {
    const char* kind = n == 1 || n == 3 ? "nsc" : n % 2 == 1 ? "s" : "ns";
    attribution += std::format("{}0x{:x}0000000-0x{:x}fffffff:{}", n == 0 ? "" : ", ", n, n, kind);
  }
  params["idau"] = attribution;
  board.aliases = {{0, code, 4u << 20}, {0x2800'0000, ram, 4u << 20}};
  board.memories.push_back({"gates", 0x5800'0000, 0x10000, true});
  board.memories.push_back({"security", 0x5008'0000, 0x1000, true});
  return board;
}

// Collects console text, the faults that firmware met (and may recover from),
// and what stopped the machine if that wasn't firmware.
struct Console : Outside {
  std::string text;
  std::string problem;
  std::vector<std::string> faults;

  void send(Time, std::string_view, Frame frame) override {
    for (const uint8_t byte : frame) text += static_cast<char>(byte);
  }
  void set_output(Time, std::string_view, uint32_t, uint32_t) override {}
  void trace(Time, std::string_view label, uint32_t value, std::string what) override {
    if (label == "fault") return faults.push_back(std::move(what));
    problem += std::format("{}={:x} {}\n", label, value, what);
  }
  void log(Time, std::string_view more) override { text += more; }
};

// Run to the end in slices of `slice` instructions (0: as long as it likes).
inline void run_to_end(System& system, uint64_t slice, uint64_t hz, Time limit = 10'000'000'000) {
  const Time step = slice == 0 ? limit : static_cast<Time>(slice * 1'000'000'000 / hz);
  while (!system.stopped() && system.now() < limit) system.run(std::min(limit, system.now() + step));
}

// Where two snapshots first differ, for a message ("" if they don't).
inline std::string difference(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
  if (a.size() != b.size()) return std::format("{} and {} bytes", a.size(), b.size());
  const auto [first, other] = std::mismatch(a.begin(), a.end(), b.begin());
  if (first == a.end()) return "";
  return std::format("byte {} of {}: {:#x} and {:#x}", first - a.begin(), a.size(), *first, *other);
}

}  // namespace costar::target
