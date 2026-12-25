// Random programs whose results QEMU gave: see riscv_random.py, which made them
// and has the addresses below.
#include <doctest/doctest.h>

#include <algorithm>
#include <fstream>
#include <vector>

#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

const std::string kCorpus = COSTAR_TARGET_TEST_DATA "/riscv_random";

uint64_t fnv(std::span<const uint8_t> bytes) {
  uint64_t hash = 0xCBF2'9CE4'8422'2325;
  for (const uint8_t byte : bytes) hash = (hash ^ byte) * 0x100'0000'01B3;
  return hash;
}

std::vector<uint64_t> expected_hashes() {
  std::ifstream file(kCorpus + ".expected");
  std::vector<uint64_t> hashes;
  for (std::string line; std::getline(file, line);) hashes.push_back(std::stoull(line, nullptr, 16));
  return hashes;
}

}  // namespace

TEST_CASE("random programs leave the registers, memory and exceptions that QEMU's do") {
  constexpr Time kSecond = 1'000'000'000;
  constexpr uint32_t kWindow = 0x8000'1000, kWindowSize = 0x1000;
  constexpr uint32_t kLog = 0x8020'0000, kRecords = 0x8030'0000, kRecordSize = 0x184;
  const std::vector<uint64_t> expected = expected_hashes();
  REQUIRE(expected.size() > 2);
  const size_t streams = expected.size() - 2;
  const ElfImage image = load_elf(kCorpus + ".elf");
  const std::string isa = "rv32imafdc_zicsr_zifencei_zba_zbb_zbc_zbs_zbkb_zcb_zicond";

  for (const Time slice : {Time{8}, Time{56}, Time{800}, kSecond}) {  // a cycle is 8 ns
    CAPTURE(slice);
    Recorder out;
    System system(riscv::qemu_virt({.isa = isa}), image, out);
    while (!system.stopped() && system.now() < kSecond) system.run(system.now() + slice);
    REQUIRE(system.status() == 0);

    const auto hash = [&](uint32_t address, uint32_t size) {
      std::vector<uint8_t> bytes(size);
      REQUIRE(system.bus().read_block(address, bytes));
      return fnv(bytes);
    };
    for (uint32_t stream = 0; stream < streams; ++stream) {
      INFO("stream ", stream);
      REQUIRE(hash(kRecords + stream * kRecordSize, kRecordSize) == expected[stream]);
    }
    CHECK(hash(kLog, kRecords - kLog) == expected[streams]);
    CHECK(hash(kWindow, kWindowSize) == expected[streams + 1]);
  }
}
