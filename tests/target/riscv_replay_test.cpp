// Random programs whose results QEMU gave: see riscv_random.py, which made them
// and has the addresses below.
#include <doctest/doctest.h>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <random>
#include <vector>

#include "costar/world.hpp"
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

// `program` as an ELF file, for as long as this lives.
class ProgramFile {
 public:
  ProgramFile(const Program& program, const std::string& name)
      : path_(std::filesystem::temp_directory_path() / std::format("costar-riscv-{}-{}.elf", std::random_device{}(), name)) {
    const std::vector<uint8_t> code = program.image().segments.front().bytes;
    constexpr uint32_t kCodeAt = 0x80, kProgramHeader = 0x40;
    std::vector<uint8_t> file(kCodeAt);
    const auto put = [&](size_t at, uint32_t value, unsigned width) { std::memcpy(&file[at], &value, width); };
    std::memcpy(file.data(), "\x7f" "ELF\1\1\1", 7);
    put(16, 2, 2), put(18, ElfImage::kRiscv, 2), put(24, kCode, 4);
    put(28, kProgramHeader, 4), put(42, 32, 2), put(44, 1, 2);
    const auto size = static_cast<uint32_t>(code.size());
    put(0x40, 1, 4), put(0x44, kCodeAt, 4), put(0x48, kCode, 4), put(0x4c, kCode, 4), put(0x50, size, 4);
    put(0x54, size, 4), put(0x58, 5, 4);
    file.insert(file.end(), code.begin(), code.end());
    std::ofstream(path_, std::ios::binary).write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
  }
  ~ProgramFile() { std::filesystem::remove(path_); }
  ProgramFile(const ProgramFile&) = delete;
  ProgramFile& operator=(const ProgramFile&) = delete;
  const std::filesystem::path& path() const { return path_; }

 private:
  std::filesystem::path path_;
};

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

TEST_CASE("the same programs do so as machines of a world, from a snapshot too") {
  constexpr uint32_t kRecords = 0x8030'0000, kRecordSize = 0x184;
  const std::vector<uint64_t> expected = expected_hashes();
  const BoardSpec board = riscv::qemu_virt({.isa = "rv32imafdc_zicsr_zifencei_zba_zbb_zbc_zbs_zbkb_zcb_zicond"});
  const auto build = [&](World& world) {
    world.add_machine(kCorpus + ".elf", target::TargetSpec{.board = board});
    world.add_machine(kCorpus + ".elf", target::TargetSpec{.board = board});
    world.connect({.endpoints = {{0, "uart0"}, {1, "uart0"}}, .latency = 1'000});
  };
  const auto finish = [&](World& world) {
    world.run_until(1'000'000'000);
    CHECK(world.failures().empty());
    for (const uint32_t id : {0u, 1u}) {
      costar::Machine& machine = world.machine(id);
      CHECK(machine.cpu().state() == Cpu::State::Exited);
      const Frame records = machine.read_variable("0x80300000", 0, (expected.size() - 2) * kRecordSize);
      for (size_t stream = 0; stream < expected.size() - 2; ++stream) {
        REQUIRE(fnv(std::span(records).subspan(stream * kRecordSize, kRecordSize)) == expected[stream]);
      }
    }
    return world.trace().format();
  };

  World first;
  build(first);
  first.run_until(200'000);
  REQUIRE(first.machine(0).cpu().state() != Cpu::State::Exited);
  const World::Saved saved = first.save();
  const std::vector<TraceRecord> before(first.trace().records());
  const std::string whole = finish(first);

  World second;
  build(second);
  second.restore(saved, before);
  CHECK(finish(second) == whole);
}

TEST_CASE("two RISC-V machines count together over their UARTs") {
  // Whatever arrives goes back one higher; the first machine starts.
  const auto counter = [](bool starts) {
    Program program;
    program.li(s0, kUart)({addi(a0, zero, 0)});
    if (starts) program({sb(a0, s0, 0)});
    program({lbu(t0, s0, 5), i_type(0x13, 7, t0, t0, 1), beq(t0, zero, -8),  // until the line status has data
             lbu(a0, s0, 0), addi(a0, a0, 1), sb(a0, s0, 0), beq(zero, zero, -24)});
    return program;
  };
  const ProgramFile first(counter(true), "first"), second(counter(false), "second");
  BoardSpec slow = board();
  slow.core.hz = 10'000'000;  // they mostly wait
  World world;
  world.add_machine(first.path(), target::TargetSpec{.board = slow});
  world.add_machine(second.path(), target::TargetSpec{.board = slow});
  world.connect({.endpoints = {{0, "uart0"}, {1, "uart0"}}, .latency = 1'000});
  world.run_until(100'000'000);
  uint32_t expected = 0;
  for (const TraceRecord& record : world.trace().records()) {
    if (record.label != "tx") continue;
    CHECK(record.machine == expected % 2);
    CHECK(record.text == std::format("uart0 {:02x}", expected % 256));
    ++expected;
  }
  CHECK(expected > 20);
}
