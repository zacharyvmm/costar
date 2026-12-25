// Cortex-M programs whose results were recorded on QEMU: see build.sh.

#include <doctest/doctest.h>

#include <cstring>

#include "arm/boards.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr size_t kRecordBytes = 0x200;  // as in conformance/harness.S

uint32_t fnv(std::string_view bytes) {
  uint32_t hash = 0x811C'9DC5;
  for (const char byte : bytes) hash = (hash ^ static_cast<uint8_t>(byte)) * 0x0100'0193;
  return hash;
}

struct Outcome {
  std::string text, problem;
  int status;
  uint64_t cycles;
  std::vector<uint8_t> state;
};

Outcome run(const std::string& core, const std::string& image, uint64_t slice) {
  Console console;
  const BoardSpec board = plain_board(core);
  System system(board, load_elf(arm_data(image)), console);
  run_to_end(system, slice, board.core.hz);
  return {console.text, console.problem, system.status().value_or(-1), system.core().cycles(), system.save()};
}

// Random blocks of instructions: each leaves a record of registers and memory.
void check_corpus(const std::string& core, const std::string& corpus) {
  CAPTURE(core);
  const std::vector<uint8_t> file = read_bytes(arm_data(corpus + ".expected"));
  std::vector<uint32_t> expected(file.size() / 4);
  std::memcpy(expected.data(), file.data(), file.size());

  const Outcome whole = run(core, corpus + ".elf", 0);
  CHECK(whole.problem == "");
  CHECK(whole.status == 0);
  REQUIRE(whole.text.size() == expected.size() * kRecordBytes);
  size_t wrong = 0;
  for (size_t n = 0; n < expected.size(); ++n) {
    if (fnv(std::string_view(whole.text).substr(n * kRecordBytes, kRecordBytes)) == expected[n]) continue;
    // generate.py show, and compare, tell what is in it.
    if (++wrong <= 10) MESSAGE("block " << n << " of " << corpus << ".elf differs from QEMU");
  }
  CHECK(wrong == 0);

  for (const uint64_t slice : {1, 7, 100}) {
    CAPTURE(slice);
    const Outcome sliced = run(core, corpus + ".elf", slice);
    CHECK(sliced.text == whole.text);
    CHECK(sliced.cycles == whole.cycles);
    CHECK(difference(sliced.state, whole.state) == "");
  }
}

void check_program(const std::string& core, const std::string& name) {
  CAPTURE(name);
  const std::vector<uint8_t> file = read_bytes(arm_data(name + ".txt"));
  const Outcome whole = run(core, name + ".elf", 0);
  CHECK(whole.problem == "");
  CHECK(whole.text == std::string(file.begin(), file.end()));
  for (const uint64_t slice : {1, 7, 100}) {
    CAPTURE(slice);
    const Outcome sliced = run(core, name + ".elf", slice);
    CHECK(sliced.text == whole.text);
    CHECK(sliced.cycles == whole.cycles);
    CHECK(difference(sliced.state, whole.state) == "");
  }
}

}  // namespace

TEST_CASE("arm: random instructions do what they do on QEMU") {
  SUBCASE("Armv6-M") {
    check_corpus("m0", "m0");
    // Code for it runs the same on these.
    check_corpus("m0plus", "m0");
    check_corpus("m23", "m0");
  }
  SUBCASE("Armv7-M") { check_corpus("m3", "m3"); }
  SUBCASE("Armv7E-M, single precision") { check_corpus("m4", "m4"); }
  SUBCASE("Armv7E-M, double precision") { check_corpus("m7", "m7"); }
  SUBCASE("Armv8-M Mainline") { check_corpus("m33", "m33"); }
}

TEST_CASE("arm: exceptions, faults and protection are as on QEMU") {
  check_program("m0", "exceptions-m0");
  check_program("m3", "exceptions-m3");
  check_program("m4", "exceptions-m4");
  check_program("m7", "exceptions-m7");
  check_program("m33", "exceptions-m33");
}

TEST_CASE("arm: the Security Extension is as on QEMU") { check_program("m33", "trustzone-m33"); }
