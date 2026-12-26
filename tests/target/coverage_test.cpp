// Which source lines were executed: the line table reader, the lcov report
// and the trace, on firmware that riscv_program.hpp assembles.  With what
// compilers write: riscv_coverage.py.
#include <doctest/doctest.h>

#include <sstream>

#include "costar/target/coverage.hpp"
#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

// Calls count() four times, and never what is after the last jump.
Program counting() {
  Program program;
  program({addi(s1, zero, 4)});                                         // 00
  program({addi(s1, s1, -1), addi(s0, s0, 1), bne(s1, zero, -8)});      // 04 08 0c
  program({beq(s1, zero, 8), addi(s0, zero, 99), kWfi, kSelf});         // 10 14 18 1c
  return program;
}

LineTable lines_of(const ElfImage& image) {
  LineTable table;
  table.files = {"/src/main.c", "/src/count.h"};
  table.rows = {{kCode, kCode + 4, 0, 10},          {kCode + 4, kCode + 12, 1, 3},     {kCode + 12, kCode + 16, 0, 11},
                {kCode + 16, kCode + 20, 0, 12},    {kCode + 20, kCode + 24, 0, 13},   {kCode + 24, kCode + 32, 0, 14}};
  table.code = {{kCode, image.segments[0].bytes}};
  return table;
}

ElfImage image_of(const Program& program) {
  ElfImage image = program.image();
  image.machine = ElfImage::kRiscv;
  image.symbols = {{"main", kCode, 32, ElfImage::Symbol::Kind::Function},
                   {"unused", kCode + 20, 4, ElfImage::Symbol::Kind::Function}};
  return image;
}

struct Observed {
  explicit Observed(const ElfImage& image) : system(board(), image, out) {}
  Recorder out;
  System system;
};

}  // namespace

TEST_CASE("coverage counts lines, functions and both ways of a branch, as lcov reads them") {
  const ElfImage image = image_of(counting());
  Observed run(image);
  Coverage coverage;
  REQUIRE(run.system.core().observe(&coverage));
  run.system.run(1000);
  CHECK(coverage.count(kCode + 8) == 4);
  std::ostringstream report;
  coverage.write_lcov(report, image, lines_of(image));
  CHECK(report.str() ==
        "TN:\nSF:/src/count.h\nFNF:0\nFNH:0\nDA:3,4\nLF:1\nLH:1\nend_of_record\n"
        "TN:\nSF:/src/main.c\nFN:10,main\nFN:13,unused\nFNDA:1,main\nFNDA:0,unused\nFNF:2\nFNH:1\n"
        "BRDA:11,0,0,1\nBRDA:11,0,1,3\nBRDA:12,0,0,0\nBRDA:12,0,1,1\nBRF:4\nBRH:3\n"
        "DA:10,1\nDA:11,4\nDA:12,1\nDA:13,0\nDA:14,1\nLF:5\nLH:4\nend_of_record\n");
}

TEST_CASE("a trace has every run of instructions, with its cycle and source line, and a loop once") {
  const ElfImage image = image_of(counting());
  const LineTable lines = lines_of(image);
  Observed run(image);
  std::ostringstream text;
  ExecutionTrace trace(text, run.system, lines);
  REQUIRE(run.system.core().observe(&trace));
  run.system.run(1000);
  trace.finish();
  CHECK(text.str() ==
        "0 80000000-8000000c main+0x0 /src/main.c:10\n"
        "4 80000004-8000000c main+0x4 /src/count.h:3 x2\n"
        "10 80000004-80000010 main+0x4 /src/count.h:3\n"
        "14 80000018-80000018 main+0x18 /src/main.c:14\n");
}

TEST_CASE("the shapes of instructions, for Arm too") {
  const auto shape = [](uint16_t machine, std::initializer_list<uint8_t> code) {
    const InstructionShape found = shape_of(std::vector<uint8_t>(code), machine);
    return std::pair(found.length, found.conditional_branch);
  };
  CHECK(shape(ElfImage::kRiscv, {0x63, 0x00, 0x00, 0x00}) == std::pair(4u, true));   // beq
  CHECK(shape(ElfImage::kRiscv, {0x6F, 0x00, 0x00, 0x00}) == std::pair(4u, false));  // jal
  CHECK(shape(ElfImage::kRiscv, {0x01, 0xC1}) == std::pair(2u, true));               // c.beqz
  CHECK(shape(ElfImage::kRiscv, {0x01, 0xA0}) == std::pair(2u, false));              // c.j
  CHECK(shape(ElfImage::kArm, {0xFE, 0xD1}) == std::pair(2u, true));                 // bne
  CHECK(shape(ElfImage::kArm, {0xFE, 0xE7}) == std::pair(2u, false));                // b
  CHECK(shape(ElfImage::kArm, {0x00, 0xDF}) == std::pair(2u, false));                // svc
  CHECK(shape(ElfImage::kArm, {0x08, 0xB1}) == std::pair(2u, true));                 // cbz
  CHECK(shape(ElfImage::kArm, {0x40, 0xF0, 0x01, 0x80}) == std::pair(4u, true));     // bne.w
  CHECK(shape(ElfImage::kArm, {0x00, 0xF0, 0x01, 0xF8}) == std::pair(4u, false));    // bl
  CHECK(shape(ElfImage::kArm, {0xAF, 0xF3, 0x00, 0x80}) == std::pair(4u, false));    // nop.w
}
