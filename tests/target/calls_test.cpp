// What functions are called with and return (calls.hpp), as compilers have it:
// firmware/calls/main.c, built for several ABIs.  Its main() calls each once.
#include <doctest/doctest.h>

#include <algorithm>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "arm/boards.hpp"
#include "costar/target/calls.hpp"
#include "costar/target/target_cpu.hpp"
#include "fakes.hpp"
#include "riscv_program.hpp"

using namespace costar;
using namespace costar::target;

namespace {

Firmware program_of(const std::string& abi) {
  const std::string file = COSTAR_TARGET_TEST_DATA "/calls/" + abi + ".elf";
  return {.image = load_elf(file), .elfs = {file}};
}

BoardSpec board_of(const std::string& abi) {
  if (abi.starts_with("arm")) return plain_board("m4");
  return riscv::test::board(abi == "riscv_ilp32d" ? "rv32imafdc" : abi == "riscv_ilp32f" ? "rv32imafc" : "rv32imac");
}

struct Running {
  explicit Running(const std::string& abi) : firmware(program_of(abi)), calls(firmware), system(board_of(abi), firmware.image, out) {
    for (const ElfImage::Symbol& symbol : firmware.image.symbols) {
      if (symbol.kind == ElfImage::Symbol::Kind::Function) system.set_breakpoint(symbol.address, true);
    }
  }

  // To the next function's first instruction; nullptr: that was the last.
  const ElfImage::Symbol* next() {
    REQUIRE(system.run(milliseconds(1)) == System::Stop::Breakpoint);
    const ElfImage::Symbol* function = calls.at(system.core().pc());
    REQUIRE(function != nullptr);
    return function->name == "done" ? nullptr : function;
  }
  std::string result_of(const ElfImage::Symbol& function) {
    const uint32_t back = system.core().returns_to().value();
    system.set_breakpoint(back, true);
    REQUIRE(system.run(milliseconds(1)) == System::Stop::Breakpoint);
    REQUIRE(system.core().pc() == back);
    system.set_breakpoint(back, false);
    const auto result = calls.result(system, function);
    return result ? calls.text(system, *result) : "nothing";
  }
  template <class T>
  T variable(uint32_t offset) {
    const auto got = std::ranges::find(firmware.image.symbols, "got", &ElfImage::Symbol::name);
    T value{};
    REQUIRE(system.bus().read_block(got->address + offset, {reinterpret_cast<uint8_t*>(&value), sizeof value}));
    return value;
  }

  Recorder out;
  Firmware firmware;
  Calls calls;
  System system;
};

const std::vector<std::string> kAbis{"riscv_ilp32d", "riscv_ilp32f", "riscv_ilp32", "arm_hard", "arm_soft"};

}  // namespace

TEST_CASE("a function that the compiler made of another has arguments of its own") {
  Running run("riscv_ilp32");
  const ElfImage::Symbol* function = run.next();
  while (function != nullptr && function->name != "take_many") function = run.next();
  REQUIRE(function != nullptr);
  CHECK(run.calls.arguments(run.system, *function).size() > 4);
  for (const char* mark : {".isra.0", ".part.0", ".constprop.0", ".part.0.isra.0"}) {
    ElfImage::Symbol made = *function;
    made.name += mark;
    const std::vector<Calls::Value> arguments = run.calls.arguments(run.system, made);
    CAPTURE(made.name);
    CHECK(arguments.size() == 4);
    CHECK(std::ranges::all_of(arguments, &std::string::empty, &Calls::Value::name));  // the source's names would be of others
  }

  // A part isn't the function: the rest of that calls it.
  target::Firmware firmware;
  firmware.image.symbols = {{"take", 0x100, 8, ElfImage::Symbol::Kind::Function},
                            {"take.part.0", 0x120, 8, ElfImage::Symbol::Kind::Function},
                            {"give.isra.0", 0x140, 8, ElfImage::Symbol::Kind::Function}};
  const Calls calls(firmware);
  CHECK(calls.matching("take").size() == 1);
  CHECK(calls.matching("take*").size() == 2);
  CHECK(calls.matching("give").size() == 1);
}

TEST_CASE("arguments and results are where each ABI has them") {
  const std::map<std::string, std::string> arguments{
      {"take_float_int", "s={0x3fc00000, 0x7}, next=8"},
      {"take_int_float", "s={0x7, 0x3fc00000}, next=8"},
      {"take_char_double", "s={0x78, 0x0, 0x0, 0x40040000}, next=8"},
      {"take_short_float", "s={0xfffe, 0x3fc00000}, next=8"},
      {"take_float_double", "s={0x3fc00000, 0x0, 0x0, 0x40040000}, next=3.5"},
      {"take_two_floats", "s={0x3fc00000, 0x40200000}, next=8"},
      {"take_wrapped", "s={0x3fc00000, 0x7}, next=8"},
      {"take_three", "s={0x3fc00000, 0x6, 0x7}, next=8"},
      {"take_float_long", "s={0x3fc00000, 0x0, 0x7, 0x0}, next=8"},
      {"take_either", "s={0x3fc00000}, f=2.5, next=8"},
      {"take_double_int", "d=2.5, i=7, f=1.5"},
      {"take_many", "a=1, b=2, c=3, d=4, e=5, f=6, g=7, s={0x3fc00000, 0x8}, t={0x9, 0x40200000}"},
      {"take_floats", "a=1, b=2, c=3, d=4, e=5, f=6, g=7, h=8, s={0x3fc00000, 0x7}, next=9"},
  };
  const std::map<std::string, std::string> results{
      {"make_float", "1.5"},   {"make_double", "2.25"},           {"make_int", "2"},
      {"make_byte", "2"},      {"make_long", "4294967301"},       {"make_small", "{0x1}"},
      {"make_colour", "BLUE"}, {"make_nothing", "nothing"},
  };
  for (const std::string& abi : kAbis) {
    CAPTURE(abi);
    Running run(abi);
    size_t seen = 0;
    while (const ElfImage::Symbol* function = run.next()) {
      CAPTURE(function->name);
      const std::string called = run.calls.text(run.system, *function, run.calls.arguments(run.system, *function));
      if (const auto expected = arguments.find(function->name); expected != arguments.end()) {
        CHECK(called == function->name + "(" + expected->second + ")");
        ++seen;
      } else if (function->name == "take_long_double") {
        CHECK(called.ends_with(", next=8)"));
      } else if (function->name.starts_with("make_")) {
        CHECK(called.starts_with(function->name + "(next="));
        const std::string result = run.result_of(*function);
        const auto expected = results.find(function->name);
        if (expected == results.end()) continue;
        CHECK(result == expected->second);
        ++seen;
      }
    }
    CHECK(seen == arguments.size() + results.size());
  }
}

TEST_CASE("leaving a function puts a number where its result belongs, or says why it can't") {
  for (const std::string& abi : kAbis) {
    CAPTURE(abi);
    Running run(abi);
    const bool is_arm = abi.starts_with("arm");
    while (const ElfImage::Symbol* function = run.next()) {
      CAPTURE(function->name);
      if (!function->name.starts_with("make_")) continue;
      const auto registers = [&] {
        std::vector<uint64_t> all;
        for (size_t i = 0; i < run.system.core().registers().size(); ++i) all.push_back(run.system.core().read_register(i));
        return all;
      };
      const std::vector<uint64_t> before = registers();
      const std::string problem = run.calls.leave(run.system, *function, -3);
      const bool in_memory = function->name == "make_ticks" && is_arm;  // a struct of 8 bytes
      const bool is_quad = function->name == "make_long_double" && !is_arm;
      const bool is_several = function->name.ends_with("float_int") || function->name.ends_with("int_float") ||
                              function->name.ends_with("float_double") || function->name == "make_three";
      CHECK(problem.empty() == !(in_memory || is_quad || is_several));
      if (!problem.empty()) {
        CHECK(problem.ends_with("which a number can't stand for"));
        CHECK(registers() == before);
      }
    }
    CHECK(run.variable<float>(0) == -3.0f);
    CHECK(run.variable<double>(8) == -3.0);
    CHECK(run.variable<int32_t>(16) == -3);
    CHECK(run.variable<uint8_t>(20) == 253);
    CHECK(run.variable<int64_t>(24) == -3);
    CHECK(run.variable<int8_t>(32) == -3);
    CHECK(run.variable<int64_t>(40) == (is_arm ? 1 : -3));
  }
}

TEST_CASE("without debug information, a result may be a float where floats have registers") {
  for (const std::string& abi : kAbis) {
    CAPTURE(abi);
    Running run(abi);
    const ElfImage::Symbol* function = run.next();
    while (!function->name.starts_with("take_")) function = run.next();  // main() has no caller either
    // As if from an object file that was compiled without it.
    ElfImage::Symbol unknown = *function;
    unknown.address += 2;
    const std::string problem = run.calls.leave(run.system, unknown, 0);
    const bool has_float_registers = abi != "riscv_ilp32" && abi != "arm_soft";
    CHECK(problem.empty() == !has_float_registers);
    if (has_float_registers) CHECK(problem.find("no debug information") != std::string::npos);
  }
}

TEST_CASE("numbers that arguments are compared with") {
  Running run("riscv_ilp32");
  const auto matches = [&](const char* type, std::vector<uint32_t> words, std::string_view wanted) {
    const DataType known{.kind = std::string_view(type) == "u8" ? DataType::Kind::Unsigned : DataType::Kind::Signed,
                         .size = std::string_view(type) == "u8" ? 1u : 8u};
    return run.calls.is(run.system, {.name = "", .type = &known, .words = std::move(words)}, wanted);
  };
  CHECK(matches("s64", {0, 0x8000'0000}, "-9223372036854775808"));
  CHECK(matches("s64", {0, 0x8000'0000}, "0x8000000000000000"));
  CHECK(!matches("s64", {0, 0x8000'0000}, "-9223372036854775809"));
  CHECK(!matches("s64", {UINT32_MAX, 0x7FFF'FFFF}, "-9223372036854775809"));
  CHECK(matches("s64", {UINT32_MAX, UINT32_MAX}, "18446744073709551615"));
  CHECK(matches("s64", {UINT32_MAX, UINT32_MAX}, "-1"));
  CHECK(matches("u8", {0x80}, "-128"));
  CHECK(matches("u8", {0x80}, "128"));
  CHECK(!matches("u8", {0x7F}, "-129"));
  CHECK(!matches("u8", {1}, "257"));
  CHECK(!matches("u8", {1}, "0x101"));
  // An address with too many digits names no function.
  CHECK_THROWS_WITH_AS(run.calls.matching("0x180000000"), doctest::Contains("no function of the firmware starts there"),
                       std::invalid_argument);
}
