// The types of a firmware's variables, from its debug information.
#include <doctest/doctest.h>

#include <algorithm>
#include <string>

#include "costar/debug_types.hpp"

using namespace costar;
using Kind = DataType::Kind;

namespace {

const DebugTypes& tooling() {
  static const DebugTypes types(COSTAR_TARGET_TEST_DATA "/tooling/tooling.elf");
  return types;
}

const DataType& type_of(const char* name) {
  const auto variable = tooling().variable(name);
  REQUIRE(variable.has_value());
  REQUIRE(variable->type != nullptr);
  return variable->type->real();
}

DataType::Field field(const DataType& type, const char* name) {
  const auto found = find_field(type, name);
  REQUIRE(found.has_value());
  return *found;
}

}  // namespace

TEST_CASE("a variable has the type that its source gives it") {
  const DataType& settings = type_of("settings");
  CHECK(tooling().variable("settings")->address == 0x8000'0000);
  CHECK(tooling().variable("settings")->file == "main.c");
  CHECK(settings.kind == Kind::Struct);
  CHECK(settings.name == "struct settings");

  const DataType::Field mode = field(settings, "mode");
  CHECK(mode.type->real().kind == Kind::Enum);
  CHECK(mode.type->real().values.back() == std::pair<std::string, int64_t>{"MODE_FAULT", 10});
  CHECK(field(settings, "gain").type->real().kind == Kind::Float);

  const DataType& offsets = field(settings, "offsets").type->real();
  CHECK(offsets.kind == Kind::Array);
  CHECK(offsets.count == 2);
  CHECK(offsets.element->name == "vector3");
  const DataType::Field z = field(*offsets.element, "z");
  CHECK(z.offset == 4);
  CHECK(z.type->real().kind == Kind::Signed);
  CHECK(z.type->size == 2);

  const DataType::Field trim = field(settings, "trim");
  CHECK(trim.bit_offset == 1);
  CHECK(trim.bit_size == 5);
  CHECK(field(settings, "enabled").type->real().kind == Kind::Boolean);
  CHECK(field(settings, "name").type->real().element->real().kind == Kind::Character);
  CHECK(field(settings, "scale").type->size == 8);
  CHECK(field(settings, "total").type->real().kind == Kind::Signed);
  // A struct that points to its own kind.
  const DataType& next = field(settings, "next").type->real();
  CHECK(next.kind == Kind::Pointer);
  CHECK(next.name == "const struct settings *");
  CHECK(&next.element->real() == &settings);
  CHECK_FALSE(find_field(settings, "nothing").has_value());
}

TEST_CASE("static variables, also those of a function, and arrays of arrays") {
  const DataType& matrix = type_of("matrix");
  CHECK(matrix.name == "uint8_t [2][3]");
  CHECK(matrix.count == 2);
  CHECK(matrix.size == 6);
  CHECK(matrix.element->real().count == 3);
  CHECK(matrix.element->real().element->real().kind == Kind::Unsigned);
  CHECK(type_of("line").count == 32);  // in poll_shell()
  CHECK(type_of("main.c:length").size == 4);
  CHECK_FALSE(tooling().variable("other.c:length").has_value());
  CHECK_FALSE(tooling().variable("measure").has_value());
}

TEST_CASE("a file without debug information has no variables") {
  CHECK(DebugTypes(COSTAR_TARGET_TEST_DATA "/riscv_random.elf").empty());
}

TEST_CASE("an expression names a part of a variable") {
  const DataPlace place = parse_place("shell.c:table[12]->entry.name[3]");
  CHECK(place.variable == "shell.c:table");
  REQUIRE(place.steps.size() == 5);
  CHECK(place.steps[0].index == 12);
  CHECK(place.steps[1].kind == DataPlace::Step::Kind::Dereference);
  CHECK(place.steps[2].name == "entry");
  CHECK(place.steps[4].index == 3);
  CHECK(parse_place("ticks").steps.empty());
  for (const char* wrong : {"", "a[", "a[x]", "a.", "a->", "a b", "a[1", ".b"}) {
    CAPTURE(wrong);
    CHECK_THROWS_AS(parse_place(wrong), std::invalid_argument);
  }
}
