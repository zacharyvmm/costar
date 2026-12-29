// Registers that no model has: SVD files, BoardSpec::unmodelled and stubs.
#include <doctest/doctest.h>

#include <algorithm>
#include <stdexcept>
#include <string>

#include "costar/target/svd.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

// What a vendor's file has: comments, entities, derived peripherals, arrays,
// clusters, and three ways to say where a field is.
constexpr const char* kSvd = R"(<?xml version="1.0" encoding="utf-8"?>
<!-- <peripheral> in a comment -->
<device schemaVersion="1.1">
  <name>TEST</name>
  <width>32</width>
  <size>32</size>
  <resetValue>0x00000000</resetValue>
  <peripherals>
    <peripheral>
      <name>DCMI</name>
      <description>Camera &amp; more</description>
      <baseAddress>0x50050000</baseAddress>
      <addressBlock><offset>0</offset><size>0x400</size><usage>registers</usage></addressBlock>
      <interrupt><name>DCMI</name><value>78</value></interrupt>
      <registers>
        <register>
          <name>CR</name>
          <addressOffset>0x0</addressOffset>
          <access>read-write</access>
          <resetValue>0x00000100</resetValue>
          <fields>
            <field><name>CAPTURE</name><bitOffset>0</bitOffset><bitWidth>1</bitWidth></field>
            <field><name>MODE</name><bitRange>[3:2]</bitRange>
              <enumeratedValues><enumeratedValue><name>Snapshot</name><value>2</value></enumeratedValue></enumeratedValues>
            </field>
            <field><name>FCRC</name><lsb>8</lsb><msb>9</msb></field>
          </fields>
        </register>
        <register><name>SR</name><addressOffset>4</addressOffset><access>read-only</access><resetValue>#101</resetValue></register>
        <register>
          <name>ICR</name><addressOffset>8</addressOffset>
          <modifiedWriteValues>oneToClear</modifiedWriteValues><resetValue>0xF</resetValue>
        </register>
        <register>
          <dim>2</dim><dimIncrement>4</dimIncrement>
          <name>DATA[%s]</name><addressOffset>0x10</addressOffset>
        </register>
        <cluster>
          <dim>2</dim><dimIncrement>0x10</dimIncrement><dimIndex>A,B</dimIndex>
          <name>CH%s</name><addressOffset>0x20</addressOffset>
          <register><name>CNT</name><addressOffset>4</addressOffset><size>16</size></register>
        </cluster>
      </registers>
    </peripheral>
    <peripheral derivedFrom="DCMI"><name>DCMI2</name><baseAddress>0x50060000</baseAddress></peripheral>
  </peripherals>
</device>)";

TestBoard::Change with(Unmodelled mode, bool svd = true) {
  return [=](BoardSpec& board) {
    std::erase_if(board.peripherals, [](const PeripheralSpec& part) { return part.base >= 0x5005'0000 && part.base < 0x5006'1000; });
    board.unmodelled = mode;
    if (svd) board.svd = std::make_shared<const Svd>(parse_svd(kSvd, "test.svd"));
  };
}

PeripheralSpec stub(std::vector<StubRegister> registers) {
  return {.type = "stub", .name = "hub", .base = 0x5005'0000, .size = 0x400, .registers = std::move(registers)};
}

}  // namespace

TEST_CASE("an SVD file's registers, with their fields and reset values") {
  const Svd svd = parse_svd(kSvd, "test.svd");
  const Svd::Register* cr = svd.at(0x5005'0000);
  REQUIRE(cr != nullptr);
  CHECK(cr->full_name() == "DCMI.CR");
  CHECK(cr->reset == 0x100);
  CHECK(describe_fields(*cr, 0x109).find("CAPTURE") != std::string::npos);
  CHECK(describe_fields(*cr, 0x109).find("MODE=") != std::string::npos);
  CHECK(svd.at(0x5005'0004)->reset == 5);
  CHECK(svd.at(0x5005'0004)->writable == 0);
  CHECK(svd.at(0x5005'0014)->full_name() == "DCMI.DATA[1]");
  const Svd::Register* counter = svd.at(0x5005'0034);
  REQUIRE(counter != nullptr);
  CHECK(counter->width == 2);
  CHECK(counter->full_name().find("CHB") != std::string::npos);
  REQUIRE(svd.at(0x5006'0000) != nullptr);
  CHECK(svd.at(0x5006'0000)->full_name() == "DCMI2.CR");
  CHECK(svd.peripheral_at(0x5005'03FF) == "DCMI");
  CHECK(svd.peripheral_at(0x5005'0400).empty());
  CHECK(svd.at(0x5005'0100) == nullptr);
}

TEST_CASE("an SVD file that is broken says where") {
  CHECK_THROWS_WITH_AS(parse_svd("<device><peripherals>", "a.svd"), doctest::Contains("a.svd"), std::runtime_error);
  CHECK_THROWS_WITH_AS(parse_svd("not XML", "a.svd"), doctest::Contains("a.svd"), std::runtime_error);
  CHECK_THROWS_WITH_AS(parse_svd("", "a.svd"), doctest::Contains("a.svd"), std::runtime_error);
}

TEST_CASE("unmodelled = \"stop\": the machine stops, and says which register it was") {
  TestBoard board("stm32f4_disco", with(Unmodelled::Stop));
  board.read(0x5005'0000);
  CHECK(board.unsupported("DCMI.CR"));

  TestBoard bare("stm32f4_disco", with(Unmodelled::Stop, false));
  uint32_t value = 0;
  CHECK_FALSE(bare.system().bus().read(0x5005'0000, 4, value));  // a bus error, as without all this
}

TEST_CASE("unmodelled = \"svd\": registers read their reset values, or what was written to them") {
  TestBoard board("stm32f4_disco", with(Unmodelled::Svd));
  CHECK(board.read(0x5005'0000) == 0x100);
  CHECK(board.read(0x5005'0000) == 0x100);
  board.write(0x5005'0000, 0x9);
  CHECK(board.read(0x5005'0000) == 0x9);
  board.write(0x5005'0001, 0x2, 1);  // a byte of it
  CHECK(board.read(0x5005'0000) == 0x209);
  board.write(0x5005'0004, 0xFF);  // read-only
  CHECK(board.read(0x5005'0004) == 5);
  board.write(0x5005'0008, 0x3);  // a 1 clears
  CHECK(board.read(0x5005'0008) == 0xC);

  const std::vector<std::string> traces = board.take_traces();
  const auto said = [&](std::string_view text) {
    return std::ranges::count_if(traces, [&](const std::string& line) { return line.find(text) != std::string::npos; });
  };
  CHECK(said("unmodelled: read DCMI.CR") == 1);  // once each
  CHECK(said("unmodelled: write DCMI.CR") == 1);
  CHECK(said("CAPTURE") >= 1);

  // What it was goes into snapshots, and not beyond a reset.
  const std::vector<uint8_t> saved = board.system().save();
  board.write(0x5005'0000, 0);
  board.system().restore(saved);
  CHECK(board.read(0x5005'0000) == 0x209);
  board.system().reset();
  CHECK(board.read(0x5005'0000) == 0x100);
  CHECK_FALSE(board.system().stopped());

  board.read(0x5005'0100);  // within DCMI, but the file has nothing there
  CHECK(board.unsupported("doesn't have"));
}

TEST_CASE("unmodelled = \"warn\": any address among the peripherals is a register") {
  TestBoard board("stm32f4_disco", with(Unmodelled::Warn, false));
  CHECK(board.read(0x5005'0000) == 0);
  board.write(0x5005'0000, 77);
  CHECK(board.read(0x5005'0000) == 77);
  uint32_t value = 0;
  CHECK_FALSE(board.system().bus().read(0x6000'0000, 4, value));  // not a peripheral's
  CHECK_FALSE(board.system().bus().read(0x5005'0002, 4, value));  // not aligned
  // And those that a board names only to say that they are missing.
  CHECK_FALSE(board.system().stopped());
}

TEST_CASE("a stub answers as its board file says") {
  const auto with_stub = [](std::vector<StubRegister> registers) {
    return [=](BoardSpec& board) {
      with(Unmodelled::Stop, false)(board);
      board.peripherals.push_back(stub(registers));
    };
  };
  TestBoard board("stm32f4_disco", with_stub({
                                       {.name = "ID", .offset = 0, .value = 0x1234, .writable = 0},
                                       {.name = "CTRL", .offset = 4},
                                       {.name = "STATUS", .offset = 8, .set = 1, .after_reads = 2},
                                       {.name = "READY", .offset = 12, .set = 0x80, .after = 50'000, .after_write = "CTRL"},
                                   }));
  constexpr uint32_t kBase = 0x5005'0000;
  board.write(kBase, 1);
  CHECK(board.read(kBase) == 0x1234);
  board.write(kBase + 4, 0xAB);
  CHECK(board.read(kBase + 4) == 0xAB);
  CHECK(board.read(kBase + 5, 1) == 0);
  CHECK(board.read(kBase + 8) == 0);
  CHECK(board.read(kBase + 8) == 0);
  CHECK(board.read(kBase + 8) == 1);  // after two reads
  CHECK(board.read(kBase + 8) == 1);
  CHECK(board.read(kBase + 12) == 0);
  board.run_us(49);
  CHECK(board.read(kBase + 12) == 0);
  board.run_us(2);
  CHECK(board.read(kBase + 12) == 0x80);
  board.write(kBase + 4, 1);  // starts again
  CHECK(board.read(kBase + 12) == 0);
  const std::vector<uint8_t> saved = board.system().save();
  board.run_us(60);
  CHECK(board.read(kBase + 12) == 0x80);
  board.system().restore(saved);
  CHECK(board.read(kBase + 12) == 0);
  board.read(kBase + 16);
  CHECK(board.unsupported("offset 0x10 of hub"));

  CHECK_THROWS_WITH_AS(TestBoard("stm32f4_disco", with_stub({{.name = "A", .offset = 2}})), doctest::Contains("multiple of 4"),
                       std::invalid_argument);
  CHECK_THROWS_WITH_AS(TestBoard("stm32f4_disco", with_stub({{.name = "A", .offset = 0}, {.name = "B", .offset = 0}})),
                       doctest::Contains("another one"), std::invalid_argument);
  CHECK_THROWS_WITH_AS(TestBoard("stm32f4_disco", with_stub({{.name = "A", .offset = 0, .set = 1}})), doctest::Contains("go with"),
                       std::invalid_argument);
}
