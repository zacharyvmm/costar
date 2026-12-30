// Board files: what they hold, how they include and override, and errors.
#include <doctest/doctest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <random>
#include <set>
#include <string>

#include "costar/scenario.hpp"
#include "costar/target/board_file.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

namespace fs = std::filesystem;

// A directory of board files that goes away with the test.
struct Files {
  fs::path dir;
  Files() {
    static int next = 0;
    dir = fs::temp_directory_path() / ("costar-boards-" + std::to_string(std::random_device{}()) + "-" + std::to_string(next++));
    fs::create_directories(dir);
  }
  ~Files() { fs::remove_all(dir); }
  fs::path write(const std::string& name, const std::string& text) {
    std::ofstream(dir / name) << text;
    return dir / name;
  }
  // What loading `text` as x.toml says is wrong, without the directory.
  std::string error(const std::string& text) {
    const fs::path file = write("x.toml", text);
    try {
      load_board(file);
    } catch (const std::runtime_error& e) {
      std::string what = e.what();
      const std::string prefix = (dir / "").string();
      for (size_t at; (at = what.find(prefix)) != std::string::npos;) what.erase(at, prefix.size());
      return what;
    }
    return "";
  }
};

const std::string kChip = R"(
[core]
type = "cortex-m4"
hz = 16_000_000
fpu = true

[memory.sram]
base = 0x20000000
size = 0x1000

[peripheral.zeta]
type = "stm32-usart"
base = 0x40000000
size = 0x400
irqs = [1, 2]
clock = "apb1:1"

[peripheral.alpha]
type = "stm32-crc"
base = 0x40001000
size = 0x400
)";

}  // namespace

TEST_CASE("a board file gives a BoardSpec, in the order it is written") {
  Files files;
  const BoardSpec board = load_board(files.write("chip.toml", kChip));
  CHECK(board.name == "chip");
  CHECK(board.core.type == "cortex-m4");
  CHECK(board.core.hz == 16'000'000);
  CHECK(std::get<bool>(board.core.params.at("fpu")));
  REQUIRE(board.memories.size() == 1);
  CHECK(board.memories[0].writable);
  CHECK_FALSE(board.memories[0].persistent);
  REQUIRE(board.peripherals.size() == 2);
  CHECK(board.peripherals[0].name == "zeta");
  CHECK(board.peripherals[0].irqs == std::vector<unsigned>{1, 2});
  CHECK(std::get<std::string>(board.peripherals[0].params.at("clock")) == "apb1:1");
  CHECK(board.peripherals[1].name == "alpha");
}

TEST_CASE("a board file changes, adds to and removes what it includes") {
  Files files;
  files.write("chip.toml", kChip);
  const BoardSpec board = load_board(files.write("board.toml", R"(
include = "chip.toml"
name = "my board"
[memory.sram]
size = 0x2000
[peripheral.zeta]
loopback = true
[peripheral.alpha]
remove = true
[peripheral.beta]
type = "stm32-crc"
base = 0x40001000
size = 0x400
)"));
  CHECK(board.name == "my board");
  CHECK(board.memories[0].size == 0x2000);
  CHECK(board.memories[0].base == 0x2000'0000);
  REQUIRE(board.peripherals.size() == 2);
  CHECK(board.peripherals[0].params.size() == 2);
  CHECK(board.peripherals[1].name == "beta");
}

TEST_CASE("errors in board files name the file and line") {
  Files files;
  files.write("chip.toml", kChip);
  const std::string chip = "include = \"chip.toml\"\n";
  CHECK(files.error("name = ").starts_with("x.toml:1: "));
  CHECK(files.error(chip + "colour = 3\n") == "x.toml:2: unknown key 'colour'");
  CHECK(files.error("include = \"nothing.toml\"\n") == "x.toml:1: nothing.toml: no such board file");
  CHECK(files.error("include = \"x.toml\"\n") == "x.toml:1: x.toml includes itself");
  CHECK(files.error("name = \"empty\"\n") == "x.toml: the board needs a [core]");
  CHECK(files.error(chip + "[memory.sram]\nsize = \"big\"\n") ==
        "x.toml:3: [memory.sram]: size must be a whole number from 0 to 4294967295");
  CHECK(files.error(chip + "[memory.sram]\nsize = -1\n").starts_with("x.toml:3: "));
  CHECK(files.error(chip + "[memory.sram]\ncolour = 1\n") == "x.toml:3: [memory.sram]: unknown key 'colour'");
  CHECK(files.error(chip + "[peripheral.new]\nbase = 1\n") == "x.toml:2: [peripheral.new] needs 'type'");
  CHECK(files.error(chip + "[peripheral.zeta]\nirqs = 3\n") == "x.toml:3: [peripheral.zeta]: irqs must be a list of numbers");
  CHECK(files.error(chip + "[peripheral.zeta]\nclock = [1]\n") ==
        "x.toml:3: [peripheral.zeta]: clock must be a string, a number, true or false");
  CHECK(files.error(chip + "[peripheral.new]\nremove = true\n") ==
        "x.toml:3: [peripheral.new]: there is nothing of that name to remove");
  CHECK(files.error(chip + "[peripheral.alpha]\nbase = 0x40000200\n") == "chip.toml:18: [peripheral.alpha] overlaps zeta");
  CHECK(files.error(chip + "[memory.sram]\nbase = 0xFFFFF800\n").find("is no range of addresses") != std::string::npos);
  CHECK(files.error(chip + "[memory.new]\nbase = 0\nsize = 1000\n") ==
        "x.toml:2: [memory.new]: addresses and sizes must be multiples of 1024");
  CHECK(files.error(chip + "[alias.new]\nbase = 0x100\ntarget = 0x20000000\nsize = 1024\n") ==
        "x.toml:2: [alias.new]: addresses and sizes must be multiples of 1024");
  CHECK(files.error(chip + "[alias.new]\nbase = 0\ntarget = 0x70000000\nsize = 1024\n") ==
        "x.toml:2: [alias.new]: its target, 0x400 bytes at 0x70000000, is not in one memory");
  CHECK(files.error(chip + "[core]\nhz = 20000000000\n") == "x.toml:3: [core]: hz must be a whole number from 0 to 10000000000");
}

TEST_CASE("find_board looks through the directories in order") {
  Files files, more;
  more.write("b.toml", kChip);
  files.write("a.toml", kChip);
  const std::vector<fs::path> dirs{files.dir, more.dir};
  CHECK(find_board("a", dirs) == files.dir / "a.toml");
  CHECK(find_board("b", dirs) == more.dir / "b.toml");
  CHECK(find_board((files.dir / "a.toml").string(), {}) == files.dir / "a.toml");
  CHECK(find_board("b.toml", dirs) == more.dir / "b.toml");
  CHECK(find_board("chips/stm32f401xe.toml", {}) == fs::path(COSTAR_BOARDS_DIR) / "chips/stm32f401xe.toml");
  files.write("nucleo_f401re.toml", kChip);  // one's own comes before costar's
  CHECK(find_board("nucleo_f401re", dirs) == files.dir / "nucleo_f401re.toml");
  CHECK_THROWS_WITH_AS(find_board("c", dirs), doctest::Contains("no board 'c'"), std::runtime_error);
}

TEST_CASE("a scenario's board is a name or a file, beside it, with the images or costar's own") {
  Files here, images;
  here.write("mine.toml", kChip);
  images.write("theirs.toml", kChip);
  const std::string image = fs::absolute(ARM_DATA_DIR "/stm32_boots.elf").generic_string();
  const auto board = [&](const std::string& name) {
    const Scenario scenario =
        parse_scenario("[[machine]]\nname = \"mcu\"\nimage = \"" + image + "\"\nboard = \"" +
                           name + "\"\n", here.dir / "test.toml", {images.dir});
    return scenario.machines.at(0).target.value().board.name;
  };
  CHECK(board("mine") == "mine");
  CHECK(board("mine.toml") == "mine");
  CHECK(board("theirs") == "theirs");
  CHECK(board("theirs.toml") == "theirs");
  CHECK(board((images.dir / "theirs.toml").generic_string()) == "theirs");
  CHECK(board("stm32f4_disco") == "stm32f4_disco");
  CHECK_THROWS_WITH_AS(board("nothing"), doctest::Contains(("machine 'mcu': board 'nothing': no board 'nothing' (looked in " +
                                                            here.dir.string() + ", " + images.dir.string()).c_str()),
                       std::runtime_error);
  here.write("broken.toml", "colour = 1\n");
  CHECK_THROWS_WITH_AS(board("broken"), doctest::Contains("broken.toml:1: unknown key 'colour'"), std::runtime_error);
}

TEST_CASE("every shipped board can be built, and nothing misbehaves in reset") {
  int boards = 0;
  for (const auto& entry : fs::directory_iterator(COSTAR_BOARDS_DIR)) {
    if (entry.path().extension() != ".toml") continue;
    ++boards;
    TestBoard board(entry.path().stem().string());
    board.run_ms(1);
    CHECK_FALSE(board.system().stopped());
    CHECK(board.take_traces().empty());
    CHECK(board.core().lines.empty());
  }
  CHECK(boards == 27);
}

TEST_CASE("a misspelt parameter is refused when the board is built") {
  CHECK_THROWS_WITH_AS(TestBoard("stm32f4_disco", [](BoardSpec& b) { part_of(b, "usart2").params["lopback"] = true; }),
                       "usart2: stm32-usart has no parameter 'lopback'", std::invalid_argument);
}

TEST_CASE("a snapshot of a chip restores every peripheral") {
  TestBoard board;
  board.clock({"tim2", "usart2", "gpioa"});
  board.write("tim2.ARR", 1000);
  board.write("tim2.CR1", 1);
  board.run_us(10);
  const std::vector<uint8_t> saved = board.system().save();
  const uint32_t count = board.read("tim2.CNT");
  board.run_us(17);
  board.write("tim2.CR1", 0);
  board.system().restore(saved);
  const bool same = board.system().save() == saved;
  CHECK(same);
  CHECK(board.read("tim2.CNT") == count);
}

TEST_CASE("costar's own boards are found by name") {
  for (const char* name : {"stm32f4_disco", "nucleo_f401re", "nucleo_f411re", "nucleo_f429zi", "nucleo_f446re"}) {
    CHECK(load_board(find_board(name, {})).name == name);
  }
}

TEST_CASE("a board file describes stubs, and what to do about registers without a model") {
  Files files;
  files.write("chip.svd", "<device><peripherals><peripheral><name>CAM</name><baseAddress>0x50050000</baseAddress><registers><register>"
                          "<name>CR</name><addressOffset>0</addressOffset></register></registers></peripheral></peripherals></device>");
  const std::string stub = kChip + R"(
[peripheral.hub]
type = "stub"
base = 0x40020000
size = 0x400
registers = [
  { name = "ID", offset = 0, value = 0x1234, writable = 0 },
  { offset = 8, set = 1, after_us = 50, after_write = "ID" },
]
others = "zero"
)";
  const BoardSpec board = load_board(files.write("stubbed.toml", "svd = \"chip.svd\"\nunmodelled = \"svd\"\n" + stub));
  REQUIRE(board.svd != nullptr);
  CHECK(board.svd->at(0x5005'0000)->full_name() == "CAM.CR");
  CHECK(board.unmodelled == Unmodelled::Svd);
  const auto hub = std::ranges::find(board.peripherals, "hub", &PeripheralSpec::name);
  REQUIRE(hub != board.peripherals.end());
  REQUIRE(hub->registers.size() == 2);
  CHECK(hub->registers[0].value == 0x1234);
  CHECK(hub->registers[0].writable == 0);
  CHECK(hub->registers[1].after == 50'000);
  CHECK(hub->registers[1].after_write == "ID");

  CHECK(files.error("unmodelled = \"maybe\"\n" + kChip).find("unmodelled must be") != std::string::npos);
  CHECK(files.error("svd = \"none.svd\"\n" + kChip).find("none.svd") != std::string::npos);
  CHECK(files.error(kChip + "registers = [{ offset = 0 }]\n").find("registers are for type \"stub\"") != std::string::npos);
  CHECK(files.error(stub + "\n[peripheral.more]\ntype = \"stub\"\nbase = 0x40030000\nsize = 0x400\nregisters = [{ offest = 0 }]\n")
            .find("offest") != std::string::npos);
}
