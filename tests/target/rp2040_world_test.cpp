// Firmware on both cores of the shipped Raspberry Pi Pico: from its own second
// stage, through costar's ROM.  arm/programs/rp2040_cores.c says what it does.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "costar/cli_firmware.hpp"
#include "costar/saved_state.hpp"
#include "costar/scenario.hpp"
#include "costar/target/board_file.hpp"
#include "costar/target/hooks.hpp"
#include "costar/target/image_file.hpp"
#include "arm/thumb.hpp"
#include "dice.hpp"
#include "translate.hpp"

using namespace costar;
using namespace costar::target;

namespace {

namespace fs = std::filesystem;

struct Listener : Outside {
  void send(Time at, std::string_view device, Frame frame) override {
    if (device == "uart0") console.append(frame.begin(), frame.end());
    events.push_back({at, std::string(device), std::move(frame)});
  }
  void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) override {
    events.push_back({at, std::format("{}.{}={}", device, reg, value), {}});
  }
  void trace(Time at, std::string_view label, uint32_t value, std::string text) override {
    events.push_back({at, std::format("{} {} {}", label, value, text), {}});
    if (label == "warning" || label == "unsupported") problems += text + "\n";
  }
  void log(Time, std::string_view text) override { problems += std::string(text) + "\n"; }

  struct Event {
    Time at;
    std::string what;
    Frame bytes;
    bool operator==(const Event&) const = default;
  };
  std::string console, problems;
  std::vector<Event> events;
};

ElfImage firmware() {
  return with_functions(load_elf(ARM_DATA_DIR "/rp2040_cores.elf"), {0x1000'0100 + 42 * 4});
}

BoardSpec pico(Time quantum = 1000) {
  BoardSpec board = load_board(COSTAR_BOARDS_DIR "/rpi_pico.toml");
  board.quantum = quantum;
  for (PeripheralSpec& part : board.peripherals) {
    if (part.name == "gpio") part.params["jumpers"] = std::string("10:11 11:12");
  }
  return board;
}

constexpr Time kEnd = 120'000'000;

// Runs it to its last line, or to `end`.
void run(System& system, Listener& out, Time slice = 0, Time end = kEnd) {
  while (!system.stopped() && system.now() < end && !out.console.ends_with("done\n")) {
    system.run(slice == 0 ? end : std::min(end, system.now() + slice));
  }
}

const char* const kConsole =
    "started by: 0\n"
    "core 1 answers after restarts: 0\n"
    "from core 1: 1234\n"
    "counted under a spinlock: 3e8\n"
    "counted without: 1\n"
    "core: 1\n"
    "quotients: 2f09\n"
    "alarm: a1\n"
    "on core 1: 1\n"
    "edges: 1\n"
    "bits: 90f1405\n"
    "copied: cc723a9c\n"
    "1.5 + 2.25: 40700000\n"
    "1 / 3: 3eaaaaab\n"
    "sqrt 2: 3fb504f3\n"
    "-2.5 as int: fffffffd\n"
    "sin 1: 3f576aa4\n"
    "exp 1: 402df854\n"
    "1.5 * -2: c0080000\n"
    "wrong bits by PIO: 0\n"
    "sum by the sniffer: b7d8fc1e\n"
    "twice 20, and 1: 29\n"
    "wrong bits in flash: 0\n"
    "started by: 1\n"
    "kept: cafe\n"
    "done\n";

// The firmware as elf2uf2 packs it: 256 bytes in each block, for the RP2040's family.
fs::path write_uf2(const fs::path& file) {
  const ElfImage elf = load_elf(ARM_DATA_DIR "/rp2040_cores.elf");
  std::map<uint32_t, std::array<uint8_t, 256>> pages;
  for (const ElfImage::Segment& segment : elf.segments) {
    uint32_t address = segment.address;
    for (const uint8_t byte : segment.bytes) {
      pages[address & ~0xFFu][address & 0xFF] = byte;
      ++address;
    }
  }
  std::ofstream out(file, std::ios::binary);
  uint32_t number = 0;
  for (const auto& [address, page] : pages) {
    std::array<uint8_t, 512> block{};
    const auto put = [&](size_t at, uint32_t value) { std::memcpy(&block[at], &value, 4); };
    put(0, 0x0a32'4655), put(4, 0x9e5d'5157), put(8, 0x2000), put(12, address), put(16, 256);
    put(20, number++), put(24, static_cast<uint32_t>(pages.size())), put(28, 0xe48b'ff56), put(508, 0x0ab1'6f30);
    std::ranges::copy(page, block.begin() + 32);
    out.write(reinterpret_cast<const char*>(block.data()), 512);
  }
  return file;
}

struct Folder {
  Folder() : path(fs::temp_directory_path() / std::format("costar-rp2040-{}", std::random_device{}())) {
    fs::create_directories(path);
  }
  ~Folder() { fs::remove_all(path); }
  const fs::path path;
};

// A program for each core, in place of the ROM.  The cores are Cortex-M4 here,
// for Code's instructions; clk_sys is that of the ring oscillator.
struct Bare {
  Bare(Time quantum, const Code& first, const Code& second) {
    BoardSpec board = pico(quantum);
    board.aliases.push_back({.base = 0x2100'0000, .target = 0x2000'0000, .size = 0x42000});
    std::erase_if(board.peripherals, [](const PeripheralSpec& part) { return part.type == "rp2040-rom"; });
    board.core.type = "cortex-m4";
    for (CoreSpec& core : board.other_cores) core.type = "cortex-m4";
    ElfImage image;
    image.machine = ElfImage::kArm;
    const auto put = [&](uint32_t address, const Code& code) {
      std::vector<uint8_t> bytes(code.halfwords.size() * 2);
      std::memcpy(bytes.data(), code.halfwords.data(), bytes.size());
      image.segments.push_back({address, bytes, true});
    };
    put(0, Code().raw({0x0000, 0x2004, 0x0101, 0x0000}));  // the stack, and where both start
    Code choose;                                           // 0x400 + 0x400 * CPUID
    choose.set(0, 0xD000'0000).load(0, 0).set(5, 0x401).raw({0x0280, 0x1940, 0x4700});
    put(0x100, choose);
    put(0x400, first);
    put(0x800, second);
    system.emplace(board, image, out);
  }
  void run(Time end, Time slice) {
    while (!system->stopped() && system->now() < end) {
      system->run(slice == 0 ? end : std::min(end, system->now() + slice));
    }
  }
  uint32_t word(uint32_t address) { return system->bus().peek(address, 4).value_or(0xDEAD'0BAD); }

  Listener out;
  std::optional<System> system;
};

constexpr uint32_t kResets = 0x4000'C000, kDma = 0x5000'0000, kCopyWords = 1 | 2 << 2 | 1 << 4 | 1 << 5 | 63 << 15;

Code copy(uint32_t from, uint32_t to, uint32_t count, uint32_t control) {
  return Code().poke(kDma, from).poke(kDma + 4, to).poke(kDma + 8, count).poke(kDma + 12, control);
}

}  // namespace

TEST_CASE("rp2040: two cores through the ROM, the PIO, DMA, flash and a watchdog reset") {
  for (const Time quantum : {Time{1}, Time{1000}}) {
    CAPTURE(quantum);
    Listener out;
    System system(pico(quantum), firmware(), out);
    run(system, out);
    CHECK(system.failure() == "");
    CHECK(out.problems == "");
    CHECK(out.console == kConsole);
  }
}

TEST_CASE("rp2040: the same events in any slices, translated or not") {
  for (const Time quantum : {Time{1}, Time{1000}}) {
    Listener whole;
    System straight(pico(quantum), firmware(), whole);
    run(straight, whole);
    for (const Time slice : {Time{1'003}, Time{77'777}, Time{1'000'000}, Time{5'000'011}}) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Listener out;
      System system(pico(quantum), firmware(), out);
      run(system, out, slice);
      REQUIRE(out.events == whole.events);
    }
    if (!can_translate()) continue;
    TranslatedSystem<Listener> translated(firmware(), pico(quantum));
    run(translated.system, translated.out, 333'333);
    CHECK(translated.out.events == whole.events);
  }
}

TEST_CASE("rp2040: a snapshot at any time goes on in the same way") {
  Listener whole;
  System straight(pico(), firmware(), whole);
  run(straight, whole);
  Listener before;
  System saved(pico(), firmware(), before);
  for (Time at = 700'000; at < straight.now(); at += 2'300'000) {
    CAPTURE(at);
    run(saved, before, 0, at);
    Listener after;
    System restored(pico(), firmware(), after);
    restored.restore(saved.save());
    after.console = before.console;
    run(restored, after);
    after.events.insert(after.events.begin(), before.events.begin(), before.events.end());
    REQUIRE(after.events == whole.events);
  }
}

TEST_CASE("rp2040: its reset pin holds both cores, and then they start again") {
  for (const Time quantum : {Time{1}, Time{1000}}) {
    CAPTURE(quantum);
    const auto play = [&](Time slice) {
      Listener out;
      System system(pico(quantum), firmware(), out);
      const auto until = [&](Time at) {
        while (system.now() < at) system.run(slice == 0 ? at : std::min(at, system.now() + slice));
      };
      until(9'000'123);
      system.hold_in_reset(true);
      const size_t events = out.events.size();
      until(10'000'000);
      CHECK(out.events.size() == events);
      CHECK_FALSE(system.executes());
      system.hold_in_reset(false);
      const size_t before = out.console.size();
      run(system, out, slice);
      CHECK(before > 0);
      CHECK(out.console.substr(before) == kConsole);
      return out.events;
    };
    const std::vector<Listener::Event> whole = play(0);
    CHECK(play(77'777) == whole);
    CHECK(play(1'003) == whole);
  }
}

TEST_CASE("rp2040: wires to other machines hear its pins, and pull its RUN pin") {
  const Folder folder;
  write_uf2(folder.path / "cores.uf2");
  std::ofstream(folder.path / "world.toml") << R"(
name = "wires"
duration_ms = 60
[[machine]]
name = "pico"
image = "cores.uf2"
board = "rpi_pico"
[[machine]]
name = "bench"
devices = [{ name = "gpio", kind = "registers" }]
[[gpio]]
name = "pin"
from = "pico.gpio.12"
to = "bench.gpio.3"
pull = "down"
delay_ns = 100
[[gpio]]
name = "run"
from = "bench.gpio.0"
resets = ["pico"]
pull = "up"
delay_ns = 100
[[input]]
at_us = 100
target = "bench.gpio"
register = 1
value = 1
[[input]]
at_us = 9000
target = "bench.gpio"
register = 1
value = 0
[[input]]
at_us = 9500
target = "bench.gpio"
register = 1
value = 1
)";
  const Scenario scenario = load_scenario(folder.path / "world.toml");
  World world;
  build_world(scenario, world, {});
  world.run_until(60'000'000);
  std::string pins;
  size_t resets = 0;
  for (const TraceRecord& r : world.trace().records()) {
    if (r.label == "pin" && format(r).find("pin=") != std::string::npos) pins += format(r) + "\n";
    resets += r.label == "reset" ? 1 : 0;
  }
  CHECK(resets >= 2);
  CHECK(pins.find("pin=1") != std::string::npos);
}

TEST_CASE("rp2040: a UF2 file runs like the ELF file it was made from") {
  const Folder folder;
  const Firmware uf2 = load_firmware({{.file = write_uf2(folder.path / "cores.uf2")}}, {}, pico());
  Listener from_elf, from_uf2;
  System one(pico(), firmware(), from_elf), other(pico(), uf2.image, from_uf2);
  run(one, from_elf);
  run(other, from_uf2);
  CHECK(from_uf2.console == kConsole);
  CHECK(from_uf2.events == from_elf.events);
}

TEST_CASE("rp2040: a saved state goes on with both cores and the hooks on them") {
  const Folder folder;
  write_uf2(folder.path / "cores.uf2");
  std::ofstream(folder.path / "world.toml") << R"(
name = "two_cores"
duration_ms = 40

[[machine]]
name = "pico"
image = "cores.uf2"
board = "rpi_pico"
log_accesses = ["sio", "uart0"]
)";
  const Scenario scenario = load_scenario(folder.path / "world.toml");
  const auto lines = [](const World& world) {
    std::vector<std::string> all;
    for (const TraceRecord& r : world.trace().records()) all.push_back(format(r));
    return all;
  };
  World whole;
  build_world(scenario, whole, {});
  whole.run_until(40'000'000);
  const std::vector<std::string> expected = lines(whole);
  const auto says = [&](std::string_view text) {
    return std::ranges::any_of(expected, [&](const std::string& line) { return line.find(text) != std::string::npos; });
  };
  CHECK(says("access core1: read sio.CPUID = 0x1"));
  CHECK(says("write uart0.UARTDR = "));
  CHECK(says("core0: "));

  for (const Time at : {Time{1'234'567}, Time{8'000'001}, Time{25'000'000}}) {
    CAPTURE(at);
    World first, second;
    build_world(scenario, first, {});
    first.run_until(at);
    write_state(folder.path / "state.costar", state_of(first, scenario, {}, {}));
    build_world(scenario, second, {});
    go_to_state(second, scenario, read_state(folder.path / "state.costar"));
    second.run_until(40'000'000);
    CHECK(lines(second) == expected);
  }
}

TEST_CASE("rp2040: observers that go in the middle of a run let go of both cores") {
  const Folder folder;
  std::ofstream(folder.path / "world.toml") << "name = \"two_cores\"\nduration_ms = 40\n[[machine]]\nname = \"pico\"\n"
                                               "board = \"rpi_pico\"\nimage = \""
                                            << fs::path(ARM_DATA_DIR "/rp2040_cores.elf").generic_string() << "\"\n";
  const Scenario scenario = load_scenario(folder.path / "world.toml");
  World plain, observed;
  build_world(scenario, plain, {});
  build_world(scenario, observed, {});
  plain.run_until(40'000'000);
  {
    const cli::FirmwareObservers unfinished(scenario, observed, {.coverage = true, .execution_trace = folder.path / "trace.txt"});
    observed.run_until(8'000'000);
  }
  observed.run_until(40'000'000);  // what tells the observers more is for AddressSanitizer to find
  CHECK(observed.trace().records() == plain.trace().records());
}

TEST_CASE("rp2040: firmware's reset comes at the same time in any slices, whatever core 1 does") {
  constexpr uint32_t kPsm = 0x4001'0000, kWatchdog = 0x4005'8000, kCount = kWatchdog + 0xC, kAircr = 0xE000'ED0C;
  enum Core1 { InReset, Asleep, Awake };
  for (const Core1 core1 : {InReset, Asleep, Awake}) {
    for (const bool by_watchdog : {true, false}) {
      // Count the boots where a reset leaves it, and reset: watchdog_reboot(0, 0, 0), or NVIC_SystemReset().
      Code first;
      if (core1 == InReset) first.poke(kPsm + 4, 1u << 16);
      first.poke(kPsm + 8, 0x1'FFFC).nops(300).set(2, kCount).load(3, 2).raw({0x3301}).store(3, 2);
      by_watchdog ? first.poke(kWatchdog, 1u << 31) : first.poke(kAircr, 0x05FA'0004);
      first.stay();
      const Code second = core1 == Asleep ? Code().raw({0xBF30, 0xE7FD}) : Code().stay();
      for (const Time quantum : {Time{1}, Time{1000}}) {
        std::optional<std::vector<uint8_t>> whole;
        std::vector<Listener::Event> events;
        for (const Time slice : {Time{0}, Time{1'000'000}, Time{77'777}, Time{100}}) {
          CAPTURE(static_cast<int>(core1));
          CAPTURE(by_watchdog);
          CAPTURE(quantum);
          CAPTURE(slice);
          Bare chip(quantum, first, second);
          chip.run(3'000'000, slice);
          CHECK(chip.system->failure() == "");
          CHECK(chip.word(kCount) > 40);
          CHECK(chip.word(kCount) < 80);
          const std::vector<uint8_t> state = chip.system->save();
          if (!whole) whole = state, events = chip.out.events;
          CHECK((state == *whole));
          CHECK((chip.out.events == events));
        }
      }
    }
  }
}

TEST_CASE("rp2040: core 0 frees the spinlocks and starts core 1 anew through PSM, in any slices") {
  constexpr uint32_t kPsm = 0x4001'0000, kSio = 0xD000'0000, kLock = kSio + 0x17C, kResult = 0x2001'0000,
      kStarts = 0x2002'0000;
  // Core 0 takes spinlock 31, and then finds it taken; after embassy-rp's sequence it is free.
  const Code first = Code().nops(300).set(2, kLock).set(4, kResult).load(3, 2).load(3, 2).store(3, 4)
                         .poke(kPsm, 1u << 15).poke(kPsm + 4, 1u << 14 | 1u << 16).poke(kPsm + 4, 0).poke(kPsm, 0)
                         .load(3, 2).store(3, 4, 4).set(3, 1).store(3, 4, 8).stay();
  const Code second = Code().set(2, kStarts).load(3, 2).raw({0x3301}).store(3, 2).stay();
  for (const Time quantum : {Time{1}, Time{1000}}) {
    std::optional<std::vector<uint8_t>> whole;
    for (const Time slice : {Time{0}, Time{1'000}, Time{777}, Time{100}}) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Bare chip(quantum, first, second);
      chip.run(1'000'000, slice);
      CHECK(chip.system->failure() == "");
      CHECK(chip.out.problems == "");
      CHECK(chip.word(kResult) == 0);
      CHECK(chip.word(kResult + 4) == 1u << 31);
      CHECK(chip.word(kResult + 8) == 1);
      CHECK(chip.word(kStarts) == 2);
      const std::vector<uint8_t> state = chip.system->save();
      if (!whole) whole = state;
      CHECK((state == *whole));
    }
  }
}

TEST_CASE("rp2040: an awake core cannot retake a spinlock while PSM resets it") {
  constexpr uint32_t kPsm = 0x4001'0000, kLock = 0xD000'017C, kResult = 0x2001'0000, kStarts = 0x2002'0000;
  // On its first boot core 1 keeps trying to take the lock. On its second it just counts the boot.
  const Code second = Code().set(2, kStarts).load(3, 2).raw({0x3301}).store(3, 2).set(2, kLock)
                          .raw({0x2B01, 0xD000, 0xE7FE}).load(3, 2).raw({0xE7FD});
  for (unsigned shift = 0; shift < 12; ++shift) {
    CAPTURE(shift);
    const Code first = Code().nops(300 + shift).set(2, kLock).set(4, kResult)
                           .poke(kPsm, 1u << 15).poke(kPsm + 4, 1u << 14 | 1u << 16).poke(kPsm + 4, 0).poke(kPsm, 0)
                           .nops(40).load(3, 2).store(3, 4, 4).stay();
    for (const Time slice : {Time{0}, Time{777}}) {
      CAPTURE(slice);
      Bare chip(1'000, first, second);
      chip.run(1'000'000, slice);
      CHECK(chip.system->failure() == "");
      CHECK(chip.word(kResult + 4) == 1u << 31);
      CHECK(chip.word(kStarts) == 2);
    }
  }
}

TEST_CASE("rp2040 dma: a ring waits for the page it really goes to while a core is ahead with that") {
  constexpr uint32_t kRing = 0x2000'0000, kRom = 0x100;
  // Two words, to the ring's last and then to its first, where the second core stores all the time.  They
  // come from memory that nobody writes, or the first would wait for that, and both for the next epoch.
  const Code first = Code().poke(kResets, 0).nops(300)
                         .then(copy(kRom, kRing + 0x7FC, 2, kCopyWords | 11 << 6 | 1 << 10)).stay();
  const Code second = Code().set(2, kRing).raw({0x6053, 0x6053, 0x6053, 0xE7FB});
  for (const Time quantum : {Time{1}, Time{1000}, Time{5000}, Time{20'000}, Time{100'000}}) {
    std::optional<std::vector<uint8_t>> whole;
    for (const Time slice : {Time{0}, Time{777}, Time{10'007}}) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Bare chip(quantum, first, second);
      chip.run(1'000'000, slice);
      CHECK(chip.system->failure() == "");
      CHECK(chip.out.problems == "");
      CHECK(chip.word(kRing) != 0);
      CHECK(chip.word(kRing) == chip.word(kRom + 4));
      const std::vector<uint8_t> state = chip.system->save();
      if (!whole) whole = state;
      CHECK(state == *whole);
    }
  }
}

TEST_CASE("rp2040 dma: a core's store between two items of a copy is copied") {
  constexpr uint32_t kFrom = 0x2001'0000, kTo = 0x2002'0000;
  // A store some 40 cycles into the copy: before item 60, and after item 10.
  const Code first = Code().poke(kResets, 0).set(6, 0xAABB'CCDD).set(7, kFrom).nops(300)
                         .then(copy(kFrom, kTo, 128, kCopyWords)).nops(36)
                         .raw({0x633E, 0x62BE})     // str r6, [r7, #48]; str r6, [r7, #40]
                         .raw({0xF8C7, 0x60F0}).stay();  // str.w r6, [r7, #240]
  const Code second = Code().set(2, 0x2003'0000).raw({0x6053, 0xE7FD});
  for (const Time quantum : {Time{1}, Time{1000}, Time{100'000}}) {
    for (const Time slice : {Time{0}, Time{777}}) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Bare chip(quantum, first, second);
      chip.run(1'000'000, slice);
      CHECK(chip.out.problems == "");
      CHECK(chip.word(kFrom + 240) == 0xAABB'CCDD);
      CHECK(chip.word(kTo + 240) == 0xAABB'CCDD);
      CHECK(chip.word(kTo + 40) == 0);
    }
  }
}

TEST_CASE("rp2040 dma: a ring at the end of USB's memory waits for a core that is ahead with that") {
  constexpr uint32_t kUsb = 0x5010'0000, kRom = 0x100;
  const Code first = Code().poke(kResets, 0).nops(300)
                         .then(copy(kRom, kUsb + 0x7FC, 2, kCopyWords | 11 << 6 | 1 << 10)).stay();
  const Code second = Code().set(2, kUsb).raw({0x6053, 0x6053, 0x6053, 0xE7FB});
  for (const Time quantum : {Time{1}, Time{1000}, Time{20'000}}) {
    CAPTURE(quantum);
    Bare chip(quantum, first, second);
    chip.run(1'000'000, 0);
    CHECK(chip.system->failure() == "");
    CHECK(chip.out.problems == "");
    CHECK(chip.word(kUsb) != 0);
    CHECK(chip.word(kUsb) == chip.word(kRom + 4));
  }
}

namespace {

// Random channels that a core starts, while the other one loads and stores where they read and
// write, for some time or for ever: in SRAM, through the pages that are there twice, and in USB's
// memory.  Only when both cores sleep are items moved before their time.
struct Peers : private Dice {
  explicit Peers(unsigned seed) : Dice(seed) {
    first.poke(kResets, 0).poke(kDma + 0x420, 1 << 16 | (2 + below(9)));  // TIMER0
    const uint32_t channels = 1 + below(4);
    for (uint32_t n = 0; n < channels; ++n) {
      const uint32_t from = below(5) == 0 ? 0x100 : place(), to = place(), count = 1 + below(250);
      static constexpr std::array<uint32_t, 4> kRequests = {63, 63, 63, 59};
      const auto [high, size, moves, rings] = draw(2, 3, 8, 2);
      uint32_t control = 1 | high << 1 | size << 2 | std::min(moves, 3u) << 4;
      if (rings == 0) {
        const auto [length, writes] = draw(10, 2);
        control |= (2 + length) << 6 | writes << 10;
      }
      const auto [next, request, swaps] = draw(4, 4, 4);
      control |= next << 11 | kRequests[request] << 15 | (swaps == 0 ? 1u << 22 : 0);
      first.poke(kDma + 0x40 * n, from).poke(kDma + 0x40 * n + 4, to).poke(kDma + 0x40 * n + 8, count);
      first.poke(kDma + 0x40 * n + 12, control).nops(below(20));
    }
    const auto [first_stays, turns] = draw(4, 60);
    first_stays == 0 ? first.stay() : first.then(sleep());
    const uint32_t base = place() & ~0x7Fu, other = 0x2001'0C00 + 0x80 * below(16);  // of two pages
    second.set(2, base).set(4, other).set(3, 0x0101'0101).set(6, 1 + turns % 20).nops(below(60));
    const unsigned length = 2 + below(8);
    for (unsigned i = 0; i < length; ++i) {
      const unsigned rn = 2 + 2 * below(2), offset = 4 * below(32);
      if (below(3) == 0) {
        second.load(5, rn, offset);
      } else {
        second.store(3 + 2 * below(2), rn, offset);
      }
    }
    second.raw({0x3301});  // adds r3, #1
    if (turns < 20) {
      second.back(length + 1);
    } else {
      second.raw({0x3E01, static_cast<uint16_t>(0xD100 | (0x100 - (length + 4)))});  // subs r6, #1; bne
      second.then(sleep());
    }
  }

  struct Result {
    std::vector<uint8_t> state;
    std::vector<Listener::Event> events;
    bool operator==(const Result&) const = default;
  };
  Result play(Time quantum, Time slice, Time snapshot_at = 0) const {
    auto chip = std::make_unique<Bare>(quantum, first, second);
    std::vector<Listener::Event> events;
    if (snapshot_at != 0) {
      chip->run(snapshot_at, slice);
      const std::vector<uint8_t> saved = chip->system->save();
      events = chip->out.events;
      chip = std::make_unique<Bare>(quantum, first, second);
      chip->system->restore(saved);
    }
    chip->run(kEnd, slice);
    CHECK(chip->system->failure() == "");
    std::ranges::copy(chip->out.events, std::back_inserter(events));
    return {chip->system->save(), std::move(events)};
  }
  static constexpr Time kEnd = 150'000;

 private:
  static Code sleep() { return Code().raw({0xBF30, 0xE7FD}); }  // wfi; b .-2
  uint32_t place() {
    const uint32_t offset = below(0x200);
    switch (below(5)) {
      case 0: return 0x5010'0F00 + below(0x100);  // USB's memory, up to its end
      case 1: return 0x5010'0000 + offset;
      case 2: return 0x2001'0E80 + offset;  // over a page's end
      case 3: return 0x2101'0E80 + offset;  // the same once more
      default: return 0x2001'0000 + offset;
    }
  }

  Code first, second;
};

}  // namespace

TEST_CASE("rp2040 dma: random channels on pages that a core uses do the same in any slices") {
  for (unsigned seed = 126; seed < 136; ++seed) {  // 133 fails if a copy doesn't wait for a core that is ahead
    const Peers peers(seed);
    for (const Time quantum : {Time{1}, Time{1000}, Time{20'000}}) {
      CAPTURE(seed);
      CAPTURE(quantum);
      const Peers::Result expected = peers.play(quantum, 150);  // less than a cycle
      CHECK((peers.play(quantum, 0) == expected));
      CHECK((peers.play(quantum, 3'333) == expected));
      CHECK((peers.play(quantum, 0, 1 + seed * 7'919 % (Peers::kEnd - 1)) == expected));
    }
  }
}

TEST_CASE("rp2040 dma: hooks are told of each item that goes to a part, and not of what goes to memory") {
  constexpr uint32_t kRom = 0x100, kTo = 0x2002'0000, kScratch = 0x4005'800C;
  // Copies to memory and to the watchdog's scratch registers.  The second core reads the last word once it is there.
  const Code first = Code().poke(kResets, 0).nops(300).then(copy(kRom, kTo, 8, kCopyWords)).nops(20)
                         .then(copy(kRom, kScratch, 4, kCopyWords)).stay();
  const Code second = Code().set(2, kTo + 28).nops(3000).load(3, 2).stay();
  const Firmware none;
  for (const Time quantum : {Time{1}, Time{1000}, Time{100'000}}) {
    for (const Time slice : {Time{0}, Time{777}}) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Bare chip(quantum, first, second);
      const BoardSpec board = pico(quantum);
      std::vector<std::string> said;
      Hooks hooks(none, board, [&](Time, std::string_view, uint32_t, std::string text) { said.push_back(std::move(text)); });
      hooks.add({.on = Hook::On::Access, .what = {"watchdog"}});
      hooks.add({.on = Hook::On::Watch, .what = {std::format("0x{:x}", kTo)}, .size = 32});
      hooks.attach(*chip.system);
      chip.run(1'000'000, slice);
      hooks.detach();
      CHECK(chip.word(kTo) == chip.word(kRom));
      CAPTURE(said);
      REQUIRE(said.size() == 5);
      std::vector<std::string> moved, read;
      for (const std::string& text : said) (text.ends_with(", by DMA") ? moved : read).push_back(text);
      REQUIRE(moved.size() == 4);
      for (uint32_t i = 0; i < 4; ++i) {
        CHECK(moved[i].starts_with(std::format("write watchdog.SCRATCH{} = 0x{:x}", i, chip.word(kRom + 4 * i))));
      }
      CHECK(read.at(0).find(std::format("read 0x{:x} = 0x{:x}", kTo + 28, chip.word(kRom + 28))) != std::string::npos);
    }
  }
}
