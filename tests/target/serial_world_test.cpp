// Two boards that are joined by SPI, a UART or I2C: each a Raspberry Pi Pico, a
// NUCLEO-F401RE, or one with the newer parts: a NUCLEO-G071RB, G474RE, F767ZI or
// H743ZI.  The firmware uses them as the Pico SDK does, and polled as ST's HAL does.
// arm/programs/links.c says what it does.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/target/board_file.hpp"
#include "costar/target/system.hpp"
#include "costar/target/target_cpu.hpp"
#include "costar/world.hpp"

using namespace costar;

namespace {

namespace fs = std::filesystem;

enum class Chip : uint8_t { Rp2040, Stm32, G071, G474, F767, H743 };
enum class Link : uint8_t { Spi, Uart, I2c };

struct Setup {
  Link link;
  Chip leads = Chip::Rp2040, follows = Chip::Rp2040;  // the master or sender, and the other
  uint32_t hz = 1'000'000, count = 16;
  bool leader_dma = false, follower_dma = false;
  bool leader_first = true;  // in the world
  Time quantum = 1'000, latency = 0;
  std::optional<int64_t> slave_hz = {};
  bool skips = true;  // loops that wait
  bool beside_spi = false;  // another wire, of SPI, on which nothing happens
};

struct Outcome {
  std::string leader, follower;  // their consoles
  std::string problems;
  Time end = 0;
  std::string history;                      // the whole trace
  std::vector<std::vector<uint8_t>> states;  // of both, at the end
  uint64_t skipped = 0;                     // cycles
};

std::string board_file(Chip chip) {
  switch (chip) {
    case Chip::Rp2040: return COSTAR_BOARDS_DIR "/rpi_pico.toml";
    case Chip::Stm32: return COSTAR_BOARDS_DIR "/nucleo_f401re.toml";
    case Chip::G071: return COSTAR_BOARDS_DIR "/nucleo_g071rb.toml";
    case Chip::G474: return COSTAR_BOARDS_DIR "/nucleo_g474re.toml";
    case Chip::F767: return COSTAR_BOARDS_DIR "/nucleo_f767zi.toml";
    case Chip::H743: return COSTAR_BOARDS_DIR "/nucleo_h743zi.toml";
  }
  return "";
}

const char* image_of(Chip chip) {
  switch (chip) {
    case Chip::Rp2040: return "links-rp2040.elf";
    case Chip::Stm32: return "links-stm32.elf";
    case Chip::G071:
    case Chip::G474: return "links-stm32g.elf";
    case Chip::F767: return "links-stm32f7.elf";
    case Chip::H743: return "links-stm32h7.elf";
  }
  return "";
}

// The firmware of links.c for that chip, with its Config filled in.
fs::path write_firmware(const fs::path& file, Chip chip, const std::array<uint32_t, 5>& config) {
  std::ifstream in(fs::path(ARM_DATA_DIR) / image_of(chip), std::ios::binary);
  std::string image{std::istreambuf_iterator<char>(in), {}};
  const size_t at = image.find("LINK");
  if (at == std::string::npos) throw std::runtime_error("links.c's image has no Config");
  std::memcpy(image.data() + at + 4, config.data(), sizeof config);
  std::ofstream(file, std::ios::binary) << image;
  return file;
}

Outcome run(const Setup& setup) {
  const fs::path folder = fs::temp_directory_path() / std::format("costar-serial-{}", std::random_device{}());
  fs::create_directories(folder);
  // In us.  A Pico's crystal takes one or two ms to start; the STM32s are on their own oscillators.
  const bool has_pico = setup.leads == Chip::Rp2040 || setup.follows == Chip::Rp2040;
  const uint32_t follower_is_ready = has_pico ? 3'000 : 300;
  const auto device = [&](Chip chip) -> std::string {
    const bool pico = chip == Chip::Rp2040;
    switch (setup.link) {
      case Link::Spi: return pico ? "spi0" : "spi1";
      case Link::Uart: return pico ? "uart0" : "usart1";
      case Link::I2c: return pico ? "i2c0" : "i2c1";
    }
    return "";
  };
  World world;
  world.set_quantum(setup.quantum);
  const auto add = [&](Chip chip, bool leads) {
    target::BoardSpec board = target::load_board(board_file(chip));
    for (target::PeripheralSpec& part : board.peripherals) {
      if (part.name == device(chip) && setup.slave_hz && !leads) part.params["slave_hz"] = *setup.slave_hz;
    }
    const uint32_t what = 2 * static_cast<uint32_t>(setup.link) + (leads ? 0 : 1);
    const uint32_t count = setup.count + (setup.link == Link::Uart && !leads ? 1 : 0);  // the break
    const bool dma = leads ? setup.leader_dma : setup.follower_dma;
    world.add_machine(write_firmware(folder / (leads ? "leader.elf" : "follower.elf"), chip,
                                     {what, setup.hz, count, dma ? 1u : 0u, follower_is_ready}),
                      target::TargetSpec{.board = std::move(board)});
  };
  add(setup.leader_first ? setup.leads : setup.follows, setup.leader_first);
  add(setup.leader_first ? setup.follows : setup.leads, !setup.leader_first);
  const uint32_t leader = setup.leader_first ? 0 : 1;
  world.connect({.endpoints = {{leader, device(setup.leads)}, {1 - leader, device(setup.follows)}}, .latency = setup.latency});
  if (setup.beside_spi) world.connect({.endpoints = {{0, "spi1"}, {1, "spi1"}}});
  world.run_until(0);
  std::array<target::System*, 2> systems{};
  for (uint32_t id = 0; id < 2; ++id) {
    systems[id] = dynamic_cast<target::TargetCpu&>(world.machine(id).cpu()).system();
    REQUIRE(systems[id] != nullptr);
    for (size_t core = 0; core < systems[id]->cores(); ++core) systems[id]->core(core).skip_loops(setup.skips);
  }

  Outcome out;
  size_t read = 0;
  while (world.now() < 60'000'000 && !(out.leader.ends_with("done\n") && out.follower.ends_with("done\n"))) {
    world.run_until(world.now() + 200'000);
    const std::vector<TraceRecord>& records = world.trace().records();
    for (; read < records.size(); ++read) {
      const TraceRecord& r = records[read];
      out.history += format(r) + "\n";
      const std::string text = *r.text;
      const bool is_console = text.starts_with("uart1 ") || text.starts_with("usart2 ") || text.starts_with("usart3 ");
      if (r.label == "tx" && is_console) {
        std::string& console = r.machine == leader ? out.leader : out.follower;
        for (size_t at = text.find(' ') + 1; at + 1 < text.size(); at += 3) {
          console += static_cast<char>(std::stoi(text.substr(at, 2), nullptr, 16));
        }
        out.end = r.at;
      } else if (r.label == "warning" || r.label == "unsupported") {
        out.problems += format(r) + "\n";
      }
    }
  }
  for (target::System* system : systems) {
    out.states.push_back(system->save());
    for (size_t core = 0; core < system->cores(); ++core) out.skipped += system->core(core).skipped();
  }
  fs::remove_all(folder);
  return out;
}

std::string from_master(uint32_t i) { return std::format("{:x} ", static_cast<uint8_t>(i * 5 + 1)); }
std::string from_slave(uint32_t i) { return std::format("{:x} ", static_cast<uint8_t>(0xFF - i * 3)); }

void check(const Setup& setup) {
  CAPTURE(static_cast<int>(setup.link));
  CAPTURE(static_cast<int>(setup.leads));
  CAPTURE(static_cast<int>(setup.follows));
  CAPTURE(setup.hz);
  CAPTURE(setup.leader_dma);
  CAPTURE(setup.follower_dma);
  CAPTURE(setup.leader_first);
  CAPTURE(setup.quantum);
  CAPTURE(setup.latency);
  std::string leader, follower;
  switch (setup.link) {
    case Link::Spi:
      for (uint32_t i = 0; i < setup.count; ++i) leader += from_slave(i), follower += from_master(i);
      break;
    case Link::Uart: {
      // The break is one item: on the Pico with BE and FE beside it, on an STM32 with FE.  It is longer
      // than a frame, so LBD comes when that is read already, and is seen with the next byte, a 1.
      const std::string broken = setup.follows == Chip::Rp2040 ? "500 1 " : "200 1001 ";
      const uint32_t half = setup.count / 2;
      for (uint32_t i = 0; i < setup.count; ++i) leader += "0 ";
      for (uint32_t i = 0; i < half; ++i) follower += from_master(i);
      follower += broken;
      for (uint32_t i = 1; i < half; ++i) follower += from_master(i);
      break;
    }
    case Link::I2c:
      // Nobody has the first address; what was written at 1 and up is read from there.  An STM32
      // has the byte after the last in DR by the time that the master wants no more.
      leader = "0 1 1 ";
      follower = std::format("{:x} {:x} 0 ", setup.count + 1, setup.count - (setup.follows == Chip::Rp2040 ? 1 : 0));
      for (uint32_t i = 1; i < setup.count; ++i) leader += from_master(i), follower += from_master(i);
      leader += "0 ";
      break;
  }
  const Outcome out = run(setup);
  CHECK(out.leader == leader + "done\n");
  CHECK(out.follower == follower + "done\n");
  CHECK(out.problems == "");
}

constexpr std::array<std::array<Chip, 2>, 4> kPairs = {
    {{Chip::Rp2040, Chip::Rp2040}, {Chip::Rp2040, Chip::Stm32}, {Chip::Stm32, Chip::Rp2040}, {Chip::Stm32, Chip::Stm32}}};

// With the parts of the newer STM32s.
constexpr std::array<std::array<Chip, 2>, 16> kNewerPairs = {
    {{Chip::G071, Chip::G474}, {Chip::G474, Chip::G071}, {Chip::G071, Chip::Rp2040}, {Chip::Rp2040, Chip::G071},
     {Chip::G474, Chip::Rp2040}, {Chip::Rp2040, Chip::G474}, {Chip::G071, Chip::Stm32}, {Chip::Stm32, Chip::G474},
     {Chip::F767, Chip::Stm32}, {Chip::Stm32, Chip::F767}, {Chip::F767, Chip::Rp2040}, {Chip::Rp2040, Chip::F767},
     {Chip::H743, Chip::G474}, {Chip::G474, Chip::H743}, {Chip::H743, Chip::Rp2040}, {Chip::Rp2040, Chip::H743}}};

}  // namespace

TEST_CASE("two boards: a SPI slave's bytes reach its master, polled and by DMA") {
  for (const auto& [leads, follows] : kPairs) {
    // The STM32 is on its 16 MHz oscillator, and as a slave can have half of that.
    const bool only_picos = leads == Chip::Rp2040 && follows == Chip::Rp2040;
    const uint32_t polled = only_picos ? 2'000'000 : 500'000;
    for (const uint32_t hz : {polled, 8'000'000u}) {
      for (const bool first : {true, false}) {
        const bool dma = hz != polled;
        check({.link = Link::Spi, .leads = leads, .follows = follows, .hz = hz, .leader_dma = dma, .follower_dma = dma,
               .leader_first = first});
      }
    }
  }
}

TEST_CASE("two boards: SPI between two Picos at the fastest clock that a slave can have, at any quantum") {
  for (const Time quantum : {Time{1}, Time{1'000}, Time{1'000'000}}) {
    for (const bool first : {true, false}) {
      for (const bool dma : {false, true}) {
        check({.link = Link::Spi, .hz = 125'000'000 / 12, .count = 64, .leader_dma = dma, .follower_dma = dma,
               .leader_first = first, .quantum = quantum});
      }
    }
  }
  check({.link = Link::Spi, .hz = 125'000'000 / 12, .leader_dma = true, .follower_dma = true, .latency = 100});
  // A slave that is told of another clock than its master's.
  for (const int64_t slave_hz : {100'000, 20'000'000}) check({.link = Link::Spi, .slave_hz = slave_hz});
}

TEST_CASE("two boards: a UART's bytes and its break arrive, each once") {
  for (const auto& [leads, follows] : kPairs) {
    for (const bool first : {true, false}) {
      for (const bool dma : {false, true}) {
        const bool pico_leads = leads == Chip::Rp2040, pico_follows = follows == Chip::Rp2040;
        check({.link = Link::Uart, .leads = leads, .follows = follows, .hz = 115'200, .leader_dma = dma && pico_leads,
               .follower_dma = dma && pico_follows, .leader_first = first});
      }
    }
  }
}

TEST_CASE("two boards: wires with different quanta reach a machine each at its own") {
  // Multiples of 50 ns, and of what is no multiple of that.
  for (const Time quantum : {Time{330}, Time{777}, Time{1'010}}) {
    for (const Link link : {Link::Uart, Link::I2c}) {
      for (const bool first : {true, false}) {
        check({.link = link, .hz = link == Link::Uart ? 115'200u : 400'000u, .leader_first = first, .quantum = quantum,
               .beside_spi = true});
      }
    }
  }
}

TEST_CASE("two boards: an I2C master writes a slave's memory and reads it again") {
  for (const auto& [leads, follows] : kPairs) {
    for (const uint32_t hz : {100'000, 400'000}) {
      for (const bool dma : {false, true}) {
        check({.link = Link::I2c, .leads = leads, .follows = follows, .hz = hz, .leader_dma = dma && leads == Chip::Rp2040,
               .leader_first = !dma});
      }
    }
  }
}

TEST_CASE("two boards: SPI reaches the newer STM32s' parts and comes from them, polled and by DMA") {
  for (const auto& [leads, follows] : kNewerPairs) {
    for (const bool first : {true, false}) {
      for (const bool dma : {false, true}) {
        check({.link = Link::Spi, .leads = leads, .follows = follows, .hz = dma ? 8'000'000u : 500'000u, .leader_dma = dma,
               .follower_dma = dma, .leader_first = first});
      }
    }
  }
}

TEST_CASE("two boards: a UART's bytes and its break reach the newer STM32s' parts and come from them") {
  for (const auto& [leads, follows] : kNewerPairs) {
    for (const bool first : {true, false}) check({.link = Link::Uart, .leads = leads, .follows = follows, .hz = 115'200, .leader_first = first});
  }
}

TEST_CASE("two boards: I2C reaches the newer STM32s' parts and comes from them") {
  for (const auto& [leads, follows] : kNewerPairs) {
    for (const bool first : {true, false}) {
      for (const uint32_t hz : {100'000, 400'000}) {
        check({.link = Link::I2c, .leads = leads, .follows = follows, .hz = hz, .leader_first = first});
      }
    }
  }
}

TEST_CASE("two boards: nothing changes if loops that wait for the other board are skipped") {
  constexpr std::array<std::array<Chip, 2>, 7> kSome = {
      {{Chip::Rp2040, Chip::Rp2040}, {Chip::Rp2040, Chip::Stm32}, {Chip::Stm32, Chip::Rp2040}, {Chip::G474, Chip::Stm32},
       {Chip::G071, Chip::Rp2040}, {Chip::F767, Chip::G474}, {Chip::H743, Chip::Rp2040}}};
  uint64_t skipped = 0;
  for (const auto& [leads, follows] : kSome) {
    for (const Link link : {Link::Spi, Link::Uart, Link::I2c}) {
      for (const Time latency : {0, 700}) {
        CAPTURE(static_cast<int>(leads));
        CAPTURE(static_cast<int>(follows));
        CAPTURE(static_cast<int>(link));
        CAPTURE(latency);
        Setup setup{.link = link, .leads = leads, .follows = follows, .hz = link == Link::Spi ? 500'000u : 100'000u, .latency = latency};
        const Outcome skips = run(setup);
        setup.skips = false;
        const Outcome every_turn = run(setup);
        CHECK(every_turn.skipped == 0);
        skipped += skips.skipped;
        CHECK(skips.end == every_turn.end);
        CHECK((skips.history == every_turn.history));
        CHECK((skips.states == every_turn.states));
      }
    }
  }
  CHECK(skipped > 5'000'000);
}
