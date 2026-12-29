// Chips with several cores: who sees what of the others, and when.  Whatever
// slices a system is run in, the result has to be the same to the last bit.

#include <doctest/doctest.h>

#include <array>
#include <format>
#include <functional>
#include <random>
#include <sstream>

#include "arm/thumb.hpp"
#include "costar/target/board_file.hpp"
#include "costar/target/coverage.hpp"
#include "costar/target/history.hpp"
#include "costar/target/hooks.hpp"
#include "costar/target/profile.hpp"
#include "gdb_script.hpp"
#include "riscv_program.hpp"
#include "translate.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kRam = 0x2000'0000, kCell = kRam + 0x8000, kIser = 0xE000'E100;
constexpr uint32_t kReleases = 0x4001'0000;  // write a core's number to start it, | 0x100 to hold it
constexpr uint32_t kSignals = 0x4001'0004;   // write core << 8 | line << 1 | level
constexpr uint32_t kBusy = 0x4001'0008;      // whether the Flasher is
constexpr uint32_t kSends = 0x4001'000C;     // write to send a frame
constexpr uint32_t kShows = 0x4001'0010;     // write the address of what is to be seen at kWindow
constexpr uint32_t kMoves = 0x4001'0014;     // write how often a DMA controller reports, in ns
constexpr uint32_t kWindow = 0x1000'0000, kFlashWord = 0x8000;

// A flash controller: what is stored to its part of the read-only memory is there after 5 ns.
class Flasher final : public Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t, unsigned) override { return 0; }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    if (!times.empty()) in_order &= times.back() <= chip_.now();
    times.push_back(chip_.now());
    const std::array<uint8_t, 4> bytes{static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
                                       static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 24)};
    const std::optional<Time> seen = chip_.program(kFlashWord + offset, bytes);
    busy_until_ = std::max(chip_.now() + 5, seen.value_or(0));
    std::array<uint8_t, 4> now{};
    in_order &= chip_.dma_read(kFlashWord + offset, now) && now == bytes;
  }
  bool busy() const { return chip_.now() < busy_until_; }
  void reset() override {}
  void state(StateIo& io) override { io(busy_until_); }

  std::vector<Time> times;
  bool in_order = true;

 private:
  Time busy_until_ = 0;
};

// What a chip's power manager, mailbox and address decoder do for its cores.
class Control final : public Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t offset, unsigned width) override { return peek(offset, width).value_or(0); }
  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override {
    if (offset == 0) return chip_.core_index();
    return offset == 8 && dynamic_cast<Flasher*>(chip_.find("flasher"))->busy() ? 1 : 0;
  }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    switch (kReleases + offset) {
      case kReleases: return chip_.hold_in_reset(value & 0xFF, (value & 0x100) != 0);
      case kSends: return chip_.send("control", {});
      case kShows: return chip_.map_alias(kWindow, value, 0x400);
      case kMoves:
        period_ = value;
        return chip_.schedule(*this, chip_.now() + period_);
      default: chip_.set_irq_of(value >> 8, value >> 1 & 0x7F, (value & 1) != 0);
    }
  }
  void on_time() override {
    chip_.schedule(*this, chip_.now() + period_);
    chip_.dma_write(Probe::kReport, std::array<uint8_t, 4>{static_cast<uint8_t>(++moved_)});
  }
  void reset() override { period_ = moved_ = 0; }
  void state(StateIo& io) override { io(period_, moved_); }

 private:
  uint32_t period_ = 0, moved_ = 0;
};

// Registers that a core has for itself, and that count the accesses to them.
class Own final : public Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t, unsigned) override { return ++accesses; }
  void write(uint32_t, uint32_t, unsigned) override { ++accesses; }
  bool is_private(uint32_t) const override { return true; }
  void reset() override {}
  void state(StateIo& io) override { io(accesses); }

  uint32_t accesses = 0;
};

constexpr uint32_t kStatus = 0x4004'0000;    // registers that loops wait for: see Status::value()
class Status final : public Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t offset, unsigned) override { return value(offset); }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    if (offset == 4) latch_ = value & 3;
    if (offset == 8) own_[chip_.core_index()] = value & 3;
  }
  std::optional<Steady> steady(uint32_t offset, unsigned) const override {
    const Time phase_ends = (chip_.now() / kPhase + 1) * kPhase;
    return Steady{value(offset), offset == 0 ? phase_ends : kNever};
  }
  bool is_private(uint32_t offset) const override { return offset == 8; }
  void reset() override {}
  void state(StateIo& io) override { io(latch_, own_); }

 private:
  static constexpr Time kPhase = 2500;
  uint32_t value(uint32_t offset) const {
    switch (offset) {
      case 0: return static_cast<uint32_t>(chip_.now() / kPhase % 4);
      case 4: return latch_;                    // what any core wrote last
      case 8: return own_[chip_.core_index()];  // what this one did
      case 12: return chip_.core_index() ^ latch_;
      default: return 0;
    }
  }

  uint32_t latch_ = 0;
  std::array<uint32_t, 2> own_{};
};

// Power control whose own registers have no clock while the chip sleeps deeply, and that ends
// such a sleep by an interrupt, line 9, some time after the first word was written.
class PowerControl final : public Peripheral {
 public:
  static constexpr uint32_t kBase = 0x4002'0000, kStore = kBase + 4;
  PowerControl(Chip& chip, std::string name, unsigned sleeper) : Peripheral(chip, std::move(name)), sleeper_(sleeper) {}
  uint32_t read(uint32_t, unsigned) override { return stored; }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    if (stopped_) return;
    if (offset == 0) chip_.schedule(*this, chip_.now() + value); else stored += value;
  }
  void on_time() override { chip_.set_irq_of(sleeper_, 9, true); }
  void core_sleeps(bool deeply) override {
    stopped_ = deeply;
    ++changes;
  }
  void reset() override { stopped_ = false; }
  void state(StateIo& io) override { io(stopped_, stored); }

  unsigned changes = 0;
  uint32_t stored = 0;

 private:
  const unsigned sleeper_;
  bool stopped_ = false;
};

// Two Cortex-M cores at 1 GHz with the same memory.  The first starts from the
// vectors at 0, the second from those at 0x800, once it is let.  A third one, if
// there is one, starts with the first, from those at 0xC00.
struct Pair {
  explicit Pair(Time quantum, const std::string& second = "m4") : quantum(quantum), second(second) {
    for (std::vector<uint32_t>& table : vectors) table.resize(64, 0);
    vectors[0][0] = kRam + 0x2000, vectors[1][0] = kRam + 0x3000, vectors[2][0] = kRam + 0x4000;
  }
  Pair& at(unsigned core, unsigned exception, const Code& code) {
    vectors[core][exception] = next | 1;
    image.segments.push_back({next, bytes_of(code.halfwords), true});
    image.symbols.push_back({"code", next, 0, ElfImage::Symbol::Kind::Function});
    next += static_cast<uint32_t>(code.halfwords.size() * 2 + 0x3F) & ~0x3Fu;
    return *this;
  }
  System& start(uint64_t second_hz = 1'000'000'000) { return start(second_hz, console); }
  System& start(uint64_t second_hz, Outside& outside) {
    BoardSpec board{.name = "pair", .core = {.type = "cortex-m4", .hz = 1'000'000'000, .name = "first"},
                    .memories = {{"code", 0, 0x1'0000, false}, {"ram", kRam, 0x1'0000, true}}};
    board.aliases = {{.base = kWindow, .target = kCell & ~0x3FFu, .size = 0x400}};
    board.other_cores = {{.type = "cortex-" + second, .hz = second_hz, .params = {{"vtor", int64_t{second_starts}}},
                          .name = "second", .held_in_reset = true}};
    if (third) board.other_cores.push_back({.type = "cortex-m4", .hz = 1'000'000'000, .params = {{"vtor", int64_t{0xC00}}}, .name = "third"});
    if (single) board.other_cores.clear();
    board.quantum = quantum;
    board.peripherals = {{.type = "probe", .name = "probe", .base = Probe::kBase, .size = 0x400},
                         {.type = "control", .name = "control", .base = kReleases, .size = 0x400},
                         {.type = "flasher", .name = "flasher", .base = kFlashWord, .size = 0x400},
                         {.type = "own", .name = "own", .base = kRam - 0x400, .size = 0x400},
                         {.type = "status", .name = "status", .base = kStatus, .size = 0x400}};
    if (sleeper) board.peripherals.push_back({.type = "power", .name = "power", .base = PowerControl::kBase, .size = 0x400});
    types = catalog();
    types.peripherals["power"] = [this](Chip& chip, const PeripheralSpec& spec) {
      return std::make_unique<PowerControl>(chip, spec.name, *sleeper);
    };
    types.peripherals["probe"] = [](Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Probe>(chip, spec.name); };
    types.peripherals["control"] = [](Chip& chip, const PeripheralSpec& spec) {
      return std::make_unique<Control>(chip, spec.name);
    };
    types.peripherals["flasher"] = [](Chip& chip, const PeripheralSpec& spec) {
      return std::make_unique<Flasher>(chip, spec.name);
    };
    types.peripherals["own"] = [](Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Own>(chip, spec.name); };
    types.peripherals["status"] = [](Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Status>(chip, spec.name); };
    image.machine = ElfImage::kArm;
    image.segments.push_back({0, bytes_of(vectors[0]), false});
    image.segments.push_back({0x800, bytes_of(vectors[1]), false});
    if (third) image.segments.push_back({0xC00, bytes_of(vectors[2]), false});
    system.emplace(board, image, outside, 0, types);
    return *system;
  }
  void run(Time end, Time slice = 0) {
    while (!system->stopped() && system->now() < end) {
      system->run(slice == 0 ? end : std::min(end, system->now() + slice));
    }
  }
  const std::vector<Probe::Report>& reports() { return dynamic_cast<Probe*>(system->find("probe"))->reports; }
  uint32_t word(uint32_t address) { return system->bus().peek(address, 4).value_or(0xDEAD'0BAD); }

  template <class T>
  static std::vector<uint8_t> bytes_of(const std::vector<T>& items) {
    std::vector<uint8_t> bytes(items.size() * sizeof(T));
    std::memcpy(bytes.data(), items.data(), bytes.size());
    return bytes;
  }

  Time quantum;
  std::string second;
  bool single = false;  // without the second
  std::optional<unsigned> sleeper = {};  // the core that PowerControl wakes; without it there is none
  bool third = false;
  uint32_t second_starts = 0x800;  // where its vectors are
  std::vector<uint32_t> vectors[3];
  uint32_t next = 0x1000;
  ElfImage image;
  Catalog types;
  Console console;
  std::optional<System> system;
};

// Add 1 to the word at kCell `times` times, with LDREX and STREX.
Code count_up(uint32_t times) {
  Code code;
  code.set(2, kCell).set(3, times);
  code.raw({0xE852, 0x0F00});          // ldrex r0, [r2]
  code.raw({0x3001});                  // adds r0, #1
  code.raw({0xE842, 0x0100});          // strex r1, r0, [r2]
  code.raw({0x2900, 0xD1F8});          // cmp r1, #0; bne
  code.raw({0x3B01, 0xD1F6});          // subs r3, #1; bne
  return code;
}

// The first report that differs ("" if none does).
std::string report_difference(const std::vector<Probe::Report>& a, const std::vector<Probe::Report>& b) {
  for (size_t n = 0; n < std::max(a.size(), b.size()); ++n) {
    const Probe::Report none{}, x = n < a.size() ? a[n] : none, y = n < b.size() ? b[n] : none;
    if (x != y) return std::format("report {}: {:#x} at {} and {:#x} at {}", n, x.value, x.at, y.value, y.at);
  }
  return "";
}

constexpr Time kQuanta[] = {1, 64, 1000};
constexpr Time kSlices[] = {0, 1, 7, 333};

}  // namespace

TEST_CASE("cores: one that is held in reset runs once another lets it, and stops when it is held again") {
  for (const Time quantum : kQuanta) {
    CAPTURE(quantum);
    Pair pair(quantum);
    pair.at(0, 1, Code().nops(20).poke(kReleases, 1).nops(4000).poke(kReleases, 0x101).stay());
    pair.at(1, 1, Code().set(2, kReleases).load(3, 2).set(2, Probe::kReport).store(3, 2).raw({0x3301, 0xE7FC}));
    System& system = pair.start();
    CHECK(system.in_reset(1));
    pair.run(10'000);
    REQUIRE(pair.reports().size() > 1000);
    CHECK(pair.reports().front().value == 1);         // it knows which one it is
    CHECK(pair.reports().front().at == 24 + 5);       // let go at 24; its sixth instruction reports
    CHECK(pair.reports().back().at < 24 + 4005 + quantum + 1);
    CHECK(system.in_reset(1));
  }
}

TEST_CASE("cores: one starts from vectors that another has just written, while a third runs") {
  constexpr uint32_t kVectors = kRam + 0x6000;
  for (const Time quantum : kQuanta) {
    std::vector<Probe::Report> whole;
    for (const Time slice : kSlices) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Pair pair(quantum);
      pair.third = true;
      pair.second_starts = kVectors;
      pair.at(1, 1, Code().poke(Probe::kReport, 7).stay()).at(2, 1, Code().stay());
      // Then in reset, and out of it at once; and once more, but it is held again before it has done anything.
      pair.at(0, 1, Code().poke(kVectors, kRam + 0x3000).poke(kVectors + 4, pair.vectors[1][1]).poke(kReleases, 1).nops(2500)
                        .poke(kReleases, 0x101).poke(kReleases, 1).nops(1100)
                        .set(4, kReleases).set(5, 1).set(6, 0x101).store(6, 4).nops(1100).store(5, 4).store(6, 4).stay());
      System& system = pair.start();
      pair.run(9000, slice);
      CHECK_MESSAGE(!system.stopped(), system.failure());
      REQUIRE(pair.reports().size() == 2);
      const Time first = 14, second = 15 + 2500 + 9;  // when it is let go
      const auto starts = [&](Time let) { return quantum == 1 ? let : (let / quantum + 1) * quantum; };
      CHECK(pair.reports()[0].at == starts(first) + 4);
      CHECK(pair.reports()[1].at == starts(second) + 4);
      CHECK(system.in_reset(1));
      if (whole.empty()) whole = pair.reports();
      CHECK(report_difference(whole, pair.reports()) == "");
    }
  }
}

TEST_CASE("cores: exclusive accesses to the same word lose nothing, in any slices") {
  for (const Time quantum : kQuanta) {
    std::optional<std::vector<uint8_t>> whole;
    for (const Time slice : kSlices) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Pair pair(quantum);
      pair.at(0, 1, Code().poke(kReleases, 1).then(count_up(500)).stay()).at(1, 1, count_up(700).stay());
      System& system = pair.start();
      pair.run(200'000, slice);
      CHECK(pair.word(kCell) == 1200);
      const std::vector<uint8_t> state = system.save();
      if (!whole) whole = state;
      CHECK(difference(*whole, state) == "");
    }
  }
}

TEST_CASE("cores: SEV wakes the other core's WFE, and WFE before it doesn't miss it") {
  for (const Time quantum : kQuanta) {
    CAPTURE(quantum);
    Pair pair(quantum);
    pair.at(0, 1, Code().poke(kReleases, 1).nops(300).set(2, Probe::kReport).set(3, 1).store(3, 2).raw({0xBF40}).stay());
    pair.at(1, 1, Code().raw({0xBF20, 0xBF20}).set(2, Probe::kReport).set(3, 2).store(3, 2).raw({0xBF20}).store(3, 2).stay());
    pair.start();
    pair.run(5000);
    // Coming out of reset leaves no event, so the first WFE sleeps until the SEV right after the report.
    REQUIRE(pair.reports().size() >= 1);
    CHECK(pair.reports()[0] == Probe::Report{4 + 1 + 300 + 4, 1});
    CHECK(pair.reports().size() == 1);
    CHECK(pair.system->core(1).idle_cycles() == UINT64_MAX);
  }
}

TEST_CASE("cores: an interrupt goes to the cores it is routed to, a sleeping one at once") {
  for (const Time quantum : kQuanta) {
    CAPTURE(quantum);
    Pair pair(quantum);
    const Code report = Code().set(2, kReleases).load(3, 2).set(2, Probe::kReport).store(3, 2)
                            .poke(Probe::kLower, 5).poke(kSignals, 1 << 8 | 6 << 1).give_back();
    pair.at(0, 1, Code().poke(kReleases, 1).nops(500).poke(kSignals, 1 << 8 | 6 << 1 | 1).nops(3000)
                      .poke(Probe::kRaise, 5).stay());
    pair.at(0, 16 + 5, report).at(1, 16 + 5, report).at(1, 16 + 6, report);
    pair.at(1, 1, Code().poke(kIser, 3 << 5).wait_for_interrupt().back(1));
    pair.start();
    pair.run(20'000);
    REQUIRE(pair.reports().size() == 2);  // the first core hasn't enabled its line 5
    CHECK(pair.reports()[0] == Probe::Report{4 + 1 + 500 + 4 + 5, 1});
    CHECK(pair.reports()[1] == Probe::Report{4 + 1 + 500 + 5 + 3000 + 4 + 5, 1});
  }
}

TEST_CASE("cores: with different clocks each keeps its own time") {
  Pair pair(1);
  pair.at(0, 1, Code().poke(kReleases, 1).nops(1000).set(2, Probe::kReport).set(3, 1).store(3, 2).stay());
  pair.at(1, 1, Code().nops(1000).set(2, Probe::kReport).set(3, 2).store(3, 2).stay());
  pair.start(/*second_hz=*/250'000'000);
  pair.run(20'000);
  CHECK(report_difference(pair.reports(), {{5 + 1000 + 4, 1}, {4 + 4 * (1000 + 4), 2}}) == "");
}

TEST_CASE("cores: code that one core changes is seen by the other, once it has been told") {
  // The second core calls a function in RAM again and again; the first replaces its instruction and sets a flag.
  constexpr uint32_t kFunction = kRam + 0x4000, kFlag = kCell + 0x400;
  constexpr uint32_t kReturnOne = 0x4770'2001, kReturnTwo = 0x4770'2002;
  for (const Time quantum : kQuanta) {
    for (const Time slice : kSlices) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Pair pair(quantum);
      pair.at(0, 1, Code().poke(kFunction, kReturnOne).poke(kReleases, 1).nops(800)
                        .poke(kFunction, kReturnTwo).poke(kFlag, 1).stay());
      pair.at(1, 1, Code().set(4, kFunction | 1).set(5, kFlag).set(6, Probe::kReport)
                        .raw({0x682F})              // ldr r7, [r5]
                        .raw({0x47A0})              // blx r4
                        .raw({0x2F00, 0xD0FB})      // cmp r7, #0; beq
                        .store(0, 6).stay());
      pair.start();
      pair.run(20'000, slice);
      REQUIRE(pair.reports().size() == 1);
      CHECK(pair.reports()[0].value == 2);
    }
  }
}

// ── Random programs ───────────────────────────────────────────────────

namespace {

// Loads and stores on memory that both cores use, on their own, and on
// peripherals; exclusives; events; now and then a request to the other core.
Code random_program(unsigned seed, unsigned core) {
  std::mt19937 random(seed * 2 + core);
  const auto pick = [&](unsigned below) { return static_cast<unsigned>(random() % below); };
  Code code;
  if (core == 0) code.poke(kReleases, 1);
  code.poke(kIser, 1u << 7);
  code.set(4, kCell).set(5, kRam + 0x5000 + 0x1000 * core).set(6, Probe::kReport).set(7, 60);
  const size_t loop = code.halfwords.size();
  for (unsigned n = 0; n < 120; ++n) {
    const unsigned value = pick(4), offset = 4 * pick(16);
    switch (pick(14)) {
      case 0: code.load(value, 4, offset); break;
      case 1: code.store(value, 4, offset); break;
      case 2:
      case 3: code.load(value, 5, offset); break;
      case 4:
      case 5: code.store(value, 5, offset); break;
      case 6: code.raw({static_cast<uint16_t>(0x1840 | pick(4) << 6 | value << 3 | pick(4))}); break;  // adds
      case 7: code.raw({static_cast<uint16_t>(0x3001 | value << 8)}); break;
      case 8: code.store(value, 6); break;
      case 9: code.raw({0xE854, static_cast<uint16_t>(0x0F00 | offset / 4)}); break;  // ldrex r0, [r4, #]
      case 10: code.raw({0xE844, static_cast<uint16_t>(0x0100 | offset / 4)}); break;  // strex r1, r0, [r4, #]
      case 11: code.raw({0xB40F, 0xBC0F}); break;                                        // push, pop {r0-r3}
      case 12:
        if (pick(4) == 0) code.set(2, kSignals).set(3, (1 - core) << 8 | 7 << 1 | 1).store(3, 2);
        break;
      default: code.raw({0xBF40, 0xBF20}); break;  // sev, wfe
    }
  }
  code.raw({0x3F01});  // subs r7, #1
  const auto up = static_cast<uint32_t>(code.halfwords.size() - loop);
  code.raw({0xD000}).back(up + 1);  // beq over the branch back
  return code.poke(kCell + 0x100 + 4 * core, 1).stay();
}

// Loops that wait for memory, registers and interrupts, for a while at most, and
// what ends the other core's.
Code waiting_program(unsigned seed, unsigned core) {
  std::mt19937 random(seed * 2 + core + 1000);
  const auto pick = [&](unsigned below) { return static_cast<unsigned>(random() % below); };
  Code code;
  if (core == 0) code.poke(kReleases, 1);
  code.poke(kIser, 1u << 7);
  code.set(4, kCell).set(5, kRam + 0x5000 + 0x1000 * core).set(6, Probe::kReport).set(7, 1 + pick(5));
  const size_t loop = code.halfwords.size();
  for (unsigned n = 0; n < 60; ++n) {
    // Until the word is `wanted`, or for `turns`.
    const auto wait = [&](uint32_t address, unsigned wanted, bool exclusively = false) {
      code.set(2, address).set(1, 1 + pick(600));
      const size_t top = code.halfwords.size();
      exclusively ? code.raw({0xE852, 0x0F00}) : code.load(0, 2);
      code.raw({static_cast<uint16_t>(0x2800 | wanted), 0xD001, 0x3901});  // cmp r0, #; beq out; subs r1, #1
      const auto turn = static_cast<uint32_t>(code.halfwords.size() - top);
      code.raw({static_cast<uint16_t>(0xD100 | ((0u - turn - 2) & 0xFF))});  // bne
      code.store(1, 6);
    };
    const uint32_t shared = kCell + 4 * pick(4), own = kRam + 0x5000 + 0x1000 * core;
    switch (pick(13)) {
      case 0: wait(shared, pick(4)); break;
      case 1: wait(kStatus, pick(4)); break;
      case 2: wait(kStatus + 4, pick(4)); break;
      case 3: wait(kStatus + 8, pick(4)); break;
      case 4: wait(kStatus + 12, pick(4)); break;
      case 5: wait(own, pick(4)); break;                          // the handler counts there
      case 6: wait(shared, pick(4), /*exclusively=*/true); break;
      case 7: code.set(2, shared).set(3, pick(4)).store(3, 2); break;
      case 8: code.set(2, kStatus + 4).set(3, pick(4)).store(3, 2); break;
      case 9: code.set(2, kStatus + 8).set(3, pick(4)).store(3, 2); break;
      case 10: code.set(1, 1 + pick(900)).raw({0x3901, 0xD1FD}).store(1, 6); break;  // subs r1, #1; bne
      case 11: code.set(2, kSignals).set(3, (1 - core) << 8 | 7 << 1 | 1).store(3, 2); break;
      default: pick(2) == 0 ? code.raw({0xBF40, 0xBF20}) : code.raw({0xBF20}); break;  // sev, wfe; or it sleeps
    }
  }
  code.raw({0x3F01});  // subs r7, #1
  const auto up = static_cast<uint32_t>(code.halfwords.size() - loop);
  code.raw({0xD000}).back(up + 1);  // beq over the branch back
  return code.raw({0xBF30, 0xE7FD});  // wfi; b back to it
}

// Counts to 3 in the core's own memory, and round again.
Code waiting_handler(unsigned core) {
  return Code().set(2, kSignals).set(3, core << 8 | 7 << 1).store(3, 2).set(2, kRam + 0x5000 + 0x1000 * core).load(3, 2)
      .raw({0x3301, 0xF003, 0x0303}).store(3, 2).give_back();  // adds r3, #1; and r3, r3, #3
}

// The interrupt from the other core: acknowledge it, and count it in shared memory.
Code random_handler(unsigned core) {
  return Code().set(2, kSignals).set(3, core << 8 | 7 << 1).store(3, 2).set(2, kCell + 0x20).load(3, 2)
      .raw({0x3301}).store(3, 2).give_back();
}

struct Outcome {
  std::vector<Probe::Report> reports;
  std::vector<uint8_t> state;
  uint64_t skipped = 0;
};

struct How {
  Time quantum, slice = 0;
  bool translated = false;
  std::string second = "m4";
  uint64_t second_hz = 1'000'000'000;
  bool waits = false, skips = true;
};

Outcome run_random(unsigned seed, const How& how) {
  Pair pair(how.quantum, how.second);
  for (const unsigned core : {0u, 1u}) {
    pair.at(core, 1, how.waits ? waiting_program(seed, core) : random_program(seed, core));
    pair.at(core, 16 + 7, how.waits ? waiting_handler(core) : random_handler(core));
  }
  System& system = pair.start(how.second_hz);
  if (how.translated) system.use(translation_of(system));
  for (const unsigned core : {0u, 1u}) system.core(core).skip_loops(how.skips);
  pair.run(60'000, how.slice);
  CHECK_MESSAGE(!system.stopped(), system.failure());
  return {pair.reports(), system.save(), system.core(0).skipped() + system.core(1).skipped()};
}

}  // namespace

TEST_CASE("cores: waiting for each other, they do the same whether loops are skipped or not") {
  const bool translates = can_translate();
  std::mt19937 random(11);
  for (const Time quantum : {Time{1}, Time{100}, Time{1000}}) {
    uint64_t skipped = 0;
    for (unsigned seed = 0; seed < 16; ++seed) {
      How how{.quantum = quantum, .waits = true, .skips = false};
      if (seed % 3 == 1) how.second = "m7", how.second_hz = 333'000'000;
      if (seed % 3 == 2) how.second = "m33", how.second_hz = 2'500'000'000;
      const Outcome every_turn = run_random(seed, how);
      CHECK(every_turn.reports.size() > 5);
      CHECK(every_turn.skipped == 0);
      how.skips = true;
      for (const Time slice : {Time{0}, Time{0}, Time{17}, Time{1 + random() % 3000}}) {
        CAPTURE(seed);
        CAPTURE(quantum);
        CAPTURE(slice);
        CAPTURE(how.translated);
        how.slice = slice;
        const Outcome fast = run_random(seed, how);
        REQUIRE(report_difference(every_turn.reports, fast.reports) == "");
        REQUIRE(difference(every_turn.state, fast.state) == "");
        skipped += fast.skipped;
        how.translated = translates && seed < 6 && !how.translated;
      }
    }
    CAPTURE(quantum);
    CHECK(skipped > 50'000);
  }
}

TEST_CASE("cores: random programs do the same in any slices, at any quantum") {
  std::mt19937 random(7);
  for (unsigned seed = 0; seed < 12; ++seed) {
    for (const Time quantum : {Time{1}, Time{16}, Time{100}, Time{1000}}) {
      How how{.quantum = quantum};
      if (seed % 3 == 1) how.second = "m7", how.second_hz = 333'000'000;
      if (seed % 3 == 2) how.second = "m33", how.second_hz = 2'500'000'000;
      const Outcome whole = run_random(seed, how);
      CHECK(whole.reports.size() > 10);
      for (const Time slice : {Time{1}, Time{13}, Time{1 + random() % 700}}) {
        CAPTURE(seed);
        CAPTURE(quantum);
        CAPTURE(slice);
        how.slice = slice;
        const Outcome sliced = run_random(seed, how);
        REQUIRE(report_difference(whole.reports, sliced.reports) == "");
        REQUIRE(difference(whole.state, sliced.state) == "");
      }
    }
  }
}

TEST_CASE("cores: translated programs do what interpreted ones do") {
  if (!can_translate()) return;
  for (unsigned seed = 0; seed < 6; ++seed) {
    for (const Time quantum : {Time{1}, Time{100}, Time{1000}}) {
      for (const Time slice : {Time{0}, Time{13}}) {
        CAPTURE(seed);
        CAPTURE(quantum);
        CAPTURE(slice);
        const Outcome interpreted = run_random(seed, {.quantum = quantum});
        const Outcome translated = run_random(seed, {.quantum = quantum, .slice = slice, .translated = true});
        REQUIRE(report_difference(interpreted.reports, translated.reports) == "");
        REQUIRE(difference(interpreted.state, translated.state) == "");
      }
    }
  }
}

// The library of translated code is ready at some time or other, and until then
// a core runs a piece at a time.
TEST_CASE("cores: what is left when the firmware ends doesn't depend on whether translation goes on") {
  if (!can_translate()) return;
  const auto left = [](Time ends, bool translates) {
    Pair pair(/*quantum=*/50'000);
    Code first = Code().poke(kReleases, 1).set(3, static_cast<uint32_t>(ends));
    first.raw({0x3B01, 0xD1FD});  // subs r3, #1; bne
    pair.at(0, 1, first.set(1, 0x20026).raw({0x2018, 0xBEAB}).stay());  // SYS_EXIT
    pair.at(1, 1, Code().set(1, kRam).raw({0x3001, 0x6008, 0xE7FC}));  // adds r0, #1; str r0, [r1]; b
    System& system = pair.start();
    system.core().skip_loops(false);
    if (translates) system.use(translation_of(system, translate::Mode::Auto));
    pair.run(1'000'000);
    CHECK(system.stopped());
    return std::pair(pair.word(kRam), system.core(1).cycles());
  };
  for (Time ends = 100; ends < 30'000; ends += 1'777) {
    CAPTURE(ends);
    const auto expected = left(ends, false);
    CHECK(expected.first > 1'000);
    CHECK(left(ends, true) == expected);
  }
}

TEST_CASE("cores: a snapshot at any time goes on in the same way") {
  for (unsigned seed = 0; seed < 10; ++seed) {
    for (const Time quantum : {Time{1}, Time{300}}) {
      const auto build = [&](Pair& pair) -> System& {
        for (const unsigned core : {0u, 1u}) {
          pair.at(core, 1, random_program(seed, core)).at(core, 16 + 7, random_handler(core));
        }
        return pair.start();
      };
      Pair whole(quantum), first(quantum), second(quantum);
      build(whole), build(first), build(second);
      whole.run(40'000);
      const Time middle = 1000 + 997 * seed;
      first.run(middle);
      second.run(5000);  // somewhere else
      second.system->restore(first.system->save());
      second.run(40'000);
      CHECK(difference(whole.system->save(), second.system->save()) == "");
    }
  }
}

TEST_CASE("cores: a snapshot at any moment of an epoch takes along what waits for its end") {
  // Pages that change hands, interrupts, flash that is programmed.
  constexpr Time kQuantum = 64;
  const auto build = [&](Pair& pair) -> System& {
    const Code first = Code().set(4, kFlashWord).then(random_program(2, 0));
    Code second = Code().poke(kIser, 1u << 7).set(4, kCell).set(5, kFlashWord).set(6, kSignals).set(7, 7 << 1 | 1);
    second.load(0, 4).store(0, 4, 4).store(7, 6).store(0, 5).load(1, 5).store(1, 4, 8).back(6);
    pair.at(0, 1, first).at(0, 16 + 7, random_handler(0)).at(1, 1, second);
    return pair.start();
  };
  Pair whole(kQuantum);
  build(whole);
  whole.run(3000);
  for (Time middle = 640; middle < 640 + 2 * kQuantum; ++middle) {
    CAPTURE(middle);
    Pair first(kQuantum), second(kQuantum);
    build(first), build(second);
    first.run(middle);
    second.run(777);  // somewhere else
    second.system->restore(first.system->save());
    second.run(3000);
    REQUIRE(difference(whole.system->save(), second.system->save()) == "");
  }
}

// ── Memory under the cores ────────────────────────────────────────────

TEST_CASE("cores: flash that is programmed, aliases and the outside change memory at the same time in any slices") {
  // The second core reads all three all the time, far ahead of the first.
  Code second = Code().set(4, kFlashWord).set(5, kWindow).set(7, kRam + 0x7000).set(6, Probe::kReport);
  // A sum of the window's words tells at which of these reads it changed.
  second.load(0, 4).nops(9).load(1, 5).nops(9).load(2, 7).nops(9);
  for (int i = 0; i < 40; ++i) second.load(1, 5).raw({0x185B});  // adds r3, r3, r1
  second.store(0, 6).store(1, 6).store(2, 6).store(3, 6).back(114);
  // The first programs flash twice, reads it back when it is done, shows something else at the window and sends a frame.
  Code first = Code().poke(kReleases, 1).poke(kRam + 0x9000, 0xA1).set(4, kFlashWord).set(5, kReleases).set(6, Probe::kReport);
  for (const uint32_t value : {0xF1u, 0xF2u}) {
    first.nops(1100).set(3, value).store(3, 4);
    first.load(3, 5, 8).raw({0x2B00, 0xD1FC}).load(3, 4).store(3, 6);  // cmp r3, #0; bne
    first.poke(kShows, value == 0xF1 ? kRam + 0x9000 : kCell).set(2, kWindow).load(3, 2).store(3, 6).poke(kSends, 0);
  }
  for (const Time quantum : kQuanta) {
    std::optional<Outcome> whole;
    for (const Time slice : kSlices) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Pair pair(quantum);
      pair.at(0, 1, Code(first).stay()).at(1, 1, second);
      System& system = pair.start();
      uint32_t sent = 0;
      while (system.now() < 8000) {
        const Time until = slice == 0 ? 8000 : std::min<Time>(8000, system.now() + slice);
        if (system.run(until) != System::Stop::Sent) continue;
        const std::array<uint8_t, 1> byte{static_cast<uint8_t>(0xC0 + ++sent)};
        REQUIRE(system.write_memory(kRam + 0x7000, byte));
        std::array<uint8_t, 1> now{};
        REQUIRE(system.read_memory(kRam + 0x7000, now));
        CHECK(now == byte);
      }
      CHECK(sent == 2);
      for (const uint32_t value : {0xF1u, 0xF2u, 0xA1u, 0xC1u, 0xC2u}) {
        CAPTURE(value);
        CHECK(std::ranges::count(pair.reports(), value, &Probe::Report::value) > 1);
      }
      const Outcome outcome{pair.reports(), system.save()};
      if (!whole) whole = outcome;
      CHECK(report_difference(whole->reports, outcome.reports) == "");
      CHECK(difference(whole->state, outcome.state) == "");
    }
  }
}

TEST_CASE("cores: stores to a flash controller come in order, too") {
  for (const Time quantum : kQuanta) {
    CAPTURE(quantum);
    Pair pair(quantum);
    const Code store = Code().set(4, kFlashWord).store(4, 4).nops(20).store(4, 4, 4).back(24);
    pair.at(0, 1, Code().poke(kReleases, 1).then(store)).at(1, 1, store);
    pair.start();
    pair.run(5000);
    const auto* flasher = dynamic_cast<Flasher*>(pair.system->find("flasher"));
    CHECK(flasher->times.size() > 300);
    CHECK(flasher->in_order);
  }
}

// ── Instructions with several accesses ────────────────────────────────

TEST_CASE("cores: an instruction that has to wait has done none of its accesses") {
  // The first word is a register that only this core sees, so it needn't wait for it; the second one's page is
  // the other core's.
  struct Instruction {
    const char* name;
    std::vector<uint16_t> code;
  };
  const std::vector<Instruction> instructions = {
      {"stm", {0xC403}}, {"ldm", {0xCC03}}, {"strd", {0xE9C4, 0x0100}}, {"ldrd", {0xE9D4, 0x0100}},
      {"vstm", {0xEC84, 0x0A02}}, {"vldm", {0xEC94, 0x0A02}}, {"vstr", {0xED84, 0x0B00}}, {"vldr", {0xED94, 0x0B00}},
      {"push", {0xB403}}, {"pop", {0xBC03}}};
  for (const bool translated : {false, true}) {
    if (translated && !can_translate()) return;
    for (const Instruction& instruction : instructions) {
      for (const Time quantum : kQuanta) {
        for (const Time slice : kSlices) {
          CAPTURE(translated);
          CAPTURE(instruction.name);
          CAPTURE(quantum);
          CAPTURE(slice);
          Pair pair(quantum);
          Code first = Code().poke(0xE000'ED88, 0xF << 20).poke(kReleases, 1).nops(150).set(4, kRam - 4);
          const bool pushes = std::string_view(instruction.name) == "push";
          first.set(5, pushes ? kRam + 4 : kRam - 4).raw({0x46AD});  // mov sp, r5
          Code body;
          body.halfwords = instruction.code;
          pair.at(0, 1, first.then(body).stay());
          pair.at(1, 1, Code().set(4, kRam).raw({0x3001}).store(0, 4).load(1, 4).back(3));  // adds r0, #1
          System& system = pair.start();
          if (translated) system.use(translation_of(system));
          pair.run(3000, slice);
          CHECK(dynamic_cast<Own*>(system.find("own"))->accesses == 1);
          CHECK(system.core(1).cycles() > 1000);
        }
      }
    }
  }
}

// ── The end ───────────────────────────────────────────────────────────

TEST_CASE("cores: what is left in memory when the firmware ends doesn't depend on slices or translation") {
  const auto left = [](unsigned nops, Time quantum, Time slice, bool translated) {
    Pair pair(quantum);
    pair.at(0, 1, Code().poke(kReleases, 1).nops(nops).finish().stay());
    // Counts in memory of its own, and in the first core's stack, where it has to wait.
    pair.at(1, 1, Code().set(4, kRam + 0x5000).set(5, kRam + 0x1FC0).raw({0x3001}).store(0, 4).raw({0x3001}).store(0, 4, 4)
                      .raw({0x07C2, 0xD1F9}).store(0, 5).back(8));  // lsls r2, r0, #31; bne
    System& system = pair.start();
    if (translated) system.use(translation_of(system));
    pair.run(100'000, slice);
    CHECK(system.stopped());
    return system.save();
  };
  for (const Time quantum : kQuanta) {
    for (unsigned nops = 0; nops < 1200; nops += 171) {
      CAPTURE(quantum);
      CAPTURE(nops);
      const std::vector<uint8_t> whole = left(nops, quantum, 0, false);
      for (const Time slice : kSlices) CHECK(difference(whole, left(nops, quantum, slice, false)) == "");
      if (can_translate()) CHECK(difference(whole, left(nops, quantum, 7, true)) == "");
    }
  }
}

TEST_CASE("cores: what is left when the firmware ends doesn't depend on whether translation goes on") {
  if (!can_translate()) return;
  // Until a library of translated code is ready, a core runs a piece at a time: this quantum is longer than one.
  const auto left = [](bool translates) {
    Pair pair(/*quantum=*/25'000'000);
    pair.at(0, 1, Code().poke(kReleases, 1).nops(100).finish().stay());
    pair.at(1, 1, Code().set(1, kRam).raw({0x3001, 0x6008, 0xE7FC}));  // adds r0, #1; str r0, [r1]; b
    System& system = pair.start();
    if (translates) system.use(translation_of(system, translate::Mode::Auto));
    pair.run(100'000'000);
    CHECK(system.stopped());
    return std::pair(pair.word(kRam), system.core(1).cycles());
  };
  const auto expected = left(false);
  CHECK(expected.second > 24'000'000);
  CHECK(left(true) == expected);
}

// ── Events ────────────────────────────────────────────────────────────

TEST_CASE("cores: an event that comes just before, with or after the WFE wakes it once") {
  for (const Time quantum : kQuanta) {
    for (unsigned nops = 280; nops < 300; ++nops) {
      std::optional<std::vector<Probe::Report>> whole;
      for (const Time slice : kSlices) {
        CAPTURE(quantum);
        CAPTURE(nops);
        CAPTURE(slice);
        Pair pair(quantum);
        pair.at(0, 1, Code().poke(kReleases, 1).nops(290).raw({0xBF40}).stay());  // sev
        const Code report = Code().set(2, Probe::kReport).set(3, 2).store(3, 2);
        pair.at(1, 1, Code().nops(nops).raw({0xBF20}).then(report).raw({0xBF20}).then(report).stay());
        pair.start();
        pair.run(5000, slice);
        CHECK(pair.reports().size() == 1);
        if (!whole) whole = pair.reports();
        CHECK(report_difference(*whole, pair.reports()) == "");
        CHECK(pair.system->core(1).idle_cycles() == UINT64_MAX);
      }
    }
  }
}

TEST_CASE("cores: translated code in RAM that another core changes through an alias is executed as it is then") {
  if (!can_translate()) return;
  constexpr uint32_t kFunction = kCell + 0x200, kFlag = kRam + 0x9000;
  constexpr uint32_t kReturnTwo = 0x4770'2002;
  for (const Time quantum : kQuanta) {
    for (const Time slice : {Time{0}, Time{7}}) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Pair pair(quantum);
      pair.image.segments.push_back({kFunction, Pair::bytes_of(std::vector<uint16_t>{0x2001, 0x4770}), true});
      pair.image.symbols.push_back({"function", kFunction, 4, ElfImage::Symbol::Kind::Function});
      pair.at(0, 1, Code().poke(kReleases, 1).nops(1500).poke(kWindow + 0x200, kReturnTwo).poke(kFlag, 1).stay());
      pair.at(1, 1, Code().set(4, kFunction | 1).set(5, kFlag).set(6, Probe::kReport)
                        .raw({0x682F, 0x47A0, 0x2F00, 0xD0FB}).store(0, 6).stay());  // ldr r7, [r5]; blx r4; cmp; beq
      System& system = pair.start();
      system.use(translation_of(system));
      pair.run(20'000, slice);
      REQUIRE(pair.reports().size() == 1);
      CHECK(pair.reports()[0].value == 2);
    }
  }
}

// ── RISC-V ────────────────────────────────────────────────────────────

namespace {

BoardSpec two_harts(const std::string& isa, Time quantum) {
  BoardSpec spec = riscv::test::board(isa);
  spec.core.name = "hart0";
  spec.other_cores = {spec.core};
  spec.other_cores[0].name = "hart1";
  spec.other_cores[0].params["mhartid"] = int64_t{1};
  spec.quantum = quantum;
  return spec;
}

}  // namespace

TEST_CASE("cores: two RISC-V harts with LR and SC, and one beside an Arm core") {
  using namespace costar::target::riscv::test;
  constexpr uint32_t kShared = kData;
  const auto counts = [&](Program& p, uint32_t times) {
    p.li(a0, kShared).li(a1, times)({lr_w(t0, a0), addi(t0, t0, 1), sc_w(t1, t0, a0), bne(t1, zero, -12),
                                      addi(a1, a1, -1), bne(a1, zero, -20)});
  };
  for (const Time quantum : kQuanta) {
    std::optional<std::vector<uint8_t>> whole;
    for (const Time slice : kSlices) {
      Program p;
      p({csrr(t0, 0xF14), bne(t0, zero, 0x100 - 4)});
      counts(p, 300);
      p({kSelf}).at(kCode + 0x100);
      counts(p, 450);
      p({kSelf});
      const BoardSpec spec = two_harts("rv32imac_zicsr", quantum);
      Recorder out;
      System system(spec, p.image(), out);
      while (system.now() < 100'000) system.run(slice == 0 ? 100'000 : std::min<Time>(100'000, system.now() + slice));
      CHECK(system.bus().peek(kShared, 4) == 750);
      const std::vector<uint8_t> state = system.save();
      if (!whole) whole = state;
      CHECK(*whole == state);
    }
  }
}

TEST_CASE("cores: SC.W and STREX fail after another core's store, whichever address it used") {
  using namespace costar::target::riscv::test;
  // The store comes a few quanta after the reservation: within one, a core may keep the page to itself.
  constexpr uint32_t kAlias = 0x9000'0000;
  for (const Time quantum : kQuanta) {
    for (const Time slice : kSlices) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Program p;
      p({csrr(t0, 0xF14), bne(t0, zero, 0x100 - 4)});
      p.li(a0, kAlias).li(a1, 7).li(a3, 2000)({lr_w(t0, a0), addi(a3, a3, -1), bne(a3, zero, -4), sc_w(a2, a1, a0), kSelf});
      p.at(kCode + 0x100).li(a0, kData).li(a1, 42).li(a3, 1000)({addi(a3, a3, -1), bne(a3, zero, -4), sw(a1, a0, 0), kSelf});
      BoardSpec spec = two_harts("rv32imac_zicsr", quantum);
      spec.aliases.push_back({.base = kAlias, .target = kData, .size = 0x400});
      Recorder out;
      System system(spec, p.image(), out);
      while (system.now() < 9000) system.run(slice == 0 ? 9000 : std::min<Time>(9000, system.now() + slice));
      CHECK(system.core(0).read_register(a2) == 1);
      CHECK(system.bus().peek(kData, 4) == 42);

      Pair pair(quantum);
      pair.at(0, 1, Code().poke(kReleases, 1).set(4, kWindow).set(3, 7).raw({0xE854, 0x0F00}).nops(3000)  // ldrex
                        .raw({0xE844, 0x3200}).set(6, Probe::kReport).store(2, 6).stay());                  // strex r2, r3
      pair.at(1, 1, Code().nops(1500).poke(kCell, 42).stay());
      pair.start();
      pair.run(9000, slice);
      REQUIRE(pair.reports().size() == 1);
      CHECK(pair.reports()[0].value == 1);
      CHECK(pair.word(kCell) == 42);
    }
  }
}

TEST_CASE("cores: STREX and SC.W see the stores that come before them, and none that comes later") {
  using namespace costar::target::riscv::test;
  // The second core has the page to itself, and stores to the reserved word near 3500 ns.  It
  // may be ahead with that when the first one's exclusive store comes, or not.
  for (const Time quantum : kQuanta) {
    for (const uint32_t others : {kCell, kRam + 0x5000}) {  // to where the store is: LDREX reserves kCell
      for (unsigned wait = 2930; wait < 4700; wait += 77) {
        std::vector<Probe::Report> whole;
        for (const Time slice : kSlices) {
          CAPTURE(quantum);
          CAPTURE(others);
          CAPTURE(wait);
          CAPTURE(slice);
          Pair pair(quantum);
          pair.at(0, 1, Code().poke(kReleases, 1).set(5, others).set(4, kCell).set(6, Probe::kReport).set(3, 7)
                            .raw({0xE854, 0x0F00}).nops(wait).raw({0xE845, 0x3200}).store(2, 6).stay());  // strex r2, r3, [r5]
          Code second = Code().set(4, kCell).nops(100);
          for (unsigned n = 0; n < 3400; ++n) second.store(3, 4, 0x40);
          pair.at(1, 1, second.store(3, 4).nops(200).store(3, 4, 0x40).stay());
          pair.start();
          pair.run(9000, slice);
          REQUIRE(pair.reports().size() == 1);
          if (whole.empty()) whole = pair.reports();
          REQUIRE(report_difference(whole, pair.reports()) == "");
          if (quantum == 1) CHECK(whole[0].value == (wait > 3500 ? 1 : 0));
        }
      }
    }
    for (uint32_t wait = 1450; wait < 1900; wait += 41) {  // of two cycles
      std::optional<std::vector<uint8_t>> whole;
      for (const Time slice : kSlices) {
        CAPTURE(quantum);
        CAPTURE(wait);
        CAPTURE(slice);
        Program p;
        p({csrr(t0, 0xF14), bne(t0, zero, 0x100 - 4)}).li(a0, kData).li(a1, 7).li(a3, wait);
        p({lr_w(t0, a0), addi(a3, a3, -1), bne(a3, zero, -4), sc_w(a2, a1, a0), csrr(a4, 0xB00), kSelf}).at(kCode + 0x100);
        p.li(a0, kData).li(a3, 1100)({sw(a1, a0, 64), addi(a3, a3, -1), bne(a3, zero, -8), sw(a1, a0, 0), kSelf});
        Recorder out;
        System system(two_harts("rv32imac_zicsr", quantum), p.image(), out);
        while (system.now() < 9000) system.run(slice == 0 ? 9000 : std::min<Time>(9000, system.now() + slice));
        const std::vector<uint8_t> state = system.save();
        if (!whole) whole = state;
        REQUIRE(difference(*whole, state) == "");
        if (quantum == 1) CHECK(system.core(0).read_register(a2) == (wait > 1640 ? 1 : 0));
      }
    }
  }
}

TEST_CASE("cores: a RISC-V instruction that has to wait has done none of its accesses") {
  using namespace costar::target::riscv::test;
  // Registers of the hart's own, right after the memory and right before another.
  constexpr uint32_t kAbove = 0x8001'0000, kOther = 0x9000'0000, kBelow = kOther - 0x400;
  struct Instruction {
    const char* name;
    const char* isa;
    uint32_t address, code;
    uint32_t others_page;  // that the other hart uses
    uint32_t accesses;     // to the registers
  };
  const Instruction instructions[] = {
      {"fsd", "rv32imafdc_zicsr", kOther - 4, s_type(3, 10, a0, 0) | 4, kOther, 1},
      {"fld", "rv32imafdc_zicsr", kOther - 4, i_type(0x07, 3, 10, a0, 0), kOther, 1},
      {"cm.push", "rv32ima_zca_zcmp_zicsr", kAbove + 8, 0x0001'B862, kAbove - 0x400, 2},  // {ra, s0, s1}, -16; and a nop
      {"cm.pop", "rv32ima_zca_zcmp_zicsr", kAbove + 8 - 16, 0x0001'BA62, kAbove - 0x400, 2},
  };
  for (const bool translated : {false, true}) {
    if (translated && !can_translate()) return;
    for (const Instruction& instruction : instructions) {
      for (const Time quantum : kQuanta) {
        for (const Time slice : kSlices) {
          CAPTURE(translated);
          CAPTURE(instruction.name);
          CAPTURE(quantum);
          CAPTURE(slice);
          Program p;
          p({csrr(t0, 0xF14), bne(t0, zero, 0x100 - 4)}).li(t0, 0x2000)({csrrs(zero, kMstatus, t0)});
          p.li(a3, 100)({addi(a3, a3, -1), bne(a3, zero, -4)}).li(a0, instruction.address)({addi(sp, a0, 0), instruction.code});
          p({kSelf}).at(kCode + 0x100).li(a0, instruction.others_page);
          p({sw(a1, a0, 0), lw(a2, a0, 0), addi(a1, a1, 1), 0xFF5F'F06F});  // j back to the store
          BoardSpec spec = two_harts(instruction.isa, quantum);
          spec.memories.push_back({"other", kOther, 0x400, true});
          spec.peripherals.push_back({.type = "own", .name = "above", .base = kAbove, .size = 0x400});
          spec.peripherals.push_back({.type = "own", .name = "below", .base = kBelow, .size = 0x400});
          Catalog types = catalog();
          types.peripherals["own"] = [](Chip& chip, const PeripheralSpec& own) { return std::make_unique<Own>(chip, own.name); };
          Recorder out;
          System system(spec, p.image(), out, 0, types);
          if (translated) system.use(translation_of(system));
          while (system.now() < 3000) system.run(slice == 0 ? 3000 : std::min<Time>(3000, system.now() + slice));
          CHECK_MESSAGE(!system.stopped(), system.failure());
          uint32_t accesses = 0;
          for (const char* name : {"above", "below"}) accesses += dynamic_cast<Own*>(system.find(name))->accesses;
          CHECK(accesses == instruction.accesses);
          CHECK(system.core(1).read_register(a1) > 100);
        }
      }
    }
  }
}

// ── Debugging ─────────────────────────────────────────────────────────

TEST_CASE("cores: a debugger sees them as threads") {
  for (const Time quantum : kQuanta) {
    CAPTURE(quantum);
    Pair pair(quantum, "m0plus");
    pair.at(0, 1, Code().poke(kReleases, 1).set(4, 7).nops(100).poke(kCell, 1).stay());
    pair.at(1, 1, Code().raw({0x2409, 0x3401, 0x3401, 0xBF20, 0xE7FD}));  // movs r4, #9; two adds; wfe; b back to it
    DebugTarget target(pair.start());
    const std::string second = std::format("{:x}", pair.vectors[1][1] & ~1u);
    const std::string add = std::format("{:x}", (pair.vectors[1][1] & ~1u) + 2);
    const std::vector<std::string> answers =
        talk(target, {"qfThreadInfo", "qXfer:threads:read::0,fff", "T2", "T3", "Z0," + second + ",2", "vCont;c",
                      "qC", "pf", "Hg1", "p4", "Hg2", "vCont;s:2;c", "p4", "vCont;s:2;c", "p4", "Hg7",
                      "z0," + second + ",2", "Z2,20008000,4", "vCont;c", "qC", "qRcmd," + hex("cores")});
    REQUIRE(answers.size() == 21);
    CHECK(answers[0] == "m1,2");
    CHECK(answers[1].find("<thread id=\"2\" core=\"1\" name=\"second\">held in reset</thread>") != std::string::npos);
    CHECK(answers[2] == "OK");
    CHECK(answers[3] == "E01");
    CHECK(answers[5] == "T05thread:2;");
    CHECK(answers[6] == "QC2");
    CHECK(answers[7] == second.substr(2, 2) + "" + second.substr(0, 2) + "0000");
    CHECK(answers[9] == "00000000");
    CHECK(answers[11] == "T05thread:2;");
    CHECK(answers[12] == "09000000");
    CHECK(answers[14] == "0a000000");
    CHECK(answers[15] == "E01");
    CHECK(answers[18] == "T05watch:20008000;thread:1;");
    CHECK(answers[19] == "QC1");
    CHECK(answers[20].find(hex("second, asleep")) != std::string::npos);
  }
}

TEST_CASE("cores: a debugger looks at one thread, and steps another") {
  for (const Time quantum : kQuanta) {
    CAPTURE(quantum);
    Pair pair(quantum);
    pair.at(0, 1, Code().poke(kReleases, 1).set(4, 7).nops(4000));
    pair.at(1, 1, Code().set(4, 9).nops(4000));
    pair.start();
    pair.run(100);
    DebugTarget target(*pair.system);
    const std::vector<uint8_t> before = pair.system->save();
    const std::string who = "m40010000,4";
    // Registers that each core has for itself are the selected one's.
    CHECK(talk(target, {"Hg1", who, "Hg2", who, "Hg1", who}) ==
          std::vector<std::string>{"OK", "00000000", "OK", "01000000", "OK", "00000000"});
    // Hc is only about which one steps.
    CHECK(talk(target, {"Hg2", "Hc1", "p4", "Hc7", "Hx1"}) == std::vector<std::string>{"OK", "OK", "09000000", "E01", "E01"});
    CHECK(difference(before, pair.system->save()) == "");
    const auto pc = [&](size_t core) { return pair.system->core(core).pc(); };
    const uint32_t first = pc(0);
    CHECK(talk(target, {"Hg2", "Hc1", "s", "p4"}) == std::vector<std::string>{"OK", "OK", "T05thread:1;", "07000000"});
    CHECK(pc(0) == first + 2);
    const uint32_t second = pc(1);
    CHECK(talk(target, {"Hg1", "Hc2", "s", "Hc-1", "p4"}) ==
          std::vector<std::string>{"OK", "OK", "T05thread:2;", "OK", "09000000"});
    CHECK(pc(1) == second + 2);
  }
}

TEST_CASE("cores: every instruction of any core can be stepped back") {
  for (const Time quantum : {Time{1}, Time{300}}) {
    CAPTURE(quantum);
    Pair pair(quantum);
    for (const unsigned core : {0u, 1u}) {
      pair.at(core, 1, random_program(3, core)).at(core, 16 + 7, random_handler(core));
    }
    Console outside;
    History history(outside);
    pair.start(1'000'000'000, history);
    history.start(*pair.system);
    history.run(1000);
    std::vector<std::vector<uint8_t>> states;
    const auto everything = [&] { return pair.system->save(); };
    for (unsigned n = 0; n < 400; ++n) {
      states.push_back(everything());
      const uint64_t before = history.cycles();
      while (history.cycles() == before) history.step();
    }
    size_t found = 0;
    for (unsigned n = 0; n < 200; ++n) {
      REQUIRE(history.step_back());
      const std::vector<uint8_t> now = everything();
      found += std::ranges::count(states, now) != 0;
    }
    CHECK(found == 200);
  }
}

TEST_CASE("cores: a debugged run, and an observed one, are the run that nobody looks at") {
  for (const Time quantum : {Time{1}, Time{300}}) {
    CAPTURE(quantum);
    const Outcome plain = run_random(5, {.quantum = quantum});
    std::optional<std::string> first_trace;
    for (const Time slice : {Time{0}, Time{77}}) {
      Pair pair(quantum);
      for (const unsigned core : {0u, 1u}) {
        pair.at(core, 1, random_program(5, core)).at(core, 16 + 7, random_handler(core));
      }
      System& system = pair.start();
      system.keep_together(true);
      std::ostringstream text;
      const LineTable no_lines;
      {
        ExecutionTrace first(text, system, no_lines, 0), second(text, system, no_lines, 1);
        system.core(0).observe(&first);
        system.core(1).observe(&second);
        pair.run(60'000, slice);
        system.core(0).observe(nullptr);
        system.core(1).observe(nullptr);
      }
      CHECK(difference(system.save(), plain.state) == "");
      CHECK(text.str().find("second ") != std::string::npos);
      if (!first_trace) first_trace = text.str();
      CHECK(text.str() == *first_trace);
    }
  }
}

// ── Where a run ends ──────────────────────────────────────────────────

namespace {

constexpr uint32_t kAircr = 0xE000'ED0C, kSystemReset = 0x05FA'0004;

// What the core that isn't looked at does all the while.
enum class Other { InReset, Asleep, Awake };
constexpr Other kOthers[] = {Other::InReset, Other::Asleep, Other::Awake};

// `code` on one core.  The first core lets the second go before, unless that stays in reset.
void one_works(Pair& pair, const Code& code, Other other, unsigned works = 0) {
  const Code rest = other == Other::Asleep ? Code().raw({0xBF30, 0xE7FD}) : Code().stay();  // wfi; b back to it
  const Code start = other == Other::InReset ? Code() : Code().poke(kReleases, 1).nops(50);
  pair.at(0, 1, Code(start).then(works == 0 ? code : rest)).at(1, 1, works == 1 ? code : rest);
}

struct Sending final : Console {
  void send(Time at, std::string_view, Frame) override { sent.push_back(at); }
  std::vector<Time> sent;
};

}  // namespace

TEST_CASE("cores: firmware that resets the chip gets on in time, in any slices, whatever the other core does") {
  for (const Other other : kOthers) {
    for (const unsigned works : {0u, 1u}) {
      if (works == 1 && other == Other::InReset) continue;
      for (const Time quantum : kQuanta) {
        std::optional<std::vector<uint8_t>> whole;
        std::vector<Probe::Report> reports;
        for (const Time slice : kSlices) {
          CAPTURE(static_cast<int>(other));
          CAPTURE(works);
          CAPTURE(quantum);
          CAPTURE(slice);
          Pair pair(quantum);
          one_works(pair, Code().poke(Probe::kReport, 7).nops(20).poke(kAircr, kSystemReset).stay(), other, works);
          System& system = pair.start();
          pair.run(20'000, slice);
          REQUIRE(pair.reports().size() > 10);
          if (other == Other::InReset) {
            // Each boot is these 30 instructions, and none is lost.
            for (size_t n = 0; n < pair.reports().size(); ++n) REQUIRE(pair.reports()[n].at == 4 + 30 * n);
            CHECK(pair.reports().size() == 20'000 / 30 + 1);
          }
          const std::vector<uint8_t> state = system.save();
          if (!whole) whole = state, reports = pair.reports();
          CHECK(report_difference(reports, pair.reports()) == "");
          CHECK(difference(*whole, state) == "");
        }
      }
    }
  }
}

TEST_CASE("cores: a run that ends because something was sent, or all sleep, says when that was") {
  for (const Other other : kOthers) {
    for (const Time quantum : kQuanta) {
      std::vector<Time> times;
      for (const Time slice : kSlices) {
        CAPTURE(static_cast<int>(other));
        CAPTURE(quantum);
        CAPTURE(slice);
        Pair pair(quantum);
        one_works(pair, Code().nops(700).poke(kSends, 1).nops(30).poke(kSends, 1).nops(100).raw({0xBF30, 0xE7FD}), other);
        Sending out;
        System& system = pair.start(1'000'000'000, out);
        std::vector<Time> seen;
        while (seen.size() < 2 && system.now() < 5000) {
          if (system.run(slice == 0 ? 5000 : system.now() + slice) == System::Stop::Sent) seen.push_back(system.now());
        }
        REQUIRE(seen.size() == 2);
        CHECK(seen == out.sent);
        if (other == Other::Awake) continue;
        System::Stop stop = System::Stop::Horizon;
        for (Time end = system.now(); stop != System::Stop::Asleep && end < 5000;) {
          end = slice == 0 ? 5000 : end + slice;
          stop = system.run_awake(end);
        }
        REQUIRE(stop == System::Stop::Asleep);
        CHECK(system.now() == seen[1] + 1 + 100 + 1);  // after the store, the NOPs and the WFI
        CHECK(system.core_time(0) == system.now());
      }
    }
  }
}

TEST_CASE("cores: once all sleep, it is as late as the last of them, in any slices and from snapshots") {
  // The second has 10 ns to a cycle.  It sleeps before the first, after it, or while that has its last turn.
  for (const Time quantum : kQuanta) {
    for (unsigned nops = 310; nops < 370; ++nops) {
      for (const Time slice : kSlices) {
        for (const bool restores : {false, true}) {
          CAPTURE(quantum);
          CAPTURE(nops);
          CAPTURE(slice);
          CAPTURE(restores);
          Pair pairs[] = {Pair(quantum), Pair(quantum)};
          for (Pair& pair : pairs) {
            pair.at(0, 1, Code().poke(kReleases, 1).nops(nops).raw({0xBF30, 0xE7FD}));  // wfi
            pair.at(1, 1, Code().nops(33).raw({0xBF30, 0xE7FD})).start(100'000'000);
          }
          System* system = &*pairs[0].system;
          System::Stop stop = System::Stop::Horizon;
          for (unsigned n = 1; stop != System::Stop::Asleep && system->now() < 5000; ++n) {
            const Time end = slice == 0 ? 5000 : system->now() + slice;
            stop = system->run_awake(end);
            if (stop == System::Stop::Horizon) CHECK(system->now() == end);
            if (!restores) continue;
            System& next = *pairs[n % 2].system;
            next.restore(system->save());
            system = &next;
          }
          REQUIRE(stop == System::Stop::Asleep);
          CHECK(system->now() == std::max(system->core_time(0), system->core_time(1)));
        }
      }
    }
  }
}

TEST_CASE("cores: at a breakpoint and a watchpoint it is as late as that core, and one step back is one instruction") {
  for (const Other other : kOthers) {
    for (const Time quantum : kQuanta) {
      for (const bool watched : {false, true}) {
        CAPTURE(static_cast<int>(other));
        CAPTURE(quantum);
        CAPTURE(watched);
        const auto build = [&](Pair& pair, Outside& out) -> System& {
          one_works(pair, Code().nops(3000).poke(kCell, 1).nops(500).poke(kCell, 2).nops(500).poke(kReleases, 0x101).stay(), other);
          return pair.start(1'000'000'000, out);
        };
        Pair pair(quantum), plain(quantum), restored(quantum);
        Console outside;
        History history(outside);
        System& system = build(pair, history);
        build(plain, plain.console), build(restored, restored.console);
        plain.run(20'000);
        const uint32_t start = other == Other::InReset ? 0 : 118;  // bytes, of what lets the other go
        // The instruction after the first store, or what follows that.
        const uint32_t stop_at = (pair.vectors[0][1] & ~1u) + start + 2 * 3000 + 18 + (watched ? 0 : 2 * 100);
        if (watched) {
          REQUIRE(system.set_watchpoint(kCell, 4, Core::Watch::Write, true));
        } else {
          system.set_breakpoint(stop_at, true);
        }
        history.start(system);
        REQUIRE(history.run(20'000) == System::Stop::Breakpoint);
        CHECK(system.core(0).pc() == stop_at);
        const Time stopped = system.now();
        // The other one may have an instruction of the same time to come.
        CHECK(stopped <= system.core_time(0));
        CHECK(stopped >= system.core_time(0) - (other == Other::Awake ? 1 : 0));
        CHECK(system.executes());
        CHECK(talk(history, {"qRcmd," + hex("time")}).front() != "");

        restored.system->restore(system.save());
        restored.run(20'000);
        CHECK(difference(plain.system->save(), restored.system->save()) == "");

        const uint64_t executed = system.cycles();  // by both
        REQUIRE(history.step_back());
        CHECK(system.cycles() == executed - 1);
        if (other == Other::Awake) {
          CHECK(system.now() >= stopped - 1);
          CHECK(system.now() <= stopped);
        } else {
          CHECK(system.core(0).pc() == stop_at - 2);
          CHECK(system.now() == stopped - 1);
        }

        // Over the stop, on to the second store or to the end, and back to the stop.
        CHECK(history.run(20'000) == System::Stop::Breakpoint);
        CHECK(system.now() == stopped);
        history.run(20'000);
        const Time later = system.now();
        CHECK(later > stopped);
        CHECK(history.run_back() == System::Stop::Breakpoint);
        CHECK(system.now() == stopped);
        CHECK(system.core(0).pc() == stop_at);
      }
    }
  }
}

TEST_CASE("cores: at the watchpoint of a slow core it isn't later than what the other one does next") {
  for (const Time quantum : kQuanta) {
    for (unsigned nops = 30; nops < 40; ++nops) {
      CAPTURE(quantum);
      CAPTURE(nops);
      const auto build = [&](Pair& pair) -> System& {
        // The first reports all the time.  The second has 10 ns to a cycle.
        pair.at(0, 1, Code().poke(kReleases, 1).nops(nops).set(4, Probe::kReport).store(4, 4).raw({0xE7FD}));
        pair.at(1, 1, Code().nops(20).poke(kCell, 1).nops(5).poke(kCell + 4, 1).stay());
        return pair.start(100'000'000);
      };
      Pair pair(quantum), plain(quantum);
      System& system = build(pair);
      build(plain).keep_together(true);
      plain.run(3000);
      REQUIRE(system.set_watchpoint(kCell, 8, Core::Watch::Write, true));
      unsigned stops = 0;
      while (system.now() < 3000) {
        if (system.run(3000) != System::Stop::Breakpoint) continue;
        ++stops;
        CHECK(system.now() <= system.core_time(0));
      }
      CHECK(stops == 2);
      CHECK(report_difference(plain.reports(), pair.reports()) == "");
    }
  }
}

// ── Hooks and profiles ────────────────────────────────────────────────

namespace {

// Both cores call work(): the first 20 times, after it let the second go, and the
// second 10 times, after which it sleeps until the first sends it an interrupt.
struct Working : Pair {
  explicit Working(Time quantum) : Pair(quantum) {
    const auto call = [&](unsigned times) {
      Code code;
      code.set(4, next | 1).set(5, times);
      return code.raw({0x47A0, 0x3D01, 0xD1FC});  // blx r4; subs r5, #1; bne
    };
    image.segments.push_back({next, bytes_of(Code().nops(6).give_back().halfwords), true});
    const uint32_t work = next;
    const Code first = Code().poke(kReleases, 1).then(call(20)).nops(200).poke(kSignals, 1 << 8 | 3 << 1 | 1).stay();
    const Code second = Code().poke(kIser, 1 << 3).then(call(10)).raw({0xBF30}).poke(kCell, 5).raw({0xBF30, 0xE7FD});
    const Code handler = Code().poke(kSignals, 1 << 8 | 3 << 1).give_back();
    next += 0x40;
    at(0, 1, first).at(1, 1, second).at(1, 16 + 3, handler);
    const char* const names[] = {"main1", "main2", "handler"};
    for (size_t i = 0; i < 3; ++i) {
      ElfImage::Symbol& symbol = image.symbols[i];
      symbol.name = names[i];
      symbol.size = (i < 2 ? image.symbols[i + 1].address : next) - symbol.address;
    }
    image.symbols.push_back({"work", work, 14, ElfImage::Symbol::Kind::Function});
    image.symbols.push_back({"cell", kCell, 4, ElfImage::Symbol::Kind::Object});
    start();
    firmware.image = image;
    board.core = {.type = "cortex-m4", .name = "first"};
    board.other_cores = {{.type = "cortex-m4", .name = "second"}};
    board.peripherals = {{.type = "control", .name = "control", .base = kReleases, .size = 0x400}};
  }
  uint32_t address(std::string_view symbol) const { return std::ranges::find(image.symbols, symbol, &ElfImage::Symbol::name)->address; }

  Firmware firmware;
  BoardSpec board;
};

}  // namespace

TEST_CASE("cores: hooks say which core came by, whatever the slices, and change nothing") {
  for (const Time quantum : kQuanta) {
    Working plain(quantum);
    plain.run(10'000);
    std::vector<std::string> first_said;
    for (const Time slice : kSlices) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Working hooked(quantum);
      std::vector<std::string> said;
      Hooks hooks(hooked.firmware, hooked.board, [&](Time at, std::string_view label, uint32_t, std::string text) {
        said.push_back(std::format("{} {}: {}", at, label, text));
      });
      hooks.add({.on = Hook::On::Call, .what = {"work"}, .log_return = true});
      hooks.add({.on = Hook::On::Interrupt, .what = {"*"}});
      hooks.add({.on = Hook::On::Access, .what = {"control"}});
      hooks.add({.on = Hook::On::Watch, .what = {"cell"}});
      hooks.attach(*hooked.system);
      hooked.run(10'000, slice);
      hooks.detach();
      const auto count = [&](std::string_view text) {
        return std::ranges::count_if(said, [&](const std::string& s) { return s.find(text) != std::string::npos; });
      };
      CHECK(count("call: first: work(") == 20);
      CHECK(count("call: second: work(") == 10);
      CHECK(count("return: first: work = ") == 20);
      CHECK(count("return: second: work = ") == 10);
      CHECK(count("interrupt: second: ") == 1);
      CHECK(count("interrupt: first: ") == 0);
      CHECK(count("access: first: write control") == 2);
      CHECK(count("access: second: write control") == 1);
      CHECK(count("watch: second: write") == 1);
      if (first_said.empty()) first_said = said;
      CHECK(said == first_said);
      if (quantum == 1) CHECK(difference(hooked.system->save(), plain.system->save()) == "");
    }
  }
}

TEST_CASE("cores: a debugger's breakpoint and a hook on the same function stop the right core") {
  Working both(1000);
  size_t calls = 0;
  Hooks hooks(both.firmware, both.board, [&](Time, std::string_view, uint32_t, std::string) { ++calls; });
  hooks.add({.on = Hook::On::Call, .what = {"work"}});
  hooks.attach(*both.system);
  both.system->set_breakpoint(both.address("work"), true);
  size_t stops[2] = {};
  while (both.system->run(10'000) == System::Stop::Breakpoint) {
    const size_t core = both.system->present_core();
    REQUIRE(both.system->core(core).pc() == both.address("work"));
    CHECK(both.system->debugger_stops(core));
    ++stops[core];
  }
  CHECK(stops[0] == 20);
  CHECK(stops[1] == 10);
  CHECK(calls == 30);
}

namespace {

// Hooks on two cores, and what they say.
struct Told {
  Told(Pair& pair, const std::vector<Hook>& wanted, bool attached = true)
      : pair(pair), firmware{.image = pair.image, .elfs = {}},
        board{.name = "pair", .core = {.type = "cortex-m4", .name = "first"}, .other_cores = {{.type = "cortex-m4", .name = "second"}},
              .peripherals = {{.type = "probe", .name = "probe", .base = Probe::kBase, .size = 0x400}}},
        hooks(firmware, board, [this](Time at, std::string_view label, uint32_t, std::string text) {
          said.push_back(std::format("{} {}: {}", at, label, text));
          if (heard) heard();
        }) {
    for (const Hook& hook : wanted) hooks.add(hook);
    if (attached) hooks.attach(*pair.system);
  }
  // How often a debugger stops, each time at core `core`.
  int stops(Time end, size_t core) {
    int stops = 0;
    for (; pair.system->run(end) == System::Stop::Breakpoint; ++stops) CHECK(pair.system->present_core() == core);
    return stops;
  }
  size_t count(std::string_view text) const {
    return static_cast<size_t>(std::ranges::count_if(said, [&](const std::string& s) { return s.find(text) != std::string::npos; }));
  }

  Pair& pair;
  std::vector<std::string> said;
  std::function<void()> heard;  // whenever something was said
  Firmware firmware;
  BoardSpec board;
  Hooks hooks;
};

}  // namespace

TEST_CASE("cores: hooks that lead the second core in circles stop the machine") {
  for (const Time quantum : kQuanta) {
    std::optional<Time> stopped;
    for (const Time slice : kSlices) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Working both(quantum);
      const auto leads = [&](const char* from, const char* to, uint64_t times) {
        return Hook{.on = Hook::On::Address, .what = {from}, .times = times, .log = false,
                    .set = {{"pc", std::format("0x{:x}", both.address(to))}}};
      };
      Told told(both, {leads("main2", "handler", 0), leads("handler", "main2", 0)});
      both.run(10'000, slice);
      REQUIRE(both.system->stopped());
      CHECK(both.system->failure().find("<main2> to ") != std::string::npos);
      CHECK(both.system->failure().find("<handler> and back, for ever") != std::string::npos);
      if (!stopped) stopped = both.system->stopped_at();
      CHECK(both.system->stopped_at() == *stopped);

      Working ends(quantum);  // four times there and back, and then main2 is executed
      Told few(ends, {leads("main2", "handler", 4), leads("handler", "main2", 4), {.on = Hook::On::Call, .what = {"work"}}});
      ends.run(10'000, slice);
      CHECK_FALSE(ends.system->stopped());
      CHECK(few.count("call: second: work(") == 10);

      Working chain(quantum);  // each a new place, though the first core stands where it stood
      const auto on = [&](uint32_t from, uint32_t to) {
        return Hook{.on = Hook::On::Address, .what = {std::format("0x{:x}", from)},
                    .set = {{"pc", std::format("0x{:x}", to)}}};
      };
      const uint32_t first = chain.address("main2"), handler = chain.address("handler");
      Told led(chain, {on(first, handler), on(handler, handler + 4), on(handler + 4, handler + 8), on(handler + 8, first + 4)});
      chain.run(10'000, slice);
      CHECK_FALSE(chain.system->stopped());
      CHECK(led.count("address: second: ") == 4);
    }
  }
}

TEST_CASE("cores: a debugger and a hook watch a variable that the second core stores to") {
  constexpr auto kWrite = Core::Watch::Write;
  const Hook watch{.on = Hook::On::Watch, .what = {std::format("0x{:x}", kCell)}, .name = "cell", .reads = false};
  for (const Time quantum : kQuanta) {
    for (const bool debugger_first : {false, true}) {
      CAPTURE(quantum);
      CAPTURE(debugger_first);
      const auto build = [&](Pair& pair) {
        pair.at(0, 1, Code().poke(kReleases, 1).stay());
        Code five = Code().set(4, kCell).set(5, 5);
        pair.at(1, 1, five.store(5, 4).raw({0x3D01, 0xD1FC}).stay());  // str r5, [r4]; subs r5, #1; bne
        pair.start();
      };
      const auto both = [&](Told& told) {
        if (!debugger_first) told.hooks.add(watch);
        REQUIRE(told.pair.system->set_watchpoint(kCell, 4, kWrite, true));
        if (debugger_first) told.hooks.add(watch);
      };
      Pair together(quantum), without_hook(quantum), without_debugger(quantum);
      build(together), build(without_hook), build(without_debugger);
      Told all(together, {}), debugger(without_hook, {}), hook(without_debugger, {});
      both(all);
      CHECK(all.stops(2000, 1) == 5);
      CHECK(all.said.size() == 5);
      CHECK(all.count("hook: cell: second: write") + all.count("hook: second: cell: write") == 5);

      both(debugger);
      debugger.hooks.remove("cell");
      CHECK(debugger.stops(2000, 1) == 5);
      CHECK(debugger.said.empty());

      both(hook);
      REQUIRE(without_debugger.system->set_watchpoint(kCell, 4, kWrite, false));
      CHECK(hook.stops(2000, 1) == 0);
      CHECK(hook.said.size() == 5);
    }
  }
}

TEST_CASE("cores: the second core returns from a call at once, and the first doesn't notice") {
  Working both(1000);
  both.system->set_breakpoint(both.address("work"), true);
  while (both.system->present_core() != 1 || !both.system->at_breakpoint()) REQUIRE(both.system->run(10'000) == System::Stop::Breakpoint);
  const Calls calls(both.firmware);
  const auto registers = [&](size_t core) {
    std::vector<uint64_t> all;
    for (size_t n = 0; n < 16; ++n) all.push_back(both.system->core(core).read_register(n));
    return all;
  };
  std::vector<uint64_t> first = registers(0), second = registers(1);
  REQUIRE(second[14] != first[14]);
  const ElfImage::Symbol work = *calls.at(both.address("work"));
  CHECK(calls.leave(*both.system, work, 42, 1) == "");
  second[0] = 42, second[1] = 0, second[15] = second[14] & ~1u;
  CHECK(registers(0) == first);
  CHECK(registers(1) == second);
}

TEST_CASE("cores: a hook goes while the second core's call, or its return, is told") {
  for (const Time quantum : kQuanta) {
    for (const char* const last : {"call: second", "return: second"}) {
      std::vector<std::string> first_said;
      for (const Time slice : kSlices) {
        CAPTURE(quantum);
        CAPTURE(last);
        CAPTURE(slice);
        Working both(quantum), plain(quantum);
        Told told(both, {{.on = Hook::On::Call, .what = {"work"}, .log_return = true}});
        told.heard = [&] {
          if (told.count(last) != 0) told.hooks.remove("");
        };
        both.run(10'000, slice);
        plain.run(10'000);
        CHECK(told.count(last) == 1);
        CHECK(told.said.back().find(last) != std::string::npos);
        if (first_said.empty()) first_said = told.said;
        CHECK(told.said == first_said);
        if (quantum == 1) CHECK(difference(both.system->save(), plain.system->save()) == "");
      }
    }
  }
}

TEST_CASE("cores: a snapshot has the hooks that wait for the second core's return") {
  const std::vector<Hook> wanted{{.on = Hook::On::Call, .what = {"work"}, .log_return = true}};
  for (const Time quantum : kQuanta) {
    Working whole(quantum);
    Told all(whole, wanted);
    whole.run(10'000);
    REQUIRE(all.count("return: second") == 10);
    size_t waited = 0;
    for (Time cut = 20; cut < 220; cut += 3) {
      CAPTURE(quantum);
      CAPTURE(cut);
      Working first(quantum), second(quantum);
      Told before(first, wanted), after(second, {}, /*attached=*/false);
      first.run(cut);
      waited += before.count("call: second") != before.count("return: second") ? 1 : 0;
      StateIo saving;
      before.hooks.state(saving);
      const std::vector<uint8_t> hooks = saving.take();
      second.system->restore(first.system->save());
      StateIo restoring(hooks);
      after.hooks.state(restoring);
      after.hooks.attach(*second.system);
      second.run(10'000);
      std::vector<std::string> said = before.said;
      said.insert(said.end(), after.said.begin(), after.said.end());
      CHECK(said == all.said);
    }
    CHECK(waited > 10);
  }
}

TEST_CASE("cores: two cores with stacks at the same address return from calls of their own") {
  const BoardSpec board{.name = "twins", .core = {.type = "cortex-m4", .hz = 1'000'000'000, .name = "first"},
                        .other_cores = {{.type = "cortex-m4", .hz = 500'000'000, .name = "second"}},
                        .memories = {{"code", 0, 0x1000, false},
                                     {.name = "own_a", .base = kRam, .size = 0x400, .cores = {0}},
                                     {.name = "own_b", .base = kRam, .size = 0x400, .cores = {1}}}};
  std::vector<uint32_t> vectors(16);
  vectors[0] = kRam + 0x400, vectors[1] = 0x101;
  Firmware firmware;
  firmware.image.machine = ElfImage::kArm;
  firmware.image.segments = {{0, Pair::bytes_of(vectors), false},
                             {0x100, Pair::bytes_of(Code().set(5, kRam + 0x100).load(6, 5).set(4, 0x201).raw({0x47A0}).stay().halfwords), true},  // blx r4
                             {0x200, Pair::bytes_of(Code().nops(20).give_back().halfwords), true}};
  firmware.image.symbols.push_back({"work", 0x200, 42, ElfImage::Symbol::Kind::Function});
  Console console;
  System system(board, firmware.image, console);
  std::vector<std::string> said;
  Hooks hooks(firmware, board, [&](Time, std::string_view label, uint32_t, std::string text) {
    said.push_back(std::format("{}: {}", label, text));
  });
  hooks.add({.on = Hook::On::Call, .what = {"work"}, .log_return = true});
  hooks.add({.on = Hook::On::Watch, .what = {"0x20000100"}, .name = "own"});
  hooks.attach(system);
  REQUIRE(system.bus(0).write(kRam + 0x100, 4, 0xA));
  REQUIRE(system.bus(1).write(kRam + 0x100, 4, 0xB));
  system.run(1000);
  const auto own = std::ranges::stable_partition(said, [](const std::string& text) { return !text.starts_with("hook: own: "); });
  REQUIRE(own.size() == 2);
  CHECK(own[0].starts_with("hook: own: first: read 0x20000100 = 0xa, "));
  CHECK(own[1].starts_with("hook: own: second: read 0x20000100 = 0xb, "));
  said.erase(own.begin(), own.end());
  REQUIRE(said.size() == 4);
  CHECK(said[0].starts_with("call: first: work("));
  CHECK(said[1].starts_with("call: second: work("));
  CHECK(said[2].starts_with("return: first: work = "));
  CHECK(said[2].ends_with(" after 21 ns"));
  CHECK(said[3].starts_with("return: second: work = "));
  CHECK(said[3].ends_with(" after 42 ns"));
}

namespace {

// The second core stores once to a page that is the first one's: it may have to wait.
struct Waiting : Pair {
  explicit Waiting(Time quantum) : Pair(quantum) {
    at(0, 1, Code().set(4, kCell).set(5, kReleases).set(6, 1).store(0, 4, 4).store(6, 5).load(0, 4, 4).store(0, 4, 4).back(2));
    at(1, 1, Code().set(4, kCell).set(5, 7).nops(20).store(5, 4).nops(1).stay());
    store = image.symbols[1].address + 2 * (4 + 4 + 20);
    start();
  }
  uint32_t store = 0;
};

}  // namespace

TEST_CASE("cores: an instruction that waits for another core has its breakpoint, and its hook, once") {
  for (const Time quantum : kQuanta) {
    std::vector<std::string> first_said;
    for (const Time slice : kSlices) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Waiting hooked(quantum), debugged(quantum);
      Told told(hooked, {{.on = Hook::On::Address, .what = {std::format("0x{:x}", hooked.store)}}});
      hooked.run(5000, slice);
      CHECK(hooked.word(kCell) == 7);
      CHECK(told.said.size() == 1);
      if (first_said.empty()) first_said = told.said;
      CHECK(told.said == first_said);
      if (slice != 0) continue;
      debugged.system->set_breakpoint(debugged.store, true);
      CHECK(Told(debugged, {}).stops(5000, 1) == 1);
      CHECK(debugged.word(kCell) == 7);
    }
  }
}

TEST_CASE("cores: a RISC-V hart that waits for another stops at its breakpoint once") {
  using namespace costar::target::riscv::test;
  constexpr uint32_t kStore = kCode + 0x200;
  Program p;
  p({csrr(t0, 0xF14), bne(t0, zero, 0x100 - 4)}).li(a0, kData);
  p({sw(a1, a0, 4), lw(a2, a0, 4), addi(a1, a1, 1), 0xFF5F'F06F}).at(kCode + 0x100);  // j back to the store
  p.li(a0, kData)({addi(a1, zero, 7)}).at(kStore)({sw(a1, a0, 0), kNop, kSelf});
  for (const Time quantum : kQuanta) {
    for (const bool translated : {false, true}) {
      if (translated && !can_translate()) continue;
      CAPTURE(quantum);
      CAPTURE(translated);
      Recorder out;
      System system(two_harts("rv32imac_zicsr", quantum), p.image(), out);
      if (translated) system.use(translation_of(system));
      system.set_breakpoint(kStore, true);
      int stops = 0;
      for (; system.run(5000) == System::Stop::Breakpoint; ++stops) CHECK(system.core(1).pc() == kStore);
      CHECK(stops == 1);
      CHECK(system.bus().peek(kData, 4) == 7);
    }
  }
}

TEST_CASE("cores: a snapshot of an instruction that waits doesn't tell its hook again") {
  constexpr Time kQuantum = 1000;
  for (const Time cut : {60, 100, 500, 990}) {
    CAPTURE(cut);
    Waiting first(kQuantum), second(kQuantum);
    const std::vector<Hook> wanted{{.on = Hook::On::Address, .what = {std::format("0x{:x}", first.store)}}};
    Told before(first, wanted), after(second, {}, /*attached=*/false);
    first.run(cut);
    REQUIRE(before.said.size() == 1);
    CHECK(first.word(kCell) == 0);
    StateIo saving;
    before.hooks.state(saving);
    const std::vector<uint8_t> hooks = saving.take();
    second.system->restore(first.system->save());
    StateIo restoring(hooks);
    after.hooks.state(restoring);
    after.hooks.attach(*second.system);
    second.run(5000);
    CHECK(after.said.empty());
    CHECK(second.word(kCell) == 7);
  }
}

namespace {

// The first core lets the second go and sleeps.  The second stores three times at
// kCell what work(7) returns, which is 7, and sleeps then too.
struct Asking : Pair {
  explicit Asking(Time quantum) : Pair(quantum), work(next) {
    image.segments.push_back({work, bytes_of(Code().nops(2).give_back().halfwords), true});
    next += 0x40;
    at(0, 1, Code().poke(kReleases, 1).raw({0xBF30, 0xE7FD}));
    at(1, 1, Code().nops(20).set(4, work | 1).set(5, 3).set(6, kCell)
                 .raw({0x2007, 0x47A0}).store(0, 6).raw({0x3D01, 0xD1FA, 0xBF30, 0xE7FD}));  // movs; blx; str; subs; bne
    image.symbols.push_back({"work", work, 6, ElfImage::Symbol::Kind::Function});
    image.symbols.push_back({"cell", kCell, 4, ElfImage::Symbol::Kind::Object});
    start();
  }
  uint64_t argument() { return system->core(1).read_register(0); }
  uint32_t work;
};

// What goes on where it was stopped, or on another machine.
std::vector<uint8_t> state_of(Hooks& hooks) {
  StateIo io;
  hooks.state(io);
  return io.take();
}
void go_on(Told& told, const std::vector<uint8_t>& hooks, const std::vector<uint8_t>& system) {
  told.pair.system->restore(system);
  StateIo io(hooks);
  told.hooks.state(io);
  told.hooks.attach(*told.pair.system);
}

const Hook kNote{.on = Hook::On::Call, .what = {"work"}, .name = "note", .log_return = true};
const Hook kAnswer{.on = Hook::On::Call, .what = {"work"}, .name = "answer", .arguments = {{"0", "7"}}, .result = 42};

}  // namespace

TEST_CASE("cores: while the first sleeps, the second one's calls are answered, and a debugger sees them and what they store") {
  const Hook watch{.on = Hook::On::Watch, .what = {"cell"}, .name = "stored", .reads = false};
  for (const Time quantum : kQuanta) {
    for (const Time slice : kSlices) {
      CAPTURE(quantum);
      CAPTURE(slice);
      Asking plain(quantum), debugged(quantum);
      Told alone(plain, {kNote, kAnswer, watch}), told(debugged, {kNote, kAnswer, watch});
      plain.run(3000, slice);
      CAPTURE(alone.said);
      CHECK(alone.count("note: second: work(") == 3);
      CHECK(alone.count("answer: second: work(") == 3);
      CHECK(alone.count("note: second: work = 0x2a after 0 ns") == 3);
      CHECK(alone.count("<cell> = 0x2a, before 0x") == 3);
      CHECK(alone.said.size() == 12);

      System& system = *debugged.system;
      system.set_breakpoint(debugged.work, true);
      REQUIRE(system.set_watchpoint(kCell, 4, Core::Watch::Write, true));
      size_t calls = 0, stores = 0;
      for (Time until = 0; until < 3000;) {
        until = slice == 0 ? 3000 : std::min<Time>(3000, until + slice);
        while (system.run(until) == System::Stop::Breakpoint) {
          REQUIRE(system.present_core() == 1);
          CHECK(system.core(0).idle_cycles() == UINT64_MAX);
          if (system.core(1).pc() == debugged.work) {
            ++calls;
            CHECK(debugged.argument() == 7);  // the hook that answers hasn't yet
            CHECK(told.count("note: second: work(") == calls);
            CHECK(told.count("answer: ") == calls - 1);
          } else {
            ++stores;
            CHECK(debugged.word(kCell) == 42);
            CHECK(told.count("stored: ") == stores);
          }
        }
      }
      CHECK(calls == 3);
      CHECK(stores == 3);
      CHECK(told.said == alone.said);
      CHECK(difference(system.save(), plain.system->save()) == "");
    }
  }
}

TEST_CASE("cores: the second core's call is answered while the first is where no caller is, and not the other way round") {
  for (const unsigned handles : {0u, 1u}) {
    CAPTURE(handles);
    Pair pair(1000);
    const uint32_t work = pair.next;
    pair.at(handles, 16 + 3, Code().raw({0xBF30, 0xE7FD}));  // sleeps for ever, called by nobody
    pair.image.symbols.back().name = "work";
    const Code call = Code().set(0, 0).set(4, work | 1).nops(100).raw({0x47A0}).set(6, kCell).store(0, 6).stay();
    const Code enter = Code().poke(kIser, 1 << 3).poke(kIser + 0x100, 1 << 3).stay();
    pair.at(0, 1, Code().poke(kReleases, 1).then(handles == 0 ? enter : call)).at(1, 1, handles == 1 ? enter : call);
    pair.start();
    Told told(pair, {{.on = Hook::On::Call, .what = {"work"}, .after = 1, .result = 42}});
    pair.run(5000);
    CHECK(told.count(handles == 0 ? "call: second: work(" : "call: first: work(") == 1);
    CHECK(pair.word(kCell) == 42);
  }
}

TEST_CASE("cores: a snapshot with the second core stopped by a debugger knows which hooks have been told") {
  // What changes the hooks at the second call, for when that place is over.
  const auto changes = [](Told& told, size_t said) {
    told.heard = [&told, said] {
      if (said + told.said.size() != 4) return;
      told.hooks.remove("answer");
      told.hooks.add({.on = Hook::On::Call, .what = {"work"}, .name = "added"});
    };
  };
  for (const Time quantum : kQuanta) {
    Asking whole(quantum);
    Told all(whole, {kNote, kAnswer});
    changes(all, 0);
    whole.run(3000);
    REQUIRE(all.said[3].find("note: second: work(") != std::string::npos);
    CHECK(all.count("answer: ") == 2);
    CHECK(all.count("added: ") == 1);
    CHECK(whole.word(kCell) == 7);
    for (int stops = 1; stops <= 3; ++stops) {
      CAPTURE(quantum);
      CAPTURE(stops);
      Asking first(quantum), second(quantum);
      Told before(first, {kNote, kAnswer}), after(second, {}, /*attached=*/false);
      changes(before, 0);
      first.system->set_breakpoint(first.work, true);
      for (int stop = 0; stop < stops; ++stop) REQUIRE(first.system->run(3000) == System::Stop::Breakpoint);
      REQUIRE(first.system->present_core() == 1);
      changes(after, before.said.size());
      go_on(after, state_of(before.hooks), first.system->save());
      second.run(3000);
      std::vector<std::string> said = before.said;
      said.insert(said.end(), after.said.begin(), after.said.end());
      CHECK(said == all.said);
      CHECK(difference(second.system->save(), whole.system->save()) == "");
    }
  }
}

TEST_CASE("cores: a snapshot in the middle of the second core's circle knows how far round it is") {
  for (const Time quantum : kQuanta) {
    Working whole(quantum);
    const auto on = [&](const char* from, const char* to) {
      return Hook{.on = Hook::On::Address, .what = {from}, .set = {{"pc", std::format("0x{:x}", whole.address(to))}}};
    };
    const std::vector<Hook> round{on("main2", "handler"), on("handler", "work"), on("work", "main2")};
    Told all(whole, round);
    whole.run(10'000);
    REQUIRE(whole.system->stopped());
    for (int stops = 1; stops <= 4; ++stops) {
      CAPTURE(quantum);
      CAPTURE(stops);
      Working first(quantum), second(quantum);
      Told before(first, round), after(second, {}, /*attached=*/false);
      first.system->set_breakpoint(first.address("handler"), true);
      for (int stop = 0; stop < stops; ++stop) {
        if (first.system->run(10'000) != System::Stop::Breakpoint) break;
      }
      if (first.system->stopped()) continue;
      go_on(after, state_of(before.hooks), first.system->save());
      second.run(10'000);
      CHECK(second.system->failure() == whole.system->failure());
      std::vector<std::string> said = before.said;
      said.insert(said.end(), after.said.begin(), after.said.end());
      CHECK(said == all.said);
    }
  }
}

TEST_CASE("cores: hooks, breakpoints and watchpoints see every turn of a loop on either core, also from a snapshot in it") {
  struct Seen {
    std::vector<std::string> said;
    std::vector<uint8_t> state;
    uint64_t skipped = 0;
  };
  // Two cores that wait, until `middle` with nobody looking; then all look at the very
  // loops that the cores are in, and a snapshot goes on in a machine that knows others.
  const auto look = [](unsigned seed, Time quantum, bool skips, bool translated) {
    Pair pairs[] = {Pair(quantum), Pair(quantum)};
    for (Pair& pair : pairs) {
      for (const unsigned core : {0u, 1u}) pair.at(core, 1, waiting_program(seed, core)).at(core, 16 + 7, waiting_handler(core));
      System& system = pair.start();
      if (translated) system.use(translation_of(system));
      for (const unsigned core : {0u, 1u}) system.core(core).skip_loops(skips);
    }
    Pair &pair = pairs[0], &later = pairs[1];
    const Time middle = 3000 + 1234 * (seed % 7);
    pair.run(middle);
    later.run(middle + 5000);
    const uint32_t places[] = {pair.system->core(0).pc(), pair.system->core(1).pc()};
    const unsigned hooked = seed % 2;
    const auto place = [](uint32_t address) { return std::vector<std::string>{std::format("0x{:x}", address)}; };
    std::vector<Hook> hooks = {{.on = Hook::On::Address, .what = place(places[hooked]), .name = "here", .after = seed % 3}};
    if (seed % 3 == 0) hooks.push_back({.on = Hook::On::Watch, .what = place(kCell), .name = "word", .size = 4});
    Told before(pair, hooks), after(later, {}, /*attached=*/false);

    Seen seen;
    const auto stops = [&seen](Pair& pair, Time end, int most) {
      while (most-- > 0 && pair.system->run(end) == System::Stop::Breakpoint) {
        const size_t core = pair.system->present_core();
        seen.said.push_back(std::format("{} {} {:x}", core, pair.system->core(core).cycles(), pair.system->core(core).pc()));
      }
    };
    pair.system->set_breakpoint(places[1 - hooked], true);
    stops(pair, middle + 2000, 1 + static_cast<int>(seed % 5));
    go_on(after, state_of(before.hooks), pair.system->save());
    later.system->set_breakpoint(places[1 - hooked], true);
    stops(later, middle + 4000, 100'000);
    later.system->set_breakpoint(places[1 - hooked], false);
    after.hooks.remove("here");
    after.hooks.remove("word");
    stops(later, middle + 30'000, 1);

    for (const Told* const told : {&before, &after}) seen.said.insert(seen.said.end(), told->said.begin(), told->said.end());
    seen.state = later.system->save();
    seen.skipped = later.system->core(0).skipped() + later.system->core(1).skipped();
    return seen;
  };
  const bool translates = can_translate();
  uint64_t skipped = 0, said = 0;
  for (const Time quantum : {Time{1}, Time{100}, Time{1000}}) {
    for (unsigned seed = 0; seed < 14; ++seed) {
      CAPTURE(quantum);
      CAPTURE(seed);
      const Seen every_turn = look(seed, quantum, false, false);
      CHECK(every_turn.skipped == 0);
      said += every_turn.said.size();
      for (const bool translated : {false, true}) {
        if (translated && !(translates && seed < 3)) continue;
        CAPTURE(translated);
        const Seen fast = look(seed, quantum, true, translated);
        REQUIRE(fast.said == every_turn.said);
        REQUIRE(difference(every_turn.state, fast.state) == "");
        skipped += fast.skipped;
      }
    }
  }
  CHECK(said > 5'000);
  CHECK(skipped > 50'000);
}

TEST_CASE("cores: hooks change though a core was put in reset where a debugger had stopped it") {
  Pair pair(1);  // with a longer quantum the second core would go on to its end
  const uint32_t work = pair.next;
  const auto call = [&](unsigned after) { return Code().set(0, 7).set(4, work | 1).nops(after).raw({0x47A0, 0x47A0}).stay(); };
  pair.image.segments.push_back({work, Pair::bytes_of(Code().give_back().halfwords), true});
  pair.next += 0x40;
  pair.at(0, 1, Code().poke(kReleases, 1).then(call(300))).at(1, 1, call(10));
  pair.image.symbols.push_back({"work", work, 2, ElfImage::Symbol::Kind::Function});
  System& system = pair.start();
  Told told(pair, {kNote, {.on = Hook::On::Call, .what = {"work"}, .name = "answer", .result = 42}});
  told.heard = [&] { told.hooks.remove("note"); };
  system.set_breakpoint(work, true);
  REQUIRE(system.run(3000) == System::Stop::Breakpoint);
  REQUIRE(system.present_core() == 1);
  REQUIRE(told.count("note: second: ") == 1);
  system.set_breakpoint(work, false);
  REQUIRE(system.bus().write(kReleases, 4, 0x101));  // by the debugger, before the core has met the second hook
  pair.run(3000);
  REQUIRE(system.in_reset(1));
  CHECK(told.count("note: ") == 1);
  CHECK(told.count("answer: first: ") == 2);
  CHECK(told.count("answer: ") == 2);
}

TEST_CASE("cores: each access of an interrupt's entry and return is told once") {
  // The second core sleeps, and SysTick wakes it: its handler's first instruction may have to wait for the first
  // core, and the core sleeps on when it returns.  SysTick is slow enough for no two entries to be chained.
  for (const Time quantum : kQuanta) {
    for (const bool translated : {false, true}) {
      if (translated && !can_translate()) continue;
      CAPTURE(quantum);
      CAPTURE(translated);
      Pair pair(quantum);
      pair.at(0, 1, Code().poke(kReleases, 1).set(4, kCell).store(0, 4, 4).load(0, 4, 4).back(2));
      pair.at(1, 1, Code().poke(0xE000'ED10, 2).poke(0xE000'E014, 3000).poke(0xE000'E018, 0).poke(0xE000'E010, 7).set(4, kCell)
                        .raw({0xBF30, 0xE7FD}));
      pair.at(1, 15, Code().store(4, 4).give_back());
      System& system = pair.start();
      const std::string place = std::format("0x{:x}", kRam + 0x3000 - 4);  // of xPSR in the frame
      Told told(pair, {{.on = Hook::On::Watch, .what = {place}, .name = "pushed", .reads = false},
                       {.on = Hook::On::Watch, .what = {place}, .name = "popped", .writes = false},
                       {.on = Hook::On::Interrupt, .what = {"*"}, .name = "entered"}});
      if (translated) system.use(translation_of(system));
      pair.run(40'000);
      const size_t entered = told.count("entered: ");
      CHECK(entered > 10);
      CHECK(told.count("pushed: ") == entered);
      CHECK(told.count("popped: ") == entered);
    }
  }
}

TEST_CASE("cores: a hook may set a register that only another core has, if that is the one that comes by") {
  for (const char* second : {"m33", "m4"}) {
    CAPTURE(std::string(second));
    Pair pair(1000, second);
    pair.at(0, 1, Code().poke(kReleases, 1).raw({0xBF30, 0xE7FD})).at(1, 1, Code().raw({0xBF30, 0xE7FD}));
    const std::string place = std::format("0x{:x}", pair.image.symbols.back().address);
    System& system = pair.start();
    const std::vector<Hook> hooks = {{.on = Hook::On::Address, .what = {place}, .set = {{"msplim", "0x20000100"}}}};
    if (std::string(second) == "m4") {
      CHECK_THROWS_WITH_AS(Told(pair, hooks), "a hook sets register msplim, which this core doesn't have", std::invalid_argument);
      continue;
    }
    Told told(pair, hooks);
    pair.run(1000);
    const auto& registers = system.core(1).registers();
    const auto limit = std::ranges::find(registers, "msplim", &Core::Register::name);
    REQUIRE(limit != registers.end());
    CHECK(system.core(1).read_register(static_cast<size_t>(limit - registers.begin())) == 0x2000'0100);
  }
}

TEST_CASE("cores: a hook that goes while DMA is told about is gone, though every core sleeps") {
  for (const bool two : {false, true}) {
    CAPTURE(two);
    Pair pair(1000);
    pair.at(0, 1, Code().poke(kMoves, 100).raw({0xBF30, 0xE7FD})).at(1, 1, Code().raw({0xBF30, 0xE7FD}));
    pair.single = !two;
    pair.start();
    Told told(pair, {{.on = Hook::On::Access, .what = {"probe"}, .name = "one"}, {.on = Hook::On::Access, .what = {"probe"}, .name = "two"}});
    told.heard = [&] { told.hooks.remove("one"); };
    pair.run(1050);
    CHECK(pair.reports().size() == 10);
    CHECK(told.count("one: ") == 1);
    CHECK(told.count("two: ") == 10);
  }
}

TEST_CASE("cores: memory that another core has isn't where no model is") {
  struct Everywhere final : Bus::Elsewhere {
    bool read(uint32_t, unsigned, uint32_t& value) override { return value = 0xE15E, true; }
    bool write(uint32_t, unsigned, uint32_t) override { return true; }
    std::optional<uint32_t> peek(uint32_t, unsigned) const override { return 0xE15E; }
  } everywhere;
  constexpr uint32_t kLast = kRam + 0x1'0000 - 2;  // two bytes of memory, and two of nothing
  Pair pair(1000);
  pair.at(0, 1, Code().poke(kLast - 2, 1).stay()).at(1, 1, Code().stay());
  System& system = pair.start();
  pair.run(500);
  for (const size_t core : {0u, 1u}) {
    CAPTURE(core);
    Bus& bus = system.bus(core);
    bus.set_elsewhere(&everywhere);
    CHECK_FALSE(bus.peek(kLast, 4));
    CHECK(bus.peek(kLast + 2, 4) == 0xE15E);
    uint32_t value = 0;
    CHECK_FALSE(bus.write(kLast, 4, 0));
    CHECK_FALSE(bus.read(kLast, 4, value));
    bus.set_elsewhere(nullptr);
  }
}

TEST_CASE("cores: each has a profile of its own") {
  Working run(1);
  std::string events;
  Timeline timeline([&](std::string_view text) { events += text; });
  Profile first(run.firmware, run.board, "pair", {.shortest = 0}, &timeline, 0, 0);
  Profile second(run.firmware, run.board, "pair", {.shortest = 0}, &timeline, 0, 1);
  first.attach(*run.system);
  second.attach(*run.system);
  run.run(10'000);
  std::ostringstream folded, report;
  for (Profile* profile : {&first, &second}) {
    profile->detach();
    profile->write_folded(folded);
    profile->write_report(report);
  }
  const std::string text = folded.str();
  CAPTURE(text);
  CAPTURE(report.str());
  // Six NOPs and the return, each a cycle here.
  CHECK(text.find("pair;first;startup;main1;work 140\n") != std::string::npos);
  CHECK(text.find("pair;second;startup;main2;work 70\n") != std::string::npos);
  CHECK(text.find("pair;second;[") != std::string::npos);
  CHECK(text.find("];handler 6\n") != std::string::npos);
  CHECK(report.str().find("pair, first: 0.010000 ms, of which 0.000000 ms") != std::string::npos);
  CHECK(report.str().find("pair, second: 0.010000 ms, of which 0.009") != std::string::npos);
  CHECK(events.find("\"second: running\"") != std::string::npos);
  CAPTURE(events.substr(0, 1500));
  CHECK(events.find("\"tid\":10001,\"ts\":0.000,\"dur\":0.004,\"name\":\"held in reset\"") != std::string::npos);
}

// ── Board files ───────────────────────────────────────────────────────

TEST_CASE("cores: a board file lists them, and what each sees") {
  const std::filesystem::path dir = std::filesystem::temp_directory_path() / std::format("costar-cores-{}", std::random_device{}());
  std::filesystem::create_directories(dir);
  const auto load = [&](const std::string& text) {
    std::ofstream(dir / "board.toml") << text;
    return load_board(dir / "board.toml");
  };
  const std::string cores = "quantum_ns = 250\n[core.big]\ntype = \"cortex-m7\"\nhz = 400_000_000\n"
                            "[core.little]\ntype = \"cortex-m4\"\nheld_in_reset = true\n";
  const BoardSpec board = load(cores + "[memory.itcm]\nbase = 0\nsize = 0x10000\ncores = [\"big\"]\n"
                                       "[memory.boot]\nbase = 0\nsize = 0x400\ncores = [\"little\"]\n"
                                       "[peripheral.x]\ntype = \"stm32-gpio\"\nbase = 0x40000000\nsize = 0x400\n"
                                       "irq_cores = [\"little\", \"big\"]\n");
  CHECK(board.quantum == 250);
  CHECK(board.core.name == "big");
  REQUIRE(board.other_cores.size() == 1);
  CHECK(board.other_cores[0].held_in_reset);
  CHECK(board.memories[0].cores == CoreList{0});
  CHECK(board.memories[1].cores == CoreList{1});
  CHECK(board.peripherals[0].cores.empty());
  CHECK(board.peripherals[0].irq_cores == CoreList{1, 0});
  CHECK_THROWS_WITH(load(cores + "[memory.a]\nbase = 0\nsize = 0x400\n[memory.b]\nbase = 0\nsize = 0x400\ncores = [\"big\"]\n"),
                    doctest::Contains("[memory.b] overlaps a"));
  CHECK_THROWS_WITH(load(cores + "[memory.a]\nbase = 0\nsize = 0x400\ncores = [\"huge\"]\n"),
                    doctest::Contains("the board has no such core"));
  CHECK_THROWS_WITH(load(cores + "[core]\ntype = \"cortex-m4\"\n"), doctest::Contains("board.toml"));
  std::filesystem::remove_all(dir);
}

TEST_CASE("cores: a private memory is that core's only") {
  Pair pair(1);
  pair.at(0, 1, Code().poke(kReleases, 1).stay()).at(1, 1, Code().stay());
  // The same address, another memory for each core.
  BoardSpec board{.name = "views", .core = {.type = "cortex-m4", .hz = 1'000'000'000, .name = "a"},
                  .other_cores = {{.type = "cortex-m4", .hz = 1'000'000'000, .name = "b"}},
                  .memories = {{"code", 0, 0x1000, false},
                               {.name = "own_a", .base = kRam, .size = 0x400, .cores = {0}},
                               {.name = "own_b", .base = kRam, .size = 0x400, .cores = {1}}}};
  ElfImage image;
  image.machine = ElfImage::kArm;
  std::vector<uint32_t> vectors(16);
  vectors[0] = kRam + 0x400, vectors[1] = 0x101;
  image.segments.push_back({0, Pair::bytes_of(vectors), false});
  image.segments.push_back({0x100, Pair::bytes_of(Code().poke(kRam, 0x1234).stay().halfwords), true});
  image.segments.push_back({kRam + 8, {1, 2, 3, 4}, false});  // each has a copy in its own
  Console console;
  System system(board, image, console);
  system.bus(1).load(kRam + 4, std::vector<uint8_t>{7, 0, 0, 0});
  system.run(100);
  CHECK(system.bus(0).peek(kRam, 4) == 0x1234);
  CHECK(system.bus(1).peek(kRam, 4) == 0x1234);
  CHECK(system.bus(0).peek(kRam + 4, 4) == 0);
  CHECK(system.bus(1).peek(kRam + 4, 4) == 7);
  CHECK(system.bus(0).peek(kRam + 8, 4) == 0x0403'0201);
  CHECK(system.bus(1).peek(kRam + 8, 4) == 0x0403'0201);
}

// ── Deep sleep ────────────────────────────────────────────────────────

// Whatever wakes a core, and however long the slices are, the chip is awake before its next instruction.
// With several cores the chip's power control isn't told of one's sleep, so that the parts that all
// of them use go on.
TEST_CASE("cores: what an interrupt out of deep sleep does first reaches parts that sleep stopped") {
  constexpr uint32_t kScr = 0xE000'ED10;
  constexpr Time kToEachEvent = kNever;
  for (const unsigned sleeper : {0u, 1u}) {
    std::vector<uint8_t> expected;
    for (const bool alone : {true, false}) {
      if (alone && sleeper == 1) continue;
      expected.clear();
      for (const Time slice : {Time{0}, Time{1}, Time{7}, Time{1000}, kToEachEvent}) {
        CAPTURE(sleeper);
        CAPTURE(alone);
        CAPTURE(slice);
        Pair pair(64);
        pair.single = alone;
        pair.sleeper = sleeper;
        const Code sleeps = Code().poke(kScr, 4).poke(kIser, 1u << 9).poke(PowerControl::kBase, 1000).set(4, PowerControl::kStore).set(5, 1).wait_for_interrupt().stay();
        pair.at(sleeper, 1, sleeps).at(sleeper, 16 + 9, Code().store(5, 4).poke(kIser + 0x80, 1u << 9).give_back());
        if (sleeper == 1) pair.at(0, 1, Code().poke(kReleases, 1).stay());
        else if (!alone) pair.at(1, 1, Code().stay());
        System& system = pair.start();
        const auto& power = *dynamic_cast<PowerControl*>(system.find("power"));
        if (slice == kToEachEvent) {
          while (system.now() < 5000) system.run(std::clamp<Time>(system.next_event(), system.now() + 1, 5000));
        } else {
          pair.run(5000, slice);
        }
        CHECK(power.stored == 1);
        CHECK(power.changes == (alone ? 2 : 0));
        const std::vector<uint8_t> state = system.save();
        if (expected.empty()) expected = state;
        CHECK(difference(expected, state) == "");
      }
    }
  }
}
