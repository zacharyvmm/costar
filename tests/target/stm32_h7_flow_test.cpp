// The transfers of the H7's MDMA, SPI and ADC (and the ADC that the L4 shares with it), step by step.
// In each of their states: writes that concern something else, and a snapshot, change nothing; a stop
// ends them where the manual says, and what is set up next works, whatever the last setup left behind.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "costar_spi.h"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kAxiSram = 0x2400'0000, kD2Sram = 0x3000'0000;

using Values = std::vector<uint32_t>;

// What a test's firmware does, in steps of time.
struct Script {
  std::function<std::unique_ptr<TestBoard>()> make;
  Time step;
  unsigned steps;
  std::function<void(TestBoard&, unsigned step)> act;      // at the start of a step
  std::function<void(TestBoard&, unsigned step)> disturb;  // writes that concern something else
  std::function<Values(TestBoard&)> look;                  // without side effects
};

struct Disturbances {
  bool writes = false;
  bool snapshots = false;  // each step begins on another board, which was somewhere else
};

// What there is to see after each step.
std::vector<Values> run(const Script& script, Disturbances with) {
  std::unique_ptr<TestBoard> board = script.make(), other = script.make();
  std::vector<Values> seen;
  for (unsigned step = 0; step < script.steps; ++step) {
    script.act(*board, step);
    if (with.writes) script.disturb(*board, step);
    if (with.snapshots) {
      const std::vector<uint8_t> here = board->system().save();
      const std::set<unsigned> lines = board->core().lines;
      board->run_ns(5 * script.step + 17);
      other->system().restore(here);
      other->core().lines = lines;  // which the test's core doesn't save
      std::swap(board, other);
    }
    board->run_ns(script.step);
    Values now = script.look(*board);
    now.insert(now.end(), board->core().lines.begin(), board->core().lines.end());
    seen.push_back(std::move(now));
  }
  return seen;
}

void check_undisturbed(const Script& script) {
  const std::vector<Values> alone = run(script, {});
  for (const Disturbances with : {Disturbances{.writes = true}, Disturbances{.snapshots = true}, Disturbances{true, true}}) {
    CAPTURE(with.writes);
    CAPTURE(with.snapshots);
    const std::vector<Values> seen = run(script, with);
    const auto [expected, found] = std::ranges::mismatch(alone, seen);
    const auto same = expected - alone.begin();
    CAPTURE(same);  // steps, before the first that differs
    CHECK((expected == alone.end() && found == seen.end()));
  }
}

// ── MDMA ──────────────────────────────────────────────────────────────

constexpr uint32_t kMdmaError = 1, kMdmaAllDone = 2, kMdmaRepeatsDone = 4, kMdmaBlockDone = 8, kMdmaBufferDone = 16,
                   kMdmaRequested = 1u << 16;
constexpr uint32_t kSoftwareMode = 1u << 30, kSoftwareRequest = 1u << 16;
enum ServedByOne : uint32_t { kBuffer, kBlock, kRepeats, kList };

struct MdmaBoard : TestBoard {
  MdmaBoard() : TestBoard("nucleo_h743zi") { clock({"mdma"}); }

  // Words, both addresses going up, in buffers of `buffer` bytes.
  static uint32_t control(uint32_t buffer, ServedByOne served) {
    return 2 | 2u << 2 | 2u << 4 | 2u << 6 | 2u << 8 | 2u << 10 | (buffer - 1) << 18 | served << 28;
  }
  // What HAL_MDMA_Init and HAL_MDMA_Start write; CMAR and CMDR stay as they were.
  void set_up(unsigned channel, uint32_t control, uint32_t from, uint32_t to, uint32_t block, uint32_t list = 0) {
    const std::string c = "mdma.C" + std::to_string(channel);
    write(c + "CR", 0);
    write(c + "TCR", control);
    write(c + "TBR", 0);
    write(c + "BRUR", 0);
    write(c + "LAR", list);
    write(c + "BNDTR", block);
    write(c + "IFCR", 0x1F);
    write(c + "SAR", from);
    write(c + "DAR", to);
  }
};

uint32_t word(uint32_t index) { return 0x9E37'79B9 * (index + 1); }

// How many of the first `count` words were copied to `to`, which go in order.
uint32_t copied(TestBoard& board, uint32_t to, uint32_t count) {
  uint32_t done = 0;
  while (done < count && board.read(to + 4 * done) == word(done)) ++done;
  for (uint32_t i = done; i < count; ++i) CHECK(board.read(to + 4 * i) == 0);
  return done;
}

void fill(TestBoard& board, uint32_t at, uint32_t count) {
  for (uint32_t i = 0; i < count; ++i) board.write(at + 4 * i, word(i));
}

}  // namespace

TEST_CASE("stm32h7 mdma: a request by software writes no acknowledgement, whatever the last setup left in MAR") {
  MdmaBoard board;
  const uint32_t cause = kD2Sram + 0x100;
  board.write(cause, 0xDEAD'BEEF);
  fill(board, kAxiSram, 8);
  // For the end of DMA1's stream 0, which never comes.
  board.set_up(0, MdmaBoard::control(16, kBlock), kAxiSram, kD2Sram, 32);
  board.write("mdma.C0MAR", cause);
  board.write("mdma.C0MDR", 0x5555'5555);
  board.write("mdma.C0CR", 1);
  board.run_us(1);
  // Now by software.
  board.set_up(0, MdmaBoard::control(16, kBlock) | kSoftwareMode, kAxiSram, kD2Sram, 32);
  board.write("mdma.C0CR", 1);
  board.write("mdma.C0CR", 1 | kSoftwareRequest);
  board.wait("mdma.C0ISR", kMdmaAllDone, kMdmaAllDone, 100);
  CHECK(copied(board, kD2Sram, 8) == 8);
  CHECK(board.read(cause) == 0xDEAD'BEEF);
}

TEST_CASE("stm32h7 mdma: other channels' registers and snapshots don't disturb a transfer, in any of its states") {
  for (const ServedByOne served : {kBuffer, kBlock, kRepeats, kList}) {
    CAPTURE(served);
    const uint32_t control = MdmaBoard::control(32, served) | kSoftwareMode, element = kAxiSram + 0x1000;
    check_undisturbed({
        .make = [=] {
          auto board = std::make_unique<MdmaBoard>();
          fill(*board, kAxiSram, 64);
          // Twice 100 bytes, the source going on from there and the destination too; then 40 more.
          const Values next = {control, 40, kAxiSram + 200, kD2Sram + 200, 0, 0, 0, 0, 0, 0};
          for (uint32_t i = 0; i < next.size(); ++i) board->write(element + 4 * i, next[i]);
          board->set_up(2, control, kAxiSram, kD2Sram, 100 | 1u << 20, element);
          board->write("mdma.C2CR", 1 | 0x1Eu << 1 | 1u << 6);
          return board;
        },
        .step = 50,
        .steps = 90,
        .act = [](TestBoard& board, unsigned step) {
          if (step % 10 == 0) board.write("mdma.C2CR", board.read("mdma.C2CR") | kSoftwareRequest);
          if (step == 35) board.write("mdma.C2IFCR", 0x1E);
        },
        .disturb = [](TestBoard& board, unsigned step) {
          board.write("mdma.C1IFCR", 0x1F);
          board.write("mdma.C2IFCR", 0);
          board.write("mdma.C3TCR", step << 18);
          board.write("mdma.C3MAR", kD2Sram + 4 * step);
          board.write("mdma.C4BNDTR", 64);
          board.write("mdma.C4CR", step % 2);  // on, but nobody asks
          if ((board.read("mdma.C2CR") & 1) == 0) return;
          board.write("mdma.C2BNDTR", 4);  // on, so this is ignored
          board.write("mdma.C2DAR", kD2Sram + 0x800);
          board.write("mdma.C2CR", (board.read("mdma.C2CR") & ~(3u << 6)) | (step % 4) << 6);  // and so is this
        },
        .look = [](TestBoard& board) {
          return Values{board.read("mdma.C2ISR"), board.read("mdma.C2CR"),  board.read("mdma.C2BNDTR"), board.read("mdma.C2SAR"),
                        board.read("mdma.C2DAR"), board.read("mdma.C2ESR"), copied(board, kD2Sram, 64)};
        },
    });
  }
}

TEST_CASE("stm32h7 mdma: switched off at any time it ends its buffer, and goes on from there when it is on again") {
  constexpr uint32_t kBytes = 200, kBufferSize = 32;
  unsigned stopped_in_buffer = 0;
  for (unsigned step = 0; step < 40; ++step) {
    CAPTURE(step);
    MdmaBoard board;
    fill(board, kAxiSram, 64);
    // Two blocks of 100 bytes, one after the other.
    board.set_up(0, MdmaBoard::control(kBufferSize, kRepeats) | kSoftwareMode, kAxiSram, kD2Sram, 100 | 1u << 20);
    board.write("mdma.C0CR", 1);
    board.write("mdma.C0CR", 1 | kSoftwareRequest);
    board.run_ns(50 * step);
    const bool was_on = (board.read("mdma.C0CR") & 1) != 0;
    board.write("mdma.C0CR", 0);
    if (was_on && (board.read("mdma.C0CR") & 1) != 0) {
      ++stopped_in_buffer;
      CHECK((board.read("mdma.C0ISR") & kMdmaAllDone) == 0);
    }
    board.wait("mdma.C0CR", 1, 0, 1, 10);
    CHECK((board.read("mdma.C0ISR") & (kMdmaAllDone | kMdmaError | kMdmaRequested)) == kMdmaAllDone);
    const uint32_t done = copied(board, kD2Sram, 64);
    CHECK((done * 4 % 100 % kBufferSize == 0 || done * 4 == kBytes));
    board.run_us(5);
    CHECK(copied(board, kD2Sram, 64) == done);
    if (done * 4 == kBytes) continue;

    // The rest of this block, and the whole of the other.
    CHECK((board.read("mdma.C0BNDTR") & 0x1'FFFF) == 100 - done * 4 % 100);
    board.write("mdma.C0IFCR", 0x1F);
    board.write("mdma.C0CR", 1);
    board.run_us(1);
    CHECK(copied(board, kD2Sram, 64) == done);  // with a new request only
    board.write("mdma.C0CR", 1 | kSoftwareRequest);
    board.run_us(5);
    CHECK(copied(board, kD2Sram, 64) == kBytes / 4);
    CHECK((board.read("mdma.C0ISR") & 0x1F) == (kMdmaAllDone | kMdmaRepeatsDone | kMdmaBlockDone | kMdmaBufferDone));

    // And another setup has nothing of this one.
    board.set_up(0, MdmaBoard::control(64, kBlock) | kSoftwareMode, kAxiSram, kD2Sram + 0x400, 64);
    board.write("mdma.C0CR", 1);
    board.write("mdma.C0CR", 1 | kSoftwareRequest);
    board.run_us(5);
    CHECK(copied(board, kD2Sram + 0x400, 64) == 16);
  }
  CHECK(stopped_in_buffer > 10);
}

TEST_CASE("stm32h7 mdma: a channel of a higher priority goes first, but not before the end of a buffer") {
  MdmaBoard board;
  fill(board, kAxiSram, 64);
  board.set_up(0, MdmaBoard::control(64, kBlock) | kSoftwareMode, kAxiSram, kD2Sram, 256);
  board.set_up(5, MdmaBoard::control(32, kBlock) | kSoftwareMode, kAxiSram, kD2Sram + 0x400, 64);
  board.write("mdma.C0CR", 1);
  board.write("mdma.C5CR", 1 | 2u << 6);
  board.write("mdma.C0CR", 1 | kSoftwareRequest);
  board.run_ns(50);
  board.write("mdma.C5CR", 1 | 2u << 6 | kSoftwareRequest);
  std::vector<std::array<uint32_t, 2>> steps;
  for (int i = 0; i < 400; ++i) {
    board.run_ns(20);
    const std::array now{copied(board, kD2Sram, 64), copied(board, kD2Sram + 0x400, 64)};
    if (steps.empty() || steps.back() != now) steps.push_back(now);
  }
  CHECK(steps == std::vector<std::array<uint32_t, 2>>{{0, 0}, {16, 0}, {16, 8}, {16, 16}, {32, 16}, {48, 16}, {64, 16}});
}

TEST_CASE("stm32h7 mdma: a request by hardware that ends before it is served is remembered") {
  MdmaBoard board;
  board.clock({"dma2"});
  fill(board, kAxiSram, 64);
  // Channel 1 is busy for a while, and channel 0 is for the end of DMA2's stream 0.
  board.set_up(1, MdmaBoard::control(128, kBlock) | kSoftwareMode, kAxiSram, kD2Sram + 0x400, 256);
  board.set_up(0, MdmaBoard::control(16, kBlock), kAxiSram, kD2Sram, 16);
  board.write("mdma.C0TBR", 8);
  board.write("mdma.C0CR", 1);
  board.write("mdma.C1CR", 1);
  board.write("mdma.C1CR", 1 | kSoftwareRequest);
  CHECK((board.read("mdma.C0ISR") & kMdmaRequested) == 0);
  board.write("dma2.S0PAR", kD2Sram + 0x800);
  board.write("dma2.S0M0AR", kD2Sram + 0x810);
  board.write("dma2.S0NDTR", 1);
  board.write("dma2.S0CR", 2u << 6 | 2u << 11 | 2u << 13 | 1);
  board.wait("dma2.LISR", 1u << 5, 1u << 5, 1, 10);
  REQUIRE((board.read("mdma.C1CR") & 1) != 0);
  board.write("dma2.LIFCR", 0x3F);
  CHECK((board.read("mdma.C0ISR") & kMdmaRequested) != 0);
  CHECK(copied(board, kD2Sram, 64) == 0);
  board.run_us(5);
  CHECK(copied(board, kD2Sram, 64) == 4);
  CHECK((board.read("mdma.C0ISR") & (kMdmaRequested | kMdmaAllDone)) == kMdmaAllDone);
}

TEST_CASE("stm32h7 mdma: each element of a list waits for its own request, and acknowledges that one") {
  constexpr uint32_t kElement = kAxiSram + 0x1000, kStream0Done = 1u << 5, kStream4Done = 1u << 5;
  constexpr uint32_t kFirst = 8, kSecond = 12;  // the ends of DMA2's streams 0 and 4
  for (const auto& [at0, at4] : {std::pair{2u, 30u}, {30u, 2u}, {2u, 3u}, {3u, 2u}}) {
    CAPTURE(at0);
    CAPTURE(at4);
    const uint32_t control = MdmaBoard::control(16, kBlock);
    const Script script{
        .make = [=] {
          auto board = std::make_unique<MdmaBoard>();
          board->clock({"dma2"});
          fill(*board, kAxiSram, 16);
          const Values next = {control, 32, kAxiSram + 32, kD2Sram + 32, 0, 0, kSecond, 0, board->address("dma2.HIFCR"), 0x3D};
          for (uint32_t i = 0; i < next.size(); ++i) board->write(kElement + 4 * i, next[i]);
          board->set_up(0, control, kAxiSram, kD2Sram, 32, kElement);
          board->write("mdma.C0TBR", kFirst);
          board->write("mdma.C0MAR", board->address("dma2.LIFCR"));
          board->write("mdma.C0MDR", 0x3D);
          board->write("mdma.C0CR", 1);
          for (const std::string stream : {"dma2.S0", "dma2.S4"}) {
            board->write(stream + "PAR", kD2Sram + 0x800);
            board->write(stream + "M0AR", kD2Sram + 0x810);
            board->write(stream + "NDTR", 1);
          }
          return board;
        },
        .step = 50,
        .steps = 60,
        .act = [=](TestBoard& board, unsigned step) {
          if (step == at0) board.write("dma2.S0CR", 2u << 6 | 2u << 11 | 2u << 13 | 1);
          if (step == at4) board.write("dma2.S4CR", 2u << 6 | 2u << 11 | 2u << 13 | 1);
        },
        .disturb = [](TestBoard& board, unsigned step) {
          board.write("mdma.C1MAR", kD2Sram + 0xC00);
          board.write("mdma.C1TBR", step % 16);
        },
        .look = [](TestBoard& board) {
          return Values{board.read("dma2.LISR"), board.read("dma2.HISR"), board.read("mdma.C0ISR"), board.read("mdma.C0TBR"),
                        board.read("mdma.C0MAR"), copied(board, kD2Sram, 16)};
        },
    };
    check_undisturbed(script);
    const std::vector<Values> seen = run(script, {.snapshots = true});
    // The first element is done with its own request alone, whose flag alone is cleared.
    const auto first = std::ranges::find_if(seen, [](const Values& v) { return v[5] == 8; });
    REQUIRE(first != seen.end());
    CHECK(static_cast<unsigned>(first - seen.begin()) >= at0);
    CHECK(((*first)[1] & kStream4Done) == (first - seen.begin() > at4 ? kStream4Done : 0));
    CHECK((seen.back()[0] & kStream0Done) == 0);
    CHECK((seen.back()[1] & kStream4Done) == 0);
    CHECK((seen.back()[2] & (kMdmaAllDone | kMdmaError)) == kMdmaAllDone);
    CHECK(seen.back()[5] == 16);
  }
}

TEST_CASE("stm32h7 mdma: a block that isn't a multiple of its items fails at the last of them") {
  MdmaBoard board;
  fill(board, kAxiSram, 4);
  board.set_up(0, MdmaBoard::control(4, kBlock) | kSoftwareMode, kAxiSram, kD2Sram, 6);
  board.write("mdma.C0CR", 1);
  board.write("mdma.C0CR", 1 | kSoftwareRequest);
  board.run_us(5);
  CHECK((board.read("mdma.C0ISR") & (kMdmaAllDone | kMdmaError)) == kMdmaError);
  CHECK(board.read("mdma.C0ESR") == (1u << 11 | 4));  // BSE, and where
  CHECK(copied(board, kD2Sram, 4) == 1);
  CHECK((board.read("mdma.C0CR") & 1) == 0);
}

// ── SPI ───────────────────────────────────────────────────────────────

namespace {

constexpr uint32_t kSpiOn = 1, kSuspendWhenFull = 1u << 8, kSpiStart = 1u << 9, kSpiSuspend = 1u << 10, kInternalSelect = 1u << 12;
constexpr uint32_t kMaster = 1u << 22, kSoftwareSelect = 1u << 26, kSelectOutput = 1u << 29, kReceiveOnly = 2u << 17;
constexpr uint32_t kEnd = 1u << 3, kSpiOverrun = 1u << 6, kModeFault = 1u << 9, kSuspended = 1u << 11;
constexpr uint32_t kSpiLine = 35;
constexpr Time kSpiFrame = 500;  // 8 bits at 16 MHz

struct SpiBoard : TestBoard {
  SpiBoard() : TestBoard("nucleo_h743zi", [](BoardSpec& b) { part_of(b, "spi1").params["loopback"] = true; }) {
    write("rcc.D2CCIP1R", 4u << 12);  // SPI1 to 3 on per_ck: 64 MHz
    clock({"spi1", "spi2"});
  }
  // What HAL_SPI_Init and the start of a transfer write.
  void start(uint32_t size, uint32_t config2 = 0, uint32_t control = 0) {
    const uint32_t select = (config2 & kSelectOutput) != 0 ? 0 : kSoftwareSelect;
    write("spi1.CR1", 0);
    write("spi1.CR1", kInternalSelect | control);
    write("spi1.CFG1", 7 | 7u << 16 | 1u << 28);
    write("spi1.CFG2", kMaster | select | config2);
    write("spi1.CR2", size);
    write("spi1.CR1", kInternalSelect | control | kSpiOn);
    if ((config2 & kReceiveOnly) != 0) return set("spi1.CR1", kSpiStart);
    for (uint32_t i = 0; i < std::min(size, 16u); ++i) write("spi1.TXDR", 0x10 + i, 1);
    set("spi1.CR1", kSpiStart);
  }
  uint32_t left() { return read("spi1.SR") >> 16; }  // CTSIZE
  Values received() {
    Values all;
    while ((read("spi1.SR") & 1) != 0) all.push_back(read("spi1.RXDR", 1));
    return all;
  }
};

Values counting(uint32_t size) {
  Values all;
  for (uint32_t i = 0; i < size; ++i) all.push_back(0x10 + i);
  return all;
}

}  // namespace

TEST_CASE("stm32 spi v3: a receiver with MASRX is suspended when its FIFO is full, until SUSPC") {
  SpiBoard board;
  board.write("spi1.IER", kEnd);  // EOTIE, which is for SUSP as well
  board.start(17, kReceiveOnly, kSuspendWhenFull);
  CHECK(board.wait("spi1.SR", kSuspended, kSuspended, 100, 10) == doctest::Approx(16 * kSpiFrame).epsilon(0.01));
  CHECK(board.irq(kSpiLine));
  CHECK((board.read("spi1.SR") & (kEnd | kSpiOverrun)) == 0);
  CHECK((board.read("spi1.CR1") & kSpiStart) != 0);
  CHECK(board.left() == 1);

  board.write("spi1.IFCR", kSuspended);  // there's no room yet
  CHECK((board.read("spi1.SR") & kSuspended) != 0);
  CHECK(board.irq(kSpiLine));
  board.read("spi1.RXDR");
  board.run_us(5);
  CHECK(board.left() == 1);  // reading isn't enough
  CHECK((board.read("spi1.SR") & kSuspended) != 0);
  board.write("spi1.IFCR", kSuspended);
  CHECK((board.read("spi1.SR") & kSuspended) == 0);
  CHECK_FALSE(board.irq(kSpiLine));
  CHECK(board.wait("spi1.SR", kEnd, kEnd, 100, 10) == doctest::Approx(kSpiFrame).epsilon(0.05));
  CHECK(board.irq(kSpiLine));
  CHECK(board.received().size() == 13);
  CHECK((board.read("spi1.SR") & kSpiOverrun) == 0);
  CHECK((board.read("spi1.CR1") & kSpiStart) == 0);

  // A transfer of just what fits isn't suspended.
  board.write("spi1.IFCR", 0xFF8);
  board.start(16, kReceiveOnly, kSuspendWhenFull);
  board.wait("spi1.SR", kEnd, kEnd, 100, 10);
  CHECK((board.read("spi1.SR") & kSuspended) == 0);
}

TEST_CASE("stm32 spi v3: MIDI is between data frames, and MSSI before the first") {
  struct Case {
    uint32_t config2, size;
    Time clocks;
  };
  constexpr auto midi = [](uint32_t clocks) { return clocks << 4; };
  for (const auto& [config2, size, clocks] : {Case{0, 2, 16}, Case{midi(15), 1, 8}, Case{midi(15), 2, 31}, Case{midi(4), 3, 32},
                                              Case{midi(15) | kReceiveOnly, 2, 31}, Case{kSelectOutput | 5, 2, 21},
                                              Case{kSelectOutput | 5 | midi(3), 3, 35}, Case{5, 2, 16}}) {
    CAPTURE(config2);
    CAPTURE(size);
    SpiBoard board;
    board.start(size, config2);
    const Time took = board.wait("spi1.SR", kEnd, kEnd, 100, 10);
    CHECK(took >= clocks * 125 / 2 - 10);
    CHECK(took <= clocks * 125 / 2 + 40);
  }
}

TEST_CASE("stm32 spi v3: NSS, MSSI and MIDI stand still while the clock is off") {
  constexpr Time kOff = 5'000;
  const auto make = [] {
    auto board = std::make_unique<TestBoard>("nucleo_h743zi", [](BoardSpec& b) {
      PeripheralSpec& spi = part_of(b, "spi1");
      spi.params["loopback"] = true;
      spi.params["cs"] = std::string("nss");
    });
    board->write("rcc.D2CCIP1R", 4u << 12);
    board->clock({"spi1"});
    board->write("spi1.CFG1", 7 | 2u << 28);                               // 64 MHz / 8
    board->write("spi1.CFG2", kMaster | kSelectOutput | 15 | 15u << 4);  // MSSI and MIDI: 15 clocks
    board->write("spi1.CR2", 2);
    board->write("spi1.CR1", kSpiOn);
    board->write("spi1.TXDR", 0x5251, 2);
    return board;
  };
  // When the frames begin on the bus, and NSS goes up, since the start.
  const auto times = [&](Time off_at, bool snapshots) {
    auto board = make();
    const Time start = board->now();
    std::vector<Time> seen;
    const auto collect = [&] {
      for (const TestBoard::Sent& sent : board->sent("spi1")) {
        if (sent.at >= start) seen.push_back(sent.at - start);
      }
    };
    const auto hop = [&] {
      if (!snapshots) return;
      collect();
      auto other = make();
      other->run_us(3);
      other->system().restore(board->system().save());
      other->sent("spi1").clear();
      board = std::move(other);
    };
    board->set("spi1.CR1", kSpiStart);
    board->run_ns(off_at);
    hop();
    if (off_at != 0) {
      board->clear("rcc.APB2ENR", 1u << 12);
      hop();
      board->run_ns(kOff);
      hop();
      board->set("rcc.APB2ENR", 1u << 12);
      hop();
    }
    board->run_us(20);
    collect();
    return seen;
  };
  const std::vector<Time> alone = times(0, false);
  REQUIRE(alone.size() == 3);
  CHECK(alone[0] == doctest::Approx(15 * 125).epsilon(0.02));
  CHECK(alone[1] == doctest::Approx((15 + 8 + 15) * 125).epsilon(0.02));
  CHECK(alone[2] == doctest::Approx((15 + 8 + 15 + 8) * 125).epsilon(0.02));
  for (const bool snapshots : {false, true}) {
    CAPTURE(snapshots);
    for (const Time off_at : {Time{1'000}, Time{2'400}, Time{3'800}, Time{5'250}}) {  // MSSI, a frame, MIDI, the other frame
      CAPTURE(off_at);
      const std::vector<Time> seen = times(off_at, snapshots);
      REQUIRE(seen.size() == 3);
      for (size_t i = 0; i < 3; ++i) {
        CHECK(static_cast<double>(seen[i]) == doctest::Approx(static_cast<double>(alone[i] + (alone[i] > off_at ? kOff : 0))).epsilon(0.02));
      }
    }
  }
}

TEST_CASE("stm32 spi v3: writes that don't concern it and snapshots don't disturb a transfer, in any of its states") {
  struct Case {
    std::string what;
    uint32_t size, config2, control;
  };
  for (const auto& [what, size, config2, control] :
       {Case{"both ways", 6, 0, 0}, Case{"with pauses", 6, kSelectOutput | 5 | 9u << 4 | 1u << 30, 0},
        Case{"held", 18, kReceiveOnly, kSuspendWhenFull}, Case{"held, with pauses", 18, kReceiveOnly | 9u << 4, kSuspendWhenFull}}) {
    CAPTURE(what);
    check_undisturbed({
        .make = [=] {
          auto board = std::make_unique<SpiBoard>();
          board->write("spi1.IER", kEnd | kSpiOverrun | kModeFault);
          board->start(size, config2, control);
          return board;
        },
        .step = 130,
        .steps = 160,
        .act = [](TestBoard& board, unsigned step) {
          if (step < 130 || step % 10 != 0) return;
          if (step == 130) board.read("spi1.RXDR");
          board.write("spi1.IFCR", kSuspended);
        },
        .disturb = [](TestBoard& board, unsigned step) {
          board.write("spi1.IFCR", kModeFault | 1u << 8);
          board.write("spi1.CR1", board.read("spi1.CR1"));
          board.write("spi1.IER", board.read("spi1.IER"));
          board.write("spi1.TXCRC", step);
          board.write("spi1.UDRDR", step);  // on, so these are ignored
          board.write("spi1.CFG2", step << 4);
          board.write("spi1.CFG1", (board.read("spi1.CFG1") & ~(7u << 28)) | (step % 8) << 28);
          board.write("spi2.CR1", 0);
          board.write("spi2.CFG1", step);
          board.read("spi1.SR");
        },
        .look = [](TestBoard& board) { return Values{board.read("spi1.SR"), board.read("spi1.CR1"), board.peek("spi1.RXDR")}; },
    });
  }
}

TEST_CASE("stm32 spi v3: suspended or switched off at any time, it does the next transfer as ever") {
  struct Case {
    std::string what;
    uint32_t size, config2, control;
  };
  for (const auto& [what, size, config2, control] :
       {Case{"both ways", 6, 7u << 4, 0}, Case{"held", 18, kReceiveOnly, kSuspendWhenFull}, Case{"starting", 3, kSelectOutput | 15, 0}}) {
    for (unsigned step = 0; step < 40; ++step) {
      for (const bool suspends : {true, false}) {
        CAPTURE(what);
        CAPTURE(step);
        CAPTURE(suspends);
        SpiBoard board;
        board.start(size, config2, control);
        board.run_ns(210 * step);
        if (suspends && (board.read("spi1.CR1") & kSpiStart) != 0) {
          board.set("spi1.CR1", kSpiSuspend);
          board.wait("spi1.CR1", kSpiStart, 0, 1, 10);  // within a data frame
          const uint32_t left = board.left();
          CHECK((board.read("spi1.SR") & (kSuspended | kEnd)) == (left == 0 ? kEnd : kSuspended));
          board.write("spi1.IFCR", kSuspended);
          board.run_us(5);
          CHECK(board.left() == left);
          if ((config2 & kReceiveOnly) == 0) CHECK(board.received() == counting(size - left));
        }
        // CR1.MASRX stays as it was, and concerns receivers only.
        board.clear("spi1.CR1", kSpiOn);
        CHECK((board.read("spi1.SR") & (1 | kSpiOverrun)) == 0);
        board.write("spi1.IFCR", 0xFF8);
        board.start(5, 0, control);
        CHECK(board.wait("spi1.SR", kEnd, kEnd, 100, 10) == doctest::Approx(5 * kSpiFrame).epsilon(0.02));
        CHECK(board.received() == counting(5));
        CHECK((board.read("spi1.SR") & (kSuspended | kSpiOverrun)) == 0);
      }
    }
  }
}

TEST_CASE("stm32 spi v3: what goes with SPE, what stays, and what may be written while it is on") {
  constexpr uint32_t kDmaEnables = 3u << 14, kLocked = 1u << 16;
  SpiBoard board;
  board.start(0);
  board.write("spi1.TXDR", 0x5A, 1);
  for (int i = 0; i < 17; ++i) board.run_us(1), board.write("spi1.TXDR", 0x5A, 1);
  board.run_us(1);
  CHECK((board.read("spi1.SR") & kSpiOverrun) != 0);  // full duplex isn't held up, with or without MASRX
  board.set("spi1.CFG1", kDmaEnables | 1u << 5);
  CHECK((board.read("spi1.CFG1") & (kDmaEnables | 0x1FFu << 5)) == kDmaEnables);
  board.clear("spi1.CFG1", kDmaEnables);
  board.set("spi1.CR1", kLocked);  // too late
  CHECK((board.read("spi1.CR1") & kLocked) == 0);
  board.clear("spi1.CR1", kSpiOn);
  CHECK((board.read("spi1.SR") & kSpiOverrun) == 0);

  // IOLOCK keeps CFG2 until SPE goes.
  board.set("spi1.CR1", kLocked);
  const uint32_t config2 = board.read("spi1.CFG2");
  board.write("spi1.CFG2", 0);
  CHECK(board.read("spi1.CFG2") == config2);
  board.set("spi1.CR1", kSpiOn);
  board.clear("spi1.CR1", kSpiOn);
  CHECK((board.read("spi1.CR1") & kLocked) == 0);

  // Another master: SSI says so.
  board.write("spi1.IER", kModeFault);
  board.set("spi1.CR1", kSpiOn);
  board.clear("spi1.CR1", kInternalSelect);
  CHECK((board.read("spi1.SR") & kModeFault) != 0);
  CHECK(board.irq(kSpiLine));
  CHECK((board.read("spi1.CR1") & kSpiOn) == 0);
  CHECK((board.read("spi1.CFG2") & kMaster) == 0);
  board.set("spi1.CR1", kInternalSelect | kSpiOn);
  CHECK((board.read("spi1.CR1") & kSpiOn) == 0);  // not before MODF is cleared
  board.write("spi1.IFCR", kModeFault);
  board.set("spi1.CR1", kSpiOn);
  CHECK((board.read("spi1.CR1") & kSpiOn) != 0);
}

TEST_CASE("stm32 spi v3: a slave without data sends what UDRCFG says, until UDR is cleared or SPE goes") {
  constexpr uint32_t kUnderrun = 1u << 5;
  struct Case {
    uint32_t behaviour;
    Frame sent;  // for four bytes, with two in the FIFO
  };
  for (const auto& [behaviour, sent] : {Case{0, {0x51, 0x52, 0xEE, 0xEE}}, Case{1, {0x51, 0x52, 0xA2, 0xA3}}, Case{2, {0x51, 0x52, 0x52, 0x52}}}) {
    CAPTURE(behaviour);
    TestBoard board("nucleo_h743zi");
    board.clock({"spi1"});
    board.write("spi1.CFG1", 7 | behaviour << 9);
    board.write("spi1.CFG2", kSoftwareSelect);
    board.write("spi1.UDRDR", 0xEE);
    board.write("spi1.IER", kUnderrun);
    board.write("spi1.CR1", kSpiOn);
    board.write("spi1.TXDR", 0x5251, 2);
    const auto exchange = [&](uint8_t tag) {
      board.receive("spi1", {0, tag, 3, 0, 4, 0, 4, 0xA1, 0xA2, 0xA3, 0xA4});
      board.run_us(50);
      const Frame reply = board.sent("spi1").back().frame;
      return Frame(reply.begin() + 3, reply.end());
    };
    CHECK(exchange(1) == sent);
    CHECK((board.read("spi1.SR") & kUnderrun) != 0);
    CHECK(board.irq(kSpiLine));
    CHECK(board.read("spi1.RXDR") == 0xA4A3'A2A1);
    // New data waits for UDRC.
    board.write("spi1.TXDR", 0x6463'6261);
    CHECK(exchange(2)[0] != 0x61);
    board.write("spi1.IFCR", kUnderrun);
    CHECK_FALSE(board.irq(kSpiLine));
    CHECK(exchange(3) == Frame{0x61, 0x62, 0x63, 0x64});
    exchange(4);
    CHECK((board.read("spi1.SR") & kUnderrun) != 0);
    board.clear("spi1.CR1", kSpiOn);
    CHECK((board.read("spi1.SR") & kUnderrun) == 0);
  }
}

TEST_CASE("stm32 spi v3: the end of the chip select ends a slave's request, with the data frame it is in") {
  constexpr uint32_t kTransmitted = 1u << 12;
  TestBoard board("nucleo_h743zi");
  board.clock({"spi1"});
  board.write("spi1.CFG1", 7);
  board.write("spi1.CFG2", kSoftwareSelect);
  board.write("spi1.IER", kEnd);  // for EOT, SUSP and TXC
  board.write("spi1.CR1", kSpiOn);
  board.receive("spi1", {0, 1, COSTAR_SPI_SELECT, 0, 3, 0, 3, 0x11, 0x22, 0x33});
  board.run_us(10);  // slave_hz: 1 MHz
  CHECK(board.read("spi1.RXDR", 1) == 0x11);
  CHECK((board.read("spi1.SR") & kTransmitted) == 0);
  CHECK_FALSE(board.irq(kSpiLine));
  CHECK(board.sent("spi1").empty());
  board.receive("spi1", {0, 2, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
  REQUIRE(board.sent("spi1").size() == 1);  // nobody waits for the other's answer
  CHECK(board.sent("spi1")[0].frame == Frame{0, 2, COSTAR_SPI_OK});
  CHECK((board.read("spi1.SR") & (kTransmitted | 1)) == kTransmitted);  // and no RXP
  CHECK(board.irq(kSpiLine));
  board.write("spi1.IFCR", 0xFF8);
  board.write("spi1.TXDR", 0xA5, 1);
  board.receive("spi1", {0, 3, COSTAR_SPI_SELECT, 0, 1, 0, 1, 0x44});
  REQUIRE(board.sent("spi1").size() == 2);
  CHECK(board.sent("spi1")[1].frame == Frame{0, 3, COSTAR_SPI_OK, 0xA5});
  board.run_us(25);
  CHECK(board.read("spi1.RXDR", 1) == 0x44);
  CHECK((board.read("spi1.SR") & 1) == 0);
  CHECK(board.sent("spi1").size() == 2);
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 spi v3: a slave takes a master's data in whole data frames of its own size only") {
  for (const uint32_t bits : {8u, 12u, 16u, 24u, 32u}) {
    for (const uint8_t length : {1, 2, 3, 4, 6}) {
      CAPTURE(bits);
      CAPTURE(length);
      TestBoard board("nucleo_h743zi");
      board.clock({"spi1"});
      board.write("spi1.CFG1", bits - 1);
      board.write("spi1.CFG2", kSoftwareSelect);
      board.write("spi1.CR1", kSpiOn);
      Frame request{0, 1, COSTAR_SPI_SELECT, 0, length, 0, length};
      request.resize(request.size() + length, 0x11);
      board.receive("spi1", request);
      board.run_us(50);
      const bool fits = bits % 8 == 0 && length % (bits / 8) == 0;
      CHECK(board.system().stopped() == !fits);
      CHECK(board.unsupported("another size than the slave's") == !fits);
      const uint32_t first = length < 4 ? (1u << 8 * length) - 1 : ~0u;  // of an access: 4 bytes, or one frame of 3
      if (fits) CHECK(board.read("spi1.RXDR") == (0x1111'1111 & (bits == 24 ? 0xFF'FFFF : first)));
    }
  }
}

// What HAL_SPI_TransmitReceive_DMA() writes with CRCCalculation: it leaves the CRC to TSIZE.
TEST_CASE("stm32 spi v3: after the data of a DMA the CRC is sent and compared, and stays out of memory") {
  constexpr uint32_t kSize = 20, kCrcError = 1u << 7, kCrcOn = 1u << 22, kDmaIn = 1u << 14, kDmaOut = 1u << 15;
  constexpr uint32_t kIn = kAxiSram + 0x100;
  for (const uint32_t crc_bits : {8u, 16u}) {
    for (const bool is_wrong : {false, true}) {
      CAPTURE(crc_bits);
      CAPTURE(is_wrong);
      SpiBoard board;
      board.clock({"dma1"});
      for (uint32_t i = 0; i < kSize; ++i) board.write(kAxiSram + i, 0x31 + i, 1);
      board.write(kIn + kSize, 0xEE, 1);
      const uint32_t receive_crc_begins_with_ones = 1u << 14;  // and the other with zeros: they differ
      board.write("spi1.CR1", kInternalSelect | (is_wrong ? receive_crc_begins_with_ones : 0));
      board.write("spi1.CFG1", 7 | (crc_bits - 1) << 16 | kCrcOn | 1u << 28);
      board.write("spi1.CFG2", kMaster | kSoftwareSelect);
      const uint32_t polynomial = crc_bits == 8 ? 0x07 : 0x1021;
      board.write("spi1.CRCPOLY", polynomial | 1u << crc_bits);
      board.write("spi1.CR2", kSize);
      board.write("dmamux1.C0CR", 37);  // spi1_rx
      board.write("dmamux1.C1CR", 38);  // spi1_tx
      board.write("dma1.S0PAR", board.address("spi1.RXDR"));
      board.write("dma1.S0M0AR", kIn);
      board.write("dma1.S0NDTR", kSize);
      board.write("dma1.S0CR", 1u << 10 | 1);
      board.set("spi1.CFG1", kDmaIn);
      board.write("dma1.S1PAR", board.address("spi1.TXDR"));
      board.write("dma1.S1M0AR", kAxiSram);
      board.write("dma1.S1NDTR", kSize);
      board.write("dma1.S1CR", 1u << 10 | 1u << 6 | 1);
      board.set("spi1.CFG1", kDmaOut);
      board.set("spi1.CR1", kSpiOn);
      board.set("spi1.CR1", kSpiStart);
      const Time took = board.wait("spi1.SR", kEnd, kEnd, 100, 10);
      CHECK(took == doctest::Approx((kSize + crc_bits / 8) * kSpiFrame).epsilon(0.02));

      uint32_t crc = 0;
      for (uint32_t i = 0; i < kSize; ++i) {
        crc ^= (0x31 + i) << (crc_bits - 8);
        for (int n = 0; n < 8; ++n) crc = (crc << 1 ^ ((crc >> (crc_bits - 1) & 1) != 0 ? polynomial : 0)) & ((1u << crc_bits) - 1);
        CHECK(board.read(kIn + i, 1) == 0x31 + i);
      }
      CHECK(board.read("spi1.TXCRC") == crc);
      CHECK((board.read("spi1.RXCRC") == crc) == !is_wrong);
      CHECK(((board.read("spi1.SR") & kCrcError) != 0) == is_wrong);
      CHECK(board.read(kIn + kSize, 1) == 0xEE);
      CHECK(board.read("dma1.S0NDTR") == 0);
    }
  }
}

TEST_CASE("stm32 spi v3: a slave's CRC follows TSIZE data frames, and its master's is compared") {
  constexpr uint32_t kCrcError = 1u << 7, kCrcOn = 1u << 22;
  const auto with_crc = [](Frame data) {  // of 8 bits, by CRCPOLY's reset value
    uint8_t crc = 0;
    for (const uint8_t byte : data) {
      crc ^= byte;
      for (int n = 0; n < 8; ++n) crc = static_cast<uint8_t>(crc << 1 ^ ((crc & 0x80) != 0 ? 0x07 : 0));
    }
    data.push_back(crc);
    return data;
  };
  for (const bool spoilt : {false, true}) {
    CAPTURE(spoilt);
    TestBoard board("nucleo_h743zi");
    board.clock({"spi1"});
    board.write("spi1.CFG1", 7 | 7u << 16 | kCrcOn);
    board.write("spi1.CFG2", kSoftwareSelect);
    board.write("spi1.CR2", 3);
    board.write("spi1.CR1", kSpiOn);
    for (const uint8_t byte : {0x31, 0x32, 0x93}) board.write("spi1.TXDR", byte, 1);
    Frame request{0, 1, COSTAR_SPI_SELECT, 0, 4, 0, 4};
    for (const uint8_t byte : with_crc({0xA5, 0x0F, 0x77})) request.push_back(byte);
    if (spoilt) request.back() ^= 1;
    board.receive("spi1", request);
    board.run_us(50);
    REQUIRE(board.sent("spi1").size() == 1);
    const Frame reply = board.sent("spi1")[0].frame;
    CHECK(Frame(reply.begin() + COSTAR_SPI_REPLY_HEADER, reply.end()) == with_crc({0x31, 0x32, 0x93}));
    CHECK((board.read("spi1.SR") & (kEnd | kSpiOverrun | kCrcError)) == (spoilt ? kEnd | kCrcError : kEnd));
    CHECK(board.read("spi1.RXDR") == 0x77'0FA5);  // the CRC isn't in the FIFO
    CHECK((board.read("spi1.SR") & 1) == 0);
  }
}

// ── ADC ───────────────────────────────────────────────────────────────

namespace {

constexpr uint32_t kDone = 1u << 2, kSequenceDone = 1u << 3, kAdcOverrun = 1u << 4, kInjectedDone = 1u << 5, kInjectedSequenceDone = 1u << 6,
                   kWatchdog = 1u << 7, kSampled = 1u << 1;
constexpr uint32_t kAdcStart = 1u << 2, kInjectedStart = 1u << 3, kAdcStop = 1u << 4, kInjectedStop = 1u << 5;
constexpr uint32_t kOneShotDma = 1, kOverwrites = 1u << 12, kContinuous = 1u << 13, kWaits = 1u << 14,
                   kDiscontinuous = 1u << 16, kInjectedDiscontinuous = 1u << 20;
constexpr uint32_t kTriggersSamples = 1u << 9;  // CFGR2.TROVS

// ADC1 with 1650 mV on channel 4, 825 on 5, 2475 on 6 and 1 on 7.
struct AdcBoard : TestBoard {
  explicit AdcBoard(bool h7_) : TestBoard(h7_ ? "nucleo_h743zi" : "nucleo_l476rg"), h7(h7_), hz(h7_ ? 32'000'000 : 4'000'000) {
    clock({"adc1", "dma1"});
    write("adc_common.CCR", 1u << 16);  // 64 MHz / 2, or 4 MHz
    write("adc1.CR", 1u << 28);
    run_us(20);
    write("adc1.ISR", 1);
    set("adc1.CR", 1);
    wait("adc1.ISR", 1, 1);
    if (h7) write("adc1.PCSEL", 0xF0);
    static constexpr std::array<uint32_t, 4> kMillivolts = {1650, 825, 2475, 1};
    for (uint32_t i = 0; i < 4; ++i) input("adc1", 4 + i, kMillivolts[i]);
  }
  void ranks(std::vector<uint32_t> channels) {
    uint32_t value = static_cast<uint32_t>(channels.size()) - 1;
    for (uint32_t i = 0; i < channels.size(); ++i) value |= channels[i] << 6 * (i + 1);
    write("adc1.SQR1", value);
  }
  void inject(uint32_t channel) { write("adc1.JSQR", channel << (h7 ? 9 : 8)); }
  uint32_t full(uint32_t millivolts) const { return static_cast<uint32_t>(uint64_t{millivolts} * (h7 ? 65536 : 4096) / 3300); }
  // The shortest conversions of full resolution: 1.5 + 8.5 clocks, or 2.5 + 12.5.
  Time conversion() const { return Time{h7 ? 10u : 15u} * 1'000'000'000 / hz; }
  Time step() const { return conversion() * 2 / 5; }
  uint32_t oversampling(uint32_t log2, uint32_t shift) const {
    return 1 | (h7 ? ((1u << log2) - 1) << 16 : (log2 - 1) << 2) | shift << 5;
  }

  const bool h7;
  const uint64_t hz;
};

}  // namespace

TEST_CASE("stm32h7 adc: the last item of a DMA in one-shot mode ends a continuous scan") {
  AdcBoard board(true);
  const auto start_dma = [&](uint32_t count) {
    board.write("dma1.S0CR", 0);
    board.write("dma1.LIFCR", 0x3D);
    board.write("dma1.S0PAR", board.address("adc1.DR"));
    board.write("dma1.S0M0AR", kAxiSram);
    board.write("dma1.S0NDTR", count);
    board.write("dma1.S0CR", 1u << 10 | 2u << 11 | 2u << 13 | 1);
  };
  board.write("dmamux1.C0CR", 9);
  board.ranks({4, 5});
  board.write("adc1.CFGR", kOneShotDma | kContinuous);
  start_dma(1);
  board.set("adc1.CR", kAdcStart);
  board.run_us(100);
  CHECK(board.read(kAxiSram) == 32768);
  CHECK(board.peek("adc1.DR") == 32768);
  CHECK((board.read("adc1.ISR") & (kAdcOverrun | kDone | kSequenceDone)) == 0);
  board.set("adc1.CR", kAdcStop);
  CHECK((board.read("adc1.CR") & (kAdcStart | kAdcStop)) == 0);

  // Again, from the first rank on.
  start_dma(3);
  board.set("adc1.CR", kAdcStart);
  board.run_us(100);
  for (const auto& [i, expected] : {std::pair{0u, 32768u}, {1u, 16384u}, {2u, 32768u}}) CHECK(board.read(kAxiSram + 4 * i) == expected);
  CHECK(board.peek("adc1.DR") == 32768);
  CHECK((board.read("adc1.ISR") & kAdcOverrun) == 0);
}

// RM0433 and RM0394, "Auto-injection mode": "the JAUTO sequence is stopped upon DMA Transfer Complete event".
TEST_CASE("stm32 adc v3: the last item of a one-shot DMA also ends the injected conversions that follow by themselves") {
  constexpr uint32_t kInjectedFollow = 1u << 25;
  for (const bool h7 : {true, false}) {
    for (const uint32_t items : {1u, 2u, 3u}) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(h7);
        CAPTURE(items);
        CAPTURE(snapshots);
        auto board = std::make_unique<AdcBoard>(h7);
        const uint32_t memory = h7 ? kAxiSram : 0x2000'0000;
        if (h7) {
          board->write("dmamux1.C0CR", 9);
          board->write("dma1.S0PAR", board->address("adc1.DR"));
          board->write("dma1.S0M0AR", memory);
          board->write("dma1.S0NDTR", items);
          board->write("dma1.S0CR", 1u << 10 | 2u << 11 | 2u << 13 | 1);
        } else {
          board->write("dma1.CPAR1", board->address("adc1.DR"));
          board->write("dma1.CMAR1", memory);
          board->write("dma1.CNDTR1", items);
          board->write("dma1.CCR1", 1u << 7 | 2u << 8 | 2u << 10 | 1);
        }
        board->ranks({4});
        board->inject(5);
        board->write("adc1.CFGR", kOneShotDma | kContinuous | kInjectedFollow);
        board->set("adc1.CR", kAdcStart);
        if (items > 1) {
          board->wait("adc1.ISR", kInjectedSequenceDone, kInjectedSequenceDone, 1000, 10);
          CHECK(board->read("adc1.JDR1") == board->full(825));
          board->write("adc1.ISR", kInjectedSequenceDone);
        }
        board->run_ns((2 * (items > 1 ? items - 2 : 0) + 1) * board->conversion() + board->conversion() / 3);
        if (snapshots) {
          auto other = std::make_unique<AdcBoard>(h7);
          other->run_us(7);
          other->system().restore(board->system().save());
          board = std::move(other);
        }
        CHECK(board->read(memory + 4 * (items - 1)) == board->full(1650));  // the last item is there
        board->write("adc1.ISR", kInjectedDone | kInjectedSequenceDone);
        board->run_us(100);
        CHECK((board->read("adc1.ISR") & (kInjectedDone | kInjectedSequenceDone)) == 0);
        CHECK(board->read("adc1.JDR1") == (items > 1 ? board->full(825) : 0));

        // Nor does it leave anything behind: what is started next is converted.
        board->set("adc1.CR", kAdcStop);
        board->write("adc1.CFGR", 0);
        board->set("adc1.CR", kInjectedStart);
        board->run_us(100);
        CHECK((board->read("adc1.ISR") & kInjectedSequenceDone) != 0);
      }
    }
  }
}

// "until a valid acquisition": the converter's triggers go on, and no DMA takes what they give.
TEST_CASE("stm32 adc v3: after the last item of a one-shot DMA a trigger starts no injected conversions, until the DMA does again") {
  constexpr uint32_t kInjectedFollow = 1u << 25, kRises = 1u << 10, kTim2 = 11;
  for (const bool h7 : {true, false}) {
    for (const bool snapshots : {false, true}) {
      CAPTURE(h7);
      CAPTURE(snapshots);
      auto board = std::make_unique<AdcBoard>(h7);
      const auto hop = [&] {
        if (!snapshots) return;
        auto other = std::make_unique<AdcBoard>(h7);
        other->run_us(7);
        other->system().restore(board->system().save());
        board = std::move(other);
      };
      const auto start_dma = [&] {
        if (h7) {
          board->write("dma1.S0CR", 0);
          board->write("dma1.LIFCR", 0x3D);
          board->write("dma1.S0NDTR", 1);
          board->write("dma1.S0CR", 1u << 10 | 2u << 11 | 2u << 13 | 1);
        } else {
          board->write("dma1.CCR1", 0);
          board->write("dma1.CNDTR1", 1);
          board->write("dma1.CCR1", 1u << 7 | 2u << 8 | 2u << 10 | 1);
        }
      };
      const auto trigger = [&] {
        board->write("tim2.EGR", 1);
        board->run_us(50);
        hop();
        const uint32_t flags = board->read("adc1.ISR") & (kInjectedDone | kInjectedSequenceDone);
        board->write("adc1.ISR", kInjectedDone | kInjectedSequenceDone);
        return flags != 0;
      };
      board->clock({"tim2"});
      board->write("tim2.CR2", 2u << 4);  // TRGO: an update
      if (h7) board->write("dmamux1.C0CR", 9);
      board->write(h7 ? "dma1.S0PAR" : "dma1.CPAR1", board->address("adc1.DR"));
      board->write(h7 ? "dma1.S0M0AR" : "dma1.CMAR1", h7 ? kAxiSram : 0x2000'0000);
      board->ranks({4});
      board->inject(5);
      board->write("adc1.CFGR", kOneShotDma | kInjectedFollow | kRises | kTim2 << (h7 ? 5 : 6));
      start_dma();
      board->set("adc1.CR", kAdcStart);
      hop();
      CHECK_FALSE(trigger());  // the DMA's last item
      CHECK_FALSE(trigger());
      CHECK_FALSE(trigger());
      CHECK(board->read("adc1.JDR1") == 0);
      start_dma();
      CHECK_FALSE(trigger());  // its last item again

      // With the DMA's requests off, they follow each time.
      board->set("adc1.CR", kAdcStop);
      board->clear("adc1.CFGR", kOneShotDma);
      board->set("adc1.CR", kAdcStart);
      CHECK(trigger());
      CHECK(trigger());
      CHECK(board->read("adc1.JDR1") == board->full(825));
    }
  }
}

namespace {

// One conversion's result, and whether the watchdog minds it with this upper threshold.
struct Watched {
  uint32_t result;
  bool minded;
  bool operator==(const Watched&) const = default;
};

Watched convert_below(AdcBoard& board, uint32_t high) {
  board.write(board.h7 ? "adc1.HTR1" : "adc1.TR1", board.h7 ? high : high << 16);
  board.write("adc1.ISR", ~0u);
  board.set("adc1.CR", kAdcStart);
  board.wait("adc1.ISR", kDone, kDone, 1000);
  const bool minded = (board.read("adc1.ISR") & kWatchdog) != 0;
  return {board.read("adc1.DR"), minded};
}

}  // namespace

TEST_CASE("stm32 adc v3: oversampling rounds to the nearest, without offsets, and the watchdog sees the upper 12 bits") {
  AdcBoard board(false);
  board.ranks({4});
  board.write("adc1.CFGR", 1u << 23 | kOverwrites);
  board.write("adc1.OFR1", 1u << 31 | 4u << 26 | 100);
  board.write("adc1.CFGR2", board.oversampling(4, 0));
  CHECK(convert_below(board, 2047) == Watched{32768, true});
  CHECK(convert_below(board, 2048) == Watched{32768, false});
  board.write("adc1.CFGR2", board.oversampling(1, 2));
  board.input("adc1", 4, 6);  // 7 of 4096
  CHECK(convert_below(board, 4095) == Watched{4, false});  // 14 / 4 = 3.5
}

TEST_CASE("stm32h7 adc: the watchdog sees the whole sum when oversampling, the data register the rounded rest") {
  AdcBoard h7(true);
  h7.ranks({4});
  h7.write("adc1.CFGR", 1u << 23 | kOverwrites);
  h7.write("adc1.CFGR2", h7.oversampling(1, 2));
  CHECK(convert_below(h7, 40'000) == Watched{16384, true});  // two samples of 32768
  CHECK(convert_below(h7, 65'535) == Watched{16384, true});
  CHECK(convert_below(h7, 65'536) == Watched{16384, false});
  h7.ranks({7});
  CHECK(convert_below(h7, 0x3FF'FFFF) == Watched{10, false});  // 2 * 19 / 4 = 9.5
}

TEST_CASE("stm32h7 adc: without OVRMOD eight results wait to be read, and OVR stops the ninth and the DMA") {
  AdcBoard board(true);
  board.ranks({4, 5, 6});
  board.write("adc1.CFGR", kContinuous);
  board.set("adc1.CR", kAdcStart);
  board.run_ns(8 * board.conversion() + board.step());
  CHECK((board.read("adc1.ISR") & kAdcOverrun) == 0);
  board.run_ns(board.conversion());
  CHECK((board.read("adc1.ISR") & kAdcOverrun) != 0);
  board.run_us(10);
  static constexpr std::array<uint32_t, 3> kRanks = {32768, 16384, 49152};
  for (uint32_t i = 0; i < 8; ++i) {
    CHECK((board.read("adc1.ISR") & kDone) != 0);
    CHECK(board.read("adc1.DR") == kRanks[i % 3]);
  }
  CHECK((board.read("adc1.ISR") & kDone) == 0);
  board.run_us(10);
  CHECK((board.read("adc1.ISR") & kDone) == 0);  // while OVR is set, no more come

  // The DMA gets nothing either, until OVR is cleared.
  board.write("dmamux1.C0CR", 9);
  board.write("dma1.S0PAR", board.address("adc1.DR"));
  board.write("dma1.S0M0AR", kAxiSram);
  board.write("dma1.S0NDTR", 4);
  board.set("adc1.CFGR", kOneShotDma);
  board.write("dma1.S0CR", 1u << 10 | 2u << 11 | 2u << 13 | 1);
  board.run_us(10);
  CHECK(board.read("dma1.S0NDTR") == 4);
  board.write("adc1.ISR", kAdcOverrun);
  board.run_us(10);
  CHECK(board.read("dma1.S0NDTR") == 0);
}

TEST_CASE("stm32 adc v3: EOSMP is at the end of a sample, and JDR's reading clears JEOC") {
  for (const bool h7 : {true, false}) {
    CAPTURE(h7);
    AdcBoard board(h7);
    board.ranks({4});
    board.inject(5);
    board.write("adc1.SMPR1", 5u << 12);  // 64.5 clocks, or 92.5
    board.write("adc1.CFGR", kOverwrites);
    board.set("adc1.CR", kAdcStart);
    const Time sampled = board.wait("adc1.ISR", kSampled, kSampled, 1000, 10);
    CHECK((board.read("adc1.ISR") & kDone) == 0);
    CHECK(sampled == doctest::Approx((h7 ? 64.5 : 92.5) * 1e9 / static_cast<double>(board.hz)).epsilon(0.03));
    board.wait("adc1.ISR", kDone, kDone, 1000);
    board.write("adc1.ISR", ~0u);
    board.set("adc1.CR", kInjectedStart);
    board.wait("adc1.ISR", kInjectedDone, kInjectedDone, 1000);
    CHECK((board.read("adc1.ISR") & kSampled) == 0);  // for regular channels only
    CHECK(board.read("adc1.JDR1") == board.full(825));
    CHECK((board.read("adc1.ISR") & (kInjectedDone | kInjectedSequenceDone)) == kInjectedSequenceDone);
  }
}

TEST_CASE("stm32 adc v3: writes that don't concern it and snapshots don't disturb conversions, in any of their states") {
  struct Case {
    std::string what;
    uint32_t config;
    bool oversampled;
    uint32_t more = 0;  // CFGR2
  };
  for (const bool h7 : {true, false}) {
    for (const auto& [what, config, oversampled, more] :
         {Case{"a scan", kContinuous, false}, Case{"a scan that overwrites", kContinuous | kOverwrites, false},
          Case{"a scan that waits", kContinuous | kWaits, false}, Case{"oversampling", kContinuous | kOverwrites, true},
          Case{"oversampling that starts over", kContinuous | kOverwrites, true, 1u << 10}, Case{"a discontinuous scan", kDiscontinuous, false},
          Case{"a discontinuous scan with oversampling", kDiscontinuous, true}, Case{"triggered oversampling", 0, true, kTriggersSamples}}) {
      CAPTURE(h7);
      CAPTURE(what);
      const Time step = AdcBoard(h7).step();
      check_undisturbed({
          .make = [=] {
            auto board = std::make_unique<AdcBoard>(h7);
            board->ranks({4, 5, 6});
            board->inject(6);
            board->write("adc1.IER", kSequenceDone | kAdcOverrun | kInjectedSequenceDone);
            board->write("adc1.CFGR", config);
            if (oversampled) board->write("adc1.CFGR2", board->oversampling(2, 1) | more);
            board->set("adc1.CR", kAdcStart);
            return board;
          },
          .step = step,
          .steps = 70,
          .act = [](TestBoard& board, unsigned step) {
            for (uint32_t c = 4; c < 7; ++c) board.input("adc1", c, 100 * (step % 17) + 500 * (c - 4));
            if (step % 11 == 7) board.set("adc1.CR", kInjectedStart);
            if (step % 4 == 3) board.set("adc1.CR", kAdcStart);  // for those that wait for it
            if (step % 7 == 6) board.read("adc1.DR");
            if (step % 13 == 12) board.write("adc1.ISR", kSequenceDone | kInjectedSequenceDone | kAdcOverrun);
          },
          .disturb = [=](TestBoard& board, unsigned step) {
            board.write("adc1.ISR", 1u << 8 | 1u << 9);  // the other watchdogs'
            for (const char* reg : {"adc1.CR", "adc1.CFGR", "adc1.IER", "adc1.SMPR1"}) board.write(reg, board.read(reg));
            board.write("adc1.SMPR2", step);
            board.write("adc1.SQR3", step);
            board.write("adc1.OFR2", h7 ? 11u << 26 | step : 1u << 31 | 11u << 26 | step);
            board.write("adc1.DR", step);
            board.input("adc1", 11, step);
            board.write("adc1.JDR1", step);
            for (const char* reg : {"adc1.ISR", "adc1.OFR1", "adc_common.CCR"}) board.read(reg);
          },
          .look = [](TestBoard& board) {
            return Values{board.read("adc1.ISR"), board.read("adc1.CR"), board.peek("adc1.DR"), board.peek("adc1.JDR1")};
          },
      });
    }
  }
}

TEST_CASE("stm32 adc v3: stopped at any time, it does what it is set up for next as ever") {
  for (const bool h7 : {true, false}) {
    for (const uint32_t config : {kContinuous, kContinuous | kWaits, kContinuous | kOverwrites | kOneShotDma}) {
      for (unsigned step = 0; step < 45; ++step) {
        CAPTURE(h7);
        CAPTURE(config);
        CAPTURE(step);
        AdcBoard board(h7);
        board.ranks({6, 5, 6});
        board.inject(6);
        board.write("adc1.CFGR", config);
        board.write("adc1.CFGR2", board.oversampling(2, 1));
        board.set("adc1.CR", kAdcStart);
        for (unsigned i = 0; i < step; ++i) {
          if (i == 8 || i == 21) board.set("adc1.CR", kInjectedStart);
          if (i == 15) board.read("adc1.DR");
          board.run_ns(board.step());
        }
        board.set("adc1.CR", kAdcStop | kInjectedStop);
        board.wait("adc1.CR", kAdcStart | kInjectedStart | kAdcStop | kInjectedStop, 0, 10, 10);
        const uint32_t done = board.read("adc1.ISR") & (kDone | kInjectedDone);
        board.run_us(100);
        CHECK((board.read("adc1.ISR") & (kDone | kInjectedDone)) == done);

        // As HAL_ADC_Init and the start of a conversion do: the ranks past the first stay.
        board.write("adc1.CFGR", kOverwrites);
        board.clear("adc1.CFGR2", 1);
        board.write("adc1.SQR1", (board.read("adc1.SQR1") & ~0x7CFu) | 4u << 6);
        board.write("adc1.ISR", ~0u);
        board.set("adc1.CR", kAdcStart);
        const Time took = board.wait("adc1.ISR", kSequenceDone, kSequenceDone, 1000, 10);
        CHECK(took >= board.conversion());
        CHECK(took <= board.conversion() + board.step());
        CHECK(board.read("adc1.DR") == board.full(1650));
        CHECK((board.read("adc1.ISR") & (kAdcOverrun | kDone | kInjectedDone)) == 0);
      }
    }
  }
}

TEST_CASE("stm32 adc v3: injected conversions in the middle of oversampling, which goes on or starts over") {
  constexpr uint32_t kStartsOver = 1u << 10, kOversampleInjected = 2;
  struct Case {
    uint32_t more;       // CFGR2
    double conversions;  // of the ADC, until the regular one is done
  };
  for (const bool h7 : {true, false}) {
    // Four samples, and in the second of them an injected conversion.
    for (const auto& [more, conversions] : {Case{0, 5.5}, Case{kStartsOver, 6.5}, Case{kOversampleInjected, 9.5}}) {
      CAPTURE(h7);
      CAPTURE(more);
      AdcBoard board(h7);
      board.ranks({4});
      board.inject(5);
      board.write("adc1.CFGR", kOverwrites);
      board.write("adc1.CFGR2", board.oversampling(2, 0) | more);
      const Time start = board.now();
      board.set("adc1.CR", kAdcStart);
      board.run_ns(board.conversion() * 3 / 2);
      board.input("adc1", 4, 825);  // what is sampled later is different
      board.set("adc1.CR", kInjectedStart);
      board.wait("adc1.ISR", kDone, kDone, 1000, 10);
      const double took = static_cast<double>(board.now() - start) / static_cast<double>(board.conversion());
      CHECK(took == doctest::Approx(conversions).epsilon(0.05));
      CHECK(board.read("adc1.DR") == (more == 0 ? board.full(1650) + 3 * board.full(825) : 4 * board.full(825)));
      CHECK(board.read("adc1.JDR1") == (more == kOversampleInjected ? 4 : 1) * board.full(825));
    }
  }
}

TEST_CASE("stm32 adc v3: with AUTDLY and JAUTO the sequence begins again when JEOS is cleared, and ADSTP ends both") {
  constexpr uint32_t kInjectedFollow = 1u << 25;
  for (const bool h7 : {true, false}) {
    CAPTURE(h7);
    AdcBoard board(h7);
    board.ranks({4});
    board.inject(5);
    board.write("adc1.CFGR", kContinuous | kWaits | kInjectedFollow);
    board.set("adc1.CR", kAdcStart);
    CHECK(board.wait("adc1.ISR", kInjectedSequenceDone, kInjectedSequenceDone, 1000, 10) == doctest::Approx(2 * board.conversion()).epsilon(0.1));
    CHECK(board.read("adc1.DR") == board.full(1650));
    board.run_us(100);
    CHECK((board.read("adc1.ISR") & kDone) == 0);
    board.write("adc1.ISR", kInjectedSequenceDone);
    CHECK(board.wait("adc1.ISR", kDone, kDone, 1000, 10) == doctest::Approx(board.conversion()).epsilon(0.1));
    board.write("adc1.ISR", ~0u);
    board.run_ns(board.conversion() / 2);  // the injected one is running
    board.set("adc1.CR", kAdcStop);
    board.run_us(100);
    CHECK((board.read("adc1.ISR") & (kDone | kInjectedDone)) == 0);
    CHECK((board.read("adc1.CR") & (kAdcStart | kInjectedStart)) == 0);
  }
}

namespace {

// On to another board, which was somewhere else.
void hop(std::unique_ptr<AdcBoard>& board) {
  auto other = std::make_unique<AdcBoard>(board->h7);
  other->run_us(7);
  other->system().restore(board->system().save());
  board = std::move(other);
}

// Start by software, and what has come of it: how many samples it took, and the flags.
struct Taken {
  uint32_t samples, flags;
  bool operator==(const Taken&) const = default;
};
Taken start(AdcBoard& board, uint32_t which = kAdcStart) {
  const Time before = board.now();
  board.set("adc1.CR", which);
  board.wait("adc1.CR", which, 0, 1000, 20);
  const auto samples = static_cast<uint32_t>((board.now() - before + board.conversion() / 2) / board.conversion());
  const uint32_t flags = board.read("adc1.ISR") & (kDone | kSequenceDone | kInjectedDone | kInjectedSequenceDone);
  board.write("adc1.ISR", kSequenceDone | kInjectedSequenceDone);
  return {samples, flags};
}

}  // namespace

TEST_CASE("stm32 adc v3: each sample is measured at the end of its sampling phase") {
  for (const bool h7 : {true, false}) {
    for (const bool injected : {false, true}) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(h7);
        CAPTURE(injected);
        CAPTURE(snapshots);
        const Time clock = 1'000'000'000 / AdcBoard(h7).hz;
        const Time sampling = clock * (h7 ? 129 : 185) / 2, sample = sampling + clock * (h7 ? 17 : 25) / 2;
        // Two samples; the input falls to a half just before or after the end of the n-th sampling phase.
        const auto convert = [&](uint32_t log2, Time change) {
          auto board = std::make_unique<AdcBoard>(h7);
          board->ranks({4});
          board->inject(4);
          board->write("adc1.SMPR1", 5u << 12);  // 64.5 clocks, or 92.5
          if (log2 != 0) board->write("adc1.CFGR2", (board->oversampling(log2, 0) & ~1u) | (injected ? 2 : 1));
          board->set("adc1.CR", injected ? kInjectedStart : kAdcStart);
          board->run_ns(change);
          if (snapshots) hop(board);
          board->input("adc1", 4, 825);
          if (snapshots) hop(board);
          board->run_us(100);
          return board->read(injected ? "adc1.JDR1" : "adc1.DR");
        };
        const uint32_t high = h7 ? 32768 : 2048, low = high / 2;
        CHECK(convert(0, sampling - 2 * clock) == low);
        CHECK(convert(0, sampling + 2 * clock) == high);
        CHECK(convert(1, sampling - 2 * clock) == 2 * low);
        CHECK(convert(1, sampling + 2 * clock) == high + low);
        CHECK(convert(1, sample + 2 * clock) == high + low);
        CHECK(convert(1, sample + sampling - 2 * clock) == high + low);
        CHECK(convert(1, sample + sampling + 2 * clock) == 2 * high);
      }
    }
  }
}

TEST_CASE("stm32 adc v3: switching the reference off after its sampling phase is too late to matter") {
  AdcBoard board(false);
  board.ranks({0});
  board.write("adc_common.CCR", 1u << 16 | 1u << 22);
  board.set("adc1.CR", kAdcStart);
  board.run_ns(board.conversion() / 2);
  board.write("adc_common.CCR", 1u << 16);
  board.run_us(10);
  CHECK(board.read("adc1.DR") == board.full(1212));
}

TEST_CASE("stm32h7 adc: an offset is taken from the sum, before it is rounded and shifted") {
  AdcBoard board(true);
  const auto convert = [&](uint32_t channel, uint32_t offset, uint32_t oversampling, uint32_t config = 0) {
    board.ranks({channel});
    board.write("adc1.OFR1", channel << 26 | offset);
    board.write("adc1.CFGR2", oversampling);
    board.write("adc1.CFGR", config | kOverwrites);
    board.set("adc1.CR", kAdcStart);
    board.run_us(20);
    return board.read("adc1.DR");
  };
  CHECK(convert(4, 4, board.oversampling(1, 2)) == 16383);
  CHECK(convert(4, 0, board.oversampling(1, 2)) == 16384);
  CHECK(convert(4, 1, board.oversampling(1, 0)) == 65535);
  CHECK(convert(7, 42, board.oversampling(1, 3)) == 0);            // -4 / 8 is rounded up
  CHECK(convert(7, 43, board.oversampling(1, 3)) == 0xFFFF'FFFF);  // -5 / 8
  // It is written for a left-aligned result (RM0433 table 215): 12 bits.
  CHECK(convert(4, 0x1000, 0, 6u << 2) == 2048 - 0x100);
}

TEST_CASE("stm32 adc v3: offsets of the L4 and G4, by resolution, and the G4's that add and saturate") {
  constexpr uint32_t kOn = 1u << 31, kAdds = 1u << 24, kSaturates = 1u << 25, k10Bits = 1u << 3, kWatch = 1u << 23;
  struct Case {
    const char* board;
    uint32_t offset, config, result;
    bool minded;  // by a watchdog above 1000
  };
  for (const auto& [name, offset, config, result, minded] : {
           Case{"nucleo_l476rg", 100, 0, 1948, true}, Case{"nucleo_l476rg", 100, k10Bits, 512 - 25, true},
           Case{"nucleo_l476rg", 1100, 0, 948, true},  // the raw result
           Case{"nucleo_l476rg", 100 | kAdds | kSaturates, 0, 1948, true},
           Case{"nucleo_g474re", 100, 0, 1948, true}, Case{"nucleo_g474re", 100, k10Bits, 512 - 25, true},
           Case{"nucleo_g474re", 1100 | kSaturates, 0, 948, false},
           Case{"nucleo_g474re", 100 | kAdds, 0, 2148, true}, Case{"nucleo_g474re", 100 | kAdds, k10Bits, 512 + 25, true},
           Case{"nucleo_g474re", 3000 | kAdds | kSaturates, 0, 4095, true},
           Case{"nucleo_g474re", 3000 | kSaturates, 0, 0, false}, Case{"nucleo_g474re", 3000, 0, 0xFFFF & (2048 - 3000), true}}) {
    CAPTURE(name);
    CAPTURE(offset);
    CAPTURE(config);
    TestBoard board(name);
    board.clock({"adc1"});
    board.write(std::string(name) == "nucleo_g474re" ? "adc12_common.CCR" : "adc_common.CCR", 1u << 16);
    board.write("adc1.CR", 1u << 28);
    board.run_us(20);
    board.set("adc1.CR", 1);
    board.wait("adc1.ISR", 1, 1);
    board.input("adc1", 4, 1650);
    board.write("adc1.SQR1", 4u << 6);
    board.write("adc1.TR1", 1000u << 16);
    board.write("adc1.OFR1", kOn | 4u << 26 | offset);
    board.write("adc1.CFGR", config | kWatch);
    board.set("adc1.CR", kAdcStart);
    board.run_us(20);
    CHECK(((board.read("adc1.ISR") & kWatchdog) != 0) == minded);
    CHECK(board.read("adc1.DR") == result);
  }
}

TEST_CASE("stm32 adc v3: in discontinuous mode each start by software converts the next ranks") {
  for (const bool h7 : {true, false}) {
    for (const bool snapshots : {false, true}) {
      for (const uint32_t continuous : {0u, 0u + kContinuous}) {  // which does nothing then
        CAPTURE(h7);
        CAPTURE(snapshots);
        CAPTURE(continuous);
        auto board = std::make_unique<AdcBoard>(h7);
        const auto again = [&](uint32_t which = kAdcStart) {
          if (snapshots) hop(board);
          const Taken taken = start(*board, which);
          if (snapshots) hop(board);
          return taken;
        };
        const auto result = [&] { return board->read("adc1.DR"); };
        const uint32_t half = board->full(1650), quarter = board->full(825), most = board->full(2475);
        board->ranks({4, 5});
        board->write("adc1.CFGR", kDiscontinuous | continuous);
        for (int i = 0; i < 2; ++i) {
          CHECK(again() == Taken{1, kDone});
          CHECK(result() == half);
          CHECK(again() == Taken{1, kDone | kSequenceDone});
          CHECK(result() == quarter);
        }
        // Results that nobody has read yet stay in the H7's FIFO.
        again();
        again();
        if (h7) CHECK(result() == half);
        CHECK(result() == (h7 ? quarter : half));
        board->write("adc1.ISR", ~0u);

        // Two at a time: the last subgroup is shorter.
        board->ranks({4, 5, 6});
        board->write("adc1.CFGR", kDiscontinuous | 1u << 17 | kOverwrites | continuous);
        for (int i = 0; i < 2; ++i) {
          CHECK(again() == Taken{2, kDone});
          CHECK(result() == quarter);
          CHECK(again() == Taken{1, kDone | kSequenceDone});
          CHECK(result() == most);
        }
        // A stop begins the sequence again.
        again();
        board->set("adc1.CR", kAdcStart);
        board->set("adc1.CR", kAdcStop);
        board->write("adc1.ISR", ~0u);
        CHECK(again() == Taken{2, kDone});
        CHECK(result() == quarter);
        again();
        result();

        // With oversampling, a rank is all of its samples.
        board->ranks({4, 5});
        board->write("adc1.CFGR", kDiscontinuous | kOverwrites | continuous);
        board->write("adc1.CFGR2", board->oversampling(2, 2));
        CHECK(again() == Taken{4, kDone});
        CHECK(result() == half);
        CHECK(again() == Taken{4, kDone | kSequenceDone});
        CHECK(result() == quarter);

        // The injected group: always one at a time.
        const unsigned first = h7 ? 9 : 8;
        board->write("adc1.CFGR2", 0);
        board->write("adc1.CFGR", kInjectedDiscontinuous);
        board->write("adc1.JSQR", 1 | 4u << first | 5u << (first + 6));
        for (int i = 0; i < 2; ++i) {
          CHECK(again(kInjectedStart) == Taken{1, kInjectedDone});
          CHECK(board->read("adc1.JDR1") == half);
          CHECK(again(kInjectedStart) == Taken{1, kInjectedDone | kInjectedSequenceDone});
          CHECK(board->read("adc1.JDR2") == quarter);
        }

        // A sequence that is made shorter than its rank begins again.
        board->write("adc1.CFGR", kDiscontinuous | kOverwrites);
        board->ranks({4, 5, 4});
        again();
        again();
        board->ranks({5, 4});
        CHECK(again() == Taken{1, kDone});
        CHECK(result() == quarter);
      }
    }
  }
}

TEST_CASE("stm32 adc v3: with TROVS each sample of an oversampled result needs a trigger") {
  for (const bool h7 : {true, false}) {
    for (const bool snapshots : {false, true}) {
      CAPTURE(h7);
      CAPTURE(snapshots);
      auto board = std::make_unique<AdcBoard>(h7);
      const auto convert = [&](uint32_t millivolts) {
        board->input("adc1", 4, millivolts);
        if (snapshots) hop(board);
        const Taken taken = start(*board);
        if (snapshots) hop(board);
        return taken;
      };
      const uint32_t half = board->full(1650), quarter = board->full(825);
      board->ranks({4, 5});
      board->write("adc1.CFGR", kOverwrites | kContinuous);  // CONT does nothing then
      board->write("adc1.CFGR2", board->oversampling(2, 0) | kTriggersSamples);
      for (int i = 0; i < 2; ++i) {
        for (const uint32_t millivolts : {1650, 825, 825}) CHECK(convert(millivolts) == Taken{1, 0});
        CHECK(convert(1650) == Taken{1, kDone});
        CHECK(board->read("adc1.DR") == 2 * half + 2 * quarter);
        for (int n = 0; n < 3; ++n) CHECK(convert(0) == Taken{1, 0});
        CHECK(convert(0) == Taken{1, kDone | kSequenceDone});
        CHECK(board->read("adc1.DR") == 4 * quarter);
      }
      // An injected sequence begins it again: ROVSM is taken as 1.
      convert(1650);
      convert(1650);
      board->inject(5);
      start(*board, kInjectedStart);
      CHECK(board->read("adc1.JDR1") == quarter);
      for (int n = 0; n < 3; ++n) CHECK(convert(825) == Taken{1, 0});
      CHECK(convert(825) == Taken{1, kDone});
      CHECK(board->read("adc1.DR") == 4 * quarter);
      // So does a stop, with the first rank.
      convert(1650);
      board->set("adc1.CR", kAdcStart);
      board->set("adc1.CR", kAdcStop);
      for (int n = 0; n < 3; ++n) CHECK(convert(825) == Taken{1, 0});
      CHECK(convert(825) == Taken{1, kDone});
      CHECK(board->read("adc1.DR") == 4 * quarter);
    }
  }
}

TEST_CASE("stm32 adc v3: discontinuous mode and TROVS with a timer's triggers") {
  constexpr uint32_t kUpdates = 2u << 4;
  for (const bool h7 : {true, false}) {
    for (const uint32_t more : {0u, 0u + kTriggersSamples}) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(h7);
        CAPTURE(more);
        CAPTURE(snapshots);
        auto board = std::make_unique<AdcBoard>(h7);
        BoardSpec spec = shipped_board(h7 ? "nucleo_h743zi" : "nucleo_l476rg");
        const std::vector<std::string> all = stm32::words(stm32::text_param(part_of(spec, "adc1"), "triggers", ""));
        const auto source = static_cast<uint32_t>(std::ranges::find(all, "tim1_trgo") - all.begin());
        const auto hop_too = [&] {
          if (snapshots) hop(board);
        };
        board->clock({"tim1"});
        board->write("tim1.PSC", static_cast<uint32_t>(board->core_hz() / 1'000'000) - 1);
        board->write("tim1.ARR", 99);
        board->write("tim1.CR2", kUpdates);
        board->ranks({4, 5});
        board->write("adc1.CFGR", kDiscontinuous | 1u << 10 | source << (h7 ? 5 : 6));
        board->write("adc1.CFGR2", board->oversampling(1, 0) | more);
        board->write("tim1.EGR", 1);
        board->set("adc1.CR", kAdcStart);
        board->write("tim1.CR1", 1);
        board->run_us(50);
        std::vector<uint32_t> results;
        for (int period = 0; period < 8; ++period) {
          hop_too();
          board->run_us(100);
          hop_too();
          if ((board->read("adc1.ISR") & kDone) == 0) {
            results.push_back(0);
            continue;
          }
          const bool last = (board->read("adc1.ISR") & kSequenceDone) != 0;
          board->write("adc1.ISR", kSequenceDone);
          results.push_back(board->read("adc1.DR") + (last ? 1'000'000 : 0));
        }
        const uint32_t one = 2 * board->full(1650), two = 2 * board->full(825) + 1'000'000;
        CHECK((results == (more == 0 ? Values{one, two, one, two, one, two, one, two} : Values{0, one, 0, two, 0, one, 0, two})));
        CHECK((board->read("adc1.CR") & kAdcStart) != 0);
      }
    }
  }
}

TEST_CASE("stm32h7 adc: a one-shot DMA is over when its last item is in memory, not when somebody reads DR") {
  AdcBoard board(true);
  board.ranks({4});
  board.write("dmamux1.C0CR", 9);
  board.write("dma1.S0PAR", board.address("adc1.DR"));
  board.write("dma1.S0NDTR", 1);
  board.write("adc1.CFGR", kOneShotDma | kContinuous | kOverwrites);
  const auto goes_on = [&] {
    board.input("adc1", 4, 1650);
    board.run_us(10);
    const uint32_t before = board.peek("adc1.DR");
    board.input("adc1", 4, 825);
    board.run_us(10);
    CHECK((before == 32768 || before == 16384));
    return board.peek("adc1.DR") != before;
  };
  SUBCASE("the firmware reads it while the DMA stands still") {
    board.write("dma1.S0M0AR", kAxiSram);
    board.write("dma1.S0CR", 1u << 10 | 2u << 11 | 2u << 13 | 1);
    board.clear("rcc.AHB1ENR", 1);
    board.set("adc1.CR", kAdcStart);
    board.run_us(10);
    CHECK(board.read("adc1.DR") == 32768);
    CHECK(goes_on());
    board.set("rcc.AHB1ENR", 1);
    board.write("adc1.ISR", 1u << 4);  // OVR held up the requests
    board.run_us(10);
    CHECK(board.read("dma1.S0NDTR") == 0);
    CHECK_FALSE(goes_on());
  }
  SUBCASE("the memory doesn't take it") {
    board.write("dma1.S0M0AR", 0x6000'0000);
    board.write("dma1.S0CR", 1u << 10 | 2u << 11 | 2u << 13 | 1);
    board.set("adc1.CR", kAdcStart);
    board.run_us(10);
    CHECK((board.read("dma1.LISR") & 1u << 3) != 0);  // TEIF0
    CHECK((board.read("dma1.LISR") & 1u << 5) == 0);  // TCIF0
    CHECK(goes_on());
  }
}

// ── Without a clock ───────────────────────────────────────────────────

// Samples that were taken before the clock stops are only kept if their row was over: an injected
// conversion came in between, or TROVS has them wait for a trigger.
TEST_CASE("stm32 adc v3: after a pause of its clock the row of samples begins again, at the same rank and with what was kept") {
  constexpr Time kPause = 40'000;
  const auto pause = [](std::unique_ptr<AdcBoard>& board, bool snapshots) {
    if (snapshots) hop(board);
    board->stop_clock("adc1");
    if (snapshots) hop(board);
    board->input("adc1", 4, 825);
    board->input("adc1", 5, 412);
    board->run_ns(kPause);
    if (snapshots) hop(board);
    board->clock({"adc1"});
    if (snapshots) hop(board);
  };
  for (const bool h7 : {true, false}) {
    for (const bool snapshots : {false, true}) {
      CAPTURE(h7);
      CAPTURE(snapshots);
      for (const uint32_t samples_before : {0u, 1u, 3u, 4u, 6u, 7u}) {  // of two ranks of four
        CAPTURE(samples_before);
        auto board = std::make_unique<AdcBoard>(h7);
        board->ranks({4, 5});
        board->write("adc1.CFGR", kOverwrites);
        board->write("adc1.CFGR2", board->oversampling(2, 0));
        const Time start = board->now(), one = board->conversion();
        board->set("adc1.CR", kAdcStart);
        std::vector<uint32_t> results;
        const auto collect = [&](Time until) {
          while (board->now() < until && (board->read("adc1.ISR") & kSequenceDone) == 0) {
            board->run_ns(one / 20);
            if ((board->read("adc1.ISR") & kDone) != 0) results.push_back(board->read("adc1.DR"));
          }
        };
        collect(start + one * samples_before + one / 2);
        const Time off = board->now();
        pause(board, snapshots);
        collect(board->now() + 10 * one);
        const bool in_first = samples_before < 4;
        CHECK(results == std::vector<uint32_t>{4 * board->full(in_first ? 825 : 1650), 4 * board->full(412)});
        const Time rest = (in_first ? 8 : 4) * one;
        CHECK(static_cast<double>(board->now() - off - kPause) == doctest::Approx(static_cast<double>(rest)).epsilon(0.05));
      }
      // An injected conversion in the second sample of four; the clock stops during it, or after it.
      for (const bool during : {true, false}) {
        CAPTURE(during);
        auto board = std::make_unique<AdcBoard>(h7);
        const Time one = board->conversion();
        board->ranks({4});
        board->inject(5);
        board->write("adc1.CFGR", kOverwrites);
        board->write("adc1.CFGR2", board->oversampling(2, 0));
        board->set("adc1.CR", kAdcStart);
        board->run_ns(one * 3 / 2);
        board->set("adc1.CR", kInjectedStart);
        board->run_ns(during ? one / 2 : one * 5 / 2);
        pause(board, snapshots);
        board->wait("adc1.ISR", kDone, kDone, 1000, 10);
        CHECK(board->read("adc1.DR") == board->full(1650) + 3 * board->full(825));
        CHECK(board->read("adc1.JDR1") == board->full(during ? 412 : 825));
      }
      // The third trigger's sample with TROVS.
      auto board = std::make_unique<AdcBoard>(h7);
      const Time one = board->conversion();
      board->ranks({4});
      board->write("adc1.CFGR", kOverwrites);
      board->write("adc1.CFGR2", board->oversampling(2, 0) | kTriggersSamples);
      CHECK(start(*board) == Taken{1, 0});
      CHECK(start(*board) == Taken{1, 0});
      board->set("adc1.CR", kAdcStart);
      board->run_ns(one / 2);
      pause(board, snapshots);
      board->run_ns(one * 3 / 2);
      CHECK((board->read("adc1.CR") & kAdcStart) == 0);
      CHECK((board->read("adc1.ISR") & kDone) == 0);
      CHECK(start(*board) == Taken{1, kDone | kSequenceDone});
      CHECK(board->read("adc1.DR") == 2 * board->full(1650) + 2 * board->full(825));
    }
  }
}

TEST_CASE("stm32 adc v3: the clock that CKMODE chooses counts: without it a trigger is lost, and a calibration waits") {
  for (const bool h7 : {true, false}) {
    CAPTURE(h7);
    AdcBoard board(h7);
    // CKMODE = 0: the kernel clock, whose source is off (PLL2, or PLLSAI1).
    board.write(h7 ? "rcc.D3CCIPR" : "rcc.CCIPR", h7 ? 0 : 1u << 28);
    board.clock({"tim2"});
    board.ranks({4});
    const uint32_t trigger = 11;  // TIM2_TRGO, by both boards' tables
    board.write("adc1.CFGR", trigger << (h7 ? 5 : 6) | 1u << 10);
    board.set("adc1.CR", kAdcStart);
    board.write("tim2.CR2", 2u << 4);
    const auto trigger_once = [&] {
      board.write("tim2.EGR", 1);
      board.run_us(20);
      return (board.read("adc1.ISR") & kDone) != 0;
    };
    CHECK(trigger_once());
    board.read("adc1.DR");
    board.write("adc_common.CCR", 0);
    CHECK_FALSE(trigger_once());
    board.write("adc_common.CCR", 1u << 16);
    board.run_us(20);
    CHECK((board.read("adc1.ISR") & kDone) == 0);
    CHECK(trigger_once());

    board.set("adc1.CR", kAdcStop);
    board.set("adc1.CR", 2);  // ADDIS
    board.write("adc_common.CCR", 0);
    board.set("adc1.CR", 1u << 31);
    board.run_ms(100);
    CHECK((board.read("adc1.CR") >> 31) == 1);
    board.write("adc_common.CCR", 1u << 16);
    CHECK((board.read("adc1.CR") >> 31) == 1);
    board.wait("adc1.CR", 1u << 31, 0, 1000);

    // Nor is it ready without a clock: "possible causes: ADC clock not running", as ST's HAL
    // says where it gives up waiting for ADRDY.
    board.write("adc_common.CCR", 0);
    board.write("adc1.ISR", 1);
    board.set("adc1.CR", 1);
    board.run_ms(10);
    CHECK((board.read("adc1.ISR") & 1) == 0);
    board.write("adc_common.CCR", 1u << 16);
    board.wait("adc1.ISR", 1, 1, 10);
  }
}

TEST_CASE("stm32h7: a conversion and a transfer that wait for PLL2 start with it, after a snapshot as well") {
  const auto make = [] {
    auto board = std::make_unique<TestBoard>("nucleo_h743zi", [](BoardSpec& b) { part_of(b, "spi1").params["loopback"] = true; });
    board->clock({"adc1", "spi1"});
    // Both on PLL2's P: 2 MHz * 50 / 4 = 25 MHz.
    board->write("rcc.D2CCIP1R", 1u << 12);
    board->write("rcc.D3CCIPR", 0);
    board->write("rcc.PLLCKSELR", 32u << 12);
    board->write("rcc.PLL2DIVR", 49 | 3u << 9);
    board->write("rcc.PLLCFGR", 1u << 19);
    // The ADC is only ready with a clock.
    board->set("rcc.CR", 1u << 26);
    board->wait("rcc.CR", 1u << 27, 1u << 27);
    board->write("adc1.CR", 1u << 28);
    board->run_us(20);
    board->set("adc1.CR", 1);
    board->wait("adc1.ISR", 1, 1);
    board->clear("rcc.CR", 1u << 26);
    board->input("adc1", 4, 1650);
    board->write("adc1.PCSEL", 1u << 4);
    board->write("adc1.SQR1", 4u << 6);
    board->set("adc1.CR", kAdcStart);
    board->write("spi1.CFG1", 7 | 7u << 16);
    board->write("spi1.CFG2", kMaster | kSoftwareSelect);
    board->write("spi1.CR2", 2);
    board->write("spi1.CR1", kInternalSelect | kSpiOn);
    board->write("spi1.TXDR", 0x5AA5, 2);
    board->set("spi1.CR1", kSpiStart);
    board->run_us(20);
    CHECK((board->read("adc1.ISR") & kDone) == 0);
    CHECK((board->read("spi1.SR") & kEnd) == 0);
    board->set("rcc.CR", 1u << 26);
    board->run_us(1);
    REQUIRE((board->read("rcc.CR") & 1u << 27) == 0);
    return board;
  };
  const auto finish = [](TestBoard& board) {
    const Time clock = board.wait("rcc.CR", 1u << 27, 1u << 27, 1000, 10);
    std::vector<Time> times{clock, 0, 0};
    const Time start = board.now();
    while (board.now() < start + 5'000) {
      board.run_ns(10);
      if (times[1] == 0 && (board.read("adc1.ISR") & kDone) != 0) times[1] = board.now() - start;
      if (times[2] == 0 && (board.read("spi1.SR") & kEnd) != 0) times[2] = board.now() - start;
    }
    CHECK(board.read("adc1.DR") == 32768);
    CHECK(board.read("spi1.RXDR", 2) == 0x5AA5);
    return times;
  };
  const std::unique_ptr<TestBoard> board = make(), other = make();
  other->run_us(500);
  const std::vector<uint8_t> waiting = board->system().save();
  const std::vector<Time> times = finish(*board);
  CHECK(times[1] == doctest::Approx(800).epsilon(0.05));   // 10 clocks of 12.5 MHz
  CHECK(times[2] == doctest::Approx(1280).epsilon(0.05));  // 16 bits, at the same rate
  other->system().restore(waiting);
  CHECK(finish(*other) == times);
  CHECK(other->system().save() == board->system().save());
}
