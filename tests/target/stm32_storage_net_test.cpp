// STM32 parts with a protocol behind them: SDIO with its card, and Ethernet.
#include <doctest/doctest.h>

#include "costar/target/stm32/eth_frame.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

// ── SDIO (ch. 31) and an SD card (Physical Layer Specification 2.0) ───

namespace {

constexpr uint32_t kShort = 1u << 6, kLong = 3u << 6;

struct CardBoard : TestBoard {
  CardBoard() : TestBoard("stm32f4_disco", [](BoardSpec& b) { part_of(b, "sdio").params["card_mb"] = int64_t{64}; }) {}
};

// STA's flags once the command is over.
uint32_t command(TestBoard& board, uint32_t index, uint32_t argument, uint32_t response) {
  board.write("sdio.ICR", 0x00C0'07FF);
  board.write("sdio.ARG", argument);
  board.write("sdio.CMD", index | response | 1u << 10);
  while ((board.read("sdio.STA") & 0xC5) == 0) board.run_us(1);
  return board.read("sdio.STA") & 0xC5;
}

uint32_t app_command(TestBoard& board, uint32_t index, uint32_t argument, uint32_t card = 0) {
  CHECK(command(board, 55, card, kShort) == 0x40);
  return command(board, index, argument, kShort);
}

// As the specification's figure 4-2 has it; the card's address.
uint32_t identify(TestBoard& board) {
  run_at_168_mhz(board);
  board.clock({"sdio", "dma2"});
  board.write("sdio.POWER", 3);
  board.write("sdio.CLKCR", 118 | 1u << 8);
  CHECK(command(board, 0, 0, 0) == 0x80);
  CHECK(command(board, 8, 0x1AA, kShort) == 0x40);
  CHECK(board.read("sdio.RESP1") == 0x1AA);
  do {
    CHECK(app_command(board, 41, 0x4010'0000) == 1);  // no CRC: CCRCFAIL
  } while (board.read("sdio.RESP1") >> 31 == 0);
  CHECK((board.read("sdio.RESP1") >> 30 & 1) == 1);  // high capacity
  CHECK(command(board, 2, 0, kLong) == 0x40);
  CHECK(command(board, 3, 0, kShort) == 0x40);
  const uint32_t card = board.read("sdio.RESP1") & 0xFFFF'0000;
  CHECK(command(board, 9, card, kLong) == 0x40);
  const uint32_t size = (board.read("sdio.RESP2") & 0x3F) << 16 | board.read("sdio.RESP3") >> 16;
  CHECK((size + 1) * 512 == 64 * 1024);  // KB
  CHECK(command(board, 7, card, kShort) == 0x40);
  CHECK(app_command(board, 6, 2, card) == 0x40);
  board.write("sdio.CLKCR", 0 | 1u << 8 | 1u << 11);  // 24 MHz, 4 lines
  board.write("sdio.DTIMER", 0x00FF'FFFF);
  return card;
}

}  // namespace

TEST_CASE("stm32 sdio: a card is identified, written and read back, by DMA") {
  CardBoard board;
  const uint32_t card = identify(board);
  for (uint32_t i = 0; i < 256; ++i) board.write(0x2000'0000 + 4 * i, i * 0x0101'0101);

  // Write two blocks: the peripheral controls the flow, in bursts of 4 words.
  const uint32_t stream = 4u << 25 | 1u << 23 | 1u << 21 | 2u << 13 | 2u << 11 | 1u << 10 | 1u << 5;
  board.write("dma2.S3PAR", board.address("sdio.FIFO"));
  board.write("dma2.S3M0AR", 0x2000'0000);
  board.write("dma2.S3FCR", 7);
  board.write("dma2.S3CR", stream | 1u << 6 | 1);
  CHECK(command(board, 25, 100, kShort) == 0x40);
  board.write("sdio.DLEN", 1024);
  board.write("sdio.DCTRL", 9u << 4 | 1u << 3 | 1);
  board.wait("sdio.STA", 1u << 8, 1u << 8, 10'000, 1000);
  CHECK((board.read("sdio.STA") & 0x3A) == 0);
  CHECK((board.read("dma2.S3CR") & 1) == 0);
  CHECK(command(board, 12, 0, kShort) == 0x40);
  do {
    CHECK(command(board, 13, card, kShort) == 0x40);
  } while ((board.read("sdio.RESP1") >> 9 & 0xF) != 4);  // until programmed: transfer state

  board.write("dma2.LIFCR", 0x3Fu << 22);
  board.write("dma2.S3M0AR", 0x2000'1000);
  board.write("dma2.S3CR", stream | 1);
  board.write("sdio.ICR", 0x00C0'07FF);
  board.write("sdio.DCTRL", 0);
  board.write("sdio.DLEN", 1024);
  board.write("sdio.DCTRL", 9u << 4 | 1u << 3 | 1u << 1 | 1);
  CHECK(command(board, 18, 100, kShort) == 0x40);
  board.wait("sdio.STA", 1u << 8, 1u << 8, 10'000, 1000);
  CHECK(command(board, 12, 0, kShort) == 0x40);
  CHECK((board.read("dma2.LISR") >> 22 & 0x20) != 0);
  for (uint32_t i = 0; i < 256; ++i) CHECK(board.read(0x2000'1000 + 4 * i) == i * 0x0101'0101);
  CHECK(board.read(0x2000'1400) == 0);
}

TEST_CASE("stm32 sdio: errors: no card, a reader that is too slow, lines that disagree") {
  SUBCASE("no card") {
    TestBoard board;
    run_at_168_mhz(board);
    board.clock({"sdio"});
    board.write("sdio.POWER", 3);
    board.write("sdio.CLKCR", 118 | 1u << 8);
    CHECK(command(board, 8, 0x1AA, kShort) == 4);
  }
  SUBCASE("overrun") {
    CardBoard board;
    identify(board);
    board.write("sdio.DLEN", 512);
    board.write("sdio.DCTRL", 9u << 4 | 1u << 1 | 1);
    command(board, 17, 0, kShort);
    board.run_ms(1);
    CHECK((board.read("sdio.STA") & 0x20) != 0);
  }
  SUBCASE("bus width") {
    CardBoard board;
    identify(board);
    board.write("sdio.CLKCR", 1u << 8 | 1u << 14);  // one line, where the card uses four
    board.write("sdio.DLEN", 512);
    board.write("sdio.DCTRL", 9u << 4 | 1u << 1 | 1);
    command(board, 17, 0, kShort);
    for (int i = 0; i < 128; ++i) {
      board.wait("sdio.STA", 1u << 21, 1u << 21);
      board.read("sdio.FIFO");
    }
    board.wait("sdio.STA", 2, 2, 1000);
  }
}

TEST_CASE("stm32 sdio: a command stands still without a clock, and one before the end of time isn't over at once") {
  for (const bool at_the_end : {false, true}) {
    CAPTURE(at_the_end);
    CardBoard board;
    run_at_168_mhz(board);
    board.clock({"sdio"});
    board.write("sdio.POWER", 3);
    board.write("sdio.CLKCR", 118 | 1u << 8);
    CHECK(command(board, 0, 0, 0) == 0x80);
    board.write("sdio.ICR", 0x00C0'07FF);
    board.write("sdio.ARG", 0x1AA);
    if (at_the_end) board.system().run(kNever - 5'000);
    board.write("sdio.CMD", 8 | kShort | 1u << 10);
    if (at_the_end) {
      board.system().run(kNever - 1'000);
      CHECK((board.peek("sdio.STA") & 0xC5) == 0);
      continue;
    }
    board.run_us(100);
    board.stop_clock("sdio");
    board.run_ms(10);
    CHECK((board.peek("sdio.STA") & 0xC5) == 0);
    board.clock({"sdio"});
    CHECK((board.read("sdio.STA") & 0xC5) == 0);
    CHECK(board.wait("sdio.STA", 0x40, 0x40) > 100'000);  // 48 and 8 + 48 clocks of 400 kHz are 260 us
    CHECK(board.read("sdio.RESP1") == 0x1AA);
  }
}

TEST_CASE("stm32 sdio: a word of data stands still without a clock, and one before the end of time isn't sent at once") {
  for (const bool at_the_end : {false, true}) {
    CAPTURE(at_the_end);
    CardBoard board;
    identify(board);
    CHECK(command(board, 25, 100, kShort) == 0x40);
    board.write("sdio.CLKCR", 118 | 1u << 8 | 1u << 11);  // 400 kHz: a word on 4 lines takes 20 us
    if (at_the_end) board.system().run(kNever - 5'000);
    board.write("sdio.DLEN", 512);
    board.write("sdio.DCTRL", 9u << 4 | 1);
    board.write("sdio.FIFO", 1);
    board.write("sdio.FIFO", 2);
    if (at_the_end) {
      board.system().run(kNever - 1'000);
    } else {
      board.run_us(10);
      board.stop_clock("sdio");
      board.run_ms(10);
    }
    CHECK(board.peek("sdio.DCOUNT") == 512);
    if (at_the_end) continue;
    board.clock({"sdio"});
    CHECK(board.read("sdio.DCOUNT") == 512);
    board.run_us(15);
    CHECK(board.read("sdio.DCOUNT") == 508);
  }
}

// ── QUADSPI and its flash chip ────────────────────────────────────────

TEST_CASE("stm32 quadspi: a command stands still without a clock, and one before the end of time isn't over at once") {
  for (const bool at_the_end : {false, true}) {
    CAPTURE(at_the_end);
    TestBoard board("nucleo_l476rg", [](BoardSpec& b) { part_of(b, "quadspi").params["flash"] = std::string("n25q128a"); });
    board.clock({"quadspi"});
    board.write("quadspi.DCR", 23u << 16);
    board.write("quadspi.CR", 255u << 24 | 1);  // 4 MHz / 256: each byte takes 512 us
    board.write("quadspi.DLR", 2);
    if (at_the_end) board.system().run(kNever - 5'000);
    board.write("quadspi.CCR", 1u << 26 | 1u << 24 | 1u << 8 | 0x9F);  // read the chip's name
    if (at_the_end) {
      board.system().run(kNever - 1'000);
      CHECK((board.peek("quadspi.SR") & 2) == 0);
      continue;
    }
    board.run_us(1500);
    board.stop_clock("quadspi");
    board.run_ms(100);
    CHECK((board.peek("quadspi.SR") & 2) == 0);
    board.clock({"quadspi"});
    CHECK((board.read("quadspi.SR") & 2) == 0);
    CHECK(board.wait("quadspi.SR", 2, 2) == doctest::Approx(548'000).epsilon(0.02));  // of 4 x 512 us
    CHECK((board.read("quadspi.DR") & 0xFF'FFFF) == 0x18BA20);
  }
}

// ── Ethernet (ch. 33) ─────────────────────────────────────────────────

namespace {

constexpr uint32_t kTx = 0x2000'0000, kRx = 0x2000'0100, kTxData = 0x2000'1000, kRxData = 0x2000'2000;

uint16_t mdio(TestBoard& board, uint32_t reg, int write = -1) {
  if (write >= 0) board.write("eth.MACMIIDR", static_cast<uint32_t>(write));
  board.write("eth.MACMIIAR", reg << 6 | 4u << 2 | (write >= 0 ? 2 : 0) | 1);
  board.wait("eth.MACMIIAR", 1, 0);
  return static_cast<uint16_t>(board.read("eth.MACMIIDR"));
}

// The MAC at 02:00:00:00:00:01, two receive descriptors of 1536 bytes, one to
// send, all on rings.
struct EthBoard : TestBoard {
  explicit EthBoard(uint32_t mac_options = 0)
      : TestBoard("nucleo_f429zi", [](BoardSpec& b) { part_of(b, "eth").params["link_up_ms"] = int64_t{1}; }) {
    start(*this, mac_options);
  }
  static void start(TestBoard& board, uint32_t mac_options);
};

void EthBoard::start(TestBoard& board, uint32_t mac_options) {
  run_at_168_mhz(board);
  board.set("rcc.AHB1ENR", 7u << 25);
  board.set("eth.DMABMR", 1);
  board.wait("eth.DMABMR", 1, 0);
  board.run_ms(2);
  board.write("eth.MACA0HR", 0x0100);
  board.write("eth.MACA0LR", 0x0000'0002);
  for (uint32_t i = 0; i < 2; ++i) {
    board.write(kRx + 16 * i, 1u << 31);
    board.write(kRx + 16 * i + 4, 1536 | (i == 1 ? 1u << 15 : 0));
    board.write(kRx + 16 * i + 8, kRxData + 0x800 * i);
    board.write(kRx + 16 * i + 12, 0);
  }
  board.write("eth.DMARDLAR", kRx);
  board.write("eth.DMATDLAR", kTx);
  board.write("eth.DMAIER", 1u << 16 | 1u << 6 | 1u);
  board.write("eth.MACCR", 0x8000 | 1u << 14 | 1u << 11 | 3u << 2 | mac_options);
  board.write("eth.DMAOMR", 1u << 21 | 1u << 1);
}

void store(TestBoard& board, uint32_t address, const Frame& bytes) {
  for (size_t i = 0; i < bytes.size(); ++i) board.write(address + static_cast<uint32_t>(i), bytes[i], 1);
}

Frame load(TestBoard& board, uint32_t address, size_t size) {
  Frame bytes;
  for (size_t i = 0; i < size; ++i) bytes.push_back(static_cast<uint8_t>(board.read(address + static_cast<uint32_t>(i), 1)));
  return bytes;
}

// A UDP packet without checksums.
Frame udp(const Frame& to) {
  Frame frame = to;
  for (const int byte : {2, 0, 0, 0, 0, 1, 8, 0,                                            // from, IPv4
                             0x45, 0, 0, 32, 0, 1, 0, 0, 64, 17, 0, 0, 10, 0, 0, 1, 10, 0, 0, 2,  // the IP header
                             0x12, 0x34, 0x56, 0x78, 0, 12, 0, 0, 1, 2, 3, 4}) {
    frame.push_back(static_cast<uint8_t>(byte));
  }
  return frame;
}

const Frame kUs{2, 0, 0, 0, 0, 1}, kBroadcast(6, 0xFF), kOther{2, 0, 0, 0, 0, 9};

}  // namespace

TEST_CASE("stm32 eth: the PHY negotiates and says so over MDIO") {
  TestBoard board("nucleo_f429zi");
  board.set("rcc.AHB1ENR", 7u << 25);
  CHECK(mdio(board, 2) == 0x0007);
  CHECK(mdio(board, 3) == 0xC131);
  CHECK((mdio(board, 1) & 4) == 0);
  board.run_ms(1100);
  CHECK((mdio(board, 1) & 0x24) == 0x24);
  CHECK((mdio(board, 31) >> 2 & 7) == 6);  // 100 Mbit/s, full duplex
  mdio(board, 0, 0x1200);
  CHECK((mdio(board, 1) & 4) == 0);
  board.run_ms(1100);
  board.input("eth-phy", 0, 1);  // the cable is pulled
  CHECK((mdio(board, 1) & 4) == 0);
}

TEST_CASE("stm32 eth: a frame goes out with its checksums, and its descriptor comes back") {
  EthBoard board;
  const Frame frame = udp(kBroadcast);
  store(board, kTxData, frame);
  board.write(kTx, 1u << 31 | 1u << 30 | 3u << 28 | 3u << 22 | 1u << 21);
  board.write(kTx + 4, static_cast<uint32_t>(frame.size()));
  board.write(kTx + 8, kTxData);
  board.set("eth.DMAOMR", 1u << 13);
  REQUIRE(board.sent("eth").size() == 1);
  const Frame sent = board.sent("eth")[0].frame;
  REQUIRE(sent.size() == frame.size());
  const auto ip = stm32::find_ip(sent);
  REQUIRE(ip.has_value());
  CHECK(stm32::header_checksum_good(sent, *ip));
  CHECK(stm32::payload_checksum_good(sent, *ip));
  const bool filled = sent[40] != 0 || sent[41] != 0;
  CHECK(filled);
  CHECK((board.read(kTx) >> 31) == 1);
  board.run_us(7);  // 84 bytes at 100 Mbit/s: 6.72 us
  CHECK((board.read(kTx) >> 31) == 0);
  CHECK(board.irq(61));
  CHECK((board.read("eth.DMASR") & 0x1'0001) == 0x1'0001);
  board.write("eth.DMASR", 0x1'0005);
  CHECK_FALSE(board.irq(61));
}

TEST_CASE("stm32 eth: a frame on its way out stands still without a clock, and isn't over at once at the end of time") {
  for (const bool at_the_end : {false, true}) {
    CAPTURE(at_the_end);
    EthBoard board;
    const Frame frame = udp(kBroadcast);
    store(board, kTxData, frame);
    board.write(kTx, 1u << 31 | 1u << 30 | 3u << 28 | 1u << 21);
    board.write(kTx + 4, static_cast<uint32_t>(frame.size()));
    board.write(kTx + 8, kTxData);
    if (at_the_end) board.system().run(kNever - 3'000);
    board.set("eth.DMAOMR", 1u << 13);
    if (at_the_end) {
      board.system().run(kNever - 500);
      CHECK((board.read(kTx) >> 31) == 1);
      continue;
    }
    board.run_us(2);
    board.stop_clock("eth");
    board.run_us(100);
    CHECK((board.read(kTx) >> 31) == 1);
    CHECK_FALSE(board.irq(61));
    board.clock({"eth"});
    board.run_us(3);
    CHECK((board.read(kTx) >> 31) == 1);
    board.run_us(3);
    CHECK((board.read(kTx) >> 31) == 0);
    CHECK(board.irq(61));
  }
}

TEST_CASE("stm32 eth: received frames are filtered, padded, and stored with their FCS") {
  EthBoard board;
  board.receive("eth", udp(kOther));
  CHECK_FALSE(board.irq(61));
  board.receive("eth", udp(kUs));
  CHECK(board.irq(61));
  const uint32_t status = board.read(kRx);
  CHECK((status >> 31) == 0);
  CHECK((status >> 8 & 3) == 3);  // first and last
  CHECK((status >> 16 & 0x3FFF) == 64);
  const Frame stored = load(board, kRxData, 64);
  const Frame body(stored.begin(), stored.begin() + 60);
  CHECK(std::equal(kUs.begin(), kUs.end(), body.begin()));
  const uint32_t crc = stm32::ethernet_crc(body);
  CHECK(stored[60] == (crc & 0xFF));
  CHECK(stored[63] == (crc >> 24));
  board.receive("eth", udp(kBroadcast));
  CHECK((board.read(kRx + 16) >> 31) == 0);
}

TEST_CASE("stm32 eth: without a descriptor a frame waits, and is stored on a poll demand") {
  EthBoard board;
  for (int i = 0; i < 3; ++i) board.receive("eth", udp(kUs));
  CHECK((board.read("eth.DMASR") >> 7 & 1) == 1);         // RBUS
  CHECK((board.read("eth.DMASR") >> 17 & 7) == 4);        // suspended
  board.write(kRx, 1u << 31);
  board.write("eth.DMARPDR", 1);
  CHECK((board.read(kRx) >> 31) == 0);
  for (int i = 0; i < 40; ++i) board.receive("eth", udp(kUs));
  CHECK((board.read("eth.DMAMFBOCR") & 0xFFFF) == 40 - 34);  // 2 KB hold 34 of 60 bytes
}

TEST_CASE("stm32 eth: receive checksum offload drops what is damaged") {
  EthBoard board(1u << 10);
  Frame frame = udp(kUs);
  const auto ip = stm32::find_ip(frame);
  stm32::insert_header_checksum(frame, *ip);
  stm32::insert_payload_checksum(frame, *ip, true);
  frame[45] ^= 1;
  board.receive("eth", frame);
  CHECK_FALSE(board.irq(61));
  frame[45] ^= 1;
  board.receive("eth", frame);
  CHECK(board.irq(61));
}

TEST_CASE("stm32 eth: the 1588 clock runs, is set, and has an alarm") {
  EthBoard board;
  board.write("eth.PTPSSIR", 20);
  board.write("eth.PTPTSAR", 0x4C30'C30C);  // 50 MHz out of 168 MHz: 2^32 x 50 / 168
  board.write("eth.PTPTSCR", 1u | 1u << 9 | 1u << 1 | 1u << 5);
  board.write("eth.PTPTSHUR", 100);
  board.write("eth.PTPTSLUR", 0);
  board.set("eth.PTPTSCR", 1u << 2);
  board.run_ms(500);
  CHECK(board.read("eth.PTPTSHR") == 100);
  CHECK(board.read("eth.PTPTSLR") == doctest::Approx(500'000'000).epsilon(0.0001));
  board.write("eth.PTPTTHR", 101);
  board.write("eth.PTPTTLR", 0);
  board.write("eth.MACIMR", 0);
  board.set("eth.PTPTSCR", 1u << 4);
  board.run_ms(499);
  CHECK_FALSE(board.irq(61));
  board.run_ms(2);
  CHECK(board.irq(61));
  CHECK((board.read("eth.PTPTSSR") & 2) == 2);
  CHECK_FALSE(board.irq(61));
}
