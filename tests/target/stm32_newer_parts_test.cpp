// The parts of the families after the F4, each in the place of an F4's part on one of
// its boards: SPI with FIFOs, EXTI with several banks, DMA channels, DMAMUX, the
// RTC with a TAMP and CAN FD.
#include <doctest/doctest.h>

#include <string>
#include <vector>

#include "costar_spi.h"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

TestBoard::Change with(const std::string& part, const std::string& type, const Params& params = {}) {
  return [=](BoardSpec& board) {
    PeripheralSpec& spec = part_of(board, part);
    spec.type = type;
    std::erase_if(spec.params, [](const auto& param) { return param.first != "clock" && param.first != "cs"; });
    for (const auto& [name, value] : params) spec.params[name] = value;
  };
}

// Data frames of 8 bits: a part that inverts what it gets.
std::vector<Frame> invert(const Frame& request) {
  Frame reply{request[0], request[1], COSTAR_SPI_OK};
  const size_t wanted = static_cast<size_t>(request[5]) << 8 | request[6];
  for (size_t i = 0; i < wanted; ++i) {
    const size_t at = COSTAR_SPI_REQUEST_HEADER + i;
    reply.push_back(static_cast<uint8_t>(at < request.size() ? ~request[at] : 0xFF));
  }
  return {reply};
}

constexpr uint32_t kMaster = 1u << 2 | 3u << 8, kSpiOn = 1u << 6;

TestBoard spi_board() { return TestBoard("stm32f4_disco", with("spi1", "stm32-spi-v2", {{"cs", std::string("low")}})); }

}  // namespace

// ── SPI ───────────────────────────────────────────────────────────────

TEST_CASE("stm32 spi v2: a halfword written to DR is two data frames of 8 bits") {
  TestBoard board = spi_board();
  board.answer("spi1", invert);
  board.clock({"spi1"});
  board.write("spi1.CR1", kMaster | kSpiOn | 1u << 3);  // 4 MHz
  board.write("spi1.DR", 0x2211, 2);
  board.wait("spi1.SR", 1, 1, 100, 10);  // RXNE at two bytes
  CHECK(board.now() == doctest::Approx(4000).epsilon(0.02));
  CHECK((board.read("spi1.SR") >> 9 & 3) == 2);  // FRLVL
  CHECK(board.read("spi1.DR", 2) == 0xDDEE);
  CHECK((board.read("spi1.SR") & 0x683) == 2);  // TXE alone
}

TEST_CASE("stm32 spi v2: RXNE at one byte with FRXTH, and bytes taken one by one") {
  TestBoard board = spi_board();
  board.answer("spi1", invert);
  board.clock({"spi1"});
  board.write("spi1.CR1", kMaster | kSpiOn);
  board.write("spi1.DR", 1, 1);
  board.run_us(10);
  CHECK((board.read("spi1.SR") & 0x601) == 0x200);  // a quarter full
  board.set("spi1.CR2", 1u << 12);
  CHECK((board.read("spi1.SR") & 1) == 1);
  CHECK(board.read("spi1.DR", 1) == 0xFE);
}

TEST_CASE("stm32 spi v2: a fifth byte that nobody made room for overruns") {
  TestBoard board = spi_board();
  board.clock({"spi1"});
  board.write("spi1.CR1", kMaster | kSpiOn);
  for (const uint32_t two : {0x0201, 0x0403, 0x0605}) {
    board.wait("spi1.SR", 2, 2);
    board.write("spi1.DR", two, 2);
    board.run_us(5);
  }
  CHECK((board.read("spi1.SR") & 0x640) == 0x640);  // OVR, FRLVL full
  board.read("spi1.DR", 2);
  board.read("spi1.SR");
  CHECK((board.read("spi1.SR") & 0x40) == 0);
}

TEST_CASE("stm32 spi v2: each mistake has a warning of its own") {
  TestBoard board = spi_board();
  board.clock({"spi1"});
  const Frame request{0, 1, COSTAR_SPI_SELECT, 0, 1, 0, 1, 0x55};
  board.receive("spi1", request);
  CHECK(board.warnings("while SPI is off") == 1);
  board.write("spi1.CR1", kSpiOn);  // a slave
  board.write("spi1.CR2", 0xF00);
  CHECK(board.warnings("CR2.DS changes") == 1);
  const Frame two_frames{0, 1, COSTAR_SPI_SELECT, 0, 4, 0, 4, 1, 2, 3, 4};
  board.receive("spi1", two_frames);
  board.receive("spi1", two_frames);
  CHECK(board.warnings("arrives during another") == 1);
}

TEST_CASE("stm32 spi, old and v2: a slave that is turned off answers the rest with 1s, and then takes other requests") {
  for (const bool v2 : {false, true}) {
    CAPTURE(v2);
    TestBoard board("stm32f4_disco", v2 ? with("spi1", "stm32-spi-v2") : TestBoard::Change{});
    board.clock({"spi1"});
    if (v2) board.write("spi1.CR2", 0x700 | 1u << 12);  // 8 bits
    board.write("spi1.CR1", kSpiOn);
    board.write("spi1.DR", 0xA5, 1);
    board.receive("spi1", {0, 7, COSTAR_SPI_SELECT, 0, 3, 0, 3, 1, 2, 3});
    board.run_us(12);  // a byte takes 8 us
    CHECK(board.sent("spi1").empty());
    board.write("spi1.CR1", 0);
    REQUIRE(board.sent("spi1").size() == 1);
    CHECK(board.sent("spi1")[0].frame == Frame{0, 7, COSTAR_SPI_OK, 0xA5, 0, 0xFF});  // the second byte had begun
    board.read("spi1.DR", 1);
    board.write("spi1.CR1", kSpiOn);
    board.write("spi1.DR", 0x5A, 1);
    board.receive("spi1", {0, 8, COSTAR_SPI_SELECT, 0, 1, 0, 1, 4});
    board.run_us(12);
    REQUIRE(board.sent("spi1").size() == 2);
    CHECK(board.sent("spi1")[1].frame == Frame{0, 8, COSTAR_SPI_OK, 0x5A});
    CHECK(board.read("spi1.DR", 1) == 4);
  }
}

TEST_CASE("stm32 spi: a slave with one line that it sends on receives nothing") {
  TestBoard board;
  board.clock({"spi1"});
  board.write("spi1.CR1", kSpiOn | 3u << 14);  // BIDIMODE, BIDIOE
  board.write("spi1.DR", 0xA5);
  board.receive("spi1", {0, 1, COSTAR_SPI_SELECT, 0, 1, 0, 1, 0x3C});
  board.run_us(10);
  REQUIRE(board.sent("spi1").size() == 1);
  CHECK(board.sent("spi1")[0].frame == Frame{0, 1, COSTAR_SPI_OK, 0xA5});
  CHECK((board.read("spi1.SR") & 1) == 0);
}

TEST_CASE("stm32 spi v2: DMA moves an odd number of bytes in pairs, and the last alone") {
  TestBoard board = spi_board();
  board.answer("spi1", invert);
  board.clock({"spi1", "dma2"});
  for (uint32_t i = 0; i < 5; ++i) board.write(0x2000'0000 + i, 0x11 * (i + 1), 1);
  const auto stream = [&](const std::string& n, uint32_t memory, uint32_t direction) {
    board.write("dma2.S" + n + "PAR", board.address("spi1.DR"));
    board.write("dma2.S" + n + "M0AR", memory);
    board.write("dma2.S" + n + "NDTR", 3);
    board.write("dma2.S" + n + "CR", 3u << 25 | 1u << 13 | 1u << 11 | 1u << 10 | direction << 6 | 1);
  };
  stream("2", 0x2000'0100, 0);
  stream("3", 0x2000'0000, 1);
  board.write("spi1.CR2", 7u << 8 | 3u << 13 | 3);  // LDMA_TX, LDMA_RX
  board.write("spi1.CR1", kMaster | kSpiOn);
  board.run_us(50);
  CHECK((board.read("dma2.LISR") >> 16 & 0x20) != 0);
  for (uint32_t i = 0; i < 5; ++i) CHECK(board.read(0x2000'0100 + i, 1) == (~(0x11 * (i + 1)) & 0xFF));
  CHECK((board.read("spi1.SR") & 0x1E80) == 0);  // nothing left, not busy
}

TEST_CASE("stm32 spi v2: DMA that sends and receives byte by byte takes each byte once") {
  TestBoard board = spi_board();
  board.answer("spi1", invert);
  board.clock({"spi1", "dma2"});
  for (uint32_t i = 0; i < 8; ++i) board.write(0x2000'0000 + i, i + 1, 1);
  const auto stream = [&](const std::string& n, uint32_t memory, uint32_t direction) {
    board.write("dma2.S" + n + "PAR", board.address("spi1.DR"));
    board.write("dma2.S" + n + "M0AR", memory);
    board.write("dma2.S" + n + "NDTR", 8);
    board.write("dma2.S" + n + "CR", 3u << 25 | 1u << 10 | direction << 6 | 1);
  };
  stream("2", 0x2000'0100, 0);
  stream("3", 0x2000'0000, 1);
  board.write("spi1.CR2", 7u << 8 | 1u << 12 | 3);  // FRXTH
  board.write("spi1.CR1", kMaster | kSpiOn);
  board.run_us(50);
  CHECK(board.read("dma2.S2NDTR") == 0);
  for (uint32_t i = 0; i < 8; ++i) CHECK(board.read(0x2000'0100 + i, 1) == (~(i + 1) & 0xFF));
}

TEST_CASE("stm32 spi v2: a CRC follows the last byte") {
  TestBoard board("stm32f4_disco", with("spi1", "stm32-spi-v2", {{"loopback", true}}));
  board.clock({"spi1"});
  board.write("spi1.CRCPR", 0x07);
  board.write("spi1.CR2", 7u << 8 | 1u << 12);
  board.write("spi1.CR1", kMaster | 1u << 13);
  board.write("spi1.CR1", kMaster | kSpiOn | 1u << 13);
  for (const char c : std::string("123456789")) {
    board.wait("spi1.SR", 2, 2);
    board.write("spi1.DR", static_cast<uint8_t>(c), 1);
    if (c == '9') board.set("spi1.CR1", 1u << 12);  // CRCNEXT
    board.wait("spi1.SR", 1, 1);
    CHECK(board.read("spi1.DR", 1) == static_cast<uint8_t>(c));
  }
  board.wait("spi1.SR", 1, 1);
  CHECK(board.read("spi1.DR", 1) == 0xF4);  // CRC-8's check value
  CHECK((board.read("spi1.SR") & 0x10) == 0);
}

// ── SPI: a CRC and DMA, without CRCNEXT ──────────────────────────────

namespace {

constexpr uint32_t kCrcNext = 1u << 12, kCrcOn = 1u << 13, kPolynomial = 0x1021;
constexpr uint32_t kSource = 0x2000'0000, kTarget = 0x2000'0100;

// Data frames of 8 or 16 bits, the most significant bit first.
uint32_t crc_of(const std::vector<uint32_t>& data, unsigned data_bits, unsigned crc_bits) {
  const uint32_t mask = (1u << crc_bits) - 1;
  uint32_t crc = 0;
  for (const uint32_t frame : data) {
    for (unsigned i = data_bits; i-- > 0;) {
      const bool invert = (crc >> (crc_bits - 1) & 1) != (frame >> i & 1);
      crc = (crc << 1 & mask) ^ (invert ? kPolynomial & mask : 0);
    }
  }
  return crc;
}

// The old SPI or the one with FIFOs, on the pins of an F4: DMA2's stream 2 receives and its
// stream 3 transmits.
struct CrcBoard {
  bool v2;
  unsigned data_bits;
  bool crc16 = data_bits == 16;  // the old one's CRC is as wide as its data
  std::string name = "stm32f4_disco";
  TestBoard board{name, [this](BoardSpec& b) {
                    if (v2 && name == "stm32f4_disco") with("spi1", "stm32-spi-v2")(b);
                    part_of(b, "spi1").params["cs"] = std::string("low");
                  }};

  unsigned bytes() const { return data_bits / 8; }

  void stream(const std::string& n, uint32_t memory, size_t count, bool transmits, bool circular = false, unsigned width = 0) {
    const uint32_t size = (width != 0 ? width : bytes()) / 2;
    board.write("dma2.S" + n + "PAR", board.address("spi1.DR"));
    board.write("dma2.S" + n + "M0AR", memory);
    board.write("dma2.S" + n + "NDTR", static_cast<uint32_t>(count));
    board.write("dma2.S" + n + "CR", 3u << 25 | size << 13 | size << 11 | 1u << 10 | (circular ? 1u << 8 : 0) |
                                         (transmits ? 1u << 6 : 0) | 1);
  }
  void send(const std::vector<uint32_t>& data, bool circular = false) {
    for (size_t i = 0; i < data.size(); ++i) board.write(kSource + static_cast<uint32_t>(i) * bytes(), data[i], bytes());
    stream("3", kSource, data.size(), true, circular);
  }
  void receive(size_t count) { stream("2", kTarget, count, false); }
  std::vector<uint32_t> received(size_t count) {
    std::vector<uint32_t> data;
    for (size_t i = 0; i < count; ++i) data.push_back(board.read(kTarget + static_cast<uint32_t>(i) * bytes(), bytes()));
    return data;
  }

  void start(uint32_t control, uint32_t dma, uint32_t more = 0) {
    board.write("spi1.CRCPR", kPolynomial);
    board.write("spi1.CR2", dma | more | (v2 ? (data_bits - 1) << 8 | (data_bits == 8 ? 1u << 12 : 0) : 0));  // DS, FRXTH
    const uint32_t wide = v2 ? crc16 : data_bits == 16;
    board.write("spi1.CR1", control | kCrcOn | wide << 11);
    board.write("spi1.CR1", control | kCrcOn | wide << 11 | kSpiOn);
  }

  uint32_t crc(const std::vector<uint32_t>& data) const { return crc_of(data, data_bits, crc16 ? 16 : 8); }
  // Data frames as they are on the wire, with their CRC.
  Frame on_wire(const std::vector<uint32_t>& data) const {
    Frame wire;
    const auto put = [&](uint32_t value, unsigned bits) {
      for (unsigned i = bits; i > 0; i -= 8) wire.push_back(static_cast<uint8_t>(value >> (i - 8)));
    };
    for (const uint32_t frame : data) put(frame, data_bits);
    put(crc(data), crc16 ? 16 : 8);
    return wire;
  }
  // The data that it sent as a master.
  Frame sent() {
    Frame wire;
    for (const TestBoard::Sent& s : board.sent("spi1")) wire.insert(wire.end(), s.frame.begin() + COSTAR_SPI_REQUEST_HEADER, s.frame.end());
    return wire;
  }
  // A part that sends this, and then 1s.
  void part_sends(Frame data) {
    board.answer("spi1", [data = std::move(data), at = size_t{0}](const Frame& request) mutable {
      Frame reply{request[0], request[1], COSTAR_SPI_OK};
      for (size_t left = request[6]; left != 0; --left, ++at) reply.push_back(at < data.size() ? data[at] : 0xFF);
      return std::vector<Frame>{reply};
    });
  }
  // A master's message to it, and the answer.
  Frame exchange(const Frame& data) {
    const auto size = static_cast<uint8_t>(data.size());
    Frame request{0, 1, COSTAR_SPI_SELECT, 0, size, 0, size};
    request.insert(request.end(), data.begin(), data.end());
    board.receive("spi1", request);
    board.run_us(8 * size + 10);
    REQUIRE(board.sent("spi1").size() == 1);
    const Frame reply = board.sent("spi1")[0].frame;
    return {reply.begin() + COSTAR_SPI_REPLY_HEADER, reply.end()};
  }
  // What is left to read is the CRC.
  void has_crc(uint32_t expected, bool wrong = false) {
    CHECK((board.read("spi1.SR") & 0x51) == (wrong ? 0x11 : 0x01));  // OVR, CRCERR, RXNE
    if (crc16 && data_bits == 8) {
      CHECK(board.read("spi1.DR", 1) == expected >> 8);
      expected &= 0xFF;
    }
    CHECK(board.read("spi1.DR", bytes()) == expected);
  }
};

struct CrcCase {
  bool v2;
  unsigned data_bits;
  bool crc16;
};
const std::vector<CrcCase> kCrcCases{{false, 8, false}, {false, 16, true}, {true, 8, false}, {true, 8, true}, {true, 16, true}};

const std::vector<uint32_t> kOut{0x31, 0x32, 0x93}, kIn{0xA5, 0x0F, 0x77};

}  // namespace

TEST_CASE("stm32 spi: a master's CRC follows the last data that DMA writes") {
  for (const auto& [v2, data_bits, crc16] : kCrcCases) {
    for (const bool spoilt : {false, true}) {
      CAPTURE(v2);
      CAPTURE(data_bits);
      CAPTURE(crc16);
      CAPTURE(spoilt);
      CrcBoard spi{v2, data_bits, crc16};
      spi.board.clock({"spi1", "dma2"});
      Frame answer = spi.on_wire(kIn);
      if (spoilt) answer.back() ^= 1;
      spi.part_sends(answer);
      spi.receive(kIn.size());
      spi.send(kOut);
      spi.start(kMaster, 3);
      spi.board.run_us(100);
      CHECK(spi.sent() == spi.on_wire(kOut));
      CHECK(spi.received(kIn.size()) == kIn);
      CHECK((spi.board.read("spi1.SR") & 0x80) == 0);
      spi.has_crc(spi.crc(kIn) ^ (spoilt ? 1 : 0), spoilt);
      CHECK(spi.board.warnings() == 0);
    }
  }
}

TEST_CASE("stm32f7 spi: DMA2 and the F7's own SPI send and check a CRC without CRCNEXT, as a master and as a slave") {
  for (const auto& [v2, data_bits, crc16] : kCrcCases) {
    if (!v2) continue;
    for (const char* name : {"nucleo_f746zg", "nucleo_f767zi"}) {
      for (const bool is_master : {true, false}) {
        CAPTURE(name);
        CAPTURE(data_bits);
        CAPTURE(crc16);
        CAPTURE(is_master);
        CrcBoard spi{v2, data_bits, crc16, name};
        spi.board.clock({"spi1", "dma2"});
        if (is_master) spi.part_sends(spi.on_wire(kIn));
        spi.receive(kIn.size());
        spi.send(kOut);
        spi.start(is_master ? kMaster : 0, 3);
        const Frame sent = is_master ? (spi.board.run_us(100), spi.sent()) : spi.exchange(spi.on_wire(kIn));
        CHECK(sent == spi.on_wire(kOut));
        CHECK(spi.received(kIn.size()) == kIn);
        spi.has_crc(spi.crc(kIn));
        CHECK(spi.board.warnings() == 0);
      }
    }
  }
}

TEST_CASE("stm32 spi: the CRC follows also if firmware turns the transmit DMA off once that is done") {
  for (const auto& [v2, data_bits, crc16] : kCrcCases) {
    CAPTURE(v2);
    CAPTURE(data_bits);
    CAPTURE(crc16);
    CrcBoard spi{v2, data_bits, crc16};
    spi.board.clock({"spi1", "dma2"});
    spi.part_sends(spi.on_wire(kIn));
    spi.receive(kIn.size());
    spi.send(kOut);
    spi.start(kMaster | 5u << 3, 3);  // 250 kHz
    spi.board.wait("dma2.S3NDTR", 0xFFFF, 0);
    spi.board.clear("spi1.CR2", 2);  // TXDMAEN, while the last data is still on its way
    spi.board.run_ms(1);
    CHECK(spi.sent() == spi.on_wire(kOut));
    CHECK(spi.received(kIn.size()) == kIn);
    spi.has_crc(spi.crc(kIn));
  }
}

TEST_CASE("stm32 spi: a master that only transmits sends the CRC after DMA's last data, too") {
  for (const auto& [v2, data_bits, crc16] : kCrcCases) {
    CAPTURE(v2);
    CAPTURE(data_bits);
    CAPTURE(crc16);
    CrcBoard spi{v2, data_bits, crc16};
    spi.board.clock({"spi1", "dma2"});
    spi.send(kOut);
    spi.start(kMaster | 3u << 14, 2);  // BIDIMODE, BIDIOE
    spi.board.run_us(100);
    CHECK(spi.sent() == spi.on_wire(kOut));
    CHECK((spi.board.read("spi1.SR") & 0xD3) == 2);  // TXE alone
  }
}

TEST_CASE("stm32 spi: a master that only receives checks the CRC after the last data that DMA reads") {
  for (const auto& [v2, data_bits, crc16] : kCrcCases) {
    for (const bool spoilt : {false, true}) {
      CAPTURE(v2);
      CAPTURE(data_bits);
      CAPTURE(crc16);
      CAPTURE(spoilt);
      CrcBoard spi{v2, data_bits, crc16};
      spi.board.clock({"spi1", "dma2"});
      Frame answer = spi.on_wire(kIn);
      if (spoilt) answer.back() ^= 1;
      spi.part_sends(answer);
      spi.receive(kIn.size());
      spi.start(kMaster | 1u << 10 | 5u << 3, 1);  // RXONLY, 250 kHz
      const Time frames = (spi.on_wire(kIn).size() * 8 + 4) * 4'000;
      spi.board.run_ns(frames);
      CHECK(spi.received(kIn.size()) == kIn);
      spi.has_crc(spi.crc(kIn) ^ (spoilt ? 1 : 0), spoilt);
    }
  }
}

TEST_CASE("stm32 spi: a slave sends and checks the CRC by DMA as a master does") {
  for (const auto& [v2, data_bits, crc16] : kCrcCases) {
    for (const bool both : {false, true}) {
      CAPTURE(v2);
      CAPTURE(data_bits);
      CAPTURE(crc16);
      CAPTURE(both);
      CrcBoard spi{v2, data_bits, crc16};
      spi.board.clock({"spi1", "dma2"});
      spi.receive(kIn.size());
      if (both) spi.send(kOut);
      spi.start(0, both ? 3 : 1);
      const Frame answer = spi.exchange(spi.on_wire(kIn));
      if (both) CHECK(answer == spi.on_wire(kOut));
      CHECK(spi.received(kIn.size()) == kIn);
      spi.has_crc(spi.crc(kIn));
    }
  }
}

TEST_CASE("stm32 spi: a slave sends its CRC after CRCNEXT") {
  for (const bool v2 : {false, true}) {
    CAPTURE(v2);
    CrcBoard spi{v2, 8};
    spi.board.clock({"spi1"});
    spi.start(0, 0);
    spi.board.write("spi1.DR", 0x31, 1);
    spi.board.set("spi1.CR1", kCrcNext);
    CHECK(spi.exchange(spi.on_wire({0xA5})) == spi.on_wire({0x31}));
    CHECK((spi.board.read("spi1.CR1") & kCrcNext) == 0);
    CHECK((spi.board.read("spi1.SR") & 0x10) == 0);
  }
}

TEST_CASE("stm32 spi v2: a CRC follows an odd number of bytes that DMA moves in pairs") {
  CrcBoard spi{true, 8, true};
  spi.board.clock({"spi1", "dma2"});
  const std::vector<uint32_t> out{0x31, 0x32, 0x93, 0x44, 0x5A};
  spi.part_sends(spi.on_wire(out));
  for (uint32_t i = 0; i < out.size(); ++i) spi.board.write(kSource + i, out[i], 1);
  spi.stream("2", kTarget, 3, false, false, 2);
  spi.stream("3", kSource, 3, true, false, 2);
  spi.start(kMaster, 3, 3u << 13);  // LDMA_TX, LDMA_RX
  spi.board.clear("spi1.CR2", 1u << 12);
  spi.board.run_us(100);
  CHECK(spi.sent() == spi.on_wire(out));
  CHECK((spi.board.read("spi1.SR") & 0x10) == 0);
  CHECK(spi.received(5) == out);
}

TEST_CASE("stm32 spi v2: each round of circular DMA has a CRC of its own") {
  CrcBoard spi{true, 8};
  spi.board.clock({"spi1", "dma2"});
  spi.send(kOut, /*circular=*/true);
  spi.start(kMaster | 3u << 14, 2);
  spi.board.run_us(12);
  const Frame once = spi.on_wire(kOut), sent = spi.sent();
  REQUIRE(sent.size() >= 2 * once.size());
  CHECK(Frame(sent.begin(), sent.begin() + 4) == once);
  CHECK(Frame(sent.begin() + 4, sent.begin() + 8) == once);
}

TEST_CASE("stm32 spi: a CRC with circular DMA stops the machine where the chip has no use for it") {
  {
    CrcBoard spi{false, 8};
    spi.board.clock({"spi1", "dma2"});
    spi.send(kOut, /*circular=*/true);
    spi.start(kMaster, 2);
    spi.board.run_us(100);
    CHECK(spi.board.unsupported("a CRC with circular DMA"));
  }
  for (const bool v2 : {false, true}) {
    CAPTURE(v2);
    CrcBoard spi{v2, 8};
    spi.board.clock({"spi1", "dma2"});
    spi.stream("2", kTarget, 3, false, /*circular=*/true);
    spi.start(kMaster | 1u << 10, 1);
    spi.board.run_us(100);
    CHECK(spi.board.unsupported("a CRC with circular DMA"));
  }
}

// ── EXTI ──────────────────────────────────────────────────────────────

TEST_CASE("stm32 exti v2: pins, and several lines on one interrupt") {
  TestBoard board("stm32f4_disco", [](BoardSpec& b) {
    with("exti", "stm32-exti-v2", {{"lines", std::string("0-1 2-3 4-15")}})(b);
    part_of(b, "exti").irqs = {5, 6, 7};
  });
  board.clock({"syscfg", "gpiob", "gpioc"});
  board.write("syscfg.EXTICR2", 1u << 4);  // PB5
  board.write("exti.IMR1", 1u << 5 | 1u << 1);
  board.write("exti.RTSR1", 1u << 5);
  board.input("gpioc", 16 + 5, 1);
  CHECK_FALSE(board.irq(7));
  board.input("gpiob", 16 + 5, 1);
  CHECK(board.irq(7));
  board.write("exti.PR1", 1u << 5);
  CHECK_FALSE(board.irq(7));
  board.input("gpiob", 16 + 5, 0);  // a falling edge
  CHECK_FALSE(board.irq(7));
  board.write("exti.SWIER1", 1u << 1 | 1u << 2);
  CHECK(board.irq(5));
  CHECK(board.read("exti.PR1") == 1u << 1);  // line 2 is masked
}

TEST_CASE("stm32 exti v2: the G0's edges have a register each, and it chooses the ports") {
  TestBoard board("stm32f4_disco", [](BoardSpec& b) {
    with("exti", "stm32-exti-v2", {{"layout", std::string("g0")}, {"lines", std::string("0-1 2-3 4-15")}, {"reset_IMR1", 0xFFF8'0000}})(b);
    part_of(b, "exti").irqs = {5, 6, 7};
  });
  board.clock({"gpiob"});
  CHECK(board.read("exti.IMR1") == 0xFFF8'0000);
  board.write("exti.EXTICR1", 1u << 24);  // PB3
  board.set("exti.IMR1", 1u << 3);
  board.write("exti.RTSR1", 1u << 3);
  board.write("exti.FTSR1", 1u << 3);
  board.input("gpiob", 16 + 3, 1);
  CHECK(board.read("exti.RPR1") == 1u << 3);
  CHECK(board.read("exti.FPR1") == 0);
  board.input("gpiob", 16 + 3, 0);
  CHECK(board.read("exti.FPR1") == 1u << 3);
  board.write("exti.RPR1", 1u << 3);
  CHECK(board.irq(6));
  board.write("exti.FPR1", 1u << 3);
  CHECK_FALSE(board.irq(6));
  board.write("exti.SWIER1", 1u << 3);
  CHECK(board.read("exti.SWIER1") == 0);
  CHECK(board.irq(6));
}

// ── DMA ───────────────────────────────────────────────────────────────

namespace {

// DMA1 with channels.  Their interrupts: 11 to 17.
TestBoard channel_board(Params params) {
  return TestBoard("stm32f4_disco", [&](BoardSpec& b) {
    with("dma1", "stm32-dma-v1", params)(b);
    part_of(b, "dma1").irqs.resize(7);
  });
}

void start_channel(TestBoard& board, unsigned n, uint32_t peripheral, uint32_t memory, uint32_t count, uint32_t control) {
  const std::string number = std::to_string(n);
  board.write("dma1.CPAR" + number, peripheral);
  board.write("dma1.CMAR" + number, memory);
  board.write("dma1.CNDTR" + number, count);
  board.write("dma1.CCR" + number, control | 1);
}

void start_usart2(TestBoard& board) {
  board.clock({"usart2", "dma1"});
  board.write("usart2.BRR", 160);  // 100 us a byte
  board.write("usart2.CR1", 1u << 13 | 1u << 3 | 1u << 2);
  board.write("usart2.CR3", 1u << 7 | 1u << 6);
}

}  // namespace

TEST_CASE("stm32 dma v1: a channel sends for a USART, and says when it is half done") {
  TestBoard board = channel_board({{"channel7", std::string("i2c1_rx+usart2_tx")}});
  for (uint32_t i = 0; i < 4; ++i) board.write(0x2000'0000 + i, 'a' + i, 1);
  start_usart2(board);
  start_channel(board, 7, board.address("usart2.DR"), 0x2000'0000, 4, 1u << 7 | 1u << 4 | 1u << 2 | 1u << 1);
  board.run_us(150);
  CHECK(board.irq(17));
  CHECK((board.read("dma1.ISR") >> 24) == 5);  // GIF7, HTIF7
  board.write("dma1.IFCR", 1u << 26);
  CHECK_FALSE(board.irq(17));
  board.run_us(300);
  CHECK((board.read("dma1.ISR") >> 24) == 3);  // GIF7, TCIF7
  CHECK(board.read("dma1.CNDTR7") == 0);
  CHECK((board.read("dma1.CCR7") & 1) == 1);  // stays on
  board.write("dma1.IFCR", 1u << 24);  // CGIF clears all
  CHECK(board.read("dma1.ISR") == 0);
  CHECK(board.bytes("usart2") == Frame{'a', 'b', 'c', 'd'});
}

TEST_CASE("stm32 dma v1: circular reception, bytes into words") {
  TestBoard board = channel_board({{"channel6", std::string("usart2_rx")}});
  start_usart2(board);
  start_channel(board, 6, board.address("usart2.DR"), 0x2000'0000, 2, 2u << 10 | 1u << 7 | 1u << 5);
  board.receive("usart2", {1, 2, 3});
  board.run_ms(1);
  CHECK(board.read(0x2000'0000) == 3);
  CHECK(board.read(0x2000'0004) == 2);
  CHECK(board.read("dma1.CNDTR6") == 1);
  board.write("dma1.CNDTR6", 7);
  CHECK(board.warnings("CNDTR6") == 1);
  CHECK(board.read("dma1.CNDTR6") == 1);
}

TEST_CASE("stm32 dma v1: CSELR says which request a channel serves") {
  TestBoard board = channel_board({{"channel6", std::string("- spi2_rx usart2_rx")}});
  start_usart2(board);
  start_channel(board, 6, board.address("usart2.DR"), 0x2000'0000, 2, 1u << 7);
  board.receive("usart2", {1});
  board.run_us(50);
  CHECK(board.read("dma1.CNDTR6") == 2);
  board.write("dma1.CSELR", 2u << 20);
  CHECK(board.read("dma1.CNDTR6") == 1);
  CHECK(board.read(0x2000'0000, 1) == 1);
}

TEST_CASE("stm32 dma v1: of requests that wait together, the highest priority goes first, then the lowest channel") {
  // Channel 4 sends the byte that channel 6 receives: who goes first shows in what is sent.
  struct Case { uint32_t send, receive; uint8_t sent; };
  for (const Case& c : {Case{0, 0, 'o'}, Case{1, 0, 'o'}, Case{2, 3, 'n'}, Case{0, 1, 'n'}}) {
    CAPTURE(c.send);
    CAPTURE(c.receive);
    TestBoard board("nucleo_f103rb");
    constexpr uint32_t kByte = 0x2000'0000, kIncrements = 1u << 7, kFromMemory = 1u << 4, kDma1 = 1;
    board.write(kByte, 'o', 1);
    start_usart2(board);
    board.clock({"usart1"});
    board.write("usart1.BRR", 80);
    board.write("usart1.CR1", 1u << 13 | 1u << 3);
    start_channel(board, 4, board.address("usart1.DR"), kByte, 1, kFromMemory | kIncrements | c.send << 12);
    start_channel(board, 6, board.address("usart2.DR"), kByte, 1, kIncrements | c.receive << 12);
    // Both ask while the controller has no clock.
    board.clear("rcc.AHBENR", kDma1);
    board.receive("usart2", {'n'});
    board.write("usart1.CR3", 1u << 7);
    board.run_ms(1);
    CHECK(board.bytes("usart1").empty());
    board.set("rcc.AHBENR", kDma1);
    board.run_ms(1);
    CHECK(board.bytes("usart1") == Frame{c.sent});
    CHECK(board.read(kByte, 1) == 'n');
  }
}

TEST_CASE("stm32 dma v1: a memory-to-memory copy takes time") {
  TestBoard board = channel_board({});
  board.clock({"dma1"});
  for (uint32_t i = 0; i < 100; ++i) board.write(0x2000'0000 + 4 * i, i * 0x0101'0101);
  start_channel(board, 1, 0x2000'0000, 0x2000'1000, 100, 1u << 14 | 2u << 10 | 2u << 8 | 3u << 6);
  board.run_us(10);
  CHECK(board.read("dma1.CNDTR1") > 0);
  CHECK(board.wait("dma1.ISR", 2, 2) < 30'000);
  for (uint32_t i = 0; i < 100; ++i) CHECK(board.read(0x2000'1000 + 4 * i) == i * 0x0101'0101);
}

TEST_CASE("stm32 dmamux: a request goes to the channel that asks for its number") {
  for (const bool f4_streams : {false, true}) {
    CAPTURE(f4_streams);
    TestBoard board("stm32f4_disco", [&](BoardSpec& b) {
      if (!f4_streams) {
        with("dma1", "stm32-dma-v1")(b);
        part_of(b, "dma1").irqs.resize(7);
      } else {
        for (unsigned i = 0; i < 8; ++i) part_of(b, "dma1").params.erase("stream" + std::to_string(i));
      }
      b.peripherals.push_back({.type = "stm32-dmamux", .name = "dmamux1", .base = 0x4002'0800 + 0x6000, .size = 0x400,
                               .params = {{"clock", std::string("ahb1:21")}, {"outputs", std::string("dma1:7")},
                                          {"requests", std::string("26:usart2_rx 27:usart2_tx")}}});
    });
    start_usart2(board);
    if (f4_streams) {
      board.write("dma1.S2PAR", board.address("usart2.DR"));
      board.write("dma1.S2M0AR", 0x2000'0000);
      board.write("dma1.S2NDTR", 3);
      board.write("dma1.S2CR", 1u << 10 | 1);
    } else {
      start_channel(board, 3, board.address("usart2.DR"), 0x2000'0000, 3, 1u << 7);
    }
    board.receive("usart2", {7, 8});
    board.run_us(50);
    CHECK(board.read(0x2000'0000, 2) == 0);
    board.write("dmamux1.C2CR", 26);  // the request that is there is served at once
    CHECK(board.read(0x2000'0000, 2) == 7);
    board.run_us(200);
    CHECK(board.read(0x2000'0000, 2) == 0x0807);
  }
}

TEST_CASE("stm32 dmamux: a generator makes requests of a pin's edges") {
  TestBoard board("stm32f4_disco", [&](BoardSpec& b) {
    with("dma1", "stm32-dma-v1")(b);
    part_of(b, "dma1").irqs.resize(7);
    b.peripherals.push_back({.type = "stm32-dmamux", .name = "dmamux1", .base = 0x4002'6800, .size = 0x400,
                             .params = {{"clock", std::string("ahb1:21")}, {"outputs", std::string("dma1:7")}}});
  });
  board.clock({"dma1", "gpioa", "syscfg"});
  board.write("exti.RTSR", 1u << 4);
  start_channel(board, 1, 0x2000'0000, 0x2000'0100, 8, 1u << 7);
  board.write("dmamux1.C0CR", 1);
  board.write("dmamux1.RG0CR", 4 | 1u << 16 | 1u << 17 | 1u << 19);  // EXTI 4, two requests an edge
  board.input("gpioa", 16 + 4, 1);
  CHECK(board.read("dma1.CNDTR1") == 6);
}

// ── RTC and TAMP ──────────────────────────────────────────────────────

namespace {

TestBoard rtc_board() {
  return TestBoard("nucleo_f446re", [](BoardSpec& b) {
    with("rtc", "stm32-rtc-v3", {{"tampers", std::string("gpioc.13 gpioa.0")}})(b);
    part_of(b, "rtc").irqs = {2};
    b.peripherals.push_back({.type = "stm32-tamp", .name = "tamp", .base = 0x4000'B000, .size = 0x400, .params = {{"backups", int64_t{5}}}});
  });
}

void start_rtc(TestBoard& board, uint32_t time) {
  board.clock({"pwr"});
  board.set("pwr.CR", 1u << 8);
  board.set("rcc.BDCR", 1);
  board.wait("rcc.BDCR", 2, 2);
  board.set("rcc.BDCR", 1u << 8 | 1u << 15);
  board.write("rtc.WPR", 0xCA);
  board.write("rtc.WPR", 0x53);
  board.set("rtc.ICSR", 1u << 7);
  board.wait("rtc.ICSR", 1u << 6, 1u << 6, 1000);
  board.write("rtc.PRER", 0xFF);
  board.write("rtc.PRER", 0x7F << 16 | 0xFF);
  board.write("rtc.TR", time);
  board.write("rtc.DR", 0x24'0101 | 1u << 13);
  board.clear("rtc.ICSR", 1u << 7);
}

}  // namespace

TEST_CASE("stm32 rtc v3: an alarm, its flags and their register to clear them") {
  TestBoard board = rtc_board();
  start_rtc(board, 0x12'0000);
  CHECK(board.read("rtc.ICSR") == (1u << 4 | 7));  // INITS and the WF bits
  board.write("rtc.ALRMAR", 1u << 31 | 1u << 23 | 1u << 15 | 0x05);  // seconds = 5
  board.set("rtc.CR", 1u << 8 | 1u << 12);
  board.run_ms(4900);
  CHECK_FALSE(board.irq(2));
  board.run_ms(200);
  CHECK(board.irq(2));
  CHECK(board.read("rtc.SR") == 1);
  CHECK(board.read("rtc.MISR") == 1);
  CHECK(board.read("rtc.TR") == 0x12'0005);
  board.write("rtc.SCR", 1);
  CHECK(board.read("rtc.SR") == 0);
  CHECK_FALSE(board.irq(2));
}

TEST_CASE("stm32 tamp: a tamper clears the backup registers and stamps the time") {
  TestBoard board = rtc_board();
  start_rtc(board, 0x12'0000);
  board.set("rtc.CR", 1u << 25);  // TAMPTS
  board.write("tamp.BKP4R", 0x1234);
  board.write("tamp.IER", 2);
  board.write("tamp.CR1", 2);  // input 2, a rising edge
  board.run_ms(2000);
  CHECK(board.read("tamp.BKP4R") == 0x1234);
  board.input("gpioa", 16, 1);
  CHECK(board.irq(2));
  CHECK(board.read("tamp.SR") == 2);
  CHECK(board.read("tamp.MISR") == 2);
  CHECK(board.read("tamp.BKP4R") == 0);
  CHECK(board.read("rtc.SR") == 1u << 3);  // TSF
  CHECK(board.read("rtc.TSTR") == 0x12'0002);
  board.write("tamp.SCR", 2);
  CHECK(board.read("tamp.SR") == 0);
  CHECK_FALSE(board.irq(2));
}

TEST_CASE("stm32 tamp: backup registers are write protected, and survive a reset") {
  TestBoard board = rtc_board();
  board.write("tamp.BKP0R", 1);
  CHECK(board.read("tamp.BKP0R") == 0);
  CHECK(board.warnings("BKP0R") == 1);
  start_rtc(board, 0);
  board.write("tamp.BKP0R", 1);
  board.system().reset();
  CHECK(board.read("tamp.BKP0R") == 1);
}

// ── ADC ───────────────────────────────────────────────────────────────

namespace {

constexpr uint32_t kAdcStart = 1u << 2, kAdcInjectedStart = 1u << 3;

// adc1 of this layout, on 16 MHz (CKMODE) without a prescaler.
struct AdcBoard : TestBoard {
  AdcBoard(const std::string& layout, bool small) : TestBoard("stm32f4_disco", [=](BoardSpec& spec) {
    with("adc1", "stm32-adc-v3", {{"layout", layout}, {"internal", std::string("0:vrefint 17:temperature")},
                                  {"triggers", std::string("tim1_trgo tim2_trgo tim3_trgo exti11")},
                                  {"injected_triggers", std::string("tim2_trgo")}})(spec);
    with("adc_common", "stm32-adc-common-v3", {{"small", small}})(spec);
  }) {
    clock({"adc1", "tim2"});
    if (small) write("adc1.CFGR2", 3u << 30); else write("adc_common.CCR", 1u << 16);
  }
};

void switch_on_adc(TestBoard& board) {
  board.write("adc1.ISR", 1);
  board.set("adc1.CR", 1);
  board.wait("adc1.ISR", 1, 1);
}

}  // namespace

TEST_CASE("stm32 adc v3: calibration, a conversion and its time") {
  AdcBoard board("l4", false);
  board.write("adc1.CR", 1u << 28);  // the voltage regulator; no deep power-down
  board.set("adc1.CR", 1u << 31);
  CHECK(board.wait("adc1.CR", 1u << 31, 0) == doctest::Approx(7250).epsilon(0.02));
  switch_on_adc(board);
  board.input("adc1", 5, 1650);
  board.write("adc1.SQR1", 5u << 6);
  board.write("adc1.SMPR1", 2u << 15);  // 12.5 cycles
  board.set("adc1.CR", kAdcStart);
  CHECK(board.wait("adc1.ISR", 4, 4, 100, 10) == doctest::Approx(1563).epsilon(0.05));  // 25 cycles
  CHECK((board.read("adc1.ISR") & 8) != 0);          // EOS
  CHECK((board.read("adc1.CR") & kAdcStart) == 0);  // software's start is over
  CHECK(board.read("adc1.DR") == 2048);
  CHECK((board.read("adc1.ISR") & 4) == 0);
}

TEST_CASE("stm32 adc v3: the small ones' discontinuous mode and triggered oversampling, by software") {
  constexpr uint32_t kDiscontinuous = 1u << 16, kDone = 4, kSequenceDone = 8;
  for (const std::string layout : {"f0", "l0", "g0"}) {
    CAPTURE(layout);
    AdcBoard board(layout, true);
    switch_on_adc(board);
    board.input("adc1", 2, 1650);
    board.input("adc1", 5, 825);
    board.write("adc1.CHSELR", 1u << 2 | 1u << 5);
    const auto start = [&](uint32_t flags) {
      board.set("adc1.CR", kAdcStart);
      board.wait("adc1.CR", kAdcStart, 0, 100);
      CHECK((board.read("adc1.ISR") & (kDone | kSequenceDone)) == flags);
      board.write("adc1.ISR", kDone | kSequenceDone);
      return board.read("adc1.DR");
    };
    board.write("adc1.CFGR1", kDiscontinuous);
    for (int i = 0; i < 2; ++i) {
      CHECK(start(kDone) == 2048);
      CHECK(start(kDone | kSequenceDone) == 1024);
    }
    if (layout == "f0") continue;
    board.write("adc1.CFGR1", 0);
    board.set("adc1.CFGR2", 1 | 1u << 9);  // twice, and TOVS
    for (int i = 0; i < 2; ++i) {
      start(0);
      CHECK(start(kDone) == 4096);
      start(0);
      CHECK(start(kDone | kSequenceDone) == 2048);
    }
  }
}

TEST_CASE("stm32 adc v3: a conversion before ADEN, or a calibration after it, is a mistake") {
  AdcBoard board("l4", false);
  board.set("adc1.CR", kAdcStart);
  CHECK(board.warnings("ADEN is 0") == 1);
  CHECK((board.read("adc1.CR") & kAdcStart) == 0);
  switch_on_adc(board);
  board.set("adc1.CR", 1u << 31);
  CHECK(board.warnings("ADEN is 1") == 1);
}

TEST_CASE("stm32 adc v3: a sequence by ranks, through DMA") {
  AdcBoard board("l4", false);
  switch_on_adc(board);
  for (const uint32_t channel : {1u, 2u, 12u}) board.input("adc1", channel, 100 * channel);
  board.clock({"dma2"});
  board.write("dma2.S0PAR", board.address("adc1.DR"));
  board.write("dma2.S0M0AR", 0x2000'0000);
  board.write("dma2.S0NDTR", 3);
  board.write("dma2.S0CR", 1 | 1u << 10 | 1u << 11 | 1u << 13);
  board.write("adc1.CFGR", 1);
  board.write("adc1.SQR1", 2 | 12u << 6 | 1u << 12 | 2u << 18);
  board.set("adc1.CR", kAdcStart);
  board.run_us(10);
  CHECK(board.read(0x2000'0000, 2) == 1489);
  CHECK(board.read(0x2000'0002, 2) == 124);
  CHECK(board.read(0x2000'0004, 2) == 248);
  CHECK((board.read("adc1.ISR") & 1u << 4) == 0);
}

TEST_CASE("stm32 adc v3: a result that nobody reads overruns, or waits with AUTDLY") {
  AdcBoard board("l4", false);
  switch_on_adc(board);
  board.input("adc1", 1, 1000);
  board.input("adc1", 2, 2000);
  board.write("adc1.SQR1", 1 | 1u << 6 | 2u << 12);
  board.set("adc1.CR", kAdcStart);
  board.run_us(10);
  CHECK((board.read("adc1.ISR") & 1u << 4) != 0);
  CHECK(board.read("adc1.DR") == 1241);  // the first, as OVRMOD is 0
  board.write("adc1.ISR", ~0u);
  board.write("adc1.CFGR", 1u << 14);
  board.set("adc1.CR", kAdcStart);
  board.run_us(10);
  CHECK((board.read("adc1.ISR") & (1u << 4 | 8 | 4)) == 4);
  CHECK(board.read("adc1.DR") == 1241);
  board.run_us(10);
  CHECK(board.read("adc1.DR") == 2482);
  CHECK((board.read("adc1.ISR") & (1u << 4 | 8)) == 8);
}

TEST_CASE("stm32 adc v3: injected conversions go before the regular ones") {
  AdcBoard board("l4", false);
  switch_on_adc(board);
  board.input("adc1", 1, 1000);
  board.input("adc1", 3, 3000);
  board.write("adc1.SQR1", 1u << 6);
  board.write("adc1.SMPR1", 7u << 3);  // 640.5 cycles
  board.write("adc1.JSQR", 3u << 8);
  board.set("adc1.CR", kAdcStart);
  board.run_us(10);
  board.set("adc1.CR", kAdcInjectedStart);
  board.wait("adc1.ISR", 1u << 6, 1u << 6);
  CHECK(board.read("adc1.JDR1") == 3723);
  CHECK((board.read("adc1.ISR") & 4) == 0);
  board.run_us(50);
  CHECK(board.read("adc1.DR") == 1241);
}

TEST_CASE("stm32 adc v3: triggers, oversampling, watchdog and internal channels") {
  AdcBoard board("l4", false);
  switch_on_adc(board);
  board.input("adc1", 4, 1650);
  board.write("adc1.SQR1", 4u << 6);
  board.write("adc1.CFGR2", 1 | 3u << 2);                  // the sum of 16
  board.write("adc1.CFGR", 1u << 6 | 1u << 10 | 1u << 12);  // tim2_trgo's rising edge
  board.set("adc1.CR", kAdcStart);
  board.run_us(100);
  CHECK((board.read("adc1.ISR") & 4) == 0);
  board.write("tim2.CR2", 2u << 4);
  board.write("tim2.ARR", 1599);
  board.write("tim2.CR1", 1);
  board.run_us(120);
  CHECK(board.read("adc1.DR") == 2048 * 16);
  CHECK((board.read("adc1.CR") & kAdcStart) != 0);  // it waits for the next
  board.set("adc1.CR", 1u << 4);
  board.write("tim2.CR1", 0);

  board.write("adc1.CFGR2", 0);
  board.write("adc1.TR1", 1000u << 16);
  board.write("adc1.CFGR", 1u << 23 | 1u << 12);
  board.write("adc1.SQR1", 0);
  board.write("adc1.ISR", ~0u);
  board.set("adc1.CR", kAdcStart);
  board.run_us(10);
  CHECK(board.warnings("internal channel 0") == 1);
  board.set("adc_common.CCR", 1u << 22);
  board.set("adc1.CR", kAdcStart);
  board.run_us(10);
  CHECK(board.read("adc1.DR") == 1212 * 4096 / 3300);
  CHECK((board.read("adc1.ISR") & 1u << 7) != 0);
}

TEST_CASE("stm32 adc v3: a trigger that isn't connected stops the machine") {
  AdcBoard board("l4", false);
  switch_on_adc(board);
  board.write("adc1.CFGR", 9u << 6 | 1u << 10);
  board.write("adc1.CR", board.read("adc1.CR") | kAdcStart);
  CHECK(board.unsupported("trigger 9"));
}

TEST_CASE("stm32 adc v3: the small one converts a set of channels, up or down") {
  AdcBoard board("f0", true);
  switch_on_adc(board);
  for (uint32_t channel = 0; channel < 8; ++channel) board.input("adc1", channel, 330 * channel);
  board.write("adc1.CHSELR", 1u << 2 | 1u << 7);
  board.write("adc1.CFGR1", 1u << 14 | 1u << 2);  // WAIT, downwards
  board.set("adc1.CR", kAdcStart);
  board.wait("adc1.ISR", 4, 4);
  CHECK(board.read("adc1.DR") == 7 * 4096 / 10);
  board.wait("adc1.ISR", 4, 4);
  CHECK(board.read("adc1.DR") == 2 * 4096 / 10);
  CHECK((board.read("adc1.ISR") & 8) != 0);
}

TEST_CASE("stm32 adc v3: the G0's sequencer takes channels in any order") {
  AdcBoard board("g0", true);
  switch_on_adc(board);
  for (uint32_t channel = 0; channel < 8; ++channel) board.input("adc1", channel, 330 * channel);
  board.write("adc1.CFGR1", 1u << 14 | 1u << 21);
  board.write("adc1.CHSELR", 0xFFFF'F351);
  CHECK((board.read("adc1.ISR") & 1u << 13) != 0);  // CCRDY
  board.set("adc1.CR", kAdcStart);
  for (const uint32_t channel : {1u, 5u, 3u}) {
    board.wait("adc1.ISR", 4, 4);
    CHECK(board.read("adc1.DR") == channel * 4096 / 10);
  }
  CHECK((board.read("adc1.ISR") & 8) != 0);
}

// ── Timers ────────────────────────────────────────────────────────────

namespace {

// One of an F4's timers with what later chips add.
struct TimerBoard : TestBoard {
  TimerBoard(const std::string& name, const std::string& layout, const Params& more = {}) : TestBoard("stm32f4_disco", [&](BoardSpec& spec) {
    PeripheralSpec& part = part_of(spec, name);
    part.params["layout"] = layout;
    for (const auto& [key, value] : more) part.params[key] = value;
  }) {
    clock({name});
  }
};

}  // namespace

TEST_CASE("stm32 tim, later layouts: the update flag's copy in CNT") {
  TimerBoard board("tim2", "l4");
  board.write("tim2.ARR", 159);
  board.write("tim2.CR1", 1 | 1u << 11);  // UIFREMAP
  board.run_us(5);
  CHECK((board.read("tim2.CNT") & 1u << 31) == 0);
  board.run_us(10);
  CHECK((board.read("tim2.CNT") & 1u << 31) != 0);
  board.write("tim2.SR", 0);
  CHECK((board.read("tim2.CNT") & 1u << 31) == 0);
}

TEST_CASE("stm32 tim, later layouts: a second trigger output starts an ADC") {
  TestBoard board("stm32f4_disco", [](BoardSpec& spec) {
    part_of(spec, "tim1").params["layout"] = std::string("l4");
    with("adc1", "stm32-adc-v3", {{"layout", std::string("l4")}, {"triggers", std::string("tim1_trgo2")}})(spec);
    with("adc_common", "stm32-adc-common-v3")(spec);
  });
  board.clock({"adc1", "tim1"});
  board.write("adc_common.CCR", 1u << 16);
  switch_on_adc(board);
  board.write("adc1.CFGR", 1u << 10);
  board.set("adc1.CR", kAdcStart);
  board.write("tim1.CR2", 2u << 20);  // MMS2: update
  board.write("tim1.ARR", 159);
  board.write("tim1.CR1", 1);
  board.run_us(5);
  CHECK((board.read("adc1.ISR") & 4) == 0);
  board.run_us(10);
  CHECK((board.read("adc1.ISR") & 4) != 0);
}

TEST_CASE("stm32 tim, later layouts: an oscillator on TI1 is measured") {
  TimerBoard board("tim2", "g0", {{"clock_inputs", std::string("1:lsi 2:lse")}});
  board.set("rcc.CSR", 1);
  board.run_ms(1);
  board.write("tim2.TISEL", 1);
  board.write("tim2.CCMR1", 1 | 3u << 2);  // TI1, every 8th edge
  board.write("tim2.CCER", 1);
  board.write("tim2.CR1", 1);
  board.wait("tim2.SR", 2, 2);
  const uint32_t first = board.read("tim2.CCR1");
  board.wait("tim2.SR", 2, 2);
  CHECK(board.read("tim2.CCR1") - first == doctest::Approx(8 * 16'000'000 / 32'000).epsilon(0.001));
}

TEST_CASE("stm32 tim, later layouts: what channels 5 and 6 do to other parts and outputs stops the machine") {
  TimerBoard board("tim1", "g4");
  board.write("tim1.CCER", 1u << 16);  // on, but it has no pin
  CHECK_FALSE(board.unsupported(""));
  board.write("tim1.CR2", 8u << 20);
  CHECK(board.unsupported("CR2.MMS2"));
  TimerBoard combined("tim1", "g4");
  combined.write("tim1.CCR5", 1u << 29);
  CHECK(combined.unsupported("CCR5.GC5C1"));
}

// ── DAC ───────────────────────────────────────────────────────────────

TEST_CASE("stm32 dac, later layouts: the mode register, and a trigger from the board's list") {
  TestBoard board("stm32f4_disco", [](BoardSpec& spec) {
    part_of(spec, "dac1").params["layout"] = std::string("g0");
    part_of(spec, "dac1").params["triggers"] = std::string("software tim2");
  });
  board.clock({"dac1", "tim2"});
  board.write("dac1.MCR", 2);
  board.write("dac1.CR", 1 | 1u << 1 | 1u << 2);  // on, triggered by TIM2
  board.write("dac1.DHR12R1", 2048);
  board.run_us(10);
  CHECK(board.output("dac1", 0) == 0);
  board.write("tim2.CR2", 2u << 4);
  board.write("tim2.EGR", 1);
  board.run_us(1);
  CHECK(board.output("dac1", 0) == doctest::Approx(1650).epsilon(0.01));
}

// ── CAN FD ────────────────────────────────────────────────────────────

namespace {

// A controller at 500 kbit/s, its lists full of filters and FIFOs three frames deep.
// Where they are in the message RAM (in bytes) is the reference manual's on the G0 and G4,
// and firmware's choice on the H7.
struct CanBoard {
  static constexpr uint32_t kElement = 72;  // of 64 bytes of data

  std::string board_name, part;
  uint32_t ram, standard = 0, extended = 0x70, fifo[2] = {0xB0, 0x188}, events = 0x260, buffers = 0x278;
  bool h7 = false;
  TestBoard board;
  uint32_t lost_flags = h7 ? 1u << 3 : 1u << 2;

  CanBoard(const std::string& name, const std::string& of, uint32_t at) : board_name(name), part(of), ram(at), board(name) { start(); }
  // The H7's layout, in the G474's place.
  explicit CanBoard(uint32_t at)
      : board_name("h7"), part("fdcan1"), ram(at), standard(0x1400), extended(0x40), fifo{0x800, 0x400}, events(0x1500), buffers(0xC00),
        h7(true), board("nucleo_g474re", [at](BoardSpec& spec) {
          PeripheralSpec& can = part_of(spec, "fdcan1");
          can.params["layout"] = std::string("h7");
          can.params["ram"] = int64_t{at};
          can.params.erase("divider");
          std::erase_if(spec.peripherals, [](const PeripheralSpec& p) { return p.name == "fdcan2" || p.name == "fdcan3"; });
        }) {
    start();
  }

  void write(const std::string& reg, uint32_t value) { board.write(part + "." + reg, value); }
  uint32_t read(const std::string& reg) { return board.read(part + "." + reg); }

  void start() {
    board.clock({part});
    if (board.has("rcc.CCIPR2") && board.has("rcc.APBENR1")) board.write("rcc.CCIPR2", 0); else board.write("rcc.CCIPR", 2u << 24);  // the bus's clock
    write("CCCR", 1);
    write("CCCR", 3);
    write("CCCR", 3 | 1u << 8 | 1u << 9);
    write("NBTP", 1u << 16 | 11u << 8 | 2);
    constexpr uint32_t kRejectOthers = 2u << 2 | 2u << 4;
    if (h7) {
      write("GFC", kRejectOthers);
      write("SIDFC", standard | 28u << 16);
      write("XIDFC", extended | 8u << 16);
      write("RXF0C", fifo[0] | 3u << 16);
      write("RXF1C", fifo[1] | 3u << 16);
      write("RXESC", 0x77);
      write("TXEFC", events | 3u << 16);
      write("TXBC", buffers | 3u << 24);
      write("TXESC", 7);
    } else {
      write("RXGFC", kRejectOthers | 28u << 16 | 8u << 24);
    }
    // The last filter of each list, and one in between.  The others are off.
    for (uint32_t i = 0; i < 28; ++i) board.write(ram + standard + 4 * i, 0);
    for (uint32_t i = 0; i < 16; ++i) board.write(ram + extended + 4 * i, 0);
    board.write(ram + standard + 4 * 5, 1u << 27 | 0x100u << 16 | 0x1FF);   // to FIFO 0
    board.write(ram + standard + 4 * 27, 2u << 27 | 0x200u << 16 | 0x2FF);  // to FIFO 1
    board.write(ram + extended + 8 * 7, 1u << 29 | 0x12345);
    board.write(ram + extended + 8 * 7 + 4, 0x12345);
    write("CCCR", 1u << 8 | 1u << 9);
    board.run_us(100);
  }

  // 64 bytes that no other frame has.
  static Frame payload(uint8_t number) {
    Frame data(64);
    for (size_t i = 0; i < data.size(); ++i) data[i] = static_cast<uint8_t>(number * 37 + i);
    return data;
  }
  void receive(uint32_t header, uint8_t number) {
    Frame frame{static_cast<uint8_t>(header >> 24 | 0x20), static_cast<uint8_t>(header >> 16), static_cast<uint8_t>(header >> 8),
                static_cast<uint8_t>(header), 15};
    const Frame data = payload(number);
    frame.insert(frame.end(), data.begin(), data.end());
    board.receive(part, std::move(frame));
  }
  bool holds(uint32_t element, uint8_t number) {
    const Frame data = payload(number);
    for (uint32_t i = 0; i < data.size(); ++i) {
      if (board.read(ram + element + 8 + i, 1) != data[i]) return false;
    }
    return true;
  }
};

void for_each_can(void (*check)(CanBoard&)) {
  const auto run = [check](CanBoard& can) {
    CAPTURE(can.board_name);
    CAPTURE(can.part);
    check(can);
  };
  { CanBoard g4("nucleo_g474re", "fdcan1", 0x4000'A400); run(g4); }
  { CanBoard third("nucleo_g474re", "fdcan3", 0x4000'AAA0); run(third); }
  { CanBoard g0("nucleo_g0b1re", "fdcan2", 0x4000'B750); run(g0); }
  { CanBoard h7(0x2000'0000); run(h7); }
}

}  // namespace

TEST_CASE("stm32 fdcan: received frames go around in their FIFOs, where the family has them") {
  for_each_can([](CanBoard& can) {
    for (uint8_t i = 0; i < 7; ++i) {
      CAPTURE(int{i});
      can.receive(0x100u + i, i);
      can.receive(0x200u + i, static_cast<uint8_t>(100 + i));
      can.receive(0x300u, 200);  // no filter takes it
      const uint32_t at = i % 3;
      for (unsigned which : {0u, 1u}) {
        const std::string fifo = "RXF" + std::to_string(which);
        CHECK(can.read(fifo + "S") == (1 | at << 8 | (at + 1) % 3 << 16));
        const uint32_t element = can.fifo[which] + at * CanBoard::kElement;
        CHECK(can.board.read(can.ram + element) == ((which + 1) * 0x100 + i) << 18);
        CHECK((can.board.read(can.ram + element + 4) >> 16) == ((which == 0 ? 5u : 27u) << 8 | 1u << 5 | 15));
        CHECK(can.holds(element, static_cast<uint8_t>(100 * which + i)));
        can.write(fifo + "A", at);
        CHECK((can.read(fifo + "S") & 0x7F) == 0);
      }
    }
    can.receive(0x8001'2345, 50);  // the last extended filter
    CHECK(can.read("RXF0S") == (1 | 1u << 8 | 2u << 16));
    CHECK(can.board.read(can.ram + can.fifo[0] + CanBoard::kElement) == (1u << 30 | 0x12345));
    CHECK(can.holds(can.fifo[0] + CanBoard::kElement, 50));
  });
}

TEST_CASE("stm32 fdcan: a full FIFO loses a frame, and says so until the interrupt's flag is cleared") {
  for_each_can([](CanBoard& can) {
    for (uint8_t i = 0; i < 4; ++i) can.receive(0x100u + i, i);
    constexpr uint32_t kFull = 1u << 24, kLost = 1u << 25;
    CHECK(can.read("RXF0S") == (3 | kFull | kLost));
    for (uint8_t i = 0; i < 3; ++i) CHECK(can.holds(can.fifo[0] + i * CanBoard::kElement, i));
    can.write("RXF0A", 1);  // two of them have been read
    CHECK(can.read("RXF0S") == (1 | 2u << 8 | kLost));
    CHECK((can.read("IR") & can.lost_flags) != 0);
    can.write("IR", can.lost_flags);
    CHECK(can.read("RXF0S") == (1 | 2u << 8));
    CHECK((can.read("RXF1S") & kLost) == 0);
  });
}

TEST_CASE("stm32 fdcan: FIFOs of no elements lose what is for them, and say so") {
  CanBoard can(0x2000'0000);
  constexpr uint32_t kLost = 1u << 25;
  can.write("CCCR", 1);
  can.write("CCCR", 3 | 1u << 8 | 1u << 9);
  can.write("RXF0C", can.fifo[0]);
  can.write("RXF1C", can.fifo[1]);
  can.write("TXEFC", can.events);
  can.write("CCCR", 1u << 8 | 1u << 9);
  can.board.run_us(100);
  can.receive(0x100, 1);
  CHECK(can.read("RXF0S") == kLost);
  CHECK(can.read("RXF1S") == 0);
  can.receive(0x200, 2);
  CHECK(can.read("RXF1S") == kLost);
  can.board.write(can.ram + can.buffers, 0x400u << 18);
  can.board.write(can.ram + can.buffers + 4, 1u << 23);  // with an event
  can.write("TXBAR", 1);
  can.board.run_ms(2);
  CHECK(can.board.sent(can.part).size() == 1);
  CHECK(can.read("TXEFS") == kLost);
  can.write("IR", 1u << 3 | 1u << 7 | 1u << 15);
  CHECK((can.read("RXF0S") | can.read("RXF1S") | can.read("TXEFS")) == 0);
}

TEST_CASE("stm32 fdcan: frames to send go around in their FIFO, and their events in another") {
  for_each_can([](CanBoard& can) {
    uint8_t number = 0;
    for (int round = 0; round < 4; ++round) {
      for (int i = 0; i < 2; ++i, ++number) {
        const uint32_t put = can.read("TXFQS") >> 16 & 0x1F;
        CHECK(put == number % 3);
        const uint32_t element = can.ram + can.buffers + put * CanBoard::kElement;
        can.board.write(element, (0x400u + number) << 18);
        can.board.write(element + 4, uint32_t{number} << 24 | 1u << 23 | 1u << 21 | 1u << 20 | 15u << 16);
        const Frame data = CanBoard::payload(number);
        for (uint32_t b = 0; b < 64; b += 4) {
          can.board.write(element + 8 + b, data[b] | uint32_t{data[b + 1]} << 8 | uint32_t{data[b + 2]} << 16 | uint32_t{data[b + 3]} << 24);
        }
        can.write("TXBAR", 1u << put);
      }
      can.board.run_ms(2);
      CHECK((can.read("TXFQS") & 7) == 3);  // all free
      for (uint32_t sent = number - 2u; sent < number; ++sent) {
        CHECK((can.read("TXEFS") >> 8 & 3) == sent % 3);
        const uint32_t event = can.ram + can.events + 8 * (sent % 3);
        CHECK(can.board.read(event) == (0x400 + sent) << 18);
        CHECK((can.board.read(event + 4) >> 24) == sent);
        can.write("TXEFA", sent % 3);
      }
      CHECK((can.read("TXEFS") & 0x3F) == 0);
    }
    const std::vector<TestBoard::Sent>& sent = can.board.sent(can.part);
    REQUIRE(sent.size() == number);
    for (uint8_t i = 0; i < number; ++i) {
      Frame expected{0x20, 0, 4, i, 0x8F};
      const Frame data = CanBoard::payload(i);
      expected.insert(expected.end(), data.begin(), data.end());
      CHECK(sent[i].frame == expected);
    }
  });
}
