// STM32 communication: USART, SPI, I2C and CAN.
#include <doctest/doctest.h>

#include "costar_i2c.h"
#include "costar_spi.h"
#include "costar_uart.h"
#include "i2c_part.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

// ── USART (ch. 30) ────────────────────────────────────────────────────

TEST_CASE("stm32 usart: bytes leave at the rate BRR says") {
  TestBoard board;
  board.clock({"usart2"});
  board.write("usart2.BRR", 0x8B);  // 16 MHz / 139 = 115108 baud
  board.write("usart2.CR1", 1u << 13 | 1u << 3);
  CHECK((board.read("usart2.SR") & 0xC0) == 0xC0);
  board.write("usart2.DR", 'a');
  CHECK((board.read("usart2.SR") & 0x40) == 0);  // TC
  CHECK((board.read("usart2.SR") & 0x80) == 0x80);  // the shift register took it
  board.write("usart2.DR", 'b');
  CHECK((board.read("usart2.SR") & 0x80) == 0);
  board.run_ms(1);
  const auto& sent = board.sent("usart2");
  REQUIRE(sent.size() == 2);
  CHECK(sent[0].frame == Frame{'a'});
  CHECK(sent[1].at - sent[0].at == doctest::Approx(10 * 139 * 62.5).epsilon(0.002));
  CHECK((board.read("usart2.SR") & 0x40) == 0x40);
}

TEST_CASE("stm32 usart: a byte that waits stays there while the clock is off") {
  TestBoard board;
  board.clock({"usart2"});
  board.write("usart2.BRR", 139);
  board.write("usart2.CR1", 1u << 13 | 1u << 3);
  board.write("usart2.DR", 'a');
  board.write("usart2.DR", 'b');
  board.clear("rcc.APB1ENR", 1u << 17);
  board.run_us(1'000);
  CHECK_FALSE(board.system().stopped());
  board.clock({"usart2"});
  board.run_us(1'000);
  CHECK(board.bytes("usart2") == Frame{'a', 'b'});
  CHECK((board.read("usart2.SR") & 0xC0) == 0xC0);
}

TEST_CASE("stm32 usart: receiving, overrun and idle") {
  TestBoard board;
  board.clock({"usart2"});
  board.write("usart2.BRR", 160);  // 100 kbaud: 100 us a byte
  board.write("usart2.CR1", 1u << 13 | 1u << 2 | 1u << 5 | 1u << 4);
  board.receive("usart2", {'x'});
  CHECK(board.irq(38));
  CHECK((board.read("usart2.SR") & 0x20) != 0);
  CHECK(board.read("usart2.DR") == 'x');
  CHECK_FALSE(board.irq(38));
  board.run_us(190);
  CHECK_FALSE(board.irq(38));  // the byte, and nearly another
  board.run_us(15);
  CHECK(board.irq(38));
  CHECK((board.read("usart2.SR") & 0x10) != 0);  // IDLE, cleared by reading SR, then DR
  board.read("usart2.DR");
  CHECK_FALSE(board.irq(38));

  board.receive("usart2", {'1', '2', '3'});
  board.run_us(210);
  CHECK((board.read("usart2.SR") & 0x28) == 0x28);  // RXNE and ORE
  CHECK(board.read("usart2.DR") == '1');
  CHECK((board.read("usart2.SR") & 0x28) == 0);
}

TEST_CASE("stm32 usart: line errors") {
  TestBoard board("stm32f4_disco", [](BoardSpec& b) { part_of(b, "usart2").params["line_errors"] = true; });
  board.clock({"usart2"});
  board.write("usart2.BRR", 160);
  board.write("usart2.CR1", 1u << 13 | 1u << 2);
  board.input("usart2-line", 0, 2);
  board.receive("usart2", {0});
  CHECK((board.read("usart2.SR") & 0x22) == 0x22);  // FE
  board.read("usart2.DR");
  board.run_ms(1);
  board.receive("usart2", {1});
  CHECK((board.read("usart2.SR") & 0x2) == 0);
}

TEST_CASE("stm32 usart: 9-bit data has no frames, so it stops the machine") {
  TestBoard board;
  board.clock({"usart2"});
  board.write("usart2.BRR", 160);
  board.write("usart2.CR1", 1u << 13 | 1u << 12 | 1u << 3);
  board.write("usart2.DR", 0x155);
  CHECK(board.unsupported("usart2: "));
}

// ── SPI (ch. 28) ──────────────────────────────────────────────────────

namespace {

// A part that inverts every byte.
std::vector<Frame> invert(const Frame& request) {
  Frame reply{request[0], request[1], COSTAR_SPI_OK};
  const size_t wanted = static_cast<size_t>(request[5]) << 8 | request[6];
  for (size_t i = 0; i < wanted; ++i) reply.push_back(static_cast<uint8_t>(~(COSTAR_SPI_REQUEST_HEADER + i < request.size() ? request[COSTAR_SPI_REQUEST_HEADER + i] : 0)));
  return {reply};
}

}  // namespace

TEST_CASE("stm32 spi: a transaction goes with the chip select pin") {
  TestBoard board;
  board.answer("spi1", invert);
  board.clock({"spi1", "gpioe"});
  board.write("gpioe.BSRR", 1u << 3);
  board.write("gpioe.MODER", 1u << 6);
  board.write("spi1.CR1", 1u << 2 | 3u << 8 | 1u << 3);  // master, SSM, SSI, /4: 4 MHz
  board.set("spi1.CR1", 1u << 6);
  board.write("gpioe.BSRR", 1u << 19);
  for (const uint8_t byte : {0x12, 0x34}) {
    board.write("spi1.DR", byte);
    CHECK(board.wait("spi1.SR", 1, 1, 100, 10) == doctest::Approx(2000).epsilon(0.01));
    CHECK(board.read("spi1.DR") == (~byte & 0xFFu));
  }
  board.write("gpioe.BSRR", 1u << 3);
  const auto& sent = board.sent("spi1");
  REQUIRE(sent.size() == 3);
  CHECK(sent[0].frame[2] == COSTAR_SPI_SELECT);
  CHECK(sent[1].frame[2] == 0);
  CHECK(sent[2].frame[2] == COSTAR_SPI_DESELECT);
}

TEST_CASE("stm32 spi: full duplex with DMA, 16-bit frames") {
  TestBoard board;
  board.answer("spi1", invert);
  board.clock({"spi1", "gpioe", "dma2"});
  board.write("gpioe.MODER", 1u << 6);
  for (uint32_t i = 0; i < 4; ++i) board.write(0x2000'0000 + 2 * i, 0x1110 * i, 2);
  board.write("dma2.S2PAR", board.address("spi1.DR"));
  board.write("dma2.S2M0AR", 0x2000'0100);
  board.write("dma2.S2NDTR", 4);
  board.write("dma2.S2CR", 3u << 25 | 1u << 13 | 1u << 11 | 1u << 10 | 1);
  board.write("dma2.S3PAR", board.address("spi1.DR"));
  board.write("dma2.S3M0AR", 0x2000'0000);
  board.write("dma2.S3NDTR", 4);
  board.write("dma2.S3CR", 3u << 25 | 1u << 13 | 1u << 11 | 1u << 10 | 1u << 6 | 1);
  board.write("spi1.CR2", 3);
  board.write("spi1.CR1", 1u << 2 | 3u << 8 | 1u << 11);
  board.set("spi1.CR1", 1u << 6);
  board.run_us(20);
  CHECK((board.read("dma2.LISR") >> 16 & 0x20) != 0);
  for (uint32_t i = 0; i < 4; ++i) CHECK(board.read(0x2000'0100 + 2 * i, 2) == (~(0x1110 * i) & 0xFFFF));
  CHECK((board.read("spi1.SR") & 0x80) == 0);  // BSY
}

TEST_CASE("stm32 spi: a part whose chip select is tied low gets data without a pin") {
  TestBoard board("stm32f4_disco", [](BoardSpec& b) { part_of(b, "spi2").params["cs"] = std::string("low"); });
  board.answer("spi2", invert);
  board.clock({"spi2"});
  board.write("spi2.CR1", 1u << 2 | 3u << 8 | 1u << 3 | 1u << 6);
  board.write("spi2.DR", 0x12);
  board.wait("spi2.SR", 1, 1);
  CHECK(board.read("spi2.DR") == 0xED);
  REQUIRE(board.sent("spi2").size() == 1);
  CHECK(board.sent("spi2")[0].frame[2] == COSTAR_SPI_SELECT);
}

TEST_CASE("stm32 spi: a receiving master stands still while its clock is off") {
  TestBoard board;
  board.clock({"spi1"});
  board.write("spi1.CR1", 1u << 10 | 1u << 9 | 1u << 8 | 1u << 6 | 1u << 2);  // RXONLY, SSM, SSI, SPE, MSTR
  board.run_us(10);
  board.clear("rcc.APB2ENR", 1u << 12);
  board.run_us(10);
  board.clock({"spi1"});
  board.read("spi1.DR");
  board.read("spi1.SR");
  board.run_us(10);
  CHECK((board.read("spi1.SR") & 1) != 0);
}

TEST_CASE("stm32 spi: a master that becomes a slave during a data frame drops it") {
  TestBoard board;
  board.clock({"spi1"});
  board.write("spi1.CR1", 1u << 9 | 1u << 8 | 7u << 3 | 1u << 6 | 1u << 2);
  board.write("spi1.DR", 0x5A);
  board.write("spi1.CR1", 1u << 9 | 7u << 3 | 1u << 6);
  board.run_us(1'000);
  CHECK((board.read("spi1.SR") & 0x81) == 0);
}

TEST_CASE("stm32 spi: a slave answers as the last data frame begins, and has what came in as each ends") {
  for (const char* name : {"stm32f4_disco", "nucleo_l476rg", "nucleo_g071rb", "nucleo_g474re"}) {
    CAPTURE(name);
    TestBoard board(name);
    board.clock({"spi1"});
    if (board.has("exti.IMR1")) board.write("spi1.CR2", 0x1700);  // FRXTH: RXNE from a byte on
    board.write("spi1.CR1", 1u << 9 | 1u << 6);  // SSM, SPE
    const auto received = [&] { return (board.read("spi1.SR") & 1) != 0; };
    board.write("spi1.DR", 0xA1, 1);
    const Time start = board.now();
    board.receive("spi1", {0, 1, 0, 0, 1, 0, 1, 0x11});
    REQUIRE(board.sent("spi1").size() == 1);
    CHECK(board.sent("spi1")[0].at == start);
    CHECK(board.sent("spi1")[0].frame == Frame{0, 1, COSTAR_SPI_OK, 0xA1});
    CHECK((board.read("spi1.SR") & 2) != 0);  // TXE: room for the next one's
    board.write("spi1.DR", 0xA2, 1);
    board.run_ns(start + 7'000 - board.now());  // slave_hz: 1 MHz
    CHECK_FALSE(received());
    board.run_ns(start + 8'100 - board.now());
    CHECK(received());
    CHECK(board.read("spi1.DR", 1) == 0x11);

    board.receive("spi1", {0, 2, 0, 0, 2, 0, 2, 0x12, 0x13});
    CHECK(board.sent("spi1").size() == 1);
    board.write("spi1.DR", 0xA3, 1);
    board.run_ns(8'100);
    REQUIRE(board.sent("spi1").size() == 2);
    CHECK(board.sent("spi1")[1].at >= start + 16'000);
    CHECK(board.sent("spi1")[1].frame == Frame{0, 2, COSTAR_SPI_OK, 0xA2, 0xA3});
    CHECK(board.read("spi1.DR", 1) == 0x12);

    // A faster master: the next data frame shows that the last one has ended.
    board.write("spi1.DR", 0xA4, 1);
    board.receive("spi1", {0, 3, 0, 0, 1, 0, 1, 0x14});
    CHECK(board.sent("spi1").back().frame.back() == 0xA4);
    CHECK(received());
    CHECK(board.read("spi1.DR", 1) == 0x13);

    // Turned off, it leaves the line to whatever pulls it up.
    board.run_us(10);
    board.receive("spi1", {0, 4, 0, 0, 3, 0, 3, 1, 2, 3});
    const size_t before = board.sent("spi1").size();
    board.write("spi1.CR1", 1u << 9);
    REQUIRE(board.sent("spi1").size() == before + 1);
    CHECK(board.sent("spi1").back().frame.size() == 6);
    CHECK(board.sent("spi1").back().frame.back() == 0xFF);
  }
}

TEST_CASE("stm32 spi: a master's data frames of another size than the slave's stop the machine") {
  struct Case {
    std::string board;
    uint32_t control1, control2;
    bool fits_one, fits_two;  // a message of so many bytes
  };
  const std::vector<Case> cases{{"stm32f4_disco", 0, 0, true, true},
                                {"stm32f4_disco", 1u << 11, 0, false, true},
                                {"nucleo_g474re", 0, 0x1700, true, true},
                                {"nucleo_g474re", 0, 0xF00, false, true},
                                {"nucleo_g474re", 0, 0xB00, false, false}};  // 12 bits
  for (const Case& c : cases) {
    for (const uint8_t length : {1, 2}) {
      CAPTURE(c.board);
      CAPTURE(c.control1);
      CAPTURE(c.control2);
      CAPTURE(length);
      TestBoard board(c.board);
      board.clock({"spi1"});
      board.write("spi1.CR2", c.control2);
      board.write("spi1.CR1", c.control1 | 1u << 6);
      Frame request{0, 1, COSTAR_SPI_SELECT, 0, length, 0, length};
      request.resize(request.size() + length, 0x11);
      board.receive("spi1", request);
      board.run_us(1);
      CHECK(board.system().stopped() == !(length == 1 ? c.fits_one : c.fits_two));
      CHECK(board.unsupported("another size than the slave's") == board.system().stopped());
    }
  }
}

TEST_CASE("stm32 spi: the end of the chip select ends a slave's request, with the data frame it is in") {
  for (const char* name : {"stm32f4_disco", "nucleo_g474re"}) {
    CAPTURE(name);
    TestBoard board(name);
    board.clock({"spi1"});
    if (board.has("exti.IMR1")) board.write("spi1.CR2", 0x1700);  // FRXTH: RXNE from a byte on
    board.write("spi1.CR1", 1u << 6);
    const auto received = [&] { return (board.read("spi1.SR") & 1) != 0; };
    board.receive("spi1", {0, 1, COSTAR_SPI_SELECT, 0, 3, 0, 3, 0x11, 0x22, 0x33});
    board.run_us(10);  // slave_hz: 1 MHz
    CHECK(board.read("spi1.DR", 1) == 0x11);
    CHECK(board.sent("spi1").empty());
    board.receive("spi1", {0, 2, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
    REQUIRE(board.sent("spi1").size() == 1);  // nobody waits for the other's answer
    CHECK(board.sent("spi1")[0].frame == Frame{0, 2, COSTAR_SPI_OK});
    CHECK((board.read("spi1.SR") & 0x81) == 0);  // BSY, RXNE
    board.write("spi1.DR", 0xA5, 1);
    board.receive("spi1", {0, 3, COSTAR_SPI_SELECT, 0, 1, 0, 1, 0x44});
    REQUIRE(board.sent("spi1").size() == 2);
    CHECK(board.sent("spi1")[1].frame == Frame{0, 3, COSTAR_SPI_OK, 0xA5});
    board.run_us(25);
    CHECK(received());
    CHECK(board.read("spi1.DR", 1) == 0x44);
    CHECK_FALSE(received());
    CHECK(board.sent("spi1").size() == 2);
    CHECK(board.warnings() == 0);
  }
}

TEST_CASE("stm32 spi: with nothing connected, MISO reads 1s") {
  TestBoard board;
  board.clock({"spi1"});
  board.write("spi1.CR1", 1u << 2 | 3u << 8 | 1u << 6);
  board.write("spi1.DR", 0x55);
  board.wait("spi1.SR", 1, 1);
  CHECK(board.read("spi1.DR") == 0xFF);
}

// ── I2C (ch. 27) ──────────────────────────────────────────────────────

namespace {

void start_i2c(TestBoard& board) {
  board.clock({"i2c1"});
  board.write("i2c1.CR2", 16);
  board.write("i2c1.CCR", 80);  // 100 kHz
  board.write("i2c1.TRISE", 17);
  board.write("i2c1.CR1", 1);
}

void address(TestBoard& board, uint8_t byte) {
  board.set("i2c1.CR1", 1u << 8);
  board.wait("i2c1.SR1", 1, 1, 1000);
  board.write("i2c1.DR", byte);
}

}  // namespace

TEST_CASE("stm32 i2c: write a register address and data, then read back") {
  TestBoard board;
  I2cPart part;
  board.answer("i2c1", std::ref(part));
  start_i2c(board);
  address(board, 0xA0);
  // 9 bits at 100 kHz
  CHECK(board.wait("i2c1.SR1", 2, 2, 1000) == doctest::Approx(90'000).epsilon(0.05));
  CHECK((board.read("i2c1.SR2") & 7) == 7);  // clears ADDR; master, busy, transmitter
  for (const uint32_t byte : {2u, 0xAAu, 0xBBu}) {
    board.wait("i2c1.SR1", 0x80, 0x80, 1000);
    board.write("i2c1.DR", byte);
  }
  board.wait("i2c1.SR1", 4, 4, 1000);  // BTF
  address(board, 0xA0);
  board.wait("i2c1.SR1", 2, 2, 1000);
  board.read("i2c1.SR2");
  board.write("i2c1.DR", 1);
  board.wait("i2c1.SR1", 4, 4, 1000);

  // Read 3 bytes: ACK the first, then the manual's ending for the last two.
  board.set("i2c1.CR1", 1u << 10);
  address(board, 0xA1);
  board.wait("i2c1.SR1", 2, 2, 1000);
  board.read("i2c1.SR2");
  board.wait("i2c1.SR1", 4, 4, 1000);
  board.clear("i2c1.CR1", 1u << 10);
  CHECK(board.read("i2c1.DR") == 2);
  board.set("i2c1.CR1", 1u << 9);
  CHECK(board.read("i2c1.DR") == 0xAA);
  board.wait("i2c1.SR1", 0x40, 0x40, 1000);
  CHECK(board.read("i2c1.DR") == 0xBB);
  board.run_us(100);
  CHECK((board.read("i2c1.SR2") & 2) == 0);  // the bus is free
  CHECK(part.memory[2] == 0xAA);
  CHECK(part.log == std::vector<std::string>{"start w", "start w", "start r", "stop"});
}

TEST_CASE("stm32 i2c: nobody at the address: AF") {
  TestBoard board;
  I2cPart part;
  board.answer("i2c1", std::ref(part));
  start_i2c(board);
  board.set("i2c1.CR2", 1u << 8);
  address(board, 0x40);
  board.wait("i2c1.SR1", 1u << 10, 1u << 10, 1000);
  CHECK(board.irq(32));
  CHECK((board.read("i2c1.SR1") & 2) == 0);
  board.write("i2c1.SR1", 0);
  CHECK_FALSE(board.irq(32));
  board.set("i2c1.CR1", 1u << 9);
  board.run_us(50);
  CHECK((board.read("i2c1.SR2") & 2) == 0);
}

TEST_CASE("stm32 i2c: a slave with a 10-bit address has a 7-bit one too") {
  TestBoard board;
  start_i2c(board);
  board.write("i2c1.OAR1", 1u << 15 | 1u << 14 | 0x13E);
  board.write("i2c1.OAR2", 0x32 << 1 | 1);  // ENDUAL
  board.set("i2c1.CR1", 1u << 10);
  const auto asked = [&](uint16_t address) {
    const auto high = static_cast<uint8_t>(address >> 8);
    board.receive("i2c1", {high, static_cast<uint8_t>(address), 1, COSTAR_I2C_MSG_RESTART | COSTAR_I2C_MSG_HOLD, 0, 0});
    return (board.read("i2c1.SR1") & 2) != 0;
  };
  CHECK_FALSE(asked(0x31));
  CHECK(asked(0x32));
  CHECK((board.read("i2c1.SR2") & 0x80) != 0);  // DUALF; reading it clears ADDR
  CHECK(asked(COSTAR_I2C_ADDR_10_BITS | 0x13E));
}

TEST_CASE("stm32 i2c: as a slave it is written to and read from") {
  TestBoard board;
  start_i2c(board);
  board.write("i2c1.OAR1", 1u << 14 | 0x30 << 1);
  board.set("i2c1.CR1", 1u << 10);
  board.receive("i2c1", {0x00, 0x30, 7, COSTAR_I2C_MSG_RESTART, 0, 2, 0x11, 0x22, COSTAR_I2C_MSG_READ | COSTAR_I2C_MSG_RESTART, 0, 2});
  board.wait("i2c1.SR1", 2, 2, 1000);
  CHECK((board.read("i2c1.SR2") & 4) == 0);  // receiver
  board.wait("i2c1.SR1", 0x40, 0x40, 1000);
  CHECK(board.read("i2c1.DR") == 0x11);
  board.wait("i2c1.SR1", 0x40, 0x40, 1000);
  CHECK(board.read("i2c1.DR") == 0x22);
  board.wait("i2c1.SR1", 2, 2, 1000);
  CHECK((board.read("i2c1.SR2") & 4) == 4);  // transmitter
  board.wait("i2c1.SR1", 0x80, 0x80, 1000);
  CHECK((board.read("i2c1.SR1") & 4) == 0);
  board.write("i2c1.DR", 0x99);
  CHECK((board.read("i2c1.SR1") & 0x84) == 0x80);  // the byte is in the shift register
  board.wait("i2c1.SR1", 4, 4, 1000);              // BTF: the master waits for the next one
  board.write("i2c1.DR", 0x88);
  CHECK((board.read("i2c1.SR1") & 4) == 0);
  board.run_ms(1);
  REQUIRE(board.sent("i2c1").size() == 1);
  CHECK(board.sent("i2c1")[0].frame == Frame{0x00, 0x30, 7, COSTAR_I2C_ACK, 0x99, 0x88});
}

TEST_CASE("stm32 i2c: a slave that is turned off, or that the master gives up on, lets go of the bus") {
  constexpr uint8_t kReads = COSTAR_I2C_MSG_READ, kHolds = COSTAR_I2C_MSG_HOLD;
  for (const bool given_up : {false, true}) {
    for (const bool reads : {true, false}) {
      CAPTURE(given_up);
      CAPTURE(reads);
      TestBoard board;
      start_i2c(board);
      board.write("i2c1.OAR1", 1u << 14 | 0x30 << 1);
      board.set("i2c1.CR1", 1u << 10);
      // It holds the clock until firmware has seen the address.
      board.receive("i2c1", reads ? Frame{0, 0x30, 1, kHolds | kReads, 0, 2} : Frame{0, 0x30, 1, kHolds, 0, 2, 0x11, 0x11});
      board.run_ms(1);
      CHECK(board.sent("i2c1").empty());
      if (given_up) {
        board.receive("i2c1", {0, 0x30, 2, COSTAR_I2C_MSG_STOP, 0, 0});
        CHECK(board.sent("i2c1").empty());
        CHECK((board.read("i2c1.SR2") & 2) == 0);  // BUSY
        board.receive("i2c1", {0, 0x30, 3, static_cast<uint8_t>(COSTAR_I2C_MSG_STOP), 0, 1, 5});
        CHECK((board.read("i2c1.SR1") & 2) != 0);  // ADDR: it listens again
        CHECK(board.sent("i2c1").empty());
      } else {
        board.write("i2c1.CR1", 0);
        REQUIRE(board.sent("i2c1").size() == 1);
        CHECK(board.sent("i2c1")[0].frame == (reads ? Frame{0, 0x30, 1, COSTAR_I2C_ACK, 0xFF, 0xFF}
                                                    : Frame{0, 0x30, 1, COSTAR_I2C_NACK_DATA}));
      }
    }
  }
}

TEST_CASE("stm32 i2c: a slave of the newer kind lets go of the bus too, and starts what waited for it") {
  constexpr uint8_t kReads = COSTAR_I2C_MSG_READ, kHolds = COSTAR_I2C_MSG_HOLD;
  enum class By : uint8_t { TurnedOff, Reset, GivenUp };
  for (const char* name : {"nucleo_l476rg", "nucleo_g071rb", "nucleo_g474re"}) {
    for (const By by : {By::TurnedOff, By::Reset, By::GivenUp}) {
      for (const bool reads : {true, false}) {
        CAPTURE(name);
        CAPTURE(static_cast<int>(by));
        CAPTURE(reads);
        TestBoard board(name);
        board.clock({"i2c1"});
        board.write("i2c1.TIMINGR", 3u << 28 | 0x0F << 8 | 0x13);
        board.write("i2c1.CR1", 1);
        board.write("i2c1.OAR1", 1u << 15 | 0x30 << 1);
        // It holds the clock until firmware has seen the address.
        board.receive("i2c1", reads ? Frame{0, 0x30, 1, kHolds | kReads, 0, 2} : Frame{0, 0x30, 1, kHolds, 0, 2, 0x11, 0x11});
        board.run_ms(1);
        CHECK(board.sent("i2c1").empty());
        CHECK((board.read("i2c1.ISR") & (1u << 15 | 1u << 3)) == (1u << 15 | 1u << 3));  // BUSY, ADDR
        if (by != By::GivenUp) {
          if (by == By::TurnedOff) board.write("i2c1.CR1", 0);
          else board.set(board.has("rcc.APBRSTR1") ? "rcc.APBRSTR1" : "rcc.APB1RSTR1", 1u << 21);
          REQUIRE(board.sent("i2c1").size() == 1);
          CHECK(board.sent("i2c1")[0].frame == (reads ? Frame{0, 0x30, 1, COSTAR_I2C_ACK, 0xFF, 0xFF}
                                                      : Frame{0, 0x30, 1, COSTAR_I2C_NACK_DATA}));
          CHECK((board.read("i2c1.ISR") & 1u << 15) == 0);
          continue;
        }
        board.receive("i2c1", {0, 0x31, 2, COSTAR_I2C_MSG_STOP, 0, 0});  // another's
        CHECK((board.read("i2c1.ISR") & 1u << 15) != 0);
        const size_t before = board.sent("i2c1").size();
        board.receive("i2c1", {0, 0x30, 2, COSTAR_I2C_MSG_STOP, 0, 0});
        CHECK(board.sent("i2c1").size() == before);
        CHECK((board.read("i2c1.ISR") & (1u << 15 | 1u << 5)) == 1u << 5);  // STOPF
        board.write("i2c1.ICR", 1u << 5 | 1u << 3);
        board.receive("i2c1", {0, 0x30, 3, COSTAR_I2C_MSG_STOP, 0, 1, 5});
        CHECK((board.read("i2c1.ISR") & 1u << 3) != 0);  // ADDR: it listens again
        CHECK(board.sent("i2c1").size() == before);
      }
    }

    TestBoard board(name);
    board.clock({"i2c1"});
    board.write("i2c1.TIMINGR", 3u << 28 | 0x0F << 8 | 0x13);
    board.write("i2c1.CR1", 1);
    board.write("i2c1.OAR1", 1u << 15 | 0x30 << 1);
    board.receive("i2c1", {0, 0x30, 1, kHolds, 0, 1, 0x11});
    board.write("i2c1.CR2", 1u << 25 | 1u << 16 | 1u << 13 | 0x50 << 1);  // its own transfer has to wait
    board.run_ms(1);
    CHECK(board.sent("i2c1").empty());
    board.receive("i2c1", {0, 0x30, 2, COSTAR_I2C_MSG_STOP, 0, 0});
    board.run_ms(1);
    REQUIRE(board.sent("i2c1").size() == 1);
    CHECK(board.sent("i2c1")[0].frame[1] == 0x50);
  }
}

// ── bxCAN (ch. 32) ────────────────────────────────────────────────────

namespace {

// 500 kbit/s from 16 MHz: 2 x (1 + 13 + 2) quanta
constexpr uint32_t kCanTiming = 1 | 12u << 16 | 1u << 20;

void start_can(TestBoard& board, uint32_t mode = 0) {
  board.clock({"can1"});
  board.write("can1.MCR", 1);
  board.wait("can1.MSR", 1, 1);
  board.write("can1.BTR", kCanTiming | mode);
  board.write("can1.FMR", 0x2A1C'0E01);
  board.write("can1.FS1R", 1);
  board.write("can1.FA1R", 1);  // filter 0: a mask that takes everything
  board.write("can1.FMR", 0x2A1C'0E00);
  board.write("can1.MCR", 0);
  board.wait("can1.MSR", 1, 0);
}

void send(TestBoard& board, unsigned mailbox, uint32_t id, uint32_t length, uint32_t low, uint32_t high) {
  const std::string m = std::to_string(mailbox);
  board.write("can1.TDT" + m + "R", length);
  board.write("can1.TDL" + m + "R", low);
  board.write("can1.TDH" + m + "R", high);
  board.write("can1.TI" + m + "R", id | 1);
}

}  // namespace

TEST_CASE("stm32 can: a frame goes out and takes its bits' time") {
  TestBoard board;
  CHECK(board.warnings() == 0);
  start_can(board);
  board.write("can1.IER", 1);
  send(board, 0, 0x123u << 21, 8, 0x0403'0201, 0x0807'0605);
  CHECK((board.read("can1.TSR") >> 26 & 1) == 0);
  CHECK(board.sent("can1").size() == 1);
  CHECK(board.bytes("can1") == Frame{0, 0, 0x01, 0x23, 8, 1, 2, 3, 4, 5, 6, 7, 8});
  // 111 bits and at least a few stuffed ones, at 2 us each
  const Time took = board.wait("can1.TSR", 3, 3, 1000);
  CHECK(took >= 222'000);
  CHECK(took <= 270'000);
  CHECK((board.read("can1.TSR") >> 26 & 1) == 1);
  CHECK(board.irq(19));
  board.write("can1.TSR", 1);
  CHECK_FALSE(board.irq(19));
}

TEST_CASE("stm32 can: the lowest identifier goes first, or the first asked for") {
  for (const bool in_order : {false, true}) {
    TestBoard board;
    start_can(board);
    if (in_order) board.write("can1.MCR", 1u << 2);
    send(board, 0, 0x300u << 21, 0, 0, 0);
    send(board, 1, 0x200u << 21, 0, 0, 0);
    send(board, 2, 0x100u << 21, 0, 0, 0);
    board.run_ms(1);
    const auto& sent = board.sent("can1");
    REQUIRE(sent.size() == 3);
    CHECK(sent[0].frame[2] == 3);
    CHECK(sent[1].frame[2] == (in_order ? 2 : 1));
    CHECK(sent[2].frame[2] == (in_order ? 1 : 2));
  }
}

TEST_CASE("stm32 can: frames received fill a FIFO, then overrun it") {
  TestBoard board;
  start_can(board);
  board.write("can1.IER", 1u << 1);
  board.receive("can1", {0x80, 0, 0x12, 0x34, 2, 0xAA, 0xBB});
  CHECK(board.irq(20));
  CHECK(board.read("can1.RF0R") == 1);
  CHECK(board.read("can1.RI0R") == (0x1234u << 3 | 4));
  CHECK(board.read("can1.RDT0R") == 2);
  CHECK(board.read("can1.RDL0R") == 0xBBAA);
  board.write("can1.RF0R", 1u << 5);
  CHECK_FALSE(board.irq(20));
  for (uint8_t i = 0; i < 4; ++i) board.receive("can1", {0, 0, 0, i, 0});
  CHECK(board.read("can1.RF0R") == (3 | 1u << 3 | 1u << 4));
  CHECK(board.read("can1.RI0R") == 0);
}

TEST_CASE("stm32 can: filters: 16-bit list on FIFO 1, 32-bit mask on FIFO 0") {
  TestBoard board;
  start_can(board);
  board.write("can1.FMR", 0x2A1C'0E01);
  board.write("can1.FA1R", 0);
  board.write("can1.FM1R", 1u << 3);
  board.write("can1.FFA1R", 1u << 3);
  board.write("can1.F0R1", 0x120u << 21);
  board.write("can1.F0R2", 0x7F0u << 21);
  board.write("can1.F3R1", 0x456u << 5 | 0x457u << 21);
  board.write("can1.F3R2", 0x456u << 5);
  board.write("can1.FA1R", 1 | 1u << 3);
  board.write("can1.FMR", 0x2A1C'0E00);
  board.receive("can1", {0, 0, 0x01, 0x2F, 0});
  board.receive("can1", {0, 0, 0x04, 0x57, 0});
  board.receive("can1", {0, 0, 0x04, 0x58, 0});
  CHECK((board.read("can1.RF0R") & 3) == 1);
  CHECK((board.read("can1.RF1R") & 3) == 1);
  CHECK((board.read("can1.RDT1R") >> 8 & 0xFF) == 1);  // the second filter of FIFO 1
}

TEST_CASE("stm32 can: loopback and silent modes keep to themselves") {
  TestBoard board;
  start_can(board, 1u << 30 | 1u << 31);
  send(board, 0, 0x7FFu << 21, 1, 0x5A, 0);
  board.run_ms(1);
  CHECK(board.sent("can1").empty());
  CHECK((board.read("can1.RF0R") & 3) == 1);
  CHECK(board.read("can1.RDL0R") == 0x5A);
  board.receive("can1", {0, 0, 0, 1, 0});
  CHECK((board.read("can1.RF0R") & 3) == 1);
}

TEST_CASE("stm32 usart: what is wrong with a byte is in SR beside it") {
  TestBoard board;
  board.clock({"usart2"});
  board.write("usart2.BRR", 0x8B);
  board.write("usart2.CR3", 1);  // EIE
  board.write("usart2.CR1", 1u << 13 | 1u << 2);
  const auto received = [&](uint32_t flags) {
    board.receive("usart2", {0x41}, flags);
    if (flags == COSTAR_UART_BREAK) board.run_us(100);  // a frame at 115200 baud, and more
    const uint32_t status = board.read("usart2.SR") & 0x2F;  // but for IDLE
    board.read("usart2.DR");
    board.run_us(200);
    return status;
  };
  CHECK(received(0) == 0x20);
  CHECK(received(COSTAR_UART_FRAMING) == 0x22);
  CHECK(received(COSTAR_UART_NOISE) == 0x24);
  CHECK(received(COSTAR_UART_PARITY) == 0x20);  // it has no parity to check
  CHECK(received(COSTAR_UART_BREAK) == 0x22);
  CHECK(received(COSTAR_UART_OVERRUN) == 0x08);
  board.write("usart2.CR1", 1u << 13 | 1u << 10 | 1u << 12 | 1u << 8 | 1u << 2);  // 8E1, PEIE
  board.receive("usart2", {0x41}, COSTAR_UART_PARITY);
  CHECK((board.read("usart2.SR") & 0x2F) == 0x21);
  CHECK(board.irq(38));
}

TEST_CASE("stm32 usart: breaks, and LIN mode's detection of them") {
  TestBoard board;
  board.clock({"usart2"});
  board.write("usart2.BRR", 16'000'000 / 19'200);
  board.write("usart2.CR1", 1u << 13 | 1u << 3 | 1u << 2);
  const auto send_break = [&] {
    board.set("usart2.CR1", 1);
    const Time took = board.wait("usart2.CR1", 1, 0);
    return static_cast<double>(took) / 1e9 * 19'200;
  };
  CHECK(send_break() == doctest::Approx(11).epsilon(0.01));  // a frame of zeros, and a bit
  board.write("usart2.CR2", 1u << 14 | 1u << 6);             // LINEN, LBDIE
  CHECK(send_break() == doctest::Approx(14).epsilon(0.01));
  CHECK(board.sent("usart2").back().frame == Frame{0});

  board.receive("usart2", {0}, COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(10));
  board.run_us(550);
  CHECK((board.read("usart2.SR") & 0x100) != 0);
  CHECK(board.irq(38));
  board.write("usart2.SR", ~0x100u);
  CHECK((board.read("usart2.SR") & 0x100) == 0);
  board.read("usart2.DR");
  board.set("usart2.CR2", 1u << 5);  // LBDL: 11 bits
  board.run_ms(1);
  board.receive("usart2", {0}, COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(10));
  board.run_ms(2);
  CHECK((board.read("usart2.SR") & 0x100) == 0);
}
