// nRF52: UART, SPI, TWI and QSPI.
#include <doctest/doctest.h>

#include "costar_i2c.h"
#include "costar_spi.h"
#include "costar_uart.h"
#include "nrf_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kRam = NrfBoard::kRam;

// PSEL.TXD and PSEL.RXD, 115200 baud.
void set_up_uart(NrfBoard& board, uint32_t enable) {
  board.write("uart0.PSEL.TXD", 6);
  board.write("uart0.PSEL.RXD", 8);
  board.write("uart0.BAUDRATE", 0x01D6'0000);
  board.write("uart0.ENABLE", enable);
}

Frame text(std::string_view of) { return {of.begin(), of.end()}; }

}  // namespace

TEST_CASE("nrf uart: byte by byte, at its bit rate") {
  NrfBoard board;
  set_up_uart(board, 4);
  board.task("uart0.TASKS_STARTTX");
  board.write("uart0.TXD", 'a');
  CHECK_FALSE(board.happened("uart0.EVENTS_TXDRDY"));
  const Time took = board.wait("uart0.EVENTS_TXDRDY", 1, 1);
  CHECK(took == doctest::Approx(10e9 / 115200).epsilon(0.01));
  CHECK(board.bytes("uart0") == text("a"));

  board.task("uart0.TASKS_STARTRX");
  board.write("uart0.INTENSET", 1u << 2);
  board.receive("uart0", text("xy"));
  CHECK(board.irq(2));
  board.write("uart0.EVENTS_RXDRDY", 0);
  CHECK(board.read("uart0.RXD") == 'x');
  board.run_us(100);
  CHECK(board.irq(2));
  CHECK(board.read("uart0.RXD") == 'y');
}

TEST_CASE("nrf uarte: buffers go by DMA, and ENDRX starts the next") {
  NrfBoard board;
  set_up_uart(board, 8);
  board.store(kRam, text("hello"));
  board.write("uart0.TXD.PTR", kRam);
  board.write("uart0.TXD.MAXCNT", 5);
  board.task("uart0.TASKS_STARTTX");
  board.wait("uart0.EVENTS_ENDTX", 1, 1);
  CHECK(board.bytes("uart0") == text("hello"));
  CHECK(board.read("uart0.TXD.AMOUNT") == 5);
  board.task("uart0.TASKS_STOPTX");
  CHECK(board.happened("uart0.EVENTS_TXSTOPPED"));

  board.write("uart0.SHORTS", 1u << 5);  // ENDRX_STARTRX
  board.write("uart0.RXD.PTR", kRam + 0x100);
  board.write("uart0.RXD.MAXCNT", 3);
  board.task("uart0.TASKS_STARTRX");
  CHECK(board.happened("uart0.EVENTS_RXSTARTED"));
  board.write("uart0.RXD.PTR", kRam + 0x200);  // for the next buffer
  board.receive("uart0", text("abcde"));
  board.run_ms(1);
  CHECK(board.load(kRam + 0x100, 3) == text("abc"));
  CHECK(board.happened("uart0.EVENTS_ENDRX"));
  board.write("uart0.EVENTS_ENDRX", 0);
  board.write("uart0.SHORTS", 0);
  board.task("uart0.TASKS_STOPRX");
  board.wait("uart0.EVENTS_RXTO", 1, 1);
  CHECK(board.happened("uart0.EVENTS_ENDRX"));
  CHECK(board.read("uart0.RXD.AMOUNT") == 2);
  CHECK(board.load(kRam + 0x200, 2) == text("de"));
}

TEST_CASE("nrf uarte: STOPRX ends a buffer, and ENDRX's shortcut goes on with the next") {
  NrfBoard board;
  board.write("uart0.ENABLE", 8);
  board.write("uart0.SHORTS", 1u << 5);  // ENDRX_STARTRX
  board.write("uart0.RXD.PTR", kRam);
  board.write("uart0.RXD.MAXCNT", 8);
  board.task("uart0.TASKS_STARTRX");
  board.write("uart0.RXD.PTR", kRam + 0x10);
  board.receive("uart0", from_hex("0102"));
  board.run_us(200);
  board.task("uart0.TASKS_STOPRX");
  board.run_us(500);
  CHECK(board.happened("uart0.EVENTS_ENDRX"));
  CHECK_FALSE(board.happened("uart0.EVENTS_RXTO"));
  CHECK(board.read("uart0.RXD.AMOUNT") == 2);
  board.receive("uart0", from_hex("03"));
  board.run_us(200);
  CHECK(board.load(kRam, 2) == from_hex("0102"));
  CHECK(board.load(kRam + 0x10, 1) == from_hex("03"));

  board.write("uart0.SHORTS", 0);
  board.task("uart0.TASKS_STOPRX");
  board.wait("uart0.EVENTS_RXTO", 1, 1);
  CHECK(board.read("uart0.RXD.AMOUNT") == 1);
  // Nothing is left to flush: the amount stays, and only ENDRX comes.
  board.write("uart0.EVENTS_ENDRX", 0);
  board.write("uart0.EVENTS_RXSTARTED", 0);
  board.task("uart0.TASKS_FLUSHRX");
  CHECK(board.happened("uart0.EVENTS_ENDRX"));
  CHECK_FALSE(board.happened("uart0.EVENTS_RXSTARTED"));
}

TEST_CASE("nrf uarte: what comes after the buffer waits for FLUSHRX, and too much of it overruns") {
  NrfBoard board;
  set_up_uart(board, 8);
  board.write("uart0.RXD.PTR", kRam);
  board.write("uart0.RXD.MAXCNT", 2);
  board.task("uart0.TASKS_STARTRX");
  board.receive("uart0", text("abcd"));
  board.run_ms(1);
  CHECK(board.read("uart0.RXD.AMOUNT") == 2);
  board.task("uart0.TASKS_STOPRX");
  board.wait("uart0.EVENTS_RXTO", 1, 1);
  board.write("uart0.EVENTS_ENDRX", 0);
  board.write("uart0.RXD.PTR", kRam + 0x10);
  board.write("uart0.RXD.MAXCNT", 8);
  board.task("uart0.TASKS_FLUSHRX");
  CHECK(board.happened("uart0.EVENTS_ENDRX"));
  CHECK(board.read("uart0.RXD.AMOUNT") == 2);
  CHECK(board.load(kRam + 0x10, 2) == text("cd"));

  board.write("uart0.RXD.MAXCNT", 1);
  board.task("uart0.TASKS_STARTRX");
  board.receive("uart0", text("123456789"));
  board.run_ms(2);
  CHECK(board.happened("uart0.EVENTS_ERROR"));
  CHECK(board.read("uart0.ERRORSRC") == 1);
}

// ── SPI ───────────────────────────────────────────────────────────────

namespace {

// A part that answers each byte with its complement.
std::vector<Frame> complement(const Frame& request) {
  Frame reply{request[0], request[1], COSTAR_SPI_OK};
  const size_t wanted = request[5] << 8 | request[6];
  for (size_t i = 0; i < wanted; ++i) reply.push_back(static_cast<uint8_t>(~request[COSTAR_SPI_REQUEST_HEADER + i]));
  return {reply};
}

}  // namespace

TEST_CASE("nrf spim: a transfer is one request, with the part its pin selects") {
  NrfBoard board;
  board.answer("spi3", complement);
  board.write(0x5000'0818, 1u << 12);  // P1.DIRSET
  board.write("serial3.FREQUENCY", 0x8000'0000);  // 8 MHz
  board.write("serial3.ENABLE", 7);
  board.store(kRam, from_hex("01 02 03"));
  board.write("serial3.TXD.PTR", kRam);
  board.write("serial3.TXD.MAXCNT", 3);
  board.write("serial3.RXD.PTR", kRam + 0x10);
  board.write("serial3.RXD.MAXCNT", 4);
  board.write("serial3.ORC", 0xA5);
  board.write("serial3.INTENSET", 1u << 6);
  board.task("serial3.TASKS_START");
  CHECK_FALSE(board.irq(47));
  const Time took = board.wait("serial3.EVENTS_END", 1, 1);
  CHECK(took == doctest::Approx(4000).epsilon(0.05));
  CHECK(board.irq(47));
  CHECK(board.load(kRam + 0x10, 4) == from_hex("fe fd fc 5a"));
  CHECK(board.read("serial3.RXD.AMOUNT") == 4);
  CHECK(board.sent("spi3").size() == 1);
  CHECK(board.sent("spi3")[0].frame == from_hex("00 01 01 0004 0004 010203a5"));
  board.write(0x5000'0808, 1u << 12);  // the pin high: the part is released
  CHECK(board.sent("spi3")[1].frame == from_hex("00 02 02 0000 0000"));
}

TEST_CASE("nrf spi: without DMA, bytes back to back") {
  NrfBoard board([](BoardSpec& b) { part_of(b, "serial1").params["loopback"] = true; });
  board.write("serial1.FREQUENCY", 0x1000'0000);  // 1 MHz
  board.write("serial1.ENABLE", 1);
  board.write("serial1.TXD", 0x11);
  board.write("serial1.TXD", 0x22);
  board.run_us(9);
  CHECK(board.happened("serial1.EVENTS_READY"));
  board.write("serial1.EVENTS_READY", 0);
  CHECK(board.read("serial1.RXD") == 0x11);
  board.run_us(8);
  CHECK(board.happened("serial1.EVENTS_READY"));
  CHECK(board.read("serial1.RXD") == 0x22);
}

TEST_CASE("nrf spis: the semaphore says whose the buffers are") {
  NrfBoard board;
  board.write("serial0.ENABLE", 2);
  board.write("serial0.DEF", 0xDD);
  board.write("serial0.ORC", 0xEE);
  board.store(kRam, from_hex("a1 a2"));
  board.write("serial0.TXD.PTR", kRam);
  board.write("serial0.TXD.MAXCNT", 2);
  board.write("serial0.RXD.PTR", kRam + 0x10);
  board.write("serial0.RXD.MAXCNT", 8);
  const Frame request = from_hex("00 01 03 0003 0003 010203");
  board.receive("spi0", request);
  CHECK(board.sent("spi0")[0].frame == from_hex("00 01 00 dddddd"));
  board.task("serial0.TASKS_RELEASE");
  board.receive("spi0", request);
  CHECK(board.sent("spi0")[1].frame == from_hex("00 01 00 a1a2ee"));
  board.wait("serial0.EVENTS_STOPPED", 1, 1);  // END of SPIS
  CHECK(board.read("serial0.RXD.AMOUNT") == 3);
  CHECK(board.load(kRam + 0x10, 3) == from_hex("010203"));
  board.task("serial0.TASKS_ACQUIRE");
  CHECK(board.happened("serial0.EVENTS_ACQUIRED"));
}

// ── TWI ───────────────────────────────────────────────────────────────

namespace {

// Registers at address 0x50: the first byte written sets which one is read next.
struct RegisterPart {
  uint8_t position = 0;
  bool first = false;
  std::vector<Frame> operator()(const Frame& request) {
    const uint8_t flags = request[3];
    if (request[1] != 0x50) return {{request[0], request[1], request[2], COSTAR_I2C_NACK_ADDRESS}};
    Frame reply{request[0], request[1], request[2], COSTAR_I2C_ACK};
    if ((flags & COSTAR_I2C_MSG_RESTART) != 0) first = true;
    const size_t length = request[4] << 8 | request[5];
    for (size_t i = 0; i < length; ++i) {
      if ((flags & COSTAR_I2C_MSG_READ) != 0) reply.push_back(position++);
      else if (std::exchange(first, false)) position = request[6];
    }
    return {reply};
  }
};

}  // namespace

TEST_CASE("nrf twim: writes, then reads, by shortcuts alone") {
  NrfBoard board;
  board.answer("i2c0", RegisterPart{});
  board.write("serial0.FREQUENCY", 0x0640'0000);  // 390 kHz
  board.write("serial0.ENABLE", 6);
  board.write("serial0.ADDRESS[0]", 0x50);
  board.store(kRam, from_hex("40"));
  board.write("serial0.TXD.PTR", kRam);
  board.write("serial0.TXD.MAXCNT", 1);
  board.write("serial0.RXD.PTR", kRam + 0x10);
  board.write("serial0.RXD.MAXCNT", 3);
  board.write("serial0.SHORTS", 1u << 7 | 1u << 12);  // LASTTX_STARTRX, LASTRX_STOP
  board.task("serial0.TASKS_STARTTX");
  board.wait("serial0.EVENTS_STOPPED", 1, 1);
  CHECK_FALSE(board.happened("serial0.EVENTS_ERROR"));
  CHECK(board.load(kRam + 0x10, 3) == from_hex("404142"));
  CHECK(board.read("serial0.TXD.AMOUNT") == 1);
  CHECK(board.read("serial0.RXD.AMOUNT") == 3);
}

TEST_CASE("nrf twim: nobody at an address") {
  NrfBoard board;
  board.answer("i2c0", RegisterPart{});
  board.write("serial0.ENABLE", 6);
  board.write("serial0.ADDRESS[0]", 0x51);
  board.write("serial0.TXD.PTR", kRam);
  board.write("serial0.TXD.MAXCNT", 1);
  board.write("serial0.SHORTS", 1u << 9);  // LASTTX_STOP
  board.task("serial0.TASKS_STARTTX");
  board.wait("serial0.EVENTS_ERROR", 1, 1);
  CHECK(board.read("serial0.ERRORSRC") == 2);
  CHECK_FALSE(board.happened("serial0.EVENTS_STOPPED"));
  board.task("serial0.TASKS_STOP");
  board.wait("serial0.EVENTS_STOPPED", 1, 1);
}

TEST_CASE("nrf twi: without DMA, holding the clock between bytes") {
  NrfBoard board;
  board.answer("i2c0", RegisterPart{});
  board.write("serial0.ENABLE", 5);
  board.write("serial0.ADDRESS[0]", 0x50);
  board.task("serial0.TASKS_STARTTX");
  board.write("serial0.TXD", 7);
  board.wait("serial0.EVENTS_TXDSENT", 1, 1);
  board.task("serial0.TASKS_STARTRX");
  for (uint32_t expected = 7; expected < 10; ++expected) {
    if (expected == 9) board.write("serial0.SHORTS", 2);  // BB_STOP: the last byte
    board.wait("serial0.EVENTS_READY", 1, 1);
    board.write("serial0.EVENTS_READY", 0);
    CHECK(board.read("serial0.RXD") == expected);
  }
  board.wait("serial0.EVENTS_STOPPED", 1, 1);
}

TEST_CASE("nrf twis: answers once its buffers are ready") {
  NrfBoard board;
  board.write("serial1.ENABLE", 9);
  board.write("serial1.ADDRESS[0]", 0x33);
  board.write("serial1.RXD.PTR", kRam);
  board.write("serial1.RXD.MAXCNT", 4);
  board.store(kRam + 0x10, from_hex("c1 c2"));
  board.write("serial1.TXD.PTR", kRam + 0x10);
  board.write("serial1.TXD.MAXCNT", 2);
  board.receive("i2c1", from_hex("0044 01 00 0001 aa"));
  CHECK(board.sent("i2c1")[0].frame == from_hex("0044 01 01"));  // not its address
  board.receive("i2c1", from_hex("0033 02 00 0002 aabb 05 0002"));  // a write, then a read
  CHECK(board.happened("serial1.EVENTS_WRITE"));
  board.run_ms(1);
  CHECK(board.sent("i2c1").size() == 1);  // the clock is held
  board.task("serial1.TASKS_PREPARERX");
  board.run_ms(1);
  CHECK(board.happened("serial1.EVENTS_READ"));
  board.task("serial1.TASKS_PREPARETX");
  board.run_ms(1);
  REQUIRE(board.sent("i2c1").size() == 2);
  CHECK(board.sent("i2c1")[1].frame == from_hex("0033 02 00 c1c2"));
  CHECK(board.load(kRam, 2) == from_hex("aabb"));
  CHECK(board.happened("serial1.EVENTS_STOPPED"));
}

TEST_CASE("nrf twis: a slave that is turned off or reset, or that the master gives up on, lets go of the bus") {
  enum class By : uint8_t { TurnedOff, ChipReset, GivenUp };
  for (const By by : {By::TurnedOff, By::ChipReset, By::GivenUp}) {
    for (const bool reads : {true, false}) {
      CAPTURE(static_cast<int>(by));
      CAPTURE(reads);
      NrfBoard board;
      const auto start = [&] {
        board.write("serial1.ENABLE", 9);
        board.write("serial1.ADDRESS[0]", 0x33);
        board.write("serial1.RXD.PTR", kRam);
        board.write("serial1.RXD.MAXCNT", 4);
      };
      start();
      board.receive("i2c1", from_hex(reads ? "0033 01 09 0002" : "0033 01 08 0002 aabb"));  // which hold the bus
      board.run_ms(1);
      CHECK(board.sent("i2c1").empty());  // the clock is held until there is a buffer
      if (by == By::GivenUp) {
        board.receive("i2c1", from_hex("0033 02 02 0000"));
        CHECK(board.sent("i2c1").empty());
        CHECK(board.happened("serial1.EVENTS_STOPPED"));
      } else {
        if (by == By::TurnedOff) board.write("serial1.ENABLE", 0);
        else board.system().hold_in_reset(true), board.system().hold_in_reset(false);
        REQUIRE(board.sent("i2c1").size() == 1);
        CHECK(board.sent("i2c1")[0].frame == from_hex(reads ? "0033 01 00 ffff" : "0033 01 02"));
        start();
      }
      // The next transaction begins as one, though its message doesn't say so.
      const size_t before = board.sent("i2c1").size();
      board.write("serial1.EVENTS_WRITE", 0);
      board.receive("i2c1", from_hex("0033 03 02 0001 5a"));
      CHECK(board.happened("serial1.EVENTS_WRITE"));
      board.task("serial1.TASKS_PREPARERX");
      board.run_ms(1);
      REQUIRE(board.sent("i2c1").size() == before + 1);
      CHECK(board.sent("i2c1").back().frame == from_hex("0033 03 00"));
      CHECK(board.load(kRam, 1) == from_hex("5a"));
    }
  }
}

// ── QSPI ──────────────────────────────────────────────────────────────

TEST_CASE("nrf qspi: the flash chip on it") {
  NrfBoard board;
  const auto ready = [&] {
    board.wait("qspi.EVENTS_READY", 1, 1, 5'000'000, 10'000);
    board.write("qspi.EVENTS_READY", 0);
  };
  board.task("qspi.TASKS_ACTIVATE");  // nrfx does this before it sets ENABLE, and waits
  ready();
  board.write("qspi.ENABLE", 1);
  board.task("qspi.TASKS_ACTIVATE");
  ready();
  board.write("qspi.CINSTRCONF", 0x9F | 4u << 8);  // RDID
  ready();
  CHECK(board.read("qspi.CINSTRDAT0") == 0x1728C2);

  board.store(kRam, from_hex("de ad be ef"));
  board.write("qspi.WRITE.SRC", kRam);
  board.write("qspi.WRITE.DST", 0x1000);
  board.write("qspi.WRITE.CNT", 4);
  board.task("qspi.TASKS_WRITESTART");
  ready();
  board.write("qspi.READ.SRC", 0x0FFC);
  board.write("qspi.READ.DST", kRam + 0x10);
  board.write("qspi.READ.CNT", 8);
  board.task("qspi.TASKS_READSTART");
  ready();
  CHECK(board.load(kRam + 0x10, 8) == from_hex("ffffffff deadbeef"));
  CHECK(board.read(0x1200'1000) == 0xEFBE'ADDE);
  board.write("qspi.ERASE.PTR", 0x1000);
  board.task("qspi.TASKS_ERASESTART");
  ready();
  board.write("qspi.CINSTRCONF", 0x05 | 2u << 8);  // the chip is still busy
  ready();
  CHECK((board.read("qspi.CINSTRDAT0") & 1) == 1);
  board.run_ms(41);
  CHECK(board.read(0x1200'1000) == ~0u);
}

TEST_CASE("nrf uart: ERRORSRC says what was wrong with a byte") {
  NrfBoard board;
  set_up_uart(board, 4);
  board.task("uart0.TASKS_STARTRX");
  const auto received = [&](uint32_t flags) {
    board.write("uart0.EVENTS_ERROR", 0);
    board.write("uart0.ERRORSRC", 0xF);
    board.receive("uart0", {0x41}, flags);
    board.run_us(200);
    CHECK(board.happened("uart0.EVENTS_ERROR") == (board.read("uart0.ERRORSRC") != 0));
    board.read("uart0.RXD");
    return board.read("uart0.ERRORSRC");
  };
  CHECK(received(0) == 0);
  CHECK(received(COSTAR_UART_FRAMING) == 4);
  CHECK(received(COSTAR_UART_BREAK) == 12);
  CHECK(received(COSTAR_UART_OVERRUN) == 1);
  CHECK(received(COSTAR_UART_PARITY) == 0);  // it isn't on
  board.write("uart0.CONFIG", 7u << 1);
  CHECK(received(COSTAR_UART_PARITY) == 2);
}
