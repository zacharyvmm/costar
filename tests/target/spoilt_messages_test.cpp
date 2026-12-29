// Messages that a fault on the wire has changed: flipped bits, in their lengths too, and
// missing ends.  Whatever arrives, no part may read past the end of it.
#include <doctest/doctest.h>

#include <algorithm>
#include <functional>
#include <string>
#include <vector>

#include "costar_i2c.h"
#include "costar_radio.h"
#include "costar_spi.h"
#include "costar/radio.hpp"
#include "dice.hpp"
#include "nrf_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint8_t kBeyond = 0xEE;  // follows each message in memory, and is in none
constexpr uint32_t kRam = 0x2000'1000;

// `message` in a buffer that goes on after its end.  A frame is moved to the part it is for.
Frame in_dirty_memory(const Frame& message) {
  Frame longer(message.size() + 512, kBeyond);
  std::ranges::copy(message, longer.begin());
  longer.resize(message.size());
  return longer;
}

Frame spoilt(Frame message, Dice& dice) {
  for (uint32_t flips = dice.below(4); flips != 0; --flips) {
    const uint32_t bit = dice.below(8 * static_cast<uint32_t>(message.size()));
    message[bit / 8] ^= static_cast<uint8_t>(1u << bit % 8);
  }
  if (dice.below(4) == 0) message.resize(dice.below(static_cast<uint32_t>(message.size()) + 1));
  return message;
}

// A slave on a board, and firmware that takes what comes and has something to say.
struct Slave {
  std::string board, device;
  std::function<void(TestBoard&)> start;
  std::function<void(TestBoard&, Frame&)> serve;
};

void start_newer_i2c(TestBoard& board) {
  board.clock({"i2c1"});
  board.write("i2c1.TIMINGR", 3u << 28 | 0x0F << 8 | 0x13);
  board.write("i2c1.CR1", 1);
  board.write("i2c1.OAR1", 1u << 15 | 0x30 << 1);
}
void serve_newer_i2c(TestBoard& board, Frame& got) {
  const uint32_t status = board.read("i2c1.ISR");
  if ((status & 4) != 0) got.push_back(static_cast<uint8_t>(board.read("i2c1.RXDR")));
  if ((status & 2) != 0) board.write("i2c1.TXDR", 0x5A);
  board.write("i2c1.ICR", 0x3F38);
}

void start_spi(TestBoard& board) {
  board.clock({"spi1"});
  if (board.has("spi1.CR2")) board.write("spi1.CR2", 0x1700);  // 8 bits, RXNE for each byte
  board.write("spi1.CR1", 1u << 6);
}
void serve_spi(TestBoard& board, Frame& got) {
  while ((board.read("spi1.SR") & 1) != 0) got.push_back(static_cast<uint8_t>(board.read("spi1.DR", 1)));
  if ((board.read("spi1.SR") & 2) != 0) board.write("spi1.DR", 0x5A, 1);
}

// EasyDMA of an nRF52840's serial0 or serial1: what it has stored since the last time.
void take_ram(TestBoard& board, Frame& got) {
  for (uint32_t i = 0; i < 64; ++i) {
    got.push_back(static_cast<uint8_t>(board.read(kRam + i, 1)));
    board.write(kRam + i, 0, 1);
  }
}

const std::vector<Slave> kI2cSlaves{
    {"stm32f4_disco", "i2c1",
     [](TestBoard& board) {
       board.clock({"i2c1"});
       board.write("i2c1.CR2", 16);
       board.write("i2c1.CCR", 80);
       board.write("i2c1.TRISE", 17);
       board.write("i2c1.CR1", 1);
       board.write("i2c1.OAR1", 1u << 14 | 0x30 << 1);
       board.write("i2c1.CR1", 1u << 10 | 1);
     },
     [](TestBoard& board, Frame& got) {
       const uint32_t status = board.read("i2c1.SR1");
       if ((status & 2) != 0) board.read("i2c1.SR2");
       if ((status & 0x40) != 0) got.push_back(static_cast<uint8_t>(board.read("i2c1.DR")));
       if ((status & 0x80) != 0) board.write("i2c1.DR", 0x5A);
       board.write("i2c1.CR1", 1u << 10 | 1);
     }},
    {"nucleo_l476rg", "i2c1", start_newer_i2c, serve_newer_i2c},
    {"nucleo_g071rb", "i2c1", start_newer_i2c, serve_newer_i2c},
    {"nrf52840dk", "i2c1",
     [](TestBoard& board) {
       board.write("serial1.ENABLE", 9);
       board.write("serial1.ADDRESS[0]", 0x30);
       board.write("serial1.RXD.PTR", kRam);
       board.write("serial1.RXD.MAXCNT", 64);
       board.write("serial1.TXD.PTR", kRam + 0x100);
       board.write("serial1.TXD.MAXCNT", 8);
     },
     [](TestBoard& board, Frame& got) {
       take_ram(board, got);
       board.write("serial1.TASKS_PREPARERX", 1);
       board.write("serial1.TASKS_PREPARETX", 1);
     }},
    {"rpi_pico", "i2c0",
     [](TestBoard& board) {
       board.write("resets.RESET", 0);
       board.write("i2c0.IC_SAR", 0x30);
       board.write("i2c0.IC_CON", 1u << 9);
       board.write("i2c0.IC_ENABLE", 1);
     },
     [](TestBoard& board, Frame& got) {
       while (board.read("i2c0.IC_RXFLR") != 0) got.push_back(static_cast<uint8_t>(board.read("i2c0.IC_DATA_CMD")));
       if ((board.read("i2c0.IC_RAW_INTR_STAT") & 1u << 5) != 0) board.write("i2c0.IC_DATA_CMD", 0x5A);
       board.read("i2c0.IC_CLR_INTR");
     }},
};

const std::vector<Slave> kSpiSlaves{
    {"stm32f4_disco", "spi1", start_spi, serve_spi},
    {"nucleo_g474re", "spi1", start_spi, serve_spi},
    {"nrf52840dk", "spi0",
     [](TestBoard& board) {
       board.write("serial0.ENABLE", 2);
       board.write("serial0.RXD.PTR", kRam);
       board.write("serial0.RXD.MAXCNT", 64);
       board.write("serial0.TXD.PTR", kRam + 0x100);
       board.write("serial0.TXD.MAXCNT", 8);
       board.write("serial0.TASKS_RELEASE", 1);
     },
     [](TestBoard& board, Frame& got) {
       take_ram(board, got);
       board.write("serial0.TASKS_ACQUIRE", 1);
       board.write("serial0.TASKS_RELEASE", 1);
     }},
    {"rpi_pico", "spi0",
     [](TestBoard& board) {
       board.write("resets.RESET", 0);
       board.write("clocks.CLK_PERI_CTRL", 1u << 11);
       board.write("spi0.SSPCPSR", 2);
       board.write("spi0.SSPCR0", 7);
       board.write("spi0.SSPCR1", 4);
       board.write("spi0.SSPCR1", 6);
     },
     [](TestBoard& board, Frame& got) {
       while ((board.read("spi0.SSPSR") & 4) != 0) got.push_back(static_cast<uint8_t>(board.read("spi0.SSPDR")));
       board.write("spi0.SSPDR", 0x5A);
     }},
};

// Many spoilt messages, each to a board of its own and followed by the end of the transaction.
void spoil_messages(const Slave& slave, const std::vector<Frame>& messages, const Frame& end) {
  CAPTURE(slave.board);
  CAPTURE(slave.device);
  Dice dice(1);
  size_t taken = 0;
  for (int round = 0; round < 150; ++round) {
    const Frame message = spoilt(messages[dice.below(static_cast<uint32_t>(messages.size()))], dice);
    if (std::ranges::find(message, kBeyond) != message.end()) continue;
    CAPTURE(message);
    TestBoard board(slave.board);
    slave.start(board);
    Frame got;
    board.receive(slave.device, in_dirty_memory(message));
    for (int step = 0; step < 30; ++step) {
      slave.serve(board, got);
      board.run_us(50);
    }
    board.receive(slave.device, end);
    board.run_us(50);
    slave.serve(board, got);
    REQUIRE(std::ranges::find(got, kBeyond) == got.end());
    REQUIRE_FALSE(board.system().stopped());
    taken += static_cast<size_t>(std::ranges::count_if(got, [](uint8_t byte) { return byte != 0; }));
  }
  CHECK(taken > 100);  // it did listen
}

}  // namespace

TEST_CASE("spoilt messages: an I2C slave takes nothing from beyond a request's end") {
  constexpr uint8_t kReads = COSTAR_I2C_MSG_READ, kStarts = COSTAR_I2C_MSG_RESTART, kStops = COSTAR_I2C_MSG_STOP;
  const std::vector<Frame> messages{{0, 0x30, 1, kStarts | kStops, 0, 3, 0x11, 0x22, 0x33},
                                    {0, 0x30, 1, kStarts, 0, 1, 0x11, kStarts | kReads | kStops, 0, 2},
                                    {0, 0x30, 1, kStarts, 0, 1, 0x11, 0, 0, 1, 0x22, kStops, 0, 1, 0x44}};
  for (const Slave& slave : kI2cSlaves) spoil_messages(slave, messages, {0, 0x30, 2, kStops, 0, 0});
}

TEST_CASE("spoilt messages: a SPI slave takes nothing from beyond a request's end") {
  const std::vector<Frame> messages{{0, 1, COSTAR_SPI_SELECT | COSTAR_SPI_DESELECT, 0, 3, 0, 3, 0x11, 0x22, 0x33},
                                    {0, 1, COSTAR_SPI_SELECT, 0, 1, 0, 1, 0x44}};
  for (const Slave& slave : kSpiSlaves) spoil_messages(slave, messages, {0, 2, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
}

TEST_CASE("spoilt messages: a packet whose address is longer than an address can be is none") {
  Transmission packet{.address_time = 8'000, .address_bits = 40};
  for (int n = 0; n < 24; ++n) packet.body.push(true);
  Frame frame = packet.encode();
  CHECK(Transmission::decode(frame).has_value());
  frame[23] = 48;
  CHECK_FALSE(Transmission::decode(frame).has_value());
}
