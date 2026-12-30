// The newer USART and I2C of the F7, H7, G0 and L4.
#include <doctest/doctest.h>

#include "costar_i2c.h"
#include "costar_uart.h"
#include "i2c_part.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

// ISR of the USART
constexpr uint32_t kIdle = 1u << 4, kReceived = 1u << 5, kComplete = 1u << 6, kEmpty = 1u << 7, kOverrun = 1u << 3,
                   kTimeout = 1u << 11, kMatch = 1u << 17, kMuted = 1u << 19, kFifoEmpty = 1u << 23, kFifoFull = 1u << 24,
                   kReceiveThreshold = 1u << 26;
constexpr uint32_t kOn = 1, kReceiver = 1u << 2, kTransmitter = 1u << 3, kFifoOn = 1u << 29;

// An F429 with newer parts in the places of its usart2 and i2c1, at 16 MHz.
struct NewerParts : TestBoard {
  explicit NewerParts(Params usart = {}, Params i2c = {})
      : TestBoard("nucleo_f429zi", [&](BoardSpec& b) {
          usart["clock"] = "apb1:17";
          part_of(b, "usart2").type = "stm32-usart-v2";
          part_of(b, "usart2").params = usart;
          i2c["clock"] = "apb1:21";
          part_of(b, "i2c1").type = "stm32-i2c-v2";
          part_of(b, "i2c1").params = i2c;
        }) {
    clock({"usart2", "i2c1"});
  }
};

}  // namespace

// ── USART ─────────────────────────────────────────────────────────────

TEST_CASE("stm32 usart v2: bytes leave at the rate BRR says, with 16 or 8 samples a bit") {
  NewerParts board;
  uint32_t oversample8 = 0, brr = 139;
  SUBCASE("16") {}
  SUBCASE("8") {
    oversample8 = 1u << 15;
    brr = 0x110 | 0x6 >> 1;  // USARTDIV = 0x116 = 278 half clocks
  }
  board.write("usart2.BRR", brr);
  board.write("usart2.CR1", oversample8 | kOn | kTransmitter);
  CHECK((board.read("usart2.ISR") & (kEmpty | kComplete)) == (kEmpty | kComplete));
  board.write("usart2.TDR", 'a');
  CHECK((board.read("usart2.ISR") & (kEmpty | kComplete)) == kEmpty);  // the shift register took it
  board.write("usart2.TDR", 'b');
  CHECK((board.read("usart2.ISR") & kEmpty) == 0);
  board.run_ms(1);
  const auto& sent = board.sent("usart2");
  REQUIRE(sent.size() == 2);
  CHECK(sent[0].frame == Frame{'a'});
  CHECK(sent[1].at - sent[0].at == 86'875);  // 10 bits of 139 clocks
  CHECK((board.read("usart2.ISR") & kComplete) != 0);
  board.write("usart2.ICR", kComplete);
  CHECK((board.read("usart2.ISR") & kComplete) == 0);
}

TEST_CASE("stm32 usart v2: an LPUART's divider has 8 fractional bits") {
  NewerParts board({{"lpuart", true}});
  board.write("usart2.BRR", 0x10'0000 - 1);  // 16 MHz * 256 / 0xFFFFF = 3906 baud
  board.write("usart2.CR1", kOn | kTransmitter);
  board.write("usart2.TDR", 'a');
  CHECK(board.wait("usart2.ISR", kComplete, kComplete) == doctest::Approx(2'560'000).epsilon(0.001));
}

TEST_CASE("stm32 usart v2: receiving, overrun, idle, and flags cleared through ICR") {
  NewerParts board;
  board.write("usart2.BRR", 160);  // 100 us a byte
  board.write("usart2.CR1", kOn | kReceiver | kReceived | kIdle);
  board.receive("usart2", {'x'});
  CHECK(board.irq(38));
  CHECK((board.read("usart2.ISR") & kReceived) != 0);
  CHECK(board.read("usart2.RDR") == 'x');
  CHECK_FALSE(board.irq(38));
  board.run_us(190);
  CHECK_FALSE(board.irq(38));  // the byte, and nearly another
  board.run_us(15);
  CHECK(board.irq(38));
  board.write("usart2.ICR", kIdle);
  CHECK_FALSE(board.irq(38));

  board.receive("usart2", {'1', '2', '3'});
  board.run_us(210);
  CHECK((board.read("usart2.ISR") & (kReceived | kOverrun)) == (kReceived | kOverrun));
  CHECK(board.read("usart2.RDR") == '1');
  CHECK(board.irq(38));  // the overrun is still there
  board.write("usart2.ICR", kOverrun | kIdle);
  CHECK_FALSE(board.irq(38));
}

TEST_CASE("stm32 usart v2: the FIFOs hold 16 bytes, and one more on their way") {
  NewerParts board({{"fifo", int64_t{16}}});
  board.write("usart2.BRR", 160);
  board.write("usart2.CR3", 2u << 25);  // the receive threshold is half
  board.write("usart2.CR1", kFifoOn | kOn | kReceiver | kTransmitter);
  CHECK((board.read("usart2.ISR") & kFifoEmpty) != 0);
  for (uint32_t i = 0; i < 17; ++i) {
    CHECK((board.read("usart2.ISR") & kEmpty) != 0);  // not full
    board.write("usart2.TDR", i);
  }
  CHECK((board.read("usart2.ISR") & (kEmpty | kFifoEmpty)) == 0);

  Frame all;
  for (uint8_t i = 0; i < 18; ++i) all.push_back(i);
  board.receive("usart2", all);
  board.run_us(650);
  CHECK((board.read("usart2.ISR") & kReceiveThreshold) == 0);  // 7 bytes
  board.run_us(100);
  CHECK((board.read("usart2.ISR") & kReceiveThreshold) != 0);
  board.run_us(900);  // 17
  CHECK((board.read("usart2.ISR") & (kFifoFull | kOverrun)) == kFifoFull);
  board.run_us(100);  // 18
  CHECK((board.read("usart2.ISR") & kOverrun) != 0);
  for (uint32_t i = 0; i < 17; ++i) CHECK(board.read("usart2.RDR") == i);
  CHECK((board.read("usart2.ISR") & kReceived) == 0);
  CHECK(board.bytes("usart2").size() == 17);
}

TEST_CASE("stm32 usart v2: an error goes with its byte through the FIFO") {
  NewerParts board({{"fifo", int64_t{8}}, {"line_errors", true}});
  board.write("usart2.BRR", 160);
  board.write("usart2.CR1", kFifoOn | kOn | kReceiver);
  board.receive("usart2", {1});
  board.run_us(100);
  board.input("usart2-line", 0, 2);
  board.receive("usart2", {2});
  CHECK((board.read("usart2.ISR") & 2) == 0);  // RDR has the first byte
  board.read("usart2.RDR");
  CHECK((board.read("usart2.ISR") & 2) != 0);  // FE
}

TEST_CASE("stm32 usart v2: receiver time-out, character match, mute mode") {
  NewerParts board;
  board.write("usart2.BRR", 160);  // 10 us a bit
  SUBCASE("time-out") {
    board.write("usart2.RTOR", 35);
    board.write("usart2.CR2", 1u << 23);
    board.write("usart2.CR1", kOn | kReceiver | 1u << 26);
    board.receive("usart2", {'a', 'b'});
    board.run_us(540);
    CHECK((board.read("usart2.ISR") & kTimeout) == 0);
    board.run_us(20);
    CHECK((board.read("usart2.ISR") & kTimeout) != 0);
    CHECK(board.irq(38));
  }
  SUBCASE("match") {
    board.write("usart2.CR2", uint32_t{'\n'} << 24);
    board.write("usart2.CR1", kOn | kReceiver | 1u << 14);
    board.receive("usart2", {'a'});
    CHECK_FALSE(board.irq(38));
    board.run_us(100);
    board.receive("usart2", {'\n'});
    CHECK((board.read("usart2.ISR") & kMatch) != 0);
    CHECK(board.irq(38));
  }
  SUBCASE("mute until this node's address") {
    board.write("usart2.CR2", 5u << 24);
    board.write("usart2.CR1", kOn | kReceiver | 1u << 13 | 1u << 11);
    board.write("usart2.RQR", 4);
    CHECK((board.read("usart2.ISR") & kMuted) != 0);
    board.receive("usart2", {0x84, 1, 0x85, 2});
    board.run_us(250);
    CHECK(board.read("usart2.RDR") == 0x85);
    board.run_us(100);
    CHECK(board.read("usart2.RDR") == 2);
    CHECK((board.read("usart2.ISR") & kMuted) == 0);
  }
}

TEST_CASE("stm32 usart v2: parity, 7 bits, bit order and inversion") {
  NewerParts board;
  board.write("usart2.BRR", 160);
  SUBCASE("7 bits and even parity") {
    board.write("usart2.CR1", kOn | kReceiver | 1u << 10);
    board.receive("usart2", {0x07});
    CHECK(board.read("usart2.RDR") == 0x87);
  }
  SUBCASE("7-bit words, most significant bit first") {
    board.write("usart2.CR2", 1u << 19);
    board.write("usart2.CR1", kOn | kReceiver | kTransmitter | 1u << 28);
    board.write("usart2.TDR", 0x01);
    board.receive("usart2", {0x03});
    CHECK(board.bytes("usart2") == Frame{0x40});
    CHECK(board.read("usart2.RDR") == 0x60);
  }
  SUBCASE("inverted data") {
    board.write("usart2.CR2", 1u << 18);
    board.write("usart2.CR1", kOn | kTransmitter);
    board.write("usart2.TDR", 0x0F);
    CHECK(board.bytes("usart2") == Frame{0xF0});
  }
}

TEST_CASE("stm32 usart v2: what firmware does wrong, and what isn't modelled") {
  NewerParts board;
  board.write("usart2.BRR", 160);
  board.write("usart2.CR1", kOn | kReceiver | kTransmitter);
  board.write("usart2.BRR", 80);
  CHECK(board.read("usart2.BRR") == 160);
  CHECK(board.warnings("BRR = 0x50 is written while the USART is on (CR1.UE): ignored, it stays 0xa0") == 1);
  board.write("usart2.CR1", 0);
  board.write("usart2.CR2", 1u << 20);
  CHECK(board.unsupported("automatic baud rate"));
}

TEST_CASE("stm32 usart v2: a send without a bit rate names the write to BRR that was ignored") {
  constexpr const char* kIgnored = "BRR is 0: the write of 0x21 was ignored, as the USART was on, CR1.UE; allow_brr_while_enabled = true";
  NewerParts board;
  board.write("usart2.CR1", kOn);
  board.write("usart2.BRR", 0x21);
  CHECK(board.read("usart2.BRR") == 0);
  CHECK(board.warnings("BRR = 0x21 is written while the USART is on (CR1.UE): ignored, it stays 0x0") == 1);
  SUBCASE("a byte") {
    board.set("usart2.CR1", kTransmitter);
    board.write("usart2.TDR", 'a');
    CHECK(board.unsupported(kIgnored));
    CHECK(board.sent("usart2").empty());
  }
  SUBCASE("a break") {
    board.set("usart2.CR1", kTransmitter);
    board.write("usart2.RQR", 1u << 1);
    CHECK(board.unsupported(kIgnored));
  }
  SUBCASE("after a restore") {
    NewerParts after;
    after.system().restore(board.system().save());
    after.set("usart2.CR1", kTransmitter);
    after.write("usart2.TDR", 'a');
    CHECK(after.unsupported(kIgnored));
  }
  SUBCASE("not after a reset") {
    board.write("rcc.APB1RSTR", 1u << 17);
    board.write("rcc.APB1RSTR", 0);
    board.write("usart2.CR1", kOn | kTransmitter);
    board.write("usart2.TDR", 'a');
    CHECK(board.unsupported("sends without a bit rate (BRR is 0)"));
  }
  SUBCASE("not after a write that counts") {
    board.write("usart2.CR1", 0);
    board.write("usart2.BRR", 160);
    board.write("usart2.BRR", 0);
    board.write("usart2.CR1", kOn | kTransmitter);
    board.write("usart2.TDR", 'a');
    CHECK(board.unsupported("sends without a bit rate (BRR is 0)"));
  }
}

TEST_CASE("stm32 usart v2: allow_brr_while_enabled has BRR change while the USART is on") {
  const Params allowed{{"allow_brr_while_enabled", true}};
  NewerParts before(allowed), after(allowed);
  before.write("usart2.CR1", kOn);
  before.write("usart2.BRR", 160);  // 100 us a byte
  before.set("usart2.CR1", kTransmitter);
  before.write("usart2.TDR", 'a');
  before.write("usart2.TDR", 'b');
  before.run_us(50);
  before.write("usart2.BRR", 320);  // 'a' keeps its time, 'b' takes 200 us
  CHECK(before.read("usart2.BRR") == 320);

  bool restored = false;
  SUBCASE("") {}
  SUBCASE("restored") { restored = true; }
  if (restored) after.system().restore(before.system().save());
  NewerParts& board = restored ? after : before;
  CHECK(board.wait("usart2.ISR", kComplete, kComplete) == doctest::Approx(250'000).epsilon(0.01));
  CHECK(board.sent("usart2").back().frame == Frame{'b'});
  CHECK(board.sent("usart2").back().at == before.sent("usart2").front().at + 100'000);
  board.write("usart2.BRR", 80);
  CHECK(board.read("usart2.BRR") == 80);
  CHECK(board.warnings() == 0);

  board.write("usart2.CR2", 1u << 19);  // the rest of the configuration still can't
  CHECK(board.read("usart2.CR2") == 0);
  CHECK(board.warnings("CR2's configuration is written while the USART is on") == 1);

  board.write("rcc.APB1RSTR", 1u << 17);
  board.write("rcc.APB1RSTR", 0);
  CHECK(board.read("usart2.BRR") == 0);
  board.write("usart2.CR1", kOn);
  board.write("usart2.BRR", 160);  // the board's choice outlives a reset
  CHECK(board.read("usart2.BRR") == 160);
}

TEST_CASE("stm32 usart v2: allow_brr_while_enabled is for one USART of the board") {
  TestBoard board("nucleo_g474re", [](BoardSpec& b) { part_of(b, "usart3").params["allow_brr_while_enabled"] = true; });
  board.clock({"usart2", "usart3"});
  for (const std::string usart : {"usart2", "usart3"}) {
    board.write(usart + ".CR1", kOn);
    board.write(usart + ".BRR", 160);
  }
  CHECK(board.read("usart2.BRR") == 0);
  CHECK(board.read("usart3.BRR") == 160);
}

TEST_CASE("stm32 usart v2: a break is sent after the byte on the line and before those that wait, and LIN mode makes it longer") {
  constexpr uint32_t kBreakWanted = 1u << 18, kSendBreak = 1u << 1, kLin = 1u << 14;
  struct Case {
    uint32_t control1, control2;
    unsigned low;  // bits
  };
  for (const auto& [control1, control2, low] : {Case{0, 0, 10}, Case{1u << 12 | 1u << 10, 0, 11}, Case{1u << 28, 0, 9}, Case{0, kLin, 13}}) {
    CAPTURE(control1);
    CAPTURE(control2);
    NewerParts board;
    board.write("usart2.BRR", 160);  // 10 us a bit
    board.write("usart2.CR2", control2);
    board.write("usart2.CR1", kOn | kTransmitter | control1);
    board.write("usart2.TDR", 0x11);
    board.write("usart2.TDR", 0x22);
    board.write("usart2.RQR", kSendBreak);
    CHECK((board.read("usart2.ISR") & (kBreakWanted | kComplete)) == kBreakWanted);
    board.run_ms(1);
    CHECK((board.read("usart2.ISR") & (kBreakWanted | kComplete)) == kComplete);
    const std::vector<TestBoard::Sent>& sent = board.sent("usart2");
    REQUIRE(sent.size() == 3);
    CHECK(sent[0].frame == Frame{0x11});
    CHECK(sent[1].frame == Frame{0});
    CHECK(board.sent_flags("usart2")[1] == (COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(low)));
    CHECK(sent[2].frame == Frame{0x22});
    CHECK(sent[2].at - sent[1].at == 10'000 * (low + 2));  // with two high bits
  }

  // A saved state in the middle of a break has it end when it would have, for the one who sends it too.
  for (const bool restored : {false, true}) {
    CAPTURE(restored);
    NewerParts before({{"loopback", true}}), after({{"loopback", true}});
    before.write("usart2.BRR", 160);
    before.write("usart2.CR1", kOn | kTransmitter | kReceiver);
    before.write("usart2.RQR", kSendBreak);
    before.run_us(50);
    if (restored) after.system().restore(before.system().save());
    NewerParts& board = restored ? after : before;
    CHECK(board.wait("usart2.ISR", kBreakWanted, 0) == doctest::Approx(70'000).epsilon(0.02));
    CHECK((board.read("usart2.ISR") & (kReceived | 1u << 1)) == (kReceived | 1u << 1));  // FE
  }

  // A break that is asked for while the transmitter is off waits for it.
  NewerParts board;
  board.write("usart2.BRR", 160);
  board.write("usart2.CR1", kOn);
  board.write("usart2.RQR", kSendBreak);
  board.run_ms(1);
  CHECK(board.sent("usart2").empty());
  board.set("usart2.CR1", kTransmitter);
  CHECK(board.sent("usart2").size() == 1);
}

TEST_CASE("stm32 usart v2: what the line says about a byte comes with it, and LIN mode detects long breaks") {
  constexpr uint32_t kFraming = 1u << 1, kNoise = 1u << 2, kLinBreak = 1u << 8, kShown = 0x12F;
  NewerParts board;
  board.write("usart2.BRR", 160);
  const auto receives = [&](uint8_t byte, uint32_t flags) {
    board.receive("usart2", {byte}, flags);
    if ((flags & COSTAR_UART_BREAK) != 0) board.run_us(115);  // it is over
    const uint32_t shown = board.read("usart2.ISR") & kShown;
    if ((shown & kReceived) != 0) CHECK(board.read("usart2.RDR") == byte);
    board.write("usart2.ICR", kShown & ~kReceived);
    board.run_ms(1);
    return shown;
  };
  constexpr uint32_t kBreak10 = COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(10), kBreak11 = COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(11);
  board.write("usart2.CR1", kOn | kReceiver);
  CHECK(receives(0x41, COSTAR_UART_FRAMING) == (kReceived | kFraming));
  CHECK(receives(0x42, COSTAR_UART_NOISE) == (kReceived | kNoise));
  CHECK(receives(0x43, COSTAR_UART_PARITY) == kReceived);  // it has no parity to compare
  CHECK(receives(0x44, COSTAR_UART_OVERRUN) == kOverrun);
  CHECK(receives(0, kBreak11) == (kReceived | kFraming));

  board.write("usart2.CR1", 0);
  board.write("usart2.CR2", 1u << 14 | 1u << 6);  // LINEN, LBDIE
  board.write("usart2.CR1", kOn | kReceiver);
  CHECK(receives(0, kBreak10) == (kReceived | kFraming | kLinBreak));
  board.receive("usart2", {0}, COSTAR_UART_BREAK);  // of a length that nobody knows
  board.run_us(105);
  CHECK(board.irq(38));
  CHECK(board.read("usart2.RDR") == 0);
  board.write("usart2.ICR", kLinBreak);
  CHECK_FALSE(board.irq(38));
  board.write("usart2.ICR", kFraming);
  board.run_ms(1);

  board.write("usart2.CR1", 0);
  board.write("usart2.CR2", 1u << 14 | 1u << 5);  // LBDL
  board.write("usart2.CR1", kOn | kReceiver);
  CHECK(receives(0, kBreak10) == (kReceived | kFraming));
  CHECK(receives(0, kBreak11) == (kReceived | kFraming | kLinBreak));
}

TEST_CASE("stm32 usart v2: sends and receives by DMA") {
  NewerParts board;
  board.clock({"dma1"});
  board.write("usart2.BRR", 160);
  for (uint32_t i = 0; i < 4; ++i) board.write(0x2000'0000 + i, 'A' + i, 1);
  board.write("dma1.S6PAR", board.address("usart2.TDR"));
  board.write("dma1.S6M0AR", 0x2000'0000);
  board.write("dma1.S6NDTR", 4);
  board.write("dma1.S6CR", 4u << 25 | 1u << 10 | 1u << 6 | 1);
  board.write("dma1.S5PAR", board.address("usart2.RDR"));
  board.write("dma1.S5M0AR", 0x2000'0100);
  board.write("dma1.S5NDTR", 3);
  board.write("dma1.S5CR", 4u << 25 | 1u << 10 | 1);
  board.write("usart2.CR3", 1u << 6 | 1u << 7);
  board.write("usart2.CR1", kOn | kReceiver | kTransmitter);
  board.receive("usart2", {7, 8, 9});
  board.run_us(500);
  CHECK(board.bytes("usart2") == Frame{'A', 'B', 'C', 'D'});
  CHECK((board.read(0x2000'0100) << 8 == 0x0908'0700));
}

// ── I2C ───────────────────────────────────────────────────────────────

namespace {

// ISR of the I2C
constexpr uint32_t kWantsByte = 1u << 1, kGotByte = 1u << 2, kAddressed = 1u << 3, kNacked = 1u << 4, kStopped = 1u << 5,
                   kDone = 1u << 6, kReload = 1u << 7, kBusy = 1u << 15;
// CR2
constexpr uint32_t kRead = 1u << 10, kStart = 1u << 13, kStop = 1u << 14, kReloads = 1u << 24, kAutoEnd = 1u << 25;

constexpr uint32_t bytes(uint32_t count) { return count << 16; }

void start_i2c(TestBoard& board, uint32_t control = 0) {
  board.write("i2c1.TIMINGR", 3u << 28 | 0x0F << 8 | 0x13);  // 100 kHz from 16 MHz
  board.write("i2c1.CR1", 1 | control);
}

}  // namespace

TEST_CASE("stm32 i2c v2: write a register address and data, then read back") {
  NewerParts board;
  I2cPart part;
  board.answer("i2c1", std::ref(part));
  start_i2c(board);
  board.write("i2c1.CR2", 0x50 << 1 | bytes(2) | kStart);
  CHECK((board.read("i2c1.ISR") & kBusy) != 0);
  // A start and the address: 10 bits of 4 x 36 + 5 clocks.
  CHECK(board.wait("i2c1.ISR", kWantsByte, kWantsByte, 1000) == doctest::Approx(93'125).epsilon(0.01));
  board.write("i2c1.TXDR", 2);
  board.wait("i2c1.ISR", kWantsByte, kWantsByte, 1000);
  board.write("i2c1.TXDR", 0xAA);
  board.wait("i2c1.ISR", kDone, kDone, 1000);
  CHECK((board.read("i2c1.ISR") & kWantsByte) == 0);

  board.write("i2c1.CR2", 0x50 << 1 | bytes(1) | kStart | kAutoEnd);
  CHECK((board.read("i2c1.ISR") & kDone) == 0);
  board.wait("i2c1.ISR", kWantsByte, kWantsByte, 1000);
  board.write("i2c1.TXDR", 2);
  board.wait("i2c1.ISR", kStopped, kStopped, 1000);
  board.write("i2c1.ICR", kStopped);

  board.write("i2c1.CR2", 0x50 << 1 | bytes(3) | kStart | kRead | kAutoEnd);
  board.wait("i2c1.ISR", kGotByte, kGotByte, 1000);
  board.run_ms(1);  // the clock stands still until RXDR is read
  CHECK((board.read("i2c1.ISR") & (kGotByte | kStopped)) == kGotByte);
  CHECK(board.read("i2c1.RXDR") == 0xAA);
  CHECK(board.read("i2c1.RXDR") == 4);
  board.wait("i2c1.ISR", kStopped, kStopped, 1000);
  CHECK(board.read("i2c1.RXDR") == 5);
  CHECK((board.read("i2c1.ISR") & kBusy) == 0);
  CHECK(part.memory[2] == 0xAA);
  CHECK(part.log == std::vector<std::string>{"start w", "start w", "stop", "start r", "stop"});
}

TEST_CASE("stm32 i2c v2: more than NBYTES holds, by RELOAD") {
  NewerParts board;
  I2cPart part;
  board.answer("i2c1", std::ref(part));
  start_i2c(board, 1u << 6);  // TCIE
  board.write("i2c1.CR2", 0x50 << 1 | bytes(1) | kStart | kReloads);
  board.wait("i2c1.ISR", kWantsByte, kWantsByte, 1000);
  board.write("i2c1.TXDR", 0);
  board.wait("i2c1.ISR", kReload, kReload, 1000);
  CHECK(board.irq(31));
  CHECK((board.read("i2c1.ISR") & kWantsByte) == 0);
  board.write("i2c1.CR2", 0x50 << 1 | bytes(1) | kAutoEnd);
  CHECK_FALSE(board.irq(31));
  board.wait("i2c1.ISR", kWantsByte, kWantsByte, 1000);
  board.write("i2c1.TXDR", 0x77);
  board.wait("i2c1.ISR", kStopped, kStopped, 1000);
  CHECK(part.memory[0] == 0x77);
  CHECK(part.log == std::vector<std::string>{"start w", "stop"});
}

TEST_CASE("stm32 i2c v2: nobody at the address: NACKF, and a stop by itself") {
  NewerParts board;
  I2cPart part;
  board.answer("i2c1", std::ref(part));
  start_i2c(board, kNacked);  // NACKIE
  board.write("i2c1.CR2", 0x40 << 1 | bytes(1) | kStart);
  board.wait("i2c1.ISR", kStopped, kStopped, 1000);
  CHECK((board.read("i2c1.ISR") & (kNacked | kWantsByte | kBusy)) == kNacked);
  CHECK((board.read("i2c1.CR2") & (kStart | kStop)) == 0);
  CHECK(board.irq(31));
  board.write("i2c1.ICR", kNacked | kStopped);
  CHECK_FALSE(board.irq(31));
}

TEST_CASE("stm32 i2c v2: as a slave it is written to and read from") {
  NewerParts board;
  start_i2c(board);
  board.write("i2c1.OAR1", 1u << 15 | 0x30 << 1);
  board.receive("i2c1", {0x00, 0x30, 7, COSTAR_I2C_MSG_RESTART, 0, 2, 0x11, 0x22, COSTAR_I2C_MSG_READ | COSTAR_I2C_MSG_RESTART, 0, 2});
  CHECK((board.read("i2c1.ISR") & kAddressed) != 0);
  CHECK((board.read("i2c1.ISR") >> 16 == 0x30 << 1));  // ADDCODE; DIR: it is written to
  board.write("i2c1.ICR", kAddressed);
  board.wait("i2c1.ISR", kGotByte, kGotByte, 1000);
  CHECK(board.read("i2c1.RXDR") == 0x11);
  board.wait("i2c1.ISR", kGotByte, kGotByte, 1000);
  CHECK(board.read("i2c1.RXDR") == 0x22);
  board.wait("i2c1.ISR", kAddressed, kAddressed, 1000);
  CHECK((board.read("i2c1.ISR") >> 16 & 1) == 1);
  board.write("i2c1.ICR", kAddressed);
  for (const uint32_t byte : {0x99, 0x88}) {
    board.wait("i2c1.ISR", kWantsByte, kWantsByte, 1000);
    board.write("i2c1.TXDR", byte);
  }
  board.wait("i2c1.ISR", kStopped, kStopped, 1000);
  CHECK((board.read("i2c1.ISR") & kNacked) != 0);
  REQUIRE(board.sent("i2c1").size() == 1);
  CHECK(board.sent("i2c1")[0].frame == Frame{0x00, 0x30, 7, COSTAR_I2C_ACK, 0x99, 0x88});
}

TEST_CASE("stm32 i2c v2: a read from a 10-bit address matches twice, as the address is written first") {
  NewerParts board;
  start_i2c(board);
  board.write("i2c1.OAR1", 1u << 15 | 1u << 10 | 0x30F);
  board.receive("i2c1", {0x83, 0x0F, 7, COSTAR_I2C_MSG_READ | COSTAR_I2C_MSG_RESTART, 0, 1});
  CHECK((board.read("i2c1.ISR") & kAddressed) != 0);
  CHECK((board.read("i2c1.ISR") >> 16) == 0x7B << 1);  // DIR: written to
  board.write("i2c1.ICR", kAddressed);
  board.wait("i2c1.ISR", kAddressed, kAddressed, 1000);
  CHECK((board.read("i2c1.ISR") >> 16) == (0x7B << 1 | 1));
  board.write("i2c1.ICR", kAddressed);
  board.wait("i2c1.ISR", kWantsByte, kWantsByte, 1000);
  board.write("i2c1.TXDR", 0x99);
  board.wait("i2c1.ISR", kStopped, kStopped, 1000);
  REQUIRE(board.sent("i2c1").size() == 1);
  CHECK(board.sent("i2c1")[0].frame == Frame{0x83, 0x0F, 7, COSTAR_I2C_ACK, 0x99});
}

TEST_CASE("stm32 i2c v2: a master writes a whole 10-bit address before it reads, unless firmware has") {
  const auto starts = [](uint32_t header_only) {
    NewerParts board;
    start_i2c(board);
    board.write("i2c1.CR2", 0x30F | 1u << 11 | header_only | kRead | bytes(1) | kStart);
    REQUIRE(board.sent("i2c1").size() == 1);
    return (board.sent("i2c1")[0].frame.size() - COSTAR_I2C_REQUEST_HEADER) / COSTAR_I2C_MESSAGE_HEADER;
  };
  CHECK(starts(0) == 2);
  CHECK(starts(1u << 12) == 1);  // HEAD10R
}

TEST_CASE("stm32 i2c v2: a slave refuses a byte, and other addresses") {
  NewerParts board;
  start_i2c(board);
  board.write("i2c1.OAR2", 1u << 15 | 2u << 8 | 0x30 << 1);  // 0x30 to 0x33
  board.receive("i2c1", {0x00, 0x34, 1, 0, 0, 1, 0x11});
  CHECK(board.sent("i2c1").back().frame == Frame{0x00, 0x34, 1, COSTAR_I2C_NACK_ADDRESS});
  board.receive("i2c1", {0x00, 0x33, 2, 0, 0, 2, 0x11, 0x22});
  board.write("i2c1.ICR", kAddressed);
  board.write("i2c1.CR2", 1u << 15);
  board.run_ms(1);
  CHECK(board.sent("i2c1").back().frame == Frame{0x00, 0x33, 2, COSTAR_I2C_NACK_DATA});
  CHECK((board.read("i2c1.CR2") & 1u << 15) == 0);
}

// ── CRC ───────────────────────────────────────────────────────────────

namespace {

struct NewerCrc : TestBoard {
  NewerCrc() : TestBoard("nucleo_f429zi", [](BoardSpec& b) { part_of(b, "crc").type = "stm32-crc-v2"; }) { clock({"crc"}); }

  // The check value of a CRC: that of the characters 1 to 9.
  uint32_t of_digits() {
    for (const char digit : std::string("123456789")) write("crc.DR", static_cast<uint8_t>(digit), 1);
    return read("crc.DR");
  }
};

}  // namespace

TEST_CASE("stm32 crc v2: INIT starts a new calculation") {
  NewerCrc board;
  const uint32_t of_reset_value = board.of_digits();
  board.write("crc.INIT", 0x5ABE);
  CHECK(board.read("crc.DR") == 0x5ABE);
  board.write("crc.INIT", 0xFFFF'FFFF);
  CHECK(board.of_digits() == of_reset_value);
}

TEST_CASE("stm32 crc v2: the check values of well-known CRCs") {
  NewerCrc board;
  SUBCASE("CRC-32") {
    board.write("crc.CR", 1 | 1u << 5 | 1u << 7);
    CHECK(~board.of_digits() == 0xCBF4'3926);
  }
  SUBCASE("CRC-32/MPEG-2, as the older unit has it") { CHECK(board.of_digits() == 0x0376'E6E7); }
  SUBCASE("CRC-16/XMODEM") {
    board.write("crc.INIT", 0);
    board.write("crc.POL", 0x1021);
    board.write("crc.CR", 1 | 1u << 3);
    CHECK(board.of_digits() == 0x31C3);
  }
  SUBCASE("CRC-16/MODBUS") {
    board.write("crc.INIT", 0xFFFF);
    board.write("crc.POL", 0x8005);
    board.write("crc.CR", 1 | 1u << 3 | 1u << 5 | 1u << 7);
    CHECK(board.of_digits() == 0x4B37);
  }
  SUBCASE("CRC-8") {
    board.write("crc.INIT", 0);
    board.write("crc.POL", 0x07);
    board.write("crc.CR", 1 | 2u << 3);
    CHECK(board.of_digits() == 0xF4);
  }
  SUBCASE("CRC-7/MMC") {
    board.write("crc.INIT", 0);
    board.write("crc.POL", 0x09);
    board.write("crc.CR", 1 | 3u << 3);
    CHECK(board.of_digits() == 0x75);
  }
}

TEST_CASE("stm32 crc v2: words and halfwords go in with their high byte first") {
  NewerCrc board;
  board.write("crc.DR", 0x3132'3334);
  const uint32_t word = board.read("crc.DR");
  board.write("crc.CR", 1);
  board.write("crc.DR", 0x3132, 2);
  board.write("crc.DR", 0x3334, 2);
  CHECK(board.read("crc.DR") == word);
}

// ── Independent watchdog with a window ────────────────────────────────

TEST_CASE("stm32 iwdg: feeding it before its window opens resets the chip") {
  TestBoard board("nucleo_f429zi", [](BoardSpec& b) { part_of(b, "iwdg").params["window"] = true; });
  board.write("iwdg.KR", 0xCCCC);
  board.write("iwdg.KR", 0x5555);
  board.write("iwdg.PR", 1);     // LSI / 8 = 4 kHz
  board.write("iwdg.RLR", 40);   // 10 ms
  board.write("iwdg.WINR", 20);  // the last 5 ms of them; this feeds it too
  board.run_ms(6);
  board.write("iwdg.KR", 0xAAAA);
  board.run_ms(1);
  CHECK((board.read("iwdg.WINR") & 0xFFF) == 20);
  board.write("iwdg.KR", 0xAAAA);  // 4 ms too early
  board.run_ms(1);
  CHECK((board.read("iwdg.WINR") & 0xFFF) == 0xFFF);
  CHECK((board.read("rcc.CSR") & 1u << 29) != 0);  // IWDGRSTF
}

// ── Low-power timer ───────────────────────────────────────────────────

namespace {

// ISR, IER
constexpr uint32_t kCompareMatch = 1, kReloadMatch = 1u << 1, kStarted = 1u << 2, kCompareLoaded = 1u << 3, kReloadLoaded = 1u << 4;
constexpr uint32_t kSingle = 1u << 1, kContinuous = 1u << 2;

struct LowPowerTimer : TestBoard {
  // In the place of TIM7, at the 16 MHz of APB1.
  explicit LowPowerTimer(uint32_t cfgr = 0, uint32_t ier = 0)
      : TestBoard("nucleo_f429zi", [](BoardSpec& b) {
          part_of(b, "tim7").type = "stm32-lptim";
          part_of(b, "tim7").params = {{"clock", "apb1:5"}};
        }) {
    clock({"tim7"});
    write("tim7.CFGR", cfgr);
    write("tim7.IER", ier);
    write("tim7.CR", kOn);
  }

  void set_period(uint32_t reload, uint32_t compare) {
    write("tim7.ARR", reload);
    write("tim7.CMP", compare);
    wait("tim7.ISR", kReloadLoaded | kCompareLoaded, kReloadLoaded | kCompareLoaded, 10);
  }
};

}  // namespace

TEST_CASE("stm32 lptim: counts periods, with an interrupt for each") {
  LowPowerTimer board(4u << 9, kReloadMatch);  // 1 MHz
  board.set_period(999, 250);
  board.write("tim7.CR", kOn | kContinuous);
  board.run_us(100);
  CHECK(board.read("tim7.CNT") == 100);
  CHECK_FALSE(board.irq(55));
  board.run_us(800);
  CHECK((board.read("tim7.ISR") & (kCompareMatch | kReloadMatch)) == kCompareMatch);
  board.run_us(100);
  CHECK(board.irq(55));
  board.write("tim7.ICR", kReloadMatch);
  CHECK_FALSE(board.irq(55));
  board.run_us(100);
  CHECK(board.read("tim7.CNT") == 100);
  board.run_us(900);
  CHECK(board.irq(55));
  CHECK(board.output("tim7", 0) == 1'000'000);
  CHECK(board.output("tim7", 1) == 749'000);
}

TEST_CASE("stm32 lptim: a single period") {
  LowPowerTimer board(4u << 9, kReloadMatch);
  board.set_period(100, 50);
  board.write("tim7.CR", kOn | kSingle);
  board.run_ms(1);
  CHECK(board.irq_edges(55) == 1);
  board.write("tim7.ICR", kReloadMatch);
  board.run_ms(1);
  CHECK(board.irq_edges(55) == 1);
}

TEST_CASE("stm32 lptim: counts the edges of its input, and starts at one of ETR") {
  LowPowerTimer board(1u << 23 | 1u << 17);  // COUNTMODE; TRIGEN: rising
  board.set_period(3, 1);
  board.write("tim7.CR", kOn | kContinuous);
  board.input("tim7", 16, 1);
  CHECK(board.read("tim7.CNT") == 0);
  board.input("tim7", 20, 1);
  CHECK((board.read("tim7.ISR") & kStarted) != 0);
  for (int edge = 0; edge < 2; ++edge) {
    board.input("tim7", 16, 0);
    board.input("tim7", 16, 1);
  }
  CHECK(board.read("tim7.CNT") == 2);
  CHECK((board.read("tim7.ISR") & (kCompareMatch | kReloadMatch)) == kCompareMatch);
}

TEST_CASE("stm32 lptim: tells what firmware does in the wrong order") {
  LowPowerTimer board;
  board.write("tim7.CFGR", 1u << 9);
  CHECK(board.warnings("CFGR is written while the timer is enabled") == 1);
  CHECK(board.read("tim7.CFGR") == 0);
  board.write("tim7.CR", 0);
  board.write("tim7.ARR", 5);
  CHECK(board.warnings("ARR is written while the timer is off") == 1);
  board.write("tim7.CFGR", 1u << 24);
  CHECK(board.unsupported("encoder"));
}
