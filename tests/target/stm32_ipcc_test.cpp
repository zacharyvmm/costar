// The STM32WB55's mailbox flags, with the second core absent.
#include "stm32_board.hpp"

using namespace costar::target;

namespace {

constexpr unsigned kOccupiedIrq = 44, kFreeIrq = 45;
constexpr uint32_t kReceive = 1, kSend = 1u << 16;  // the halves of CR, MR and SCR

struct IpccBoard : TestBoard {
  IpccBoard() : TestBoard("nucleo_wb55rg") { clock({"ipcc"}); }
};

}  // namespace

TEST_CASE("stm32wb ipcc: reset values, and which bits hold") {
  IpccBoard board;
  for (const char* core : {"1", "2"}) {
    CAPTURE(core);
    const std::string c = std::string("ipcc.C") + core;
    CHECK(board.read(c + "CR") == 0);
    CHECK(board.read(c + "MR") == 0xFFFF'FFFF);
    CHECK(board.read(c + "SCR") == 0);
    board.write(c + "CR", 0xFFFF'FFFF);
    CHECK(board.read(c + "CR") == 0x0001'0001);
    board.write(c + "MR", 0);
    CHECK(board.read(c + "MR") == 0xFFC0'FFC0);  // reserved bits stay at their reset value
  }
  // The flags change only through SCR.
  for (const char* flags : {"ipcc.C1TOC2SR", "ipcc.C2TOC1SR"}) {
    board.write(flags, 0xFFFF'FFFF);
    CHECK(board.read(flags) == 0);
  }
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32wb ipcc: it needs its clock, and RCC resets it") {
  TestBoard board("nucleo_wb55rg");
  board.write("ipcc.C1SCR", kSend);
  CHECK(board.read("ipcc.C1MR") == 0);
  CHECK(board.warnings("clock off") == 2);
  board.set("rcc.AHB3ENR", 1u << 20);
  CHECK(board.read("ipcc.C1TOC2SR") == 0);

  board.write("ipcc.C1MR", 0);
  board.write("ipcc.C1CR", kSend);
  board.write("ipcc.C1SCR", kSend);
  CHECK(board.irq(kFreeIrq));
  board.write("rcc.AHB3RSTR", 1u << 20);
  board.write("rcc.AHB3RSTR", 0);
  CHECK_FALSE(board.irq(kFreeIrq));
  CHECK(board.read("ipcc.C1CR") == 0);
  CHECK(board.read("ipcc.C1MR") == 0xFFFF'FFFF);
  CHECK(board.read("ipcc.C1TOC2SR") == 0);
}

TEST_CASE("stm32wb ipcc: a channel that nobody answers stays occupied") {
  IpccBoard board;
  board.write("ipcc.C1MR", ~(kSend << 1));  // channel 2
  board.write("ipcc.C1CR", kReceive | kSend);
  CHECK(board.irq(kFreeIrq));  // level: it is free already
  board.write("ipcc.C1SCR", kSend << 1);
  CHECK_FALSE(board.irq(kFreeIrq));
  CHECK(board.read("ipcc.C1SCR") == 0);
  board.run_ms(1000);
  CHECK(board.read("ipcc.C1TOC2SR") == 1u << 1);
  CHECK(board.read("ipcc.C2TOC1SR") == 0);
  CHECK_FALSE(board.irq(kFreeIrq));
  CHECK_FALSE(board.irq(kOccupiedIrq));
  // The sender can't take it back: its clear bits are for what it receives.
  board.write("ipcc.C1SCR", kReceive << 1);
  CHECK(board.read("ipcc.C1TOC2SR") == 1u << 1);
}

TEST_CASE("stm32wb ipcc: the flags of the 6 channels each way are separate") {
  IpccBoard board;
  board.write("ipcc.C1SCR", 0xFFFF'0000);
  board.write("ipcc.C2SCR", 0xFFFF'0000);
  CHECK(board.read("ipcc.C1TOC2SR") == 0x3F);
  CHECK(board.read("ipcc.C2TOC1SR") == 0x3F);
  board.write("ipcc.C1SCR", 1u << 5);
  board.write("ipcc.C2SCR", 1u << 0);
  CHECK(board.read("ipcc.C1TOC2SR") == 0x3E);
  CHECK(board.read("ipcc.C2TOC1SR") == 0x1F);
  // Bytes and halfwords: what isn't written neither sets nor clears.
  board.write(board.address("ipcc.C1SCR") + 2, 1, 1);
  CHECK(board.read("ipcc.C1TOC2SR") == 0x3F);
  CHECK(board.read("ipcc.C2TOC1SR") == 0x1F);
  board.write("ipcc.C1SCR", 0x1F, 2);
  CHECK(board.read("ipcc.C1TOC2SR") == 0x3F);
  CHECK(board.read("ipcc.C2TOC1SR") == 0);
}

TEST_CASE("stm32wb ipcc: interrupts follow the flags, enables and masks") {
  IpccBoard board;
  for (unsigned channel = 0; channel < 6; ++channel) {
    CAPTURE(channel);
    const uint32_t receive = kReceive << channel, send = kSend << channel;
    board.write("ipcc.C1CR", 0);
    board.write("ipcc.C1MR", ~(receive | send));
    board.write("ipcc.C2SCR", send);
    CHECK_FALSE(board.irq(kOccupiedIrq));
    CHECK_FALSE(board.irq(kFreeIrq));
    board.write("ipcc.C1CR", kReceive);
    CHECK(board.irq(kOccupiedIrq));
    CHECK_FALSE(board.irq(kFreeIrq));
    board.write("ipcc.C1CR", kReceive | kSend);
    CHECK(board.irq(kFreeIrq));
    board.write("ipcc.C1MR", ~send);
    CHECK_FALSE(board.irq(kOccupiedIrq));
    board.write("ipcc.C1MR", ~receive);
    CHECK(board.irq(kOccupiedIrq));
    CHECK_FALSE(board.irq(kFreeIrq));
    board.write("ipcc.C1SCR", receive);
    CHECK_FALSE(board.irq(kOccupiedIrq));
  }
}

TEST_CASE("stm32wb ipcc: the second core's enables and masks don't interrupt the first") {
  IpccBoard board;
  board.write("ipcc.C2MR", 0);
  board.write("ipcc.C2CR", kReceive | kSend);
  board.write("ipcc.C1SCR", kSend);
  CHECK_FALSE(board.irq(kOccupiedIrq));
  CHECK_FALSE(board.irq(kFreeIrq));
}
