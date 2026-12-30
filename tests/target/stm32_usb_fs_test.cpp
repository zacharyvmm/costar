// The USB device controller with a packet memory, of the STM32WB55: driven by register
// accesses on one side and by packets (usb_packets.hpp) on the other.
#include <string>
#include <vector>

#include "costar.h"
#include "costar/usb_packets.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;
using usb::packet;
using usb::Pid;

namespace {

constexpr unsigned kAnyEvent = 20, kHighPriority = 19;
constexpr uint32_t kMemory = 0x4000'6C00;
// EPnR
constexpr uint32_t kCtrRx = 1u << 15, kDtogRx = 1u << 14, kRxValid = 3u << 12, kRxNak = 2u << 12, kRxStall = 1u << 12, kSetup = 1u << 11,
                   kControl = 1u << 9, kIso = 2u << 9, kKind = 1u << 8, kCtrTx = 1u << 7, kDtogTx = 1u << 6, kTxValid = 3u << 4,
                   kTxNak = 2u << 4, kTxStall = 1u << 4;
constexpr uint32_t kFlags = kCtrRx | kCtrTx;
// ISTR
constexpr uint32_t kCtr = 1u << 15, kWkup = 1u << 12, kSusp = 1u << 11, kReset = 1u << 10, kSof = 1u << 9, kEsof = 1u << 8, kDir = 1u << 4;

using Said = std::vector<Frame>;
using Bytes = std::vector<uint8_t>;
const Bytes kGetDevice{0x80, 6, 0, 1, 0, 0, 18, 0};

struct UsbBoard : TestBoard {
  UsbBoard() : TestBoard("nucleo_wb55rg") {
    medium = COSTAR_MEDIUM_USB;
    set("rcc.CRRCR", 1);  // HSI48
    wait("rcc.CRRCR", 2, 2);
    clock({"usb"});
  }
  // What the device answers to a packet, at once.
  Said tell(Frame frame) {
    sent("usb").clear();
    receive("usb", std::move(frame));
    return said();
  }
  Said said() {
    Said all;
    for (const Sent& s : std::exchange(sent("usb"), {})) all.push_back(s.frame);
    return all;
  }
  Said out(uint8_t endpoint, Pid toggle, const Bytes& data) { return tell(packet(Pid::Out, {0, endpoint, static_cast<uint8_t>(toggle)}, data)); }
  Said in(uint8_t endpoint) { return tell(packet(Pid::In, {0, endpoint})); }
  Said setup(const Bytes& request) { return tell(packet(Pid::Setup, {0, 0}, request)); }
  void acknowledge(uint8_t endpoint) { tell(packet(Pid::Ack, {0, static_cast<uint8_t>(endpoint | 0x80)})); }

  uint32_t half(uint32_t at) { return read(kMemory + at, 2); }
  void put(uint32_t at, uint32_t value) { write(kMemory + at, value, 2); }
  uint32_t flags() { return read("usb.ISTR", 2); }

  // Attached, reset by the host, and with endpoint 0 at address 0.
  void connect(uint32_t interrupts = 0) {
    write("usb.CNTR", 1);
    write("usb.CNTR", interrupts);
    write("usb.ISTR", 0);
    write("usb.BCDR", 0x8000);
    tell(packet(usb::Bus::Power));
    tell(packet(usb::Bus::Reset));
    run_ms(10);
    tell(packet(usb::Bus::Running, {0x34, 0x01}));
    write("usb.ISTR", 0);
    table(0, 0x40, 0x80);
    write("usb.EP0R", kFlags | kControl | kRxValid | kTxNak);
    write("usb.DADDR", 0x80);
  }
  void table(unsigned n, uint32_t send_from, uint32_t receive_at) {
    put(8 * n, send_from);
    put(8 * n + 2, 0);
    put(8 * n + 4, receive_at);
    put(8 * n + 6, 0x8400);  // 64 bytes
  }
};

const Said kAck0{packet(Pid::Ack, {0})};

}  // namespace

TEST_CASE("stm32 usb fs: reset values, its clock, and which bits hold") {
  TestBoard off("nucleo_wb55rg");
  off.write("usb.CNTR", 0);
  CHECK(off.warnings("with its clock off") == 1);

  UsbBoard board;
  CHECK(board.read("usb.CNTR") == 3);
  for (const char* reg : {"usb.EP0R", "usb.EP7R", "usb.ISTR", "usb.DADDR", "usb.BTABLE", "usb.LPMCSR", "usb.BCDR"}) CHECK(board.read(reg) == 0);
  // In reset the endpoints and the address are, too.
  board.write("usb.EP1R", kRxValid);
  board.write("usb.DADDR", 0x85);
  CHECK(board.read("usb.EP1R") == 0);
  CHECK(board.read("usb.DADDR") == 0);
  CHECK(board.warnings("FRES") == 1);

  board.write("usb.CNTR", 0);
  board.write("usb.BTABLE", 0xFFFF);
  CHECK(board.read("usb.BTABLE") == 0xFFF8);
  // CTR is cleared by 0 and can't be set, DTOG and STAT are inverted by 1, SETUP is read-only.
  board.write("usb.EP3R", 0xFFFF & ~kKind);
  CHECK(board.read("usb.EP3R") == (0x7E7F & ~kSetup & ~kKind));
  board.write("usb.EP3R", kFlags | kRxStall | kDtogTx | 3);
  CHECK(board.read("usb.EP3R") == (kDtogRx | kRxNak | kTxValid | 3));

  board.write(kMemory + 0x3FE, 0xBEEF, 2);
  CHECK(board.read(kMemory + 0x3FF, 1) == 0xBE);
  board.write("rcc.APB1RSTR1", 1u << 26);
  board.write("rcc.APB1RSTR1", 0);
  CHECK(board.read("usb.CNTR") == 3);
  CHECK(board.read("usb.EP3R") == 0);
  CHECK(board.half(0x3FE) == 0xBEEF);
}

TEST_CASE("stm32 usb fs: attaches, is reset, and counts frames") {
  UsbBoard board;
  board.write("usb.CNTR", 0);
  board.write("usb.BCDR", 0x8000);
  CHECK(board.said() == Said{packet(usb::Bus::Attached)});
  board.write("usb.BCDR", 0);
  CHECK(board.said() == Said{packet(usb::Bus::Detached)});

  board.connect(kReset | kSof);
  CHECK((board.read("usb.FNR") & 0xA7FF) == 0x8134);
  CHECK_FALSE(board.irq(kAnyEvent));
  board.run_us(999);
  CHECK_FALSE(board.irq(kAnyEvent));
  board.run_us(1);
  CHECK(board.irq(kAnyEvent));
  CHECK((board.flags() & kSof) != 0);
  CHECK((board.read("usb.FNR") & 0xA7FF) == 0xA135);  // locked
  board.write("usb.ISTR", ~kSof);
  CHECK_FALSE(board.irq(kAnyEvent));

  // A reset takes the endpoints and the address away.
  board.tell(packet(usb::Bus::Reset));
  CHECK(board.irq(kAnyEvent));
  CHECK((board.flags() & kReset) != 0);
  CHECK(board.read("usb.EP0R") == 0);
  CHECK(board.read("usb.DADDR") == 0);
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 usb fs: a control transfer, and an address") {
  UsbBoard board;
  board.connect(kCtr);
  CHECK(board.tell(packet(Pid::Setup, {5, 0}, kGetDevice)).empty());  // another address
  CHECK(board.setup(kGetDevice) == kAck0);
  CHECK(board.irq(kAnyEvent));
  CHECK_FALSE(board.irq(kHighPriority));
  CHECK((board.flags() & (kCtr | 0x1F)) == (kCtr | kDir));
  CHECK(board.read("usb.EP0R") == (kCtrRx | kDtogRx | kRxNak | kSetup | kControl | kDtogTx | kTxNak));
  CHECK((board.half(6) & 0x3FF) == 8);
  for (uint32_t i = 0; i < 8; i += 2) CHECK(board.half(0x80 + i) == (kGetDevice[i] | kGetDevice[i + 1] << 8));
  // Until firmware has seen it, another one gets no answer.
  CHECK(board.setup(kGetDevice).empty());
  board.write("usb.EP0R", kControl | kCtrTx);
  CHECK_FALSE(board.irq(kAnyEvent));

  CHECK(board.in(0) == Said{packet(Pid::Nak, {0x80})});
  board.put(0x40, 0x0201);
  board.put(0x42, 0xFF03);
  board.put(2, 3);
  board.write("usb.EP0R", kFlags | kControl | (kTxNak ^ kTxValid));
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {0x80})});
  const Said data{packet(Pid::Data1, {0x80}, Bytes{1, 2, 3})};
  CHECK(board.in(0) == data);
  CHECK(board.in(0) == data);  // the host missed it
  CHECK((board.read("usb.EP0R") & kCtrTx) == 0);
  board.acknowledge(0);
  CHECK((board.read("usb.EP0R") & (kFlags | kDtogTx | kTxValid)) == (kCtrTx | kTxNak));
  CHECK((board.flags() & (kCtr | 0x1F)) == kCtr);
  board.write("usb.EP0R", kControl | kKind | kCtrRx | (kRxNak ^ kRxValid));
  // With STATUS_OUT, only an empty packet is right.
  CHECK(board.out(0, Pid::Data1, {1}) == Said{packet(Pid::Stall, {0})});
  CHECK(board.out(0, Pid::Data1, {}) == kAck0);
  CHECK((board.read("usb.EP0R") & (kCtrRx | kSetup)) == kCtrRx);

  board.write("usb.DADDR", 0x89);
  CHECK(board.in(0).empty());
  CHECK(board.tell(packet(Pid::In, {9, 0})) == Said{packet(Pid::Nak, {0x80})});
  // A stall ends with the next request.
  board.write("usb.EP0R", kControl | kCtrTx | (kTxNak ^ kTxStall) | (kRxNak ^ kRxStall));
  CHECK(board.tell(packet(Pid::In, {9, 0})) == Said{packet(Pid::Stall, {0x80})});
  CHECK(board.tell(packet(Pid::Setup, {9, 0}, kGetDevice)) == kAck0);
  CHECK(board.tell(packet(Pid::In, {9, 0})) == Said{packet(Pid::Nak, {0x80})});
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 usb fs: bulk endpoints toggle, wait, and are found by their number") {
  UsbBoard board;
  board.connect(kCtr);
  CHECK(board.out(2, Pid::Data0, {1}).empty());  // not there yet
  board.table(5, 0x100, 0x140);
  board.write("usb.EP5R", kFlags | kRxValid | kTxNak | 2);
  const Said ack{packet(Pid::Ack, {2})}, nak{packet(Pid::Nak, {2})};
  CHECK(board.out(2, Pid::Data0, {7, 8, 9}) == ack);
  CHECK((board.flags() & 0x1F) == (kDir | 5));
  CHECK((board.half(8 * 5 + 6)) == (0x8400 | 3));
  CHECK(board.half(0x140) == 0x0807);
  CHECK(board.read(kMemory + 0x142, 1) == 9);
  CHECK(board.out(2, Pid::Data1, {1}) == nak);
  board.write("usb.EP5R", kCtrTx | (kRxNak ^ kRxValid) | 2);
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {2})});
  CHECK(board.out(2, Pid::Data0, {6}) == ack);  // again: not taken twice
  CHECK((board.read("usb.EP5R") & kCtrRx) == 0);
  CHECK(board.half(0x140) == 0x0807);
  // More than there is room for.
  CHECK(board.out(2, Pid::Data1, Bytes(65, 1)) == Said{packet(Pid::Stall, {2})});
  CHECK(board.out(2, Pid::Data1, Bytes(64, 1)) == ack);

  board.put(8 * 5 + 2, 64);
  board.write("usb.EP5R", kFlags | (kTxNak ^ kTxValid) | 2);
  Said said = board.in(2);
  REQUIRE(said.size() == 1);
  CHECK(said[0].size() == 2 + 64);
  CHECK(said[0][0] == static_cast<uint8_t>(Pid::Data0));
  board.acknowledge(2);
  board.acknowledge(2);  // once is enough
  CHECK((board.read("usb.EP5R") & (kCtrTx | kDtogTx | kTxValid)) == (kCtrTx | kDtogTx | kTxNak));
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 usb fs: isochronous transfers use two buffers and the other interrupt") {
  UsbBoard board;
  board.connect(kCtr);
  board.table(3, 0x100, 0x140);
  board.put(8 * 3 + 2, 0x8400);
  board.write("usb.EP3R", kFlags | kIso | kRxValid | 3);
  CHECK(board.out(3, Pid::Data0, {1, 2}).empty());
  CHECK(board.half(0x100) == 0x0201);
  CHECK((board.read("usb.EP3R") & (kCtrRx | kDtogRx | kRxValid)) == (kCtrRx | kDtogRx | kRxValid));
  CHECK(board.irq(kHighPriority));
  CHECK(board.out(3, Pid::Data0, {3, 4}).empty());
  CHECK(board.half(0x140) == 0x0403);
  board.write("usb.EP3R", kIso | 3);
  CHECK_FALSE(board.irq(kHighPriority));
}

TEST_CASE("stm32 usb fs: double-buffered bulk endpoints go by their buffers") {
  UsbBoard board;
  board.connect(kCtr);
  const Said ack{packet(Pid::Ack, {1})}, nak{packet(Pid::Nak, {1})};
  // Receiving: SW_BUF is DTOG_TX.  The controller has buffer 0, and firmware 1.
  board.table(1, 0x100, 0x140);
  board.put(8 * 1 + 2, 0x8400);
  board.write("usb.EP1R", kFlags | kKind | kRxValid | kDtogTx | 1);
  CHECK(board.out(1, Pid::Data0, {1, 2}) == ack);
  CHECK(board.irq(kHighPriority));
  CHECK(board.irq(kAnyEvent));
  CHECK(board.read("usb.EP1R") == (kCtrRx | kDtogRx | kRxValid | kKind | kDtogTx | 1));
  CHECK(board.half(0x100) == 0x0201);
  CHECK(board.half(8 * 1 + 2) == (0x8400 | 2));
  CHECK(board.out(1, Pid::Data1, {3, 4}) == nak);
  board.write("usb.EP1R", kKind | kDtogTx | 1);  // firmware takes buffer 0, and gives 1
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {1})});
  CHECK(board.out(1, Pid::Data0, {1, 2}) == ack);  // again: not taken twice
  CHECK((board.read("usb.EP1R") & kCtrRx) == 0);
  CHECK(board.out(1, Pid::Data1, {3, 4}) == ack);
  CHECK(board.half(0x140) == 0x0403);
  CHECK(board.half(0x100) == 0x0201);

  // Sending: SW_BUF is DTOG_RX.  Firmware fills buffer 0 and lets go of it.
  board.table(2, 0x180, 0x1C0);
  board.write("usb.EP2R", kFlags | kKind | kTxValid | 2);
  CHECK(board.in(2) == Said{packet(Pid::Nak, {0x82})});
  CHECK(board.read("usb.EP2R") == (kKind | kTxNak | 2));
  board.put(0x180, 0x0605);
  board.put(8 * 2 + 2, 2);
  board.write("usb.EP2R", kFlags | kKind | kDtogRx | 2);
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {0x82})});
  CHECK(board.in(2) == Said{packet(Pid::Data0, {0x82}, Bytes{5, 6})});
  board.acknowledge(2);
  CHECK(board.read("usb.EP2R") == (kDtogRx | kKind | kCtrTx | kDtogTx | kTxNak | 2));
  CHECK(board.in(2) == Said{packet(Pid::Nak, {0x82})});
  board.put(0x1C0, 0x07);
  board.put(8 * 2 + 6, 1);
  board.write("usb.EP2R", kCtrRx | kKind | kDtogRx | 2);
  CHECK(board.in(2) == Said{packet(Pid::Data1, {0x82}, Bytes{7})});
  // A stall counts as written.
  board.write("usb.EP2R", kFlags | kKind | (kTxNak ^ kTxStall) | 2);
  CHECK(board.in(2) == Said{packet(Pid::Stall, {0x82})});
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 usb fs: suspend, resume, and waking the host") {
  UsbBoard board;
  board.connect(kWkup | kSusp);
  board.tell(packet(usb::Bus::Suspended));
  board.run_us(1000);
  CHECK((board.flags() & kEsof) != 0);
  CHECK((board.read("usb.FNR") >> 11 & 3) == 1);
  board.run_us(1999);
  CHECK((board.flags() & kSusp) == 0);
  board.run_us(1);
  CHECK((board.flags() & kSusp) != 0);
  CHECK(board.irq(kAnyEvent));
  board.write("usb.CNTR", kWkup | kSusp | 0xC);  // FSUSP and LPMODE
  board.write("usb.ISTR", 0);
  SUBCASE("by the host, also without a clock") {
    board.said();
    board.stop_clock("usb");
    CHECK(board.said().empty());  // the pull-up stays
    CHECK(board.in(0).empty());
    board.tell(packet(usb::Bus::Resuming));
    CHECK(board.irq(kAnyEvent));
    board.clock({"usb"});
    CHECK((board.flags() & kWkup) != 0);
    CHECK((board.read("usb.CNTR") & 0xC) == 8);
    CHECK((board.read("usb.FNR") >> 14 & 3) == 1);
    board.write("usb.CNTR", kWkup | kSusp);
    board.tell(packet(usb::Bus::Resumed, {0, 1}));
    CHECK((board.read("usb.FNR") >> 14 & 3) == 2);
    CHECK(board.in(0) == Said{packet(Pid::Nak, {0x80})});
  }
  SUBCASE("by the device") {
    board.said();
    board.write("usb.CNTR", kWkup | kSusp | 0x18);
    CHECK(board.said() == Said{packet(usb::Bus::WakeUp)});
  }
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32 usb fs: it needs 48 MHz") {
  UsbBoard board;
  board.connect();
  board.clear("rcc.CRRCR", 1);
  CHECK(board.in(0).empty());
  board.set("rcc.CRRCR", 1);
  board.wait("rcc.CRRCR", 2, 2);
  CHECK(board.in(0) == Said{packet(Pid::Nak, {0x80})});
}

TEST_CASE("stm32 usb fs: words in the packet memory work, with a warning") {
  UsbBoard board;
  board.write(kMemory + 8, 0x4433'2211);
  CHECK(board.half(8) == 0x2211);
  CHECK(board.half(10) == 0x4433);
  CHECK(board.read(kMemory + 8) == 0x4433'2211);
  CHECK(board.warnings("by a word") == 1);
}
