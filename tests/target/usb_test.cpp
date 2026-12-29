// The USB device controllers, driven by register accesses on one side and by
// packets (usb_packets.hpp) on the other.

#include <doctest/doctest.h>

#include <string>
#include <vector>

#include "costar.h"
#include "costar/usb_packets.hpp"
#include "nrf_board.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;
using usb::packet;
using usb::Pid;

namespace {

template <class Board>
struct UsbBench : Board {
  const std::string device;
  template <class... Args>
  explicit UsbBench(std::string name, Args&&... args) : Board(std::forward<Args>(args)...), device(std::move(name)) {
    this->medium = COSTAR_MEDIUM_USB;
  }
  // What the device answers to a packet, at once.
  std::vector<Frame> tell(Frame frame) {
    this->sent(device).clear();
    this->receive(device, std::move(frame));
    return said();
  }
  std::vector<Frame> said() {
    std::vector<Frame> all;
    for (const TestBoard::Sent& s : std::exchange(this->sent(device), {})) all.push_back(s.frame);
    return all;
  }
  void connect() {
    tell(packet(usb::Bus::Power));
    tell(packet(usb::Bus::Reset));
    this->run_ms(10);
    tell(packet(usb::Bus::Running, {0x34, 0x01}));
  }
};

using Said = std::vector<Frame>;
const std::vector<uint8_t> kGetDevice{0x80, 6, 0, 1, 0, 0, 18, 0};
const std::vector<uint8_t> kPut65{0x40, 1, 0, 0, 0, 0, 65, 0};
const std::vector<uint8_t> kSetAddress{0, 5, 9, 0, 0, 0, 0, 0};
const Said kAck{packet(Pid::Ack, {0})};

struct Stm32Usb : UsbBench<TestBoard> {
  static constexpr uint32_t kFifo = 0x5000'1000;
  explicit Stm32Usb(const std::string& board = "stm32f4_disco") : UsbBench("usb_otg_fs", board) {
    clock({"usb_otg_fs"});
    write("usb_otg_fs.GRSTCTL", 1);
    write("usb_otg_fs.GUSBCFG", 1u << 30 | 1u << 6);
    write("usb_otg_fs.GCCFG", 1u << 16 | 1u << 21);
    write("usb_otg_fs.GRXFSIZ", 128);
    write("usb_otg_fs.DIEPTXF0", 64u << 16 | 128);
    write("usb_otg_fs.DIEPTXF1", 64u << 16 | 192);
    write("usb_otg_fs.GINTMSK", 1u << 3 | 1u << 4 | 1u << 11 | 1u << 12 | 1u << 13 | 1u << 18 | 1u << 19 | 1u << 31);
    write("usb_otg_fs.DAINTMSK", 0x3'0003);
    write("usb_otg_fs.DIEPMSK", 1);
    write("usb_otg_fs.DOEPMSK", 9);
    write("usb_otg_fs.GAHBCFG", 1);
  }
  // Take a setup packet from the FIFO, as drivers do, and hear that it was the last
  // when the host begins with the next stage.
  void take_setup(const std::vector<uint8_t>& expected) {
    take_setup_data(expected);
    CHECK((read("usb_otg_fs.GINTSTS") & 1u << 4) == 0);
    const bool writes = (expected[0] & 0x80) == 0 && (expected[6] | expected[7]) != 0;
    if (writes) {
      CHECK(tell(usb::packet(Pid::Out, {0, 0, static_cast<uint8_t>(Pid::Data1)}, std::vector<uint8_t>{0})) == Said{usb::packet(Pid::Nak, {0})});
    } else {
      CHECK(tell(usb::packet(Pid::In, {0, 0})) == Said{usb::packet(Pid::Nak, {0x80})});
    }
    CHECK((read("usb_otg_fs.DOEPINT0") & 8) == 0);
    CHECK((read("usb_otg_fs.GRXSTSP") >> 17 & 0xF) == 4);
    CHECK((read("usb_otg_fs.DOEPINT0") & 8) != 0);
    write("usb_otg_fs.DOEPINT0", 8);
  }
  void take_setup_data(const std::vector<uint8_t>& expected) {
    CHECK((read("usb_otg_fs.GRXSTSP") >> 17 & 0xF) == 6);
    const uint32_t first = read(kFifo), second = read(kFifo);
    for (unsigned i = 0; i < 4; ++i) {
      CHECK((first >> 8 * i & 0xFF) == expected[i]);
      CHECK((second >> 8 * i & 0xFF) == expected[4 + i]);
    }
  }
};

struct NrfUsb : UsbBench<NrfBoard> {
  NrfUsb() : UsbBench("usbd") {
    write("usbd.INTENSET", 0x1FF'FFFF);
    write("usbd.ENABLE", 1);
  }
  void send_in(unsigned n, uint32_t address, uint32_t size) {
    write("usbd.EPIN.PTR[" + std::to_string(n) + "]", address);
    write("usbd.EPIN.MAXCNT[" + std::to_string(n) + "]", size);
    task("usbd.TASKS_STARTEPIN[" + std::to_string(n) + "]");
    run_us(10);
  }
};

}  // namespace

TEST_CASE("usb otg: attaches, is reset, and counts frames") {
  Stm32Usb board;
  CHECK(board.said() == Said{packet(usb::Bus::Attached)});
  board.set("usb_otg_fs.DCTL", 2);
  CHECK(board.said() == Said{packet(usb::Bus::Detached)});
  board.clear("usb_otg_fs.DCTL", 2);
  board.write("usb_otg_fs.GINTSTS", ~0u);
  board.connect();
  CHECK((board.read("usb_otg_fs.GINTSTS") >> 12 & 3) == 3);  // a reset, and its end
  CHECK(board.irq(67));
  CHECK(board.read("usb_otg_fs.DSTS") == (0x134u << 8 | 3 << 1));
  board.write("usb_otg_fs.GINTSTS", ~0u);
  CHECK(!board.irq(67));
  board.run_us(999);
  CHECK(!board.irq(67));
  board.run_us(1);
  CHECK(board.irq(67));  // the start of a frame
  board.write("usb_otg_fs.GINTSTS", 8);
  CHECK((board.read("usb_otg_fs.DSTS") >> 8 & 0x3FFF) == 0x135);
  board.tell(packet(usb::Bus::Suspended));
  board.run_us(2999);
  CHECK((board.read("usb_otg_fs.GINTSTS") & 1u << 11) == 0);
  board.run_us(1);
  CHECK((board.read("usb_otg_fs.GINTSTS") & 1u << 11) != 0);
  CHECK((board.read("usb_otg_fs.DSTS") & 1) == 1);
  board.set("usb_otg_fs.DCTL", 1);
  CHECK(board.said() == Said{packet(usb::Bus::WakeUp)});
  board.tell(packet(usb::Bus::Resuming));
  CHECK((board.read("usb_otg_fs.GINTSTS") & 1u << 31) != 0);
  CHECK(board.warnings() == 0);
}

TEST_CASE("usb otg: without its clock it is off the bus, and hears of nothing but VBUS") {
  Stm32Usb board;
  board.connect();
  board.write("usb_otg_fs.GINTSTS", ~0u);
  board.said();
  board.stop_clock("usb_otg_fs");
  CHECK(board.said() == Said{packet(usb::Bus::Detached)});
  CHECK(board.tell(packet(usb::Bus::Reset)).empty());
  CHECK(board.tell(packet(usb::Bus::Running, {0x35, 0x01})).empty());
  CHECK(board.tell(packet(Pid::Setup, {0, 0}, kGetDevice)).empty());
  board.run_ms(5);
  board.tell(packet(usb::Bus::Suspended));
  board.run_ms(5);
  CHECK_FALSE(board.irq(67));
  board.clock({"usb_otg_fs"});
  CHECK(board.said() == Said{packet(usb::Bus::Attached)});
  CHECK((board.read("usb_otg_fs.GINTSTS") & (1u << 3 | 1u << 11 | 1u << 12 | 1u << 13)) == 0);
  CHECK((board.read("usb_otg_fs.GRXSTSR")) == 0);
  board.run_ms(5);
  CHECK_FALSE(board.irq(67));
  board.connect();
  CHECK((board.read("usb_otg_fs.GINTSTS") >> 12 & 3) == 3);

  // With VBUS sensing, the cable is pulled out and in again while the clock is off.
  board.write("usb_otg_fs.GCCFG", 1u << 16 | 1u << 19);  // VBUSBSEN
  board.said();
  board.stop_clock("usb_otg_fs");
  board.tell(packet(usb::Bus::NoPower));
  CHECK(board.tell(packet(usb::Bus::Power)).empty());
  board.clock({"usb_otg_fs"});
  CHECK(board.said() == Said{packet(usb::Bus::Attached)});
  board.stop_clock("usb_otg_fs");
  board.tell(packet(usb::Bus::NoPower));
  board.clock({"usb_otg_fs"});
  CHECK(board.said().empty());
  CHECK((board.read("usb_otg_fs.GOTGINT") & 4) != 0);  // SEDET
}

TEST_CASE("usb otg: control transfers") {
  Stm32Usb board;
  board.connect();
  CHECK(board.tell(packet(Pid::Setup, {5, 0}, kGetDevice)).empty());  // another address
  CHECK(board.tell(packet(Pid::Setup, {0, 0}, kGetDevice)) == kAck);
  board.take_setup(kGetDevice);
  CHECK(board.tell(packet(Pid::In, {0, 0})) == Said{packet(Pid::Nak, {0x80})});
  board.write("usb_otg_fs.DIEPTSIZ0", 1u << 19 | 5);
  board.write("usb_otg_fs.DIEPCTL0", 1u << 31 | 1u << 26);
  CHECK(board.said().empty());  // nothing in the FIFO yet
  board.write(Stm32Usb::kFifo, 0x0403'0201);
  board.write(Stm32Usb::kFifo, 0xFFFF'FF05);
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {0x80})});
  const Said data{packet(Pid::Data1, {0x80}, std::vector<uint8_t>{1, 2, 3, 4, 5})};
  CHECK(board.tell(packet(Pid::In, {0, 0})) == data);
  CHECK(board.tell(packet(Pid::In, {0, 0})) == data);  // the host missed it
  CHECK((board.read("usb_otg_fs.DIEPINT0") & 1) == 0);
  board.tell(packet(Pid::Ack, {0, 0x80}));
  CHECK((board.read("usb_otg_fs.DIEPINT0") & 1) == 1);
  CHECK(board.read("usb_otg_fs.DIEPTSIZ0") == 0);
  board.write("usb_otg_fs.DOEPTSIZ0", 3u << 29 | 1u << 19 | 64);
  board.write("usb_otg_fs.DOEPCTL0", 1u << 31 | 1u << 26);
  CHECK(board.tell(packet(Pid::Out, {0, 0, static_cast<uint8_t>(Pid::Data1)})) == kAck);
  CHECK((board.read("usb_otg_fs.GRXSTSP") >> 17 & 0xF) == 2);
  CHECK((board.read("usb_otg_fs.GRXSTSP") >> 17 & 0xF) == 3);
  CHECK((board.read("usb_otg_fs.DOEPINT0") & 1) == 1);
  // Firmware sets the address before the status stage, which is still at the old one.
  CHECK(board.tell(packet(Pid::Setup, {0, 0}, kSetAddress)) == kAck);
  board.take_setup(kSetAddress);
  board.write("usb_otg_fs.DCFG", 3 | 9u << 4);
  board.write("usb_otg_fs.DIEPTSIZ0", 1u << 19);
  board.write("usb_otg_fs.DIEPCTL0", 1u << 31 | 1u << 26);
  CHECK(board.tell(packet(Pid::In, {0, 0})) == Said{packet(Pid::Data1, {0x80})});
  board.tell(packet(Pid::Ack, {0, 0x80}));
  CHECK(board.tell(packet(Pid::In, {0, 0})).empty());
  // A stall lasts until the next request.
  board.set("usb_otg_fs.DIEPCTL0", 1u << 21);
  CHECK(board.tell(packet(Pid::In, {9, 0})) == Said{packet(Pid::Stall, {0x80})});
  CHECK(board.tell(packet(Pid::Setup, {9, 0}, kGetDevice)) == kAck);
  CHECK(board.tell(packet(Pid::In, {9, 0})) == Said{packet(Pid::Nak, {0x80})});
  // Drivers look at all endpoints that a core can have.
  CHECK(board.read("usb_otg_fs.DIEPCTL15") == 0);
  board.write("usb_otg_fs.DIEPTXF15", 0);
  CHECK(board.warnings() == 0);
}

TEST_CASE("usb otg: a SETUP that comes again, its Ack lost, is one request") {
  Stm32Usb board;
  board.connect();
  for (int i = 0; i < 2; ++i) {
    CHECK(board.tell(packet(Pid::Setup, {0, 0}, kGetDevice)) == kAck);
    if (i == 0) board.take_setup_data(kGetDevice);  // firmware may be faster than the host
  }
  board.take_setup(kGetDevice);
  CHECK((board.read("usb_otg_fs.GINTSTS") & 1u << 4) == 0);
  CHECK(board.warnings() == 0);
}

TEST_CASE("usb otg: a control transfer goes on when an Ack is lost, at every stage") {
  Stm32Usb board;
  board.connect();
  // Data for the device: a packet again, before and after firmware has room for the next.
  CHECK(board.tell(packet(Pid::Setup, {0, 0}, kPut65)) == kAck);
  board.take_setup(kPut65);
  const auto out = [&](Pid toggle, const std::vector<uint8_t>& data) { return board.tell(packet(Pid::Out, {0, 0, static_cast<uint8_t>(toggle)}, data)); };
  const auto take = [&] {
    board.write("usb_otg_fs.DOEPTSIZ0", 3u << 29 | 1u << 19 | 64);
    board.write("usb_otg_fs.DOEPCTL0", 1u << 31 | 1u << 26);
    board.said();
  };
  const Said nak{packet(Pid::Nak, {0})};
  take();
  CHECK(out(Pid::Data1, std::vector<uint8_t>(64, 1)) == kAck);
  CHECK(out(Pid::Data1, std::vector<uint8_t>(64, 1)) == kAck);
  CHECK(out(Pid::Data0, {2}) == nak);
  CHECK((board.read("usb_otg_fs.GRXSTSP") & 0x7FFF) == 64 << 4);
  for (int i = 0; i < 16; ++i) board.read(Stm32Usb::kFifo);
  CHECK((board.read("usb_otg_fs.GRXSTSP") >> 17 & 0xF) == 3);
  take();
  CHECK(out(Pid::Data1, std::vector<uint8_t>(64, 1)) == kAck);
  CHECK((board.read("usb_otg_fs.DOEPCTL0") & 1u << 31) != 0);  // it still waits
  CHECK(out(Pid::Data0, {2}) == kAck);
  CHECK((board.read("usb_otg_fs.GRXSTSP") & 0x7FFF) == 1 << 4);
  CHECK(board.read(Stm32Usb::kFifo) == 2);
  board.read("usb_otg_fs.GRXSTSP");

  // Data from it: the status stage says that the host has it, and may come again.
  CHECK(board.tell(packet(Pid::Setup, {0, 0}, kGetDevice)) == kAck);
  board.take_setup(kGetDevice);
  board.write("usb_otg_fs.DIEPINT0", ~0u);
  board.write("usb_otg_fs.DIEPTSIZ0", 1u << 19 | 4);
  board.write("usb_otg_fs.DIEPCTL0", 1u << 31 | 1u << 26);
  board.write(Stm32Usb::kFifo, 0x0403'0201);
  CHECK(out(Pid::Data1, {}) == nak);  // nothing was sent yet
  CHECK((board.read("usb_otg_fs.DIEPINT0") & 1) == 0);
  CHECK(board.tell(packet(Pid::In, {0, 0})) == Said{packet(Pid::Data1, {0x80}, std::vector<uint8_t>{1, 2, 3, 4})});
  CHECK(out(Pid::Data1, {}) == nak);
  CHECK((board.read("usb_otg_fs.DIEPINT0") & 1) == 1);
  take();
  CHECK(out(Pid::Data1, {}) == kAck);
  CHECK(out(Pid::Data1, {}) == kAck);
  CHECK(board.warnings() == 0);
}

TEST_CASE("usb otg: bulk endpoints toggle, fill the FIFO, and stall") {
  Stm32Usb board;
  board.connect();
  const uint32_t bulk = 1u << 15 | 2u << 18 | 64 | 1u << 28;
  CHECK(board.tell(packet(Pid::In, {0, 1})).empty());  // not there yet
  board.write("usb_otg_fs.DOEPTSIZ1", 2u << 19 | 128);
  board.write("usb_otg_fs.DOEPCTL1", bulk | 1u << 31 | 1u << 26);
  const auto out = [&](Pid toggle, const std::vector<uint8_t>& data) { return board.tell(packet(Pid::Out, {0, 1, static_cast<uint8_t>(toggle)}, data)); };
  const Said ack{packet(Pid::Ack, {1})}, nak{packet(Pid::Nak, {1})};
  CHECK(out(Pid::Data0, std::vector<uint8_t>(64, 1)) == ack);
  CHECK(out(Pid::Data0, std::vector<uint8_t>(64, 1)) == ack);  // again: not taken twice
  CHECK((board.read("usb_otg_fs.DOEPCTL1") & 1u << 31) != 0);
  CHECK(out(Pid::Data1, {7}) == ack);
  CHECK((board.read("usb_otg_fs.DOEPCTL1") & 1u << 31) == 0);
  CHECK(out(Pid::Data0, {8}) == nak);
  CHECK((board.read("usb_otg_fs.GRXSTSP") & 0x7FFF) == (64 << 4 | 1));
  for (int i = 0; i < 16; ++i) CHECK(board.read(Stm32Usb::kFifo) == 0x0101'0101);
  CHECK((board.read("usb_otg_fs.GRXSTSP") & 0x7FFF) == (1 << 4 | 1));
  CHECK(board.read(Stm32Usb::kFifo) == 7);
  board.read("usb_otg_fs.GRXSTSP");
  CHECK((board.read("usb_otg_fs.DOEPINT1") & 1) == 1);
  board.write("usb_otg_fs.DOEPTSIZ1", 1u << 19 | 64);
  board.set("usb_otg_fs.DOEPCTL1", 1u << 31 | 1u << 26);
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {1})});
  CHECK(out(Pid::Data0, {8}) == ack);

  board.write("usb_otg_fs.DIEPTSIZ1", 2u << 19 | 65);
  board.write("usb_otg_fs.DIEPCTL1", bulk | 1u << 22 | 1u << 31 | 1u << 26);
  CHECK(board.read("usb_otg_fs.DTXFSTS1") == 64);
  for (uint32_t i = 0; i < 17; ++i) board.write(Stm32Usb::kFifo + 0x1000, i);
  CHECK(board.read("usb_otg_fs.DTXFSTS1") == 47);
  Said said = board.tell(packet(Pid::In, {0, 1}));
  REQUIRE(said.size() == 1);
  CHECK(said[0].size() == 2 + 64);
  CHECK(said[0][0] == static_cast<uint8_t>(Pid::Data0));
  board.tell(packet(Pid::Ack, {0, 0x81}));
  CHECK((board.read("usb_otg_fs.DIEPINT1") & 1) == 0);
  CHECK(board.tell(packet(Pid::In, {0, 1})) == Said{packet(Pid::Data1, {0x81}, std::vector<uint8_t>{16})});
  board.tell(packet(Pid::Ack, {0, 0x81}));
  CHECK((board.read("usb_otg_fs.DIEPINT1") & 1) == 1);
  board.set("usb_otg_fs.DIEPCTL1", 1u << 21);
  CHECK(board.tell(packet(Pid::In, {0, 1})) == Said{packet(Pid::Stall, {0x81})});
  CHECK(board.warnings() == 0);
}

TEST_CASE("usb otg: the controllers of the STM32F7 and H7") {
  struct Controller {
    const char* board;
    uint32_t base;
    unsigned irq, endpoints;
    uint32_t cid, release, hwcfg2, phy;
  };
  for (const Controller& c : {Controller{"nucleo_f746zg", 0x5000'0000, 67, 6, 0x2000, 0x4F54'320A, 0x229E'D520, 1u << 6},
                              Controller{"nucleo_f767zi", 0x5000'0000, 67, 6, 0x2000, 0x4F54'320A, 0x229E'D520, 1u << 6},
                              Controller{"nucleo_h743zi", 0x4008'0000, 101, 9, 0x2300, 0x4F54'330A, 0x229F'E190, 0}}) {
    CAPTURE(std::string(c.board));
    {
      TestBoard fresh(c.board);
      fresh.clock({"usb_otg_fs"});
      CHECK(fresh.address("usb_otg_fs.GOTGCTL") == c.base);
      CHECK(fresh.read("usb_otg_fs.GUSBCFG") == (0x1400 | c.phy));
      CHECK(fresh.read("usb_otg_fs.CID") == c.cid);
      CHECK(fresh.read("usb_otg_fs.GSNPSID") == c.release);
      CHECK(fresh.read("usb_otg_fs.GHWCFG2") == c.hwcfg2);
    }
    Stm32Usb board(c.board);
    CHECK(board.said().empty());  // no VBUS
    CHECK_FALSE(board.tell(packet(usb::Bus::Power)).empty());
    board.write("usb_otg_fs.GCCFG", 1u << 16);  // without VBDEN it doesn't look at VBUS
    CHECK(board.said() == Said{packet(usb::Bus::Detached)});
    board.write("usb_otg_fs.GOTGCTL", 1u << 6 | 1u << 7);  // BVALOEN and BVALOVAL
    CHECK(board.said() == Said{packet(usb::Bus::Attached)});
    board.connect();
    CHECK(board.irq(c.irq));
    CHECK(board.tell(packet(Pid::Setup, {0, 0}, kGetDevice)) == kAck);

    // The last endpoint, by its own FIFO.
    const unsigned last = c.endpoints - 1;
    const auto number = static_cast<uint8_t>(last);
    const std::string n = std::to_string(last);
    board.write("usb_otg_fs.DIEPTXF" + n, 16u << 16 | 256);
    board.write("usb_otg_fs.DIEPTSIZ" + n, 1u << 19 | 3);
    board.write("usb_otg_fs.DIEPCTL" + n, 1u << 15 | 2u << 18 | 64 | last << 22 | 1u << 28 | 1u << 31 | 1u << 26);
    CHECK(board.read("usb_otg_fs.DTXFSTS" + n) == 16);
    board.write(c.base + 0x1000 * (last + 1), 0x0003'0201);
    board.said();
    CHECK(board.tell(packet(Pid::In, {0, number})) ==
          Said{packet(Pid::Data0, {static_cast<uint8_t>(0x80 | last)}, std::vector<uint8_t>{1, 2, 3})});
    CHECK_FALSE(board.has("usb_otg_fs.DTXFSTS" + std::to_string(c.endpoints)));
    CHECK(board.warnings() == 0);

    board.stop_clock("usb_otg_fs");
    CHECK(board.said() == Said{packet(usb::Bus::Detached)});
  }
}

TEST_CASE("usb otg: what it can't do stops the machine") {
  SUBCASE("DMA") {
    Stm32Usb board;
    board.set("usb_otg_fs.GAHBCFG", 1u << 5);
    CHECK(board.unsupported("its own DMA"));
  }
  SUBCASE("high speed, which the H7 has after a reset") {
    Stm32Usb board("nucleo_h743zi");
    board.write("usb_otg_fs.GUSBCFG", 0x1400);
    board.tell(packet(usb::Bus::Power));
    CHECK(board.unsupported("high speed with an external PHY"));
  }
  SUBCASE("host mode") {
    Stm32Usb board;
    board.write("usb_otg_fs.GUSBCFG", 1u << 29);
    CHECK(board.unsupported("host mode"));
  }
  SUBCASE("VBUS decides on an STM32F446, unless overridden") {
    Stm32Usb board("nucleo_f446re");
    CHECK(board.said().empty());
    board.tell(packet(usb::Bus::Power));
    CHECK(board.sent("usb_otg_fs").empty());
  }
}

TEST_CASE("usb nrf: power, reset, frames and suspend") {
  NrfUsb board;
  CHECK((board.read("usbd.EVENTCAUSE") & 1u << 11) != 0);  // ready
  board.write("usbd.EVENTCAUSE", ~0u);
  board.tell(packet(usb::Bus::Power));
  CHECK(board.happened("clock.EVENTS_USBDETECTED"));
  CHECK(board.happened("clock.EVENTS_USBPWRRDY"));
  board.write("usbd.USBPULLUP", 1);
  CHECK(board.said() == Said{packet(usb::Bus::Attached)});
  board.tell(packet(usb::Bus::Reset));
  CHECK(board.happened("usbd.EVENTS_USBRESET"));
  CHECK(board.irq(39));
  board.tell(packet(usb::Bus::Running, {0xFF, 0x07}));
  CHECK(!board.happened("usbd.EVENTS_SOF"));
  CHECK(board.read("usbd.FRAMECNTR") == 0x7FF);
  board.run_ms(1);
  CHECK(board.happened("usbd.EVENTS_SOF"));
  CHECK(board.read("usbd.FRAMECNTR") == 0);
  board.write("usbd.EVENTS_USBEVENT", 0);
  board.tell(packet(usb::Bus::Suspended));
  board.run_ms(3);
  CHECK(board.happened("usbd.EVENTS_USBEVENT"));
  CHECK(board.read("usbd.EVENTCAUSE") == 1u << 8);
  board.write("usbd.LOWPOWER", 1);
  board.write("usbd.LOWPOWER", 0);
  CHECK((board.read("usbd.EVENTCAUSE") & 1u << 10) != 0);
  board.write("usbd.DPDMVALUE", 1);
  board.task("usbd.TASKS_DPDMDRIVE");
  CHECK(board.said() == Said{packet(usb::Bus::WakeUp)});
}

TEST_CASE("usb nrf: a chip that is reset with the cable plugged in is told of it again") {
  NrfUsb board;
  board.connect();
  board.write("clock.EVENTS_USBDETECTED", 0);
  board.write("clock.EVENTS_USBPWRRDY", 0);
  board.write("wdt.CRV", 32);
  board.task("wdt.TASKS_START");
  board.run_ms(2);
  CHECK(board.read("clock.RESETREAS") == 2);
  CHECK(board.happened("clock.EVENTS_USBDETECTED"));
  CHECK(board.happened("clock.EVENTS_USBPWRRDY"));
}

TEST_CASE("usb nrf: control transfers, and the address that it takes by itself") {
  NrfUsb board;
  board.write("usbd.USBPULLUP", 1);
  board.connect();
  CHECK(board.tell(packet(Pid::Setup, {0, 0}, kSetAddress)) == kAck);
  CHECK(board.tell(packet(Pid::In, {0, 0})) == Said{packet(Pid::Data1, {0x80})});
  CHECK(board.read("usbd.USBADDR") == 0);
  board.tell(packet(Pid::Ack, {0, 0x80}));
  CHECK(board.read("usbd.USBADDR") == 9);

  board.write("usbd.EVENTS_EP0SETUP", 0);
  CHECK(board.tell(packet(Pid::Setup, {9, 0}, kGetDevice)) == kAck);
  CHECK(board.happened("usbd.EVENTS_EP0SETUP"));
  CHECK(board.read("usbd.SETUP[0]") == 0x80);
  CHECK(board.read("usbd.SETUP[6]") == 18);
  CHECK(board.tell(packet(Pid::In, {9, 0})) == Said{packet(Pid::Nak, {0x80})});
  const std::vector<uint8_t> descriptor{18, 1, 0, 2, 5, 6, 7};
  board.store(NrfBoard::kRam, descriptor);
  board.send_in(0, NrfBoard::kRam, 7);
  CHECK(board.happened("usbd.EVENTS_ENDEPIN[0]"));
  CHECK(board.read("usbd.EPIN.AMOUNT[0]") == 7);
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {0x80})});
  CHECK(board.tell(packet(Pid::In, {9, 0})) == Said{packet(Pid::Data1, {0x80}, descriptor)});
  board.tell(packet(Pid::Ack, {9, 0x80}));
  CHECK(board.happened("usbd.EVENTS_EP0DATADONE"));
  const Frame status = packet(Pid::Out, {9, 0, static_cast<uint8_t>(Pid::Data1)});
  CHECK(board.tell(status) == Said{packet(Pid::Nak, {0})});
  board.task("usbd.TASKS_EP0STATUS");
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {0})});
  CHECK(board.tell(status) == kAck);
  board.task("usbd.TASKS_EP0STALL");
  CHECK(board.tell(packet(Pid::In, {9, 0})) == Said{packet(Pid::Stall, {0x80})});
}

TEST_CASE("usb nrf: a control transfer goes on when an Ack is lost, at every stage") {
  NrfUsb board;
  board.write("usbd.USBPULLUP", 1);
  board.connect();
  const auto out = [&](Pid toggle, const std::vector<uint8_t>& data) { return board.tell(packet(Pid::Out, {0, 0, static_cast<uint8_t>(toggle)}, data)); };
  const auto done = [&] {
    const bool happened = board.happened("usbd.EVENTS_EP0DATADONE");
    board.write("usbd.EVENTS_EP0DATADONE", 0);
    return happened;
  };
  const Said nak{packet(Pid::Nak, {0})};
  // Data for the device: a packet again, before and after firmware takes the next.
  CHECK(board.tell(packet(Pid::Setup, {0, 0}, kPut65)) == kAck);
  board.task("usbd.TASKS_EP0RCVOUT");
  CHECK(out(Pid::Data1, std::vector<uint8_t>(64, 1)) == kAck);
  CHECK(done());
  CHECK(out(Pid::Data1, std::vector<uint8_t>(64, 1)) == kAck);
  CHECK(out(Pid::Data0, {2}) == nak);
  board.task("usbd.TASKS_EP0RCVOUT");
  board.said();
  CHECK(out(Pid::Data1, std::vector<uint8_t>(64, 1)) == kAck);
  CHECK_FALSE(done());
  CHECK(board.read("usbd.SIZE.EPOUT[0]") == 64);
  CHECK(out(Pid::Data0, {2}) == kAck);
  CHECK(done());
  CHECK(board.read("usbd.SIZE.EPOUT[0]") == 1);

  // Data from it: the status stage says that the host has it, and may come again.
  CHECK(board.tell(packet(Pid::Setup, {0, 0}, kGetDevice)) == kAck);
  CHECK(out(Pid::Data1, {}) == nak);
  board.store(NrfBoard::kRam, std::vector<uint8_t>{1, 2});
  board.send_in(0, NrfBoard::kRam, 2);
  CHECK(out(Pid::Data1, {}) == nak);  // nothing was sent yet
  CHECK_FALSE(done());
  CHECK(board.tell(packet(Pid::In, {0, 0})) == Said{packet(Pid::Data1, {0x80}, std::vector<uint8_t>{1, 2})});
  CHECK(out(Pid::Data1, {}) == nak);
  CHECK(done());
  board.task("usbd.TASKS_EP0STATUS");
  CHECK(out(Pid::Data1, {}) == kAck);
  CHECK(out(Pid::Data1, {}) == kAck);
  CHECK_FALSE(done());
}

TEST_CASE("usb nrf: bulk endpoints buffer one packet each way") {
  NrfUsb board;
  board.write("usbd.USBPULLUP", 1);
  board.connect();
  CHECK(board.tell(packet(Pid::In, {0, 1})).empty());
  board.write("usbd.EPINEN", 3);
  board.write("usbd.EPOUTEN", 3);
  const auto out = [&](Pid toggle, const std::vector<uint8_t>& data) { return board.tell(packet(Pid::Out, {0, 1, static_cast<uint8_t>(toggle)}, data)); };
  CHECK(out(Pid::Data0, {1, 2, 3}) == Said{packet(Pid::Nak, {1})});
  board.write("usbd.SIZE.EPOUT[1]", 0);
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {1})});
  CHECK(out(Pid::Data0, {1, 2, 3}) == Said{packet(Pid::Ack, {1})});
  CHECK(board.read("usbd.EPDATASTATUS") == 1u << 17);
  CHECK(board.read("usbd.SIZE.EPOUT[1]") == 3);
  CHECK(out(Pid::Data0, {1, 2, 3}) == Said{packet(Pid::Ack, {1})});  // again: the last Ack was lost
  CHECK(out(Pid::Data1, {4}) == Said{packet(Pid::Nak, {1})});
  board.write("usbd.EPOUT.PTR[1]", NrfBoard::kRam);
  board.write("usbd.EPOUT.MAXCNT[1]", 64);
  board.task("usbd.TASKS_STARTEPOUT[1]");
  board.run_us(10);
  CHECK(board.happened("usbd.EVENTS_ENDEPOUT[1]"));
  CHECK(board.load(NrfBoard::kRam, 3) == std::vector<uint8_t>{1, 2, 3});
  CHECK(board.said() == Said{packet(usb::Bus::Ready, {1})});  // the next packet may come
  board.store(NrfBoard::kRam, std::vector<uint8_t>{9, 8});
  board.send_in(1, NrfBoard::kRam, 2);
  board.write("usbd.EPDATASTATUS", ~0u);
  CHECK(board.tell(packet(Pid::In, {0, 1})) == Said{packet(Pid::Data0, {0x81}, std::vector<uint8_t>{9, 8})});
  board.tell(packet(Pid::Ack, {0, 0x81}));
  CHECK(board.read("usbd.EPDATASTATUS") == 2);
  board.write("usbd.EPSTALL", 0x181);
  CHECK(board.tell(packet(Pid::In, {0, 1})) == Said{packet(Pid::Stall, {0x81})});
  board.write("usbd.EPSTALL", 0x81);
  board.write("usbd.DTOGGLE", 0x181);
  board.send_in(1, NrfBoard::kRam, 1);
  CHECK(board.tell(packet(Pid::In, {0, 1})) == Said{packet(Pid::Data0, {0x81}, std::vector<uint8_t>{9})});
}
