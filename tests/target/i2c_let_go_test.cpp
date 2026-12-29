// Two boards on one I2C bus, of which one is turned off or reset in the middle of a
// transaction.  The other must neither wait for ever nor stay in a transaction that is over.
#include <doctest/doctest.h>

#include <string>
#include <utility>

#include "costar_i2c.h"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kAddress = 0x30;
constexpr uint8_t kData = 0x5A;

enum class How : uint8_t { TurnedOff, Reset, ChipReset };
constexpr How kWays[] = {How::TurnedOff, How::Reset, How::ChipReset};

// i2c1 of a board, and polled firmware for it.
class End {
 public:
  explicit End(const std::string& name) : board(name), newer_(board.has("i2c1.TIMINGR")) {}

  void start_slave() {
    start();
    board.write("i2c1.OAR1", newer_ ? 1u << 15 | kAddress << 1 : 1u << 14 | kAddress << 1);
    if (!newer_) board.set("i2c1.CR1", 1u << 10);  // ACK
  }
  void start_master() { start(); }

  // Firmware writes or reads `count` bytes, then a stop; but it stops writing after `most`.
  void transfer(bool reads, unsigned count, unsigned most) {
    reads_ = reads, left_ = count, allowed_ = most, refused = false;
    if (newer_) {
      board.write("i2c1.CR2", 1u << 25 | count << 16 | 1u << 13 | (reads ? 1u << 10 : 0) | kAddress << 1);  // AUTOEND, START
    } else {
      board.write("i2c1.CR1", 1u << 10 | 1u << 8 | 1);  // ACK, START
    }
  }

  void serve_as_master() { newer_ ? serve_newer_master() : serve_older_master(); }

  void serve_as_slave() {
    const uint32_t status = board.read(newer_ ? "i2c1.ISR" : "i2c1.SR1");
    if (newer_) {
      if ((status & 1u << 2) != 0) got += static_cast<char>(board.read("i2c1.RXDR"));
      if ((status & 1u << 1) != 0) board.write("i2c1.TXDR", kData);
      board.write("i2c1.ICR", 0x3F38);
      return;
    }
    if ((status & 1u << 1) != 0) board.read("i2c1.SR2");
    if ((status & 1u << 6) != 0) got += static_cast<char>(board.read("i2c1.DR"));
    if ((status & 1u << 7) != 0) board.write("i2c1.DR", kData);
    if ((status & 1u << 10) != 0) board.write("i2c1.SR1", 0);
    if ((status & 1u << 4) != 0) board.write("i2c1.CR1", 1u << 10 | 1);  // STOPF
  }

  void let_go(How how) {
    if (how == How::TurnedOff) board.write("i2c1.CR1", 0);
    if (how == How::Reset) {
      for (const char* reg : {"rcc.APB1RSTR", "rcc.APB1RSTR1", "rcc.APBRSTR1"}) {
        if (board.has(reg)) board.set(reg, 1u << 21), board.clear(reg, 1u << 21);
      }
    }
    if (how == How::ChipReset) board.system().hold_in_reset(true), board.system().hold_in_reset(false);
  }

  bool busy() { return newer_ ? (board.peek("i2c1.ISR") & 1u << 15) != 0 : (board.peek("i2c1.SR2") & 2) != 0; }

  TestBoard board;
  std::string got;       // bytes, as either
  bool refused = false;  // as a master

 private:
  void start() {
    board.clock({"i2c1"});
    if (newer_) {
      const auto prescaler = static_cast<uint32_t>(board.core_hz() / 4'000'000 - 1);
      board.write("i2c1.TIMINGR", prescaler << 28 | 0x0F << 8 | 0x13);  // 100 kHz
    } else {
      board.write("i2c1.CR2", 16);
      board.write("i2c1.CCR", 80);  // 100 kHz
      board.write("i2c1.TRISE", 17);
    }
    board.write("i2c1.CR1", 1);
  }

  bool may_write() { return left_ != 0 && allowed_ != 0; }
  uint8_t next_byte() { return --left_, --allowed_, kData; }

  void serve_newer_master() {
    const uint32_t status = board.read("i2c1.ISR");
    if ((status & 1u << 4) != 0) refused = true, left_ = 0, board.write("i2c1.ICR", 1u << 4);
    if ((status & 1u << 2) != 0) got += static_cast<char>(board.read("i2c1.RXDR"));
    if ((status & 1u << 1) != 0 && may_write()) board.write("i2c1.TXDR", next_byte());
  }

  void serve_older_master() {
    const uint32_t status = board.read("i2c1.SR1"), stop = 1u << 9 | 1;
    if ((status & 1) != 0) return board.write("i2c1.DR", kAddress << 1 | (reads_ ? 1 : 0));
    if ((status & 1u << 10) != 0) {  // AF
      refused = true, left_ = 0;
      board.write("i2c1.SR1", 0);
      return board.write("i2c1.CR1", stop);
    }
    if ((status & 1u << 1) != 0) {
      if (reads_ && left_ == 1) board.write("i2c1.CR1", 1);  // no ACK for the last byte
      board.read("i2c1.SR2");
      if (reads_ && left_ == 1) board.write("i2c1.CR1", stop);
      return;
    }
    if ((status & 1u << 6) != 0) {
      if (--left_ == 1) board.write("i2c1.CR1", stop);
      got += static_cast<char>(board.read("i2c1.DR"));
    }
    if (reads_ || (status & 1u << 7) == 0) return;
    if (may_write()) return board.write("i2c1.DR", next_byte());
    if (left_ == 0 && (status & 1u << 2) != 0) board.write("i2c1.CR1", stop);
  }

  bool newer_;
  bool reads_ = false;
  unsigned left_ = 0, allowed_ = 0;
};

struct Joined {
  Joined(const std::string& leads, const std::string& follows) : master(leads), slave(follows) {
    master.start_master();
    slave.start_slave();
  }

  // Both boards and the wire between them, with the slave's firmware or without.
  void run_us(unsigned us, bool slave_serves = true) {
    for (; us != 0; --us) {
      master.board.run_us(1);
      slave.board.run_us(1);
      carry(master, slave, from_master_);
      carry(slave, master, from_slave_);
      master.serve_as_master();
      if (slave_serves) slave.serve_as_slave();
    }
  }

  // A transfer of its own, from the start to the stop.
  void check_that_it_works() {
    slave.got.clear();
    master.transfer(false, 2, 2);
    run_us(2'000);
    CHECK_FALSE(master.refused);
    CHECK_FALSE(master.busy());
    CHECK_FALSE(slave.busy());
    CHECK(slave.got == std::string(2, static_cast<char>(kData)));
  }

  End master, slave;

 private:
  static void carry(End& from, End& to, size_t& taken) {
    const auto& sent = from.board.sent("i2c1");
    while (taken < sent.size()) to.board.receive("i2c1", Frame(sent[taken++].frame));
  }

  size_t from_master_ = 0, from_slave_ = 0;
};

constexpr const char* kBoards[] = {"stm32f4_disco", "nucleo_l476rg", "nucleo_g071rb"};

size_t stops(End& master) {
  size_t found = 0;
  for (const auto& sent : master.board.sent("i2c1")) {
    found += sent.frame.size() > 3 && (sent.frame[3] & COSTAR_I2C_MSG_STOP) != 0;
  }
  return found;
}

}  // namespace

TEST_CASE("i2c between two boards: a master that is turned off or reset ends its transaction") {
  enum class When : uint8_t { AddressHeld, BetweenBytes, InAByte, Reading, Idle };
  for (const char* leads : kBoards) {
    for (const char* follows : kBoards) {
      for (const How how : kWays) {
        for (const When when : {When::AddressHeld, When::BetweenBytes, When::InAByte, When::Reading, When::Idle}) {
          CAPTURE(std::string(leads));
          CAPTURE(std::string(follows));
          CAPTURE(static_cast<int>(how));
          CAPTURE(static_cast<int>(when));
          Joined bus(leads, follows);
          if (when == When::Idle) {
            bus.check_that_it_works();
          } else {
            bus.master.transfer(when == When::Reading, 200, when == When::InAByte ? 200 : 1);
            bus.run_us(when == When::InAByte ? 555 : 500, when != When::AddressHeld);
            CHECK(bus.slave.busy());
          }
          bus.master.let_go(how);
          bus.run_us(300);
          CHECK_FALSE(bus.master.busy());
          CHECK_FALSE(bus.slave.busy());
          CHECK(stops(bus.master) == 1);
          bus.master.start_master();
          bus.check_that_it_works();
        }
      }
    }
  }
}

TEST_CASE("i2c between two boards: a slave that is turned off or reset leaves no master waiting") {
  for (const char* leads : kBoards) {
    for (const char* follows : kBoards) {
      for (const How how : kWays) {
        for (const bool reads : {false, true}) {
          // The address, the acknowledge of it, bytes, and what is between them.
          for (const unsigned at_us : {60u, 130u, 200u, 255u, 290u, 333u}) {
            for (const bool serves : {true, false}) {
              CAPTURE(std::string(leads));
              CAPTURE(std::string(follows));
              CAPTURE(static_cast<int>(how));
              CAPTURE(reads);
              CAPTURE(at_us);
              CAPTURE(serves);
              Joined bus(leads, follows);
              bus.master.transfer(reads, 8, 8);
              bus.run_us(at_us, serves);
              CHECK(bus.master.busy());
              bus.slave.let_go(how);
              bus.run_us(1'500, false);
              CHECK_FALSE(bus.master.busy());
              CHECK((bus.master.refused || bus.master.got.size() == 8));
              bus.slave.start_slave();
              bus.check_that_it_works();
            }
          }
        }
      }
    }
  }
}

TEST_CASE("stm32 i2c: a slave that nobody addressed takes no notice of a stop") {
  for (const char* name : kBoards) {
    CAPTURE(std::string(name));
    End slave(name);
    slave.start_slave();
    slave.board.receive("i2c1", {0, kAddress, 1, COSTAR_I2C_MSG_STOP, 0, 0});
    slave.board.run_us(100);
    CHECK((slave.board.read(slave.board.has("i2c1.ISR") ? "i2c1.ISR" : "i2c1.SR1") & (1u << 4 | 1u << 5)) == 0);
  }
}
