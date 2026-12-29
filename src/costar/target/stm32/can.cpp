// The basic extended CAN controller, bxCAN (RM0090 ch. 32), on a costar channel
// device of the same name, with the frames of costar's Zephyr CAN driver:
//
//   bytes 0-3  the identifier, big-endian, plus 0x80000000 for an extended one
//              and 0x40000000 for a remote frame
//   byte 4     the DLC
//   bytes 5-   the data (none in a remote frame)
//
// A frame is sent when its first bit goes out, and its mailbox is free when its
// last one has: the time comes from BTR and the frame's own bits, stuffing
// included.  Put controllers on a wire with shared_medium and the bus's
// bits_per_second, which then delivers a frame when it is complete.
//
// On a wire every transmission is acknowledged and there are no bus errors, and
// controllers that start at the same instant don't arbitrate: the wire queues
// their frames.  CAN FD frames are ignored.  A bus ([[can]]) does all that: see
// costar_can.h.
//
// Board: `irqs` = TX, RX0, RX1, SCE.  Parameters:
//   filter_banks  28, of which this controller owns those its master leaves it
//   master        CAN2: the controller that has the filter banks ("can1")
#include <algorithm>
#include <array>
#include <deque>
#include <format>
#include <optional>
#include <vector>

#include "costar.h"
#include "costar/can_bus.hpp"
#include "costar/target/stm32/types.hpp"
#include "costar_can.h"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  MCR = 0x000, MSR = 0x004, TSR = 0x008, RF0R = 0x00C, RF1R = 0x010, IER = 0x014, ESR = 0x018, BTR = 0x01C, TI0R = 0x180,
  RI0R = 0x1B0, FMR = 0x200, FM1R = 0x204, FS1R = 0x20C, FFA1R = 0x214, FA1R = 0x21C, F0R1 = 0x240,
};
constexpr uint32_t kMailboxSize = 0x10;
// Of a mailbox, sending or receiving
enum : uint32_t { kId = 0x0, kLength = 0x4, kLowData = 0x8, kHighData = 0xC };
// MCR
constexpr uint32_t kInitRequest = bit(0), kSleepRequest = bit(1), kFifoOrder = bit(2), kLocked = bit(3), kOneShot = bit(4),
                   kAutoWake = bit(5), kAutoRecover = bit(6), kTimeTriggered = bit(7), kReset = bit(15);
// MSR
constexpr uint32_t kInInit = bit(0), kAsleep = bit(1), kErrorInterrupt = bit(2), kWakeup = bit(3), kSleepInterrupt = bit(4);
// TSR, for mailbox 0; the others' are 8 and 16 bits higher.
constexpr uint32_t kRequestDone = bit(0), kSent = bit(1), kArbitrationLost = bit(2), kSendError = bit(3), kAbort = bit(7);
constexpr uint32_t kTsrFlags = 0x000F'0F0F;
// RFxR
constexpr uint32_t kPending = 3, kFull = bit(3), kOverrun = bit(4), kRelease = bit(5);
// ESR
constexpr uint32_t kErrorWarning = bit(0), kErrorPassive = bit(1), kBusOff = bit(2), kLastError = 7u << 4;
// BTR
constexpr uint32_t kLoopback = bit(30), kSilent = bit(31);
// Mailbox identifier register
constexpr uint32_t kRequest = bit(0), kRemote = bit(1), kExtended = bit(2);
// On the channel
constexpr uint32_t kWireExtended = bit(31), kWireRemote = bit(30), kWireFd = bit(29);

struct CanFrame {
  uint32_t id = 0;  // as the identifier registers have it: STID 31:21, EXID 20:3, IDE, RTR
  uint32_t length = 0;
  std::array<uint32_t, 2> data{};
};

Registers table(const PeripheralSpec& spec) {
  Registers all = {{MCR, "MCR", 0x0001'0002}, {MSR, "MSR", 0x0000'0C02, 0x1C}, {TSR, "TSR", 0x1C00'0000, kTsrFlags},
                   {RF0R, "RF0R", 0, kFull | kOverrun}, {RF1R, "RF1R", 0, kFull | kOverrun}, {IER, "IER"}, {ESR, "ESR"},
                   {BTR, "BTR", 0x0123'0000}};
  for (uint32_t m = 0; m < 3; ++m) {
    all.push_back({TI0R + m * kMailboxSize + kId, std::format("TI{}R", m)});
    all.push_back({TI0R + m * kMailboxSize + kLength, std::format("TDT{}R", m)});
    all.push_back({TI0R + m * kMailboxSize + kLowData, std::format("TDL{}R", m)});
    all.push_back({TI0R + m * kMailboxSize + kHighData, std::format("TDH{}R", m)});
  }
  for (uint32_t f = 0; f < 2; ++f) {
    all.push_back({RI0R + f * kMailboxSize + kId, std::format("RI{}R", f)});
    all.push_back({RI0R + f * kMailboxSize + kLength, std::format("RDT{}R", f)});
    all.push_back({RI0R + f * kMailboxSize + kLowData, std::format("RDL{}R", f)});
    all.push_back({RI0R + f * kMailboxSize + kHighData, std::format("RDH{}R", f)});
  }
  if (!text_param(spec, "master", "").empty()) return all;
  for (const Register& r : Registers{{FMR, "FMR", 0x2A1C'0E01}, {FM1R, "FM1R"}, {FS1R, "FS1R"}, {FFA1R, "FFA1R"}, {FA1R, "FA1R"}}) {
    all.push_back(r);
  }
  for (uint32_t bank = 0; bank < static_cast<uint32_t>(int_param(spec, "filter_banks", 28)); ++bank) {
    all.push_back({F0R1 + 8 * bank, std::format("F{}R1", bank)});
    all.push_back({F0R1 + 8 * bank + 4, std::format("F{}R2", bank)});
  }
  return all;
}

class Can final : public Model {
 public:
  Can(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(spec)),
        banks_(static_cast<unsigned>(int_param(spec, "filter_banks", 28))),
        master_name_(text_param(spec, "master", "")) {
    if (banks_ > 28) throw std::invalid_argument(name() + ": at most 28 filter banks");
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  // On a bus that takes part ([[can]]) this only holds the mailboxes and FIFOs:
  // the bus says what becomes of the frames, and counts the errors.
  bool joins_medium() const override { return true; }

  void receive_flagged(std::string_view device, Frame bytes, uint32_t flags) override {
    if (COSTAR_CAN_KIND(flags) == 0) return receive(device, std::move(bytes));
    if (joined_ && bytes.size() >= COSTAR_CAN_NEWS_SIZE) hear(flags, bytes);
    update();
  }

  void receive(std::string_view, Frame bytes) override {
    if (!works()) return;
    if (bytes.size() < 5) return warn_once(RF0R | 1, "a frame too short for CAN arrives: ignored");
    const uint32_t header = uint32_t{bytes[0]} << 24 | uint32_t{bytes[1]} << 16 | uint32_t{bytes[2]} << 8 | bytes[3];
    if ((header & kWireFd) != 0) return warn_once(RF0R | 2, "a CAN FD frame arrives, which bxCAN can't receive: ignored");
    CanFrame frame;
    const bool extended = (header & kWireExtended) != 0;
    frame.id = extended ? (header & 0x1FFF'FFFF) << 3 | kExtended : (header & 0x7FF) << 21;
    if ((header & kWireRemote) != 0) frame.id |= kRemote;
    frame.length = std::min<uint32_t>(bytes[4] & 0xF, 8);
    for (size_t i = 0; i + 5 < bytes.size() && i < frame.length; ++i) frame.data[i / 4] |= uint32_t{bytes[i + 5]} << 8 * (i % 4);

    if ((reg_(MSR) & kAsleep) != 0) {
      reg_(MSR) |= kWakeup;
      if ((reg_(MCR) & kAutoWake) != 0) {
        reg_(MCR) &= ~kSleepRequest;
        change_mode();
        take_part();
      }
      return update();  // the frame that wakes it is lost
    }
    if (joined_) reg_(ESR) &= ~kLastError;
    if (on_bus() && (reg_(BTR) & kLoopback) == 0) accept(frame);
    update();
  }

 private:
  struct Fifo {
    std::deque<CanFrame> frames;
    std::deque<uint32_t> match;  // each frame's RDTxR
  };

  void connect() override {
    master_ = master_name_.empty() ? this : part<Can>(master_name_);
    if (master_ == nullptr) throw std::invalid_argument(name() + ": its master " + master_name_ + " is not on the board");
  }

  void on_reset() override {
    if (joined_) chip_.send_flagged(name(), {}, COSTAR_CAN_FLAGS(COSTAR_CAN_RESET, 0));
    joined_ = false;
    settings_ = {};
    offered_ = 0;
    sending_ = kNone;
    done_at_ = kNever;
    on_bus_at_ = 0;
    requests_ = 0;
    order_ = {};
    for (Fifo& fifo : fifos_) fifo = {};
  }

  void on_state(StateIo& io) override {
    io(sending_, done_at_, on_bus_at_, requests_, order_, joined_, settings_, offered_);
    for (Fifo& fifo : fifos_) io(fifo.frames, fifo.match);
  }

  // ── Registers ───────────────────────────────────────────────────────

  static bool is_fifo(uint32_t reg) { return reg >= RI0R && reg < RI0R + 2 * kMailboxSize; }

  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == MSR && chip_.now() < on_bus_at_ ? on_bus_at_ : kNever;
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == RF0R || reg == RF1R) {
      const Fifo& fifo = fifos_[reg == RF0R ? 0 : 1];
      return reg_(reg) | static_cast<uint32_t>(fifo.frames.size());
    }
    if (is_fifo(reg)) {
      const Fifo& fifo = fifos_[(reg - RI0R) / kMailboxSize];
      if (fifo.frames.empty()) return 0;
      const CanFrame& frame = fifo.frames.front();
      switch ((reg - RI0R) % kMailboxSize) {
        case kId: return frame.id;
        case kLength: return fifo.match.front();
        case kLowData: return frame.data[0];
        default: return frame.data[1];
      }
    }
    if (reg == TSR) return transmit_status();
    if (reg == MSR && (reg_(MSR) & kInInit) == 0 && chip_.now() < on_bus_at_) return reg_(MSR) | kInInit;
    return reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (is_fifo(reg)) return;
    if (reg == ESR) {
      reg_(ESR) = (reg_(ESR) & ~kLastError) | (value & kLastError);
      return;
    }
    if (reg >= TI0R && reg < RI0R) {
      write_mailbox(reg, value);
    } else {
      switch (reg) {
        case MCR:
          if ((value & kReset) != 0) return reset();
          reg_(MCR) = value & 0x1'00FF;
          change_mode();
          break;
        case MSR: reg_(MSR) &= ~(value & (kErrorInterrupt | kWakeup | kSleepInterrupt)); break;
        case TSR: write_transmit_status(value); break;
        case RF0R: case RF1R: write_fifo(reg == RF0R ? 0 : 1, value); break;
        case BTR:
          if ((reg_(MSR) & kInInit) == 0) warn_once(BTR | 1, "BTR is written outside initialisation mode: ignored");
          else reg_(BTR) = value;
          break;
        default: reg_(reg) = value;
      }
    }
    take_part();
    transmit_next(chip_.now());
    update();
  }

  // INRQ and SLEEP.  Leaving initialisation waits for 11 recessive bits.
  void change_mode() {
    const uint32_t control = reg_(MCR);
    uint32_t& status = reg_(MSR);
    const bool was_asleep = (status & kAsleep) != 0;
    const bool was_in_init = (status & kInInit) != 0;
    const bool sleep = (control & kSleepRequest) != 0;
    const bool init = (control & kInitRequest) != 0;
    status &= ~(kAsleep | kInInit);
    // With both, initialisation wins: the manual asks for SLEEP to be cleared
    // too, but Zephyr's driver doesn't, and works on the chips.
    if (init) status |= kInInit; else if (sleep) status |= kAsleep;
    if ((status & kAsleep) != 0 && !was_asleep) status |= kSleepInterrupt;
    if (!sleep && !init && (was_in_init || was_asleep)) on_bus_at_ = time_add(chip_.now(), 11 * bit_time());
  }

  bool on_bus() const { return (reg_(MSR) & (kInInit | kAsleep)) == 0; }

  Time bit_time() const {
    const uint32_t timing = reg_(BTR);
    const uint64_t quanta = 1 + (bits(timing, 16, 4) + 1) + (bits(timing, 20, 3) + 1);
    return clock_hz() == 0 ? 0 : ticks_to_ns(quanta * (bits(timing, 0, 10) + 1), clock_hz());
  }

  // ── Sending ─────────────────────────────────────────────────────────

  void write_mailbox(uint32_t reg, uint32_t value) {
    const uint32_t mailbox = (reg - TI0R) / kMailboxSize;
    if ((requests_ & bit(mailbox)) != 0) {
      return warn_once(reg | 1, register_name(reg) + " is written while its mailbox is waiting to be sent: ignored");
    }
    reg_(reg) = value;
    if ((reg - TI0R) % kMailboxSize != kId || (value & kRequest) == 0) return;
    requests_ |= bit(mailbox);
    order_.push_back(static_cast<uint8_t>(mailbox));
    reg_(TSR) &= ~(0xFu << 8 * mailbox);
  }

  uint32_t transmit_status() const {
    uint32_t status = reg_(TSR) & kTsrFlags;
    uint32_t next_free = 3;
    for (uint32_t m = 0; m < 3; ++m) {
      if ((requests_ & bit(m)) != 0) continue;
      status |= bit(26 + m);
      next_free = std::min(next_free, m);
    }
    const uint32_t lowest = next_to_send();
    if (next_free < 3) status |= next_free << 24;
    if (next_free == 3) status |= lowest << 24;
    // LOW marks the least urgent, when more than one is waiting.
    if (__builtin_popcount(requests_) > 1) status |= bit(29 + last_to_send());
    return status;
  }

  uint32_t urgency(uint32_t mailbox) const { return reg_(TI0R + mailbox * kMailboxSize) & ~kRequest; }

  uint32_t next_to_send() const {
    if (order_.empty()) return 0;
    if ((reg_(MCR) & kFifoOrder) != 0) return order_.front();
    uint32_t best = kNone;
    for (uint32_t m = 0; m < 3; ++m) {
      if ((requests_ & bit(m)) != 0 && (best == kNone || urgency(m) < urgency(best))) best = m;
    }
    return best;
  }

  uint32_t last_to_send() const {
    if ((reg_(MCR) & kFifoOrder) != 0) return order_.back();
    uint32_t worst = kNone;
    for (uint32_t m = 0; m < 3; ++m) {
      if ((requests_ & bit(m)) != 0 && (worst == kNone || urgency(m) >= urgency(worst))) worst = m;
    }
    return worst;
  }

  void write_transmit_status(uint32_t value) {
    for (uint32_t m = 0; m < 3; ++m) {
      if ((value & kRequestDone << 8 * m) != 0) reg_(TSR) &= ~(0xFu << 8 * m);
      const bool waiting = (requests_ & bit(m)) != 0 && sending_ != m;
      if ((value & kAbort << 8 * m) == 0 || !waiting) continue;
      if ((offered_ & bit(m)) != 0) {
        chip_.send_flagged(name(), {}, COSTAR_CAN_FLAGS(COSTAR_CAN_WITHDRAW, m));
      } else {
        finish_mailbox(m, false);
      }
    }
  }

  void finish_mailbox(uint32_t mailbox, bool sent) {
    requests_ &= ~bit(mailbox);
    offered_ &= ~bit(mailbox);
    std::erase(order_, static_cast<uint8_t>(mailbox));
    reg_(TI0R + mailbox * kMailboxSize) &= ~kRequest;
    reg_(TSR) |= (kRequestDone | (sent ? kSent : 0)) << 8 * mailbox;
  }

  CanFrame mailbox_frame(uint32_t mailbox) const {
    const uint32_t at = TI0R + mailbox * kMailboxSize;
    return {.id = reg_(at + kId) & ~kRequest,
            .length = std::min(bits(reg_(at + kLength), 0, 4), 8u),
            .data = {reg_(at + kLowData), reg_(at + kHighData)}};
  }

  // ── On a bus that takes part ────────────────────────────────────────

  bool on_medium() const { return chip_.medium_of(name()) == COSTAR_MEDIUM_CAN; }

  // Join or leave the bus when the registers say so, and offer it the frames
  // that wait.  Asleep, the controller only listens.
  void take_part() {
    if (!on_medium()) return;
    const bool asleep = (reg_(MSR) & kAsleep) != 0;
    const bool takes_part = (on_bus() || asleep) && (reg_(BTR) & kLoopback) == 0 && bit_time() != 0;
    std::array<uint8_t, COSTAR_CAN_JOIN_SIZE> settings{};
    if (takes_part) {
      const uint32_t timing = reg_(BTR);
      const uint64_t quanta = 1 + (bits(timing, 16, 4) + 1) + (bits(timing, 20, 3) + 1);
      const uint64_t clocks = quanta * (bits(timing, 0, 10) + 1);
      const auto bit_rate = static_cast<uint32_t>((clock_hz() + clocks / 2) / clocks);
      for (unsigned i = 0; i < 4; ++i) settings[i] = static_cast<uint8_t>(bit_rate >> 8 * (3 - i));
      settings[8] = ((timing & kSilent) != 0 || asleep ? COSTAR_CAN_JOIN_SILENT : 0) |
                    ((reg_(MCR) & kFifoOrder) != 0 ? COSTAR_CAN_JOIN_FIFO : 0);
    }
    const bool again = joined_ && settings_ == settings;
    if (joined_ && !takes_part) {
      chip_.send_flagged(name(), {}, COSTAR_CAN_FLAGS(COSTAR_CAN_LEAVE, 0));
      offered_ = 0;
    } else if (takes_part && !again) {
      chip_.send_flagged(name(), Frame(settings.begin(), settings.end()), COSTAR_CAN_FLAGS(COSTAR_CAN_JOIN, 0));
    }
    joined_ = takes_part;
    settings_ = settings;
    if (!joined_ || !on_bus()) return;
    if ((reg_(BTR) & kSilent) != 0) {
      if (requests_ != 0) warn_once(TSR | 1, "a frame waits to be sent in silent mode: it never will be");
      return;
    }
    const uint32_t once = (reg_(MCR) & kOneShot) != 0 ? COSTAR_CAN_ONE_SHOT : 0;
    for (const uint8_t mailbox : order_) {
      if ((offered_ & bit(mailbox)) != 0) continue;
      offered_ |= bit(mailbox);
      chip_.send_flagged(name(), wire_format(mailbox_frame(mailbox)), COSTAR_CAN_FLAGS(COSTAR_CAN_OFFER, mailbox) | once);
    }
  }

  void hear(uint32_t flags, const Frame& news) {
    const uint32_t mailbox = COSTAR_CAN_SLOT(flags);
    const bool mine = mailbox < 3 && (offered_ & bit(mailbox)) != 0;
    const bool over = (flags & COSTAR_CAN_OVER) != 0;
    switch (COSTAR_CAN_KIND(flags)) {
      case COSTAR_CAN_SENT:
        if (mine) end_of_attempt(mailbox, kSent, true);
        break;
      case COSTAR_CAN_LOST:
        if (mine) end_of_attempt(mailbox, kArbitrationLost, over);
        break;
      case COSTAR_CAN_FAILED:
        if (mine) end_of_attempt(mailbox, kSendError, over);
        break;
      case COSTAR_CAN_WITHDRAWN:
        if (mine) finish_mailbox(mailbox, false);
        break;
      default: break;
    }
    take_counters(news, COSTAR_CAN_KIND(flags) == COSTAR_CAN_SENT);
  }

  void end_of_attempt(uint32_t mailbox, uint32_t result, bool over) {
    reg_(TSR) = (reg_(TSR) & ~((kSent | kArbitrationLost | kSendError) << 8 * mailbox)) | result << 8 * mailbox;
    if (over) finish_mailbox(mailbox, result == kSent);
  }

  void take_counters(const Frame& news, bool sent) {
    const uint32_t before = reg_(ESR), state = news[0], error = news[1];
    uint32_t status = (state >= COSTAR_CAN_STATE_WARNING ? kErrorWarning : 0) | (state >= COSTAR_CAN_STATE_PASSIVE ? kErrorPassive : 0) |
                      (state == COSTAR_CAN_STATE_BUS_OFF ? kBusOff : 0) | uint32_t{news[2]} << 16 | uint32_t{news[3]} << 24;
    status |= error != 0 ? error << 4 : sent ? 0 : before & kLastError;
    reg_(ESR) = status;
    const uint32_t enables = reg_(IER), risen = status & ~before;
    const bool counts = ((enables & bit(8)) != 0 && (risen & kErrorWarning) != 0) || ((enables & bit(9)) != 0 && (risen & kErrorPassive) != 0) ||
                        ((enables & bit(10)) != 0 && (risen & kBusOff) != 0) || ((enables & bit(11)) != 0 && error != 0);
    if (counts) reg_(MSR) |= kErrorInterrupt;
    if ((risen & kBusOff) != 0 && (reg_(MCR) & kAutoRecover) != 0) {
      chip_.send_flagged(name(), {}, COSTAR_CAN_FLAGS(COSTAR_CAN_RECOVER, 0));
    }
  }

  void transmit_next(Time at) {
    if (joined_ || (on_medium() && (reg_(BTR) & kLoopback) == 0)) return;
    if (sending_ != kNone || requests_ == 0 || !on_bus()) return;
    if (chip_.now() < on_bus_at_) return chip_.schedule(*this, on_bus_at_);
    const bool silent = (reg_(BTR) & kSilent) != 0, loopback = (reg_(BTR) & kLoopback) != 0;
    if (silent && !loopback) return warn_once(TSR | 1, "a frame waits to be sent in silent mode: it never will be");
    if (bit_time() == 0) return;
    sending_ = next_to_send();
    const CanFrame frame = mailbox_frame(sending_);
    const Frame bytes = wire_format(frame);
    done_at_ = time_add(at, can_length(bytes).total() * bit_time());
    chip_.schedule(*this, done_at_);
    if (!silent && !on_medium()) chip_.send(name(), bytes);
  }

  static Frame wire_format(const CanFrame& frame) {
    const bool extended = (frame.id & kExtended) != 0, remote = (frame.id & kRemote) != 0;
    const uint32_t header = (extended ? frame.id >> 3 | kWireExtended : frame.id >> 21) | (remote ? kWireRemote : 0);
    Frame bytes{static_cast<uint8_t>(header >> 24), static_cast<uint8_t>(header >> 16), static_cast<uint8_t>(header >> 8),
                static_cast<uint8_t>(header), static_cast<uint8_t>(frame.length)};
    for (uint32_t i = 0; !remote && i < frame.length; ++i) bytes.push_back(static_cast<uint8_t>(frame.data[i / 4] >> 8 * (i % 4)));
    return bytes;
  }

  std::vector<Time*> deadlines() override { return {&done_at_, &on_bus_at_}; }
  void deadlines_moved() override {
    chip_.schedule(*this, sending_ != kNone ? done_at_ : requests_ != 0 ? on_bus_at_ : kNever);
    take_part();  // on a bus that takes part: without a clock it isn't there
  }

  void on_time() override {
    if (sending_ == kNone || chip_.now() < done_at_) {
      transmit_next(chip_.now());
    } else {
      const Time end = done_at_;
      const CanFrame frame = mailbox_frame(sending_);
      finish_mailbox(sending_, true);
      sending_ = kNone;
      if ((reg_(BTR) & kLoopback) != 0) accept(frame);
      transmit_next(end);
    }
    update();
  }

  // ── Receiving ───────────────────────────────────────────────────────

  struct Match {
    unsigned fifo;
    uint32_t index;
  };

  // The filter that takes a frame, by the priorities of the manual: 32-bit
  // before 16-bit filters, lists before masks, then the lowest number.
  std::optional<Match> filter(const CanFrame& frame) const {
    const Can& owner = *master_;
    if ((owner.reg_(FMR) & 1) != 0) return std::nullopt;  // filter initialisation
    const unsigned split = bits(owner.reg_(FMR), 8, 6);
    const bool alone = this == master_ && chip_.find("can2") == nullptr;
    const unsigned first = this == master_ ? 0 : split;
    const unsigned end = this == master_ && !alone ? std::min(split, owner.banks_) : owner.banks_;
    std::optional<Match> best;
    unsigned best_rank = 0;
    std::array<uint32_t, 2> numbers{};
    const uint32_t wide = frame.id;
    const uint32_t narrow = bits(frame.id, 21, 11) << 5 | bits(frame.id, 1, 1) << 4 | bits(frame.id, 2, 1) << 3 | bits(frame.id, 18, 3);
    for (unsigned bank = first; bank < end; ++bank) {
      const bool list = bits(owner.reg_(FM1R), bank, 1) != 0;
      const bool is_wide = bits(owner.reg_(FS1R), bank, 1) != 0;
      const unsigned fifo = bits(owner.reg_(FFA1R), bank, 1);
      const std::array<uint32_t, 2> values{owner.reg_(F0R1 + 8 * bank), owner.reg_(F0R1 + 8 * bank + 4)};
      std::vector<bool> hits;
      if (is_wide && list) {
        hits = {(values[0] & ~1u) == wide, (values[1] & ~1u) == wide};
      } else if (is_wide) {
        hits = {((values[0] ^ wide) & values[1] & ~1u) == 0};
      } else if (list) {
        for (const uint32_t value : values) {
          hits.push_back(bits(value, 0, 16) == narrow);
          hits.push_back(bits(value, 16, 16) == narrow);
        }
      } else {
        for (const uint32_t value : values) hits.push_back(((bits(value, 0, 16) ^ narrow) & bits(value, 16, 16)) == 0);
      }
      const unsigned rank = 1 + (is_wide ? 2 : 0) + (list ? 1 : 0);
      const bool active = bits(owner.reg_(FA1R), bank, 1) != 0;
      for (const bool hit : hits) {
        if (hit && active && rank > best_rank) {
          best = Match{fifo, numbers[fifo]};
          best_rank = rank;
        }
        ++numbers[fifo];
      }
    }
    return best;
  }

  void accept(const CanFrame& frame) {
    const std::optional<Match> match = filter(frame);
    if (!match) return;
    Fifo& fifo = fifos_[match->fifo];
    const uint32_t status = match->fifo == 0 ? RF0R : RF1R;
    if (fifo.frames.size() == 3) {
      reg_(status) |= kOverrun;
      if ((reg_(MCR) & kLocked) != 0) return;
      fifo.frames.pop_back();  // the last one is overwritten
      fifo.match.pop_back();
    }
    const bool stamped = (reg_(MCR) & kTimeTriggered) != 0 && bit_time() != 0;
    const auto stamp = stamped ? static_cast<uint32_t>(chip_.now() / bit_time()) & 0xFFFF : 0;
    fifo.frames.push_back(frame);
    fifo.match.push_back(frame.length | (match->index & 0xFF) << 8 | stamp << 16);
    if (fifo.frames.size() == 3) reg_(status) |= kFull;
  }

  void write_fifo(unsigned index, uint32_t value) {
    const uint32_t reg = index == 0 ? RF0R : RF1R;
    reg_(reg) &= ~(value & (kFull | kOverrun));
    Fifo& fifo = fifos_[index];
    if ((value & kRelease) != 0 && !fifo.frames.empty()) {
      fifo.frames.pop_front();
      fifo.match.pop_front();
    }
  }

  void update() {
    const uint32_t enables = reg_(IER);
    const auto enabled = [&](unsigned n) { return (enables & bit(n)) != 0; };
    set_irq(0, enabled(0) && (reg_(TSR) & 0x0001'0101) != 0);
    for (unsigned f = 0; f < 2; ++f) {
      const uint32_t status = reg_(f == 0 ? RF0R : RF1R);
      const unsigned base = 1 + 3 * f;
      set_irq(1 + f, (enabled(base) && !fifos_[f].frames.empty()) || (enabled(base + 1) && (status & kFull) != 0) ||
                         (enabled(base + 2) && (status & kOverrun) != 0));
    }
    set_irq(3, (enabled(15) && (reg_(MSR) & kErrorInterrupt) != 0) ||
                   (enabled(16) && (reg_(MSR) & kWakeup) != 0) ||
                   (enabled(17) && (reg_(MSR) & kSleepInterrupt) != 0));
  }

  static constexpr uint32_t kNone = ~0u;

  const unsigned banks_;
  const std::string master_name_;
  const Can* master_ = nullptr;  // has the filter banks

  uint32_t sending_ = kNone;  // the mailbox on the bus
  Time done_at_ = kNever;
  Time on_bus_at_ = 0;
  uint32_t requests_ = 0;     // mailboxes waiting or being sent
  std::deque<uint8_t> order_;  // in which they were asked for
  std::array<Fifo, 2> fifos_;

  bool joined_ = false;  // a bus that takes part
  std::array<uint8_t, COSTAR_CAN_JOIN_SIZE> settings_{};
  uint32_t offered_ = 0;  // mailboxes that it was given
};

}  // namespace

std::unique_ptr<Peripheral> make_can(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Can>(chip, spec); }

}  // namespace costar::target::stm32
