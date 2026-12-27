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
// Every transmission is acknowledged and there are no bus errors.  Controllers
// that start at the same instant don't arbitrate: the wire queues their frames.
// CAN FD frames on the bus are ignored.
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

#include "costar/target/stm32/types.hpp"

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
constexpr uint32_t kInitRequest = bit(0), kSleepRequest = bit(1), kFifoOrder = bit(2), kLocked = bit(3), kAutoWake = bit(5),
                   kTimeTriggered = bit(7), kReset = bit(15);
// MSR
constexpr uint32_t kInInit = bit(0), kAsleep = bit(1), kWakeup = bit(3), kSleepInterrupt = bit(4);
// TSR, for mailbox 0; the others' are 8 and 16 bits higher.
constexpr uint32_t kRequestDone = bit(0), kSent = bit(1), kAbort = bit(7);
constexpr uint32_t kTsrFlags = 0x000F'0F0F;
// RFxR
constexpr uint32_t kPending = 3, kFull = bit(3), kOverrun = bit(4), kRelease = bit(5);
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

// The bits a frame takes on the bus, from its first to the end of the
// intermission after it.
unsigned bits_on_bus(const CanFrame& frame) {
  std::vector<bool> sent;
  const auto put = [&](uint32_t value, unsigned count) {
    for (unsigned i = count; i-- > 0;) sent.push_back((value >> i & 1) != 0);
  };
  const bool extended = (frame.id & kExtended) != 0;
  const bool remote = (frame.id & kRemote) != 0;
  put(0, 1);  // start of frame
  put(bits(frame.id, 21, 11), 11);
  if (extended) {
    put(3, 2);  // SRR, IDE
    put(bits(frame.id, 3, 18), 18);
    put(remote ? 4 : 0, 3);  // RTR, r1, r0
  } else {
    put(remote ? 4 : 0, 3);  // RTR, IDE, r0
  }
  put(frame.length, 4);
  for (unsigned i = 0; !remote && i < std::min(frame.length, 8u); ++i) put(frame.data[i / 4] >> 8 * (i % 4) & 0xFF, 8);
  uint32_t crc = 0;
  for (const bool sent_bit : sent) {
    const bool invert = sent_bit != ((crc & 0x4000) != 0);
    crc = (crc << 1 & 0x7FFF) ^ (invert ? 0x4599 : 0);
  }
  put(crc, 15);
  // After five equal bits comes an opposite one, which counts for the next five.
  unsigned stuffed = 0, run = 0;
  bool last = true;
  for (const bool sent_bit : sent) {
    run = sent_bit == last ? run + 1 : 1;
    last = sent_bit;
    if (run == 5) {
      ++stuffed;
      last = !last;
      run = 1;
    }
  }
  constexpr unsigned kDelimitersAckEndAndIntermission = 1 + 2 + 7 + 3;
  return static_cast<unsigned>(sent.size()) + stuffed + kDelimitersAckEndAndIntermission;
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

  void receive(std::string_view, Frame bytes) override {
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
      }
      return update();  // the frame that wakes it is lost
    }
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
    sending_ = kNone;
    done_at_ = kNever;
    on_bus_at_ = 0;
    requests_ = 0;
    order_ = {};
    for (Fifo& fifo : fifos_) fifo = {};
  }

  void on_state(StateIo& io) override {
    io(sending_, done_at_, on_bus_at_, requests_, order_);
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
    if (is_fifo(reg) || reg == ESR) return;
    if (reg >= TI0R && reg < RI0R) {
      write_mailbox(reg, value);
    } else {
      switch (reg) {
        case MCR:
          if ((value & kReset) != 0) return reset();
          reg_(MCR) = value & 0x1'00FF;
          change_mode();
          break;
        case MSR: reg_(MSR) &= ~(value & 0x1C); break;
        case TSR: write_transmit_status(value); break;
        case RF0R: case RF1R: write_fifo(reg == RF0R ? 0 : 1, value); break;
        case BTR:
          if ((reg_(MSR) & kInInit) == 0) warn_once(BTR | 1, "BTR is written outside initialisation mode: ignored");
          else reg_(BTR) = value;
          break;
        default: reg_(reg) = value;
      }
    }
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
    if (!sleep && !init && (was_in_init || was_asleep)) on_bus_at_ = chip_.now() + 11 * bit_time();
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
      if ((value & kAbort << 8 * m) != 0 && waiting) finish_mailbox(m, false);
    }
  }

  void finish_mailbox(uint32_t mailbox, bool sent) {
    requests_ &= ~bit(mailbox);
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

  void transmit_next(Time at) {
    if (sending_ != kNone || requests_ == 0 || !on_bus()) return;
    if (chip_.now() < on_bus_at_) return chip_.schedule(*this, on_bus_at_);
    const bool silent = (reg_(BTR) & kSilent) != 0, loopback = (reg_(BTR) & kLoopback) != 0;
    if (silent && !loopback) return warn_once(TSR | 1, "a frame waits to be sent in silent mode: it never will be");
    if (bit_time() == 0) return;
    sending_ = next_to_send();
    const CanFrame frame = mailbox_frame(sending_);
    done_at_ = at + bits_on_bus(frame) * bit_time();
    chip_.schedule(*this, done_at_);
    if (!silent) chip_.send(name(), wire_format(frame));
  }

  static Frame wire_format(const CanFrame& frame) {
    const bool extended = (frame.id & kExtended) != 0, remote = (frame.id & kRemote) != 0;
    const uint32_t header = (extended ? frame.id >> 3 | kWireExtended : frame.id >> 21) | (remote ? kWireRemote : 0);
    Frame bytes{static_cast<uint8_t>(header >> 24), static_cast<uint8_t>(header >> 16), static_cast<uint8_t>(header >> 8),
                static_cast<uint8_t>(header), static_cast<uint8_t>(frame.length)};
    for (uint32_t i = 0; !remote && i < frame.length; ++i) bytes.push_back(static_cast<uint8_t>(frame.data[i / 4] >> 8 * (i % 4)));
    return bytes;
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
    set_irq(3, (enabled(16) && (reg_(MSR) & kWakeup) != 0) || (enabled(17) && (reg_(MSR) & kSleepInterrupt) != 0));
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
};

}  // namespace

std::unique_ptr<Peripheral> make_can(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Can>(chip, spec); }

}  // namespace costar::target::stm32
