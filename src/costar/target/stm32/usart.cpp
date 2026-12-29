// USART and UART (RM0090 ch. 30), on a costar channel device of the same name.
//
// A byte is a one-byte frame, sent when its start bit goes out: the wire models
// the line.  Bytes that arrive in one frame are received one after the other at
// the receiver's own bit rate, the first at once.  The line is busy
// until the end of a byte or a break, and idle counts from there.  Bit times come
// from BRR and the bus clock.
//
// What the line says about a byte (costar_uart.h) sets the flags that the
// receiver has for it, a break FE too, a frame after its start.  Frames carry bytes, so 9-bit data
// (without parity), smartcard and synchronous modes are unsupported.  CTS is
// always asserted.
//
// Board: `irqs` = the interrupt.  Parameters:
//   loopback      TX is wired to RX
//   line_errors   adds a registers device `<name>-line`: writing register 0
//                 makes the next byte arrive with errors: 1 parity, 2 framing,
//                 4 noise
#include <algorithm>
#include <deque>
#include <format>
#include <utility>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/types.hpp"
#include "costar_uart.h"

namespace costar::target::stm32 {

namespace {

enum : uint32_t { SR = 0x00, DR = 0x04, BRR = 0x08, CR1 = 0x0C, CR2 = 0x10, CR3 = 0x14, GTPR = 0x18 };

// SR
constexpr uint32_t kParityError = bit(0), kFramingError = bit(1), kNoise = bit(2), kOverrun = bit(3), kIdle = bit(4),
                   kReceived = bit(5), kComplete = bit(6), kEmpty = bit(7), kBreak = bit(8), kCts = bit(9);
// Cleared by reading SR, then DR.
constexpr uint32_t kReadToClear = kParityError | kFramingError | kNoise | kOverrun | kIdle;
// CR1
constexpr uint32_t kSendBreak = bit(0), kMute = bit(1), kReceiverOn = bit(2), kTransmitterOn = bit(3), kIdleIe = bit(4),
                   kReceivedIe = bit(5), kCompleteIe = bit(6), kEmptyIe = bit(7), kParityIe = bit(8), kOddParity = bit(9),
                   kParity = bit(10), kWakeOnAddress = bit(11), k9Bits = bit(12), kOn = bit(13), kOversample8 = bit(15);
// CR2
constexpr uint32_t kLongBreak = bit(5), kBreakIe = bit(6), kClockOut = bit(11), kLin = bit(14);
// CR3
constexpr uint32_t kErrorIe = bit(0), kHalfDuplex = bit(3), kSmartcard = bit(5), kDmaReceive = bit(6),
                   kDmaTransmit = bit(7), kRtsFlow = bit(8), kCtsIe = bit(10);

class Usart final : public Model {
 public:
  Usart(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{SR, "SR", kEmpty | kComplete}, {DR, "DR"}, {BRR, "BRR"}, {CR1, "CR1"}, {CR2, "CR2"}, {CR3, "CR3"},
               {GTPR, "GTPR"}}),
        loopback_(flag_param(spec, "loopback", false)),
        line_errors_(flag_param(spec, "line_errors", false)) {}

  std::vector<DeviceSpec> devices() const override {
    std::vector<DeviceSpec> all{{.name = name(), .kind = DeviceKind::Channel}};
    if (line_errors_) all.push_back({.name = name() + "-line", .kind = DeviceKind::Registers});
    return all;
  }

  void receive(std::string_view device, Frame frame) override { receive_flagged(device, std::move(frame), 0); }
  void receive_flagged(std::string_view, Frame frame, uint32_t flags) override {
    if (frame.empty()) return;
    const bool begins = line_.empty();
    for (const uint8_t byte : frame) line_.push_back(byte | flags << 8);
    if (begins) next_begins(chip_.now());
    take_from_line();
  }

  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg == 0) next_errors_ = value & (kParityError | kFramingError | kNoise);
  }

 private:
  void connect() override {
    transmit_dma_.connect(chip_, name() + "_tx");
    receive_dma_.connect(chip_, name() + "_rx");
  }

  void on_reset() override {
    status_read_ = 0;
    shifting_ = sending_break_ = false;
    sent_at_ = kNever;
    holding_ = 0;
    received_ = 0;
    line_.clear();
    begins_ = line_free_ = next_receive_ = 0;
    break_ends_ = idle_at_ = kNever;
    held_back_ = false;
    transmit_dma_.reset();
    receive_dma_.reset();
  }

  void on_state(StateIo& io) override {
    io(line_, next_errors_, status_read_, holding_, shift_, received_, shifting_, sending_break_, sent_at_, begins_, line_free_,
       next_receive_, break_ends_, idle_at_, held_back_, rate_);
    transmit_dma_.state(io);
    receive_dma_.state(io);
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override { return reg == DR ? received_ : reg_(reg); }

  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool first_look = reg == SR && status_read_ != reg_(SR);  // reading DR clears what was seen
    return reg == DR || first_look ? std::nullopt : std::optional(kNever);
  }

  uint32_t on_read(uint32_t reg) override {
    if (reg == SR) {
      status_read_ = reg_(SR);
    } else if (reg == DR) {
      reg_(SR) &= ~(status_read_ & kReadToClear) & ~kReceived;
      status_read_ &= ~kReadToClear;
      const uint32_t data = received_;
      update();
      if (held_back_) {
        begins_ = next_receive_ = std::max(next_receive_, chip_.now());
        take_from_line();
      }
      return data;
    }
    return reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case SR: reg_(SR) &= value | ~(kReceived | kComplete | kBreak | kCts); break;
      case DR: write_data(static_cast<uint8_t>(value)); break;
      case CR1: write_control(value); break;
      case CR2:
        if ((value & kClockOut) != 0) return unsupported("synchronous mode (CR2.CLKEN)");
        reg_(CR2) = value;
        break;
      case CR3:
        if ((value & kSmartcard) != 0) return unsupported("smartcard mode (CR3.SCEN)");
        reg_(CR3) = value;
        break;
      default: reg_(reg) = value & 0xFFFF;
    }
    update();
  }

  void write_control(uint32_t value) {
    const uint32_t before = reg_(CR1);
    reg_(CR1) = value;
    const bool on = (value & kOn) != 0 && (value & (kTransmitterOn | kReceiverOn)) != 0;
    if (on && (value & k9Bits) != 0 && (value & kParity) == 0) return unsupported("9-bit data without parity (CR1.M)");
    if ((before & kOn) != 0 && (value & kOn) == 0) {
      shifting_ = sending_break_ = false;
      sent_at_ = kNever;
      reg_(CR1) &= ~kSendBreak;
      reg_(SR) |= kEmpty | kComplete;
    }
    const bool stops_receiving = (~before & (kOn | kReceiverOn)) == 0 && (~value & (kOn | kReceiverOn)) != 0;
    if (stops_receiving) give_up_frame();
    if (((before ^ value) & (kOn | kReceiverOn)) != 0) schedule_next();
    if ((reg_(CR1) & kSendBreak) != 0 && transmitting() && !shifting_) start_break(chip_.now());
  }

  // ── Bit times ───────────────────────────────────────────────────────

  // Half bits in a frame: start, data with parity, stop.
  unsigned half_bits() const {
    static constexpr unsigned kStop[] = {2, 1, 4, 3};
    return 2 + 2 * ((reg_(CR1) & k9Bits) != 0 ? 9 : 8) + kStop[bits(reg_(CR2), 12, 2)];
  }

  // Clock cycles per bit.
  uint32_t divisor() const {
    const uint32_t brr = reg_(BRR);
    return (reg_(CR1) & kOversample8) != 0 ? ((brr & ~0xFu) + ((brr & 7) << 1)) / 2 : brr;
  }

  Time frame_time() const {
    if (rate_ == 0 || divisor() == 0) return 0;
    return ticks_to_ns(uint64_t{half_bits()} * divisor(), 2 * rate_);
  }

  Time bits_time(unsigned count) const { return ticks_to_ns(uint64_t{count} * divisor(), rate_); }

  // ── Transmitting ────────────────────────────────────────────────────

  bool transmitting() const { return (~reg_(CR1) & (kOn | kTransmitterOn)) == 0; }
  bool receiving() const { return (~reg_(CR1) & (kOn | kReceiverOn)) == 0 && works(); }

  // With 7 data bits, the 8th is the parity.
  uint8_t data_mask() const { return (reg_(CR1) & (k9Bits | kParity)) == kParity ? 0x7F : 0xFF; }

  void write_data(uint8_t data) {
    if ((status_read_ & kComplete) != 0) reg_(SR) &= ~kComplete;
    status_read_ &= ~kComplete;
    if (!transmitting()) return warn_once(DR | 1, "DR is written while the transmitter is off: the byte is lost");
    if ((reg_(SR) & kEmpty) == 0) warn_once(DR | 2, "DR is written before the last byte was taken (TXE): that one is lost");
    holding_ = data;
    reg_(SR) &= ~kEmpty;
    if (!shifting_) start_frame(chip_.now());
  }

  void start_frame(Time at) {
    if (frame_time() == 0) return unsupported("sends without a bit rate (BRR is 0)");
    shift_ = holding_ & data_mask();
    shifting_ = true;
    reg_(SR) = (reg_(SR) | kEmpty) & ~kComplete;
    sent_at_ = time_add(at, frame_time());
    chip_.send(name(), {shift_});
    schedule_next();
  }

  // A frame of zeros and no stop bit, of 13 bits in LIN mode; then a high bit.
  // Whoever hears it, this USART too, is told as it begins.
  void start_break(Time at) {
    if (frame_time() == 0) return unsupported("sends a break without a bit rate (BRR is 0)");
    const unsigned low = (reg_(CR2) & kLin) != 0 ? 13 : (reg_(CR1) & k9Bits) != 0 ? 11 : 10;
    shifting_ = sending_break_ = true;
    reg_(SR) &= ~kComplete;
    sent_at_ = time_add(at, bits_time(low + 1));
    const uint32_t flags = COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(low);
    chip_.send_flagged(name(), {0}, flags);
    if (hears_itself()) receive_flagged(name(), {0}, flags);
    schedule_next();
  }

  bool hears_itself() const { return loopback_ || (reg_(CR3) & kHalfDuplex) != 0; }

  void frame_sent() {
    const Time end = sent_at_;
    sent_at_ = kNever;
    shifting_ = false;
    if (std::exchange(sending_break_, false)) {
      reg_(CR1) &= ~kSendBreak;
    } else if (hears_itself()) {
      receive_byte(shift_, 0, end);
    }
    if ((reg_(CR1) & kSendBreak) != 0 && transmitting()) {
      start_break(end);
    } else if ((reg_(SR) & kEmpty) == 0 && transmitting()) {
      start_frame(end);  // back to back
    } else {
      reg_(SR) |= kComplete;
    }
  }

  // ── Receiving ───────────────────────────────────────────────────────

  // A frame arrives as its start bit does, and those that arrive together follow
  // each other.  The line is low during a break, so its byte (0, with FE) comes
  // a frame after that, LBD when the line goes high, and only then the next frame.
  // Other bytes are there at once.
  void next_begins(Time at) {
    begins_ = std::max(at, line_free_);
    const bool is_break = (line_.front() >> 8 & COSTAR_UART_BREAK) != 0;
    next_receive_ = time_add(begins_, is_break && receiving() ? frame_time() : 0);  // one without a clock is lost at once
    if (receiving() && !rts_waits() && idle_at_ >= begins_) idle_at_ = kNever;
  }

  // When the line is high for good after a frame that began then.
  Time high_after(Time begins, uint32_t line) const {
    const uint32_t low = (line & COSTAR_UART_BREAK) != 0 ? COSTAR_UART_BREAK_LENGTH(line) : 0;
    return time_add(begins, std::max(frame_time(), low != 0 ? bits_time(low) : 0));
  }

  // RTS tells the sender to wait.
  bool rts_waits() const { return (reg_(CR3) & kRtsFlow) != 0 && (reg_(SR) & kReceived) != 0; }

  // A frame leaves line_, with what is wrong with it (COSTAR_UART_*) and when the line is high after it.
  struct Arrived {
    uint8_t byte;
    uint32_t line;
    Time high;
  };
  Arrived next_arrived() {
    const uint32_t front = line_.front(), line = front >> 8 | next_errors_;
    line_.pop_front();
    next_errors_ = 0;
    const Time high = high_after(begins_, line);
    line_free_ = time_add(high, (line & COSTAR_UART_BREAK) != 0 ? bits_time(1) : 0);  // its delimiter
    return {static_cast<uint8_t>(front), line, high};
  }

  // The receiver is switched off: a frame that has begun is lost, and what was to come of it and
  // of the one before.  Those after it are received if the receiver is on again as they begin.
  void give_up_frame() {
    break_ends_ = idle_at_ = kNever;
    if (line_.empty() || held_back_ || begins_ > chip_.now()) return;
    next_arrived();
    if (!line_.empty()) next_begins(line_free_);
  }

  // Receive what is due of the bytes that have arrived.
  void take_from_line() {
    held_back_ = false;
    while (!line_.empty() && next_receive_ <= chip_.now()) {
      held_back_ = rts_waits();
      if (held_back_) break;
      const Arrived frame = next_arrived();
      receive_byte(frame.byte, frame.line, frame.high);
      if (!line_.empty()) next_begins(line_free_);
    }
    schedule_next();
    update();
  }

  // Idle counts from `high`.
  void receive_byte(uint8_t data, uint32_t line, Time high) {
    if (!receiving()) return warn_once(CR1 | 1, "a byte arrives while the receiver is off: it is lost");
    idle_at_ = time_add(high, frame_time());
    if ((reg_(CR1) & kMute) != 0 && !wakes(data)) return;
    const uint32_t low = COSTAR_UART_BREAK_LENGTH(line);
    const bool is_break = (line & COSTAR_UART_BREAK) != 0;
    if (is_break && (reg_(CR2) & kLin) != 0 && (low == 0 || low >= ((reg_(CR2) & kLongBreak) != 0 ? 11 : 10))) {
      break_ends_ = high;
    }
    if ((reg_(SR) & kReceived) != 0 || (line & COSTAR_UART_OVERRUN) != 0) {
      reg_(SR) |= kOverrun;  // DR keeps the older byte
      return;
    }
    const uint32_t errors = ((line & COSTAR_UART_PARITY) != 0 && (reg_(CR1) & kParity) != 0 ? kParityError : 0) |
                            ((line & COSTAR_UART_FRAMING) != 0 || is_break ? kFramingError : 0) |
                            ((line & COSTAR_UART_NOISE) != 0 ? kNoise : 0);
    received_ = data & data_mask();
    if (data_mask() == 0x7F) received_ |= parity_bit(received_) << 7;
    if ((reg_(CR1) & (k9Bits | kParity)) == (k9Bits | kParity)) received_ |= parity_bit(received_) << 8;
    reg_(SR) |= kReceived | errors;
  }

  uint32_t parity_bit(uint32_t data) const {
    const bool odd_ones = __builtin_parity(data) != 0;
    return odd_ones != ((reg_(CR1) & kOddParity) != 0) ? 1 : 0;
  }

  // In mute mode, an address byte (MSB set) with this node's address ends it.
  bool wakes(uint8_t data) {
    const bool addressed = (reg_(CR1) & kWakeOnAddress) != 0 && (data & 0x80) != 0 && (data & 0xF) == bits(reg_(CR2), 0, 4);
    if (addressed) reg_(CR1) &= ~kMute;
    return addressed;
  }

  void line_idle() {
    idle_at_ = kNever;
    if ((reg_(CR1) & kMute) != 0) {
      if ((reg_(CR1) & kWakeOnAddress) == 0) reg_(CR1) &= ~kMute;
      return;  // waking up doesn't set IDLE
    }
    reg_(SR) |= kIdle;
  }

  // ── Time and interrupts ─────────────────────────────────────────────

  void schedule_next() {
    const Time receive_at = line_.empty() || held_back_ ? kNever : std::max(next_receive_, chip_.now());
    chip_.schedule(*this, std::min({sent_at_, receive_at, break_ends_, idle_at_}));
  }

  void on_time() override {
    const Time now = chip_.now();
    if (sent_at_ <= now) frame_sent();
    const bool more = !line_.empty() && !held_back_;
    if (more && next_receive_ <= now) take_from_line();
    if (break_ends_ <= now) {
      break_ends_ = kNever;
      reg_(SR) |= kBreak;
    }
    if (idle_at_ <= now) line_idle();
    schedule_next();
    update();
  }

  // The bytes on the line come also while the clock is off, and are lost (take_from_line).
  std::vector<Time*> deadlines() override { return {&sent_at_, &break_ends_, &idle_at_}; }
  void deadlines_moved() override { schedule_next(); }

  void on_clock() override {
    if (works()) rate_ = clock_hz();
    update();
  }

  void update() {
    const uint32_t status = reg_(SR);
    const uint32_t control = reg_(CR1);
    const auto active = [&](uint32_t flags, uint32_t enable) { return (status & flags) != 0 && (control & enable) != 0; };
    const bool errors = (status & (kFramingError | kNoise | kOverrun)) != 0 &&
                        (~reg_(CR3) & (kErrorIe | kDmaReceive)) == 0;
    const bool line = active(kEmpty, kEmptyIe) || active(kComplete, kCompleteIe) || active(kIdle, kIdleIe) ||
                      active(kReceived | kOverrun, kReceivedIe) || active(kParityError, kParityIe) || errors ||
                      ((status & kBreak) != 0 && (reg_(CR2) & kBreakIe) != 0) ||
                      ((status & kCts) != 0 && (reg_(CR3) & kCtsIe) != 0);
    set_irq(0, line && (control & kOn) != 0);
    transmit_dma_.set(transmitting() && (reg_(CR3) & kDmaTransmit) != 0 && (reg_(SR) & kEmpty) != 0);
    receive_dma_.set((reg_(CR3) & kDmaReceive) != 0 && (reg_(SR) & kReceived) != 0);
  }

  const bool loopback_, line_errors_;
  DmaRequest transmit_dma_, receive_dma_;

  std::deque<uint32_t> line_;  // arrived, not yet received: a byte, and above it its flags
  uint32_t next_errors_ = 0;
  uint32_t status_read_ = 0;  // SR as last read, for flags cleared by SR, then DR
  uint8_t holding_ = 0;       // DR of the transmitter
  uint8_t shift_ = 0;
  uint32_t received_ = 0;     // DR of the receiver
  bool shifting_ = false;
  bool sending_break_ = false;
  Time sent_at_ = kNever;
  Time begins_ = 0;           // the start bit of the first in line_
  Time line_free_ = 0;        // the next one's, at the earliest
  Time next_receive_ = 0;     // when the first in line_ is received
  Time break_ends_ = kNever;  // of one that LIN mode detects
  Time idle_at_ = kNever;
  bool held_back_ = false;    // by RTS
  uint64_t rate_ = 0;         // of its clock, when that last ran
};

}  // namespace

std::unique_ptr<Peripheral> make_usart(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Usart>(chip, spec);
}

}  // namespace costar::target::stm32
