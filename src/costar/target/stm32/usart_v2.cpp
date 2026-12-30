// The newer USART, UART and LPUART, with ISR, ICR, RDR and TDR (F0, F3, F7, G0,
// G4, H7, L0, L4; RM0433 ch. 48-49, RM0385 ch. 31), on a costar channel device
// of the same name.
//
// A byte is a one-byte frame, sent when its start bit goes out: the wire models
// the line.  Bytes that arrive in one frame are received one after the other at
// the receiver's own bit rate, the first at once; or, if the part may wake the chip
// from stop mode (UESM), at its end, as its start bit alone can do that (CR3.WUS).
// The line is busy until the end of a byte or a break, and idle and the time-out
// count from there.
// Bit times come from BRR, PRESC and the clock that RCC selects for the part.
//
// What the line says about a byte (costar_uart.h) sets the flags that the
// receiver has for it, a break FE too, a frame after its start.  Frames carry bytes, so 9-bit data
// (without parity), automatic baud rate, smartcard, IrDA and synchronous modes
// are unsupported.  CTS is always asserted.  Swapped or inverted pins make no difference: the line has
// the same bytes.  Neither has the driver enable output (DEM) an effect.
//
// Board: `irqs` = the interrupt.  Parameters:
//   fifo          the FIFOs' depth (0: the part has none, nor PRESC)
//   prescaler     true if a part without FIFOs has PRESC (the G0's basic USARTs)
//   lpuart        BRR counts 256ths of the clock
//   loopback      TX is wired to RX
//   line_errors   adds a registers device `<name>-line`: writing register 0
//                 makes the next byte arrive with errors: 1 parity, 2 framing,
//                 4 noise
//   allow_brr_while_enabled
//                 BRR can be written while the USART is on (CR1.UE), as Renode has
//                 it.  The manuals want UE = 0 (RM0433, RM0440), so by default such
//                 a write is ignored.  A byte on its way keeps its time.
#include <algorithm>
#include <array>
#include <bit>
#include <deque>
#include <format>
#include <optional>
#include <string>
#include <utility>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"
#include "costar_uart.h"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR1 = 0x00, CR2 = 0x04, CR3 = 0x08, BRR = 0x0C, GTPR = 0x10, RTOR = 0x14, RQR = 0x18, ISR = 0x1C, ICR = 0x20,
  RDR = 0x24, TDR = 0x28, PRESC = 0x2C,
};

// CR1
constexpr uint32_t kOn = bit(0), kReceiverOn = bit(2), kTransmitterOn = bit(3), kIdleIe = bit(4), kReceivedIe = bit(5),
                   kCompleteIe = bit(6), kEmptyIe = bit(7), kParityIe = bit(8), kOddParity = bit(9), kParity = bit(10),
                   kWakeOnAddress = bit(11), k9Bits = bit(12), kMute = bit(13), kMatchIe = bit(14), kOversample8 = bit(15),
                   kTimeoutIe = bit(26), k7Bits = bit(28), kFifoOn = bit(29), kTransmitFifoEmptyIe = bit(30),
                   kReceiveFifoFullIe = bit(31), kWakesFromStop = bit(1);
// CR2
constexpr uint32_t kSynchronousSlave = bit(0), k7BitAddress = bit(4), kLongBreak = bit(5), kBreakIe = bit(6),
                   kClockOut = bit(11), kLin = bit(14), kInvertData = bit(18), kMsbFirst = bit(19), kAutoBaud = bit(20), kTimeoutOn = bit(23);
// CR3
constexpr uint32_t kErrorIe = bit(0), kIrda = bit(1), kHalfDuplex = bit(3), kSmartcard = bit(5), kDmaReceive = bit(6),
                   kDmaTransmit = bit(7), kRtsFlow = bit(8), kCtsFlow = bit(9), kCtsIe = bit(10), kNoOverrun = bit(12),
                   kDmaStopsOnError = bit(13), kWakeupIe = bit(22), kTransmitThresholdIe = bit(23),
                   kReceiveThresholdIe = bit(28);
// RQR
constexpr uint32_t kSendBreak = bit(1), kBeMute = bit(2), kFlushReceived = bit(3), kFlushTransmit = bit(4);
// ISR.  The errors are ICR's bits, too.
constexpr uint32_t kParityError = bit(0), kFramingError = bit(1), kNoise = bit(2), kOverrun = bit(3), kIdle = bit(4),
                   kReceived = bit(5), kComplete = bit(6), kEmpty = bit(7), kBreak = bit(8), kCtsLevel = bit(10), kTimeout = bit(11),
                   kBusy = bit(16), kMatch = bit(17), kBreakWanted = bit(18), kMuted = bit(19), kWakeup = bit(20), kTransmitterReady = bit(21),
                   kReceiverReady = bit(22), kTransmitFifoEmpty = bit(23), kReceiveFifoFull = bit(24),
                   kReceiveThreshold = bit(26), kTransmitThreshold = bit(27);
constexpr uint32_t kByteErrors = kParityError | kFramingError | kNoise;
constexpr uint32_t kReceiveErrors = kByteErrors | kOverrun;
constexpr uint32_t kClearedByIcr = kReceiveErrors | kIdle | kComplete | kBreak | kTimeout | kMatch | kWakeup;
constexpr uint32_t kTransmitFifoEmptyClear = bit(5);  // in ICR

// What firmware may change while the USART is on: interrupts, DMA, and what
// starts or stops one side.  The rest "can only be written when UE = 0".
constexpr uint32_t kFreeInCr1 = kOn | kWakesFromStop | kReceiverOn | kTransmitterOn | kIdleIe | kReceivedIe | kCompleteIe |
                                kEmptyIe | kParityIe | kMute | kMatchIe | kTimeoutIe | bit(27) | kTransmitFifoEmptyIe |
                                kReceiveFifoFullIe;
constexpr uint32_t kFreeInCr2 = kBreakIe | kTimeoutOn | 0xFF00'0000;
constexpr uint32_t kFreeInCr3 = kErrorIe | kDmaReceive | kDmaTransmit | kCtsIe | kWakeupIe | bit(24) | 0xFE80'0000;

Registers table(const PeripheralSpec& spec) {
  Registers all = {{CR1, "CR1"}, {CR2, "CR2"}, {CR3, "CR3"}, {BRR, "BRR"}, {RQR, "RQR"},
                   {ISR, "ISR", kEmpty | kComplete}, {ICR, "ICR"}, {RDR, "RDR"}, {TDR, "TDR"}};
  if (!flag_param(spec, "lpuart", false)) all.insert(all.end(), {{GTPR, "GTPR"}, {RTOR, "RTOR"}});
  if (int_param(spec, "fifo", 0) > 0 || flag_param(spec, "prescaler", false)) all.push_back({PRESC, "PRESC"});
  return all;
}

uint8_t mirrored(uint8_t data) {
  uint8_t result = 0;
  for (unsigned i = 0; i < 8; ++i) result = static_cast<uint8_t>(result << 1 | (data >> i & 1));
  return result;
}

class UsartV2 final : public Model {
 public:
  UsartV2(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(spec)),
        depth_(static_cast<size_t>(int_param(spec, "fifo", 0))),
        lpuart_(flag_param(spec, "lpuart", false)),
        loopback_(flag_param(spec, "loopback", false)),
        line_errors_(flag_param(spec, "line_errors", false)),
        brr_while_on_(flag_param(spec, "allow_brr_while_enabled", false)) {}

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
    if (reg == 0) next_errors_ = value & kByteErrors;
  }

 private:
  // A received byte with the errors it came with.
  struct Received {
    uint16_t data;
    uint16_t errors;
  };

  void connect() override {
    transmit_dma_.connect(chip_, name() + "_tx");
    receive_dma_.connect(chip_, name() + "_rx");
  }

  bool has_own_clock() const override { return true; }
  void on_reset() override {
    stop_working();
    line_.clear();
    begins_ = line_free_ = next_receive_ = 0;
    ignored_brr_.reset();
    transmit_dma_.reset();
    receive_dma_.reset();
    if (working_hz() != 0) kernel_hz_ = working_hz();
  }

  void on_state(StateIo& io) override {
    io(line_, next_errors_, to_send_, received_, last_received_, shift_, shifting_, sending_break_, sent_at_, begins_, line_free_,
       next_receive_, break_ends_, busy_until_, idle_at_, timeout_at_, held_back_, kernel_hz_, ignored_brr_);
    transmit_dma_.state(io);
    receive_dma_.state(io);
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case ISR: return status();
      case RDR: return received_.empty() ? last_received_ : received_.front().data;
      case RQR: case ICR: return 0;
      default: return reg_(reg);
    }
  }

  std::optional<Time> steady_until(uint32_t reg) const override { return reg == RDR ? std::nullopt : std::optional(kNever); }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg == RDR && !received_.empty()) {
      last_received_ = received_.front().data;
      received_.pop_front();
      show_errors();
      room_made();
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CR1: write_control(value); break;
      case CR2:
        value = allowed(CR2, value, kFreeInCr2);
        if (lpuart_) value &= ~(kTimeoutOn | kLin | kLongBreak | kBreakIe);  // it has neither
        if ((value & (kClockOut | kSynchronousSlave)) != 0) return unsupported("synchronous mode (CR2.CLKEN, SLVEN)");
        if ((value & kAutoBaud) != 0) return unsupported("automatic baud rate detection (CR2.ABREN)");
        reg_(CR2) = value;
        if ((value & kTimeoutOn) == 0) timeout_at_ = kNever;
        schedule_next();
        break;
      case CR3:
        value = allowed(CR3, value, kFreeInCr3);
        if ((value & kSmartcard) != 0) return unsupported("smartcard mode (CR3.SCEN)");
        if ((value & kIrda) != 0) return unsupported("IrDA mode (CR3.IREN)");
        reg_(CR3) = value;
        break;
      case BRR: write_divider(value & (lpuart_ ? 0xF'FFFF : 0xFFFF)); break;
      case PRESC: reg_(PRESC) = allowed(PRESC, value & 0xF, 0); break;
      case RQR: write_request(value); break;
      case ICR:
        reg_(ISR) &= ~(value & kClearedByIcr);
        if ((value & kTransmitFifoEmptyClear) != 0) reg_(ISR) &= ~kTransmitFifoEmpty;
        break;
      case TDR: write_data(value); break;
      case ISR: case RDR: break;
      default: reg_(reg) = value;
    }
    update();
  }

  // `value` for a register of which, while the USART is on, only the bits in
  // `free` can change.
  uint32_t allowed(uint32_t reg, uint32_t value, uint32_t free) {
    if ((reg_(CR1) & kOn) == 0 || ((reg_(reg) ^ value) & ~free) == 0) return value;
    warn_once(reg | 1, register_name(reg) + "'s configuration is written while the USART is on (CR1.UE): ignored");
    return (reg_(reg) & ~free) | (value & free);
  }

  void write_divider(uint32_t value) {
    ignored_brr_.reset();
    if ((reg_(CR1) & kOn) == 0 || brr_while_on_ || value == reg_(BRR)) {
      reg_(BRR) = value;
      return;
    }
    ignored_brr_ = value;
    warn_once(BRR | 1, std::format("BRR = 0x{:x} is written while the USART is on (CR1.UE): ignored, it stays 0x{:x} "
                                   "(allow_brr_while_enabled = true accepts it)", value, reg_(BRR)));
  }

  // Why there is no bit rate.
  std::string no_bit_rate() const {
    if (!ignored_brr_) return "without a bit rate (BRR is 0)";
    return std::format("without a bit rate (BRR is 0: the write of 0x{:x} was ignored, as the USART was on, CR1.UE; "
                       "allow_brr_while_enabled = true accepts it)", *ignored_brr_);
  }

  void write_control(uint32_t value) {
    const uint32_t before = reg_(CR1);
    if ((value & kOn) != 0) value = allowed(CR1, value, kFreeInCr1);
    if (depth_ == 0) value &= ~(kFifoOn | kTransmitFifoEmptyIe | kReceiveFifoFullIe);
    reg_(CR1) = value;
    const bool on = (value & kOn) != 0;
    const bool works = on && (value & (kTransmitterOn | kReceiverOn)) != 0;
    if (works && word_bits() - parity_bits() == 9) return unsupported("9-bit data without parity (CR1.M)");
    if (!on && (before & kOn) != 0) {
      stop_working();
      return schedule_next();
    }
    if ((before & ~value & kReceiverOn) != 0) {
      give_up_frame();
      schedule_next();
    }
    if (on && (before & kOn) == 0 && fifo()) reg_(ISR) |= kTransmitFifoEmpty;
    if ((value & kMute) == 0) reg_(ISR) &= ~kMuted;
    if ((value & kWakesFromStop) == 0) reg_(ISR) &= ~kWakeup;
    send_next(chip_.now());
  }

  void write_request(uint32_t value) {
    if ((value & kSendBreak) != 0) {
      reg_(ISR) |= kBreakWanted;
      send_next(chip_.now());
    }
    if ((value & kBeMute) != 0 && (reg_(CR1) & kMute) != 0) reg_(ISR) |= kMuted;
    if ((value & kFlushReceived) != 0) {
      received_.clear();
      room_made();
    }
    if ((value & kFlushTransmit) != 0) {
      to_send_.clear();
      if (!shifting_) reg_(ISR) |= kComplete;
      if (fifo()) reg_(ISR) |= kTransmitFifoEmpty;
    }
  }

  // Nothing is left of what was going on.
  void stop_working() {
    to_send_.clear();
    received_.clear();
    shifting_ = sending_break_ = false;
    sent_at_ = kNever;
    give_up_frame();
    held_back_ = false;
    reg_(ISR) = kComplete;
  }

  // ISR: what follows from the state of the two sides, and the latched flags.
  uint32_t status() const {
    const uint32_t control = reg_(CR1);
    uint32_t flags = reg_(ISR);
    const auto show = [&flags](bool when, uint32_t flag) { flags |= when ? flag : 0; };
    show(!received_.empty(), kReceived);
    show(to_send_.size() < std::max<size_t>(fifo() ? depth_ : 1, 1), kEmpty);
    const bool frame_comes = (!line_.empty() && !held_back_) || (shifting_ && hears_itself());
    show(busy_until_ != kNever || (frame_comes && receiving()), kBusy);
    show((reg_(CR3) & kCtsFlow) != 0, kCtsLevel);
    if ((control & kOn) == 0) return flags;
    show((control & kTransmitterOn) != 0, kTransmitterReady);
    show((control & kReceiverOn) != 0, kReceiverReady);
    if (!fifo()) return flags;
    show(received_.size() > depth_, kReceiveFifoFull);
    show(received_.size() >= threshold(bits(reg_(CR3), 25, 3)), kReceiveThreshold);
    show(depth_ - to_send_.size() >= threshold(bits(reg_(CR3), 29, 3)), kTransmitThreshold);
    return flags;
  }

  // ── The FIFOs ───────────────────────────────────────────────────────

  bool fifo() const { return (reg_(CR1) & kFifoOn) != 0; }
  // One byte waits in RDR, in front of the FIFO.
  size_t receive_room() const { return fifo() ? depth_ + 1 : 1; }

  // RXFTCFG and TXFTCFG, in bytes.
  size_t threshold(uint32_t setting) const {
    static constexpr std::array<size_t, 8> kEighths{1, 2, 4, 6, 7, 8, 8, 8};
    return std::max<size_t>(depth_ * kEighths[setting] / 8, 1);
  }

  // ── Bit times ───────────────────────────────────────────────────────

  // By stop mode, which only UESM lets it work through.
  bool bus_stopped() const { return clock_hz() == 0; }
  uint64_t working_hz() const {
    if (bus_stopped() && (reg_(CR1) & kWakesFromStop) == 0) return 0;
    return rcc() != nullptr ? rcc()->running_kernel(*this) : clock_hz();
  }

  bool has_clock() const override { return working_hz() != 0; }
  // The bytes on the line come all the same, and are lost (take_from_line).
  std::vector<Time*> deadlines() override { return {&sent_at_, &break_ends_, &busy_until_, &idle_at_, &timeout_at_}; }
  void deadlines_moved() override { schedule_next(); }

  unsigned word_bits() const {
    const bool nine = (reg_(CR1) & k9Bits) != 0, seven = (reg_(CR1) & k7Bits) != 0;
    return seven ? 7 : nine ? 9 : 8;
  }
  unsigned parity_bits() const { return (reg_(CR1) & kParity) != 0 ? 1 : 0; }

  // `half_bits` halves of a bit.
  Time bit_times(uint64_t half_bits) const {
    static constexpr std::array<unsigned, 16> kPrescalers{1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256, 256, 256, 256, 256};
    const uint64_t prescaler = has(PRESC) ? kPrescalers[reg_(PRESC)] : 1;
    const uint64_t brr = reg_(BRR);
    if (kernel_hz_ == 0 || brr == 0) return 0;
    if (lpuart_) return ticks_to_ns(half_bits * brr * prescaler, 2 * 256 * kernel_hz_);
    if ((reg_(CR1) & kOversample8) == 0) return ticks_to_ns(half_bits * brr * prescaler, 2 * kernel_hz_);
    const uint64_t divider = (brr & 0xFFF0) | (brr & 7) << 1;
    return ticks_to_ns(half_bits * divider * prescaler, 4 * kernel_hz_);
  }

  // Start, data with parity, stop.
  Time frame_time() const {
    static constexpr unsigned kStopHalves[] = {2, 1, 4, 3};
    return bit_times(2 + 2 * word_bits() + kStopHalves[bits(reg_(CR2), 12, 2)]);
  }

  // ── Transmitting ────────────────────────────────────────────────────

  bool transmitting() const { return (~reg_(CR1) & (kOn | kTransmitterOn)) == 0; }
  bool receiving() const { return (~reg_(CR1) & (kOn | kReceiverOn)) == 0 && works(); }

  uint32_t data_mask() const { return (1u << (word_bits() - parity_bits())) - 1; }

  // Between TDR or RDR and the line: DATAINV and MSBFIRST.
  uint8_t on_the_line(uint32_t data) const {
    const uint32_t mask = data_mask() & 0xFF;
    uint8_t result = static_cast<uint8_t>(data & mask);
    if ((reg_(CR2) & kInvertData) != 0) result ^= static_cast<uint8_t>(mask);
    if ((reg_(CR2) & kMsbFirst) != 0) result = static_cast<uint8_t>(mirrored(result) >> (8 - std::popcount(mask)));
    return result;
  }

  void write_data(uint32_t data) {
    if (!transmitting()) return warn_once(TDR | 1, "TDR is written while the transmitter is off: the byte is lost");
    const size_t room = fifo() ? depth_ : 1;
    if (to_send_.size() == room) {
      warn_once(TDR | 2, "TDR is written while there is no room (ISR.TXE): a byte is lost");
      to_send_.pop_back();
    }
    to_send_.push_back(static_cast<uint8_t>(data));
    reg_(ISR) &= ~(kComplete | kTransmitFifoEmpty);
    send_next(chip_.now());
  }

  // A break goes before the data that waits.
  void send_next(Time at) {
    if (shifting_ || !transmitting() || !works()) return;
    if ((reg_(ISR) & kBreakWanted) != 0) {
      start_break(at);
    } else if (!to_send_.empty()) {
      start_frame(at);
    }
  }

  void start_frame(Time at) {
    if (frame_time() == 0) return unsupported("sends " + no_bit_rate());
    shift_ = to_send_.front();
    to_send_.pop_front();
    if (to_send_.empty() && fifo()) reg_(ISR) |= kTransmitFifoEmpty;
    shifting_ = true;
    sent_at_ = time_add(at, frame_time());
    chip_.send(name(), {on_the_line(shift_)});
    schedule_next();
  }

  // Zeros for as long as a frame, or for 13 bits in LIN mode, and then two high
  // bits.  Whoever hears it, this USART too, is told as it begins.
  void start_break(Time at) {
    if (frame_time() == 0) return unsupported("sends a break " + no_bit_rate());
    const unsigned low = (reg_(CR2) & kLin) != 0 ? 13 : 1 + word_bits() + 1;
    shifting_ = sending_break_ = true;
    reg_(ISR) &= ~kComplete;
    sent_at_ = time_add(at, bit_times(2 * (low + 2)));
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
    const bool was_break = std::exchange(sending_break_, false);
    if (was_break) {
      reg_(ISR) &= ~kBreakWanted;
    } else if (hears_itself()) {
      start_bit();
      receive_byte(on_the_line(shift_), 0, end);
    }
    send_next(end);  // back to back
    if (!shifting_) reg_(ISR) |= kComplete;
  }

  // ── Receiving ───────────────────────────────────────────────────────

  // A frame arrives as its start bit does, and those that arrive together follow
  // each other.  The line is low during a break, so its byte (0, with FE) comes
  // a frame after that, LBDF when the line goes high, and only then the next frame.
  // Other bytes are there at once, unless the start bit has to wake the chip first.
  void next_begins(Time at) {
    begins_ = std::max(at, line_free_);
    const bool is_break = (line_.front() >> 8 & COSTAR_UART_BREAK) != 0;
    const bool at_its_end = receiving() && (is_break || wakes_from_stop());  // one without a clock is lost at once
    next_receive_ = time_add(begins_, at_its_end ? frame_time() : 0);
    if (receiving() && !rts_waits()) {  // the line isn't idle any more
      if (idle_at_ >= begins_) idle_at_ = kNever;
      if (timeout_at_ >= begins_) timeout_at_ = kNever;
    }
    start_bit();
  }

  // When the line is high for good after a frame that began then.
  Time high_after(Time begins, uint32_t line) const {
    const uint32_t low = (line & COSTAR_UART_BREAK) != 0 ? COSTAR_UART_BREAK_LENGTH(line) : 0;
    return time_add(begins, std::max(frame_time(), bit_times(2 * uint64_t{low})));
  }

  // RTS tells the sender to wait.
  bool rts_waits() const { return (reg_(CR3) & kRtsFlow) != 0 && received_.size() >= receive_room(); }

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
    line_free_ = time_add(high, (line & COSTAR_UART_BREAK) != 0 ? bit_times(2) : 0);  // its delimiter
    return {static_cast<uint8_t>(front), line, high};
  }

  // The receiver is switched off: a frame that has begun is lost, and what was to come of it and
  // of the one before.  Those after it are received if the receiver is on again as they begin.
  void give_up_frame() {
    break_ends_ = busy_until_ = idle_at_ = timeout_at_ = kNever;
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

  // What wakes the chip, by CR3.WUS: an address, a start bit, or a byte that was received.
  // WUF comes in run mode as well, but its interrupt only in stop mode (RM0351, 40.5.17).
  enum class WakesBy : uint32_t { Address = 0, StartBit = 2, Byte = 3 };
  bool wakes_from_stop() const { return (reg_(CR1) & kWakesFromStop) != 0; }
  void wake_up_by(WakesBy what) {
    const bool chosen = bits(reg_(CR3), 20, 2) == static_cast<uint32_t>(what);
    if (chosen && wakes_from_stop()) reg_(ISR) |= kWakeup;
  }
  void start_bit() {
    if (receiving() && (reg_(ISR) & kMuted) == 0) wake_up_by(WakesBy::StartBit);
  }

  // RTOF comes two samples of the line after RTOR's bits: a start bit just then is in time (RM0410, RTOF).
  Time patience() const {
    const Time two_samples = bit_times(1) / ((reg_(CR1) & kOversample8) != 0 ? 2 : 4);
    return time_add(bit_times(2 * uint64_t{bits(reg_(RTOR), 0, 24)}), two_samples);
  }

  // BUSY lasts until `high`, and idle and the time-out count from there.
  void receive_byte(uint8_t on_line, uint32_t line, Time high) {
    if (!receiving()) return warn_once(CR1 | 2, "a byte arrives while the receiver is off: it is lost");
    busy_until_ = high;
    idle_at_ = time_add(high, frame_time());
    timeout_at_ = (reg_(CR2) & kTimeoutOn) != 0 ? time_add(high, patience()) : kNever;
    const bool is_break = (line & COSTAR_UART_BREAK) != 0;
    if (is_break && is_lin_break(COSTAR_UART_BREAK_LENGTH(line))) break_ends_ = high;
    const uint32_t data = on_the_line(on_line);
    if (stays_mute(data)) return;
    if (is_own_address(data)) wake_up_by(WakesBy::Address);
    wake_up_by(WakesBy::Byte);
    if (data == (bits(reg_(CR2), 24, 8) & data_mask())) reg_(ISR) |= kMatch;
    const bool lost_on_line = (line & COSTAR_UART_OVERRUN) != 0;
    if (received_.size() >= receive_room() || lost_on_line) {
      if ((reg_(CR3) & kNoOverrun) == 0) {
        reg_(ISR) |= kOverrun;  // what was received before stays
        return;
      }
      if (lost_on_line) return;
      received_.pop_back();
    }
    const uint32_t errors = ((line & COSTAR_UART_PARITY) != 0 && parity_bits() != 0 ? kParityError : 0) |
                            ((line & COSTAR_UART_FRAMING) != 0 || is_break ? kFramingError : 0) |
                            ((line & COSTAR_UART_NOISE) != 0 ? kNoise : 0);
    received_.push_back({static_cast<uint16_t>(data | parity_of(data) << (word_bits() - 1)), static_cast<uint16_t>(errors)});
    show_errors();
  }

  // Of 10 zeros or, with LBDL, 11; a length of 0 isn't known.
  bool is_lin_break(uint32_t bits_low) const {
    const uint32_t wanted = (reg_(CR2) & kLongBreak) != 0 ? 11 : 10;
    return (reg_(CR2) & kLin) != 0 && (bits_low == 0 || bits_low >= wanted);
  }

  // The errors of the byte that RDR has.
  void show_errors() {
    if (received_.empty()) return;
    reg_(ISR) |= received_.front().errors;
    received_.front().errors = 0;
  }

  uint32_t parity_of(uint32_t data) const {
    if (parity_bits() == 0) return 0;
    const bool odd_ones = std::popcount(data) % 2 != 0;
    return odd_ones != ((reg_(CR1) & kOddParity) != 0) ? 1 : 0;
  }

  // A byte with its top bit set and the part of ADD that ADDM7 says.
  bool is_own_address(uint32_t data) const {
    const uint32_t mark = (data_mask() + 1) >> 1;
    const uint32_t compared = (reg_(CR2) & k7BitAddress) != 0 ? mark - 1 : 0xF;
    return (data & mark) != 0 && ((data ^ bits(reg_(CR2), 24, 8)) & compared) == 0;
  }

  // With WAKE, a byte whose top bit is set is an address: this node's ends mute
  // mode, another begins it.
  bool stays_mute(uint32_t data) {
    if ((reg_(CR1) & kMute) == 0) return false;
    const uint32_t mark = (data_mask() + 1) >> 1;
    if ((reg_(CR1) & kWakeOnAddress) != 0 && (data & mark) != 0) {
      if (is_own_address(data)) reg_(ISR) = (reg_(ISR) & ~kMuted) | kMatch; else reg_(ISR) |= kMuted;
    }
    return (reg_(ISR) & kMuted) != 0;
  }

  void line_idle() {
    idle_at_ = kNever;
    if ((reg_(ISR) & kMuted) != 0) {
      if ((reg_(CR1) & kWakeOnAddress) == 0) reg_(ISR) &= ~kMuted;
      return;  // waking up doesn't set IDLE
    }
    reg_(ISR) |= kIdle;
  }

  // Firmware took a byte: one that RTS held back can come.
  void room_made() {
    if (held_back_) {
      begins_ = next_receive_ = std::max(next_receive_, chip_.now());
      take_from_line();
    }
    update();
  }

  // ── Time and interrupts ─────────────────────────────────────────────

  void schedule_next() {
    const Time receive_at = line_.empty() || held_back_ ? kNever : std::max(next_receive_, chip_.now());
    chip_.schedule(*this, std::min({sent_at_, receive_at, break_ends_, busy_until_, idle_at_, timeout_at_}));
  }

  void on_time() override {
    const Time now = chip_.now();
    if (sent_at_ <= now) frame_sent();
    const bool more = !line_.empty() && !held_back_;
    if (more && next_receive_ <= now) take_from_line();
    if (break_ends_ <= now) {
      break_ends_ = kNever;
      reg_(ISR) |= kBreak;
    }
    if (busy_until_ <= now) busy_until_ = kNever;
    if (idle_at_ <= now) line_idle();
    if (timeout_at_ <= now) {
      timeout_at_ = kNever;
      reg_(ISR) |= kTimeout;
    }
    schedule_next();
    update();
  }

  void on_clock() override { clocks_changed(); }

  void clocks_changed() override {
    if (!works()) return;
    kernel_hz_ = working_hz();
    send_next(chip_.now());
    schedule_next();
    update();
  }

  void update() {
    const uint32_t control = reg_(CR1), control3 = reg_(CR3);
    const uint32_t flags = status();
    const auto active = [&](uint32_t flag, bool enabled) { return enabled && (flags & flag) != 0; };
    const bool line =
        active(kEmpty, (control & kEmptyIe) != 0) || active(kComplete, (control & kCompleteIe) != 0) ||
        active(kReceived | kOverrun, (control & kReceivedIe) != 0) || active(kIdle, (control & kIdleIe) != 0) ||
        active(kParityError, (control & kParityIe) != 0) || active(kMatch, (control & kMatchIe) != 0) ||
        active(kTimeout, (control & kTimeoutIe) != 0) || active(kBreak, (reg_(CR2) & kBreakIe) != 0) ||
        active(kTransmitFifoEmpty, (control & kTransmitFifoEmptyIe) != 0) ||
        active(kReceiveFifoFull, (control & kReceiveFifoFullIe) != 0) ||
        active(kFramingError | kNoise | kOverrun, (control3 & kErrorIe) != 0) ||
        active(kWakeup, (control3 & kWakeupIe) != 0 && bus_stopped()) ||
        active(kReceiveThreshold, (control3 & kReceiveThresholdIe) != 0) ||
        active(kTransmitThreshold, (control3 & kTransmitThresholdIe) != 0);
    set_irq(0, line && (control & kOn) != 0);
    const bool stopped_by_error = (control3 & kDmaStopsOnError) != 0 && (flags & kReceiveErrors) != 0;
    transmit_dma_.set(transmitting() && (control3 & kDmaTransmit) != 0 && (status() & kEmpty) != 0);
    receive_dma_.set((control3 & kDmaReceive) != 0 && !stopped_by_error && !received_.empty());
  }

  const size_t depth_;
  const bool lpuart_, loopback_, line_errors_, brr_while_on_;
  DmaRequest transmit_dma_, receive_dma_;

  std::deque<uint32_t> line_;  // arrived, not yet received: a byte, and above it its flags
  uint32_t next_errors_ = 0;
  std::deque<uint8_t> to_send_;     // TDR, or the transmit FIFO
  std::deque<Received> received_;   // RDR, and the receive FIFO behind it
  uint32_t last_received_ = 0;      // what RDR goes on to show
  uint8_t shift_ = 0;
  bool shifting_ = false;
  bool sending_break_ = false;
  Time sent_at_ = kNever;
  Time begins_ = 0;           // the start bit of the first in line_
  Time line_free_ = 0;        // the next one's, at the earliest
  Time next_receive_ = 0;     // when the first in line_ is received
  Time break_ends_ = kNever;  // of one that LIN mode detects
  Time busy_until_ = kNever;  // the end of the last frame that was received
  Time idle_at_ = kNever;
  Time timeout_at_ = kNever;  // RTOR
  bool held_back_ = false;    // by RTS
  uint64_t kernel_hz_ = 0;    // the last rate that it worked with
  std::optional<uint32_t> ignored_brr_;  // the last write to BRR, if the USART was on and it had no effect
};

}  // namespace

std::unique_ptr<Peripheral> make_usart_v2(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<UsartV2>(chip, spec);
}

}  // namespace costar::target::stm32
