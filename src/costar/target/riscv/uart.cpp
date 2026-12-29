// UARTs, each on a costar channel device of the same name.
//
// A byte is a one-byte frame, sent when its start bit goes out: the wire models
// the line.  Bytes that arrive in one frame are received one after the other at
// the receiver's own bit rate, the first at once.
#include <algorithm>
#include <deque>
#include <format>

#include "costar/target/params.hpp"
#include "costar/target/riscv/peripherals.hpp"
#include "costar_uart.h"

namespace costar::target::riscv {

namespace {

// The two shift registers, and the bytes on their way to them.
class SerialLine {
 public:
  void reset() {
    arriving_.clear();
    sending_until_ = next_arrival_ = 0;
    sending_ = false;
  }
  void state(StateIo& io) { io(arriving_, sending_until_, next_arrival_, sending_); }

  bool sending() const { return sending_; }
  void start(Time at, Time byte_time) {
    sending_ = true;
    sending_until_ = at + byte_time;
  }
  // The time the last byte ended, if it has by `now`.
  std::optional<Time> finish(Time now) {
    if (!sending_ || sending_until_ > now) return std::nullopt;
    sending_ = false;
    return sending_until_;
  }

  // `flags`: what the line says about them (costar_uart.h).
  void arrive(const Frame& bytes, uint32_t flags, Time now) {
    if (arriving_.empty()) next_arrival_ = std::max(next_arrival_, now);
    for (const uint8_t byte : bytes) arriving_.push_back(byte | flags << 8);
  }
  // A byte, and above it its flags.
  std::optional<uint32_t> take(Time now, Time byte_time) {
    if (arriving_.empty() || next_arrival_ > now) return std::nullopt;
    const uint32_t byte = arriving_.front();
    arriving_.pop_front();
    next_arrival_ += byte_time;
    return byte;
  }

  Time next_event() const {
    return std::min(sending_ ? sending_until_ : kNever, arriving_.empty() ? kNever : next_arrival_);
  }

 private:
  std::deque<uint32_t> arriving_;
  Time sending_until_ = 0;
  Time next_arrival_ = 0;
  bool sending_ = false;
};

// National's 16550A.  What the line says about a byte (costar_uart.h) is in LSR
// when the byte is the next to read.  Sending a break is unsupported, as
// firmware times it; words of fewer than 8 bits only take less time.  The modem
// lines are always asserted.
//
// `irqs`: the interrupt.  Parameters: clock_hz, the input clock (1843200);
// reg_shift, log2 of the distance between registers (0).
class Ns16550 final : public Peripheral {
 public:
  Ns16550(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    clock_hz_ = params.number("clock_hz", 1'843'200);
    reg_shift_ = params.number("reg_shift", 0);
    params.finish();
    if (clock_hz_ == 0 || reg_shift_ > 2) throw std::invalid_argument(spec.name + ": clock_hz is 0, or reg_shift over 2");
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void reset() override {
    line_.reset();
    receive_.clear();
    transmit_.clear();
    divisor_ = 1;
    interrupt_enable_ = line_control_ = modem_control_ = scratch_ = line_errors_ = 0;
    fifos_on_ = transmit_empty_pending_ = timed_out_ = false;
    trigger_ = 1;
    timeout_at_ = kNever;
    update();
  }

  void state(StateIo& io) override {
    line_.state(io);
    io(receive_, transmit_, divisor_, interrupt_enable_, line_control_, modem_control_, scratch_, line_errors_, fifos_on_,
       transmit_empty_pending_, trigger_, timeout_at_, timed_out_);
  }

  uint32_t read(uint32_t offset, unsigned) override {
    const uint32_t reg = offset >> reg_shift_;
    const uint32_t result = value(reg);
    if (reg == kData && !divisor_latch() && !receive_.empty()) {
      receive_.pop_front();
      show_errors();
      timed_out_ = false;
      timeout_at_ = receive_.empty() ? kNever : chip_.now() + kTimeoutBytes * byte_time();
    } else if (reg == kInterruptId && (result & 0xF) == kTransmitEmpty) {
      transmit_empty_pending_ = false;
    } else if (reg == kLineStatus && line_errors_ != 0) {
      line_errors_ = 0;
    } else {
      return result;  // firmware polls: nothing has changed
    }
    update();
    return result;
  }

  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override { return value(offset >> reg_shift_); }

  std::optional<Steady> steady(uint32_t offset, unsigned) const override {
    const uint32_t reg = offset >> reg_shift_;
    const bool takes_byte = reg == kData && !divisor_latch() && !receive_.empty();
    const bool clears = reg == kInterruptId ? interrupt_id() == kTransmitEmpty : reg == kLineStatus && line_errors_ != 0;
    if (takes_byte || clears) return std::nullopt;
    return Steady{value(reg)};
  }

  void write(uint32_t offset, uint32_t written, unsigned) override {
    const auto value = static_cast<uint8_t>(written);
    switch (offset >> reg_shift_) {
      case kData:
        if (divisor_latch()) {
          divisor_ = static_cast<uint16_t>((divisor_ & 0xFF00) | value);
        } else {
          transmit(value);
        }
        break;
      case kInterruptEnable:
        if (divisor_latch()) {
          divisor_ = static_cast<uint16_t>((divisor_ & 0x00FF) | value << 8);
          break;
        }
        // Enabling the transmitter's interrupt while it has room raises it.
        if ((value & kOnTransmitEmpty) != 0 && (interrupt_enable_ & kOnTransmitEmpty) == 0) {
          transmit_empty_pending_ = transmit_.empty();
        }
        interrupt_enable_ = value & 0x0F;
        break;
      case kFifoControl: control_fifos(value); break;
      case kLineControl:
        if ((value & kBreak) != 0) return chip_.unsupported(name() + ": sending a break");
        line_control_ = value;
        break;
      case kModemControl:
        if ((value & kLoopback) != 0) return chip_.unsupported(name() + ": loopback mode");
        modem_control_ = value & 0x1F;
        break;
      case kScratch: scratch_ = value; break;
    }
    update();
  }

  void receive(std::string_view device, Frame frame) override { receive_flagged(device, std::move(frame), 0); }
  void receive_flagged(std::string_view, Frame frame, uint32_t flags) override {
    line_.arrive(frame, flags, chip_.now());
    on_time();
  }

  void on_time() override {
    const Time now = chip_.now();
    if (const std::optional<Time> ended = line_.finish(now); ended && !transmit_.empty()) send_next(*ended);
    while (const std::optional<uint32_t> arrived = line_.take(now, byte_time())) {
      const uint32_t line = *arrived >> 8;
      const bool is_break = (line & COSTAR_UART_BREAK) != 0;
      const uint32_t errors = ((line & COSTAR_UART_PARITY) != 0 && (line_control_ & kParity) != 0 ? kParityError : 0) |
                              ((line & COSTAR_UART_FRAMING) != 0 || is_break ? kFramingError : 0) | (is_break ? kBroken : 0);
      const uint32_t byte = (*arrived & 0xFF) | errors << 8;
      if ((line & COSTAR_UART_OVERRUN) != 0) {
        line_errors_ |= kOverrun;
      } else if (receive_.size() >= (fifos_on_ ? kFifoSize : 1)) {
        line_errors_ |= kOverrun;
        if (!fifos_on_) receive_.back() = byte;  // without a FIFO the new byte wins
        if (!fifos_on_) show_errors();
      } else {
        receive_.push_back(byte);
        if (receive_.size() == 1) show_errors();
      }
      timeout_at_ = now + kTimeoutBytes * byte_time();
    }
    if (timeout_at_ <= now) {
      timed_out_ = true;
      timeout_at_ = kNever;
    }
    update();
  }

 private:
  enum Reg : uint32_t {
    kData = 0, kInterruptEnable = 1, kInterruptId = 2, kFifoControl = 2, kLineControl = 3, kModemControl = 4,
    kLineStatus = 5, kModemStatus = 6, kScratch = 7,
  };
  static constexpr uint8_t kOnReceived = 1, kOnTransmitEmpty = 2, kOnLineError = 4;               // IER
  static constexpr uint8_t kNoInterrupt = 1, kTransmitEmpty = 2, kReceived = 4, kLineError = 6, kTimeout = 12;  // IIR
  static constexpr uint8_t kTwoStopBits = 4, kParity = 8, kBreak = 0x40, kDivisorLatch = 0x80;    // LCR
  static constexpr uint8_t kLoopback = 0x10;                                                      // MCR
  static constexpr uint8_t kDataReady = 1, kOverrun = 2, kParityError = 4, kFramingError = 8, kBroken = 0x10,
                           kHoldingEmpty = 0x20, kAllSent = 0x40;                               // LSR
  static constexpr uint8_t kModemAsserted = 0xB0;                                                 // MSR: CTS, DSR, DCD
  static constexpr size_t kFifoSize = 16;
  static constexpr unsigned kTimeoutBytes = 4;

  bool divisor_latch() const { return (line_control_ & kDivisorLatch) != 0; }

  Time byte_time() const {
    const unsigned data_bits = 5 + (line_control_ & 3);
    const unsigned bits = 1 + data_bits + ((line_control_ & kParity) != 0) + ((line_control_ & kTwoStopBits) != 0 ? 2 : 1);
    const unsigned divisor = divisor_ == 0 ? 1 : divisor_;
    return time_of_tick(uint64_t{16} * divisor * bits, clock_hz_);
  }

  void transmit(uint8_t byte) {
    transmit_empty_pending_ = false;
    if (transmit_.size() < (fifos_on_ ? kFifoSize : 1)) transmit_.push_back(byte);  // else the byte is lost
    if (!line_.sending()) send_next(chip_.now());
  }

  void send_next(Time at) {
    const uint8_t byte = transmit_.front();
    transmit_.pop_front();
    line_.start(at, byte_time());
    chip_.send(name(), {byte});
    if (transmit_.empty()) transmit_empty_pending_ = true;
  }

  // LSR has the errors of the byte that is next.
  void show_errors() {
    if (receive_.empty()) return;
    line_errors_ |= static_cast<uint8_t>(receive_.front() >> 8);
    receive_.front() &= 0xFF;
  }

  void control_fifos(uint8_t value) {
    constexpr uint8_t kEnable = 1, kClearReceive = 2, kClearTransmit = 4;
    static constexpr uint8_t kTriggers[] = {1, 4, 8, 14};
    const bool on = (value & kEnable) != 0;
    if (on != fifos_on_ || (value & kClearReceive) != 0) {
      receive_.clear();
      timed_out_ = false;
      timeout_at_ = kNever;
    }
    if (on != fifos_on_ || (value & kClearTransmit) != 0) transmit_.clear();
    fifos_on_ = on;
    trigger_ = on ? kTriggers[value >> 6] : 1;
  }

  uint8_t interrupt_id() const {
    if ((interrupt_enable_ & kOnLineError) != 0 && line_errors_ != 0) return kLineError;
    if ((interrupt_enable_ & kOnReceived) != 0) {
      if (receive_.size() >= trigger_) return kReceived;
      if (timed_out_ && !receive_.empty()) return kTimeout;
    }
    if ((interrupt_enable_ & kOnTransmitEmpty) != 0 && transmit_empty_pending_) return kTransmitEmpty;
    return kNoInterrupt;
  }

  uint32_t value(uint32_t reg) const {
    switch (reg) {
      case kData:
        if (divisor_latch()) return divisor_ & 0xFF;
        return receive_.empty() ? 0 : receive_.front() & 0xFF;
      case kInterruptEnable: return divisor_latch() ? divisor_ >> 8 : interrupt_enable_;
      case kInterruptId: return interrupt_id() | (fifos_on_ ? 0xC0 : 0);
      case kLineControl: return line_control_;
      case kModemControl: return modem_control_;
      case kLineStatus: {
        const bool holding_empty = transmit_.empty();
        const bool all_sent = holding_empty && !line_.sending();
        return line_errors_ | (receive_.empty() ? 0 : kDataReady) | (holding_empty ? kHoldingEmpty : 0) |
               (all_sent ? kAllSent : 0);
      }
      case kModemStatus: return kModemAsserted;
      case kScratch: return scratch_;
      default: return 0;
    }
  }

  void update() {
    if (!irqs_.empty()) chip_.set_irq(irqs_[0], interrupt_id() != kNoInterrupt);
    chip_.schedule(*this, std::min(line_.next_event(), timeout_at_));
  }

  const std::vector<unsigned> irqs_;
  uint32_t clock_hz_, reg_shift_;

  SerialLine line_;
  std::deque<uint32_t> receive_;  // each with its errors in bits 8 to 15
  std::deque<uint8_t> transmit_;
  uint16_t divisor_ = 1;
  uint8_t interrupt_enable_ = 0, line_control_ = 0, modem_control_ = 0, scratch_ = 0, line_errors_ = 0;
  bool fifos_on_ = false, transmit_empty_pending_ = false;
  uint8_t trigger_ = 1;
  Time timeout_at_ = kNever;  // with bytes waiting that no one reads
  bool timed_out_ = false;
};

// The UART of SiFive's chips (FE310-G002 manual, ch. 18).  Bytes received
// while the FIFO is full are lost, as on the chip.
//
// `irqs`: the interrupt.  The input clock comes from the PRCI, or parameter
// clock_hz (16000000).
class SifiveUart final : public WordPeripheral {
 public:
  SifiveUart(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    clock_hz_ = params.number("clock_hz", 16'000'000);
    params.finish();
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }
  void set_clock(uint64_t hz) override { clock_hz_ = hz; }

  void reset() override {
    line_.reset();
    receive_.clear();
    transmit_.clear();
    transmit_control_ = receive_control_ = interrupt_enable_ = 0;
    divisor_ = kDivisorAtReset;
    update();
  }

  void state(StateIo& io) override {
    line_.state(io);
    io(clock_hz_, receive_, transmit_, transmit_control_, receive_control_, interrupt_enable_, divisor_);
  }

  // It reports nothing that is wrong with a byte.
  void receive(std::string_view device, Frame frame) override { receive_flagged(device, std::move(frame), 0); }
  void receive_flagged(std::string_view, Frame frame, uint32_t flags) override {
    line_.arrive(frame, flags, chip_.now());
    on_time();
  }

  void on_time() override {
    const Time now = chip_.now();
    if (const std::optional<Time> ended = line_.finish(now)) send_next(*ended);
    while (const std::optional<uint32_t> byte = line_.take(now, byte_time())) {
      if ((*byte >> 8 & COSTAR_UART_OVERRUN) != 0) continue;  // lost
      const bool listening = (receive_control_ & kEnable) != 0;
      if (listening && receive_.size() < kFifoSize) receive_.push_back(static_cast<uint8_t>(*byte));
    }
    update();
  }

 private:
  static constexpr uint32_t kTxdata = 0x00, kRxdata = 0x04, kTxctrl = 0x08, kRxctrl = 0x0C, kIe = 0x10, kIp = 0x14,
                            kDiv = 0x18;
  static constexpr uint32_t kFullOrEmpty = 1u << 31, kEnable = 1, kTwoStopBits = 2;
  static constexpr uint32_t kTransmitWatermark = 1, kReceiveWatermark = 2;
  static constexpr uint32_t kDivisorAtReset = 0x21E;
  static constexpr size_t kFifoSize = 8;

  Time byte_time() const {
    const unsigned bits = (transmit_control_ & kTwoStopBits) != 0 ? 11 : 10;
    return time_of_tick(uint64_t{divisor_ + 1} * bits, clock_hz_);
  }

  uint32_t pending() const {
    const bool wants_bytes = transmit_.size() < (transmit_control_ >> 16 & 7);
    const bool has_bytes = receive_.size() > (receive_control_ >> 16 & 7);
    return (wants_bytes ? kTransmitWatermark : 0) | (has_bytes ? kReceiveWatermark : 0);
  }

  std::optional<uint32_t> value(uint32_t offset) const override {
    switch (offset) {
      case kTxdata: return transmit_.size() == kFifoSize ? kFullOrEmpty : 0;
      case kRxdata: return receive_.empty() ? kFullOrEmpty : receive_.front();
      case kTxctrl: return transmit_control_;
      case kRxctrl: return receive_control_;
      case kIe: return interrupt_enable_;
      case kIp: return pending();
      case kDiv: return divisor_;
      default: return std::nullopt;
    }
  }

  std::optional<Time> steady_until(uint32_t offset) const override {
    return offset == kRxdata && !receive_.empty() ? std::nullopt : std::optional(kNever);
  }

  uint32_t read_word(uint32_t offset) override {
    const uint32_t result = *value(offset);
    if (offset == kRxdata && !receive_.empty()) {
      receive_.pop_front();
      update();
    }
    return result;
  }

  void write_word(uint32_t offset, uint32_t value) override {
    switch (offset) {
      case kTxdata:
        if (transmit_.size() < kFifoSize) transmit_.push_back(static_cast<uint8_t>(value));
        break;
      case kTxctrl: transmit_control_ = value & 0x7'0003; break;
      case kRxctrl: receive_control_ = value & 0x7'0001; break;
      case kIe: interrupt_enable_ = value & 3; break;
      case kDiv: divisor_ = value & 0xFFFF; break;
    }
    if (!line_.sending()) send_next(chip_.now());
    update();
  }

  void send_next(Time at) {
    if (transmit_.empty() || (transmit_control_ & kEnable) == 0) return;
    const uint8_t byte = transmit_.front();
    transmit_.pop_front();
    line_.start(at, byte_time());
    chip_.send(name(), {byte});
  }

  void update() {
    if (!irqs_.empty()) chip_.set_irq(irqs_[0], (pending() & interrupt_enable_) != 0);
    chip_.schedule(*this, line_.next_event());
  }

  const std::vector<unsigned> irqs_;
  uint64_t clock_hz_;

  SerialLine line_;
  std::deque<uint8_t> receive_, transmit_;
  uint32_t transmit_control_ = 0, receive_control_ = 0, interrupt_enable_ = 0;
  uint32_t divisor_ = kDivisorAtReset;
};

}  // namespace

std::unique_ptr<Peripheral> make_ns16550(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Ns16550>(chip, spec);
}
std::unique_ptr<Peripheral> make_sifive_uart(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SifiveUart>(chip, spec);
}

}  // namespace costar::target::riscv
