// Microsemi's CoreUARTapb, the UART of Mi-V designs, on a costar channel device
// of the same name (CoreUARTapb v5.6 handbook; where it is silent, the core's
// Verilog).
//
// It is modelled as the core is configured by default, and as Mi-V boards have
// it: programmable, without FIFOs, RXRDY after the stop bit.  Control register
// 3, which is an option, is there, as in Renode's model.
//
// A byte is a one-byte frame, sent when its start bit goes out: the wire models
// the line.  Bytes that arrive in one frame are received one after the other at
// the receiver's own bit rate, the first at once.
#include <algorithm>
#include <deque>
#include <format>
#include <stdexcept>

#include "costar/target/params.hpp"
#include "costar/target/riscv/peripherals.hpp"
#include "costar_uart.h"

namespace costar::target::riscv {

namespace {

// It has no interrupt: firmware polls.  The core's TXRDY and RXRDY pins, which a
// design may connect to an interrupt controller, aren't modelled.
//
// Parameter: clock_hz, the bus clock (66000000).
class CoreUart final : public Peripheral {
 public:
  CoreUart(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {
    ParamReader params(spec.params, spec.name);
    hz_ = params.number("clock_hz", 66'000'000);
    params.finish();
    if (hz_ == 0) throw std::invalid_argument(spec.name + ": clock_hz is 0");
    if (!spec.irqs.empty()) throw std::invalid_argument(spec.name + ": miv-coreuart has no interrupts");
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void reset() override {
    control1_ = control2_ = control3_ = received_ = receive_status_ = 0;
    holding_.reset();
    sending_ = false;
    sending_until_ = next_arrival_ = 0;
    arriving_.clear();
    update();
  }

  void state(StateIo& io) override {
    io(control1_, control2_, control3_, received_, receive_status_, holding_, sending_, sending_until_, arriving_,
       next_arrival_);
  }

  // The registers are bytes, a word apart; the rest of the word reads as 0.
  uint32_t read(uint32_t offset, unsigned width) override {
    const std::optional<uint32_t> result = value(offset);
    if (!result) {
      chip_.unsupported(std::format("{}: a {}-byte read at offset 0x{:x}", name(), width, offset));
      return 0;
    }
    if (offset == kReceiveData) receive_status_ = 0;
    return *result;
  }

  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override { return value(offset); }

  std::optional<Steady> steady(uint32_t offset, unsigned) const override {
    const std::optional<uint32_t> now = value(offset);
    if (!now || (offset == kReceiveData && receive_status_ != 0)) return std::nullopt;
    return Steady{*now};
  }

  void write(uint32_t offset, uint32_t written, unsigned width) override {
    const auto value = static_cast<uint8_t>(written);
    switch (offset) {
      case kTransmitData:
        holding_ = value;  // instead of a byte that still waits there
        if (!sending_) send_next(chip_.now());
        return update();
      case kControl1: control1_ = value; return;
      case kControl2: control2_ = value; return;
      case kControl3: control3_ = value & 7; return;
      case kReceiveData:
      case kStatus: return;  // read-only
      default: chip_.unsupported(std::format("{}: a {}-byte write of 0x{:x} at offset 0x{:x}", name(), width, written, offset));
    }
  }

  std::string register_name(uint32_t offset) const override {
    switch (offset) {
      case kTransmitData: return "TXDATA";
      case kReceiveData: return "RXDATA";
      case kControl1: return "CTRL1";
      case kControl2: return "CTRL2";
      case kStatus: return "STATUS";
      case kControl3: return "CTRL3";
      default: return "";
    }
  }

  void receive(std::string_view device, Frame frame) override { receive_flagged(device, std::move(frame), 0); }
  void receive_flagged(std::string_view, Frame frame, uint32_t flags) override {
    if (arriving_.empty()) next_arrival_ = std::max(next_arrival_, chip_.now());
    for (const uint8_t byte : frame) arriving_.push_back(byte | (flags & COSTAR_UART_FLAGS) << 8);
    on_time();
  }

  void on_time() override {
    const Time now = chip_.now();
    if (sending_ && sending_until_ <= now) {
      sending_ = false;
      if (holding_) send_next(sending_until_);
    }
    while (!arriving_.empty() && next_arrival_ <= now) {
      take(static_cast<uint8_t>(arriving_.front()), arriving_.front() >> 8);
      arriving_.pop_front();
      next_arrival_ += byte_time();
    }
    update();
  }

 private:
  static constexpr uint32_t kTransmitData = 0x00, kReceiveData = 0x04, kControl1 = 0x08, kControl2 = 0x0C, kStatus = 0x10,
                            kControl3 = 0x14;
  static constexpr uint8_t kEightBits = 1, kParity = 2, kOddParity = 4;  // CTRL2; above them, bits 12:8 of the baud value
  static constexpr uint8_t kTransmitReady = 1, kReceiveReady = 2, kParityError = 4, kOverflow = 8, kFramingError = 0x10;  // STATUS

  // A bit is 16 times the baud value + 1 clocks, and CTRL3 adds eighths to the baud value.
  Time byte_time() const {
    const unsigned bits = 1 + (eight_bits() ? 8 : 7) + (has_parity() ? 1 : 0) + 1;
    const uint64_t baud_value = control1_ | (control2_ >> 3) << 8;
    return time_of_tick(2 * bits * (8 * (baud_value + 1) + control3_), hz_);
  }
  bool eight_bits() const { return (control2_ & kEightBits) != 0; }
  bool has_parity() const { return (control2_ & kParity) != 0; }
  uint8_t data_bits(uint8_t byte) const { return eight_bits() ? byte : byte & 0x7F; }

  void send_next(Time at) {
    const uint8_t byte = data_bits(*holding_);
    holding_.reset();
    sending_ = true;
    sending_until_ = at + byte_time();
    chip_.send(name(), {byte});
  }

  // A byte is in.  `line`: what was wrong with it (costar_uart.h).
  void take(uint8_t byte, uint32_t line) {
    if ((line & COSTAR_UART_OVERRUN) != 0) {
      receive_status_ |= kOverflow;
      return;
    }
    const bool is_break = (line & COSTAR_UART_BREAK) != 0;
    if (has_parity()) {  // each byte's own, even if the byte is lost
      const bool wrong = (line & COSTAR_UART_PARITY) != 0 || (is_break && (control2_ & kOddParity) != 0);
      receive_status_ = static_cast<uint8_t>((receive_status_ & ~kParityError) | (wrong ? kParityError : 0));
    }
    if (is_break || (line & COSTAR_UART_FRAMING) != 0) receive_status_ |= kFramingError;
    if ((receive_status_ & kReceiveReady) != 0) {
      receive_status_ |= kOverflow;  // and the new byte is lost
    } else {
      received_ = data_bits(byte);
      receive_status_ |= kReceiveReady;
    }
  }

  std::optional<uint32_t> value(uint32_t offset) const {
    switch (offset) {
      case kTransmitData: return 0;
      case kReceiveData: return received_;  // the last one, if it has been read
      case kControl1: return control1_;
      case kControl2: return control2_;
      case kStatus: return receive_status_ | (holding_ ? 0 : kTransmitReady);
      case kControl3: return control3_;
      default: return std::nullopt;
    }
  }

  void update() {
    chip_.schedule(*this, std::min(sending_ ? sending_until_ : kNever, arriving_.empty() ? kNever : next_arrival_));
  }

  uint32_t hz_;

  uint8_t control1_ = 0, control2_ = 0, control3_ = 0;
  uint8_t received_ = 0;
  uint8_t receive_status_ = 0;       // STATUS without TXRDY: all of it goes when RXDATA is read
  std::optional<uint8_t> holding_;   // the byte after the one in the shift register
  bool sending_ = false;
  Time sending_until_ = 0;
  std::deque<uint32_t> arriving_;    // each with its flags above it
  Time next_arrival_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_miv_coreuart(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<CoreUart>(chip, spec);
}

}  // namespace costar::target::riscv
