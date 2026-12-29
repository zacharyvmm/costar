// UART0 and UART1 (datasheet 4.2; Arm PL011), on the channel device of the same
// name: a frame is one byte, sent when its stop bit is over.  Bytes that arrive
// are received one after the other at the baud rate.
//
// What the line says about a byte (costar_uart.h) is in UARTDR beside it, but
// noise, which this receiver doesn't report.  CTS counts as asserted.  With RTS
// on (UARTCR.RTSEN), bytes wait on the line while the FIFO is full.
//
// While UARTLCR_H.BRK is set the line is low, after the byte that is being sent,
// and what is in the FIFO waits.  The other side is told once: when the break is
// over, or when it has been as long as any receiver asks for.  A line that was low
// for less than a byte's time makes a byte.
//
// Unsupported: IrDA.
//
// Board: `irqs` = the interrupt; `dreq` = its first request line (TX, RX).
#include <algorithm>
#include <bit>
#include <memory>
#include <utility>
#include <vector>

#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/types.hpp"
#include "costar_uart.h"

namespace costar::target::rp2040 {

namespace {

enum : uint32_t {
  DR = 0x00, RSR = 0x04, FR = 0x18, ILPR = 0x20, IBRD = 0x24, FBRD = 0x28, LCR_H = 0x2C, CR = 0x30, IFLS = 0x34,
  IMSC = 0x38, RIS = 0x3C, MIS = 0x40, ICR = 0x44, DMACR = 0x48,
  PERIPHID0 = 0xFE0,
};
constexpr uint32_t kFifos = bit(4), kBreak = bit(0), kStickParity = bit(7);  // LCR_H
constexpr uint32_t kOn = bit(0), kIrda = bit(1), kLoopback = bit(7), kTransmits = bit(8), kReceives = bit(9),
                   kRtsFlow = bit(14);  // CR
constexpr uint32_t kReceived = bit(4), kSent = bit(5), kTimeout = bit(6), kOverrun = bit(10);  // interrupts
constexpr unsigned kFirstError = 7;            // the interrupts of the errors in DR, from framing on
constexpr uint32_t kErrors = 0xFu << kFirstError;
constexpr uint32_t kStopsOnError = bit(2);     // DMACR
constexpr uint32_t kFraming = bit(8), kParity = bit(9), kBroken = bit(10), kOverrunData = bit(11);  // DR
constexpr size_t kDepth = 32;
constexpr uint64_t kLinBreak = 13;  // bits: the longest break that a receiver waits for

class Uart final : public Model {
 public:
  Uart(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table()) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void receive(std::string_view device, Frame frame) override { receive_flagged(device, std::move(frame), 0); }
  void receive_flagged(std::string_view, Frame frame, uint32_t flags) override {
    if (!receives()) return warn_once(DR | 1, "bytes arrive while it doesn't receive");
    if (arriving_.empty()) next_arrival_ = time_add(chip_.now(), frame_time());
    const uint32_t line = flags & COSTAR_UART_FLAGS;
    for (const uint8_t byte : frame) arriving_.push_back(static_cast<uint16_t>(byte | line << 8));
    plan();
  }

 private:
  static Registers table() {
    Registers all = {{DR, "UARTDR"}, {RSR, "UARTRSR", 0, 0, 0xF}, {FR, "UARTFR", 0x90, 0}, {ILPR, "UARTILPR", 0, 0xFF},
                     {IBRD, "UARTIBRD", 0, 0xFFFF}, {FBRD, "UARTFBRD", 0, 0x3F}, {LCR_H, "UARTLCR_H", 0, 0xFF},
                     {CR, "UARTCR", 0x300, 0xFF87}, {IFLS, "UARTIFLS", 0x12, 0x3F}, {IMSC, "UARTIMSC", 0, 0x7FF},
                     {RIS, "UARTRIS", 0, 0}, {MIS, "UARTMIS", 0, 0}, {ICR, "UARTICR", 0, 0, 0x7FF},
                     {DMACR, "UARTDMACR", 0, 7}};
    static constexpr uint32_t kIds[] = {0x11, 0x10, 0x34, 0x00, 0x0D, 0xF0, 0x05, 0xB1};
    for (unsigned n = 0; n < 8; ++n) {
      all.push_back({PERIPHID0 + 4 * n, (n < 4 ? "UARTPERIPHID" : "UARTPCELLID") + std::to_string(n % 4), kIds[n], 0});
    }
    return all;
  }

  bool aliases_read() const override { return true; }
  void on_reset() override {
    to_send_.clear();
    received_.clear();
    arriving_.clear();
    sending_ends_ = next_arrival_ = timeout_at_ = low_since_ = kNever;
    raw_ = 0;
    overrun_ = held_back_ = told_ = false;
    update();
  }
  void before_reset() override { end_break(0, 0); }
  void on_state(StateIo& io) override {
    io(to_send_, received_, arriving_, shifting_, sending_ends_, next_arrival_, timeout_at_, low_since_, raw_, overrun_, held_back_,
       told_);
  }

  bool on() const { return (reg_(CR) & kOn) != 0; }
  bool transmits() const { return on() && (reg_(CR) & kTransmits) != 0; }
  bool receives() const { return on() && (reg_(CR) & kReceives) != 0 && !held_in_reset(); }
  size_t depth() const { return (reg_(LCR_H) & kFifos) != 0 ? kDepth : 1; }
  // The level that a field of IFLS stands for.
  size_t trigger(unsigned low) const {
    static constexpr size_t kLevels[] = {4, 8, 16, 24, 28, 28, 28, 28};
    return kLevels[bits(reg_(IFLS), low, 3)];
  }

  Time bits_time(uint64_t count) const {
    const uint64_t divisor = std::max<uint64_t>(uint64_t{reg_(IBRD)} * 64 + reg_(FBRD), 1);
    const uint64_t hz = clocks().hz(Clocks::kPeri);
    return hz == 0 ? kNever : ticks_to_ns(count * divisor, 4 * hz);
  }
  Time frame_time() const {
    const uint32_t line = reg_(LCR_H);
    const unsigned parity = line >> 1 & 1, stops = 1 + (line >> 3 & 1);
    return bits_time(1 + 5 + bits(line, 5, 2) + parity + stops);
  }
  // Start, data, parity and the first stop bit: a line that is low for so long is in a break.
  uint64_t break_bits() const { return 1 + 5 + bits(reg_(LCR_H), 5, 2) + (reg_(LCR_H) >> 1 & 1) + 1; }
  uint8_t data_mask() const { return static_cast<uint8_t>((1u << (5 + bits(reg_(LCR_H), 5, 2))) - 1); }

  Time break_told_at() const {
    const bool waits = low_since_ != kNever && !told_;
    return waits ? time_add(low_since_, bits_time(std::max(break_bits(), kLinBreak))) : kNever;
  }

  void plan() { chip_.schedule(*this, std::min({sending_ends_, next_arrival_, timeout_at_, break_told_at()})); }

  void on_time() override {
    const Time now = chip_.now();
    if (sending_ends_ <= now) sent();
    if (next_arrival_ <= now) arrived();
    if (break_told_at() <= now) tell_break();
    if (timeout_at_ <= now) {
      raw_ |= kTimeout;
      timeout_at_ = kNever;
    }
    update();
  }

  // The next byte goes into the shift register.
  void send_next() {
    if (sending_ends_ != kNever || !transmits()) return;
    if ((reg_(LCR_H) & kBreak) != 0) {
      if (low_since_ == kNever) low_since_ = chip_.now();
      return;
    }
    if (to_send_.empty()) return;
    const size_t before = to_send_.size(), least = depth() == 1 ? 0 : trigger(0);
    shifting_ = to_send_.front();
    to_send_.erase(to_send_.begin());
    if (before > least && to_send_.size() <= least) raw_ |= kSent;
    sending_ends_ = time_add(chip_.now(), frame_time());
  }
  void sent() {
    sending_ends_ = kNever;
    transmit(shifting_ & data_mask(), 0);
    send_next();
  }
  void transmit(uint8_t byte, uint32_t line) {
    if ((reg_(CR) & kLoopback) != 0) {
      take(byte, line);
    } else if (line != 0) {
      chip_.send_flagged(name(), {byte}, line);
    } else {
      chip_.send(name(), {byte});
    }
  }

  // The line has been low since low_since_: by the time it goes high, or is known to be in a break.
  void tell_break() {
    const uint64_t divisor = std::max<uint64_t>(uint64_t{reg_(IBRD)} * 64 + reg_(FBRD), 1);
    const uint64_t low = ns_to_ticks(chip_.now() - low_since_, 4 * clocks().hz(Clocks::kPeri)) / divisor;
    told_ = true;
    if (low >= break_bits()) {
      return transmit(0, COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(static_cast<uint32_t>(std::min<uint64_t>(low, 255))));
    }
    if (low == 0) return;  // a glitch
    // A start bit, and the rest of them are data; then it is high.
    const auto byte = static_cast<uint8_t>(0xFFu << (low - 1) & data_mask());
    const bool odd = (std::popcount(byte) & 1) != 0, even_parity = (reg_(LCR_H) & bit(2)) != 0;
    const bool expected = (reg_(LCR_H) & kStickParity) != 0 ? !even_parity : odd == even_parity;
    const bool seen = low < break_bits() - 1;  // the parity bit
    const bool wrong = (reg_(LCR_H) & bit(1)) != 0 && seen != expected;
    transmit(byte, wrong ? COSTAR_UART_PARITY : 0);
  }
  // Before the line's settings change: a break ends when it is no longer asked for, or the
  // transmitter is off.
  void end_break(uint32_t line, uint32_t control) {
    const bool goes_on = (line & kBreak) != 0 && (~control & (kOn | kTransmits)) == 0;
    if (low_since_ == kNever || goes_on) return;
    if (!told_) tell_break();
    low_since_ = kNever;
    told_ = false;
  }

  void arrived() {
    held_back_ = (reg_(CR) & kRtsFlow) != 0 && receives() && received_.size() >= depth();
    if (held_back_) {  // RTS tells the sender to wait
      next_arrival_ = kNever;
      return;
    }
    const uint8_t byte = arriving_.front() & data_mask();
    const uint32_t line = arriving_.front() >> 8;
    arriving_.erase(arriving_.begin());
    next_arrival_ = arriving_.empty() ? kNever : time_add(chip_.now(), frame_time());
    if (receives() && (reg_(CR) & kLoopback) == 0) take(byte, line);
  }
  // `line`: what is wrong with it.
  void take(uint8_t byte, uint32_t line) {
    if (received_.size() >= depth() || (line & COSTAR_UART_OVERRUN) != 0) {
      raw_ |= kOverrun;
      reg_(RSR) |= bit(3);
      overrun_ = true;
      return;
    }
    const bool parity = (line & COSTAR_UART_PARITY) != 0 && (reg_(LCR_H) & bit(1)) != 0;
    const bool is_break = (line & COSTAR_UART_BREAK) != 0, framing = (line & COSTAR_UART_FRAMING) != 0 || is_break;
    const uint32_t errors = (framing ? kFraming : 0) | (parity ? kParity : 0) | (is_break ? kBroken : 0);
    raw_ |= errors >> 8 << kFirstError;
    reg_(RSR) |= errors >> 8;
    received_.push_back(static_cast<uint16_t>(byte | errors | (overrun_ ? kOverrunData : 0)));
    overrun_ = false;
    if (received_.size() >= (depth() == 1 ? 1 : trigger(3))) raw_ |= kReceived;
    timeout_at_ = time_add(chip_.now(), bits_time(32));
  }

  void update() {
    set_irq(0, (raw_ & reg_(IMSC)) != 0);
    set_dreq(0, on() && (reg_(DMACR) & bit(1)) != 0 && to_send_.size() < depth());
    const bool stopped = (reg_(DMACR) & kStopsOnError) != 0 && (raw_ & reg_(IMSC) & kErrors) != 0;
    set_dreq(1, on() && (reg_(DMACR) & bit(0)) != 0 && !received_.empty() && !stopped);
    plan();
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg != DR || received_.empty()) return result;
    received_.erase(received_.begin());
    if (received_.size() < (depth() == 1 ? 1 : trigger(3))) raw_ &= ~kReceived;
    if (received_.empty()) {
      raw_ &= ~kTimeout;
      timeout_at_ = kNever;
    } else {
      timeout_at_ = time_add(chip_.now(), bits_time(32));
    }
    if (held_back_) arrived();
    update();
    return result;
  }
  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == DR && !received_.empty() ? std::nullopt : std::optional(kNever);
  }
  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case DR: return received_.empty() ? 0 : received_.front();
      case FR:
        return (received_.empty() ? bit(4) : 0) | (to_send_.size() >= depth() ? bit(5) : 0) |
               (received_.size() >= depth() ? bit(6) : 0) | (to_send_.empty() ? bit(7) : 0) |
               (sending_ends_ != kNever || !to_send_.empty() ? bit(3) : 0) | bit(0);
      case RIS: return raw_;
      case MIS: return raw_ & reg_(IMSC);
      case ICR: return 0;
      default: return reg_(reg);
    }
  }
  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case DR: {
        if (!transmits()) warn_once(DR | 2, "a byte is written while it doesn't transmit");
        if (to_send_.size() >= depth()) {
          warn_once(DR | 3, "a byte is written to a full FIFO, and lost");
          break;
        }
        to_send_.push_back(static_cast<uint8_t>(value));
        if (to_send_.size() > (depth() == 1 ? 0 : trigger(0))) raw_ &= ~kSent;
        break;
      }
      case RSR: reg_(RSR) = 0; break;
      case ICR: raw_ &= ~value; break;
      case CR:
        if ((value & kIrda) != 0) return unsupported("IrDA mode (UARTCR.SIREN)");
        end_break(reg_(LCR_H), value);
        reg_(CR) = value;
        if (held_back_ && receives()) arrived();  // it may not have to wait any more
        break;
      case LCR_H:
        end_break(value, reg_(CR));
        reg_(LCR_H) = value;
        break;
      default: reg_(reg) = value;
    }
    send_next();
    update();
  }

  std::vector<uint8_t> to_send_;
  std::vector<uint16_t> received_;  // with DR's error bits
  std::vector<uint16_t> arriving_;  // on the line: a byte, and above it its flags
  uint8_t shifting_ = 0;
  Time sending_ends_ = kNever;      // kNever: the shift register is empty
  Time next_arrival_ = kNever;
  Time timeout_at_ = kNever;
  Time low_since_ = kNever;         // the line, in a break
  uint32_t raw_ = 0;                // UARTRIS
  bool overrun_ = false;            // the next byte carries the flag
  bool held_back_ = false;          // the first of arriving_, by RTS
  bool told_ = false;               // the other side, of this break
};

}  // namespace

std::unique_ptr<Model> make_uart(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Uart>(chip, spec); }

}  // namespace costar::target::rp2040
