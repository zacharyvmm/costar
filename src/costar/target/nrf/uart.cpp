// UART and UARTE, which share an address: ENABLE says which one it is.  On a
// costar channel device of the same name.
//
// A byte is a one-byte frame, sent when its start bit goes out: the wire models
// the line.  Bytes that arrive in one frame are received one after the other at
// the receiver's own bit rate, the first at once.  With hardware flow control,
// RTS holds the sender back while the receiver has no room or is off; CTS is
// always asserted.  What the line says about a byte (costar_uart.h) is in
// ERRORSRC, but noise, which this receiver doesn't report.
//
// Parameters:
//   loopback   TX is wired to RX
//   easydma    false: UART only; true (the default): UART and UARTE
#include <algorithm>
#include <deque>
#include <format>

#include "costar/target/nrf/types.hpp"
#include "costar_uart.h"

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  STARTRX = 0x000, STOPRX = 0x004, STARTTX = 0x008, STOPTX = 0x00C, SUSPEND = 0x01C, FLUSHRX = 0x02C,
  CTS = 0x100, NCTS = 0x104, RXDRDY = 0x108, ENDRX = 0x110, TXDRDY = 0x11C, ENDTX = 0x120, ERROR = 0x124, RXTO = 0x144,
  RXSTARTED = 0x14C, TXSTARTED = 0x150, TXSTOPPED = 0x158,
  ERRORSRC = 0x480, PSEL_RTS = 0x508, PSEL_TXD = 0x50C, PSEL_CTS = 0x510, PSEL_RXD = 0x514, RXD = 0x518, TXD = 0x51C,
  BAUDRATE = 0x524, RXD_PTR = 0x534, RXD_MAXCNT = 0x538, RXD_AMOUNT = 0x53C, TXD_PTR = 0x544, TXD_MAXCNT = 0x548,
  TXD_AMOUNT = 0x54C, CONFIG = 0x56C,
};
constexpr uint32_t kUart = 4, kUarte = 8;  // ENABLE
constexpr uint32_t kOverrun = bit(0), kParityError = bit(1), kFraming = bit(2), kBreak = bit(3);  // ERRORSRC
constexpr uint32_t kFlowControl = bit(0);  // CONFIG
constexpr size_t kFifo = 6;                // bytes received but not yet read or stored
constexpr unsigned kStopFrames = 4;        // a stopped receiver still takes this many
constexpr uint32_t kNotConnected = ~0u;

const Registers kRegisters{
    {STARTRX, "TASKS_STARTRX"}, {STOPRX, "TASKS_STOPRX"}, {STARTTX, "TASKS_STARTTX"}, {STOPTX, "TASKS_STOPTX"},
    {SUSPEND, "TASKS_SUSPEND"}, {FLUSHRX, "TASKS_FLUSHRX"}, {CTS, "EVENTS_CTS"}, {NCTS, "EVENTS_NCTS"},
    {RXDRDY, "EVENTS_RXDRDY"}, {ENDRX, "EVENTS_ENDRX"}, {TXDRDY, "EVENTS_TXDRDY"}, {ENDTX, "EVENTS_ENDTX"},
    {ERROR, "EVENTS_ERROR"}, {RXTO, "EVENTS_RXTO"}, {RXSTARTED, "EVENTS_RXSTARTED"}, {TXSTARTED, "EVENTS_TXSTARTED"},
    {TXSTOPPED, "EVENTS_TXSTOPPED"}, {ERRORSRC, "ERRORSRC"}, {ENABLE, "ENABLE"}, {PSEL_RTS, "PSEL.RTS", kNotConnected},
    {PSEL_TXD, "PSEL.TXD", kNotConnected}, {PSEL_CTS, "PSEL.CTS", kNotConnected}, {PSEL_RXD, "PSEL.RXD", kNotConnected},
    {RXD, "RXD"}, {TXD, "TXD"}, {BAUDRATE, "BAUDRATE", 0x0400'0000}, {RXD_PTR, "RXD.PTR"}, {RXD_MAXCNT, "RXD.MAXCNT"},
    {RXD_AMOUNT, "RXD.AMOUNT"}, {TXD_PTR, "TXD.PTR"}, {TXD_MAXCNT, "TXD.MAXCNT"}, {TXD_AMOUNT, "TXD.AMOUNT"},
    {CONFIG, "CONFIG"}};

class Uart final : public Model {
 public:
  Uart(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, kRegisters,
              {{3, CTS, STARTRX}, {4, NCTS, STOPRX}, {5, ENDRX, STARTRX}, {6, ENDRX, STOPRX}}),
        loopback_(param<bool>("loopback", false)),
        easydma_(param<bool>("easydma", true)) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void receive(std::string_view, Frame frame) override { arrive(frame, 0); }
  void receive_flagged(std::string_view, Frame frame, uint32_t flags) override { arrive(frame, flags); }

 private:
  // A buffer that EasyDMA fills or empties.
  struct Buffer {
    bool active = false;
    uint32_t address = 0, size = 0, position = 0;
    bool done() const { return position >= size; }
  };

  bool dma() const { return reg_(ENABLE) == kUarte; }
  bool on() const { return reg_(ENABLE) != 0; }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    if (reg == RXD) return fifo_.empty() ? last_read_ : fifo_.front();
    return reg_(reg);
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == RXD ? std::nullopt : std::optional(kNever);  // reading RXD takes a byte
  }

  uint32_t on_read(uint32_t reg) override {
    if (reg != RXD || dma() || fifo_.empty()) return value(reg);
    last_read_ = fifo_.front();
    fifo_.pop_front();
    if (!fifo_.empty()) event(RXDRDY);  // the next byte moves to RXD
    take_from_line();
    return last_read_;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case ENABLE: return enable(value & 0xF);
      case TXD: return write_data(static_cast<uint8_t>(value));
      case RXD: case RXD_AMOUNT: case TXD_AMOUNT: return;
      case ERRORSRC: reg_(ERRORSRC) &= ~value; return;
      case RXD_MAXCNT: case TXD_MAXCNT: reg_(reg) = value & 0xFFFF; return;
      default: reg_(reg) = value;
    }
  }

  void enable(uint32_t value) {
    if (value != 0 && value != kUart && value != kUarte) return unsupported(std::format("ENABLE = {}", value));
    if (value == kUarte && !easydma_) return unsupported("ENABLE = 8 (UARTE), which this chip doesn't have here");
    if (value == reg_(ENABLE)) return;
    reg_(ENABLE) = value;
    stop_at_once();
  }

  void on_task(uint32_t task) override {
    if (!on()) return warn_once(task | 2, register_name(task) + " while ENABLE is 0 does nothing");
    switch (task) {
      case STARTTX: return start_transmitter();
      case STOPTX: return stop_transmitter();
      case STARTRX: return start_receiver();
      case STOPRX: return stop_receiver();
      case FLUSHRX: return flush();
      case SUSPEND:
        stop_transmitter();
        return stop_receiver();
      default: return;
    }
  }

  // ── Bit times ───────────────────────────────────────────────────────

  Time frame_time() const {
    const uint64_t rate = reg_(BAUDRATE);
    if (rate == 0) return 0;
    const bool parity = bits(reg_(CONFIG), 1, 3) != 0;
    const bool second_stop_bit = bits(reg_(CONFIG), 4, 1) != 0;
    const uint64_t frame_bits = 10u + parity + second_stop_bit;
    // A bit takes 2^32 / BAUDRATE cycles of 16 MHz.
    return (frame_bits << 32) * (kNsPerSecond / 1'000'000) / (rate * (kClockHz / 1'000'000));
  }

  // ── Transmitting ────────────────────────────────────────────────────

  void start_transmitter() {
    transmitting_ = true;
    if (!dma()) return;
    if (transmit_.active) return warn_once(STARTTX | 1, "TASKS_STARTTX before EVENTS_ENDTX: ignored");
    transmit_ = {true, reg_(TXD_PTR), reg_(TXD_MAXCNT), 0};
    event(TXSTARTED);
    if (!shifting_) next_byte(chip_.now());
    schedule_next();
  }

  void stop_transmitter() {
    if (!dma()) {
      transmitting_ = false;
      return;
    }
    if (shifting_) {
      stopping_ = true;  // after this byte
    } else {
      transmitter_stopped();
    }
  }

  void transmitter_stopped() {
    transmitting_ = stopping_ = false;
    if (transmit_.active) end_transfer();
    event(TXSTOPPED);
  }

  void end_transfer() {
    reg_(TXD_AMOUNT) = transmit_.position;
    transmit_.active = false;
    event(ENDTX);
  }

  void write_data(uint8_t data) {
    if (dma() || !transmitting_) return warn_once(TXD | 1, "TXD is written while the transmitter is off: the byte is lost");
    if (shifting_) {
      if (loaded_) warn_once(TXD | 2, "TXD is written before EVENTS_TXDRDY: a byte is lost");
      holding_ = data;
      loaded_ = true;
      return;
    }
    send_byte(data, chip_.now());
    schedule_next();
  }

  void send_byte(uint8_t data, Time at) {
    if (frame_time() == 0) return unsupported("sends without a bit rate (BAUDRATE is 0)");
    shifting_ = true;
    shift_ = data;
    sent_at_ = at + frame_time();
    if (reg_(PSEL_TXD) != kNotConnected) chip_.send(name(), {data});
  }

  // What goes out next, if there is anything.
  void next_byte(Time at) {
    if (!dma()) {
      if (loaded_ && transmitting_) send_byte(holding_, at);
      loaded_ = false;
      return;
    }
    if (!transmit_.active) return;
    if (transmit_.done()) return end_transfer();
    uint8_t data = 0;
    if (!dma_read(transmit_.address + transmit_.position, {&data, 1})) return;
    ++transmit_.position;
    send_byte(data, at);
  }

  void byte_sent() {
    const Time end = sent_at_;
    sent_at_ = kNever;
    shifting_ = false;
    if (loopback_ && reg_(PSEL_TXD) != kNotConnected) arrive({&shift_, 1}, 0);
    event(TXDRDY);
    if (stopping_) return transmitter_stopped();
    if (!shifting_) next_byte(end);  // back to back
  }

  // ── Receiving ───────────────────────────────────────────────────────

  void arrive(std::span<const uint8_t> bytes, uint32_t flags) {
    if (line_.empty()) next_receive_ = std::max(next_receive_, chip_.now());
    for (const uint8_t byte : bytes) line_.push_back(byte | flags << 8);
    take_from_line();
  }

  void start_receiver() {
    receiving_ = true;
    receiver_off_at_ = kNever;
    if (dma()) {
      receive_ = {true, reg_(RXD_PTR), reg_(RXD_MAXCNT), 0};
      event(RXSTARTED);
      store_fifo();
    }
    take_from_line();
  }

  void stop_receiver() {
    if (!receiving_ || receiver_off_at_ != kNever) return;
    receiver_off_at_ = chip_.now() + kStopFrames * frame_time();
    schedule_next();
  }

  void receiver_stopped() {
    receiver_off_at_ = kNever;
    if (receive_.active) end_buffer();
    // ENDRX's shortcut to STARTRX has turned the receiver on again: no RXTO.
    if (receive_.active) return;
    receiver_off_at_ = kNever;  // its shortcut to STOPRX has nothing to stop
    receiving_ = false;
    event(RXTO);
  }

  void end_buffer() {
    reg_(RXD_AMOUNT) = receive_.position;
    receive_.active = false;
    event(ENDRX);
  }

  // Move what the receiver took after its buffer ended into a new one.  Without
  // any, the chip doesn't say RXSTARTED and leaves RXD.AMOUNT as it was, which
  // Nordic's drivers rely on.
  void flush() {
    if (!dma() || receiving_) return;
    if (fifo_.empty()) return event(ENDRX);
    receive_ = {true, reg_(RXD_PTR), reg_(RXD_MAXCNT), 0};
    event(RXSTARTED);
    store_fifo();
    if (receive_.active) end_buffer();
  }

  void store_fifo() {
    while (!fifo_.empty() && receive_.active) {
      const uint8_t data = fifo_.front();
      fifo_.pop_front();
      if (!receive_.done() && !dma_write(receive_.address + receive_.position, {&data, 1})) return;
      ++receive_.position;
      if (receive_.done()) end_buffer();
    }
  }

  // Receive what is due of the bytes that have arrived.
  void take_from_line() {
    held_back_ = false;
    while (!line_.empty() && next_receive_ <= chip_.now()) {
      const bool ready = receiving_ && receiver_off_at_ == kNever && fifo_.size() < kFifo - 2;
      if ((reg_(CONFIG) & kFlowControl) != 0 && !ready) {
        held_back_ = true;
        break;
      }
      const uint32_t arrived = line_.front();
      line_.pop_front();
      next_receive_ += frame_time();
      receive_byte(static_cast<uint8_t>(arrived), arrived >> 8);
    }
    if (held_back_) next_receive_ = 0;
    schedule_next();
  }

  void receive_byte(uint8_t data, uint32_t line) {
    if (!receiving_) return warn_once(RXD | 1, "a byte arrives while the receiver is off: it is lost");
    const bool parity = bits(reg_(CONFIG), 1, 3) != 0;
    const bool is_break = (line & COSTAR_UART_BREAK) != 0;
    const bool overrun = fifo_.size() == kFifo || (line & COSTAR_UART_OVERRUN) != 0;
    const uint32_t errors = (overrun ? kOverrun : 0) | ((line & COSTAR_UART_PARITY) != 0 && parity ? kParityError : 0) |
                            ((line & COSTAR_UART_FRAMING) != 0 || is_break ? kFraming : 0) | (is_break ? kBreak : 0);
    if (errors != 0) {
      reg_(ERRORSRC) |= errors;
      event(ERROR);
    }
    if (overrun) return;
    fifo_.push_back(data);
    if (dma()) {
      event(RXDRDY);
      store_fifo();
    } else if (fifo_.size() == 1) {
      event(RXDRDY);
    }
  }

  // ── Time ────────────────────────────────────────────────────────────

  void schedule_next() {
    const Time receive_at = line_.empty() || held_back_ ? kNever : std::max(next_receive_, chip_.now());
    chip_.schedule(*this, std::min({sent_at_, receive_at, receiver_off_at_}));
  }

  void on_time() override {
    const Time now = chip_.now();
    if (sent_at_ <= now) byte_sent();
    if (!line_.empty() && !held_back_ && next_receive_ <= now) take_from_line();
    if (receiver_off_at_ <= now) receiver_stopped();
    schedule_next();
  }

  void stop_at_once() {
    transmitting_ = stopping_ = shifting_ = loaded_ = receiving_ = false;
    sent_at_ = receiver_off_at_ = kNever;
    transmit_ = receive_ = {};
    fifo_.clear();
    take_from_line();
  }

  void on_reset() override {
    last_read_ = 0;
    next_receive_ = 0;
    line_.clear();
    stop_at_once();
  }

  void on_state(StateIo& io) override {
    io(line_, fifo_, last_read_, transmitting_, stopping_, shifting_, loaded_, shift_, holding_, transmit_, receive_, sent_at_,
       receiving_, receiver_off_at_, next_receive_, held_back_);
  }

  const bool loopback_, easydma_;

  bool transmitting_ = false;
  bool stopping_ = false;
  bool shifting_ = false;
  bool loaded_ = false;  // TXD waits in holding_
  uint8_t shift_ = 0, holding_ = 0;
  Buffer transmit_, receive_;
  Time sent_at_ = kNever;

  std::deque<uint32_t> line_;  // arrived, not yet received: a byte, and above it its flags
  std::deque<uint8_t> fifo_;
  uint8_t last_read_ = 0;
  bool receiving_ = false;
  Time receiver_off_at_ = kNever;
  Time next_receive_ = 0;  // the next byte's end, at the earliest
  bool held_back_ = false;  // by RTS
};

}  // namespace

std::unique_ptr<Model> make_uart(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Uart>(chip, spec); }

}  // namespace costar::target::nrf
