// SPI (RM0090 ch. 28), on a costar channel device of the same name, with the
// frames of include/costar_spi.h: one request per data frame of 8 or 16 bits,
// so the parts of costar's SPI models answer.
//
// The parts' chip selects are ordinary pins that firmware drives, or the
// controller's NSS output.  The board names them; a part's chip select in the
// protocol is its pin's place in that list.  A transaction starts with the
// first data after the pin goes low and ends when it goes high.
//
// An answer must arrive before the data frame ends on the bus: a wire to a SPI
// part needs no latency.  Without one, MISO reads 1s.
//
// As a slave, the peripheral answers when it has what it sends (costar_spi.h),
// for any chip select.  Its own data frames end at slave_hz, or when the master
// begins the next one.
//
// Board: `irqs` = the interrupt.  Parameters:
//   cs         "gpioe.3 gpioa.4": the chip select pins; "nss" for the NSS
//              output; "low" for a part whose chip select is tied low, which
//              gets the data while no other is selected
//   loopback   MOSI is wired to MISO
//   slave_hz   the bit rate of a master elsewhere (1000000)
#include <algorithm>
#include <deque>
#include <format>
#include <optional>

#include "costar_spi.h"
#include "costar/target/spi_wire.hpp"
#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR1 = 0x00, CR2 = 0x04, SR = 0x08, DR = 0x0C, CRCPR = 0x10, RXCRCR = 0x14, TXCRCR = 0x18, I2SCFGR = 0x1C, I2SPR = 0x20,
};
// CR1
constexpr uint32_t kMaster = bit(2), kOn = bit(6), kLsbFirst = bit(7), kInternalSelect = bit(8), kSoftwareSelect = bit(9),
                   kReceiveOnly = bit(10), k16Bits = bit(11), kCrcNext = bit(12), kCrcOn = bit(13), kOutputEnable = bit(14),
                   kOneLine = bit(15);
// CR2
constexpr uint32_t kDmaReceive = bit(0), kDmaTransmit = bit(1), kSelectOutput = bit(2), kErrorIe = bit(5),
                   kReceivedIe = bit(6), kEmptyIe = bit(7);
// SR
constexpr uint32_t kReceived = bit(0), kEmpty = bit(1), kCrcError = bit(4), kModeFault = bit(5), kOverrun = bit(6),
                   kBusy = bit(7);
constexpr uint32_t kI2sMode = bit(11);

constexpr uint8_t kNssOutput = 0xFF;

class Spi final : public Model, public PinListener {
 public:
  Spi(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{CR1, "CR1"}, {CR2, "CR2"}, {SR, "SR", kEmpty}, {DR, "DR"}, {CRCPR, "CRCPR", 7}, {RXCRCR, "RXCRCR"},
               {TXCRCR, "TXCRCR"}, {I2SCFGR, "I2SCFGR"}, {I2SPR, "I2SPR", 2}}),
        loopback_(flag_param(spec, "loopback", false)),
        slave_hz_(static_cast<uint64_t>(std::max<int64_t>(int_param(spec, "slave_hz", 1'000'000), 1))) {
    for (const std::string& text : words(text_param(spec, "cs", ""))) {
      if (text == "low") {
        tied_ = static_cast<uint8_t>(pins_.size());
        pins_.push_back({});
      } else if (text == "nss") {
        nss_index_ = static_cast<uint8_t>(pins_.size());
        pins_.push_back({});
      } else {
        pins_.push_back(parse_pin(text, name() + ": cs"));
      }
    }
    selected_ = tied_;
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel, .quantum = kSpiQuantum}}; }

  void receive(std::string_view, Frame frame) override {
    if (!master()) return serve_master(std::move(frame));
    const bool answers = frame.size() >= COSTAR_SPI_REPLY_HEADER && frame[1] == tag_ && awaiting_;
    if (!answers) {
      if (!frame.empty() && frame.size() == COSTAR_SPI_REPLY_HEADER) return;  // to a chip select that was released
      return warn_once(DR | 1, on() ? "an answer arrives after its data frame ended: the wire's latency is too long for SPI"
                                    : "SPI was turned off before the end of a data frame: its answer is lost");
    }
    awaiting_ = false;
    if (frame[2] != COSTAR_SPI_OK) return unsupported("the SPI part refused a request");
    miso_ = 0;
    for (size_t i = COSTAR_SPI_REPLY_HEADER; i < frame.size(); ++i) miso_ = miso_ << 8 | from_wire(frame[i]);
    if ((reg_(CR1) & kLsbFirst) != 0 && data_bytes() == 2) miso_ = static_cast<uint16_t>(miso_ << 8 | miso_ >> 8);
  }

  void pin_changed(const Gpio& port, unsigned pin, bool level) override {
    for (size_t i = 0; i < pins_.size(); ++i) {
      if (pins_[i].port == port.name() && pins_[i].pin == pin) select(static_cast<uint8_t>(i), !level);
    }
  }

 private:
  void connect() override {
    transmit_dma_.connect(chip_, name() + "_tx");
    receive_dma_.connect(chip_, name() + "_rx");
    for (const PinName& pin : pins_) {
      if (pin.port.empty()) continue;
      Gpio* gpio = part<Gpio>(pin.port);
      if (gpio == nullptr) throw std::invalid_argument(name() + ": cs names " + pin.port + ", which the board lacks");
      gpio->add_listener(pin.pin, *this);
      gpio->pull_up(pin.pin);  // not selected until firmware drives it
    }
  }

  void on_reset() override {
    if (opened_) release(*opened_);
    shifting_ = awaiting_ = false;
    done_at_ = left_ = kNever;
    received_ = holding_ = shift_ = 0;
    miso_ = 0xFFFF;
    if (!request_.empty()) answer_master();
    reply_.clear();
    position_ = 0;
    status_read_ = 0;
    transmit_dma_.reset();
    receive_dma_.reset();
  }

  void on_state(StateIo& io) override {
    io(selected_, opened_, tag_, awaiting_, shifting_, sending_crc_, done_at_, left_, received_, holding_, shift_, miso_, request_, reply_,
       position_, status_read_);
    transmit_dma_.state(io);
    receive_dma_.state(io);
  }

  // ── Registers ───────────────────────────────────────────────────────

  bool on() const { return (reg_(CR1) & kOn) != 0; }
  bool master() const { return (reg_(CR1) & kMaster) != 0; }
  unsigned data_bytes() const { return (reg_(CR1) & k16Bits) != 0 ? 2 : 1; }
  // Clocks run by themselves while a master only receives.
  bool receive_only() const {
    const uint32_t control = reg_(CR1);
    return (control & kReceiveOnly) != 0 || ((control & kOneLine) != 0 && (control & kOutputEnable) == 0);
  }
  bool transmit_only() const { return (~reg_(CR1) & (kOneLine | kOutputEnable)) == 0; }

  uint32_t value(uint32_t reg) const override {
    if (reg == DR) return received_;
    if (reg == SR) return reg_(SR) | (shifting_ || (reg_(SR) & kEmpty) == 0 ? kBusy : 0);
    return reg_(reg);
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg == SR) {
      if ((status_read_ & kOverrun) != 0) reg_(SR) &= ~kOverrun;  // DR, then SR
      status_read_ = reg_(SR) & (kOverrun | kModeFault);
      update();
    } else if (reg == DR) {
      reg_(SR) &= ~kReceived;
      if ((reg_(SR) & kOverrun) != 0) status_read_ |= kOverrun; else status_read_ = 0;
      update();
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CR1: write_control(value); break;
      case CR2:
        reg_(CR2) = value & 0xFF;
        select_nss();
        break;
      case SR: reg_(SR) &= value | ~kCrcError; break;
      case DR: write_data(static_cast<uint16_t>(value)); break;
      case RXCRCR: case TXCRCR: break;  // read-only
      case I2SCFGR:
        if ((value & kI2sMode) != 0) return unsupported("I2S mode (I2SCFGR.I2SMOD)");
        reg_(I2SCFGR) = value;
        break;
      default: reg_(reg) = value;
    }
    update();
  }

  void write_control(uint32_t value) {
    const uint32_t before = reg_(CR1);
    reg_(CR1) = value;
    if ((value & kCrcOn) != 0 && (before & kCrcOn) == 0) reg_(RXCRCR) = reg_(TXCRCR) = 0;
    const bool fault = (value & (kSoftwareSelect | kInternalSelect | kMaster)) == (kSoftwareSelect | kMaster);
    if (fault && (value & kOn) != 0) {
      reg_(SR) |= kModeFault;  // NSS is low in software: another master
      reg_(CR1) &= ~(kOn | kMaster);
    }
    const bool turned_off = (before & kOn) != 0 && !on();
    if (turned_off || ((before ^ reg_(CR1)) & kMaster) != 0) {  // a frame doesn't survive a change of roles
      shifting_ = awaiting_ = false;
      done_at_ = kNever;
      if (!request_.empty()) answer_master();  // with 1s for the rest
      schedule_next();
    }
    select_nss();
    const bool loaded = (reg_(SR) & kEmpty) == 0;
    if (on() && master() && (receive_only() || loaded) && !shifting_) start_frame(chip_.now());
  }

  void write_data(uint16_t data) {
    holding_ = data;
    reg_(SR) &= ~kEmpty;
    if (on() && master() && !shifting_ && !receive_only()) start_frame(chip_.now());
  }

  // ── Chip selects ────────────────────────────────────────────────────

  void select(uint8_t index, bool active) {
    if (active) {
      if (selected_ && selected_ != tied_ && *selected_ != index) warn_once(CR1 | 1, "two chip selects are active: only the last gets the data");
      selected_ = index;
      return;
    }
    if (opened_ == index) release(index);
    if (selected_ == index) selected_ = tied_;
  }

  void select_nss() {
    if (nss_index_ == kNssOutput) return;
    const bool driven = on() && master() && (reg_(CR2) & kSelectOutput) != 0 && (reg_(CR1) & kSoftwareSelect) == 0;
    if (driven != (selected_ == nss_index_)) select(nss_index_, driven);
  }

  void release(uint8_t index) {
    opened_.reset();
    chip_.send(name(), {index, ++tag_, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
  }

  // ── The bus ─────────────────────────────────────────────────────────

  uint8_t from_wire(uint8_t byte) const { return (reg_(CR1) & kLsbFirst) != 0 ? reversed(byte) : byte; }
  static uint8_t reversed(uint8_t byte) {
    uint8_t result = 0;
    for (unsigned i = 0; i < 8; ++i) result = static_cast<uint8_t>(result << 1 | (byte >> i & 1));
    return result;
  }

  // The bytes of a data frame in the order they are clocked out, as a part
  // that takes the most significant bit first sees them.
  Frame on_wire(uint16_t data) const {
    if (data_bytes() == 1) return {from_wire(static_cast<uint8_t>(data))};
    const auto high = static_cast<uint8_t>(data >> 8), low = static_cast<uint8_t>(data);
    if ((reg_(CR1) & kLsbFirst) != 0) return {reversed(low), reversed(high)};
    return {high, low};
  }

  Time frame_time() const {
    const uint64_t divisor = uint64_t{2} << bits(reg_(CR1), 3, 3);
    return clock_hz() == 0 ? 0 : ticks_to_ns(8 * data_bytes() * divisor, clock_hz());
  }

  void start_frame(Time at) {
    if ((reg_(CR1) & kCrcNext) != 0 && (reg_(SR) & kEmpty) != 0) {
      shift_ = static_cast<uint16_t>(reg_(TXCRCR));
      sending_crc_ = true;
      reg_(CR1) &= ~kCrcNext;
    } else {
      shift_ = receive_only() ? 0xFFFF : holding_;
      sending_crc_ = false;
      if (!receive_only()) {
        reg_(SR) |= kEmpty;
        add_to_crc(TXCRCR, shift_);
      }
    }
    shifting_ = true;
    done_at_ = at + frame_time();
    miso_ = loopback_ ? shift_ : 0xFFFF;
    if (selected_) request_part();
    schedule_next();
  }

  void request_part() {
    const bool opens = opened_ != selected_;
    opened_ = selected_;
    const auto length = static_cast<uint8_t>(data_bytes());
    Frame request{*selected_, ++tag_, static_cast<uint8_t>(opens ? COSTAR_SPI_SELECT : 0), 0, length, 0, length};
    const Frame data = on_wire(shift_);
    request.insert(request.end(), data.begin(), data.end());
    awaiting_ = !loopback_;
    chip_.send(name(), std::move(request));
  }

  void frame_done() {
    const Time end = done_at_;
    done_at_ = kNever;
    shifting_ = awaiting_ = false;
    if (data_bytes() == 1) miso_ &= 0xFF;
    if (!transmit_only()) take(miso_);
    const bool more = (reg_(SR) & kEmpty) == 0 || receive_only() || (reg_(CR1) & (kCrcNext | kCrcOn)) == (kCrcNext | kCrcOn);
    if (on() && master() && more) start_frame(end);
  }

  void take(uint16_t data) {
    if (sending_crc_) {
      if (data != reg_(RXCRCR)) reg_(SR) |= kCrcError;
    } else {
      add_to_crc(RXCRCR, data);
    }
    if ((reg_(SR) & kReceived) != 0) {
      reg_(SR) |= kOverrun;
      return;
    }
    received_ = data;
    reg_(SR) |= kReceived;
  }

  void add_to_crc(uint32_t reg, uint16_t data) {
    if ((reg_(CR1) & kCrcOn) == 0) return;
    const unsigned width = 8 * data_bytes();
    const uint32_t top = bit(width - 1);
    const uint32_t mask = (1u << width) - 1;
    uint32_t crc = reg_(reg) ^ (data & mask);
    for (unsigned i = 0; i < width; ++i) crc = (crc & top) != 0 ? (crc << 1 ^ reg_(CRCPR)) & mask : crc << 1 & mask;
    reg_(reg) = crc;
  }

  // ── As a slave ──────────────────────────────────────────────────────

  void serve_master(Frame request) {
    if (request.size() < COSTAR_SPI_REQUEST_HEADER) return;
    // The master has begun another data frame, so the last one is over, whatever slave_hz says.
    if (shifting_ && request_.empty()) {
      slave_frame_done();
      update();
    }
    if (!on()) {
      warn_once(DR | 2, "a master's data arrives while SPI is off: lost, and the master reads 1s");
      Frame reply{request[0], request[1], COSTAR_SPI_OK};
      reply.resize(reply.size() + (request[5] << 8 | request[6]), 0xFF);
      return chip_.send(name(), std::move(reply));
    }
    if (!request_.empty()) {
      warn_once(DR | 3, "a master's request arrives during another: refused");
      return chip_.send(name(), {request[0], request[1], COSTAR_SPI_BAD_REQUEST});
    }
    const size_t length = request[3] << 8 | request[4];
    request_ = std::move(request);
    request_.resize(COSTAR_SPI_REQUEST_HEADER + length, 0);
    reply_.clear();
    position_ = COSTAR_SPI_REQUEST_HEADER;
    next_slave_frame();
    update();
  }

  bool slave_frame_left() const { return position_ + data_bytes() <= request_.size(); }

  // What goes out leaves the data register as the data frame begins, and what comes in is
  // there when it ends.  The master needs its answer by then, so that is sent as the last
  // one begins.
  void next_slave_frame() {
    if (slave_frame_left()) {
      const Frame out = on_wire((reg_(SR) & kEmpty) == 0 ? holding_ : 0);
      reg_(SR) |= kEmpty;
      reply_.insert(reply_.end(), out.begin(), out.end());
      shift_ = from_wire(request_[position_]);
      if (data_bytes() == 2) {
        const uint8_t second = from_wire(request_[position_ + 1]);
        shift_ = static_cast<uint16_t>((reg_(CR1) & kLsbFirst) != 0 ? second << 8 | shift_ : shift_ << 8 | second);
      }
      position_ += data_bytes();
      shifting_ = true;
      done_at_ = chip_.now() + ticks_to_ns(8 * data_bytes(), slave_hz_);
      schedule_next();
    }
    if (!slave_frame_left()) answer_master();
  }

  void slave_frame_done() {
    shifting_ = false;
    done_at_ = kNever;
    take(shift_);
    if (!request_.empty()) next_slave_frame();
  }

  void answer_master() {
    const size_t wanted = request_[5] << 8 | request_[6];
    Frame reply{request_[0], request_[1], COSTAR_SPI_OK};
    reply_.resize(wanted, 0xFF);
    reply.insert(reply.end(), reply_.begin(), reply_.end());
    request_.clear();
    chip_.send(name(), std::move(reply));
  }

  // ── Time and interrupts ─────────────────────────────────────────────

  void schedule_next() { chip_.schedule(*this, done_at_); }

  void on_time() override {
    if (master()) frame_done(); else slave_frame_done();
    update();
  }

  // A master's data frame stands still while the clock is off.
  void on_clock() override {
    if (clock_hz() == 0 && master() && done_at_ != kNever) {
      left_ = std::max(done_at_, chip_.now()) - chip_.now();
      done_at_ = kNever;
      schedule_next();
    } else if (clock_hz() != 0 && left_ != kNever) {
      done_at_ = chip_.now() + left_;
      left_ = kNever;
      schedule_next();
    }
    update();
  }

  void update() {
    const uint32_t status = reg_(SR);
    const uint32_t control = reg_(CR2);
    set_irq(0, ((status & kEmpty) != 0 && (control & kEmptyIe) != 0) ||
                   ((status & kReceived) != 0 && (control & kReceivedIe) != 0) ||
                   ((status & (kCrcError | kModeFault | kOverrun)) != 0 && (control & kErrorIe) != 0));
    transmit_dma_.set(on() && (control & kDmaTransmit) != 0 && (reg_(SR) & kEmpty) != 0);
    receive_dma_.set((control & kDmaReceive) != 0 && (reg_(SR) & kReceived) != 0);
  }

  const bool loopback_;
  const uint64_t slave_hz_;
  std::vector<PinName> pins_;  // the chip selects; an empty port is the NSS output or `tied_`
  uint8_t nss_index_ = kNssOutput;
  std::optional<uint8_t> tied_;
  DmaRequest transmit_dma_, receive_dma_;

  std::optional<uint8_t> selected_;  // the chip select that is active
  std::optional<uint8_t> opened_;    // the one with a transaction open
  uint8_t tag_ = 0;
  bool awaiting_ = false;
  bool shifting_ = false;
  bool sending_crc_ = false;
  Time done_at_ = kNever;
  Time left_ = kNever;  // of a data frame, when the clock went off during it
  uint16_t received_ = 0, holding_ = 0, shift_ = 0, miso_ = 0xFFFF;
  Frame request_, reply_;  // a master's, as a slave
  uint64_t position_ = 0;
  uint32_t status_read_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_spi(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Spi>(chip, spec);
}

}  // namespace costar::target::stm32
