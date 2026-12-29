// I2C of the F1, F2 and F4 (RM0090 ch. 27), master and slave, on a costar
// channel device of the same name with the frames of include/costar_i2c.h.
//
// As a master, every bus event is a request that holds the bus
// (COSTAR_I2C_MSG_HOLD): the address, each byte written or read, the stop.  So
// a part acknowledges or refuses each one when it is on the bus.  Bit times
// come from CCR.  Until the answer to a request arrives the clock is stretched:
// a wire's latency slows the bus down, and a frame that is lost, or a bus
// nothing is attached to, leaves it waiting, so firmware needs a timeout.  (A
// bus with a costar I2C model answers for addresses without a part: NACK.)
//
// As a slave, it takes requests for its own addresses and answers when firmware
// has handled them, with the bus running at slave_hz.  Turned off or reset in the
// middle of a request, it lets go of the bus: the master reads 1s, or finds its
// byte refused.  As a master in a transaction, it ends that with a stop.
//
// SMBus and PEC are unsupported.  Nobody else's transfers cause BUSY, and
// arbitration is never lost.
//
// Board: `irqs` = event, error.  Parameters:
//   fltr       the chip has the FLTR register (F401, F411, F42x, F446)
//   slave_hz   the bit rate of a master elsewhere (100000)
//   nack_others  as a slave, refuse other addresses (true); false on a bus where
//              something else answers for them
#include <algorithm>
#include <array>
#include <optional>

#include "costar_i2c.h"
#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR1 = 0x00, CR2 = 0x04, OAR1 = 0x08, OAR2 = 0x0C, DR = 0x10, SR1 = 0x14, SR2 = 0x18, CCR = 0x1C, TRISE = 0x20, FLTR = 0x24,
};
// CR1
constexpr uint32_t kOn = bit(0), kSmbus = bit(1), kPecOn = bit(5), kGeneralCall = bit(6), kStart = bit(8), kStop = bit(9),
                   kAck = bit(10), kPosition = bit(11), kReset = bit(15);
// CR2
constexpr uint32_t kErrorIe = bit(8), kEventIe = bit(9), kBufferIe = bit(10), kDmaOn = bit(11), kLast = bit(12);
// SR1
constexpr uint32_t kStarted = bit(0), kAddressed = bit(1), kByteDone = bit(2), kHeaderSent = bit(3), kStopSeen = bit(4),
                   kReceived = bit(6), kEmpty = bit(7), kNack = bit(10), kErrors = 0xDF00;
// SR2
constexpr uint32_t kMaster = bit(0), kBusy = bit(1), kTransmitter = bit(2), kGeneralCallSeen = bit(4), kSecondAddress = bit(7);

Registers table(const PeripheralSpec& spec) {
  Registers all = {{CR1, "CR1"}, {CR2, "CR2"}, {OAR1, "OAR1"}, {OAR2, "OAR2"}, {DR, "DR"},
                   {SR1, "SR1"}, {SR2, "SR2"}, {CCR, "CCR"}, {TRISE, "TRISE", 2}};
  if (flag_param(spec, "fltr", false)) all.push_back({FLTR, "FLTR"});
  return all;
}

class I2c final : public Model {
 public:
  I2c(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(spec)),
        slave_hz_(static_cast<uint64_t>(std::max<int64_t>(int_param(spec, "slave_hz", 100'000), 1))),
        nack_others_(flag_param(spec, "nack_others", true)) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void receive(std::string_view, Frame frame) override {
    if (frame.size() < COSTAR_I2C_REPLY_HEADER) return;
    const uint16_t address = static_cast<uint16_t>(frame[0] << 8 | frame[1]);
    if (awaiting_ && frame[2] == tag_ && address == address_) {
      awaiting_ = false;
      status_ = frame[3];
      if (frame.size() > COSTAR_I2C_REPLY_HEADER) data_in_ = frame[COSTAR_I2C_REPLY_HEADER];
      if (status_ == COSTAR_I2C_BAD_REQUEST) return unsupported("whatever is on the I2C bus refused a request as malformed");
      continue_bus();
      return update();
    }
    serve_master(std::move(frame), address);
    update();
  }

 private:
  // What is happening on the bus, as a master.
  enum class Bus : uint8_t { Quiet, Start, Header, Address, DataOut, DataIn, Stop };
  // Where a slave is in a request.
  enum class Slave : uint8_t { Off, Address, Take, Give, WaitForRoom, WaitForData };

  void connect() override {
    transmit_dma_.connect(chip_, name() + "_tx");
    receive_dma_.connect(chip_, name() + "_rx");
  }

  // As a master in a transaction: whoever acknowledged its address, or is about to, gets a stop.
  void end_transaction() {
    const bool refused = !awaiting_ && status_ != COSTAR_I2C_ACK;
    if ((open_ || bus_ == Bus::Address) && !refused) request(COSTAR_I2C_MSG_STOP, std::nullopt, 0);
  }

  void on_reset() override {
    end_transaction();
    if (slave_ != Slave::Off) {
      const bool only_reads = (message_flags_ & COSTAR_I2C_MSG_READ) != 0 && position_ == request_.size();
      if (only_reads) reply_.resize(reply_.size() + left_, 0xFF);
      answer(only_reads ? COSTAR_I2C_ACK : COSTAR_I2C_NACK_DATA);
    }
    bus_ = Bus::Quiet;
    done_at_ = kNever;
    awaiting_ = open_ = false;
    nacked_ = false;
    in_shift_ = false;
    acknowledge_ahead_ = true;
    status_read_ = 0;
    received_ = 0;
    slave_ = Slave::Off;
    request_.clear();
    transmit_dma_.reset();
    receive_dma_.reset();
  }

  void on_state(StateIo& io) override {
    io(bus_, done_at_, awaiting_, open_, reading_, nacked_, address_, ten_bits_, tag_, status_, data_in_, received_, holding_,
       shift_, in_shift_, acknowledge_ahead_, status_read_, slave_, request_, reply_, position_, left_, message_flags_, gave_);
    transmit_dma_.state(io);
    receive_dma_.state(io);
  }

  // ── Registers ───────────────────────────────────────────────────────

  bool on() const { return (reg_(CR1) & kOn) != 0; }
  bool is_master() const { return (reg_(SR2) & kMaster) != 0; }

  uint32_t value(uint32_t reg) const override { return reg == DR ? received_ : reg_(reg); }

  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool clears = reg == SR2 && (reg_(SR1) & kAddressed) != 0;
    const bool first_look = reg == SR1 && status_read_ != reg_(SR1);  // reading SR2 clears what was seen
    return reg == DR || clears || first_look ? std::nullopt : std::optional(kNever);
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg == SR1) {
      status_read_ = result;
    } else if (reg == SR2 && (status_read_ & reg_(SR1) & kAddressed) != 0) {
      address_seen();
      update();
    } else if (reg == DR) {
      data_read();
      update();
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CR1: write_control(value); break;
      case DR: write_data(static_cast<uint8_t>(value)); break;
      case SR1: reg_(SR1) &= value | ~kErrors; break;
      case SR2: break;
      default: reg_(reg) = value & 0xFFFF;
    }
    update();
  }

  void write_control(uint32_t value) {
    if ((value & kReset) != 0) {
      for (const Register& r : registers()) reg_(r.offset) = r.reset;
      on_reset();
      reg_(CR1) = kReset;
      return schedule_next();
    }
    if ((value & kSmbus) != 0) return unsupported("SMBus mode (CR1.SMBUS)");
    if ((value & kPecOn) != 0) return unsupported("packet error checking (CR1.ENPEC)");
    if ((status_read_ & kStopSeen) != 0) reg_(SR1) &= ~kStopSeen;
    status_read_ &= ~kStopSeen;
    reg_(CR1) = value & 0xFFFF;
    // As a slave, STOP lets go of the bus after the byte: nothing is left to do
    // once the master has ended the transfer.
    const bool idle = !is_master() && bus_ == Bus::Quiet && slave_ == Slave::Off;
    if (idle && (value & kStart) == 0) reg_(CR1) &= ~kStop;
    if (!on()) {
      reg_(CR1) &= ~(kStart | kStop | kAck);
      reg_(SR1) = reg_(SR2) = 0;
      on_reset();
      return schedule_next();
    }
    go_on();
  }

  // ── The bus as a master ─────────────────────────────────────────────

  Time bit_time() const {
    if (clock_hz() == 0) return 0;
    const uint32_t control = reg_(CCR);
    const uint32_t divisor = std::max(1u, bits(control, 0, 12));
    const bool fast = bits(control, 15, 1) != 0;
    const bool duty_16_9 = bits(control, 14, 1) != 0;
    return ticks_to_ns(uint64_t{divisor} * (!fast ? 2 : duty_16_9 ? 25 : 3), clock_hz());
  }

  void begin(Bus what, unsigned bits, Time at) {
    bus_ = what;
    done_at_ = time_add(at, bits * bit_time());
    schedule_next();
  }

  // One request that keeps the bus: a start (or a stop) if it has no bytes.
  void request(uint8_t flags, std::optional<uint8_t> data, unsigned length) {
    const uint8_t direction = reading_ ? COSTAR_I2C_MSG_READ : 0;
    Frame frame{static_cast<uint8_t>(address_ >> 8), static_cast<uint8_t>(address_), ++tag_,
                static_cast<uint8_t>(flags | direction), 0, static_cast<uint8_t>(length)};
    if (data) frame.push_back(*data);
    awaiting_ = (flags & COSTAR_I2C_MSG_STOP) == 0;  // the answer to a stop says nothing
    status_ = COSTAR_I2C_ACK;
    data_in_ = 0xFF;
    chip_.send(name(), std::move(frame));
  }

  // Start whatever is asked for and possible now that the bus is quiet.
  void go_on() {
    if (bus_ != Bus::Quiet || slave_ != Slave::Off) return;
    const Time at = chip_.now();
    const uint32_t control = reg_(CR1);
    const bool waits_for_firmware = (reg_(SR1) & (kAddressed | kHeaderSent)) != 0;
    if (waits_for_firmware) return;
    if (is_master() && (control & kStop) != 0) {
      // A byte in DR still goes out, and one that was asked for still comes in.
      if (transmitting() && (reg_(SR1) & kEmpty) == 0 && !nacked_) return send_byte(at);
      return begin(Bus::Stop, 1, at);
    }
    if ((control & kStart) != 0 && (reg_(SR1) & kStarted) == 0) return begin(Bus::Start, 1, at);
    if (!is_master() || nacked_ || (reg_(SR1) & kStarted) != 0 || !open_) return;
    if (transmitting()) {
      if ((reg_(SR1) & kEmpty) == 0) send_byte(at);
    } else if (!in_shift_) {
      begin(Bus::DataIn, 9, at);
      request(COSTAR_I2C_MSG_HOLD, std::nullopt, 1);
    }
  }

  bool transmitting() const { return (reg_(SR2) & kTransmitter) != 0; }

  void send_byte(Time at) {
    shift_ = holding_;
    reg_(SR1) = (reg_(SR1) | kEmpty) & ~kByteDone;
    begin(Bus::DataOut, 9, at);
    request(COSTAR_I2C_MSG_HOLD, shift_, 1);
  }

  // An address or a data byte is over when its time is, and its answer here.
  void continue_bus() {
    if (bus_ == Bus::Quiet || awaiting_ || done_at_ > chip_.now()) return;
    const Bus finished = bus_;
    bus_ = Bus::Quiet;
    done_at_ = kNever;
    switch (finished) {
      case Bus::Start:
        reg_(CR1) &= ~kStart;
        reg_(SR1) = (reg_(SR1) & ~(kEmpty | kByteDone)) | kStarted;
        reg_(SR2) = (reg_(SR2) & ~kTransmitter) | kMaster | kBusy;
        nacked_ = false;
        break;
      case Bus::Header: reg_(SR1) |= kHeaderSent; break;
      case Bus::Address: address_answered(); break;
      case Bus::DataOut:
        if (status_ != COSTAR_I2C_ACK) {
          refused();
        } else if ((reg_(SR1) & kEmpty) != 0) {
          reg_(SR1) |= kByteDone;
        }
        break;
      case Bus::DataIn: byte_arrived(); break;
      case Bus::Stop:
        if (open_) request(COSTAR_I2C_MSG_STOP, std::nullopt, 0);
        open_ = false;
        reg_(CR1) &= ~kStop;
        reg_(SR1) &= ~(kEmpty | (transmitting() ? kByteDone : 0));
        reg_(SR2) = 0;
        break;
      case Bus::Quiet: break;
    }
    go_on();
  }

  void address_answered() {
    if (status_ != COSTAR_I2C_ACK) return refused();
    open_ = true;
    reg_(SR1) |= kAddressed;
    if (!reading_) reg_(SR2) |= kTransmitter;
    acknowledge_ahead_ = true;
    in_shift_ = false;
  }

  void refused() {
    open_ = false;
    nacked_ = true;
    reg_(SR1) |= kNack;
  }

  void byte_arrived() {
    const bool last_by_dma = (reg_(CR2) & (kLast | kDmaOn)) == (kLast | kDmaOn) && receive_dma_.remaining() == 1;
    const bool acknowledge_now = (reg_(CR1) & kAck) != 0 && !last_by_dma;
    const bool acknowledged = (reg_(CR1) & kPosition) != 0 ? acknowledge_ahead_ : acknowledge_now;
    acknowledge_ahead_ = acknowledge_now;
    if (!acknowledged) nacked_ = true;  // the part lets go of the bus
    store(data_in_);
  }

  // A received byte goes to DR, or waits in the shift register, which stops
  // the clock.
  void store(uint8_t data) {
    if ((reg_(SR1) & kReceived) == 0) {
      received_ = data;
      reg_(SR1) |= kReceived;
    } else {
      shift_ = data;
      in_shift_ = true;
      reg_(SR1) |= kByteDone;
    }
  }

  // Firmware read SR1, then SR2.
  void address_seen() {
    reg_(SR1) &= ~kAddressed;
    status_read_ &= ~kAddressed;
    if (transmitting()) reg_(SR1) |= kEmpty;
    if (is_master()) return go_on();
    slave_step();
  }

  void data_read() {
    reg_(SR1) &= ~(kReceived | kByteDone);
    if (in_shift_) {
      in_shift_ = false;
      received_ = shift_;
      reg_(SR1) |= kReceived;
    }
    if (slave_ != Slave::Off) return slave_step();
    go_on();
  }

  void write_data(uint8_t data) {
    if (!on()) return warn_once(DR | 1, "DR is written while I2C is off: the byte is lost");
    if ((reg_(SR1) & kStarted) != 0) return write_address(data);
    if ((reg_(SR1) & kHeaderSent) != 0) {
      reg_(SR1) &= ~kHeaderSent;
      address_ = static_cast<uint16_t>(COSTAR_I2C_ADDR_10_BITS | ten_bits_ << 8 | data);
      return send_address();
    }
    if (!transmitting()) return warn_once(DR | 2, "DR is written while I2C is not transmitting: the byte is lost");
    holding_ = data;
    reg_(SR1) &= ~(kEmpty | kByteDone);
    if (slave_ != Slave::Off) return slave_step();
    go_on();
  }

  // The byte after a start.
  void write_address(uint8_t byte) {
    reg_(SR1) &= ~kStarted;
    reading_ = (byte & 1) != 0;
    if ((byte & 0xF8) == 0xF0) {  // a 10-bit address
      ten_bits_ = byte >> 1 & 3;
      if (reading_) return send_address();  // a repeated start: the part knows the rest
      return begin(Bus::Header, 9, chip_.now());
    }
    address_ = byte >> 1;
    send_address();
  }

  void send_address() {
    begin(Bus::Address, 9, chip_.now());
    request(COSTAR_I2C_MSG_HOLD | COSTAR_I2C_MSG_RESTART, std::nullopt, 0);
  }

  // ── As a slave ──────────────────────────────────────────────────────

  bool answers(uint16_t address) const {
    if (!on() || (reg_(CR1) & kAck) == 0 || is_master() || bus_ != Bus::Quiet) return false;
    if (address == 0) return (reg_(CR1) & kGeneralCall) != 0;
    const uint32_t own = reg_(OAR1);
    const bool ten_bits = bits(own, 15, 1) != 0;
    if (address == (ten_bits ? COSTAR_I2C_ADDR_10_BITS | bits(own, 0, 10) : bits(own, 1, 7))) return true;
    return bits(reg_(OAR2), 0, 1) != 0 && address == bits(reg_(OAR2), 1, 7);
  }

  void serve_master(Frame request, uint16_t address) {
    if (request.size() < COSTAR_I2C_REQUEST_HEADER + COSTAR_I2C_MESSAGE_HEADER) return;
    const bool only_stop = (request[3] & COSTAR_I2C_MSG_STOP) != 0 && request[4] == 0 && request[5] == 0;
    if (works() && slave_ != Slave::Off && only_stop && address == (request_[0] << 8 | request_[1])) {
      // The master has given up waiting for the byte that is on the bus.
      slave_ = Slave::Off;
      done_at_ = kNever;
      request_.clear();
      slave_stopped();
      return schedule_next();
    }
    if (!works() || slave_ != Slave::Off || !answers(address)) {
      if (nack_others_) chip_.send(name(), {request[0], request[1], request[2], COSTAR_I2C_NACK_ADDRESS});
      return;
    }
    request_ = std::move(request);
    reply_ = {request_[0], request_[1], request_[2], COSTAR_I2C_ACK};
    position_ = COSTAR_I2C_REQUEST_HEADER;
    const bool goes_on = (reg_(SR2) & kBusy) != 0;  // the last request held the bus
    if (!goes_on) message_flags_ = 0;
    // A read from a 10-bit address begins with a write of all of it, so it matches twice.
    const bool only_read = (address & COSTAR_I2C_ADDR_10_BITS) != 0 && (request_[COSTAR_I2C_REQUEST_HEADER] & COSTAR_I2C_MSG_READ) != 0;
    if (!goes_on && only_read) request_.insert(request_.begin() + COSTAR_I2C_REQUEST_HEADER, {COSTAR_I2C_MSG_RESTART, 0, 0});
    if (address == 0) reg_(SR2) |= kGeneralCallSeen;
    if (bits(reg_(OAR2), 0, 1) != 0 && address == bits(reg_(OAR2), 1, 7)) reg_(SR2) |= kSecondAddress;
    next_message(!goes_on);
  }

  void next_message(bool start) {
    if (position_ + COSTAR_I2C_MESSAGE_HEADER > request_.size()) {
      const bool held = (message_flags_ & COSTAR_I2C_MSG_HOLD) != 0;
      if (!held && (message_flags_ & COSTAR_I2C_MSG_STOP) == 0) slave_stopped();
      return answer(COSTAR_I2C_ACK);
    }
    const uint8_t before = message_flags_;
    message_flags_ = request_[position_];
    left_ = static_cast<uint32_t>(request_[position_ + 1] << 8 | request_[position_ + 2]);
    position_ += COSTAR_I2C_MESSAGE_HEADER;
    const bool turned = ((before ^ message_flags_) & COSTAR_I2C_MSG_READ) != 0;
    start |= (message_flags_ & COSTAR_I2C_MSG_RESTART) != 0 || turned || (before & COSTAR_I2C_MSG_STOP) != 0;
    if (!start || (left_ == 0 && (message_flags_ & COSTAR_I2C_MSG_STOP) != 0)) return next_byte();
    const uint32_t direction = (message_flags_ & COSTAR_I2C_MSG_READ) != 0 ? kTransmitter : 0;
    reg_(SR2) = (reg_(SR2) & (kGeneralCallSeen | kSecondAddress)) | kBusy | direction;
    reg_(SR1) &= ~(kEmpty | kByteDone);
    slave_ = Slave::Address;
    gave_ = false;
    reg_(SR1) |= kAddressed;
  }

  void next_byte() {
    if (left_ == 0) {
      const bool addressed = (reg_(SR2) & kBusy) != 0;  // or the stop is another's
      if ((message_flags_ & COSTAR_I2C_MSG_STOP) != 0 && addressed) slave_stopped();
      return next_message(false);
    }
    if ((message_flags_ & COSTAR_I2C_MSG_READ) != 0) {
      if ((reg_(SR1) & kEmpty) != 0) {
        slave_ = Slave::WaitForData;
        if (gave_) reg_(SR1) |= kByteDone;  // the clock is held low after a byte, not after the address
        return;
      }
      shift_ = holding_;
      reg_(SR1) |= kEmpty;
      slave_ = Slave::Give;
    } else {
      if (in_shift_) {
        slave_ = Slave::WaitForRoom;
        return;
      }
      slave_ = Slave::Take;
    }
    done_at_ = time_add(chip_.now(), ticks_to_ns(9, slave_hz_));
    schedule_next();
  }

  // A byte is over, or firmware did something the slave may have waited for.
  void slave_step() {
    switch (slave_) {
      case Slave::Off: return;
      case Slave::Address:
        if ((reg_(SR1) & kAddressed) == 0) next_byte();
        return;
      case Slave::WaitForRoom:
        if (!in_shift_) next_byte();
        return;
      case Slave::WaitForData:
        if ((reg_(SR1) & kEmpty) == 0) next_byte();
        return;
      case Slave::Take:
      case Slave::Give: break;
    }
    if (done_at_ > chip_.now()) return;
    done_at_ = kNever;
    --left_;
    if (slave_ == Slave::Give) {
      gave_ = true;
      reply_.push_back(shift_);
    } else {
      // A fault on the wire can make a message longer than the request it is in.
      store(position_ < request_.size() ? request_[position_] : 0);
      ++position_;
      if ((reg_(CR1) & kAck) == 0) {
        slave_stopped();
        return answer(COSTAR_I2C_NACK_DATA);
      }
    }
    next_byte();
  }

  void slave_stopped() {
    // A master refuses the last byte it reads; a stop is only seen after writes.
    if (transmitting()) {
      reg_(SR1) = (reg_(SR1) | kNack) & ~kByteDone;
    } else {
      reg_(SR1) |= kStopSeen;
    }
    reg_(SR1) &= ~(kEmpty | kAddressed);
    reg_(SR2) = 0;
  }

  void answer(uint8_t status) {
    slave_ = Slave::Off;
    done_at_ = kNever;
    schedule_next();
    request_.clear();
    if (status != COSTAR_I2C_ACK) reply_.resize(COSTAR_I2C_REPLY_HEADER);
    reply_[3] = status;
    chip_.send(name(), reply_);
  }

  // ── Time and interrupts ─────────────────────────────────────────────

  void schedule_next() { chip_.schedule(*this, done_at_ > chip_.now() ? done_at_ : awaiting_ ? kNever : done_at_); }

  void on_time() override {
    if (slave_ != Slave::Off) {
      slave_step();
    } else {
      continue_bus();
    }
    update();
  }

  // An answer that comes meanwhile waits for that too (schedule_next).
  std::vector<Time*> deadlines() override { return {&done_at_}; }
  void deadlines_moved() override { schedule_next(); }
  void on_clock() override { update(); }

  void update() {
    const uint32_t status = reg_(SR1);
    const uint32_t control = reg_(CR2);
    const bool event = (status & (kStarted | kAddressed | kHeaderSent | kStopSeen | kByteDone)) != 0;
    const bool buffer = (status & (kEmpty | kReceived)) != 0 && (control & kBufferIe) != 0;
    set_irq(0, (control & kEventIe) != 0 && (event || buffer));
    set_irq(1, (control & kErrorIe) != 0 && (status & kErrors) != 0);
    const bool dma = (control & kDmaOn) != 0;
    transmit_dma_.set(dma && (reg_(SR1) & kEmpty) != 0 && transmitting());
    receive_dma_.set(dma && (reg_(SR1) & kReceived) != 0);
  }

  const uint64_t slave_hz_;
  const bool nack_others_;
  DmaRequest transmit_dma_, receive_dma_;

  Bus bus_ = Bus::Quiet;
  Time done_at_ = kNever;   // the event on the bus is over (then its answer counts)
  bool awaiting_ = false;
  bool open_ = false;       // a part acknowledged its address: it needs a stop
  bool reading_ = false;
  bool nacked_ = false;     // nothing more until a start or stop
  uint16_t address_ = 0;
  uint32_t ten_bits_ = 0;
  uint8_t tag_ = 0;
  uint8_t status_ = COSTAR_I2C_ACK;
  uint8_t data_in_ = 0xFF;
  uint8_t received_ = 0;    // DR as read
  uint8_t holding_ = 0;     // DR as written
  uint8_t shift_ = 0;
  bool in_shift_ = false;   // shift_ holds a received byte
  bool acknowledge_ahead_ = true;
  uint32_t status_read_ = 0;

  Slave slave_ = Slave::Off;
  Frame request_, reply_;
  uint64_t position_ = 0;
  uint32_t left_ = 0;       // bytes of the message
  uint8_t message_flags_ = 0;
  bool gave_ = false;       // a byte went out since the address
};

}  // namespace

std::unique_ptr<Peripheral> make_i2c(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<I2c>(chip, spec);
}

}  // namespace costar::target::stm32
