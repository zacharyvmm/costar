// The newer I2C, with TIMINGR and ISR (F0, F3, F7, G0, G4, H7, L0, L4; RM0433
// ch. 47, RM0385 ch. 30), master and slave, on a costar channel device of the
// same name with the frames of include/costar_i2c.h.
//
// As a master, every bus event is a request that holds the bus
// (COSTAR_I2C_MSG_HOLD): the address, each byte written or read, the stop.  So
// a part acknowledges or refuses each one when it is on the bus.  Bit times
// come from TIMINGR and the clock that RCC selects.  Until the answer to a
// request arrives the clock is stretched: a wire's latency slows the bus down,
// and a frame that is lost, or a bus nothing is attached to, leaves it waiting,
// so firmware needs a timeout.
//
// As a slave, it takes requests for its own addresses and answers when firmware
// has handled them, with the bus running at slave_hz.  Turned off or reset in the
// middle of a request, it lets go of the bus: the master reads 1s, or finds its
// byte refused.  As a master in a transaction, it ends that with a stop.
//
// SMBus, PEC and the timeouts are unsupported.  Nobody else's transfers cause
// BUSY, and arbitration is never lost.
//
// Board: `irqs` = event, error (the same line twice where a chip joins them).
// Parameters:
//   slave_hz   the bit rate of a master elsewhere (100000)
//   nack_others  as a slave, refuse other addresses (true); false on a bus where
//              something else answers for them
#include <algorithm>
#include <optional>

#include "costar_i2c.h"
#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR1 = 0x00, CR2 = 0x04, OAR1 = 0x08, OAR2 = 0x0C, TIMINGR = 0x10, TIMEOUTR = 0x14, ISR = 0x18, ICR = 0x1C, PECR = 0x20,
  RXDR = 0x24, TXDR = 0x28,
};
// CR1
constexpr uint32_t kOn = bit(0), kEmptyIe = bit(1), kReceivedIe = bit(2), kAddressedIe = bit(3), kNackIe = bit(4),
                   kStopIe = bit(5), kCompleteIe = bit(6), kErrorIe = bit(7), kDmaTransmit = bit(14), kDmaReceive = bit(15),
                   kSlaveByteControl = bit(16), kNoStretch = bit(17), kGeneralCall = bit(19);
constexpr uint32_t kSmbus = bit(20) | bit(21) | bit(22) | bit(23);  // SMBHEN, SMBDEN, ALERTEN, PECEN
// CR2
constexpr uint32_t kRead = bit(10), k10Bits = bit(11), kHeaderOnly = bit(12), kStart = bit(13), kStop = bit(14),
                   kRefuse = bit(15), kReload = bit(24), kAutoEnd = bit(25);
// ISR
constexpr uint32_t kEmpty = bit(0), kWantsByte = bit(1), kReceived = bit(2), kAddressed = bit(3), kNacked = bit(4),
                   kStopSeen = bit(5), kComplete = bit(6), kReloadWanted = bit(7), kOverrun = bit(10), kErrors = 0x3F00,
                   kBusy = bit(15), kGives = bit(16);
constexpr uint32_t kClearedByIcr = kAddressed | kNacked | kStopSeen | kErrors;
constexpr unsigned kMatchedAddress = 17;

class I2cV2 final : public Model {
 public:
  I2cV2(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{CR1, "CR1"}, {CR2, "CR2"}, {OAR1, "OAR1"}, {OAR2, "OAR2"}, {TIMINGR, "TIMINGR"}, {TIMEOUTR, "TIMEOUTR"},
               {ISR, "ISR", kEmpty}, {ICR, "ICR"}, {PECR, "PECR"}, {RXDR, "RXDR"}, {TXDR, "TXDR"}}),
        slave_hz_(static_cast<uint64_t>(std::max<int64_t>(int_param(spec, "slave_hz", 100'000), 1))),
        nack_others_(flag_param(spec, "nack_others", true)) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void receive(std::string_view, Frame frame) override {
    if (frame.size() < COSTAR_I2C_REPLY_HEADER) return;
    const uint16_t address = static_cast<uint16_t>(frame[0] << 8 | frame[1]);
    if (awaiting_ && frame[2] == tag_ && address == address_) {
      awaiting_ = false;
      status_ = frame[3];
      if (frame.size() > COSTAR_I2C_REPLY_HEADER) shift_ = frame[COSTAR_I2C_REPLY_HEADER];
      if (status_ == COSTAR_I2C_BAD_REQUEST) return unsupported("whatever is on the I2C bus refused a request as malformed");
      continue_bus();
      return update();
    }
    serve_master(std::move(frame), address);
    update();
  }

 private:
  // What is happening on the bus, as a master.
  enum class Bus : uint8_t { Quiet, Address, DataOut, DataIn, Stop };
  // Where a slave is in a request.
  enum class Slave : uint8_t { Off, Address, Take, Give, WaitForRoom, WaitForData, WaitForControl };

  void connect() override {
    transmit_dma_.connect(chip_, name() + "_tx");
    receive_dma_.connect(chip_, name() + "_rx");
  }

  bool has_own_clock() const override { return true; }
  void on_reset() override {
    let_go();
    transmit_dma_.reset();
    receive_dma_.reset();
  }

  void on_state(StateIo& io) override {
    io(bus_, done_at_, awaiting_, master_, open_, reading_, address_, tag_, status_, left_, shift_, in_shift_, slave_,
       request_, reply_, position_, message_left_, message_flags_, slave_open_);
    transmit_dma_.state(io);
    receive_dma_.state(io);
  }

  // As a master in a transaction: whoever acknowledged its address, or is about to, gets a stop.
  void end_transaction() {
    const bool refused = !awaiting_ && status_ != COSTAR_I2C_ACK;
    if ((open_ || bus_ == Bus::Address) && !refused) request(COSTAR_I2C_MSG_STOP, std::nullopt, 0);
  }

  // Switching it off lets go of the bus and forgets what was going on.
  void let_go() {
    end_transaction();
    if (slave_ != Slave::Off) {
      const bool only_reads = (message_flags_ & COSTAR_I2C_MSG_READ) != 0 && position_ == request_.size();
      if (only_reads) reply_.resize(reply_.size() + message_left_, 0xFF);
      send_answer(only_reads ? COSTAR_I2C_ACK : COSTAR_I2C_NACK_DATA);
    }
    bus_ = Bus::Quiet;
    done_at_ = kNever;
    awaiting_ = master_ = open_ = false;
    in_shift_ = false;
    left_ = 0;
    slave_ = Slave::Off;
    slave_open_ = false;
    request_.clear();
    reg_(ISR) = kEmpty;
    reg_(CR2) &= ~(kStart | kStop | kRefuse);
  }

  // ── Registers ───────────────────────────────────────────────────────

  bool on() const { return (reg_(CR1) & kOn) != 0; }

  uint32_t value(uint32_t reg) const override { return reg == ICR ? 0 : reg_(reg); }

  std::optional<Time> steady_until(uint32_t reg) const override { return reg == RXDR ? std::nullopt : std::optional(kNever); }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg == RXDR && (reg_(ISR) & kReceived) != 0) {
      data_read();
      update();
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CR1: write_control(value); break;
      case CR2: write_transfer(value); break;
      case TIMINGR:
        if (on() && value != reg_(TIMINGR)) {
          warn_once(TIMINGR | 1, "TIMINGR is written while I2C is on (CR1.PE): ignored");
        } else {
          reg_(TIMINGR) = value;
        }
        break;
      case TIMEOUTR:
        if ((value & (bit(15) | bit(31))) != 0) return unsupported("bus timeouts (TIMEOUTR.TIMOUTEN, TEXTEN)");
        reg_(TIMEOUTR) = value;
        break;
      case ISR:
        if ((value & kEmpty) != 0) reg_(ISR) |= kEmpty;  // flushes TXDR
        if ((value & kWantsByte) != 0 && (reg_(CR1) & kNoStretch) != 0) reg_(ISR) |= kWantsByte;
        break;
      case ICR: clear_flags(value); break;
      case TXDR: write_data(static_cast<uint8_t>(value)); break;
      case RXDR: case PECR: break;
      default: reg_(reg) = value & 0xFFFF;
    }
    update();
  }

  void write_control(uint32_t value) {
    if ((value & kSmbus) != 0) return unsupported("SMBus mode and packet error checking (CR1.SMBHEN, SMBDEN, ALERTEN, PECEN)");
    reg_(CR1) = value;
    if (on()) return;
    let_go();
    schedule_next();
  }

  void write_transfer(uint32_t value) {
    // START, STOP and NACK are set by firmware and cleared by the hardware.
    const uint32_t requests = (value | reg_(CR2)) & (kStart | kStop | kRefuse);
    reg_(CR2) = (value & 0x03FF'FFFF & ~(kStart | kStop | kRefuse)) | (on() ? requests : 0);
    if (!on()) return;
    if ((value & (kStart | kStop)) != 0) reg_(ISR) &= ~kComplete;
    const uint32_t count = bits(value, 16, 8);
    if ((reg_(ISR) & kReloadWanted) != 0 && count != 0) {
      reg_(ISR) &= ~kReloadWanted;
      left_ = count;
      if (slave_ == Slave::WaitForControl) return slave_step();
    }
    go_on();
  }

  void clear_flags(uint32_t value) {
    const bool address_seen = (value & reg_(ISR) & kAddressed) != 0;
    reg_(ISR) &= ~(value & kClearedByIcr);
    if (address_seen) {
      if (slave_ == Slave::Off) return go_on();
      if (slave_control()) left_ = bits(reg_(CR2), 16, 8);
      slave_step();
    }
  }

  // ── The bus as a master ─────────────────────────────────────────────

  uint64_t kernel_hz() const {
    const bool stopped = clock_hz() == 0;  // its bus, by stop mode, which only WUPEN lets it work through
    if (stopped && (reg_(CR1) & bit(18)) == 0) return 0;
    return rcc() != nullptr ? rcc()->running_kernel(*this) : clock_hz();
  }

  bool has_clock() const override { return kernel_hz() != 0; }

  Time bit_time() const {
    const uint32_t timing = reg_(TIMINGR);
    const uint64_t low = bits(timing, 0, 8) + 1, high = bits(timing, 8, 8) + 1, prescaler = bits(timing, 28, 4) + 1;
    // After each edge the clock line is sampled for 2 to 3 cycles, through the
    // digital filter.
    const uint64_t synchronization = 5 + 2 * uint64_t{bits(reg_(CR1), 8, 4)};
    return ticks_to_ns((low + high) * prescaler + synchronization, kernel_hz());
  }

  void begin(Bus what, unsigned bits, Time at) {
    bus_ = what;
    if (kernel_hz() == 0) {
      warn_once(TIMINGR | 2, "a transfer begins without a clock for I2C (RCC): it never ends");
      done_at_ = kNever;
    } else {
      done_at_ = time_add(at, bits * bit_time());
    }
    schedule_next();
  }

  // One request that keeps the bus: a start (or a stop) if it has no bytes.
  void request(uint8_t flags, std::optional<uint8_t> data, unsigned length, bool write_first = false) {
    const uint8_t direction = reading_ ? COSTAR_I2C_MSG_READ : 0;
    Frame frame{static_cast<uint8_t>(address_ >> 8), static_cast<uint8_t>(address_), ++tag_};
    if (write_first) frame.insert(frame.end(), {COSTAR_I2C_MSG_RESTART, 0, 0});
    frame.insert(frame.end(), {static_cast<uint8_t>(flags | direction), 0, static_cast<uint8_t>(length)});
    if (data) frame.push_back(*data);
    awaiting_ = (flags & COSTAR_I2C_MSG_STOP) == 0;  // the answer to a stop says nothing
    status_ = COSTAR_I2C_ACK;
    if (reading_) shift_ = 0xFF;
    chip_.send(name(), std::move(frame));
  }

  // Start whatever is asked for and possible now that the bus is quiet.
  void go_on() {
    if (bus_ != Bus::Quiet || slave_ != Slave::Off || slave_open_) return;
    const Time at = chip_.now();
    const uint32_t control = reg_(CR2);
    if (!master_) {
      if ((control & kStart) != 0) send_address(at);
      return;
    }
    if ((control & kStop) != 0 && !in_shift_) return begin(Bus::Stop, 1, at);
    if (!open_ || in_shift_ || (reg_(ISR) & kReloadWanted) != 0) return;
    if (left_ == 0) return block_done(at);
    if (!reading_ && (reg_(ISR) & kEmpty) != 0) {
      reg_(ISR) |= kWantsByte;
    } else if (!reading_) {
      send_byte(at);
    } else {
      begin(Bus::DataIn, 9, at);
      request(COSTAR_I2C_MSG_HOLD, std::nullopt, 1);
    }
  }

  // NBYTES bytes went over the bus.
  void block_done(Time at) {
    const uint32_t control = reg_(CR2);
    if ((control & kStart) != 0) {  // CR2 is the next transfer's already
      send_address(at);
    } else if ((control & kReload) != 0) {
      reg_(ISR) |= kReloadWanted;
    } else if ((control & kAutoEnd) != 0) {
      begin(Bus::Stop, 1, at);
    } else {
      reg_(ISR) |= kComplete;
    }
  }

  // A (repeated) start and the address.
  void send_address(Time at) {
    const uint32_t control = reg_(CR2);
    reading_ = (control & kRead) != 0;
    const bool ten_bits = (control & k10Bits) != 0;
    address_ = static_cast<uint16_t>(ten_bits ? COSTAR_I2C_ADDR_10_BITS | bits(control, 0, 10) : bits(control, 1, 7));
    // A read from a 10-bit address begins with a write of all of it, unless
    // firmware has done that before.
    const bool whole_first = ten_bits && reading_ && (control & kHeaderOnly) == 0;
    const unsigned time = whole_first ? 1 + 18 + 1 + 9 : ten_bits && !reading_ ? 1 + 18 : 1 + 9;
    master_ = true;
    reg_(ISR) = (reg_(ISR) | kBusy) & ~(kComplete | kReloadWanted);
    left_ = bits(control, 16, 8);
    begin(Bus::Address, time, at);
    request(COSTAR_I2C_MSG_HOLD | COSTAR_I2C_MSG_RESTART, std::nullopt, 0, whole_first);
  }

  void send_byte(Time at) {
    shift_ = static_cast<uint8_t>(reg_(TXDR));
    reg_(ISR) |= kEmpty | (left_ > 1 ? kWantsByte : 0);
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
      case Bus::Address:
        reg_(CR2) &= ~kStart;
        open_ = status_ == COSTAR_I2C_ACK;
        if (!open_) return refused();
        break;
      case Bus::DataOut:
        --left_;
        if (status_ != COSTAR_I2C_ACK) {
          open_ = false;
          return refused();
        }
        break;
      case Bus::DataIn:
        --left_;
        store(shift_);
        break;
      case Bus::Stop:
        if (open_) request(COSTAR_I2C_MSG_STOP, std::nullopt, 0);
        master_ = open_ = false;
        reg_(CR2) &= ~kStop;
        reg_(ISR) = (reg_(ISR) & ~(kBusy | kWantsByte | kComplete | kReloadWanted)) | kStopSeen;
        break;
      case Bus::Quiet: break;
    }
    go_on();
  }

  // The hardware ends a transfer that a part refuses.
  void refused() {
    reg_(ISR) = (reg_(ISR) | kNacked) & ~kWantsByte;
    begin(Bus::Stop, 1, chip_.now());
  }

  // A received byte goes to RXDR, or waits in the shift register, which stops
  // the clock.
  void store(uint8_t data) {
    if ((reg_(ISR) & kReceived) == 0) {
      reg_(RXDR) = data;
      reg_(ISR) |= kReceived;
    } else {
      shift_ = data;
      in_shift_ = true;
    }
  }

  void data_read() {
    reg_(ISR) &= ~kReceived;
    if (in_shift_) {
      in_shift_ = false;
      store(shift_);
    }
    if (slave_ != Slave::Off) return slave_step();
    go_on();
  }

  void write_data(uint8_t data) {
    if (!on()) return warn_once(TXDR | 1, "TXDR is written while I2C is off: the byte is lost");
    reg_(TXDR) = data;
    reg_(ISR) &= ~(kEmpty | kWantsByte);
    if (slave_ != Slave::Off) return slave_step();
    go_on();
  }

  // ── As a slave ──────────────────────────────────────────────────────

  // The address as ADDCODE has it, if it is one of this part's.
  std::optional<uint32_t> matched(uint16_t address) const {
    if (!on() || master_ || bus_ != Bus::Quiet) return std::nullopt;
    if (address == 0) return (reg_(CR1) & kGeneralCall) != 0 ? std::optional<uint32_t>(0) : std::nullopt;
    const uint32_t own = reg_(OAR1), second = reg_(OAR2);
    const bool ten_bits = bits(own, 10, 1) != 0;
    if (bits(own, 15, 1) != 0 && address == (ten_bits ? COSTAR_I2C_ADDR_10_BITS | bits(own, 0, 10) : bits(own, 1, 7))) {
      return ten_bits ? 0x78 | bits(own, 8, 2) : address;
    }
    if (bits(second, 15, 1) == 0 || (address & COSTAR_I2C_ADDR_10_BITS) != 0) return std::nullopt;
    const uint32_t masked = bits(second, 8, 3);  // so many low bits don't count
    if (static_cast<uint32_t>(address) >> masked != bits(second, 1, 7) >> masked) return std::nullopt;
    const bool reserved = (address >> 3) == 0 || (address >> 3) == 0xF;
    return masked != 0 && reserved ? std::nullopt : std::optional<uint32_t>(address);
  }

  bool slave_control() const { return (reg_(CR1) & kSlaveByteControl) != 0; }
  bool stretches() const { return (reg_(CR1) & kNoStretch) == 0; }
  bool gives() const { return (reg_(ISR) & kGives) != 0; }

  void serve_master(Frame request, uint16_t address) {
    if (request.size() < COSTAR_I2C_REQUEST_HEADER + COSTAR_I2C_MESSAGE_HEADER) return;
    const bool only_stop = (request[3] & COSTAR_I2C_MSG_STOP) != 0 && request[4] == 0 && request[5] == 0;
    if (works() && slave_ != Slave::Off && only_stop && address == (request_[0] << 8 | request_[1])) {
      // The master has given up waiting for the byte that is on the bus.
      slave_ = Slave::Off;
      done_at_ = kNever;
      request_.clear();
      slave_stopped();
      schedule_next();
      return go_on();  // a start that waited for the bus
    }
    const auto code = works() && slave_ == Slave::Off ? matched(address) : std::nullopt;
    if (!code) {
      if (nack_others_) chip_.send(name(), {request[0], request[1], request[2], COSTAR_I2C_NACK_ADDRESS});
      return;
    }
    request_ = std::move(request);
    reply_ = {request_[0], request_[1], request_[2], COSTAR_I2C_ACK};
    position_ = COSTAR_I2C_REQUEST_HEADER;
    if (!slave_open_) message_flags_ = 0;
    // A read from a 10-bit address begins with a write of all of it, so it matches twice.
    const bool only_read = (address & COSTAR_I2C_ADDR_10_BITS) != 0 && (request_[COSTAR_I2C_REQUEST_HEADER] & COSTAR_I2C_MSG_READ) != 0;
    if (!slave_open_ && only_read) request_.insert(request_.begin() + COSTAR_I2C_REQUEST_HEADER, {COSTAR_I2C_MSG_RESTART, 0, 0});
    reg_(ISR) = (reg_(ISR) & 0xFFFF) | *code << kMatchedAddress | (reg_(ISR) & kGives);
    next_message(!slave_open_);
  }

  void next_message(bool start) {
    if (position_ + COSTAR_I2C_MESSAGE_HEADER > request_.size()) {
      const bool held = (message_flags_ & COSTAR_I2C_MSG_HOLD) != 0;
      if (!held && (message_flags_ & COSTAR_I2C_MSG_STOP) == 0) slave_stopped();
      return answer(COSTAR_I2C_ACK);
    }
    const uint8_t before = message_flags_;
    message_flags_ = request_[position_];
    message_left_ = static_cast<uint32_t>(request_[position_ + 1] << 8 | request_[position_ + 2]);
    position_ += COSTAR_I2C_MESSAGE_HEADER;
    const bool turned = ((before ^ message_flags_) & COSTAR_I2C_MSG_READ) != 0;
    start |= (message_flags_ & COSTAR_I2C_MSG_RESTART) != 0 || turned || (before & COSTAR_I2C_MSG_STOP) != 0;
    if (!start || (message_left_ == 0 && (message_flags_ & COSTAR_I2C_MSG_STOP) != 0)) return next_byte();
    slave_open_ = true;
    slave_ = Slave::Address;
    reg_(CR2) &= ~kRefuse;
    const uint32_t direction = (message_flags_ & COSTAR_I2C_MSG_READ) != 0 ? kGives : 0;
    reg_(ISR) = (reg_(ISR) & ~(kGives | kWantsByte)) | kBusy | kAddressed | direction;
    if (!stretches()) slave_step();
  }

  void next_byte() {
    if (message_left_ == 0) {
      if ((message_flags_ & COSTAR_I2C_MSG_STOP) != 0) slave_stopped();
      return next_message(false);
    }
    if (gives()) {
      if ((reg_(ISR) & kEmpty) != 0) {
        if (stretches()) {
          slave_ = Slave::WaitForData;
          reg_(ISR) |= kWantsByte;
          return;
        }
        reg_(ISR) |= kOverrun;
        reg_(TXDR) = 0xFF;
      }
      shift_ = static_cast<uint8_t>(reg_(TXDR));
      reg_(ISR) |= kEmpty | kWantsByte;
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
        if ((reg_(ISR) & kAddressed) == 0 || !stretches()) next_byte();
        return;
      case Slave::WaitForRoom:
        if (!in_shift_) next_byte();
        return;
      case Slave::WaitForData:
        if ((reg_(ISR) & kEmpty) == 0) next_byte();
        return;
      case Slave::WaitForControl:
        if ((reg_(ISR) & kReloadWanted) == 0) acknowledge();
        return;
      case Slave::Take:
      case Slave::Give: break;
    }
    if (done_at_ > chip_.now()) return;
    done_at_ = kNever;
    --message_left_;
    if (slave_ == Slave::Give) {
      reply_.push_back(shift_);
      return next_byte();
    }
    // A fault on the wire can make a message longer than the request it is in.
    const uint8_t data = position_ < request_.size() ? request_[position_] : 0;
    ++position_;
    if (!stretches() && (reg_(ISR) & kReceived) != 0) {
      reg_(ISR) |= kOverrun;  // RXDR keeps the older byte
      reg_(CR2) |= kRefuse;
      return acknowledge();
    }
    store(data);
    const bool controlled = slave_control() && (reg_(CR2) & kReload) != 0;
    if (controlled && left_ > 0 && --left_ == 0) {
      slave_ = Slave::WaitForControl;  // firmware decides on ACK or NACK
      reg_(ISR) |= kReloadWanted;
      return;
    }
    acknowledge();
  }

  void acknowledge() {
    if ((reg_(CR2) & kRefuse) == 0) return next_byte();
    reg_(CR2) &= ~kRefuse;
    slave_stopped();
    answer(COSTAR_I2C_NACK_DATA);
  }

  void slave_stopped() {
    if (!slave_open_) return;
    // A master refuses the last byte it reads.
    reg_(ISR) = (reg_(ISR) & ~(kBusy | kWantsByte | kReloadWanted)) | kStopSeen | (gives() ? kNacked : 0);
    slave_open_ = false;
  }

  void answer(uint8_t status) {
    slave_ = Slave::Off;
    done_at_ = kNever;
    schedule_next();
    send_answer(status);
    go_on();  // a start that waited for the bus
  }
  void send_answer(uint8_t status) {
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
    const uint32_t control = reg_(CR1), status = reg_(ISR);
    const auto active = [&](uint32_t flags, uint32_t enable) { return (status & flags) != 0 && (control & enable) != 0; };
    set_irq(0, active(kWantsByte, kEmptyIe) || active(kReceived, kReceivedIe) || active(kAddressed, kAddressedIe) ||
                   active(kNacked, kNackIe) || active(kStopSeen, kStopIe) || active(kComplete | kReloadWanted, kCompleteIe));
    set_irq(1, active(kErrors, kErrorIe));
    transmit_dma_.set((control & kDmaTransmit) != 0 && (reg_(ISR) & kWantsByte) != 0);
    receive_dma_.set((control & kDmaReceive) != 0 && (reg_(ISR) & kReceived) != 0);
  }

  const uint64_t slave_hz_;
  const bool nack_others_;
  DmaRequest transmit_dma_, receive_dma_;

  Bus bus_ = Bus::Quiet;
  Time done_at_ = kNever;   // the event on the bus is over (then its answer counts)
  bool awaiting_ = false;
  bool master_ = false;     // from a start to the stop
  bool open_ = false;       // a part acknowledged its address: it needs a stop
  bool reading_ = false;
  uint16_t address_ = 0;
  uint8_t tag_ = 0;
  uint8_t status_ = COSTAR_I2C_ACK;
  uint32_t left_ = 0;       // bytes of NBYTES
  uint8_t shift_ = 0;
  bool in_shift_ = false;   // shift_ holds a received byte that waits for RXDR

  Slave slave_ = Slave::Off;
  Frame request_, reply_;
  uint64_t position_ = 0;
  uint32_t message_left_ = 0;
  uint8_t message_flags_ = 0;
  bool slave_open_ = false;  // from a start to the stop
};

}  // namespace

std::unique_ptr<Peripheral> make_i2c_v2(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<I2cV2>(chip, spec);
}

}  // namespace costar::target::stm32
