// I2C0 and I2C1 (datasheet 4.3; Synopsys DW_apb_i2c), master and slave, on the
// channel device of the same name with the frames of include/costar_i2c.h.
//
// As a master, every bus event is a request that holds the bus
// (COSTAR_I2C_MSG_HOLD): the address, each byte written or read, the stop.  So
// a part acknowledges or refuses each one when it is on the bus.  Until the
// answer arrives the clock is stretched: a frame that is lost, or a bus
// nothing is attached to, leaves it waiting, so firmware needs a timeout.  A
// transaction that has no stop yet keeps the bus between two bytes, also while
// IC_ENABLE is 0: the Pico SDK turns it off and on before each call, and goes on
// with the transaction of the last one (nostop).
//
// As a slave, it takes requests for its own address and answers when firmware
// has handled them, with the bus running at slave_hz.  What is in the transmit
// FIFO when a master begins to read, or refuses a byte because it wants no more,
// is flushed (4.3.10.1).  Turned off or reset in the middle of a request, it lets
// go of the bus: the master reads 1s, or finds its byte refused.
//
// Unsupported: the START byte (IC_TAR.GC_OR_START with SPECIAL).  Arbitration
// is never lost.
//
// Board: `irqs` = the interrupt; `dreq` = its first request line (TX, RX).
// Parameters:
//   slave_hz     the bit rate of a master elsewhere (100000)
//   nack_others  as a slave, refuse other addresses (true); false on a bus where
//                something else answers for them
#include <algorithm>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "costar_i2c.h"
#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

namespace {

enum : uint32_t {
  CON = 0x00, TAR = 0x04, SAR = 0x08, DATA_CMD = 0x10, SS_HCNT = 0x14, SS_LCNT = 0x18, FS_HCNT = 0x1C, FS_LCNT = 0x20,
  INTR_STAT = 0x2C, INTR_MASK = 0x30, RAW_INTR_STAT = 0x34, RX_TL = 0x38, TX_TL = 0x3C, CLR_INTR = 0x40,
  CLR_RX_UNDER = 0x44, CLR_RX_OVER = 0x48, CLR_TX_OVER = 0x4C, CLR_RD_REQ = 0x50, CLR_TX_ABRT = 0x54,
  CLR_RX_DONE = 0x58, CLR_ACTIVITY = 0x5C, CLR_STOP_DET = 0x60, CLR_START_DET = 0x64, CLR_GEN_CALL = 0x68,
  ENABLE = 0x6C, STATUS = 0x70, TXFLR = 0x74, RXFLR = 0x78, SDA_HOLD = 0x7C, TX_ABRT_SOURCE = 0x80,
  SLV_DATA_NACK_ONLY = 0x84, DMA_CR = 0x88, DMA_TDLR = 0x8C, DMA_RDLR = 0x90, SDA_SETUP = 0x94,
  ACK_GENERAL_CALL = 0x98, ENABLE_STATUS = 0x9C, FS_SPKLEN = 0xA0, CLR_RESTART_DET = 0xA8, COMP_PARAM_1 = 0xF4,
  COMP_VERSION = 0xF8, COMP_TYPE = 0xFC,
};
// CON
constexpr uint32_t kMaster = bit(0), k10BitSlave = bit(3), k10BitMaster = bit(4), kRestarts = bit(5), kSlaveOff = bit(6),
                   kEmptyWhenDone = bit(8), kHoldWhenFull = bit(9);
// DATA_CMD, and what the FIFOs hold
constexpr uint16_t kRead = 1u << 8, kStop = 1u << 9, kRestart = 1u << 10, kFirstByte = 1u << 11;
// Interrupts
constexpr uint32_t kRxUnder = bit(0), kRxOver = bit(1), kRxFull = bit(2), kTxOver = bit(3), kTxEmpty = bit(4),
                   kReadRequest = bit(5), kAborted = bit(6), kReadDone = bit(7), kActivity = bit(8), kStopSeen = bit(9), kStartSeen = bit(10),
                   kGeneralCall = bit(11), kRestartSeen = bit(12);
// TX_ABRT_SOURCE
constexpr uint32_t kNoAddress = bit(0), kNo10BitAddress = bit(1), kNoData = bit(3), kNoGeneralCall = bit(4),
    kStaleData = bit(13), kReadAsSlave = bit(15), kByUser = bit(16);
constexpr size_t kDepth = 16;

class I2c final : public Model {
 public:
  I2c(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table()),
        slave_hz_(static_cast<uint64_t>(std::max<int64_t>(param<int64_t>("slave_hz", 100'000), 1))),
        nack_others_(param("nack_others", true)) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void receive(std::string_view, Frame frame) override {
    if (frame.size() < COSTAR_I2C_REPLY_HEADER) return;
    const auto address = static_cast<uint16_t>(frame[0] << 8 | frame[1]);
    // Its own requests ask for a byte at most, so nothing this long answers one.
    const bool is_request = frame.size() >= COSTAR_I2C_REQUEST_HEADER + COSTAR_I2C_MESSAGE_HEADER;
    if (!master() || is_request) return serve_master(std::move(frame), address);
    if (!awaiting_ || frame[2] != tag_ || address != address_) return;
    awaiting_ = false;
    status_ = frame[3];
    data_in_ = frame.size() > COSTAR_I2C_REPLY_HEADER ? frame[COSTAR_I2C_REPLY_HEADER] : 0xFF;
    if (status_ == COSTAR_I2C_BAD_REQUEST) return unsupported("whatever is on the I2C bus refused a request as malformed");
    if (ends_ == kNever) phase_done();
    update();
  }

 private:
  enum class Phase : uint8_t { Quiet, Address, Write, Read, Stop };
  enum class Slave : uint8_t { Off, Address, Written, WaitsForRoom, WaitsForData, Read };

  static Registers table() {
    return {{CON, "IC_CON", 0x65, 0x3FF}, {TAR, "IC_TAR", 0x55, 0xFFF}, {SAR, "IC_SAR", 0x55, 0x3FF},
            {DATA_CMD, "IC_DATA_CMD", 0, 0x7FF}, {SS_HCNT, "IC_SS_SCL_HCNT", 0x28, 0xFFFF},
            {SS_LCNT, "IC_SS_SCL_LCNT", 0x2F, 0xFFFF}, {FS_HCNT, "IC_FS_SCL_HCNT", 6, 0xFFFF},
            {FS_LCNT, "IC_FS_SCL_LCNT", 0xD, 0xFFFF}, {INTR_STAT, "IC_INTR_STAT", 0, 0},
            {INTR_MASK, "IC_INTR_MASK", 0x8FF, 0x1FFF}, {RAW_INTR_STAT, "IC_RAW_INTR_STAT", 0, 0},
            {RX_TL, "IC_RX_TL", 0, 0xFF}, {TX_TL, "IC_TX_TL", 0, 0xFF}, {CLR_INTR, "IC_CLR_INTR", 0, 0},
            {CLR_RX_UNDER, "IC_CLR_RX_UNDER", 0, 0}, {CLR_RX_OVER, "IC_CLR_RX_OVER", 0,
            0},
            {CLR_TX_OVER, "IC_CLR_TX_OVER", 0, 0}, {CLR_RD_REQ, "IC_CLR_RD_REQ", 0, 0},
            {CLR_TX_ABRT, "IC_CLR_TX_ABRT", 0, 0}, {CLR_RX_DONE, "IC_CLR_RX_DONE", 0, 0},
            {CLR_ACTIVITY, "IC_CLR_ACTIVITY", 0, 0}, {CLR_STOP_DET, "IC_CLR_STOP_DET", 0,
            0},
            {CLR_START_DET, "IC_CLR_START_DET", 0, 0}, {CLR_GEN_CALL, "IC_CLR_GEN_CALL", 0, 0},
            {ENABLE, "IC_ENABLE", 0, 7}, {STATUS, "IC_STATUS", 6, 0}, {TXFLR, "IC_TXFLR", 0, 0},
            {RXFLR, "IC_RXFLR", 0, 0}, {SDA_HOLD, "IC_SDA_HOLD", 1,
            0xFFFFFF},
            {TX_ABRT_SOURCE, "IC_TX_ABRT_SOURCE", 0, 0}, {SLV_DATA_NACK_ONLY, "IC_SLV_DATA_NACK_ONLY", 0, 1},
            {DMA_CR, "IC_DMA_CR", 0, 3}, {DMA_TDLR, "IC_DMA_TDLR", 0, 0xF}, {DMA_RDLR, "IC_DMA_RDLR", 0, 0xF},
            {SDA_SETUP, "IC_SDA_SETUP", 0x64, 0xFF}, {ACK_GENERAL_CALL, "IC_ACK_GENERAL_CALL", 1, 1},
            {ENABLE_STATUS, "IC_ENABLE_STATUS", 0, 0}, {FS_SPKLEN, "IC_FS_SPKLEN", 7,
            0xFF},
            {CLR_RESTART_DET, "IC_CLR_RESTART_DET", 0, 0}, {COMP_PARAM_1, "IC_COMP_PARAM_1", 0, 0},
            {COMP_VERSION, "IC_COMP_VERSION", 0x3230312A, 0}, {COMP_TYPE, "IC_COMP_TYPE", 0x44570140, 0}};
  }

  bool aliases_read() const override { return true; }
  void before_reset() override { abandon(); }
  void on_reset() override {
    be_quiet();
    commands_.clear();
    received_.clear();
    raw_ = 0;
    flushed_ = false;
    update();
  }
  void on_state(StateIo& io) override {
    io(commands_, received_, raw_, flushed_, phase_, ends_, open_, just_started_, reading_, awaiting_, address_,
       tag_, status_, data_in_, stops_, first_byte_, owes_answer_);
    io(slave_, request_, reply_, position_, left_, flags_);
  }

  bool on() const { return (reg_(ENABLE) & 1) != 0; }
  bool master() const { return (reg_(CON) & kMaster) != 0; }

  Time bits_time(uint64_t count) const {
    if (!master()) return ticks_to_ns(count, slave_hz_);
    const bool standard = bits(reg_(CON), 1, 2) == 1;
    const uint64_t high = reg_(standard ? SS_HCNT : FS_HCNT) + uint64_t{reg_(FS_SPKLEN)} + 7;
    const uint64_t low = reg_(standard ? SS_LCNT : FS_LCNT) + uint64_t{1};
    return ticks_to_ns(count * (high + low), clocks().sys_hz());
  }

  void begin(Phase phase, unsigned bits) {
    phase_ = phase;
    ends_ = time_add(chip_.now(), bits_time(bits));
  }

  // ── As a master ─────────────────────────────────────────────────────

  // One request that keeps the bus: a start (or a stop) if it has no bytes.
  void request(uint8_t flags, std::optional<uint8_t> data, unsigned length) {
    const uint8_t direction = reading_ ? COSTAR_I2C_MSG_READ : 0;
    Frame frame{static_cast<uint8_t>(address_ >> 8), static_cast<uint8_t>(address_), ++tag_,
                static_cast<uint8_t>(flags | direction), 0, static_cast<uint8_t>(length)};
    if (data) frame.push_back(*data);
    awaiting_ = (flags & COSTAR_I2C_MSG_STOP) == 0;  // the answer to a stop says nothing
    status_ = COSTAR_I2C_ACK;
    chip_.send(name(), std::move(frame));
  }

  // The next command, if the bus is quiet.
  void go_on() {
    const bool blocked = (reg_(ENABLE) & bit(2)) != 0;
    if (!on() || !master() || phase_ != Phase::Quiet || commands_.empty() || blocked) return;
    const uint16_t command = commands_.front();
    const bool reads = (command & kRead) != 0;
    if (!open_ || reads != reading_ || ((command & kRestart) != 0 && !just_started_)) return start(reads);
    if (reads && received_.size() >= kDepth && (reg_(CON) & kHoldWhenFull) != 0) return;
    commands_.erase(commands_.begin());
    just_started_ = false;
    stops_ = (command & kStop) != 0;
    begin(reads ? Phase::Read : Phase::Write, 9);
    if (reads) {
      request(COSTAR_I2C_MSG_HOLD, std::nullopt, 1);
    } else {
      request(COSTAR_I2C_MSG_HOLD, static_cast<uint8_t>(command), 1);
    }
  }
  void start(bool reads) {
    const uint32_t target = reg_(TAR);
    const bool special = (target & bit(11)) != 0, ten_bits = (reg_(CON) & k10BitMaster) != 0;
    if (special && (target & bit(10)) != 0) return unsupported("a START byte (IC_TAR.GC_OR_START)");
    address_ = static_cast<uint16_t>(special ? 0 : ten_bits ? COSTAR_I2C_ADDR_10_BITS | bits(target, 0, 10) :
                                     bits(target, 0, 7));
    reading_ = reads;
    raw_ |= kStartSeen | kActivity | (open_ ? kRestartSeen : 0);
    begin(Phase::Address, ten_bits ? 19 : 10);
    request(static_cast<uint8_t>(COSTAR_I2C_MSG_HOLD | (open_ ? COSTAR_I2C_MSG_RESTART : 0)), std::nullopt, 0);
  }

  // A phase is over when its time is, and its answer here.
  void phase_done() {
    if (phase_ == Phase::Quiet || awaiting_ || ends_ != kNever) return;
    const Phase finished = std::exchange(phase_, Phase::Quiet);
    const bool acknowledged = status_ == COSTAR_I2C_ACK;
    switch (finished) {
      case Phase::Address:
        if (!acknowledged) {
          return abort(address_ == 0                         ? kNoGeneralCall
                       : address_ >= COSTAR_I2C_ADDR_10_BITS ? kNo10BitAddress
                                                             : kNoAddress);
        }
        open_ = just_started_ = true;
        break;
      case Phase::Write:
        if (!acknowledged) return abort(kNoData);
        if (stops_) return begin(Phase::Stop, 1);
        break;
      case Phase::Read:
        store(data_in_);
        if (stops_) return begin(Phase::Stop, 1);
        break;
      case Phase::Stop:
        if (open_) request(COSTAR_I2C_MSG_STOP, std::nullopt, 0);
        open_ = false;
        raw_ |= kStopSeen;
        break;
      case Phase::Quiet: break;
    }
    go_on();
  }
  // Empty the transmit FIFO, which takes nothing more until firmware has read
  // CLR_TX_ABRT.
  void flush(uint32_t why) {
    reg_(TX_ABRT_SOURCE) = why | static_cast<uint32_t>(commands_.size()) << 23;
    commands_.clear();
    flushed_ = true;
    raw_ |= kAborted;
  }
  // The controller gives up, and sends a stop.
  void abort(uint32_t why) {
    flush(why);
    awaiting_ = false;
    begin(Phase::Stop, 1);
  }
  // Between two bytes of its transaction, a master holds the bus.
  bool holds_bus() const { return master() && open_ && phase_ == Phase::Quiet; }
  // Lets go of the bus.
  void abandon() {
    if (master() && (open_ || phase_ == Phase::Address)) request(COSTAR_I2C_MSG_STOP, std::nullopt, 0);
    be_quiet();
  }
  void be_quiet() {
    if (slave_ != Slave::Off) {
      const bool only_reads = reading_ && slave_ != Slave::Address && position_ == request_.size();
      if (only_reads) reply_.resize(reply_.size() + left_, 0xFF);
      answer(only_reads ? COSTAR_I2C_ACK : slave_ == Slave::Address ? COSTAR_I2C_NACK_ADDRESS : COSTAR_I2C_NACK_DATA);
    }
    phase_ = Phase::Quiet;
    ends_ = kNever;
    open_ = awaiting_ = just_started_ = owes_answer_ = false;
    slave_ = Slave::Off;
    request_.clear();
  }

  void store(uint8_t data) {
    if (received_.size() >= kDepth) {
      raw_ |= kRxOver;
    } else {
      received_.push_back(static_cast<uint16_t>(data | (std::exchange(first_byte_, false) ? kFirstByte : 0)));
    }
  }

  // ── As a slave ──────────────────────────────────────────────────────

  bool is_own(uint16_t address) const {
    if (address == 0) return (reg_(ACK_GENERAL_CALL) & 1) != 0;
    const bool ten_bits = (reg_(CON) & k10BitSlave) != 0;
    return address == (ten_bits ? COSTAR_I2C_ADDR_10_BITS | reg_(SAR) : bits(reg_(SAR), 0, 7));
  }
  void serve_master(Frame request, uint16_t address) {
    if (request.size() < COSTAR_I2C_REQUEST_HEADER + COSTAR_I2C_MESSAGE_HEADER) return;
    const bool listens = on() && !master() && (reg_(CON) & kSlaveOff) == 0 && !held_in_reset();
    if (!listens || !is_own(address)) {
      if (nack_others_) chip_.send(name(), {request[0], request[1], request[2], COSTAR_I2C_NACK_ADDRESS});
      return;
    }
    if (slave_ != Slave::Off) {
      const bool only_stop = (request[3] & COSTAR_I2C_MSG_STOP) != 0 && request[4] == 0 && request[5] == 0;
      if (!only_stop) return chip_.send(name(), {request[0], request[1], request[2], COSTAR_I2C_BAD_REQUEST});
      // The master has given up waiting for the byte that is on the bus.
      slave_ = Slave::Off;
      ends_ = kNever;
      request_.clear();
      stopped();
      return update();
    }
    address_ = address;
    request_ = std::move(request);
    reply_ = {request_[0], request_[1], request_[2], COSTAR_I2C_ACK};
    position_ = COSTAR_I2C_REQUEST_HEADER;
    next_message();
    update();
  }
  void next_message() {
    if (position_ + COSTAR_I2C_MESSAGE_HEADER > request_.size()) {
      if ((flags_ & COSTAR_I2C_MSG_HOLD) == 0 && open_) stopped();
      return answer(COSTAR_I2C_ACK);
    }
    const uint8_t before = flags_;
    flags_ = request_[position_];
    left_ = static_cast<uint32_t>(request_[position_ + 1] << 8 | request_[position_ + 2]);
    position_ += COSTAR_I2C_MESSAGE_HEADER;
    const bool reads = (flags_ & COSTAR_I2C_MSG_READ) != 0;
    const bool only_stop = left_ == 0 && (flags_ & COSTAR_I2C_MSG_STOP) != 0;
    const bool starts = !open_ || (flags_ & COSTAR_I2C_MSG_RESTART) != 0 || ((before ^ flags_) & COSTAR_I2C_MSG_READ) != 0;
    if (!starts || only_stop) return next_byte();
    refuse_last();
    raw_ |= kActivity | kStartSeen | (open_ ? kRestartSeen : 0) | (address_ == 0 ? kGeneralCall : 0);
    open_ = true;
    reading_ = reads;
    first_byte_ = !reads;
    slave_ = Slave::Address;
    ends_ = time_add(chip_.now(), bits_time(10));
  }
  // A master that reads acknowledges a byte by going on to the next; the last
  // one it refuses, and then it starts again or stops.
  void refuse_last() {
    if (!std::exchange(owes_answer_, false)) return;
    raw_ |= kReadDone;
    if (!commands_.empty()) flush(kStaleData);
  }
  void stopped() {
    refuse_last();
    open_ = false;
    raw_ |= kStopSeen;
  }
  void next_byte() {
    slave_ = Slave::Off;
    if (left_ == 0) {
      if ((flags_ & COSTAR_I2C_MSG_STOP) != 0 && open_) stopped();
      return next_message();
    }
    if (!reading_) {
      slave_ = Slave::Written;
      ends_ = time_add(chip_.now(), bits_time(9));
    } else {
      slave_ = Slave::WaitsForData;
      owes_answer_ = false;
      if (commands_.empty()) raw_ |= kReadRequest;
      go_on_as_slave();
    }
  }
  // Firmware has read or written the FIFOs.
  void go_on_as_slave() {
    if (slave_ == Slave::WaitsForData && !commands_.empty()) {
      if ((commands_.front() & kRead) != 0) return flush(kReadAsSlave);  // only a master reads
      reply_.push_back(static_cast<uint8_t>(commands_.front()));
      commands_.erase(commands_.begin());
      slave_ = Slave::Read;
      ends_ = time_add(chip_.now(), bits_time(9));
    } else if (slave_ == Slave::WaitsForRoom && received_.size() < kDepth) {
      take_written();
    }
  }
  void take_written() {
    if (received_.size() >= kDepth && (reg_(CON) & kHoldWhenFull) != 0) {
      slave_ = Slave::WaitsForRoom;
      return;
    }
    if (reg_(SLV_DATA_NACK_ONLY) != 0) return answer(COSTAR_I2C_NACK_DATA);
    store(position_ < request_.size() ? request_[position_] : 0);
    ++position_;
    --left_;
    next_byte();
  }
  void slave_time() {
    if (slave_ == Slave::Address) {
      if (reading_ && !commands_.empty()) flush(kStaleData);
      return next_byte();
    }
    if (slave_ == Slave::Written) return take_written();
    if (slave_ != Slave::Read) return;
    --left_;
    owes_answer_ = true;
    next_byte();
  }
  void answer(uint8_t status) {
    slave_ = Slave::Off;
    reply_[3] = status;
    if (status != COSTAR_I2C_ACK) reply_.resize(COSTAR_I2C_REPLY_HEADER);
    request_.clear();
    chip_.send(name(), std::exchange(reply_, {}));
  }

  // ── Registers ───────────────────────────────────────────────────────

  void on_time() override {
    ends_ = kNever;
    if (master()) {
      phase_done();
    } else {
      slave_time();
    }
    update();
  }

  uint32_t raw() const {
    const bool sent = (reg_(CON) & kEmptyWhenDone) == 0 || !master() || phase_ == Phase::Quiet;
    const bool empty = on() && commands_.size() <= reg_(TX_TL) && sent;
    return raw_ | (empty ? kTxEmpty : 0) | (received_.size() > reg_(RX_TL) ? kRxFull : 0);
  }
  void update() {
    set_irq(0, (raw() & reg_(INTR_MASK)) != 0);
    const uint32_t dma = reg_(DMA_CR);
    set_dreq(0, on() && (dma & 2) != 0 && !flushed_ && commands_.size() <= reg_(DMA_TDLR));
    set_dreq(1, on() && (dma & 1) != 0 && received_.size() > reg_(DMA_RDLR));
    chip_.schedule(*this, ends_);
  }

  // The interrupt that reading this register clears.
  static uint32_t cleared_by(uint32_t reg) {
    switch (reg) {
      case CLR_INTR: return 0x1FFF;
      case CLR_RX_UNDER: return kRxUnder;
      case CLR_RX_OVER: return kRxOver;
      case CLR_TX_OVER: return kTxOver;
      case CLR_RD_REQ: return kReadRequest;
      case CLR_TX_ABRT: return kAborted;
      case CLR_RX_DONE: return kReadDone;
      case CLR_ACTIVITY: return kActivity;
      case CLR_STOP_DET: return kStopSeen;
      case CLR_START_DET: return kStartSeen;
      case CLR_GEN_CALL: return kGeneralCall;
      case CLR_RESTART_DET: return kRestartSeen;
      default: return 0;
    }
  }
  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg == DATA_CMD) {
      if (received_.empty()) {
        raw_ |= kRxUnder;
      } else {
        received_.erase(received_.begin());
      }
    } else if (const uint32_t cleared = cleared_by(reg); cleared != 0) {
      raw_ &= ~cleared;
      if ((cleared & kAborted) != 0) {
        reg_(TX_ABRT_SOURCE) = 0;
        flushed_ = false;
      }
    } else {
      return result;
    }
    go_on();
    go_on_as_slave();
    update();
    return result;
  }
  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == DATA_CMD || cleared_by(reg) != 0 ? std::nullopt : std::optional(kNever);
  }
  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case DATA_CMD: return received_.empty() ? 0 : received_.front();
      case INTR_STAT: return raw() & reg_(INTR_MASK);
      case RAW_INTR_STAT: return raw();
      case TXFLR: return static_cast<uint32_t>(commands_.size());
      case RXFLR: return static_cast<uint32_t>(received_.size());
      case ENABLE_STATUS: return on() ? 1 : 0;
      case STATUS: {
        const bool as_master = phase_ != Phase::Quiet || (master() && open_),
        as_slave = !master() && (open_ || slave_ != Slave::Off);
        return (as_master || as_slave ? bit(0) : 0) | (commands_.size() < kDepth ? bit(1) : 0) |
            (commands_.empty() ? bit(2) : 0) |
               (received_.empty() ? 0 : bit(3)) | (received_.size() >= kDepth ? bit(4) : 0) | (as_master ? bit(5) : 0) |
               (as_slave ? bit(6) : 0);
      }
      default: return reg_(reg);
    }
  }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == DATA_CMD) {
      if (!on()) return warn_once(DATA_CMD | 1, "IC_DATA_CMD is written while IC_ENABLE is 0");
      if (commands_.size() >= kDepth) {
        raw_ |= kTxOver;
      } else if (!flushed_) {
        commands_.push_back(static_cast<uint16_t>(value));
      }
    } else if (reg == ENABLE) {
      const bool was_on = on();
      reg_(ENABLE) = value & ~2u;
      if (was_on && !on()) {
        if (!holds_bus()) abandon();
        commands_.clear();
        received_.clear();
        flushed_ = false;
        raw_ = 0;
      } else if ((value & 2) != 0 && master() && (open_ || phase_ != Phase::Quiet)) {
        abort(kByUser);
      }
    } else {
      if (reg == CON && (value & kMaster) == 0 && holds_bus()) abandon();  // it becomes a slave
      reg_(reg) = value;
    }
    go_on();
    go_on_as_slave();
    update();
  }

  const uint64_t slave_hz_;
  const bool nack_others_;

  std::vector<uint16_t> commands_;  // the transmit FIFO, as written to DATA_CMD
  std::vector<uint16_t> received_;
  uint32_t raw_ = 0;                // the interrupts that stay until cleared
  bool flushed_ = false;            // an abort empties the transmit FIFO
  Phase phase_ = Phase::Quiet;
  Time ends_ = kNever;              // the phase, or the slave's byte
  bool open_ = false;               // a transaction: its address was acknowledged
  bool just_started_ = false;       // which satisfies the command's RESTART
  bool reading_ = false;
  bool awaiting_ = false;
  uint16_t address_ = 0;            // as in frames
  uint8_t tag_ = 0;
  uint8_t status_ = COSTAR_I2C_ACK;
  uint8_t data_in_ = 0xFF;
  bool stops_ = false;              // after the present byte
  bool first_byte_ = false;         // the next one received is the first after its address
  bool owes_answer_ = false;        // whether the master wants more after the byte it has read

  Slave slave_ = Slave::Off;
  Frame request_, reply_;
  size_t position_ = 0;             // in request_
  uint32_t left_ = 0;               // bytes of the message
  uint8_t flags_ = 0;               // of the message
};

}  // namespace

std::unique_ptr<Model> make_i2c(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<I2c>(chip, spec); }

}  // namespace costar::target::rp2040
