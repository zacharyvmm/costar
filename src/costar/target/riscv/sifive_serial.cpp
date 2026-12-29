// The FE310-G002's SPI (manual ch. 19) and I2C (ch. 21, OpenCores' controller).
#include <algorithm>
#include <deque>
#include <format>
#include <optional>

#include "costar_i2c.h"
#include "costar_spi.h"
#include "costar/target/params.hpp"
#include "costar/target/riscv/peripherals.hpp"
#include "costar/target/spi_wire.hpp"

namespace costar::target::riscv {

namespace {

constexpr uint32_t bit(unsigned index) { return 1u << index; }

// ── SPI ───────────────────────────────────────────────────────────────

// On a costar channel device of the same name, with the frames of
// include/costar_spi.h: one request per byte.  The part's chip select in the
// protocol is csid.  With csmode AUTO each byte is a transaction of its own;
// with HOLD one lasts until csmode, csid or csdef is written.  With OFF, for a
// part that firmware selects through a GPIO pin, nothing is selected, and MISO
// reads 1s.
//
// An answer must arrive before its byte ends on the bus: a wire to a SPI part
// needs no latency.
//
// The flash of QSPI0 is part of the board's memory.  Firmware that turns its
// memory mapping off (fctrl) talks to what is on the channel device instead.
// Dual and quad data lines, and frames shorter than a byte, are unsupported.
//
// `irqs`: the interrupt.  Parameters: clock_hz (16000000), until the PRCI says
// otherwise.
class SifiveSpi final : public WordPeripheral {
 public:
  SifiveSpi(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    hz_ = params.number("clock_hz", 16'000'000);
    params.finish();
  }

  std::vector<DeviceSpec> devices() const override {
    return {{.name = name(), .kind = DeviceKind::Channel, .quantum = kSpiQuantum}};
  }
  void set_clock(uint64_t hz) override { hz_ = hz; }

  void reset() override {
    registers_.fill(0);
    reg(kDivider) = 3;
    reg(kSelectIdle) = 0xF;
    reg(kDelay0) = 1 << 16 | 1;
    reg(kDelay1) = 1;
    reg(kFormat) = 8 << 16;
    reg(kMapped) = 1;
    reg(kMappedFormat) = 0x0003'0007;
    transmit_.clear();
    received_.clear();
    shifting_ = awaiting_ = false;
    open_.reset();
    chip_.schedule(*this, kNever);
    update();
  }

  void state(StateIo& io) override { io(hz_, registers_, transmit_, received_, shifting_, awaiting_, open_, tag_, miso_, done_at_); }

  // Freedom Metal writes one byte to txdata. Other accesses are still words.
  void write(uint32_t offset, uint32_t value, unsigned width) override {
    if (width == 1 && offset == kTransmit) return write_word(offset, value & 0xFF);
    WordPeripheral::write(offset, value, width);
  }

  void receive(std::string_view, Frame frame) override {
    const bool answers = frame.size() > COSTAR_SPI_REPLY_HEADER && frame[1] == tag_ && awaiting_;
    if (!answers) return;
    awaiting_ = false;
    if (frame[2] != COSTAR_SPI_OK) return unsupported("the SPI part refused a request");
    miso_ = frame[COSTAR_SPI_REPLY_HEADER];
  }

  void on_time() override {
    shifting_ = false;
    const bool keeps = (reg(kFormat) & kTransmitOnly) == 0;
    if (awaiting_) {
      awaiting_ = false;
      chip_.trace("warning", 0, name() + ": no answer before the byte ended: nothing is attached, or the wire has a latency");
    }
    if (keeps && received_.size() < kFifo) received_.push_back(in_order(miso_));
    start_byte(done_at_);
    update();
  }

 private:
  enum Reg : uint32_t {
    kDivider = 0x00, kClockMode = 0x04, kSelectId = 0x10, kSelectIdle = 0x14, kSelectMode = 0x18, kDelay0 = 0x28, kDelay1 = 0x2C,
    kFormat = 0x40, kTransmit = 0x48, kReceive = 0x4C, kTransmitMark = 0x50, kReceiveMark = 0x54, kMapped = 0x60,
    kMappedFormat = 0x64, kInterruptEnable = 0x70, kInterruptPending = 0x74, kEnd = 0x78,
  };
  static constexpr size_t kFifo = 8;
  static constexpr uint32_t kProtocol = 3, kLsbFirst = bit(2), kTransmitOnly = bit(3);  // fmt
  static constexpr uint32_t kAuto = 0, kHold = 2;                                       // csmode

  uint32_t& reg(uint32_t offset) { return registers_[offset / 4]; }
  uint32_t reg(uint32_t offset) const { return registers_[offset / 4]; }

  static bool exists(uint32_t offset) {
    static constexpr uint32_t kAll[] = {kDivider, kClockMode, kSelectId, kSelectIdle, kSelectMode, kDelay0, kDelay1, kFormat,
                                        kTransmit, kReceive, kTransmitMark, kReceiveMark, kMapped, kMappedFormat,
                                        kInterruptEnable, kInterruptPending};
    return std::ranges::find(kAll, offset) != std::end(kAll);
  }

  std::optional<uint32_t> value(uint32_t offset) const override {
    constexpr uint32_t kFullOrEmpty = bit(31);
    if (!exists(offset)) return std::nullopt;
    if (offset == kTransmit) return transmit_.size() >= kFifo ? kFullOrEmpty : 0;
    if (offset == kReceive) return received_.empty() ? kFullOrEmpty : received_.front();
    if (offset == kInterruptPending) return pending();
    return reg(offset);
  }

  std::optional<Time> steady_until(uint32_t offset) const override {
    return offset == kReceive && !received_.empty() ? std::nullopt : std::optional(kNever);
  }

  uint32_t read_word(uint32_t offset) override {
    const uint32_t now = value(offset).value_or(0);
    if (offset == kReceive && !received_.empty()) {
      received_.pop_front();
      update();
    }
    return now;
  }

  void write_word(uint32_t offset, uint32_t value) override {
    if (!exists(offset) || offset == kReceive || offset == kInterruptPending) return;
    if (offset == kTransmit) {
      if (transmit_.size() < kFifo) transmit_.push_back(static_cast<uint8_t>(value));
      if (!shifting_) start_byte(chip_.now());
      return update();
    }
    if (offset == kFormat) {
      if ((value & kProtocol) != 0) return unsupported("dual or quad data lines (fmt.proto)");
      if ((value >> 16 & 0xF) != 8) return unsupported(std::format("frames of {} bits (fmt.len)", value >> 16 & 0xF));
    }
    const bool deselects = offset == kSelectId || offset == kSelectMode || offset == kSelectIdle;
    if (deselects && reg(offset) != value) release();
    reg(offset) = value;
    update();
  }

  uint8_t in_order(uint8_t byte) const {
    if ((reg(kFormat) & kLsbFirst) == 0) return byte;
    uint8_t reversed = 0;
    for (unsigned n = 0; n < 8; ++n) reversed |= static_cast<uint8_t>((byte >> n & 1) << (7 - n));
    return reversed;
  }

  void start_byte(Time at) {
    if (transmit_.empty()) return;
    const uint8_t out = transmit_.front();
    transmit_.pop_front();
    shifting_ = true;
    miso_ = 0xFF;
    // sck is the bus clock divided by 2 (div + 1).
    const uint64_t byte_cycles = 8 * 2 * uint64_t{(reg(kDivider) & 0xFFF) + 1};
    done_at_ = at + time_of_tick(byte_cycles, hz_);
    chip_.schedule(*this, done_at_);

    const uint32_t mode = reg(kSelectMode) & 3;
    if (mode != kAuto && mode != kHold) return;
    const auto part = static_cast<uint8_t>(reg(kSelectId));
    uint8_t flags = open_ ? 0 : COSTAR_SPI_SELECT;
    if (mode == kAuto) flags |= COSTAR_SPI_DESELECT;
    open_ = mode == kHold ? std::optional(part) : std::nullopt;
    awaiting_ = true;
    chip_.send(name(), {part, ++tag_, flags, 0, 1, 0, 1, in_order(out)});
  }

  void release() {
    if (!open_) return;
    chip_.send(name(), {*open_, ++tag_, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
    open_.reset();
  }

  uint32_t pending() const {
    const bool room = transmit_.size() < (reg(kTransmitMark) & 7);
    const bool data = received_.size() > (reg(kReceiveMark) & 7);
    return uint32_t{room} | uint32_t{data} << 1;
  }
  void update() {
    if (!irqs_.empty()) chip_.set_irq(irqs_[0], (pending() & reg(kInterruptEnable)) != 0);
  }

  const std::vector<unsigned> irqs_;
  uint64_t hz_;
  std::array<uint32_t, kEnd / 4> registers_{};
  std::deque<uint8_t> transmit_, received_;
  bool shifting_ = false, awaiting_ = false;
  std::optional<uint8_t> open_;  // the part that HOLD keeps selected
  uint8_t tag_ = 0, miso_ = 0;
  Time done_at_ = 0;
};

// ── I2C ───────────────────────────────────────────────────────────────

// A master, on a costar channel device of the same name with the frames of
// include/costar_i2c.h.  Every command is a request that holds the bus, so a
// part acknowledges or refuses each byte when it is on the bus.  Until its
// answer arrives the transfer goes on (SR.TIP), so a wire's latency slows the bus
// down, and a bus that nothing is attached to keeps firmware waiting.
//
// Nobody else's transfers cause BUSY, and arbitration is never lost.
//
// `irqs`: the interrupt.  Parameters: clock_hz (16000000), until the PRCI says
// otherwise.
class OpenCoresI2c final : public Peripheral {
 public:
  OpenCoresI2c(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), irqs_(spec.irqs) {
    ParamReader params(spec.params, spec.name);
    hz_ = params.number("clock_hz", 16'000'000);
    params.finish();
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }
  void set_clock(uint64_t hz) override { hz_ = hz; }

  void reset() override {
    prescale_ = 0xFFFF;
    control_ = transmit_ = received_ = command_ = 0;
    refused_ = busy_ = interrupt_ = open_ = false;
    phase_ = Phase::Idle;
    chip_.schedule(*this, kNever);
    update();
  }

  void state(StateIo& io) override {
    io(hz_, prescale_, control_, transmit_, received_, command_, refused_, busy_, interrupt_, open_, phase_, address_, reads_, tag_,
       done_at_, answered_);
  }

  uint32_t read(uint32_t offset, unsigned width) override { return peek(offset, width).value_or(0); }

  // The registers are bytes, which drivers access as bytes or as words.
  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override {
    switch (offset) {
      case kPrescaleLow: return prescale_ & 0xFF;
      case kPrescaleHigh: return prescale_ >> 8;
      case kControl: return control_;
      case kData: return received_;
      case kCommand: return status();
      default: return std::nullopt;
    }
  }

  std::optional<Steady> steady(uint32_t offset, unsigned width) const override {
    return Steady{peek(offset, width).value_or(0)};
  }

  void write(uint32_t offset, uint32_t value, unsigned) override {
    value &= 0xFF;
    switch (offset) {
      case kPrescaleLow: prescale_ = (prescale_ & 0xFF00) | value; return;
      case kPrescaleHigh: prescale_ = (prescale_ & 0xFF) | value << 8; return;
      case kControl:
        control_ = value;
        return update();
      case kData: transmit_ = value; return;
      case kCommand: return command(value);
      default: return;
    }
  }

  void receive(std::string_view, Frame frame) override {
    const bool answers = phase_ != Phase::Idle && !answered_ && frame.size() >= COSTAR_I2C_REPLY_HEADER && frame[2] == tag_;
    if (!answers) return;
    answered_ = true;
    if (frame[3] == COSTAR_I2C_BAD_REQUEST) return chip_.unsupported(name() + ": whatever is on the I2C bus refused a request as malformed");
    refused_ = frame[3] != COSTAR_I2C_ACK;
    if (frame.size() > COSTAR_I2C_REPLY_HEADER) received_ = frame[COSTAR_I2C_REPLY_HEADER];
    if (done_at_ <= chip_.now()) phase_done();
  }

  void on_time() override {
    if (answered_) phase_done();
  }

 private:
  enum Offset : uint32_t { kPrescaleLow = 0x00, kPrescaleHigh = 0x04, kControl = 0x08, kData = 0x0C, kCommand = 0x10 };
  static constexpr uint32_t kOn = bit(7), kInterruptOn = bit(6);                                              // CTR
  static constexpr uint32_t kStart = bit(7), kStop = bit(6), kRead = bit(5), kWrite = bit(4), kNack = bit(3), kAcknowledge = bit(0);
  enum class Phase : uint8_t { Idle, Data, Stop };

  uint32_t status() const {
    const bool in_progress = phase_ != Phase::Idle;
    return uint32_t{refused_} << 7 | uint32_t{busy_} << 6 | uint32_t{in_progress} << 1 | uint32_t{interrupt_};
  }

  // A bit takes five periods of the prescaled clock.
  Time bit_times(unsigned count) const { return time_of_tick(uint64_t{count} * 5 * (prescale_ + 1), hz_); }

  void command(uint32_t value) {
    if ((value & kAcknowledge) != 0) interrupt_ = false;
    update();
    const bool does_something = (value & (kStart | kStop | kRead | kWrite)) != 0;
    if ((control_ & kOn) == 0 || !does_something) return;
    if (phase_ != Phase::Idle) return chip_.trace("warning", 0, name() + ": a command during a transfer is ignored");
    command_ = value;
    if ((value & kStart) != 0) {
      if ((value & kWrite) == 0) return chip_.unsupported(name() + ": a start without an address");
      const bool repeated = open_;
      address_ = static_cast<uint8_t>(transmit_ >> 1);
      reads_ = (transmit_ & 1) != 0;
      busy_ = open_ = true;
      return request(Phase::Data, (reads_ ? COSTAR_I2C_MSG_READ : 0u) | (repeated ? COSTAR_I2C_MSG_RESTART : 0u), std::nullopt, 0, 10);
    }
    if ((value & kWrite) != 0) return request(Phase::Data, 0, static_cast<uint8_t>(transmit_), 0, 9);
    if ((value & kRead) != 0) return request(Phase::Data, COSTAR_I2C_MSG_READ, std::nullopt, 1, 9);
    stop();
  }

  void stop() {
    if (!open_) {
      phase_ = Phase::Idle;
      return finish();
    }
    request(Phase::Stop, COSTAR_I2C_MSG_STOP | (reads_ ? COSTAR_I2C_MSG_READ : 0u), std::nullopt, 0, 1);
  }

  void request(Phase phase, uint32_t flags, std::optional<uint8_t> data, uint8_t reads, unsigned bit_count) {
    phase_ = phase;
    answered_ = false;
    const bool stops = (flags & COSTAR_I2C_MSG_STOP) != 0;
    const auto message = static_cast<uint8_t>(flags | (stops ? 0u : COSTAR_I2C_MSG_HOLD));
    const uint8_t length = data ? 1 : reads;
    Frame frame{0, address_, ++tag_, message, 0, length};
    if (data) frame.push_back(*data);
    done_at_ = chip_.now() + bit_times(bit_count);
    chip_.schedule(*this, done_at_);
    chip_.send(name(), std::move(frame));
  }

  void phase_done() {
    const bool was_stop = std::exchange(phase_, Phase::Idle) == Phase::Stop;
    if (was_stop) {
      open_ = busy_ = false;
      return finish();
    }
    if ((command_ & kRead) != 0) refused_ = (command_ & kNack) != 0;  // the bit that this master sent
    if ((command_ & kStop) != 0) return stop();
    finish();
  }

  void finish() {
    interrupt_ = true;
    update();
  }

  void update() {
    if (!irqs_.empty()) chip_.set_irq(irqs_[0], interrupt_ && (control_ & kInterruptOn) != 0);
  }

  const std::vector<unsigned> irqs_;
  uint64_t hz_;
  uint32_t prescale_ = 0xFFFF, control_ = 0, transmit_ = 0, received_ = 0, command_ = 0;
  bool refused_ = false, busy_ = false, interrupt_ = false;
  bool open_ = false;  // a transaction
  Phase phase_ = Phase::Idle;
  uint8_t address_ = 0;
  bool reads_ = false;
  uint8_t tag_ = 0;
  Time done_at_ = 0;
  bool answered_ = false;
};

}  // namespace

std::unique_ptr<Peripheral> make_sifive_spi(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SifiveSpi>(chip, spec);
}
std::unique_ptr<Peripheral> make_opencores_i2c(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<OpenCoresI2c>(chip, spec);
}

}  // namespace costar::target::riscv
