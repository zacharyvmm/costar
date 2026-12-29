// SPI with FIFOs, of the F0, F3, F7, L4, L5, G0, G4 and WB (RM0351 ch. 42): data
// frames of 4 to 16 bits, and 4 bytes of them in each direction.  spi_bus.hpp has the
// bus, its devices and its board parameters.
//
// A write of a byte to DR puts one data frame of up to 8 bits into the FIFO, and
// a wider write two of them; reads take them out likewise.
//
// With CRCEN the CRC follows the last data frame that the transmit DMA writes, or
// without that the last one that the receive DMA reads, and CRCNEXT isn't needed
// (42.4.14, "CRC transfer managed by DMA").
//
// Unsupported: TI mode, I2S.
#include <algorithm>
#include <deque>
#include <utility>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/spi_bus.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR1 = 0x00, CR2 = 0x04, SR = 0x08, DR = 0x0C, CRCPR = 0x10, RXCRCR = 0x14, TXCRCR = 0x18, I2SCFGR = 0x1C, I2SPR = 0x20,
};
// CR1
constexpr uint32_t kSecondEdge = bit(0), kMaster = bit(2), kOn = bit(6), kLsbFirst = bit(7), kInternalSelect = bit(8),
                   kSoftwareSelect = bit(9), kReceiveOnly = bit(10), kCrc16 = bit(11), kCrcNext = bit(12), kCrcOn = bit(13),
                   kOutputEnable = bit(14), kOneLine = bit(15);
// CR2
constexpr uint32_t kDmaReceive = bit(0), kDmaTransmit = bit(1), kSelectOutput = bit(2), kSelectPulse = bit(3), kTiMode = bit(4),
                   kErrorIe = bit(5), kReceivedIe = bit(6), kEmptyIe = bit(7), kQuarterThreshold = bit(12),
                   kLastDmaReceive = bit(13), kLastDmaTransmit = bit(14);
constexpr uint32_t k8BitFrames = 7u << 8;
// SR
constexpr uint32_t kReceived = bit(0), kEmpty = bit(1), kCrcError = bit(4), kModeFault = bit(5), kOverrun = bit(6),
                   kBusy = bit(7);
constexpr uint32_t kI2sMode = bit(11);

constexpr unsigned kFifoBytes = 4;
constexpr uint32_t kCrcFollows = bit(16);  // in the transmit FIFO: this data frame is the DMA's last

class SpiV2 final : public SpiBus {
 public:
  SpiV2(Chip& chip, const PeripheralSpec& spec)
      : SpiBus(chip, spec,
               {{CR1, "CR1"}, {CR2, "CR2", k8BitFrames}, {SR, "SR", kEmpty}, {DR, "DR"}, {CRCPR, "CRCPR", 7},
                {RXCRCR, "RXCRCR"}, {TXCRCR, "TXCRCR"}, {I2SCFGR, "I2SCFGR"}, {I2SPR, "I2SPR", 2}}) {}

 private:
  void connect() override {
    transmit_dma_.connect(chip_, name() + "_tx");
    receive_dma_.connect(chip_, name() + "_rx");
    SpiBus::connect();
  }

  void on_reset() override {
    SpiBus::on_reset();
    transmit_.clear();
    receive_.clear();
    last_read_ = 0;
    crc_left_ = crc_in_ = 0;
    crc_follows_ = block_received_ = sent_crc_ = received_crc_ = false;
    status_read_ = 0;
    transmit_dma_.reset();
    receive_dma_.reset();
  }

  void on_state(StateIo& io) override {
    SpiBus::on_state(io);
    io(transmit_, receive_, last_read_, crc_left_, crc_in_, crc_follows_, block_received_, sent_crc_, received_crc_, status_read_);
    transmit_dma_.state(io);
    receive_dma_.state(io);
  }

  // ── What the registers say ──────────────────────────────────────────

  bool on() const override { return (reg_(CR1) & kOn) != 0; }
  bool master() const override { return (reg_(CR1) & kMaster) != 0; }
  // Below 4 bits the hardware takes 8.
  unsigned data_bits() const override {
    const uint32_t size = bits(reg_(CR2), 8, 4);
    return size < 3 ? 8 : size + 1;
  }
  bool lsb_first() const override { return (reg_(CR1) & kLsbFirst) != 0; }
  // Clocks run by themselves while a master only receives.
  bool receive_only() const {
    const uint32_t control = reg_(CR1);
    return (control & kReceiveOnly) != 0 || ((control & kOneLine) != 0 && (control & kOutputEnable) == 0);
  }
  bool transmit_only() const { return (~reg_(CR1) & (kOneLine | kOutputEnable)) == 0; }

  unsigned frame_bytes() const { return data_bits() > 8 ? 2 : 1; }
  size_t transmit_level() const { return transmit_.size() * frame_bytes(); }
  size_t receive_level() const { return receive_.size() * frame_bytes(); }
  bool has_room() const { return transmit_level() <= kFifoBytes / 2; }
  bool has_received() const {
    const size_t threshold = (reg_(CR2) & kQuarterThreshold) != 0 ? 1 : 2;
    return receive_level() >= threshold;
  }

  uint32_t status() const {
    const auto level = [](size_t bytes) { return static_cast<uint32_t>(std::min<size_t>(bytes, 3)); };
    const bool busy = shifting() || (on() && !transmit_.empty()) || crc_left_ != 0;
    return (reg_(SR) & (kCrcError | kModeFault | kOverrun)) | (has_received() ? kReceived : 0) | (has_room() ? kEmpty : 0) |
           (busy ? kBusy : 0) | level(receive_level()) << 9 | level(transmit_level()) << 11;
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    if (reg == SR) return status();
    if (reg == DR) return receive_.empty() ? last_read_ : packed(2);
    return reg_(reg);
  }

  // The next data frames as a read of DR sees them, each in its own byte if
  // they fit one.
  uint32_t packed(size_t most) const {
    if (frame_bytes() == 2) return receive_.front();
    uint32_t data = 0;
    for (size_t i = 0; i < std::min(most, receive_.size()); ++i) data |= uint32_t{receive_[i]} << 8 * i;
    return data;
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool clears = reg == SR && ((reg_(SR) | status_read_) & (kOverrun | kModeFault)) != 0;
    return reg == DR || clears ? std::nullopt : std::optional(kNever);
  }

  uint32_t on_read(uint32_t reg) override {
    if (reg == DR) return read_data();
    const uint32_t result = value(reg);
    if (reg == SR) {
      if ((status_read_ & kOverrun) != 0) reg_(SR) &= ~kOverrun;  // DR, then SR
      status_read_ = reg_(SR) & (kOverrun | kModeFault);
      update();
    }
    return result;
  }

  uint32_t read_data() {
    // The DMA counts an item after it has read it.
    if (crc_left_ == 0 && receive_dma_alone() && receive_dma_.remaining() == 1) block_received_ = true;
    if (!receive_.empty()) {
      const size_t frames = frame_bytes() == 2 || access_width() == 1 ? 1 : 2;
      last_read_ = packed(frames);
      receive_.erase(receive_.begin(), receive_.begin() + static_cast<std::ptrdiff_t>(std::min(frames, receive_.size())));
    }
    if ((reg_(SR) & kOverrun) != 0) status_read_ |= kOverrun; else status_read_ = 0;
    update();
    return last_read_;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CR1: write_control(value); break;
      case CR2:
        if ((value & kTiMode) != 0) return unsupported("TI mode (CR2.FRF)");
        if ((reg_(CR2) & 0xF00) != (value & 0xF00) && on()) warn_once(CR2 | 1, "CR2.DS changes while SPI is on");
        reg_(CR2) = value & 0x7FFF;
        if (bits(value, 8, 4) < 3) reg_(CR2) = (reg_(CR2) & ~0xF00u) | k8BitFrames;
        select_nss();
        break;
      case SR: reg_(SR) &= value | ~kCrcError; break;
      case DR: write_data(value); break;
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
    reg_(CR1) = value & 0xFFFF;
    if ((value & kCrcOn) != 0 && (before & kCrcOn) == 0) {
      reg_(RXCRCR) = reg_(TXCRCR) = 0;
      sent_crc_ = received_crc_ = false;
    }
    const bool fault = (value & (kSoftwareSelect | kInternalSelect | kMaster)) == (kSoftwareSelect | kMaster);
    if (fault && (value & kOn) != 0) {
      reg_(SR) |= kModeFault;  // NSS is low in software: another master
      reg_(CR1) &= ~(kOn | kMaster);
    }
    const bool turned_off = (before & kOn) != 0 && !on();
    if (turned_off || ((before ^ reg_(CR1)) & kMaster) != 0) {  // a frame doesn't survive a change of roles
      stop_shifting();
      transmit_.clear();  // what was received can still be read
      crc_left_ = 0;
      crc_follows_ = false;
    }
    select_nss();
    go_on(chip_.now());
  }

  void write_data(uint32_t value) {
    const bool wide = access_width() > 1;
    const bool last_of_dma = (reg_(CR2) & kDmaTransmit) != 0 && transmit_dma_.remaining() == 1;
    if (frame_bytes() == 2) {
      push(value & 0xFFFF);
      // A byte leaves the upper half of the data as it was, which is of no use.
      if (!wide) warn_once(CR2 | 2, "a byte is written to DR for data frames of more than 8 bits");
    } else {
      push(value & 0xFF);
      // The last of an odd number of frames that DMA writes in pairs has nothing beside it.
      const bool last_is_single = last_of_dma && (reg_(CR2) & kLastDmaTransmit) != 0;
      if (wide && !last_is_single) push(value >> 8 & 0xFF);
    }
    if (last_of_dma && (reg_(CR1) & kCrcOn) != 0) transmit_.back() |= kCrcFollows;
    go_on(chip_.now());
  }

  void push(uint32_t frame) {
    if (transmit_level() + frame_bytes() > kFifoBytes) {
      return warn_once(SR | 1, "DR is written while the transmit FIFO is full: the data is lost");
    }
    transmit_.push_back(frame);
  }

  void select_nss() {
    drive_nss(on() && master() && (reg_(CR2) & kSelectOutput) != 0 && (reg_(CR1) & kSoftwareSelect) == 0);
  }

  // ── Data frames ─────────────────────────────────────────────────────

  Time frame_time() const {
    const uint64_t divisor = uint64_t{2} << bits(reg_(CR1), 3, 3);
    return clock_hz() == 0 ? 0 : ticks_to_ns(data_bits() * divisor, clock_hz());
  }

  // Clock the next data frame, if there is one to clock.
  void go_on(Time at) {
    if (!on() || !master() || shifting()) return;
    if (crc_left_ != 0) return shift_out(next_of_crc(TXCRCR), at, frame_time());
    if (receive_only()) return shift_out(0xFFFF, at, frame_time());
    if (transmit_.empty()) return;
    shift_out(next_to_send(), at, frame_time());
  }

  uint32_t next_to_send() {
    const uint32_t data = transmit_.front() & 0xFFFF;
    crc_follows_ = (transmit_.front() & kCrcFollows) != 0;
    transmit_.pop_front();
    add_to_crc(TXCRCR, data);
    return data;
  }

  uint32_t slave_data() override {
    if (crc_left_ != 0) return next_of_crc(TXCRCR);
    crc_follows_ = false;
    return transmit_.empty() ? 0 : next_to_send();
  }

  void frame_done(uint32_t in, Time end) override {
    if (crc_left_ != 0) {
      take_crc(in);
    } else {
      if (!transmit_only()) {
        add_to_crc(RXCRCR, in);
        take(in);
      }
      if (crc_is_next()) begin_crc();
    }
    const bool pulses = (reg_(CR2) & kSelectPulse) != 0 && (reg_(CR1) & kSecondEdge) == 0;
    if (pulses) pulse_nss();
    go_on(end);
  }

  void take(uint32_t data) {
    if (receive_level() + frame_bytes() > kFifoBytes) {
      reg_(SR) |= kOverrun;
      return;
    }
    receive_.push_back(static_cast<uint16_t>(data));
  }

  // ── CRC ─────────────────────────────────────────────────────────────

  // Data of 8 or 16 bits, bit by bit into a CRC of 8 or 16.
  unsigned crc_bits() const { return data_bits() == 16 || (reg_(CR1) & kCrc16) != 0 ? 16 : 8; }

  void add_to_crc(uint32_t reg, uint32_t data) {
    if ((reg_(CR1) & kCrcOn) == 0) return;
    if (data_bits() % 8 != 0) return unsupported("a CRC over data frames that are not of 8 or 16 bits");
    // After a CRC the next one begins by itself.
    if (std::exchange(reg == TXCRCR ? sent_crc_ : received_crc_, false)) reg_(reg) = 0;
    const uint32_t top = bit(crc_bits() - 1), mask = (1u << crc_bits()) - 1;
    uint32_t crc = reg_(reg);
    for (unsigned i = 0; i < data_bits(); ++i) {
      const unsigned place = lsb_first() ? i : data_bits() - 1 - i;
      const bool invert = ((crc & top) != 0) != ((data >> place & 1) != 0);
      crc = (crc << 1 & mask) ^ (invert ? reg_(CRCPR) & mask : 0);
    }
    reg_(reg) = crc;
  }

  bool receive_dma_alone() const {
    return (reg_(CR1) & kCrcOn) != 0 && (reg_(CR2) & (kDmaReceive | kDmaTransmit)) == kDmaReceive;
  }

  // A data frame has ended: does the CRC follow it?
  bool crc_is_next() {
    const bool wrote_last = std::exchange(crc_follows_, false);
    if ((reg_(CR1) & kCrcOn) == 0) return false;
    // CRCNEXT: after the data frame that was the last in the FIFO.
    if ((reg_(CR1) & kCrcNext) != 0 && (transmit_.empty() || receive_only())) return true;
    if (wrote_last || !receive_dma_alone()) return wrote_last;
    block_received_ = false;
    update();  // the DMA takes the data frame now
    if (block_received_ && receive_dma_.remaining() != 0) {
      unsupported("a CRC with circular DMA that only receives, which the chip can't do");
    }
    return std::exchange(block_received_, false);
  }

  void begin_crc() {
    reg_(CR1) &= ~kCrcNext;
    crc_left_ = std::max(1u, crc_bits() / data_bits());
    crc_in_ = 0;
  }

  // The part of a CRC register that goes with this data frame: the high one first.
  uint32_t next_of_crc(uint32_t reg) const { return reg_(reg) >> (crc_left_ - 1) * data_bits() & ((1u << data_bits()) - 1); }

  void take_crc(uint32_t in) {
    if (!transmit_only()) {
      if (in != next_of_crc(RXCRCR)) crc_in_ = 1;
      take(in);  // software has to read it out of the FIFO
    }
    if (--crc_left_ != 0) return;
    if (crc_in_ != 0) reg_(SR) |= kCrcError;
    sent_crc_ = received_crc_ = true;
  }

  // ── Interrupts and DMA ──────────────────────────────────────────────

  void update() override {
    const uint32_t status = this->status();
    const uint32_t control = reg_(CR2);
    set_irq(0, ((status & kEmpty) != 0 && (control & kEmptyIe) != 0) ||
                   ((status & kReceived) != 0 && (control & kReceivedIe) != 0) ||
                   ((status & (kCrcError | kModeFault | kOverrun)) != 0 && (control & kErrorIe) != 0));
    transmit_dma_.set(on() && (control & kDmaTransmit) != 0 && (status & kEmpty) != 0);
    // The other DMA channel may have emptied the FIFO by now.  The last of an odd number
    // of frames that DMA reads in pairs comes alone.
    const bool single = (control & kLastDmaReceive) != 0 && !receive_.empty() && receive_dma_.remaining() == 1;
    receive_dma_.set((control & kDmaReceive) != 0 && ((this->status() & kReceived) != 0 || single));
  }

  DmaRequest transmit_dma_, receive_dma_;
  std::deque<uint32_t> transmit_;  // the FIFOs, a data frame an item
  std::deque<uint16_t> receive_;
  uint32_t last_read_ = 0;
  uint32_t crc_left_ = 0;  // data frames of the CRC that is being sent
  uint32_t crc_in_ = 0;    // 1: the other side's differs
  bool crc_follows_ = false;     // the data frame that is going out is the last that DMA wrote
  bool block_received_ = false;  // DMA has read its last data frame
  bool sent_crc_ = false, received_crc_ = false;  // TXCRCR and RXCRCR begin anew with the next data frame
  uint32_t status_read_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_spi_v2(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SpiV2>(chip, spec);
}

}  // namespace costar::target::stm32
