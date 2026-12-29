// SPI of the F1, F2 and F4 (RM0090 ch. 28): data frames of 8 or 16 bits, and one
// of them held in each direction.  spi_bus.hpp has the bus, its devices and its
// board parameters.
//
// With CRCEN the CRC follows the last data frame that the transmit DMA writes, or
// without that the last one that the receive DMA reads, and CRCNEXT isn't needed
// (28.3.9, "DMA capability with CRC").
#include <algorithm>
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

class Spi final : public SpiBus {
 public:
  Spi(Chip& chip, const PeripheralSpec& spec)
      : SpiBus(chip, spec,
               {{CR1, "CR1"}, {CR2, "CR2"}, {SR, "SR", kEmpty}, {DR, "DR"}, {CRCPR, "CRCPR", 7}, {RXCRCR, "RXCRCR"},
                {TXCRCR, "TXCRCR"}, {I2SCFGR, "I2SCFGR"}, {I2SPR, "I2SPR", 2}}) {}

 private:
  void connect() override {
    transmit_dma_.connect(chip_, name() + "_tx");
    receive_dma_.connect(chip_, name() + "_rx");
    SpiBus::connect();
  }

  void on_reset() override {
    SpiBus::on_reset();
    received_ = holding_ = 0;
    last_of_dma_ = crc_follows_ = crc_next_ = sending_crc_ = block_received_ = false;
    status_read_ = 0;
    transmit_dma_.reset();
    receive_dma_.reset();
  }

  void on_state(StateIo& io) override {
    SpiBus::on_state(io);
    io(last_of_dma_, crc_follows_, crc_next_, sending_crc_, block_received_, received_, holding_, status_read_);
    transmit_dma_.state(io);
    receive_dma_.state(io);
  }

  // ── Registers ───────────────────────────────────────────────────────

  bool on() const override { return (reg_(CR1) & kOn) != 0; }
  bool master() const override { return (reg_(CR1) & kMaster) != 0; }
  unsigned data_bits() const override { return (reg_(CR1) & k16Bits) != 0 ? 16 : 8; }
  bool lsb_first() const override { return (reg_(CR1) & kLsbFirst) != 0; }
  // Clocks run by themselves while a master only receives.
  bool receive_only() const {
    const uint32_t control = reg_(CR1);
    return (control & kReceiveOnly) != 0 || ((control & kOneLine) != 0 && (control & kOutputEnable) == 0);
  }
  bool transmit_only() const { return (~reg_(CR1) & (kOneLine | kOutputEnable)) == 0; }

  uint32_t value(uint32_t reg) const override {
    if (reg == DR) return received_;
    if (reg == SR) return reg_(SR) | (shifting() || (reg_(SR) & kEmpty) == 0 ? kBusy : 0);
    return reg_(reg);
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool clears = reg == SR && ((reg_(SR) | status_read_) & (kOverrun | kModeFault)) != 0;
    return reg == DR || clears ? std::nullopt : std::optional(kNever);
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg == SR) {
      if ((status_read_ & kOverrun) != 0) reg_(SR) &= ~kOverrun;  // DR, then SR
      status_read_ = reg_(SR) & (kOverrun | kModeFault);
      update();
    } else if (reg == DR) {
      // The DMA counts an item after it has read it.
      if (!sending_crc_ && receive_dma_alone() && receive_dma_.remaining() == 1) block_received_ = true;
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
      stop_shifting();
      crc_follows_ = crc_next_ = sending_crc_ = false;
    }
    select_nss();
    const bool loaded = (reg_(SR) & kEmpty) == 0;
    if (on() && master() && (receive_only() || loaded) && !shifting()) start_frame(chip_.now());
  }

  void write_data(uint16_t data) {
    holding_ = data;
    last_of_dma_ = (reg_(CR1) & kCrcOn) != 0 && (reg_(CR2) & kDmaTransmit) != 0 && transmit_dma_.remaining() == 1;
    reg_(SR) &= ~kEmpty;
    if (on() && master() && !shifting() && !receive_only()) start_frame(chip_.now());
  }

  void select_nss() {
    drive_nss(on() && master() && (reg_(CR2) & kSelectOutput) != 0 && (reg_(CR1) & kSoftwareSelect) == 0);
  }

  // ── Data frames ─────────────────────────────────────────────────────

  Time frame_time() const {
    const uint64_t divisor = uint64_t{2} << bits(reg_(CR1), 3, 3);
    return clock_hz() == 0 ? 0 : ticks_to_ns(data_bits() * divisor, clock_hz());
  }

  void start_frame(Time at) { shift_out(next_out(), at, frame_time()); }

  uint32_t slave_data() override { return next_out(); }

  // What goes out in the frame that begins.
  uint32_t next_out() {
    sending_crc_ = std::exchange(crc_next_, false);
    crc_follows_ = false;
    if (sending_crc_) return reg_(TXCRCR);
    if (master() && receive_only()) return 0xFFFF;
    if ((reg_(SR) & kEmpty) != 0) return 0;  // a slave that has nothing to say
    reg_(SR) |= kEmpty;
    crc_follows_ = std::exchange(last_of_dma_, false);
    add_to_crc(TXCRCR, holding_);
    return holding_;
  }

  void frame_done(uint32_t in, Time end) override {
    if (!transmit_only()) take(in);
    if (!std::exchange(sending_crc_, false)) crc_next_ = crc_is_next();
    if (!master()) return;
    const bool more = crc_next_ || (reg_(SR) & kEmpty) == 0 || receive_only();
    if (on() && more) start_frame(end);
  }

  bool receive_dma_alone() const {
    return (reg_(CR1) & kCrcOn) != 0 && (reg_(CR2) & (kDmaReceive | kDmaTransmit)) == kDmaReceive;
  }

  // A data frame has ended: does the CRC follow it?
  bool crc_is_next() {
    const bool wrote_last = std::exchange(crc_follows_, false);
    if ((reg_(CR1) & kCrcOn) == 0) return false;
    // CRCNEXT: after the data frame that was the last in DR.
    if ((reg_(CR1) & kCrcNext) != 0 && ((reg_(SR) & kEmpty) != 0 || receive_only())) {
      reg_(CR1) &= ~kCrcNext;
      return true;
    }
    if (receive_dma_alone()) {
      block_received_ = false;
      update();  // the DMA takes the data frame now
    }
    const bool read_last = std::exchange(block_received_, false);
    const DmaRequest& dma = wrote_last ? transmit_dma_ : receive_dma_;
    if ((wrote_last || read_last) && dma.remaining() != 0) unsupported("a CRC with circular DMA, which the manual doesn't describe");
    return wrote_last || read_last;
  }

  void take(uint32_t data) {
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

  void add_to_crc(uint32_t reg, uint32_t data) {
    if ((reg_(CR1) & kCrcOn) == 0) return;
    const unsigned width = data_bits();
    const uint32_t top = bit(width - 1);
    const uint32_t mask = (1u << width) - 1;
    uint32_t crc = reg_(reg) ^ (data & mask);
    for (unsigned i = 0; i < width; ++i) crc = (crc & top) != 0 ? (crc << 1 ^ reg_(CRCPR)) & mask : crc << 1 & mask;
    reg_(reg) = crc;
  }

  void update() override {
    const uint32_t status = reg_(SR);
    const uint32_t control = reg_(CR2);
    set_irq(0, ((status & kEmpty) != 0 && (control & kEmptyIe) != 0) ||
                   ((status & kReceived) != 0 && (control & kReceivedIe) != 0) ||
                   ((status & (kCrcError | kModeFault | kOverrun)) != 0 && (control & kErrorIe) != 0));
    transmit_dma_.set(on() && (control & kDmaTransmit) != 0 && (reg_(SR) & kEmpty) != 0);
    receive_dma_.set((control & kDmaReceive) != 0 && (reg_(SR) & kReceived) != 0);
  }

  DmaRequest transmit_dma_, receive_dma_;
  // Of a CRC, one after the other:
  bool last_of_dma_ = false;     // DR holds the last data frame that DMA writes
  bool crc_follows_ = false;     // it is going out
  bool block_received_ = false;  // or DMA has read the last one
  bool crc_next_ = false;        // the next frame is the CRC
  bool sending_crc_ = false;
  uint32_t received_ = 0;
  uint32_t holding_ = 0;  // DR of the transmitter
  uint32_t status_read_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_spi(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Spi>(chip, spec);
}

}  // namespace costar::target::stm32
