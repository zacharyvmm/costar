// SPI of the H7 (RM0433 ch. 50): data frames of 4 to 32 bits through FIFOs, in
// transfers of a known length (TSIZE) or endless ones, started with CSTART.
// spi_bus.hpp has the bus, its devices and its other board parameters.
//
// An access to TXDR or RXDR moves as many data frames as fit its width.  In the FIFOs, a frame
// takes the bytes that its bits need: three for 17 to 24 bits, though its access is of 32.
//
// A master is in one of these states, and what moves it on is in the functions named:
//
//   idle       CSTART = 0
//   waiting    CSTART = 1, for data to send or for a clock (go_on)
//   pausing    MSSI after NSS becomes active, and MIDI after each frame but the last (go_on)
//   shifting   a data frame, or one of the CRC after TSIZE of them
//   held       MASRX: a receiver's FIFO is full.  SUSP is set, CSTART and NSS stay (hold)
//
//   idle -> pausing, waiting, shifting   CSTART (start)
//   shifting -> idle       the last frame (finish: EOT), or CSUSP during it (suspended: SUSP)
//   shifting -> held       that frame has filled the FIFO, and more are to come
//   held -> pausing, shifting            SUSPC, not reading RXDR (resume); held again if still full
//   waiting, pausing, held -> idle       CSUSP, at once
//   any -> idle            SPE = 0: the frame, the FIFOs and OVR, UDR and CRCE are lost
//
// Unsupported: TI mode, I2S, and extending a transfer (TSER).  A slave finds an underrun when a
// data frame begins, whatever UDRDET says.
//
// Board parameter: fifo_bytes = 16 (SPI1 to 3) or 8.
#include <algorithm>
#include <deque>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/spi_bus.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR1 = 0x00, CR2 = 0x04, CFG1 = 0x08, CFG2 = 0x0C, IER = 0x10, SR = 0x14, IFCR = 0x18, TXDR = 0x20, RXDR = 0x30,
  CRCPOLY = 0x40, TXCRC = 0x44, RXCRC = 0x48, UDRDR = 0x4C, I2SCFGR = 0x50,
};
// CR1
constexpr uint32_t kOn = bit(0), kSuspendWhenFull = bit(8), kStart = bit(9), kSuspend = bit(10), kSends = bit(11),
                   kInternalSelect = bit(12), kReceiveCrcOnes = bit(14), kTransmitCrcOnes = bit(15), kLocked = bit(16);
// CFG1
constexpr uint32_t kDmaReceive = bit(14), kDmaTransmit = bit(15), kCrcOn = bit(22);
// CFG2
constexpr uint32_t kTiMode = bit(19), kMaster = bit(22), kLsbFirst = bit(23), kSoftwareSelect = bit(26), kSelectHigh = bit(28), kSelectOutput = bit(29),
                   kSelectPulse = bit(30);
enum Lines : uint32_t { kFullDuplex, kTransmitOnly, kReceiveOnly, kHalfDuplex };
// SR, and the same bits of IER and IFCR
constexpr uint32_t kPacketIn = bit(0), kRoomForPacket = bit(1), kBothPackets = bit(2), kEndOfTransfer = bit(3), kAllLoaded = bit(4),
                   kUnderrun = bit(5), kOverrun = bit(6), kCrcError = bit(7), kModeFault = bit(9), kSuspended = bit(11),
                   kTransmitted = bit(12), kWordIn = bit(15);
constexpr uint32_t kClearable = 0xFF8;
constexpr uint32_t kI2sMode = bit(0);

class SpiV3 final : public SpiBus {
 public:
  SpiV3(Chip& chip, const PeripheralSpec& spec)
      : SpiBus(chip, spec,
               {{CR1, "CR1"}, {CR2, "CR2"}, {CFG1, "CFG1", 0x7'0007}, {CFG2, "CFG2"}, {IER, "IER"}, {SR, "SR", 0x1002}, {IFCR, "IFCR"},
                {TXDR, "TXDR"}, {RXDR, "RXDR"}, {CRCPOLY, "CRCPOLY", 0x107}, {TXCRC, "TXCRC"}, {RXCRC, "RXCRC"}, {UDRDR, "UDRDR"},
                {I2SCFGR, "I2SCFGR"}}),
        fifo_bytes_(static_cast<unsigned>(int_param(spec, "fifo_bytes", 16))) {}

  void clocks_changed() override { on_clock(); }

 private:
  void connect() override {
    transmit_dma_.connect(chip_, name() + "_tx");
    receive_dma_.connect(chip_, name() + "_rx");
    SpiBus::connect();
  }

  void on_clock() override {
    SpiBus::on_clock();
    go_on(chip_.now());
    update();
  }
  std::vector<Time*> deadlines() override { return {&ready_at_}; }

  void on_reset() override {
    SpiBus::on_reset();
    clear_transfer();
    transmit_dma_.reset();
    receive_dma_.reset();
  }

  void clear_transfer() {
    transmit_.clear();
    receive_.clear();
    loaded_ = shifted_ = 0;
    crc_left_ = 0;
    crc_wrong_ = suspending_ = held_ = false;
    ready_at_ = 0;
    last_in_ = last_out_ = 0;
  }

  void on_state(StateIo& io) override {
    SpiBus::on_state(io);
    io(transmit_, receive_, loaded_, shifted_, crc_left_, crc_wrong_, suspending_, held_, ready_at_, last_in_, last_out_);
    transmit_dma_.state(io);
    receive_dma_.state(io);
  }

  // ── What the registers say ──────────────────────────────────────────

  uint64_t kernel_hz() const { return rcc() != nullptr ? rcc()->running_kernel(*this) : clock_hz(); }
  uint64_t input_hz() const override { return kernel_hz(); }
  bool has_own_clock() const override { return true; }
  // A slave works with its master's SCK, and needs neither clock of the chip for that: only its
  // interrupts and DMA requests wait for the bus's (RM0433, 50.4.1 and 50.6).
  bool has_clock() const override { return !master() || kernel_hz() != 0; }
  bool on() const override { return (reg_(CR1) & kOn) != 0; }
  bool master() const override { return (reg_(CFG2) & kMaster) != 0; }
  bool started() const { return (reg_(CR1) & kStart) != 0; }
  unsigned data_bits() const override { return std::max(4u, bits(reg_(CFG1), 0, 5) + 1); }
  bool lsb_first() const override { return (reg_(CFG2) & kLsbFirst) != 0; }
  uint32_t size() const { return bits(reg_(CR2), 0, 16); }  // 0: endless
  uint32_t lines() const { return bits(reg_(CFG2), 17, 2); }
  bool receives() const { return lines() == kHalfDuplex ? (reg_(CR1) & kSends) == 0 : lines() != kTransmitOnly; }
  bool drives_select() const { return (reg_(CFG2) & (kSelectOutput | kSoftwareSelect)) == kSelectOutput && master(); }
  bool sends() const { return lines() == kHalfDuplex ? (reg_(CR1) & kSends) != 0 : lines() != kReceiveOnly; }

  unsigned frame_bytes() const { return data_bits() > 16 ? 4 : data_bits() > 8 ? 2 : 1; }  // of an access
  unsigned stored_bytes() const { return (data_bits() + 7) / 8; }                        // in a FIFO
  size_t capacity() const { return fifo_bytes_ / stored_bytes(); }
  uint32_t packet() const { return bits(reg_(CFG1), 5, 4) + 1; }
  bool all_loaded() const { return size() != 0 && loaded_ >= size(); }
  // For a packet, or for what is left of the transfer if that is less.
  bool has_room() const {
    const uint32_t wanted = size() == 0 ? packet() : std::min(packet(), size() - std::min(loaded_, size()));
    return sends() && wanted != 0 && transmit_.size() + wanted <= capacity();
  }

  uint32_t status() const {
    const bool packet_in = receive_.size() >= packet();
    const bool sent = size() != 0 ? (reg_(SR) & kEndOfTransfer) != 0 : transmit_.empty() && !shifting();
    uint32_t status = reg_(SR) & kClearable;
    if (packet_in) status |= kPacketIn;
    if (has_room()) status |= kRoomForPacket;
    if (packet_in && has_room()) status |= kBothPackets;
    if (sent) status |= kTransmitted;
    if (receive_.size() * stored_bytes() >= 4) status |= kWordIn;
    status |= static_cast<uint32_t>(receive_.size() % (4 / frame_bytes())) << 13;
    if (size() != 0) status |= (size() - std::min(shifted_, size())) << 16;
    return status;
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case SR: return status();
      case TXDR: case IFCR: return 0;
      case RXDR: return packed(4 / frame_bytes());
      default: return reg_(reg);
    }
  }

  uint32_t packed(size_t most) const {
    uint32_t data = 0;
    for (size_t i = 0; i < std::min(most, receive_.size()); ++i) data |= receive_[i] << 8 * frame_bytes() * i;
    return data;
  }

  std::optional<Time> steady_until(uint32_t reg) const override { return reg == RXDR ? std::nullopt : std::optional(kNever); }

  uint32_t on_read(uint32_t reg) override {
    if (reg != RXDR) return value(reg);
    const size_t frames = std::max(1u, access_width() / frame_bytes());
    if (access_width() < frame_bytes()) warn_once(RXDR | 1, "RXDR is read in less than a data frame");
    const uint32_t data = packed(frames);
    const auto taken = static_cast<std::ptrdiff_t>(std::min(frames, receive_.size()));
    receive_.erase(receive_.begin(), receive_.begin() + taken);
    update();
    return data;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CR1: write_control(value); break;
      case CR2:
        if (bits(value, 16, 16) != 0) return unsupported("extending a transfer (CR2.TSER)");
        if (started()) return warn_once(CR2 | 1, "TSIZE is written during a transfer: ignored");
        reg_(CR2) = value;
        loaded_ = static_cast<uint32_t>(transmit_.size());
        break;
      case CFG1: case CFG2: case CRCPOLY: case UDRDR:
        if (on() && reg == CFG1) {  // but for the DMA's enables
          if (((reg_(CFG1) ^ value) & ~(kDmaReceive | kDmaTransmit)) != 0) warn_once(reg | 1, "CFG1 is written while SPI is on: ignored");
          value = (reg_(CFG1) & ~(kDmaReceive | kDmaTransmit)) | (value & (kDmaReceive | kDmaTransmit));
        } else if (on() || (reg == CFG2 && (reg_(CR1) & kLocked) != 0)) {
          return warn_once(reg | 1, register_name(reg) + " is written while SPI is on, or locked: ignored");
        }
        if (reg == CFG2 && (value & kTiMode) != 0) return unsupported("TI mode (CFG2.SP)");
        reg_(reg) = value;
        if (reg == CFG2) follow_clock();
        if (reg == CFG1 && packet() > capacity()) warn_once(CFG1 | 2, "a packet (FTHLV) is larger than the FIFO");
        break;
      case IER: reg_(IER) = value & 0x7FF; break;
      case SR: case RXDR: case TXCRC: case RXCRC: break;  // read-only
      case IFCR:
        reg_(SR) &= ~(value & kClearable);
        if ((value & kSuspended) != 0 && held_) resume();
        break;
      case TXDR: write_data(value); break;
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
    const bool was_on = (before & kOn) != 0;
    // CSTART can only be set, and only by a master that is on.  IOLOCK can't be changed while SPI is.
    const uint32_t kept = kStart | (was_on ? kLocked : 0);
    reg_(CR1) = (value & 0x1'F901 & ~kept) | (before & kept);

    const bool active_level = (reg_(CFG2) & kSelectHigh) != 0;
    const bool selected_as_slave = (reg_(CFG2) & (kSoftwareSelect | kSelectOutput)) == kSoftwareSelect &&
                                   ((value & kInternalSelect) != 0) == active_level;
    const bool faults = on() && master() && selected_as_slave;  // NSS is active in software: another master
    if (faults) reg_(SR) |= kModeFault;
    if ((reg_(SR) & kModeFault) != 0) reg_(CR1) &= ~(kOn | kLocked);
    if (was_on && !on()) switch_off();
    if (faults) {
      reg_(CFG2) &= ~kMaster;
      follow_clock();
    }
    if (!was_on && on()) {
      loaded_ = shifted_ = 0;
      reg_(TXCRC) = (value & kTransmitCrcOnes) != 0 ? crc_mask() : 0;
      reg_(RXCRC) = (value & kReceiveCrcOnes) != 0 ? crc_mask() : 0;
    }
    if ((value & kStart) != 0 && on() && master() && !started()) start();
    if ((value & kSuspend) != 0 && started()) {
      if (shifting()) suspending_ = true; else suspended();
    }
  }

  // ── From state to state ─────────────────────────────────────────────

  void switch_off() {
    if (shifting()) warn_once(CR1 | 1, "SPI is switched off during a data frame, which is lost");
    stop_shifting();
    clear_transfer();
    reg_(CR1) &= ~(kStart | kLocked);
    reg_(SR) &= ~(kOverrun | kUnderrun | kCrcError);
    drive_nss(false);
  }

  void start() {
    reg_(CR1) |= kStart;
    shifted_ = 0;
    loaded_ = static_cast<uint32_t>(transmit_.size());
    drive_nss(drives_select());
    ready_at_ = time_add(chip_.now(), drives_select() ? clocks(bits(reg_(CFG2), 0, 4)) : 0);
    go_on(chip_.now());
  }

  // To the next data frame, if there is one to clock and it is time.
  void go_on(Time at) {
    if (!on() || !master() || !started() || held_ || shifting() || pausing() || !works()) return;
    if (crc_left_ == 0 && sends() && transmit_.empty()) return;
    if (at < ready_at_) return pause(at, ready_at_ - at);
    const uint32_t data = crc_left_ != 0 ? next_of_crc(TXCRC) : sends() ? next_to_send() : ~0u;
    shift_out(data, at, clocks(data_bits()));
  }
  void pause_over(Time end) override { go_on(end); }

  void frame_done(uint32_t in, Time end) override {
    if (crc_left_ != 0) take_crc(in); else take_data(in);
    if (size() != 0 && shifted_ == size() && crc_left_ == 0) return finish();
    if (!master()) return;
    const uint32_t idle = bits(reg_(CFG2), 4, 4);
    ready_at_ = time_add(end, clocks(idle));
    if (suspending_) return suspended();
    if (must_hold()) return hold();
    if (drives_select() && (reg_(CFG2) & kSelectPulse) != 0 && idle > 1) pulse_nss();
    go_on(end);
  }

  // Only a master that does nothing but receive waits for room (RM0433 50.4.11).
  bool must_hold() const {
    return (reg_(CR1) & kSuspendWhenFull) != 0 && !sends() && crc_left_ == 0 && receive_.size() == capacity();
  }
  void hold() {
    held_ = true;
    reg_(SR) |= kSuspended;
  }
  void resume() {
    held_ = false;
    if (must_hold()) hold(); else go_on(chip_.now());
  }

  // By CSUSP.
  void suspended() {
    stop_shifting();
    suspending_ = held_ = false;
    reg_(CR1) &= ~kStart;
    reg_(SR) |= kSuspended;
    drive_nss(false);
  }

  // TSIZE data frames, and their CRC, are over.
  void finish() {
    reg_(SR) |= kEndOfTransfer;
    if (crc_wrong_) reg_(SR) |= kCrcError;
    reg_(CR1) &= ~kStart;
    suspending_ = false;
    drive_nss(false);
  }

  void write_data(uint32_t value) {
    if (!on()) return warn_once(TXDR | 1, "TXDR is written while SPI is off: ignored");
    if (access_width() < frame_bytes()) warn_once(TXDR | 2, "TXDR is written in less than a data frame");
    const unsigned frames = std::max(1u, access_width() / frame_bytes());
    for (unsigned i = 0; i < frames && !all_loaded(); ++i) {
      if (transmit_.size() == capacity()) {
        warn_once(TXDR | 3, "TXDR is written while the transmit FIFO is full: the data is lost");
        break;
      }
      const uint32_t frame = value >> 8 * frame_bytes() * i;
      transmit_.push_back(data_bits() == 32 ? frame : frame & ((1u << data_bits()) - 1));
      ++loaded_;
      if (all_loaded()) {
        reg_(SR) |= kAllLoaded;
        reg_(IER) &= ~(kRoomForPacket | kBothPackets);  // the hardware clears these enables
      }
    }
    go_on(chip_.now());
  }

  // ── Data frames ─────────────────────────────────────────────────────

  Time clocks(uint64_t count) const {
    const uint64_t divisor = uint64_t{2} << bits(reg_(CFG1), 28, 3);
    return kernel_hz() == 0 ? 0 : ticks_to_ns(count * divisor, kernel_hz());
  }

  uint32_t next_to_send() {
    const uint32_t data = transmit_.front();
    transmit_.pop_front();
    add_to_crc(TXCRC, data);
    return last_out_ = data;
  }

  uint32_t slave_data() override {
    if (crc_left_ != 0) return next_of_crc(TXCRC);
    if (!sends()) return 0;
    // Once it has run out of data, it goes on with what is in the FIFO when UDR is cleared.
    if (!transmit_.empty() && (reg_(SR) & kUnderrun) == 0) return next_to_send();
    reg_(SR) |= kUnderrun;
    const uint32_t behaviour = bits(reg_(CFG1), 9, 2);
    return behaviour == 1 ? last_in_ : behaviour == 2 ? last_out_ : reg_(UDRDR);
  }

  void take_data(uint32_t in) {
    ++shifted_;
    if (receives()) {
      last_in_ = in;
      add_to_crc(RXCRC, in);
      if (receive_.size() == capacity()) reg_(SR) |= kOverrun; else receive_.push_back(in);
    }
    if (size() != 0 && shifted_ == size() && (reg_(CFG1) & kCrcOn) != 0) begin_crc();
  }

  // ── CRC ─────────────────────────────────────────────────────────────

  unsigned crc_bits() const { return std::max(4u, bits(reg_(CFG1), 16, 5) + 1); }
  uint32_t crc_mask() const { return crc_bits() == 32 ? ~0u : (1u << crc_bits()) - 1; }

  void add_to_crc(uint32_t reg, uint32_t data) {
    if ((reg_(CFG1) & kCrcOn) == 0) return;
    const uint32_t top = bit(crc_bits() - 1);
    uint32_t crc = reg_(reg);
    for (unsigned i = 0; i < data_bits(); ++i) {
      const unsigned place = lsb_first() ? i : data_bits() - 1 - i;
      const bool invert = ((crc & top) != 0) != ((data >> place & 1) != 0);
      crc = (crc << 1 & crc_mask()) ^ (invert ? reg_(CRCPOLY) & crc_mask() : 0);
    }
    reg_(reg) = crc;
  }

  void begin_crc() {
    crc_left_ = (crc_bits() + data_bits() - 1) / data_bits();
    crc_wrong_ = false;
  }

  // The part of a CRC register that goes with this data frame: the high one first.
  uint32_t next_of_crc(uint32_t reg) const {
    const uint64_t part = uint64_t{reg_(reg)} >> (crc_left_ - 1) * data_bits();
    return static_cast<uint32_t>(part & ((uint64_t{1} << data_bits()) - 1));
  }

  // The hardware compares it, and keeps it out of the FIFO.
  void take_crc(uint32_t in) {
    if (receives() && in != next_of_crc(RXCRC)) crc_wrong_ = true;
    --crc_left_;
  }

  // ── Interrupts and DMA ──────────────────────────────────────────────

  void update() override {
    const uint32_t status = this->status();
    uint32_t active = status & 0x7FF;
    if ((status & (kSuspended | kTransmitted)) != 0) active |= kEndOfTransfer;  // EOTIE is for all three
    const bool has_bus = clock_hz() != 0;
    set_irq(0, has_bus && (active & reg_(IER)) != 0);
    transmit_dma_.set(has_bus && on() && (reg_(CFG1) & kDmaTransmit) != 0 && (status & kRoomForPacket) != 0);
    // The other DMA stream may have emptied the FIFO by now.  What is left at the end of a
    // transfer may be less than a packet.
    const bool rest = (reg_(SR) & kEndOfTransfer) != 0 && !receive_.empty();
    receive_dma_.set(has_bus && (reg_(CFG1) & kDmaReceive) != 0 && (receive_.size() >= packet() || rest));
  }

  const unsigned fifo_bytes_;
  DmaRequest transmit_dma_, receive_dma_;
  std::deque<uint32_t> transmit_, receive_;  // the FIFOs, a data frame an item
  uint32_t loaded_ = 0;    // of TSIZE, data frames written to the FIFO
  uint32_t shifted_ = 0;   // and those that went over the bus
  uint32_t crc_left_ = 0;  // data frames of the CRC still to go
  bool crc_wrong_ = false;
  bool suspending_ = false;  // at the end of this data frame
  bool held_ = false;
  Time ready_at_ = 0;  // no data frame before this
  uint32_t last_in_ = 0, last_out_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_spi_v3(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SpiV3>(chip, spec);
}

}  // namespace costar::target::stm32
