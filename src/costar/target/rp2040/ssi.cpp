// The flash: XIP_SSI (datasheet 4.10; Synopsys DW_apb_ssi) with the SPI NOR part
// on its pins, and XIP_CTRL (2.6.3).
//
// The flash's contents are a memory at 0x1000_0000 that is readable at all
// times, whatever mode the SSI is in, without the cache's effects.  Commands
// that firmware sends through the SSI work on the same bytes.
#include <algorithm>
#include <array>
#include <bit>
#include <format>
#include <memory>
#include <utility>
#include <vector>

#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/pins.hpp"
#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

namespace {

constexpr uint32_t kXipBase = 0x1000'0000;
constexpr uint32_t kPage = 256;

// A Winbond W25Q-JV as its commands see it, with the typical times of its
// datasheet.  Reads through quad and dual commands come from the SSI in one
// piece (read()).
class FlashPart {
 public:
  FlashPart(Chip& chip, uint32_t size) : chip_(chip), size_(size) {}

  void select(bool on) {
    if (on == selected_) return;
    selected_ = on;
    if (!on) execute();
    position_ = 0;
  }
  // One byte in each direction.
  uint8_t transfer(uint8_t out) {
    if (!selected_) return 0xFF;
    const uint32_t at = position_++;
    if (at == 0) {
      command_ = out;
      address_ = 0;
      data_.clear();
      const bool reads_status = out == 0x05 || out == 0x35 || out == 0x15;
      ignored_ = busy() && !reads_status;
      return 0xFF;
    }
    if (ignored_) return 0xFF;
    if (at <= 3) address_ = address_ << 8 | out;
    switch (command_) {
      case 0x05: return static_cast<uint8_t>((busy() ? 1 : 0) | (write_enabled_ ? 2 : 0) | status_[0]);
      case 0x35: return status_[1];
      case 0x15: return status_[2];
      case 0x9F: return at == 1 ? 0xEF : at == 2 ? 0x40 : static_cast<uint8_t>(std::countr_zero(size_));
      case 0x90: return at < 4 ? 0xFF : at % 2 == 0 ? 0xEF : device_id();
      case 0xAB: return at < 4 ? 0xFF : device_id();
      case 0x4B: return at < 5 ? 0xFF : static_cast<uint8_t>(unique_id() >> 8 * (7 - (at - 5) % 8));
      case 0x03: return at < 4 ? 0xFF : next_byte();
      case 0x0B: return at < 5 ? 0xFF : next_byte();
      case 0x01: case 0x31: case 0x11: data_.push_back(out); return 0xFF;
      case 0x02:
        if (at >= 4) data_.push_back(out);
        return 0xFF;
      default: return 0xFF;
    }
  }
  uint32_t read(uint32_t address) {
    std::array<uint8_t, 4> bytes{0xFF, 0xFF, 0xFF, 0xFF};
    if (!busy()) chip_.dma_read(kXipBase + address % size_, bytes);
    return static_cast<uint32_t>(bytes[0]) << 24 | bytes[1] << 16 | bytes[2] << 8 | bytes[3];
  }

  void state(StateIo& io) {
    io(selected_, position_, command_, address_, ignored_, data_, write_enabled_, status_, busy_until_, reset_enabled_);
  }

 private:
  bool busy() const { return chip_.now() < busy_until_; }
  uint8_t device_id() const { return static_cast<uint8_t>(std::countr_zero(size_) - 1); }
  // As the part has it from the factory; different on each board of a world.
  uint64_t unique_id() const { return 0xE461'0000'0000'0000 | ((chip_.serial() + 1) * 0x9E37'79B9'7F4A'7C15) >> 16; }
  uint8_t next_byte() {
    std::array<uint8_t, 1> byte{0xFF};
    chip_.dma_read(kXipBase + address_++ % size_, byte);
    return byte[0];
  }

  // Chip select went up: the command is complete.
  void execute() {
    if (position_ == 0 || ignored_) return;
    constexpr Time kMs = 1'000'000;
    const bool was_enabled = std::exchange(reset_enabled_, command_ == 0x66);
    switch (command_) {
      case 0x06: write_enabled_ = true; return;
      case 0x04: write_enabled_ = false; return;
      case 0x50: case 0x01: case 0x31: case 0x11: return write_status();
      case 0x02: return program();
      case 0x20: return erase(4096, 45 * kMs);
      case 0x52: return erase(32768, 120 * kMs);
      case 0xD8: return erase(65536, 150 * kMs);
      case 0xC7: case 0x60:
        address_ = 0;
        position_ = 4;
        return erase(size_, 5000 * kMs);
      case 0x99:
        if (was_enabled) write_enabled_ = false;
        return;
      case 0x32: case 0x42: case 0x44: case 0x48: case 0x5A: case 0x75:
        return chip_.unsupported(std::format("the flash part's command 0x{:02x}", command_));
      default: return;  // reads, power-down, and what the part ignores
    }
  }
  void write_status() {
    if (command_ == 0x50) {
      write_enabled_ = true;
      return;
    }
    if (!std::exchange(write_enabled_, false) || data_.empty()) return;
    const size_t first = command_ == 0x01 ? 0 : command_ == 0x31 ? 1 : 2;
    for (size_t i = 0; i < data_.size() && first + i < status_.size(); ++i) status_[first + i] = data_[i];
    status_[0] &= 0xFC;
    busy_until_ = time_add(chip_.now(), 10'000'000);
  }
  void program() {
    if (!std::exchange(write_enabled_, false) || data_.empty()) return;
    // Bytes beyond the end of a page go to its start; the last 256 count.
    const uint32_t page = address_ % size_ & ~(kPage - 1);
    std::array<uint8_t, kPage> bytes;
    chip_.dma_read(kXipBase + page, bytes);
    std::array<uint8_t, kPage> written;
    written.fill(0xFF);
    for (size_t i = 0; i < data_.size(); ++i) written[(address_ + i) % kPage] = data_[i];
    for (size_t i = 0; i < kPage; ++i) bytes[i] &= written[i];
    change(page, bytes, 400'000);
  }
  void erase(uint32_t bytes, Time takes) {
    if (!std::exchange(write_enabled_, false) || position_ < 4) return;
    const std::vector<uint8_t> blank(bytes, 0xFF);
    change(address_ % size_ & ~(bytes - 1), blank, takes);
  }
  // Busy at least until both cores see it.
  void change(uint32_t address, std::span<const uint8_t> bytes, Time takes) {
    const std::optional<Time> seen = chip_.program(kXipBase + address, bytes);
    busy_until_ = std::max(time_add(chip_.now(), takes), seen.value_or(0));
  }

  Chip& chip_;
  const uint32_t size_;
  bool selected_ = false;
  uint32_t position_ = 0;  // bytes since it was selected
  uint8_t command_ = 0;
  uint32_t address_ = 0;
  bool ignored_ = false;
  std::vector<uint8_t> data_;
  bool write_enabled_ = false, reset_enabled_ = false;
  std::array<uint8_t, 3> status_{0, 2, 0x60};  // quad enabled, as on the Pico's part
  Time busy_until_ = 0;
};

// ── SSI ───────────────────────────────────────────────────────────────

enum : uint32_t {
  CTRLR0 = 0x00, CTRLR1 = 0x04, SSIENR = 0x08, MWCR = 0x0C, SER = 0x10, BAUDR = 0x14, TXFTLR = 0x18, RXFTLR = 0x1C,
  TXFLR = 0x20, RXFLR = 0x24, SR = 0x28, IMR = 0x2C, ISR = 0x30, RISR = 0x34, TXOICR = 0x38, RXOICR = 0x3C,
  RXUICR = 0x40, MSTICR = 0x44, ICR = 0x48, DMACR = 0x4C, DMATDLR = 0x50, DMARDLR = 0x54, IDR = 0x58, VERSION = 0x5C,
  DR0 = 0x60, RX_SAMPLE_DLY = 0xF0, SPI_CTRLR0 = 0xF4, TXD_DRIVE_EDGE = 0xF8,
};
enum : uint32_t { kBoth, kOnlySends, kOnlyReceives, kSendsThenReceives };  // CTRLR0.TMOD
constexpr uint32_t kTxOver = bit(1), kRxUnder = bit(2), kRxOver = bit(3), kRxFull = bit(4), kTxEmpty = bit(0);
constexpr size_t kDepth = 16;

// Parameters: flash_kb, the part's size (2048).
class Ssi final : public Model, private PinListener {
 public:
  Ssi(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{CTRLR0, "CTRLR0", 0, 0x17FFFFF}, {CTRLR1, "CTRLR1", 0, 0xFFFF}, {SSIENR, "SSIENR", 0, 1},
               {MWCR, "MWCR", 0, 7}, {SER, "SER", 0, 1}, {BAUDR, "BAUDR", 0, 0xFFFF}, {TXFTLR, "TXFTLR", 0, 0xFF},
               {RXFTLR, "RXFTLR", 0, 0xFF}, {TXFLR, "TXFLR", 0, 0}, {RXFLR, "RXFLR", 0, 0}, {SR, "SR", 0, 0},
               {IMR, "IMR", 0, 0x3F}, {ISR, "ISR", 0, 0}, {RISR, "RISR", 0, 0}, {TXOICR, "TXOICR", 0, 0},
               {RXOICR, "RXOICR", 0, 0}, {RXUICR, "RXUICR", 0, 0}, {MSTICR, "MSTICR", 0, 0}, {ICR, "ICR", 0, 0},
               {DMACR, "DMACR", 0, 3}, {DMATDLR, "DMATDLR", 0, 0xFF}, {DMARDLR, "DMARDLR", 0, 0xFF},
               {IDR, "IDR", 0x51535049, 0}, {VERSION, "SSI_VERSION_ID", 0x3430312A, 0},
               {DR0, "DR0"}, {RX_SAMPLE_DLY, "RX_SAMPLE_DLY", 0, 0xFF},
               {SPI_CTRLR0, "SPI_CTRLR0", 0x3000000, 0xFF07FB3F}, {TXD_DRIVE_EDGE, "TXD_DRIVE_EDGE", 0, 0xFF}}),
        flash_(chip, static_cast<uint32_t>(std::clamp<int64_t>(param<int64_t>("flash_kb", 2048), 64, 16384)) * 1024) {}

 private:
  void connect() override {
    pins_ = &part<IoBank>("gpio_qspi");
    pins_->add_listener(*this);
  }
  bool aliases_read() const override { return true; }
  void on_reset() override {
    to_send_.clear();
    received_.clear();
    ends_ = kNever;
    raw_ = 0;
    to_receive_ = 0;
    addressing_ = false;
    update();
  }
  void on_state(StateIo& io) override {
    io(to_send_, received_, ends_, sending_, receiving_, raw_, to_receive_, addressing_, read_address_);
    flash_.state(io);
  }

  bool on() const { return (reg_(SSIENR) & 1) != 0; }
  uint32_t mode() const { return bits(reg_(CTRLR0), 8, 2); }
  // Dual and quad transfers: the FIFO's first items are a command and an address.
  bool enhanced() const { return bits(reg_(CTRLR0), 21, 2) != 0; }
  unsigned frame_bits() const { return bits(reg_(CTRLR0), 16, 5) + 1; }
  Time clocks_time(uint64_t count) const {
    return ticks_to_ns(count * std::max(reg_(BAUDR) & 0xFFFE, 2u), clocks().sys_hz());
  }

  void pins_changed(uint32_t) override { select(); }
  void select() {
    const uint32_t override = pins_->output_override(1);  // of the SS pin
    const bool own = ends_ != kNever && (reg_(SER) & 1) != 0;
    flash_.select(override == 2 || (override != 3 && own));
  }

  // Start the next frame, if there is one.
  void go_on() {
    const bool selects = (reg_(SER) & 1) != 0;  // without a slave, frames wait in the FIFO
    if (!on() || !selects || ends_ != kNever) return;
    if (enhanced()) return start_enhanced();
    const bool sends = !to_send_.empty(), receives = to_receive_ > 0;
    if (!sends && !receives) return;
    sending_ = 0;
    if (sends) {
      sending_ = to_send_.front();
      to_send_.erase(to_send_.begin());
      const bool then_receives = mode() == kOnlyReceives || (mode() == kSendsThenReceives && to_send_.empty());
      if (then_receives) to_receive_ = reg_(CTRLR1) + (mode() == kOnlyReceives ? 0 : 1);
      receiving_ = mode() == kBoth || mode() == kOnlyReceives;
    } else {
      --to_receive_;
      receiving_ = true;
    }
    ends_ = time_add(chip_.now(), clocks_time(frame_bits()));
    select();
  }
  void start_enhanced() {
    const uint32_t how = reg_(SPI_CTRLR0);
    const unsigned lines = bits(reg_(CTRLR0), 21, 2) == 1 ? 2 : 4;
    if (addressing_) {  // the data
      if (to_receive_ == 0) {
        addressing_ = false;
        return;
      }
      ends_ = time_add(chip_.now(), clocks_time(frame_bits() / lines));
      return;
    }
    const uint32_t command_bits = bits(how, 8, 2) == 0 ? 0 : 2u << bits(how, 8, 2), address_bits = 4 * bits(how, 2, 4);
    if (to_send_.size() < (command_bits != 0 ? 2u : 1u)) return;
    if (mode() != kSendsThenReceives && mode() != kOnlyReceives) return unsupported("a quad or dual transfer that writes");
    if (command_bits != 0) to_send_.erase(to_send_.begin());
    // 24 bits of address, then the mode bits.
    read_address_ = address_bits > 24 ? to_send_.front() >> (address_bits - 24) : to_send_.front();
    to_send_.erase(to_send_.begin());
    addressing_ = true;
    to_receive_ = reg_(CTRLR1) + 1;
    ends_ = time_add(chip_.now(), clocks_time(command_bits + address_bits / lines + bits(how, 11, 5) + frame_bits() / lines));
  }

  void on_time() override {
    ends_ = kNever;
    if (addressing_) {
      take(flash_.read(read_address_) >> (32 - frame_bits()));
      read_address_ += frame_bits() / 8;
      --to_receive_;
    } else {
      uint32_t in = 0;
      for (unsigned left = (frame_bits() + 7) / 8; left-- > 0;) {
        in = in << 8 | flash_.transfer(static_cast<uint8_t>(sending_ >> 8 * left));
      }
      if (receiving_) take(in);
    }
    go_on();
    select();
    update();
  }
  void take(uint32_t data) {
    if (received_.size() >= kDepth) {
      raw_ |= kRxOver;
    } else {
      received_.push_back(data);
    }
  }

  uint32_t raw() const {
    return raw_ | (on() && to_send_.size() <= reg_(TXFTLR) ? kTxEmpty : 0) |
        (received_.size() > reg_(RXFTLR) ? kRxFull : 0);
  }
  void update() {
    set_dreq(0, on() && (reg_(DMACR) & 2) != 0 && to_send_.size() <= reg_(DMATDLR) && to_send_.size() < kDepth);
    set_dreq(1, on() && (reg_(DMACR) & 1) != 0 && received_.size() > reg_(DMARDLR));
    chip_.schedule(*this, ends_);
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    switch (reg) {
      case DR0:
        if (received_.empty()) {
          raw_ |= kRxUnder;
        } else {
          received_.erase(received_.begin());
        }
        break;
      case TXOICR: raw_ &= ~kTxOver; break;
      case RXOICR: raw_ &= ~kRxOver; break;
      case RXUICR: raw_ &= ~kRxUnder; break;
      case ICR: raw_ = 0; break;
      default: return result;
    }
    update();
    return result;
  }
  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool only_status = reg == TXFLR || reg == RXFLR || reg == SR || reg == ISR || reg == RISR;
    return only_status ? std::optional(kNever) : std::nullopt;
  }
  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case TXFLR: return static_cast<uint32_t>(to_send_.size());
      case RXFLR: return static_cast<uint32_t>(received_.size());
      case SR:
        return (ends_ != kNever ? bit(0) : 0) | (to_send_.size() < kDepth ? bit(1) : 0) |
            (to_send_.empty() ? bit(2) : 0) |
               (received_.empty() ? 0 : bit(3)) | (received_.size() >= kDepth ? bit(4) : 0);
      case ISR: return raw() & reg_(IMR);
      case RISR: return raw();
      case DR0: return received_.empty() ? 0 : received_.front();
      default: return reg_(reg);
    }
  }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == DR0) {
      if (!on()) return;
      if (to_send_.size() >= kDepth) {
        raw_ |= kTxOver;
      } else {
        to_send_.push_back(value);
      }
    } else {
      reg_(reg) = value;
    }
    if (reg == SSIENR && !on()) {
      to_send_.clear();
      received_.clear();
      ends_ = kNever;
      to_receive_ = 0;
      addressing_ = false;
    }
    go_on();
    select();
    update();
  }

  FlashPart flash_;
  IoBank* pins_ = nullptr;
  std::vector<uint32_t> to_send_, received_;
  Time ends_ = kNever;  // of the frame on the bus
  uint32_t sending_ = 0;
  bool receiving_ = false;
  uint32_t raw_ = 0;
  uint32_t to_receive_ = 0;     // frames without anything to send
  bool addressing_ = false;     // a dual or quad read is under way
  uint32_t read_address_ = 0;
};

// ── XIP_CTRL ──────────────────────────────────────────────────────────

// The streaming FIFO reads ahead of DMA; the cache isn't modelled, so the
// hit and access counters stay 0.
class XipCtrl final : public Model {
 public:
  enum : uint32_t {
    CTRL = 0x00, FLUSH = 0x04, STAT = 0x08, CTR_HIT = 0x0C, CTR_ACC = 0x10, STREAM_ADDR = 0x14, STREAM_CTR = 0x18,
    STREAM_FIFO = 0x1C
  };
  XipCtrl(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{CTRL, "CTRL", 3, 0xB}, {FLUSH, "FLUSH", 0, 1}, {STAT, "STAT", 2, 0}, {CTR_HIT, "CTR_HIT", 0, 0, ~0u},
               {CTR_ACC, "CTR_ACC", 0, 0, ~0u}, {STREAM_ADDR, "STREAM_ADDR", 0, 0xFFFFFFFC},
               {STREAM_CTR, "STREAM_CTR", 0, 0x3FFFFF}, {STREAM_FIFO, "STREAM_FIFO", 0, 0}}) {}

 private:
  static constexpr size_t kFifo = 2;
  static constexpr uint64_t kCyclesPerWord = 32;  // eight clocks of a quad read at a quarter of clk_sys

  void on_reset() override {
    words_.clear();
    ends_ = kNever;
    update();
  }
  void on_state(StateIo& io) override { io(words_, ends_); }
  void on_time() override {
    ends_ = kNever;
    std::array<uint8_t, 4> bytes{};
    chip_.dma_read(reg_(STREAM_ADDR), bytes);
    words_.push_back(static_cast<uint32_t>(bytes[0] | bytes[1] << 8 | bytes[2] << 16) |
                     static_cast<uint32_t>(bytes[3]) << 24);
    reg_(STREAM_ADDR) += 4;
    --reg_(STREAM_CTR);
    update();
  }
  void update() {
    const bool fetches = reg_(STREAM_CTR) > 0 && words_.size() < kFifo;
    if (!fetches) ends_ = kNever;
    if (fetches && ends_ == kNever) ends_ = time_add(chip_.now(), ticks_to_ns(kCyclesPerWord, clocks().sys_hz()));
    chip_.schedule(*this, ends_);
    set_dreq(0, !words_.empty());
  }
  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg == STREAM_FIFO && !words_.empty()) {
      words_.erase(words_.begin());
      update();
    }
    return result;
  }
  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case STAT: return 1 | (words_.empty() ? 2 : 0) | (words_.size() >= kFifo ? 4 : 0);
      case STREAM_FIFO: return words_.empty() ? 0 : words_.front();
      default: return reg_(reg);
    }
  }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == FLUSH || reg == CTR_HIT || reg == CTR_ACC) return;
    reg_(reg) = value;
    if (reg == STREAM_CTR && value == 0) words_.clear();
    update();
  }

  std::vector<uint32_t> words_;
  Time ends_ = kNever;
};

// The streaming FIFO once more, on the fast bus (datasheet 2.6.3.6), for DMA.
class XipAux final : public Model {
 public:
  XipAux(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, {{0, "STREAM_FIFO", 0, 0}}) {}

 private:
  void connect() override { xip_ = &part<XipCtrl>("xip"); }
  uint32_t value(uint32_t) const override { return *xip_->peek(XipCtrl::STREAM_FIFO, 4); }
  uint32_t on_read(uint32_t) override { return xip_->read(XipCtrl::STREAM_FIFO, 4); }

  XipCtrl* xip_ = nullptr;
};

}  // namespace

std::unique_ptr<Model> make_ssi(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Ssi>(chip, spec); }
std::unique_ptr<Model> make_xip_aux(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<XipAux>(chip, spec); }
std::unique_ptr<Model> make_xip_ctrl(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<XipCtrl>(chip, spec); }

}  // namespace costar::target::rp2040
