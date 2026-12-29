// SPI0 and SPI1 (datasheet 4.4; Arm PL022), on the channel device of the same
// name with the frames of include/costar_spi.h: one request per data frame, of
// one byte, or two (the most significant first) if it has more than 8 bits.
//
// An answer must arrive before the data frame ends on the bus: a wire to a SPI
// part has no latency, or at most half a data frame's time each way.  As a slave,
// it answers when it has what it sends (costar_spi.h), and its own data frames end
// at slave_hz, or when the master begins the next one.
//
// The Motorola and Texas Instruments frame formats look the same here.
// Unsupported: Microwire.
//
// Board: `irqs` = the interrupt; `dreq` = its first request line (TX, RX).
// Parameters:
//   cs        the chip selects, from 0 on: GPIO pins, active low, "hw" for its
//             own SSPFSSOUT, "low" for a part that is always selected ("hw")
//   loopback  MOSI is wired to MISO (false)
//   slave_hz  the bit rate of a master elsewhere (1000000)
#include <algorithm>
#include <charconv>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include "costar_spi.h"
#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/pins.hpp"
#include "costar/target/rp2040/types.hpp"
#include "costar/target/spi_wire.hpp"

namespace costar::target::rp2040 {

namespace {

enum : uint32_t {
  CR0 = 0x00, CR1 = 0x04, DR = 0x08, SR = 0x0C, CPSR = 0x10, IMSC = 0x14, RIS = 0x18, MIS = 0x1C, ICR = 0x20,
  DMACR = 0x24, PERIPHID0 = 0xFE0,
};
constexpr uint32_t kHeldBetweenFrames = bit(7);                               // CR0.SPH
constexpr uint32_t kLoopback = bit(0), kOn = bit(1), kSlave = bit(2), kSilent = bit(3);  // CR1
constexpr uint32_t kOverrun = bit(0), kTimeout = bit(1), kReceived = bit(2), kEmpty = bit(3);  // interrupts
constexpr size_t kDepth = 8;

class Spi final : public Model, private PinListener {
 public:
  Spi(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table()),
        loopback_(param("loopback", false)),
        slave_hz_(static_cast<uint64_t>(std::max<int64_t>(param<int64_t>("slave_hz", 1'000'000), 1))) {
    std::istringstream list(param<std::string>("cs", "hw"));
    for (std::string word; list >> word;) {
      const auto index = static_cast<uint8_t>(selects_.size());
      unsigned pin = 32;
      if (word == "hw") {
        hardware_ = index;
      } else if (word == "low") {
        tied_ = index;
      } else if (std::from_chars(word.data(), word.data() + word.size(),
                                 pin).ptr != word.data() + word.size() || pin > 29) {
        throw std::invalid_argument(name() + ": cs needs GPIO numbers, \"hw\" or \"low\", not \"" + word + "\"");
      }
      selects_.push_back(pin);
    }
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel, .quantum = kSpiQuantum}}; }

  void receive(std::string_view, Frame frame) override {
    // An answer has one data frame at most, so whatever is this long asks for one.
    if (slave() || frame.size() >= COSTAR_SPI_REQUEST_HEADER) return serve_master(std::move(frame));
    const bool answers = awaiting_ && frame.size() >= COSTAR_SPI_REPLY_HEADER && frame[1] == tag_;
    if (!answers) {
      if (frame.size() <= COSTAR_SPI_REPLY_HEADER || !missed_) return;  // to a chip select that was released, say
      return unsupported("an answer arrives after its data frame ended: the wire takes too long for SPI at this clock");
    }
    awaiting_ = false;
    if (frame[2] != COSTAR_SPI_OK) return unsupported("the SPI part refused a request");
    if (frame.size() == COSTAR_SPI_REPLY_HEADER) return;  // without data the line stays high
    miso_ = 0;
    for (size_t i = COSTAR_SPI_REPLY_HEADER; i < frame.size(); ++i) miso_ = static_cast<uint16_t>(miso_ << 8 | frame[i]);
  }

 private:
  static Registers table() {
    Registers all = {{CR0, "SSPCR0", 0, 0xFFFF}, {CR1, "SSPCR1", 0, 0xF}, {DR, "SSPDR", 0, 0xFFFF},
                     {SR, "SSPSR", 3, 0}, {CPSR, "SSPCPSR", 0, 0xFF}, {IMSC, "SSPIMSC", 0, 0xF},
                     {RIS, "SSPRIS", 8, 0}, {MIS, "SSPMIS", 0, 0}, {ICR, "SSPICR", 0, 0, 3}, {DMACR, "SSPDMACR", 0, 3}};
    static constexpr uint32_t kIds[] = {0x22, 0x10, 0x34, 0x00, 0x0D, 0xF0, 0x05, 0xB1};
    for (unsigned n = 0; n < 8; ++n) {
      all.push_back({PERIPHID0 + 4 * n, (n < 4 ? "SSPPERIPHID" : "SSPPCELLID") + std::to_string(n % 4), kIds[n], 0});
    }
    return all;
  }

  void connect() override {
    gpio_ = &part<IoBank>("gpio");
    gpio_->add_listener(*this);
  }
  bool aliases_read() const override { return true; }
  void on_reset() override {
    if (opened_) release();
    to_send_.clear();
    received_.clear();
    selected_ = tied_;
    ends_ = timeout_at_ = kNever;
    awaiting_ = missed_ = false;
    sticky_ = 0;
    answer();
    update();
  }
  void on_state(StateIo& io) override {
    io(to_send_, received_, selected_, opened_, tag_, awaiting_, missed_, mosi_, miso_, ends_, timeout_at_, sticky_,
       request_, reply_, position_);
  }

  bool on() const { return (reg_(CR1) & kOn) != 0; }
  bool slave() const { return (reg_(CR1) & kSlave) != 0; }
  unsigned frame_bits() const { return bits(reg_(CR0), 0, 4) + 1; }
  size_t frame_bytes() const { return frame_bits() > 8 ? 2 : 1; }
  uint16_t data_mask() const { return static_cast<uint16_t>((1u << frame_bits()) - 1); }
  Time bits_time(uint64_t count) const {
    if (slave()) return ticks_to_ns(count, slave_hz_);
    const uint64_t by = uint64_t{std::max(reg_(CPSR) & ~1u, 2u)} * (1 + bits(reg_(CR0), 8, 8));
    const uint64_t hz = clocks().hz(Clocks::kPeri);
    return hz == 0 ? kNever : ticks_to_ns(count * by, hz);
  }

  // ── Chip selects ────────────────────────────────────────────────────

  void pins_changed(uint32_t changed) override {
    for (size_t i = 0; i < selects_.size(); ++i) {
      if (selects_[i] >= 32 || (changed & bit(selects_[i])) == 0) continue;
      const auto index = static_cast<uint8_t>(i);
      if ((gpio_->driven_low() & bit(selects_[i])) != 0) {
        if (opened_ && opened_ != index) release();
        selected_ = index;
      } else if (selected_ == index) {
        if (opened_ == index) release();
        selected_ = tied_;
      }
    }
  }
  void release() {
    chip_.send(name(), {*opened_, ++tag_, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
    opened_.reset();
  }

  // ── The bus, as a master ────────────────────────────────────────────

  void start_frame() {
    if (!on() || slave() || ends_ != kNever || to_send_.empty()) return;
    mosi_ = to_send_.front();
    to_send_.erase(to_send_.begin());
    ends_ = time_add(chip_.now(), bits_time(frame_bits()));
    miso_ = loopback_ || (reg_(CR1) & kLoopback) != 0 ? mosi_ : 0xFFFF;
    if ((reg_(CR1) & kLoopback) != 0) return;
    const std::optional<uint8_t> part = selected_ ? selected_ : hardware_;
    if (!part) return;
    const bool opens = opened_ != part;
    if (opened_ && opens) release();
    opened_ = part;
    const auto length = static_cast<uint8_t>(frame_bytes());
    Frame request{*part, ++tag_, static_cast<uint8_t>(opens ? COSTAR_SPI_SELECT : 0), 0, length, 0, length};
    if (length == 2) request.push_back(static_cast<uint8_t>(mosi_ >> 8));
    request.push_back(static_cast<uint8_t>(mosi_));
    awaiting_ = !loopback_;
    chip_.send(name(), std::move(request));
  }
  void frame_done() {
    ends_ = kNever;
    missed_ = awaiting_;  // nobody is there, or the answer is late
    awaiting_ = false;
    take(miso_ & data_mask());
    // SSPFSSOUT goes high between frames unless SPH is 1 and more follows.
    const bool goes_on = (reg_(CR0) & kHeldBetweenFrames) != 0 && !to_send_.empty();
    if (opened_ && opened_ == hardware_ && !selected_ && !goes_on) release();
    start_frame();
  }
  void take(uint32_t data) {
    if (received_.size() >= kDepth) {
      sticky_ |= kOverrun;
    } else {
      received_.push_back(static_cast<uint16_t>(data));
    }
    timeout_at_ = time_add(chip_.now(), bits_time(32));
  }

  // ── As a slave ──────────────────────────────────────────────────────

  // Nothing drives MISO: the master reads 1s.
  void answer_with_ones(const Frame& request) {
    Frame reply{request[0], request[1], COSTAR_SPI_OK};
    reply.resize(reply.size() + static_cast<size_t>(request[5] << 8 | request[6]), 0xFF);
    chip_.send(name(), std::move(reply));
  }
  void serve_master(Frame request) {
    if (request.size() < COSTAR_SPI_REQUEST_HEADER) return;
    // The master has begun another data frame, so the last one is over, whatever slave_hz says.
    if (slave() && request_.empty() && ends_ != kNever) {
      slave_frame_done();
      update();
    }
    const size_t length = static_cast<size_t>(request[3] << 8 | request[4]);
    // Chip select goes up in the middle of a request: that ends unanswered, with the data frame it was in.
    if (length == 0 && (request[2] & COSTAR_SPI_DESELECT) != 0 && !request_.empty()) {
      request_.clear();
      reply_.clear();
      ends_ = kNever;
      update();
    }
    const bool listens = on() && slave() && !held_in_reset();
    if (length == 0 || !listens) {
      if (length != 0) warn_once(DR | 3, "a master's data arrives while it isn't a slave that is on: lost, and the master reads 1s");
      return answer_with_ones(request);
    }
    if (!request_.empty()) return chip_.send(name(), {request[0], request[1], COSTAR_SPI_BAD_REQUEST});
    if (length % frame_bytes() != 0) {
      return unsupported("a master's data frames are of another size than the slave's (SSPCR0.DSS)");
    }
    request_ = std::move(request);
    request_.resize(COSTAR_SPI_REQUEST_HEADER + length, 0);
    reply_ = {request_[0], request_[1], COSTAR_SPI_OK};
    position_ = COSTAR_SPI_REQUEST_HEADER;
    next_slave_frame();
    update();
  }
  // What goes out leaves the FIFO as the data frame begins, and what comes in is there when it
  // ends.  The master needs its answer by then, so that is sent as the last one begins.
  void next_slave_frame() {
    miso_ = 0;
    if (!to_send_.empty()) {
      miso_ = to_send_.front();
      to_send_.erase(to_send_.begin());
    }
    if ((reg_(CR1) & kSilent) != 0) miso_ = 0xFFFF;
    mosi_ = 0;
    for (size_t i = frame_bytes(); i-- > 0;) {
      mosi_ = static_cast<uint16_t>(mosi_ << 8 | request_[position_++]);
      reply_.push_back(static_cast<uint8_t>(miso_ >> 8 * i));
    }
    ends_ = time_add(chip_.now(), bits_time(frame_bits()));
    if (position_ + frame_bytes() > request_.size()) answer();
  }
  // What was asked for of all that has gone out; 1s for the rest, if it was turned off before.
  void answer() {
    if (request_.empty()) return;
    reply_.resize(COSTAR_SPI_REPLY_HEADER + static_cast<size_t>(request_[5] << 8 | request_[6]), 0xFF);
    request_.clear();
    chip_.send(name(), std::exchange(reply_, {}));
  }
  void slave_frame_done() {
    ends_ = kNever;
    take(mosi_ & data_mask());
    if (request_.empty()) return;
    on() ? next_slave_frame() : answer();
  }

  // ── Registers ───────────────────────────────────────────────────────

  void plan() { chip_.schedule(*this, std::min(ends_, timeout_at_)); }
  void on_time() override {
    if (ends_ <= chip_.now()) slave() ? slave_frame_done() : frame_done();
    if (timeout_at_ <= chip_.now()) {
      if (!received_.empty()) sticky_ |= kTimeout;
      timeout_at_ = kNever;
    }
    update();
  }
  uint32_t raw() const {
    return sticky_ | (received_.size() >= kDepth / 2 ? kReceived : 0) | (to_send_.size() <= kDepth / 2 ? kEmpty : 0);
  }
  void update() {
    set_irq(0, (raw() & reg_(IMSC)) != 0);
    set_dreq(0, on() && (reg_(DMACR) & bit(1)) != 0 && to_send_.size() < kDepth);
    set_dreq(1, on() && (reg_(DMACR) & bit(0)) != 0 && !received_.empty());
    plan();
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg != DR || received_.empty()) return result;
    received_.erase(received_.begin());
    if (received_.empty()) sticky_ &= ~kTimeout;
    update();
    return result;
  }
  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == DR && !received_.empty() ? std::nullopt : std::optional(kNever);
  }
  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case DR: return received_.empty() ? 0 : received_.front();
      case SR:
        return (to_send_.empty() ? bit(0) : 0) | (to_send_.size() < kDepth ? bit(1) : 0) |
            (received_.empty() ? 0 : bit(2)) |
               (received_.size() >= kDepth ? bit(3) : 0) | (ends_ != kNever || !to_send_.empty() ? bit(4) : 0);
      case RIS: return raw();
      case MIS: return raw() & reg_(IMSC);
      case ICR: return 0;
      default: return reg_(reg);
    }
  }
  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case DR:
        if (to_send_.size() >= kDepth) {
          warn_once(DR | 2, "data is written to a full FIFO, and lost");
          break;
        }
        to_send_.push_back(static_cast<uint16_t>(value & data_mask()));
        break;
      case ICR: sticky_ &= ~value; break;
      case CR0:
        if (bits(value, 4, 2) == 2) return unsupported("the Microwire format (SSPCR0.FRF = 2)");
        reg_(CR0) = value;
        break;
      case CR1:
        if (((value ^ reg_(CR1)) & kSlave) != 0) {  // a data frame doesn't survive a change of roles
          answer();
          ends_ = kNever;
          awaiting_ = missed_ = false;
        }
        reg_(CR1) = value;
        break;
      default: reg_(reg) = value;
    }
    start_frame();
    update();
  }

  const bool loopback_;
  const uint64_t slave_hz_;
  std::vector<unsigned> selects_;  // by index: the pin, 32 if there is none
  std::optional<uint8_t> hardware_, tied_;
  IoBank* gpio_ = nullptr;

  std::vector<uint16_t> to_send_, received_;
  std::optional<uint8_t> selected_, opened_;
  uint8_t tag_ = 0;
  bool awaiting_ = false;
  bool missed_ = false;       // the last data frame ended without an answer
  uint16_t mosi_ = 0, miso_ = 0;
  Time ends_ = kNever;        // of the data frame on the bus
  Time timeout_at_ = kNever;
  uint32_t sticky_ = 0;       // the interrupts that stay until cleared
  Frame request_, reply_;     // as a slave
  size_t position_ = 0;
};

}  // namespace

std::unique_ptr<Model> make_spi(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Spi>(chip, spec); }

}  // namespace costar::target::rp2040
