// LiteX's UART and timer (litex/soc/cores/uart.py and timer.py), as LiteX SoCs
// have them whatever their core is.
//
// LiteX makes its control and status registers (CSRs) from the design.  Each
// takes one word for every `csr_data_width` bits, the highest bits first.
#include <algorithm>
#include <deque>
#include <format>
#include <stdexcept>

#include "costar/target/params.hpp"
#include "costar/target/riscv/peripherals.hpp"
#include "costar_uart.h"

namespace costar::target::riscv {

namespace {

struct Csr {
  const char* name;
  unsigned bits;
};

// The CSRs of one part, which knows them by their place in its list.
//
// The bus ignores which bytes of a word an access is for.  So a narrow read gets
// its part of the word, and a narrow write is as good as a whole one if the
// register has no more bits than that.  Others are unsupported.
class CsrBank : public Peripheral {
 public:
  CsrBank(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), irqs_(spec.irqs) {
    if (irqs_.size() > 1) throw std::invalid_argument(spec.name + ": it has one interrupt");
  }

  uint32_t read(uint32_t offset, unsigned width) final {
    const std::optional<uint32_t> result = peek(offset, width);
    if (!result) {
      chip_.unsupported(std::format("{}: a {}-byte read at offset 0x{:x}", name(), width, offset));
      return 0;
    }
    was_read(words_[offset / 4].csr);
    return *result;
  }

  void write(uint32_t offset, uint32_t written, unsigned width) final {
    const Word* word = word_at(offset);
    if (word == nullptr || offset % 4 != 0 || word->bits > 8 * width) {
      chip_.unsupported(std::format("{}: a {}-byte write of 0x{:x} at offset 0x{:x}", name(), width, written, offset));
      return;
    }
    const uint64_t mask = low_bits(word->bits) << word->shift;
    write_csr(word->csr, (value(word->csr) & ~mask) | (uint64_t{written} << word->shift & mask));
  }

  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const final {
    const Word* word = word_at(offset);
    if (word == nullptr) return std::nullopt;
    const uint64_t whole = value(word->csr) >> word->shift & low_bits(word->bits);
    return static_cast<uint32_t>(whole >> 8 * (offset % 4) & low_bits(8 * width));
  }

  std::optional<Steady> steady(uint32_t offset, unsigned width) const final {
    const std::optional<uint32_t> now = peek(offset, width);
    const std::optional<Time> until = now ? steady_until(words_[offset / 4].csr) : std::nullopt;
    if (!until) return std::nullopt;
    return Steady{*now, *until};
  }

  std::string register_name(uint32_t offset) const final {
    const Word* word = word_at(offset);
    return word == nullptr ? "" : word->name;
  }

 protected:
  void lay_out(std::initializer_list<Csr> csrs, unsigned data_width) {
    for (const Csr& csr : csrs) {
      const unsigned count = (csr.bits + data_width - 1) / data_width;
      for (unsigned i = 0; i < count; ++i) {
        const unsigned shift = (count - 1 - i) * data_width;
        words_.push_back({.csr = next_csr_,
                          .shift = shift,
                          .bits = std::min(data_width, csr.bits - shift),
                          .name = count == 1 ? csr.name : std::format("{}{}", csr.name, i)});
      }
      ++next_csr_;
    }
  }

  virtual uint64_t value(unsigned csr) const = 0;
  // `value`: all of the CSR, also if only one of its words was written.
  virtual void write_csr(unsigned csr, uint64_t value) = 0;
  virtual void was_read(unsigned csr) { (void)csr; }
  // As WordPeripheral's.
  virtual std::optional<Time> steady_until(unsigned csr) const = 0;

  void drive_irq(bool level) {
    if (!irqs_.empty()) chip_.set_irq(irqs_[0], level);
  }

 private:
  struct Word {
    unsigned csr, shift, bits;
    std::string name;
  };
  static constexpr uint64_t low_bits(unsigned count) { return (uint64_t{1} << count) - 1; }  // up to 32
  const Word* word_at(uint32_t offset) const { return offset / 4 < words_.size() ? &words_[offset / 4] : nullptr; }

  const std::vector<unsigned> irqs_;
  std::vector<Word> words_;
  unsigned next_csr_ = 0;
};

// How an event source becomes pending, which depends on LiteX's version.  A
// source has a condition: there is room to send, a byte was received, the timer
// is at 0.
enum class Events : uint8_t {
  Falling,  // up to 2021.04: when the condition begins.  STATUS is 1 while it does not hold
  Rising,   // from 2021.12: when it begins, and that includes a reset.  STATUS is 1 while it holds
  Level,    // UARTs after 2024.12: while it holds, whatever firmware clears
};

Events events_from(ParamReader& params, const std::string& owner, bool has_level) {
  const std::string text = params.get<std::string>("events", "rising");
  if (text == "falling") return Events::Falling;
  if (text == "rising") return Events::Rising;
  if (text == "level" && has_level) return Events::Level;
  throw std::invalid_argument(std::format("{}: events can't be \"{}\"", owner, text));
}

// The UART, with the PHY for a serial line at a fixed rate, on a costar channel
// device of the same name.  The PHY has 8 data bits, no parity and a stop bit; it
// drops a byte without a stop bit, or for which there is no room, and tells nobody.
//
// Each FIFO holds a byte more than its depth, in its output register.  The byte
// that is being sent stays there until its stop bit has ended.
//
// A byte is a one-byte frame, sent when its start bit goes out: the wire models
// the line.  Bytes that arrive in one frame are received one after the other at
// the receiver's own bit rate, the first at once.
//
// `irqs`: the interrupt.  Parameters: baud (115200); tx_fifo_depth and
// rx_fifo_depth (16); events, "falling", "rising" (the default) or "level" (see
// Events); rx_fifo_rx_we (false), LiteX's name for that reading RXTX takes the
// byte, too, and not only clearing the event.
class LitexUart final : public CsrBank {
 public:
  LitexUart(Chip& chip, const PeripheralSpec& spec) : CsrBank(chip, spec) {
    ParamReader params(spec.params, spec.name);
    baud_ = params.number("baud", 115'200);
    transmit_depth_ = params.number("tx_fifo_depth", 16);
    receive_depth_ = params.number("rx_fifo_depth", 16);
    read_takes_ = params.get<bool>("rx_fifo_rx_we", false);
    events_ = events_from(params, spec.name, true);
    params.finish();
    if (baud_ == 0 || transmit_depth_ == 0 || receive_depth_ == 0) {
      throw std::invalid_argument(spec.name + ": baud and the FIFO depths must not be 0");
    }
    lay_out({{"RXTX", 8}, {"TXFULL", 1}, {"RXEMPTY", 1}, {"EV_STATUS", 2}, {"EV_PENDING", 2}, {"EV_ENABLE", 2},
             {"TXEMPTY", 1}, {"RXFULL", 1}}, 32);
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void reset() override {
    transmit_.clear();
    receive_.clear();
    arriving_.clear();
    sending_until_ = next_arrival_ = 0;
    last_received_ = enable_ = 0;
    conditions_ = conditions();
    latched_ = events_ == Events::Falling ? 0 : conditions_;
    update();
  }

  void state(StateIo& io) override {
    io(transmit_, receive_, arriving_, sending_until_, next_arrival_, last_received_, enable_, conditions_, latched_);
  }

  void receive(std::string_view device, Frame frame) override { receive_flagged(device, std::move(frame), 0); }
  void receive_flagged(std::string_view, Frame frame, uint32_t flags) override {
    if (arriving_.empty()) next_arrival_ = std::max(next_arrival_, chip_.now());
    const bool lost = (flags & (COSTAR_UART_FRAMING | COSTAR_UART_BREAK | COSTAR_UART_OVERRUN)) != 0;
    for (const uint8_t byte : frame) arriving_.push_back(static_cast<uint16_t>(byte | (lost ? kLost : 0)));
    on_time();
  }

  void on_time() override {
    const Time now = chip_.now();
    while (!transmit_.empty() && sending_until_ <= now) {
      transmit_.pop_front();
      if (!transmit_.empty()) send_first(sending_until_);
    }
    while (!arriving_.empty() && next_arrival_ <= now) {
      const uint16_t arrived = arriving_.front();
      arriving_.pop_front();
      next_arrival_ += byte_time();
      if ((arrived & kLost) == 0 && receive_.size() <= receive_depth_) receive_.push_back(static_cast<uint8_t>(arrived));
    }
    update();
  }

 private:
  enum : unsigned { kRxtx, kTxfull, kRxempty, kStatus, kPending, kEnable, kTxempty, kRxfull };
  static constexpr uint8_t kTransmit = 1, kReceive = 2;  // the events
  static constexpr uint16_t kLost = 0x100;               // beside a byte that arrives

  Time byte_time() const { return time_of_tick(10, baud_); }

  bool transmit_full() const { return transmit_.size() > transmit_depth_; }
  uint8_t conditions() const {
    return static_cast<uint8_t>((transmit_full() ? 0 : kTransmit) | (receive_.empty() ? 0 : kReceive));
  }
  uint8_t pending() const { return events_ == Events::Level ? conditions_ : latched_; }

  uint64_t value(unsigned csr) const override {
    switch (csr) {
      case kRxtx: return receive_.empty() ? last_received_ : receive_.front();
      case kTxfull: return transmit_full();
      case kRxempty: return receive_.empty();
      case kStatus: return events_ == Events::Falling ? conditions_ ^ (kTransmit | kReceive) : conditions_;
      case kPending: return pending();
      case kEnable: return enable_;
      case kTxempty: return transmit_.empty();
      case kRxfull: return receive_.size() > receive_depth_;
      default: return 0;
    }
  }

  std::optional<Time> steady_until(unsigned csr) const override {
    return csr == kRxtx && read_takes_ && !receive_.empty() ? std::nullopt : std::optional(kNever);
  }

  void was_read(unsigned csr) override {
    if (csr != kRxtx || !read_takes_ || receive_.empty()) return;
    take_received();
    update();
  }

  void write_csr(unsigned csr, uint64_t value) override {
    switch (csr) {
      case kRxtx:
        if (transmit_full()) return;  // the byte is lost
        transmit_.push_back(static_cast<uint8_t>(value));
        if (transmit_.size() == 1) send_first(chip_.now());
        break;
      case kPending:
        latched_ &= static_cast<uint8_t>(~value);
        if ((value & kReceive) != 0 && !receive_.empty()) take_received();
        break;
      case kEnable: enable_ = static_cast<uint8_t>(value); break;
      default: return;  // read-only
    }
    update();
  }

  void take_received() {
    last_received_ = receive_.front();
    receive_.pop_front();
  }

  void send_first(Time at) {
    sending_until_ = at + byte_time();
    chip_.send(name(), {transmit_.front()});
  }

  void update() {
    const uint8_t before = conditions_;
    conditions_ = conditions();
    latched_ |= static_cast<uint8_t>(conditions_ & ~before);
    drive_irq((pending() & enable_) != 0);
    chip_.schedule(*this, std::min(transmit_.empty() ? kNever : sending_until_, arriving_.empty() ? kNever : next_arrival_));
  }

  uint32_t baud_, transmit_depth_, receive_depth_;
  bool read_takes_;
  Events events_;

  std::deque<uint8_t> transmit_;  // the first one is being sent
  std::deque<uint8_t> receive_;
  std::deque<uint16_t> arriving_;
  Time sending_until_ = 0;
  Time next_arrival_ = 0;
  uint8_t last_received_ = 0;  // what RXTX goes on to show
  uint8_t enable_ = 0;
  uint8_t conditions_ = 0;  // of the events, after the last change
  uint8_t latched_ = 0;     // events that were not cleared yet
};

// The timer: a 32-bit counter that goes down once per clock.  At 0 it goes on
// with RELOAD, so a period has RELOAD + 1 clocks; with RELOAD 0 it stays there.
// While it is off it holds LOAD.  Getting to 0 is its event, also if that is
// because LOAD is 0.  VALUE is a copy, made when UPDATE_VALUE is written.
//
// The clock that the real one takes to act on a write is left out.
//
// `irqs`: the interrupt.  Parameters: clock_hz, the system clock (100000000);
// csr_data_width, 32 (the default) or 8; events, "falling" or "rising" (the
// default; see Events); uptime (false): whether it counts clocks since the start
// in 64 bits, too.
class LitexTimer final : public CsrBank {
 public:
  LitexTimer(Chip& chip, const PeripheralSpec& spec) : CsrBank(chip, spec) {
    ParamReader params(spec.params, spec.name);
    hz_ = params.number("clock_hz", 100'000'000);
    const uint32_t data_width = params.number("csr_data_width", 32);
    const bool uptime = params.get<bool>("uptime", false);
    events_ = events_from(params, spec.name, false);
    params.finish();
    if (hz_ == 0) throw std::invalid_argument(spec.name + ": clock_hz must not be 0");
    if (data_width != 8 && data_width != 32) throw std::invalid_argument(spec.name + ": csr_data_width must be 8 or 32");
    lay_out({{"LOAD", 32}, {"RELOAD", 32}, {"EN", 1}, {"UPDATE_VALUE", 1}, {"VALUE", 32}, {"EV_STATUS", 1},
             {"EV_PENDING", 1}, {"EV_ENABLE", 1}}, data_width);
    if (uptime) lay_out({{"UPTIME_LATCH", 1}, {"UPTIME_CYCLES", 64}}, data_width);
  }

  // The uptime goes on: the counter has no reset.
  void reset() override {
    load_ = reload_ = count_ = shown_ = 0;
    on_ = update_value_ = interrupt_on_ = uptime_latch_ = false;
    pending_ = events_ == Events::Rising;  // as it starts at 0
    uptime_ = 0;
    counted_at_ = clocks();
    update();
  }

  void state(StateIo& io) override {
    io(load_, reload_, count_, shown_, on_, update_value_, interrupt_on_, uptime_latch_, pending_, uptime_, counted_at_);
  }

  void on_time() override {
    settle();
    update();
  }

 private:
  enum : unsigned {
    kLoad, kReload, kEn, kUpdateValue, kValue, kStatus, kPending, kEnable, kUptimeLatch, kUptimeCycles,
  };

  uint64_t clocks() const { return ticks_at(chip_.now(), hz_); }
  uint64_t passed() const { return on_ ? clocks() - counted_at_ : 0; }  // since `count_` was right

  uint32_t count() const {
    const uint64_t passed = this->passed();
    if (passed <= count_) return static_cast<uint32_t>(count_ - passed);
    return static_cast<uint32_t>(reload_ - (passed - count_ - 1) % (uint64_t{reload_} + 1));
  }
  // Clocks from `count_` until it gets to 0; 0: it never does.
  uint64_t clocks_to_zero() const {
    if (!on_) return 0;
    if (count_ != 0) return count_;
    return reload_ == 0 ? 0 : uint64_t{reload_} + 1;
  }
  bool pending() const { return pending_ || (clocks_to_zero() != 0 && passed() >= clocks_to_zero()); }
  Time next_zero() const { return clocks_to_zero() == 0 ? kNever : time_of_tick(counted_at_ + clocks_to_zero(), hz_); }

  uint64_t value(unsigned csr) const override {
    switch (csr) {
      case kLoad: return load_;
      case kReload: return reload_;
      case kEn: return on_;
      case kUpdateValue: return update_value_;
      case kValue: return shown_;
      case kStatus: return (count() == 0) == (events_ == Events::Rising);
      case kPending: return pending();
      case kEnable: return interrupt_on_;
      case kUptimeLatch: return uptime_latch_;
      case kUptimeCycles: return uptime_;
      default: return 0;
    }
  }

  std::optional<Time> steady_until(unsigned csr) const override {
    if (csr == kPending) return pending() ? kNever : next_zero();
    if (csr != kStatus || !on_) return kNever;
    const uint32_t count = this->count();
    if (count == 0 && reload_ == 0) return kNever;
    return time_of_tick(clocks() + std::max(count, 1u), hz_);
  }

  void write_csr(unsigned csr, uint64_t value) override {
    settle();
    switch (csr) {
      case kLoad:
        load_ = static_cast<uint32_t>(value);
        if (!on_) hold_load();
        break;
      case kReload: reload_ = static_cast<uint32_t>(value); break;
      case kEn:
        on_ = value != 0;
        if (!on_) hold_load();
        break;
      case kUpdateValue:  // whatever is written
        update_value_ = value != 0;
        shown_ = count_;
        break;
      case kPending:
        if (value != 0) pending_ = false;
        break;
      case kEnable: interrupt_on_ = value != 0; break;
      case kUptimeLatch:
        uptime_latch_ = value != 0;
        uptime_ = clocks();
        break;
      default: return;  // read-only
    }
    update();
  }

  void hold_load() {
    if (load_ == 0 && count_ != 0) pending_ = true;
    count_ = load_;
  }

  // Bring the count up to now.
  void settle() {
    const uint32_t count = this->count();
    pending_ = pending();
    count_ = count;
    counted_at_ = clocks();
  }

  // Once the event is pending, getting to 0 again changes nothing.
  void update() {
    drive_irq(pending_ && interrupt_on_);
    chip_.schedule(*this, pending_ ? kNever : next_zero());
  }

  uint32_t hz_;
  Events events_;

  uint32_t load_ = 0, reload_ = 0;
  uint32_t count_ = 0;       // at `counted_at_`
  uint64_t counted_at_ = 0;  // in clocks
  uint32_t shown_ = 0;       // VALUE
  bool on_ = false, update_value_ = false, interrupt_on_ = false, uptime_latch_ = false;
  bool pending_ = false;
  uint64_t uptime_ = 0;  // UPTIME_CYCLES
};

}  // namespace

std::unique_ptr<Peripheral> make_litex_uart(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<LitexUart>(chip, spec);
}
std::unique_ptr<Peripheral> make_litex_timer(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<LitexTimer>(chip, spec);
}

}  // namespace costar::target::riscv
