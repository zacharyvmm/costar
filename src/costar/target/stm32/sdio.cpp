// The SDIO host interface (RM0090 ch. 31; SDMMC1 and 2 of the F7) with an SD
// memory card in its slot, and its second version (`stm32-sdmmc-v2`, RM0433
// ch. 55: the H7's), which has a DMA of its own.
//
// Commands take the time of their 48 bits and of the response; data moves one
// word at a time at SDIO_CK and the bus's width, through the 32-word FIFO and
// DMA.  A card waits for the controller to be ready for its data, where a real
// one would send it regardless.  SDIO cards (I/O), MMC streams, CE-ATA and
// suspend/resume stop the machine.
//
// The clock is the 48 MHz one, or what RCC gives a part called sdmmc1 or sdmmc2.
//
// Board: `irqs` = the interrupt.  DMA request: `<name>`.  Parameters:
//   card_mb          size of the card in the slot; 0 (the default) for none
//   card_access_us   100: from a read command to the data
//   card_program_us  250: busy after each written block
#include <algorithm>
#include <array>
#include <deque>
#include <format>
#include <optional>
#include <vector>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/sd_card.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  POWER = 0x00, CLKCR = 0x04, ARG = 0x08, CMD = 0x0C, RESPCMD = 0x10, RESP1 = 0x14, DTIMER = 0x24, DLEN = 0x28, DCTRL = 0x2C,
  DCOUNT = 0x30, STA = 0x34, ICR = 0x38, MASK = 0x3C, FIFOCNT = 0x48, FIFO = 0x80,
  // The second version's
  ACKTIME = 0x40, IDMACTRL = 0x50, IDMABSIZE = 0x54, IDMABASE0 = 0x58, IDMABASE1 = 0x5C,
};
// CLKCR
constexpr uint32_t kClockOn = bit(8), kBypass = bit(10), kFlowControl = bit(14);
// CMD
constexpr uint32_t kWaitInterrupt = bit(8), kWaitPending = bit(9), kStartCommand = bit(10), kIoAndAta = bit(11) | bit(12) | bit(14);
// DCTRL
constexpr uint32_t kDataOn = bit(0), kFromCard = bit(1), kStream = bit(2), kDmaOn = bit(3), kIoCard = bit(8) | bit(9) | bit(11);
// STA
constexpr uint32_t kCommandCrc = bit(0), kDataCrc = bit(1), kCommandTimeout = bit(2), kDataTimeout = bit(3), kUnderrun = bit(4),
                   kOverrun = bit(5), kResponded = bit(6), kCommandSent = bit(7), kDataEnd = bit(8), kBlockEnd = bit(10),
                   kCommandActive = bit(11), kSendActive = bit(12), kReceiveActive = bit(13), kClearable = 0x00C0'07FF;

// Where the second version differs
constexpr uint32_t kDataCommand = bit(6), kStopCommand = bit(7), kStartCommandV2 = bit(12);                 // CMD
constexpr uint32_t kUnsupportedCommands = bit(10) | bit(11) | bit(14) | bit(15) | bit(16);
constexpr uint32_t kFlowControlV2 = bit(17), kFastBus = bit(18) | bit(19);                                   // CLKCR
constexpr uint32_t kVoltageSwitch = bit(2) | bit(3);                                                         // POWER
constexpr uint32_t kFifoReset = bit(13), kIoAndBoot = bit(8) | bit(9) | bit(10) | bit(11) | bit(12);         // DCTRL
constexpr uint32_t kAborted = bit(11), kDataActiveV2 = bit(12), kCommandActiveV2 = bit(13), kBusy = bit(20), kBusyEnd = bit(21),
                   kDmaError = bit(27), kDmaBufferDone = bit(28), kClearableV2 = 0x1FE0'0FFF;                // STA
constexpr uint32_t kDmaEnabled = bit(0), kTwoBuffers = bit(1), kSecondBuffer = bit(2);                       // IDMACTRL

Registers table_v2() {
  Registers all = {{POWER, "POWER"}, {CLKCR, "CLKCR"}, {ARG, "ARG"}, {CMD, "CMD"}, {RESPCMD, "RESPCMD"}, {RESP1, "RESP1"},
                   {RESP1 + 4, "RESP2"}, {RESP1 + 8, "RESP3"}, {RESP1 + 12, "RESP4"}, {DTIMER, "DTIMER"}, {DLEN, "DLEN"},
                   {DCTRL, "DCTRL"}, {DCOUNT, "DCOUNT"}, {STA, "STA"}, {ICR, "ICR"}, {MASK, "MASK"}, {ACKTIME, "ACKTIME"},
                   {IDMACTRL, "IDMACTRL"}, {IDMABSIZE, "IDMABSIZE"}, {IDMABASE0, "IDMABASE0"}, {IDMABASE1, "IDMABASE1"}};
  for (uint32_t word = 0; word < 16; ++word) all.push_back({FIFO + 4 * word, "FIFO"});
  return all;
}

Registers table() {
  Registers all = {{POWER, "POWER"}, {CLKCR, "CLKCR"}, {ARG, "ARG"}, {CMD, "CMD"}, {RESPCMD, "RESPCMD"}, {RESP1, "RESP1"},
                   {RESP1 + 4, "RESP2"}, {RESP1 + 8, "RESP3"}, {RESP1 + 12, "RESP4"}, {DTIMER, "DTIMER"}, {DLEN, "DLEN"},
                   {DCTRL, "DCTRL"}, {DCOUNT, "DCOUNT"}, {STA, "STA"}, {ICR, "ICR"}, {MASK, "MASK"}, {FIFOCNT, "FIFOCNT"}};
  for (uint32_t word = 0; word < 32; ++word) all.push_back({FIFO + 4 * word, "FIFO"});
  return all;
}

class Sdio final : public Model {
 public:
  Sdio(Chip& chip, const PeripheralSpec& spec, bool v2)
      : Model(chip, spec, v2 ? table_v2() : table()), v2_(v2), fifo_words_(v2 ? 16 : 32) {
    const int64_t megabytes = int_param(spec, "card_mb", 0);
    if (megabytes < 0 || megabytes > 2'000'000) throw std::invalid_argument(name() + ": card_mb must be from 1 to 2000000");
    const SdCard::Times times{.access = static_cast<Time>(int_param(spec, "card_access_us", 100)) * 1000,
                              .program = static_cast<Time>(int_param(spec, "card_program_us", 250)) * 1000};
    if (megabytes > 0) card_.emplace(static_cast<uint32_t>(megabytes), times);
  }

 private:
  enum class Data : uint32_t {
    Off,
    WaitForCard,   // for a block to start
    Receiving,
    WaitForFifo,   // for the first word to send
    Sending,
    Stalled,       // hardware flow control: until the FIFO has room or data
    Ending,        // the block's CRC
    CardBusy,      // before the next block to send
  };

  void connect() override { dma_.connect(chip_, name()); }

  bool has_own_clock() const override { return name().starts_with("sdmmc"); }
  void on_reset() override {
    dma_.reset();
    fifo_.clear();
    block_.clear();
    data_ = Data::Off;
    command_at_ = data_at_ = timeout_at_ = busy_end_at_ = kNever;
    dma_offset_ = 0;
    response_.reset();
  }

  void on_state(StateIo& io) override {
    bool answered = response_.has_value();
    SdCard::Response response = response_.value_or(SdCard::Response{});
    io(fifo_, block_, position_, unread_, data_, command_at_, data_at_, timeout_at_, answered, response.is_long,
       response.has_crc, response.index, response.words, busy_end_at_, dma_offset_);
    if (io.restoring()) response_ = answered ? std::optional(response) : std::nullopt;
    if (card_) card_->state(io);
    dma_.state(io);
  }

  // ── Registers ───────────────────────────────────────────────────────

  bool receiving() const { return (reg_(DCTRL) & kFromCard) != 0; }
  bool active() const { return data_ != Data::Off; }

  uint32_t value(uint32_t reg) const override {
    if (reg >= FIFO) return receiving() && !fifo_.empty() ? fifo_.front() : 0;
    if (reg != STA) return reg == ICR ? 0 : reg_(reg);
    uint32_t status = reg_(STA);
    const size_t fill = fifo_.size();
    if (v2_) return status | status_v2(fill);
    if (command_at_ != kNever) status |= kCommandActive;
    if (active() && !receiving()) {
      status |= kSendActive | (fill + 8 <= fifo_words_ ? bit(14) : 0) | (fill == fifo_words_ ? bit(16) : 0) | (fill == 0 ? bit(18) : 0) |
                (fill != 0 ? bit(20) : 0);
    } else if (receiving()) {
      if (active()) status |= kReceiveActive | (fill == 0 ? bit(19) : 0);
      status |= (fill >= 8 ? bit(15) : 0) | (fill == fifo_words_ ? bit(17) : 0) | (fill != 0 ? bit(21) : 0);
    }
    return status;
  }

  uint32_t status_v2(size_t fill) const {
    uint32_t status = (command_at_ != kNever ? kCommandActiveV2 : 0) | (active() ? kDataActiveV2 : 0);
    if (card_ && card_->busy_until() > chip_.now()) status |= kBusy;
    if (active() && !receiving()) {
      status |= (fill + 8 <= fifo_words_ ? bit(14) : 0) | (fill == fifo_words_ ? bit(16) : 0) | (fill == 0 ? bit(18) : 0);
    } else if (receiving()) {
      status |= (fill >= 8 ? bit(15) : 0) | (fill == fifo_words_ ? bit(17) : 0) | (active() && fill == 0 ? bit(19) : 0);
    }
    return status;
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    if (reg >= FIFO) return std::nullopt;
    // The second version shows how long the card is busy, for which there may be no deadline.
    const Time card_ready = v2_ && card_ ? card_->busy_until() : 0;
    return reg == STA && chip_.now() < card_ready ? card_ready : kNever;
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg >= FIFO && receiving() && !fifo_.empty()) {
      fifo_.pop_front();
      if (reg_(FIFOCNT) > 0) --reg_(FIFOCNT);
      if (unread_ > 0 && --unread_ == 0) dma_.finish();
      resume();
      update();
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg >= FIFO) return write_fifo(value);
    if (v2_ && write_v2(reg, value)) return update();
    switch (reg) {
      case POWER: reg_(POWER) = value & 3; break;
      case CLKCR: reg_(CLKCR) = value & 0x7FFF; break;
      case ARG: case DTIMER: case MASK: reg_(reg) = value; break;
      case DLEN: reg_(DLEN) = value & 0x1FF'FFFF; break;
      case CMD:
        reg_(CMD) = value & 0x7FFF;
        if ((value & kStartCommand) != 0) start_command();
        break;
      case DCTRL: write_data_control(value & 0xFFF); break;
      case ICR: reg_(STA) &= ~(value & kClearable); break;
      default: warn_once(reg | 1, register_name(reg) + " is written, but it is read-only"); break;
    }
    update();
  }

  // The registers that the second version has differently.
  bool write_v2(uint32_t reg, uint32_t value) {
    switch (reg) {
      case POWER:
        if ((value & kVoltageSwitch) != 0) unsupported("the switch to 1.8 V (POWER.VSWITCH, VSWITCHEN)");
        reg_(POWER) = value & 0x13;
        return true;
      case CLKCR:
        if ((value & kFastBus) != 0) unsupported("double data rate and the UHS bus speeds (CLKCR.DDR, BUSSPEED)");
        reg_(CLKCR) = value & 0x3F'D3FF;
        return true;
      case CMD:
        reg_(CMD) = value & 0x1'FFFF;
        if ((value & kStartCommandV2) != 0) start_command();
        return true;
      case DCTRL:
        if ((value & kFifoReset) != 0) fifo_.clear();
        write_data_control(value & 0x1FFF);
        return true;
      case ICR: reg_(STA) &= ~(value & kClearableV2); return true;
      case ACKTIME: reg_(ACKTIME) = value & 0x1FF'FFFF; return true;
      case IDMACTRL: reg_(IDMACTRL) = value & 7; return true;
      case IDMABSIZE: reg_(IDMABSIZE) = value & 0x1FE0; return true;
      case IDMABASE0: case IDMABASE1: reg_(reg) = value & ~3u; return true;
      default: return false;
    }
  }

  void write_fifo(uint32_t value) {
    if (receiving() || !active()) return warn_once(FIFO | 1, "the FIFO is written with no data to send: ignored");
    if (fifo_.size() == fifo_words_) return warn_once(FIFO | 2, "the FIFO is written while it is full: the word is lost");
    fifo_.push_back(value);
    if (reg_(FIFOCNT) > 0 && --reg_(FIFOCNT) == 0) dma_.finish();
    resume();
    update();
  }

  // ── Clock ───────────────────────────────────────────────────────────

  uint64_t input_hz() const {
    return rcc() == nullptr ? 48'000'000 : name().starts_with("sdmmc") ? rcc()->kernel_rate(*this) : rcc()->pll48();
  }
  uint64_t card_clock() const {
    const uint32_t control = reg_(CLKCR);
    const uint64_t input = input_hz();
    if (v2_) return (reg_(POWER) & 3) != 3 ? 0 : input / std::max(1u, 2 * bits(control, 0, 10));
    if ((control & kClockOn) == 0 || reg_(POWER) != 3) return 0;
    return (control & kBypass) != 0 ? input : input / (bits(control, 0, 8) + 2);
  }

  Time clocks(uint64_t count) const { return ticks_to_ns(count, std::max<uint64_t>(card_clock(), 1)); }
  unsigned width() const { return bits(reg_(CLKCR), v2_ ? 14 : 11, 2) == 0 ? 1 : 4; }
  bool flow_control() const { return (reg_(CLKCR) & (v2_ ? kFlowControlV2 : kFlowControl)) != 0; }
  // What a command waits for
  bool waits_for_response() const { return v2_ ? bits(reg_(CMD), 8, 2) != 0 : bits(reg_(CMD), 6, 1) != 0; }
  bool waits_for_long() const { return v2_ ? bits(reg_(CMD), 8, 2) == 3 : bits(reg_(CMD), 7, 1) != 0; }

  // ── Commands ────────────────────────────────────────────────────────

  void start_command() {
    const uint32_t command = reg_(CMD);
    const uint32_t others = v2_ ? kUnsupportedCommands : kWaitInterrupt | kWaitPending | kIoAndAta;
    if ((command & others) != 0) return unsupported("interrupt mode, pending commands, boot mode, SDIO suspend and CE-ATA");
    if (card_clock() == 0) return warn_once(CMD | 1, "a command is started without SDIO_CK (POWER, CLKCR or the 48 MHz clock)");
    if (command_at_ != kNever) return warn_once(CMD | 2, "a command is started while another one is running: ignored");
    if (card_ && !card_->identified() && card_clock() > 400'000) {
      warn_once(CLKCR | 1, std::format("the card is identified at {} Hz: it must be at most 400 kHz", card_clock()));
    }
    const unsigned index = bits(command, 0, 6);
    const Time sent = time_add(chip_.now(), clocks(48));
    if (v2_ && (command & kStopCommand) != 0 && active()) end_data(kAborted);
    if (v2_ && (command & kDataCommand) != 0 && receiving()) start_data();
    response_ = card_ ? card_->command(index, reg_(ARG), sent) : std::nullopt;
    // A response starts 8 clocks after the command here, and is waited for 64.
    command_at_ = !waits_for_response() ? sent : time_add(sent, response_ ? clocks(8 + (response_->is_long ? 136 : 48)) : clocks(64));
    if (data_ == Data::WaitForCard) look_for_data();
    reschedule();
  }

  void finish_command() {
    command_at_ = kNever;
    const uint32_t command = reg_(CMD);
    reg_(CMD) &= ~(v2_ ? kStartCommandV2 : kStartCommand);
    if (!waits_for_response()) {
      reg_(STA) |= kCommandSent;
    } else if (!response_) {
      reg_(STA) |= kCommandTimeout;
    } else {
      reg_(RESPCMD) = response_->index;
      for (uint32_t i = 0; i < 4; ++i) reg_(RESP1 + 4 * i) = response_->words[i];
      const bool checks_crc = !v2_ || bits(command, 8, 2) != 2;
      const bool as_expected = (response_->has_crc || !checks_crc) && response_->is_long == waits_for_long();
      reg_(STA) |= as_expected ? kResponded : kCommandCrc;
    }
    if (!v2_) return;
    if (card_ && card_->busy_until() > chip_.now()) busy_end_at_ = card_->busy_until();
    const bool sends = (command & kDataCommand) != 0 && !receiving();
    if (sends && (reg_(STA) & kResponded) != 0) start_data();
  }

  // ── Data ────────────────────────────────────────────────────────────

  uint32_t block_size() const { return 1u << bits(reg_(DCTRL), 4, 4); }

  void write_data_control(uint32_t value) {
    const bool was_on = (reg_(DCTRL) & kDataOn) != 0;
    const bool other_card = v2_ ? (value & kIoAndBoot) != 0 || bits(value, 2, 2) == 1 || bits(value, 2, 2) == 2
                                : (value & (kStream | kIoCard)) != 0;
    if (other_card) return unsupported("MMC stream and SDIO card data modes");
    reg_(DCTRL) = value;
    if (!was_on && (value & kDataOn) != 0) return start_data();
    const bool started_by_command = v2_ && (reg_(CMD) & kDataCommand) != 0;
    if ((value & kDataOn) == 0 && active() && !started_by_command) end_data(0);
  }

  void start_data() {
    if (block_size() > 16384) return unsupported("a data block size of 32768");
    if (card_clock() == 0) warn_once(DCTRL | 1, "data is started without SDIO_CK (POWER, CLKCR or the 48 MHz clock)");
    if (reg_(DLEN) == 0 || reg_(DLEN) % block_size() != 0) {
      warn_once(DLEN | 1, std::format("DLEN is {}: not a number of whole blocks", reg_(DLEN)));
    }
    reg_(DCOUNT) = reg_(DLEN);
    reg_(FIFOCNT) = (reg_(DLEN) + 3) / 4;
    unread_ = reg_(FIFOCNT);
    fifo_.clear();
    dma_offset_ = 0;
    reg_(IDMACTRL) &= ~kSecondBuffer;
    begin_wait();
  }

  // For the next block, at most DTIMER.
  void begin_wait() {
    data_ = receiving() ? Data::WaitForCard : Data::WaitForFifo;
    timeout_at_ = receiving() ? time_add(chip_.now(), clocks(reg_(DTIMER))) : kNever;
    data_at_ = kNever;
    block_.clear();
    position_ = 0;
    if (receiving()) look_for_data(); else resume();
    reschedule();
  }

  void look_for_data() {
    if (card_ && card_->has_data()) data_at_ = std::max(card_->data_at(), chip_.now());
  }

  void end_data(uint32_t flags) {
    reg_(STA) |= flags;
    data_ = Data::Off;
    data_at_ = timeout_at_ = kNever;
    if (v2_) reg_(DCTRL) &= ~kDataOn;  // the first version leaves it to firmware
    reschedule();
  }

  Time word_time() const { return clocks(32 / width()); }

  // The FIFO changed: go on if that was what the data waited for.
  void resume() {
    const bool can_send = data_ == Data::WaitForFifo && !fifo_.empty();
    if (can_send || data_ == Data::Stalled) {
      data_ = receiving() ? Data::Receiving : Data::Sending;
      data_at_ = time_add(chip_.now(), word_time());
      reschedule();
    }
  }

  void data_step() {
    const Time now = data_at_;
    switch (data_) {
      case Data::WaitForCard:
        block_ = card_->take_data(now);
        timeout_at_ = kNever;
        data_ = Data::Receiving;
        data_at_ = time_add(now, word_time());
        return;
      case Data::Receiving: return receive_word(now);
      case Data::Sending: return send_word(now);
      case Data::Ending: return end_block();
      case Data::CardBusy: return begin_wait();
      default: data_at_ = kNever; return;
    }
  }

  void receive_word(Time now) {
    if (fifo_.size() == fifo_words_) {
      if (!flow_control()) return end_data(kOverrun);
      data_ = Data::Stalled;
      data_at_ = kNever;
      return;
    }
    uint32_t word = 0;
    for (uint32_t i = 0; i < 4 && position_ < block_.size(); ++i) word |= uint32_t{block_[position_++]} << 8 * i;
    fifo_.push_back(word);
    reg_(DCOUNT) -= std::min(reg_(DCOUNT), 4u);
    data_at_ = time_add(now, word_time());
    if (position_ < block_.size() && position_ < block_size()) return;
    data_ = Data::Ending;
    data_at_ = time_add(now, clocks(18));
  }

  void send_word(Time now) {
    if (fifo_.empty()) {
      if (!flow_control()) return end_data(kUnderrun);
      data_ = Data::Stalled;
      data_at_ = kNever;
      return;
    }
    const uint32_t word = fifo_.front();
    fifo_.pop_front();
    for (uint32_t i = 0; i < 4 && block_.size() < block_size(); ++i) block_.push_back(static_cast<uint8_t>(word >> 8 * i));
    reg_(DCOUNT) -= std::min(reg_(DCOUNT), 4u);
    data_at_ = time_add(now, word_time());
    if (block_.size() < block_size()) return;
    data_ = Data::Ending;
    data_at_ = time_add(now, clocks(18 + 8));  // the CRC, then the card's word on it
  }

  void end_block() {
    const bool lines_agree = card_ && card_->bus_width() == width();
    const bool good = receiving() ? lines_agree && block_.size() == block_size()
                                  : lines_agree && card_->receive_block(block_, chip_.now());
    if (!good) return end_data(kDataCrc);
    reg_(STA) |= kBlockEnd;
    if (reg_(DCOUNT) == 0) return end_data(kDataEnd);
    if (receiving() || card_->busy_until() <= chip_.now()) return begin_wait();
    data_ = Data::CardBusy;
    data_at_ = card_->busy_until();
    timeout_at_ = time_add(chip_.now(), clocks(reg_(DTIMER)));
  }

  // ── Time ────────────────────────────────────────────────────────────

  bool has_clock() const override { return clock_hz() != 0 && input_hz() != 0; }
  std::vector<Time*> deadlines() override { return {&command_at_, &data_at_, &timeout_at_, &busy_end_at_}; }
  void deadlines_moved() override { reschedule(); }

  void reschedule() { chip_.schedule(*this, std::min({command_at_, data_at_, timeout_at_, busy_end_at_})); }

  void on_time() override {
    const Time now = chip_.now();
    if (command_at_ <= now) finish_command();
    if (data_at_ <= now) {
      data_step();
    } else if (timeout_at_ <= now) {
      end_data(kDataTimeout);
    }
    if (busy_end_at_ <= now) {
      busy_end_at_ = kNever;
      reg_(STA) |= kBusyEnd;
    }
    reschedule();
    update();
  }

  // ── The second version's DMA ────────────────────────────────────────

  bool has_own_dma() const { return v2_ && (reg_(IDMACTRL) & kDmaEnabled) != 0; }

  uint32_t dma_address() const {
    const bool second = (reg_(IDMACTRL) & kTwoBuffers) != 0 && (reg_(IDMACTRL) & kSecondBuffer) != 0;
    return reg_(second ? IDMABASE1 : IDMABASE0) + dma_offset_;
  }

  void dma_moved() {
    dma_offset_ += 4;
    if ((reg_(IDMACTRL) & kTwoBuffers) == 0 || dma_offset_ < reg_(IDMABSIZE)) return;
    dma_offset_ = 0;
    reg_(IDMACTRL) ^= kSecondBuffer;
    reg_(STA) |= kDmaBufferDone;
  }

  void move_own_dma() {
    bool good = true;
    while (good && receiving() && !fifo_.empty()) {
      const uint32_t word = fifo_.front();
      const std::array<uint8_t, 4> bytes{static_cast<uint8_t>(word), static_cast<uint8_t>(word >> 8), static_cast<uint8_t>(word >> 16),
                                         static_cast<uint8_t>(word >> 24)};
      good = bus_write(dma_address(), bytes);
      fifo_.pop_front();
      dma_moved();
    }
    while (good && active() && !receiving() && reg_(FIFOCNT) > 0 && fifo_.size() < fifo_words_) {
      std::array<uint8_t, 4> bytes{};
      good = bus_read(dma_address(), bytes);
      fifo_.push_back(uint32_t{bytes[0]} | uint32_t{bytes[1]} << 8 | uint32_t{bytes[2]} << 16 | uint32_t{bytes[3]} << 24);
      --reg_(FIFOCNT);
      dma_moved();
    }
    if (!good) end_data(kDmaError);
    else resume();
  }

  void update() {
    if (has_own_dma()) move_own_dma();
    set_irq(0, (value(STA) & reg_(MASK)) != 0);
    // A burst of four words at a time, or what is left at the end.
    const bool dma = (reg_(DCTRL) & kDmaOn) != 0;
    const bool wants = receiving() ? fifo_.size() >= 4 || (!fifo_.empty() && fifo_.size() == unread_)
                                   : active() && reg_(FIFOCNT) > 0 && fifo_.size() + 4 <= fifo_words_;
    dma_.set(dma && wants);
  }

  const bool v2_;
  const size_t fifo_words_;
  std::optional<SdCard> card_;
  DmaRequest dma_;

  std::deque<uint32_t> fifo_;
  std::vector<uint8_t> block_;  // the one on the data lines
  uint32_t position_ = 0;       // in it, receiving
  uint32_t unread_ = 0;         // words that software or DMA still has to read
  Data data_ = Data::Off;
  Time command_at_ = kNever;    // the command and its response are over
  Time data_at_ = kNever;       // the data's next step
  Time timeout_at_ = kNever;
  Time busy_end_at_ = kNever;   // the card lets go of D0 (second version)
  uint32_t dma_offset_ = 0;     // into the second version's DMA buffer
  std::optional<SdCard::Response> response_;
};

}  // namespace

std::unique_ptr<Peripheral> make_sdio(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Sdio>(chip, spec, false); }

std::unique_ptr<Peripheral> make_sdmmc_v2(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Sdio>(chip, spec, true); }

}  // namespace costar::target::stm32
