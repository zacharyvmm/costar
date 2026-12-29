// QUADSPI (RM0385 ch. 14, RM0433 ch. 23) with the NOR flash chip that is on it, and
// `stm32-quadspi-window`, the addresses at which a bus master sees that chip.
//
// Data moves at the clock's rate through the 32-byte FIFO, and waits for whoever
// fills or empties it.  The chip keeps its contents through a reset, takes the
// typical times of its data sheet to program and erase, and answers with 0xFF to a
// command whose lines or dummy cycles aren't those it expects (with a `warning`,
// as real data would be nonsense that is hard to explain).
//
// Unsupported: both chips at once (DFM), double data rate, sending the instruction
// only once (SIOO), the chip's own dual and quad protocols, and running code
// from the window.
//
// Board, `stm32-quadspi`: `irqs` = the interrupt.  DMA requests: `<name>` and, for
// the H7's MDMA, `<name>_tc`.  Parameter `flash`: the chip, "n25q128a" (Micron, 16
// MB; on the F746 Discovery) or "none" (the default).
// Board, `stm32-quadspi-window`: parameter `controller`, the part that it shows.
#include <algorithm>
#include <array>
#include <deque>
#include <format>
#include <map>
#include <optional>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

// ── The flash chip: Micron's N25Q128A ─────────────────────────────────

class NorFlash {
 public:
  static constexpr uint32_t kSize = 16 << 20, kPage = 256, kSubsector = 4096, kSector = 0x1'0000;

  // How a command is sent: the lines of its address and data (0: it has none), and
  // the clocks between them.
  struct Form {
    unsigned address_lines;
    unsigned data_lines;
    unsigned dummy;
  };

  // nullopt: the chip has no such command.
  std::optional<Form> form(uint8_t opcode) const {
    // The volatile configuration register can say how many dummy cycles there are.
    const unsigned chosen = volatile_config_ >> 4;
    const auto dummy = [&](unsigned usual) { return chosen == 0 || chosen == 15 ? usual : chosen; };
    switch (opcode) {
      case 0x9E: case 0x9F: case 0x05: case 0x01: case 0x70: case 0x85: case 0x81: case 0x65: case 0x61:
      case 0xB5: case 0xB1: return Form{0, 1, 0};
      case 0x06: case 0x04: case 0x50: case 0x66: case 0x99: case 0xC7: return Form{0, 0, 0};
      case 0x20: case 0xD8: return Form{1, 0, 0};
      case 0x5A: return Form{1, 1, 8};
      case 0x03: return Form{1, 1, 0};
      case 0x0B: return Form{1, 1, dummy(8)};
      case 0x3B: return Form{1, 2, dummy(8)};
      case 0xBB: return Form{2, 2, dummy(8)};
      case 0x6B: return Form{1, 4, dummy(8)};
      case 0xEB: return Form{4, 4, dummy(10)};
      case 0x02: return Form{1, 1, 0};
      case 0xA2: return Form{1, 2, 0};
      case 0xD2: return Form{2, 2, 0};
      case 0x32: return Form{1, 4, 0};
      case 0x12: return Form{4, 4, 0};
      default: return std::nullopt;
    }
  }

  bool busy(Time now) const { return now < busy_until_; }
  Time busy_until() const { return busy_until_; }

  // The byte at `index` of what a command answers.
  uint8_t answer(uint8_t opcode, uint32_t address, uint32_t index, Time now) const {
    const auto nth = [&](auto&& bytes, uint8_t after) { return index < std::size(bytes) ? bytes[index] : after; };
    const uint8_t status = static_cast<uint8_t>(status_ | (busy(now) ? kWriteInProgress : 0));
    if (opcode == 0x05) return status;
    if (opcode == 0x70) return busy(now) ? 0 : 0x80;  // ready
    if (busy(now)) return 0xFF;
    switch (opcode) {
      case 0x9E: case 0x9F: return nth(std::to_array<uint8_t>({0x20, 0xBA, 0x18, 0x10}), 0);
      case 0x85: return volatile_config_;
      case 0x65: return 0xDF;
      case 0xB5: return 0xFF;
      case 0x5A: return address + index < kSfdp.size() * 4 ? static_cast<uint8_t>(kSfdp[(address + index) / 4] >> 8 * ((address + index) % 4)) : 0xFF;
      default: return byte(address + index);
    }
  }

  uint8_t byte(uint32_t address) const {
    const uint32_t at = address % kSize;
    const auto found = subsectors_.find(at / kSubsector);
    return found == subsectors_.end() ? 0xFF : found->second[at % kSubsector];
  }

  // A whole command that isn't a read.  False if the chip can't do it.
  bool perform(uint8_t opcode, uint32_t address, std::span<const uint8_t> data, Time now) {
    if (busy(now)) return true;  // ignored
    const bool enabled = (status_ & kWriteEnabled) != 0;
    switch (opcode) {
      case 0x06: status_ |= kWriteEnabled; return true;
      case 0x04: status_ &= static_cast<uint8_t>(~kWriteEnabled); return true;
      case 0x50: case 0x66: return true;
      case 0x99: status_ &= static_cast<uint8_t>(~kWriteEnabled); volatile_config_ = 0xFB; return true;
      default: break;
    }
    if (!enabled) return true;  // as the chip ignores it
    status_ &= static_cast<uint8_t>(~kWriteEnabled);
    switch (opcode) {
      case 0x01:
        if (!data.empty()) status_ = data[0] & 0xFC;
        busy_until_ = time_add(now, 1'300'000);
        return true;
      case 0x81:
        if (!data.empty()) volatile_config_ = data[0];
        return true;
      case 0x02: case 0xA2: case 0xD2: case 0x32: case 0x12:
        program(address, data);
        busy_until_ = time_add(now, 500'000);
        return true;
      case 0x20: erase(address, kSubsector); busy_until_ = time_add(now, 250'000'000); return true;
      case 0xD8: erase(address, kSector); busy_until_ = time_add(now, 700'000'000); return true;
      case 0xC7: erase(0, kSize); busy_until_ = time_add(now, 170'000'000'000); return true;
      default: return false;
    }
  }

  void state(StateIo& io) { io(subsectors_, status_, volatile_config_, busy_until_); }

 private:
  static constexpr uint8_t kWriteInProgress = 1, kWriteEnabled = 2;

  // Bits go from 1 to 0, and the address wraps within its page.
  void program(uint32_t address, std::span<const uint8_t> data) {
    const uint32_t page = address % kSize / kPage * kPage;
    auto [found, is_new] = subsectors_.try_emplace(page / kSubsector);
    if (is_new) found->second.assign(kSubsector, 0xFF);
    for (size_t i = 0; i < data.size(); ++i) {
      found->second[page % kSubsector + (address + i) % kPage] &= data[i];
    }
  }

  void erase(uint32_t address, uint32_t size) {
    const uint32_t first = address % kSize / size * size;
    subsectors_.erase(subsectors_.lower_bound(first / kSubsector), subsectors_.lower_bound((first + size) / kSubsector));
  }

  // The chip's description of itself (JESD216): a header, and the basic table
  // with its 9 words of the first edition.
  static constexpr std::array<uint32_t, 25> kSfdp = [] {
    std::array<uint32_t, 25> words{};
    words.fill(~0u);
    words[0] = 0x5044'4653;  // "SFDP"
    words[1] = 0xFF00'0100;  // edition 1.0, one table
    words[2] = 0x0901'0000;  // the basic table: 9 words,
    words[3] = 0xFF00'0030;  // at 0x30
    words[12] = 0xFFF1'20E5;  // 4 KB erases with 0x20; every form of read; 3-byte addresses
    words[13] = kSize * 8 - 1;
    words[14] = 0x6B08'EB29;  // 1-4-4: 0xEB, 9 dummy cycles and a mode clock; 1-1-4: 0x6B, 8
    words[15] = 0xBB08'3B08;  // 1-1-2: 0x3B, 8; 1-2-2: 0xBB, 8
    words[16] = 0xFFFF'FFEE;  // neither 2-2-2 nor 4-4-4
    words[17] = 0xFF00'FFFF;
    words[18] = 0xFF00'FFFF;
    words[19] = 0xD810'200C;  // erases of 4 KB with 0x20, of 64 KB with 0xD8
    words[20] = 0;
    return words;
  }();

  std::map<uint32_t, std::vector<uint8_t>> subsectors_;  // those that were written
  uint8_t status_ = 0;                                   // without WIP
  uint8_t volatile_config_ = 0xFB;
  Time busy_until_ = 0;
};

// ── The controller ────────────────────────────────────────────────────

enum : uint32_t {
  CR = 0x00, DCR = 0x04, SR = 0x08, FCR = 0x0C, DLR = 0x10, CCR = 0x14, AR = 0x18, ABR = 0x1C, DR = 0x20, PSMKR = 0x24,
  PSMAR = 0x28, PIR = 0x2C, LPTR = 0x30,
};
// CR
constexpr uint32_t kOn = bit(0), kAbort = bit(1), kDma = bit(2), kDual = bit(6), kSecondChip = bit(7), kTimeoutInterrupt = bit(20),
                   kStopAtMatch = bit(22), kAnyBitMatches = bit(23);
// SR; their interrupts are 16 bits higher in CR
constexpr uint32_t kError = bit(0), kComplete = bit(1), kThreshold = bit(2), kMatch = bit(3), kTimeout = bit(4), kBusy = bit(5);
constexpr uint32_t kClearable = kError | kComplete | kMatch | kTimeout;
// CCR
constexpr uint32_t kInstructionOnce = bit(28), kDoubleRate = bit(31);

class Quadspi final : public Model {
 public:
  Quadspi(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{CR, "CR"}, {DCR, "DCR"}, {SR, "SR"}, {FCR, "FCR"}, {DLR, "DLR"}, {CCR, "CCR"}, {AR, "AR"}, {ABR, "ABR"}, {DR, "DR"},
               {PSMKR, "PSMKR"}, {PSMAR, "PSMAR"}, {PIR, "PIR"}, {LPTR, "LPTR"}}) {
    const std::string flash = text_param(spec, "flash", "none");
    if (flash == "n25q128a") flash_.emplace();
    else if (flash != "none") throw std::invalid_argument(name() + ": flash must be \"n25q128a\" or \"none\", not \"" + flash + "\"");
  }

  // What a bus master finds at `offset` of the window; nullopt if it isn't mapped.
  std::optional<uint8_t> mapped(uint32_t offset) const {
    if (!on() || mode() != Mode::Mapped || offset >= size()) return std::nullopt;
    return understood() ? flash_->answer(opcode(), offset, 0, chip_.now()) : uint8_t{0xFF};
  }

  void clocks_changed() override { settle(); }

 private:
  enum class Mode { Write, Read, Poll, Mapped };
  static constexpr size_t kFifo = 32;

  bool on() const { return (reg_(CR) & kOn) != 0; }
  Mode mode() const { return static_cast<Mode>(bits(reg_(CCR), 26, 2)); }
  uint8_t opcode() const { return static_cast<uint8_t>(reg_(CCR)); }
  static unsigned lines(uint32_t mode) { return mode == 0 ? 0 : 1u << (mode - 1); }
  unsigned address_lines() const { return lines(bits(reg_(CCR), 10, 2)); }
  unsigned data_lines() const { return lines(bits(reg_(CCR), 24, 2)); }
  uint64_t size() const { return uint64_t{2} << bits(reg_(DCR), 16, 5); }
  size_t threshold() const { return bits(reg_(CR), 8, 5) + 1; }
  bool busy() const { return phase_ != Phase::Idle; }

  // ── Time ────────────────────────────────────────────────────────────

  uint64_t clock_hz_now() const { return (rcc() != nullptr ? rcc()->kernel_rate(*this) : clock_hz()) / (bits(reg_(CR), 24, 8) + 1); }
  bool has_clock() const override { return clock_hz() != 0 && clock_hz_now() != 0; }
  std::vector<Time*> deadlines() override { return {&step_at_}; }
  void deadlines_moved() override { settle(); }
  Time clocks(uint64_t count) const {
    const uint64_t hz = clock_hz_now();
    return hz == 0 ? 0 : ticks_to_ns(count, hz);
  }
  Time bytes(uint64_t count) const { return clocks(count * 8 / std::max(1u, data_lines())); }
  // The instruction, address, alternate bytes and dummy cycles.
  uint64_t command_clocks() const {
    const uint32_t ccr = reg_(CCR);
    const auto phase = [](unsigned lines, unsigned bytes) { return lines == 0 ? 0 : bytes * 8 / lines; };
    return phase(lines(bits(ccr, 8, 2)), 1) + phase(address_lines(), bits(ccr, 12, 2) + 1) +
           phase(lines(bits(ccr, 14, 2)), bits(ccr, 16, 2) + 1) + bits(ccr, 18, 5);
  }

  // ── Commands ────────────────────────────────────────────────────────

  // Does the chip know the command, in the form in which it is sent?
  bool understood() const {
    if (!flash_ || (reg_(CR) & kSecondChip) != 0 || bits(reg_(CCR), 8, 2) != 1) return false;
    const auto form = flash_->form(opcode());
    // A mode byte, sent as alternate bytes, takes the place of dummy cycles.
    const unsigned alternate_lines = lines(bits(reg_(CCR), 14, 2));
    const unsigned mode_clocks = alternate_lines == 0 ? 0 : (bits(reg_(CCR), 16, 2) + 1) * 8 / alternate_lines;
    return form && form->address_lines == address_lines() && form->data_lines == data_lines() &&
           form->dummy == bits(reg_(CCR), 18, 5) + mode_clocks && (form->address_lines == 0 || bits(reg_(CCR), 12, 2) == 2);
  }

  // `true` if the command can go on.
  bool check_command() {
    if ((reg_(CCR) & kDoubleRate) != 0) return unsupported("double data rate (CCR.DDRM)"), false;
    if ((reg_(CCR) & kInstructionOnce) != 0) return unsupported("sending the instruction only once (CCR.SIOO)"), false;
    if (!flash_ || (reg_(CR) & kSecondChip) != 0 || understood()) return true;
    if (!flash_->form(opcode())) {
      unsupported(std::format("instruction 0x{:02x}, which the flash chip doesn't have", opcode()));
      return false;
    }
    warn_once(CCR | 1, std::format("the flash chip expects instruction 0x{:02x} with other lines, address bytes or dummy cycles than "
                                   "CCR = 0x{:08x} has", opcode(), reg_(CCR)));
    return true;
  }

  void start() {
    if (!check_command()) return;
    const bool has_data = data_lines() != 0;
    if (mode() == Mode::Mapped) {
      phase_ = Phase::Mapped;
      return settle();
    }
    if (clock_hz_now() == 0) warn_once(CR | 2, "a command without a clock: it won't end");
    uint64_t count = !has_data ? 0 : uint64_t{reg_(DLR)} + 1;
    if (address_lines() != 0) {
      if (reg_(DLR) == ~0u) count = size() - std::min<uint64_t>(reg_(AR), size());
      if (reg_(AR) + count > size()) {
        reg_(SR) |= kError;
        return settle();
      }
    }
    left_ = count;
    moved_ = 0;
    written_.clear();
    if (mode() == Mode::Poll) {
      phase_ = Phase::Polling;
      step_at_ = time_add(chip_.now(), clocks(command_clocks()) + bytes(count));
      return settle();
    }
    phase_ = Phase::Data;
    // A write ends where a read's last byte arrives.
    step_at_ = time_add(chip_.now(), clocks(command_clocks()) + (has_data ? bytes(1) : 0));
    waiting_ = false;
    settle();
  }

  // Bytes that crossed the wires by now.
  void move_bytes() {
    while (phase_ == Phase::Data && !waiting_ && step_at_ <= chip_.now()) {
      if (left_ == 0) return finish_data();
      if (mode() == Mode::Read) {
        if (fifo_.size() == kFifo) {
          waiting_ = true;
          return;
        }
        fifo_.push_back(understood() ? flash_->answer(opcode(), reg_(AR), moved_, step_at_) : uint8_t{0xFF});
      } else {
        if (fifo_.empty()) {
          waiting_ = true;
          return;
        }
        written_.push_back(fifo_.front());
        fifo_.pop_front();
      }
      ++moved_;
      if (--left_ == 0) return finish_data();
      step_at_ = time_add(step_at_, bytes(1));
    }
  }

  void finish_data() {
    if (mode() == Mode::Write && understood() && !flash_->perform(opcode(), reg_(AR), written_, step_at_)) {
      unsupported(std::format("the flash chip's instruction 0x{:02x}", opcode()));
    }
    written_.clear();
    if (mode() == Mode::Write) fifo_.clear();
    reg_(SR) |= kComplete;
    phase_ = fifo_.empty() ? Phase::Idle : Phase::Emptying;
    step_at_ = kNever;
  }

  void poll() {
    uint32_t status = 0;
    const uint32_t count = std::min<uint32_t>(reg_(DLR) + 1, 4);
    for (uint32_t i = 0; i < count; ++i) {
      status |= uint32_t{understood() ? flash_->answer(opcode(), reg_(AR), i, chip_.now()) : uint8_t{0xFF}} << 8 * i;
    }
    reg_(DR) = status;
    const uint32_t mask = reg_(PSMKR), same = ~(status ^ reg_(PSMAR)) & mask;
    const bool matches = (reg_(CR) & kAnyBitMatches) != 0 ? same != 0 : same == mask;
    if (matches) {
      reg_(SR) |= kMatch;
      if ((reg_(CR) & kStopAtMatch) != 0) {
        phase_ = Phase::Idle;
        step_at_ = kNever;
        return;
      }
    }
    // The chip's answer changes when it is done, not before: the polls until then
    // are all alike.
    const Time interval = std::max<Time>(1, clocks(command_clocks() + bits(reg_(PIR), 0, 16)) + bytes(count));
    step_at_ = time_add(step_at_, interval);
    if (matches || !flash_) return;
    if (!flash_->busy(chip_.now())) step_at_ = kNever;
    else if (step_at_ < flash_->busy_until()) step_at_ = time_add(step_at_, (flash_->busy_until() - step_at_ + interval - 1) / interval * interval);
  }

  // ── Registers ───────────────────────────────────────────────────────

  bool at_threshold() const {
    if (phase_ == Phase::Emptying) return true;
    if (phase_ != Phase::Data && !(phase_ == Phase::Idle && on() && mode() == Mode::Write && data_lines() != 0)) return false;
    if (mode() == Mode::Read) return fifo_.size() >= threshold();
    return kFifo - fifo_.size() >= threshold();
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == SR) {
      return reg_(SR) | (at_threshold() ? kThreshold : 0) | (busy() ? kBusy : 0) | static_cast<uint32_t>(fifo_.size()) << 8;
    }
    if (reg == FCR) return 0;
    if (reg == DR && mode() == Mode::Read) {
      uint32_t word = 0;
      for (size_t i = 0; i < std::min<size_t>(4, fifo_.size()); ++i) word |= uint32_t{fifo_[i]} << 8 * i;
      return word;
    }
    return reg_(reg);
  }

  // Bytes cross the wires without anybody looking, up to the next event.
  std::optional<Time> steady_until(uint32_t reg) const override {
    if (reg == DR) return std::nullopt;
    if (waiting_ || step_at_ == kNever) return kNever;
    return chip_.now() < step_at_ ? std::optional(step_at_) : std::nullopt;
  }

  uint32_t on_read(uint32_t reg) override {
    move_bytes();
    const uint32_t result = value(reg);
    if (reg == DR && mode() == Mode::Read) {
      if (fifo_.size() < access_width() && left_ == 0 && fifo_.empty()) {
        warn_once(DR | 1, "DR is read while there is no data: 0");
      } else if (fifo_.size() < access_width() && left_ != 0) {
        // The bus waits for the data.  The model can't, so it has it come at once.
        warn_once(DR | 2, "DR is read before the data is there: a real bus would wait for it");
      }
      fifo_.erase(fifo_.begin(), fifo_.begin() + static_cast<ptrdiff_t>(std::min<size_t>(access_width(), fifo_.size())));
      if (waiting_) resume();
      if (phase_ == Phase::Emptying && fifo_.empty()) phase_ = Phase::Idle;
    }
    settle();
    return result;
  }

  void resume() {
    waiting_ = false;
    step_at_ = time_add(chip_.now(), bytes(1));
  }

  void on_write(uint32_t reg, uint32_t value) override {
    move_bytes();
    switch (reg) {
      case SR: return;
      case FCR: reg_(SR) &= ~(value & kClearable); break;
      case CR: write_control(value); break;
      case DR: write_data(value); break;
      case CCR: case AR: case DLR: case ABR: case DCR:
        if (busy() && phase_ != Phase::Mapped) {
          return warn_once(reg | 1, register_name(reg) + " is written while the interface is busy: ignored");
        }
        if (phase_ == Phase::Mapped && (reg == CCR || reg == DCR)) {
          return warn_once(reg | 1, register_name(reg) + " is written while the flash is memory-mapped: ignored (abort first)");
        }
        write_command(reg, value);
        break;
      default: reg_(reg) = value;
    }
    settle();
  }

  // A command starts as soon as the last thing it needs is written.
  void write_command(uint32_t reg, uint32_t value) {
    reg_(reg) = reg == CCR ? value & ~(bit(23) | bit(29)) : value;
    if (reg != CCR && reg != AR) return;
    if (!on()) return warn_once(CR | 1, register_name(reg) + " is written while the interface is off: no command starts");
    const bool needs_address = address_lines() != 0 && mode() != Mode::Mapped;
    const bool needs_data = mode() == Mode::Write && data_lines() != 0;
    fifo_.clear();
    if (bits(reg_(CCR), 8, 2) == 0 && address_lines() == 0 && data_lines() == 0) return;
    if (needs_address == (reg == AR) && !needs_data) start();
  }

  void write_control(uint32_t value) {
    if ((value & kDual) != 0) return unsupported("two flash chips at once (CR.DFM)");
    if ((value & kTimeoutInterrupt) != 0) return unsupported("the time-out of the memory-mapped mode (CR.TOIE)");
    reg_(CR) = value & ~kAbort;
    if ((value & kAbort) != 0 && busy()) {
      end_command();
      reg_(SR) |= kComplete;
    } else if ((value & kOn) == 0) {
      end_command();
    }
  }

  void end_command() {
    fifo_.clear();
    written_.clear();
    left_ = 0;
    phase_ = Phase::Idle;
    waiting_ = false;
    step_at_ = kNever;
  }

  void write_data(uint32_t value) {
    if (!on() || mode() != Mode::Write || data_lines() == 0) return warn_once(DR | 3, "DR is written but no command sends data: ignored");
    for (unsigned i = 0; i < access_width(); ++i) {
      if (fifo_.size() == kFifo) return warn_once(DR | 4, "DR is written while the FIFO is full: a real bus would wait");
      fifo_.push_back(static_cast<uint8_t>(value >> 8 * i));
    }
    if (phase_ == Phase::Idle) start();
    else if (waiting_) resume();
  }

  // ── What follows from a change ──────────────────────────────────────

  void on_time() override {
    if (phase_ == Phase::Polling && step_at_ <= chip_.now()) poll();
    move_bytes();
    settle();
  }

  void settle() {
    const uint32_t status = value(SR);
    set_irq(0, (status & reg_(CR) >> 16 & 0x1F) != 0);
    chip_.schedule(*this, next_event());
    dma_.set((reg_(CR) & kDma) != 0 && (status & kThreshold) != 0 && phase_ != Phase::Mapped);
    dma_complete_.set((reg_(SR) & kComplete) != 0);
  }

  // Not every byte: when the last one is over, or FTF or the FIFO's end is reached.
  Time next_event() const {
    if (step_at_ == kNever || waiting_ || clock_hz_now() == 0) return kNever;
    if (phase_ != Phase::Data || left_ == 0) return step_at_;
    const size_t used = mode() == Mode::Read ? fifo_.size() : kFifo - fifo_.size();
    const size_t goal = used < threshold() ? threshold() : kFifo + 1;
    return time_add(step_at_, (std::min<uint64_t>(left_, goal - used) - 1) * bytes(1));
  }

  void connect() override {
    dma_.connect(chip_, name());
    dma_complete_.connect(chip_, name() + "_tc");
  }

  bool has_own_clock() const override { return true; }
  void on_reset() override {
    end_command();
    moved_ = 0;
    dma_.reset();
    dma_complete_.reset();
    chip_.schedule(*this, kNever);
  }

  void on_state(StateIo& io) override {
    if (flash_) flash_->state(io);
    io(fifo_, written_, phase_, left_, moved_, waiting_, step_at_);
    dma_.state(io);
    dma_complete_.state(io);
  }

  enum class Phase : uint8_t {
    Idle,
    Data,      // the command, and its data if it has some
    Emptying,  // all data has come, but not all was read
    Polling,
    Mapped,
  };

  std::optional<NorFlash> flash_;
  DmaRequest dma_, dma_complete_;
  std::deque<uint8_t> fifo_;
  std::vector<uint8_t> written_;  // what the chip got of this command
  Phase phase_ = Phase::Idle;
  uint64_t left_ = 0;             // bytes still to cross the wires
  uint32_t moved_ = 0;
  bool waiting_ = false;          // for the FIFO
  Time step_at_ = kNever;         // the next byte, poll, or the end
};

class QuadspiWindow final : public Peripheral {
 public:
  QuadspiWindow(Chip& chip, const PeripheralSpec& spec)
      : Peripheral(chip, spec.name), controller_name_(text_param(spec, "controller", "quadspi")) {}

  uint32_t read(uint32_t offset, unsigned width) override {
    const std::optional<uint32_t> value = peek(offset, width);
    if (!value) {
      chip_.unsupported(std::format("{}: a read at offset 0x{:x}, where {} doesn't show its flash chip: a bus error on the chip", name(),
                                    offset, controller_name_));
    }
    return value.value_or(0);
  }
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override {
    uint32_t value = 0;
    for (unsigned i = 0; i < width; ++i) {
      const std::optional<uint8_t> byte = controller_ != nullptr ? controller_->mapped(offset + i) : std::nullopt;
      if (!byte) return std::nullopt;
      value |= uint32_t{*byte} << 8 * i;
    }
    return value;
  }
  void write(uint32_t offset, uint32_t, unsigned) override {
    chip_.trace("warning", offset, name() + ": a store to the external flash does nothing");
  }
  void reset() override { controller_ = dynamic_cast<Quadspi*>(chip_.find(controller_name_)); }
  void state(StateIo&) override {}

 private:
  const std::string controller_name_;
  Quadspi* controller_ = nullptr;
};

}  // namespace

std::unique_ptr<Peripheral> make_quadspi(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Quadspi>(chip, spec); }
std::unique_ptr<Peripheral> make_quadspi_window(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<QuadspiWindow>(chip, spec);
}

}  // namespace costar::target::stm32
