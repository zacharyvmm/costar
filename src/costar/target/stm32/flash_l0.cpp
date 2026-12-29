// The non-volatile memory of the L0 (RM0367 ch. 3): flash that is programmed by words
// or half pages and erased by pages of 128 bytes, to zeros, and data EEPROM.
//
// Firmware programs both with ordinary stores, which reach this through the board's
// `stm32-flash-array` parts.  A store to the EEPROM replaces what was there.
//
// Unsupported: programming the option bytes.
//
// Board: `irqs` = the interrupt.  Parameters:
//   size_kb       the flash's size (192)
//   program_us    time to program or erase anything once (3200)
//   reset_OPTR
#include <algorithm>
#include <array>
#include <format>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  ACR = 0x00, PECR = 0x04, PDKEYR = 0x08, PEKEYR = 0x0C, PRGKEYR = 0x10, OPTKEYR = 0x14, SR = 0x18, OPTR = 0x1C, WRPROT = 0x20,
  WRPROT2 = 0x80,
};

constexpr uint32_t kFlashBase = 0x0800'0000, kEeprom = 0x0808'0000;
constexpr uint32_t kPageSize = 128, kHalfPage = 64;
// PECR
constexpr uint32_t kLock = bit(0), kProgramLock = bit(1), kOptionLock = bit(2), kProgram = bit(3), kFixed = bit(8), kErase = bit(9),
                   kHalfPages = bit(10), kDoneIe = bit(16), kErrorIe = bit(17), kLoadOptions = bit(18);
// SR
constexpr uint32_t kBusy = bit(0), kDone = bit(1), kVoltageOff = bit(2), kReady = bit(3), kProtected = bit(8), kAlignment = bit(9),
                   kSize = bit(10), kNotErased = bit(16);
constexpr uint32_t kErrors = kProtected | kAlignment | kSize | bit(11) | bit(13) | kNotErased | bit(17);

// Two keys, one after the other.
struct Keys {
  uint32_t reg, first, second;
  uint32_t lock;
};
constexpr std::array<Keys, 3> kKeys = {{{PEKEYR, 0x89AB'CDEF, 0x0203'0405, kLock},
                                        {PRGKEYR, 0x8C9D'AEBF, 0x1314'1516, kProgramLock},
                                        {OPTKEYR, 0xFBEA'D9C8, 0x2425'2627, kOptionLock}}};

class FlashL0 final : public Flash {
 public:
  FlashL0(Chip& chip, const PeripheralSpec& spec)
      : Flash(chip, spec,
              {{ACR, "ACR"}, {PECR, "PECR", 7}, {PDKEYR, "PDKEYR"}, {PEKEYR, "PEKEYR"}, {PRGKEYR, "PRGKEYR"}, {OPTKEYR, "OPTKEYR"},
               {SR, "SR", kVoltageOff | kReady, ~0u}, {OPTR, "OPTR", static_cast<uint32_t>(int_param(spec, "reset_OPTR", 0x8070'00AA))},
               {WRPROT, "WRPROT1"}, {WRPROT2, "WRPROT2"}}),
        size_(static_cast<uint32_t>(int_param(spec, "size_kb", 192)) * 1024),
        time_(microseconds(static_cast<uint64_t>(int_param(spec, "program_us", 3'200)))) {}

  uint32_t base() const override { return kFlashBase; }
  uint32_t size() const override { return size_; }
  unsigned wait_states() const override { return reg_(ACR) & 1; }
  LowPowerOptions low_power() const override { return {.stop = (reg_(OPTR) & bit(21)) != 0, .standby = (reg_(OPTR) & bit(22)) != 0}; }

  void program(uint32_t address, uint32_t value, unsigned width) override {
    const uint32_t control = reg_(PECR);
    const bool eeprom = address >= kEeprom;
    if ((control & (kLock | (eeprom ? 0 : kProgramLock))) != 0) {
      warn_once(PECR | 2, std::format("a store to non-volatile memory at 0x{:08x} while it is locked: ignored", address));
      return fail(kProtected);
    }
    if (eeprom) {
      if ((control & (kErase | kFixed)) == kErase) value = 0;
      return store(address, value, width, time_);
    }
    if ((control & kErase) != 0) {
      if (!erase(address / kPageSize * kPageSize, kPageSize, 0)) return fail(kAlignment);
      return begin(time_);
    }
    if (width != 4) return fail(kSize);
    const bool half_page = (control & (kHalfPages | kProgram)) == (kHalfPages | kProgram);
    if (half_page && words_ == 0 && address % kHalfPage != 0) return fail(kAlignment);
    std::array<uint8_t, 4> cells{};
    if (!chip_.dma_read(address, cells)) return fail(kAlignment);
    if (std::ranges::any_of(cells, [](uint8_t cell) { return cell != 0; })) return fail(kNotErased);
    if (!half_page) return store(address, value, width, time_);
    words_ = (words_ + 1) % (kHalfPage / 4);
    store(address, value, width, words_ == 0 ? time_ : 0);
  }

 private:
  bool in_backup_domain(uint32_t reg) const override { return reg == OPTR || reg == WRPROT || reg == WRPROT2; }

  void on_reset() override {
    keys_ = {};
    locked_out_ = {};
    words_ = 0;
    busy_until_ = 0;
  }
  void on_state(StateIo& io) override { io(keys_, locked_out_, words_, busy_until_, seen_); }

  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == SR && chip_.now() < busy_until_ ? busy_until_ : kNever;
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == SR && chip_.now() < busy_until_) return (reg_(SR) | kBusy) & ~(kVoltageOff | kReady);
    return reg == PDKEYR || reg == PEKEYR || reg == PRGKEYR || reg == OPTKEYR ? 0 : reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    for (size_t i = 0; i < kKeys.size(); ++i) {
      if (reg == kKeys[i].reg) return unlock(i, value);
    }
    switch (reg) {
      case ACR:
        reg_(ACR) = value;
        if (rcc() != nullptr) rcc()->check_flash_speed();
        return;
      case SR:
        reg_(SR) &= ~(value & (kErrors | kDone));
        return update_interrupt();
      case PECR: return write_control(value);
      default: return;  // the options, as they were loaded
    }
  }

  void unlock(size_t i, uint32_t key) {
    const Keys& keys = kKeys[i];
    const bool expected = key == (keys_[i] == 0 ? keys.first : keys.second);
    if (locked_out_[i] || !expected) {
      warn_once(keys.reg | 1, register_name(keys.reg) + ": a wrong key: locked until the next reset");
      locked_out_[i] = true;
      return;
    }
    if (++keys_[i] < 2) return;
    keys_[i] = 0;
    // The others are unlocked only after PECR itself.
    if (keys.lock == kLock || (reg_(PECR) & kLock) == 0) reg_(PECR) &= ~keys.lock;
  }

  void write_control(uint32_t value) {
    if ((reg_(PECR) & kLock) != 0) {
      if ((value & ~reg_(PECR)) != 0) warn_once(PECR | 1, "PECR is written while it is locked: ignored");
      return;
    }
    if ((value & kLoadOptions) != 0) {
      if ((reg_(PECR) & kOptionLock) == 0) return reset_to_load_options();
      warn_once(PECR | 3, "OBL_LAUNCH is written while the option bytes are locked: ignored");
      value &= ~kLoadOptions;
    }
    const uint32_t locks = reg_(PECR) & (kProgramLock | kOptionLock);  // only the keys take them away
    reg_(PECR) = value | locks;
    if ((value & kLock) != 0) reg_(PECR) |= kProgramLock | kOptionLock;
    words_ = 0;
    update_interrupt();
  }

  void store(uint32_t address, uint32_t value, unsigned width, Time duration) {
    std::array<uint8_t, 4> cells{};
    for (unsigned i = 0; i < width; ++i) cells[i] = static_cast<uint8_t>(value >> 8 * i);
    if (!change(address, std::span(cells).first(width))) return fail(kAlignment);
    if (duration != 0) begin(duration);
  }

  // An operation starts when the one before it is over: a chip makes the store wait.
  void begin(Time duration) {
    busy_until_ = end_of(duration, busy_until_);
    chip_.schedule(*this, busy_until_);
  }

  void on_time() override {
    reg_(SR) |= kDone;
    update_interrupt();
  }

  void fail(uint32_t flag) {
    reg_(SR) |= flag;
    update_interrupt();
  }

  void update_interrupt() {
    const uint32_t status = reg_(SR), control = reg_(PECR);
    set_irq(0, ((status & kDone) != 0 && (control & kDoneIe) != 0) || ((status & kErrors) != 0 && (control & kErrorIe) != 0));
  }

  const uint32_t size_;
  const Time time_;

  std::array<uint32_t, 3> keys_{};  // correct ones so far
  std::array<bool, 3> locked_out_{};
  uint32_t words_ = 0;  // of the half page
  Time busy_until_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_flash_l0(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<FlashL0>(chip, spec); }

}  // namespace costar::target::stm32
