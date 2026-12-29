// The embedded flash's controller of the F0, F1 and F3 (RM0091 ch. 3, PM0075, RM0316
// ch. 4): halfwords are programmed, pages erased, with the datasheets' times.
//
// Firmware programs flash with ordinary stores to it, which reach this through the
// board's `stm32-flash-array`.  A chip stalls code that runs from flash during an
// operation; here the code runs on, and BSY tells the time.
//
// Unsupported: programming and erasing the option bytes.
//
// Board: `irqs` = the interrupt.  Parameters:
//   size_kb, page_kb   the flash's size (64) and its pages' (1)
//   program_us         time to program a halfword (53)
//   erase_us           ... and to erase a page, or all (20000)
//   option_byte_load   CR has OBL_LAUNCH (F0, F3)
#include <algorithm>
#include <array>
#include <format>
#include <stdexcept>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t { ACR = 0x00, KEYR = 0x04, OPTKEYR = 0x08, SR = 0x0C, CR = 0x10, AR = 0x14, OBR = 0x1C, WRPR = 0x20 };

constexpr uint32_t kFlashBase = 0x0800'0000;
constexpr uint32_t kKey1 = 0x4567'0123, kKey2 = 0xCDEF'89AB;
constexpr uint32_t kPrefetch = bit(4), kPrefetchOn = bit(5);  // ACR
// SR
constexpr uint32_t kBusy = bit(0), kProgramError = bit(2), kProtected = bit(4), kDone = bit(5);
// CR
constexpr uint32_t kProgram = bit(0), kPageErase = bit(1), kMassErase = bit(2), kOptions = bit(4) | bit(5), kStart = bit(6),
                   kLock = bit(7), kOptionsUnlocked = bit(9), kErrorIe = bit(10), kDoneIe = bit(12), kLoadOptions = bit(13);

class FlashF1 final : public Flash {
 public:
  FlashF1(Chip& chip, const PeripheralSpec& spec)
      : Flash(chip, spec,
              {{ACR, "ACR", 0x30}, {KEYR, "KEYR"}, {OPTKEYR, "OPTKEYR"}, {SR, "SR", 0, ~0u}, {CR, "CR", kLock}, {AR, "AR"},
               {OBR, "OBR", static_cast<uint32_t>(int_param(spec, "reset_OBR", 0x03FF'FFFC))}, {WRPR, "WRPR", 0xFFFF'FFFF}}),
        size_(static_cast<uint32_t>(int_param(spec, "size_kb", 64)) * 1024),
        page_size_(static_cast<uint32_t>(int_param(spec, "page_kb", 1)) * 1024),
        program_time_(microseconds(static_cast<uint64_t>(int_param(spec, "program_us", 53)))),
        erase_time_(microseconds(static_cast<uint64_t>(int_param(spec, "erase_us", 20'000)))),
        loads_options_(flag_param(spec, "option_byte_load", false)) {
    if (size_ > 512 * 1024) throw std::invalid_argument(name() + ": more than 512 KB have a second bank with registers of its own, which isn't modelled");
  }

  uint32_t base() const override { return kFlashBase; }
  uint32_t size() const override { return size_; }
  unsigned wait_states() const override { return bits(reg_(ACR), 0, 3); }
  LowPowerOptions low_power() const override {
    const unsigned first = loads_options_ ? 9 : 3;  // OBR.nRST_STOP: the F1's is elsewhere
    return {.stop = bits(reg_(OBR), first, 1) != 0, .standby = bits(reg_(OBR), first + 1, 1) != 0};
  }

  void program(uint32_t address, uint32_t value, unsigned width) override {
    if ((reg_(CR) & (kLock | kProgram)) != kProgram) {
      return warn_once(CR | 3, std::format("a store to flash at 0x{:08x} without PG set, or locked: nothing is programmed", address));
    }
    if (width != 2) {
      warn_once(CR | 2, std::format("a store of {} bytes to flash: only halfwords can be programmed", width));
      return fail(kProgramError);
    }
    std::array<uint8_t, 2> cells{};
    if (!chip_.dma_read(address, cells)) return fail(kProgramError);
    const bool erased = cells[0] == 0xFF && cells[1] == 0xFF;
    if (!erased && (value & 0xFFFF) != 0) return fail(kProgramError);
    cells = {static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8)};
    if (!change(address, cells)) return fail(kProgramError);
    begin(program_time_);
  }

 private:
  void on_reset() override {
    keys_ = 0;
    locked_out_ = half_unlocked_ = false;
    busy_until_ = 0;
  }
  void on_state(StateIo& io) override { io(keys_, locked_out_, half_unlocked_, busy_until_); }

  bool busy() const { return chip_.now() < busy_until_; }

  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == SR && chip_.now() < busy_until_ ? busy_until_ : kNever;
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == KEYR || reg == OPTKEYR) return 0;
    if (reg == ACR) return (reg_(ACR) & ~kPrefetchOn) | ((reg_(ACR) & kPrefetch) != 0 ? kPrefetchOn : 0);
    return reg_(reg) | (reg == SR && busy() ? kBusy : 0);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case ACR:
        reg_(ACR) = value & 0x3F;
        if (rcc() != nullptr) rcc()->check_flash_speed();
        return;
      case KEYR: return unlock(value);
      case OPTKEYR:
        // The same keys.  What they unlock is reported when it is used.
        if (half_unlocked_ && value == kKey2) reg_(CR) |= kOptionsUnlocked;
        half_unlocked_ = value == kKey1;
        return;
      case SR:
        reg_(SR) &= ~(value & (kProgramError | kProtected | kDone));
        return update_interrupt();
      case CR: return write_control(value);
      case AR: reg_(AR) = value; return;
      default: return;  // the option bytes, as they were loaded
    }
  }

  void unlock(uint32_t key) {
    if (locked_out_ || key != (keys_ == 0 ? kKey1 : kKey2)) {
      warn_once(KEYR | 1, "a wrong key: FLASH_CR stays locked until the next reset");
      locked_out_ = true;
      return;
    }
    if (++keys_ == 2) {
      keys_ = 0;
      reg_(CR) &= ~kLock;
    }
  }

  void write_control(uint32_t value) {
    if ((reg_(CR) & kLock) != 0) {
      if ((value & ~reg_(CR)) != 0) warn_once(CR | 1, "CR is written while it is locked: ignored");
      return;
    }
    if (loads_options_ && (value & kLoadOptions) != 0) return reset_to_load_options();
    if ((value & kOptions) != 0) return unsupported("programming the option bytes (CR.OPTPG, OPTER)");
    const uint32_t options_unlocked = reg_(CR) & value & kOptionsUnlocked;
    reg_(CR) = (value & ~(kStart | kOptionsUnlocked)) | options_unlocked;
    if ((value & kStart) != 0) start_erase();
    update_interrupt();
  }

  void start_erase() {
    if (busy()) return warn_once(CR | 4, "an erase is started during an operation (SR.BSY): ignored");
    if ((reg_(CR) & kMassErase) != 0) {
      if (!erase(kFlashBase, size_)) return;
    } else if ((reg_(CR) & kPageErase) != 0) {
      const uint32_t page = (reg_(AR) - kFlashBase) / page_size_;
      if (page >= size_ / page_size_) return warn_once(AR | 1, std::format("erases a page at 0x{:08x}, outside the flash: ignored", reg_(AR)));
      if (!erase(kFlashBase + page * page_size_, page_size_)) return;
    } else {
      return;
    }
    begin(erase_time_);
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
    const uint32_t status = reg_(SR), control = reg_(CR);
    set_irq(0, ((status & kDone) != 0 && (control & kDoneIe) != 0) ||
                   ((status & (kProgramError | kProtected)) != 0 && (control & kErrorIe) != 0));
  }

  const uint32_t size_, page_size_;
  const Time program_time_, erase_time_;
  const bool loads_options_;

  uint32_t keys_ = 0;        // correct keys so far
  bool locked_out_ = false;  // a wrong key: locked until reset
  bool half_unlocked_ = false;  // OPTKEYR has the first key
  Time busy_until_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_flash_f1(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<FlashF1>(chip, spec); }

}  // namespace costar::target::stm32
