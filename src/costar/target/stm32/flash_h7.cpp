// The embedded flash of the H742, H743, H750 and H753 (RM0433 ch. 4): two banks of 8
// sectors of 128 KB, each with its own registers and able to work while the other
// does; words of 256 bits, which are programmed as a whole, with 10 bits of ECC.
//
// Firmware's stores collect in the bank's write buffer until it has a flash word (or
// CR.FW fills it up with ones).  A word can be programmed once after an erase: the
// ECC of a second time doesn't fit, and a chip then gives a bus fault on every read.
// Here the bits that became 0 are, and a warning says so.
//
// As on the F4, code runs on while a chip would stall it.
//
// Unsupported: the CRC unit, changing the option bytes (protection, bank swap).
//
// Board: `irqs` = the interrupt.  Parameters:
//   size_kb       2048, or 128 for the H750
//   base          0x08000000
//   erase_percent all erase times, in percent of the typical ones (100)
#include <algorithm>
#include <array>
#include <format>
#include <optional>
#include <stdexcept>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

// For both banks; bank 2 has its registers, and copies of the common ones, at 0x100.
enum : uint32_t {
  ACR = 0x00, KEYR = 0x04, OPTKEYR = 0x08, CR = 0x0C, SR = 0x10, CCR = 0x14, OPTCR = 0x18, OPTSR_CUR = 0x1C,
  OPTSR_PRG = 0x20, OPTCCR = 0x24, PRAR_CUR = 0x28, PRAR_PRG = 0x2C, SCAR_CUR = 0x30, SCAR_PRG = 0x34, WPSN_CUR = 0x38,
  WPSN_PRG = 0x3C, BOOT_CUR = 0x40, BOOT_PRG = 0x44, CRCCR = 0x50, CRCSADD = 0x54, CRCEADD = 0x58, CRCDATA = 0x5C, ECC_FA = 0x60,
};
constexpr uint32_t kBank2 = 0x100;

constexpr uint32_t kKey1 = 0x4567'0123, kKey2 = 0xCDEF'89AB, kOptionKey1 = 0x0819'2A3B, kOptionKey2 = 0x4C5D'6E7F;
// CR
constexpr uint32_t kLock = bit(0), kProgram = bit(1), kSectorErase = bit(2), kBankErase = bit(3), kForceWrite = bit(6),
                   kStart = bit(7), kCrcOn = bit(15);
// SR, and from bit 16 on CCR and CR's interrupt enables
constexpr uint32_t kBusy = bit(0), kBufferNotEmpty = bit(1), kQueued = bit(2), kDone = bit(16), kProtected = bit(17),
                   kSequence = bit(18), kInconsistent = bit(21), kOperationError = bit(22);
constexpr uint32_t kEvents = 0x0FEF'0000;
// OPTCR
constexpr uint32_t kOptionLock = bit(0), kOptionStart = bit(1), kMassErase = bit(4);

constexpr uint32_t kSectorSize = 128 * 1024, kBankSize = 1024 * 1024, kWordSize = 32;

Registers table() {
  Registers all;
  for (const uint32_t bank : {0u, kBank2}) {
    const std::string n = bank == 0 ? "1" : "2";
    const std::string copy = bank == 0 ? "" : "_";
    const auto add = [&](uint32_t reg, const std::string& name, uint32_t reset = 0) { all.push_back({bank + reg, name, reset}); };
    add(ACR, "ACR" + copy, 0x37);
    add(KEYR, "KEYR" + n);
    add(OPTKEYR, "OPTKEYR" + copy);
    add(CR, "CR" + n, 0x31);
    add(SR, "SR" + n);
    add(CCR, "CCR" + n);
    add(OPTCR, "OPTCR" + copy, kOptionLock);
    add(OPTSR_CUR, "OPTSR_CUR" + copy, 0x13C6'AAF0);
    add(OPTSR_PRG, "OPTSR_PRG" + copy, 0x13C6'AAF0);
    add(OPTCCR, "OPTCCR" + copy);
    add(PRAR_CUR, "PRAR_CUR" + n, 0xFF);
    add(PRAR_PRG, "PRAR_PRG" + n, 0xFF);
    add(SCAR_CUR, "SCAR_CUR" + n, 0xFF);
    add(SCAR_PRG, "SCAR_PRG" + n, 0xFF);
    add(WPSN_CUR, "WPSN_CUR" + n, 0xFF);
    add(WPSN_PRG, "WPSN_PRG" + n, 0xFF);
    if (bank == 0) {
      add(BOOT_CUR, "BOOT_CUR", 0x1FF0'0800);
      add(BOOT_PRG, "BOOT_PRG", 0x1FF0'0800);
      add(CRCDATA, "CRCDATA");
    }
    add(CRCCR, "CRCCR" + n);
    add(CRCSADD, "CRCSADD" + n);
    add(CRCEADD, "CRCEADD" + n);
    add(ECC_FA, "ECC_FA" + n);
  }
  return all;
}

class FlashH7 final : public Flash {
 public:
  FlashH7(Chip& chip, const PeripheralSpec& spec)
      : Flash(chip, spec, table()),
        base_(static_cast<uint32_t>(int_param(spec, "base", 0x0800'0000))),
        size_(static_cast<uint32_t>(int_param(spec, "size_kb", 2048)) * 1024),
        erase_percent_(static_cast<uint64_t>(int_param(spec, "erase_percent", 100))) {
    if (size_ == 0 || size_ % kSectorSize != 0 || size_ > 2 * kBankSize) {
      throw std::invalid_argument(name() + ": size_kb must be a multiple of 128, up to 2048");
    }
  }

  uint32_t base() const override { return base_; }
  uint32_t size() const override { return size_; }
  unsigned wait_states() const override { return bits(reg_(ACR), 0, 4); }

  void program(uint32_t address, uint32_t value, unsigned width) override {
    const unsigned n = address - base_ < kBankSize ? 0 : 1;
    Bank& bank = banks_[n];
    if ((reg_(n * kBank2 + CR) & (kLock | kProgram)) != kProgram) {
      warn_once(n * kBank2 + SR, std::format("a store to flash at 0x{:08x} without PG set, or locked: nothing is programmed", address));
      return raise(n, kSequence);
    }
    if (write_protected(address)) return raise(n, kProtected);
    const uint32_t word = address & ~(kWordSize - 1);
    if (bank.filled != 0 && word != bank.address) {
      warn_once(n * kBank2 + SR, std::format("a store to 0x{:08x} while the write buffer is for 0x{:08x}: lost", address, bank.address));
      return raise(n, kInconsistent);
    }
    bank.address = word;
    for (unsigned i = 0; i < width; ++i) {
      bank.buffer[address % kWordSize + i] = static_cast<uint8_t>(value >> 8 * i);
      bank.filled |= bit(address % kWordSize + i);
    }
    if (bank.filled == ~0u) program_word(n);
  }

 private:
  struct Bank {
    uint32_t keys = 0;        // correct keys so far
    bool locked_out = false;  // a wrong key: locked until reset
    Time busy_until = 0;
    bool finishing = false;   // EOP is due then
    uint32_t address = 0;     // of the word in the write buffer
    uint32_t filled = 0;      // its bytes that were written
    std::array<uint8_t, kWordSize> buffer{};
  };

  // The common registers show at both places.
  static uint32_t shared(uint32_t reg) {
    const uint32_t which = reg % kBank2;
    const bool common = which == ACR || which == OPTKEYR || (which >= OPTCR && which <= OPTCCR);
    return common ? which : reg;
  }

  bool in_backup_domain(uint32_t reg) const override {
    const uint32_t which = reg % kBank2;
    return which >= OPTSR_CUR && which <= BOOT_PRG;
  }

  void on_reset() override {
    banks_ = {};
    option_keys_ = 0;
  }

  void on_state(StateIo& io) override {
    for (Bank& b : banks_) io(b.keys, b.locked_out, b.busy_until, b.finishing, b.address, b.filled, b.buffer);
    io(option_keys_, programmed_with_ones_);
  }

  std::optional<Time> steady_until(uint32_t which) const override {
    const uint32_t reg = shared(which);
    const Time done = reg % kBank2 == SR ? banks_[reg / kBank2].busy_until : 0;
    return chip_.now() < done ? done : kNever;
  }

  uint32_t value(uint32_t which) const override {
    const uint32_t reg = shared(which);
    switch (reg % kBank2) {
      case KEYR: case OPTKEYR: case CCR: case OPTCCR: return 0;
      case SR: {
        const Bank& bank = banks_[reg / kBank2];
        const bool busy = chip_.now() < bank.busy_until;
        return reg_(reg) | (busy ? kBusy | kQueued : 0) | (bank.filled != 0 ? kBufferNotEmpty : 0);
      }
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t which, uint32_t value) override {
    const uint32_t reg = shared(which);
    const unsigned n = reg / kBank2;
    switch (reg % kBank2) {
      case ACR:
        reg_(ACR) = value & 0x3F;
        if (rcc() != nullptr) rcc()->check_flash_speed();
        return;
      case KEYR: return unlock(n, value);
      case OPTKEYR: return unlock_options(value);
      case CR: return write_control(n, value);
      case CCR:
        reg_(n * kBank2 + SR) &= ~(value & kEvents);
        return update_interrupt();
      case OPTCR: return write_option_control(value);
      case OPTSR_PRG: case PRAR_PRG: case SCAR_PRG: case WPSN_PRG: case BOOT_PRG:
        if ((reg_(OPTCR) & kOptionLock) != 0) return warn_once(reg | 1, "option bytes are written while locked: ignored");
        reg_(reg) = value;
        return;
      case CRCCR: case CRCSADD: case CRCEADD: reg_(reg) = value; return;
      default: return;  // read only
    }
  }

  // ── Locks ───────────────────────────────────────────────────────────

  void unlock(unsigned n, uint32_t key) {
    Bank& bank = banks_[n];
    if (bank.locked_out || key != (bank.keys == 0 ? kKey1 : kKey2)) {
      warn_once(n * kBank2 + KEYR, std::format("a wrong key: FLASH_CR{} stays locked until the next reset", n + 1));
      bank.locked_out = true;
      return;
    }
    if (++bank.keys == 2) {
      bank.keys = 0;
      reg_(n * kBank2 + CR) &= ~kLock;
    }
  }

  void unlock_options(uint32_t key) {
    if (key != (option_keys_ == 0 ? kOptionKey1 : kOptionKey2)) {
      warn_once(OPTKEYR, "a wrong key: FLASH_OPTCR stays locked");
      option_keys_ = 0;
      return;
    }
    if (++option_keys_ == 2) {
      option_keys_ = 0;
      reg_(OPTCR) &= ~kOptionLock;
    }
  }

  // ── Erasing and programming ─────────────────────────────────────────

  void write_control(unsigned n, uint32_t value) {
    uint32_t& control = reg_(n * kBank2 + CR);
    if ((control & kLock) != 0) {
      // Only the interrupt enables can be changed, and LOCK set again.
      if (((value ^ control) & 0xFFFF & ~kLock) != 0) warn_once(n * kBank2 + CR, register_name(n * kBank2 + CR) + " is written while it is locked: ignored");
      control = (control & 0xFFFF) | (value & kEvents);
      return update_interrupt();
    }
    if ((value & kCrcOn) != 0) return unsupported("the flash's CRC unit (CR.CRC_EN)");
    control = value & ~(kStart | kForceWrite);
    if ((value & kForceWrite) != 0 && banks_[n].filled != 0) program_word(n);
    if ((value & kStart) != 0) start_erase(n, value);
    update_interrupt();
  }

  void start_erase(unsigned n, uint32_t control) {
    if ((control & (kSectorErase | kBankErase)) == 0) return raise(n, kSequence);
    const uint32_t start = base_ + n * kBankSize;
    if ((control & kBankErase) != 0) return erase_bank(n);
    const uint32_t address = start + bits(control, 8, 3) * kSectorSize;
    if (address - base_ >= size_) {
      warn_once(n * kBank2 + CR, std::format("erases sector {} of bank {}, which this chip doesn't have", bits(control, 8, 3), n + 1));
      return raise(n, kSequence);
    }
    if (write_protected(address)) return raise(n, kProtected);
    if (!erase(address, kSectorSize)) return raise(n, kOperationError);
    begin(n, erase_time());
  }

  void erase_bank(unsigned n) {
    const uint32_t offset = n * kBankSize;
    if (offset >= size_) return raise(n, kSequence);
    if (bits(reg_(n * kBank2 + WPSN_CUR), 0, 8) != 0xFF) return raise(n, kProtected);
    const uint32_t size = std::min(kBankSize, size_ - offset);
    if (!erase(base_ + offset, size)) return raise(n, kOperationError);
    begin(n, erase_time() * (size / kSectorSize));
  }

  // Typical times of the datasheet for each parallelism (PSIZE).
  Time erase_time() const {
    static constexpr std::array<uint64_t, 4> kMilliseconds{2000, 1800, 1100, 1000};
    return milliseconds(kMilliseconds[bits(reg_(CR), 4, 2)]) * erase_percent_ / 100;
  }

  void program_word(unsigned n) {
    static constexpr std::array<uint64_t, 4> kMicroseconds{290, 180, 130, 100};
    Bank& bank = banks_[n];
    std::array<uint8_t, kWordSize> cells{};
    const bool there = chip_.dma_read(bank.address, cells);
    if (there && is_programmed(bank.address, cells)) {
      warn_once(n * kBank2 + ECC_FA, std::format("the flash word at 0x{:08x} is programmed again without an erase: its ECC would be "
                                                 "wrong, and reading it a bus fault", bank.address));
    }
    for (unsigned i = 0; i < kWordSize; ++i) {
      if ((bank.filled & bit(i)) != 0) cells[i] &= bank.buffer[i];
    }
    bank.filled = 0;
    if (!program_with_ecc(bank.address, cells)) return raise(n, kOperationError);
    begin(n, microseconds(kMicroseconds[bits(reg_(n * kBank2 + CR), 4, 2)]));
  }

  bool write_protected(uint32_t address) const {
    const uint32_t offset = address - base_;
    return (reg_(offset / kBankSize * kBank2 + WPSN_CUR) >> (offset % kBankSize / kSectorSize) & 1) == 0;
  }

  // An operation takes `duration`, after the one that is running.
  void begin(unsigned n, Time duration) {
    Bank& bank = banks_[n];
    bank.busy_until = end_of(duration, bank.busy_until);
    bank.finishing = true;
    schedule_next();
  }

  void schedule_next() {
    Time next = kNever;
    for (const Bank& bank : banks_) {
      if (bank.finishing) next = std::min(next, bank.busy_until);
    }
    chip_.schedule(*this, next);
  }

  void on_time() override {
    for (unsigned n = 0; n < banks_.size(); ++n) {
      Bank& bank = banks_[n];
      if (!bank.finishing || bank.busy_until > chip_.now()) continue;
      bank.finishing = false;
      reg_(n * kBank2 + SR) |= kDone;
    }
    schedule_next();
    update_interrupt();
  }

  void raise(unsigned n, uint32_t flag) {
    reg_(n * kBank2 + SR) |= flag;
    update_interrupt();
  }

  void update_interrupt() {
    const uint32_t pending = (reg_(SR) & reg_(CR)) | (reg_(kBank2 + SR) & reg_(kBank2 + CR));
    set_irq(0, (pending & kEvents) != 0);
  }

  // ── Option bytes ────────────────────────────────────────────────────

  void write_option_control(uint32_t value) {
    if ((reg_(OPTCR) & kOptionLock) != 0) return warn_once(OPTCR, "OPTCR is written while it is locked: ignored");
    reg_(OPTCR) = value & (kOptionLock | bit(30));
    if ((value & kMassErase) != 0) {
      for (unsigned n = 0; n < banks_.size(); ++n) erase_bank(n);
    }
    if ((value & kOptionStart) == 0) return;
    static constexpr uint32_t kCurrent[] = {OPTSR_CUR, PRAR_CUR, SCAR_CUR, WPSN_CUR, BOOT_CUR,
                                            kBank2 + PRAR_CUR, kBank2 + SCAR_CUR, kBank2 + WPSN_CUR};
    for (const uint32_t reg : kCurrent) {
      const bool harmless = reg % kBank2 == WPSN_CUR || reg == BOOT_CUR;
      if (reg_(reg) != reg_(reg + 4) && !harmless) {
        return unsupported(std::format("changing the option bytes in {}", register_name(reg)));
      }
      reg_(reg) = reg_(reg + 4);
    }
  }

  const uint32_t base_, size_;
  const uint64_t erase_percent_;
  std::array<Bank, 2> banks_{};
  uint32_t option_keys_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_flash_h7(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<FlashH7>(chip, spec); }

}  // namespace costar::target::stm32
