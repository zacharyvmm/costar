// The embedded flash's controller of the L4, G0, G4 and WB (RM0351 ch. 3, RM0444 ch. 3,
// RM0440 ch. 3, RM0434 ch. 3): double words are programmed, pages erased, with the
// datasheets' typical times.
//
// Firmware programs flash with two stores of a word, which reach this through the
// board's `stm32-flash-array`.  A chip stalls code that runs from the same bank during
// an operation; here the code runs on, and BSY tells the time.  Fast programming
// (FSTPG) has the time of the ordinary one.
//
// The option bytes act once they are loaded: OPTSTRT programs what the registers have, and
// OBL_LAUNCH or a wake-up from standby or shutdown loads that.  The banks and pages, the
// write protection and the busy flags all go by the Geometry that the loaded ones give.
// SRAM2_RST has a system reset erase memory.  Write protection by areas is checked; read
// protection (RDP), secure areas and where the chip boots from (nBOOT0, nBOOT1) aren't.  A
// power cycle of the whole machine brings the board's option bytes back, and forgets which
// double words were programmed with ones only.
//
// Unsupported: code protection (PCROP), exchanged banks (BFB2, nSWAP_BANK) and watchdogs
// that the option bytes start.
//
// Board: `irqs` = the interrupt.  Parameters:
//   size_kb, page_kb   the flash's size (1024) and its pages' (2; a G4's with DBANK set)
//   banks              1, or 2 for a chip that has two: whether they are used as two may be
//                      an option byte's to say
//   bank_bit           where CR.BKER is (11; on the G0B1 13)
//   reset_erases       memory that SRAM2_RST is about, as base:bytes, "0x10000000:0x8000"
//   program_us         time to program a double word (82)
//   erase_us           ... and to erase a page, or a bank (22000)
//   layout             "wb" for its second core's registers, "g0", "g4" for SECR and SEC1R
//   reset_ACR, reset_OPTR
#include <algorithm>
#include <array>
#include <format>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  ACR = 0x00, PDKEYR = 0x04, KEYR = 0x08, OPTKEYR = 0x0C, SR = 0x10, CR = 0x14, ECCR = 0x18, OPTR = 0x20, PCROP1SR = 0x24,
  PCROP1ER = 0x28, WRP1AR = 0x2C, WRP1BR = 0x30, PCROP2SR = 0x44, PCROP2ER = 0x48, WRP2AR = 0x4C, WRP2BR = 0x50,
  C2ACR = 0x5C, C2SR = 0x60, C2CR = 0x64,
};

constexpr uint32_t kFlashBase = 0x0800'0000;
constexpr uint32_t kKey1 = 0x4567'0123, kKey2 = 0xCDEF'89AB, kOptionKey1 = 0x0819'2A3B, kOptionKey2 = 0x4C5D'6E7F;
// SR
constexpr uint32_t kDone = bit(0), kOperationError = bit(1), kProgramError = bit(3), kProtected = bit(4), kAlignment = bit(5),
                   kSize = bit(6), kSequence = bit(7), kBusy = bit(16), kBusy2 = bit(17), kConfigBusy = bit(18);
constexpr uint32_t kErrors = 0xC3FA;
// CR
constexpr uint32_t kProgram = bit(0), kPageErase = bit(1), kMassErase = bit(2), kMassErase2 = bit(15), kStart = bit(16),
                   kOptionStart = bit(17), kFast = bit(18), kDoneIe = bit(24), kErrorIe = bit(25), kLoadOptions = bit(27),
                   kOptionLock = bit(30), kLock = bit(31);

// OPTR.  Those of the G0 that it has elsewhere: kG0...
constexpr uint32_t kNoResetAtStop = bit(12), kNoResetAtStandby = bit(13), kNoResetAtShutdown = bit(14), kSoftwareIwdg = bit(16),
                   kIwdgInStop = bit(17), kIwdgInStandby = bit(18), kSoftwareWwdg = bit(19), kBootBank2 = bit(20),
                   kG0NoSwap = bit(20), kKeepSram2 = bit(25) /* not G0 */, kTwoBanks = bit(21) /* L4: DUALBANK, G0: DUAL_BANK */, kG4TwoBanks = bit(22) /* DBANK */;

enum class Layout { L4, G0, G4, Wb };

Layout layout_of(const PeripheralSpec& spec) {
  const std::string text = text_param(spec, "layout", "");
  return text == "g0" ? Layout::G0 : text == "g4" ? Layout::G4 : text == "wb" ? Layout::Wb : Layout::L4;
}

// As ST delivers the chips.
uint32_t delivered_options(Layout layout) {
  return layout == Layout::G0 ? 0xFFFF'FEAA : layout == Layout::Wb ? 0x3DFF'F1AA : 0xFFEF'F8AA;
}

// How the flash is divided, which an erase, the write protection and the busy flags go by.
struct Geometry {
  uint32_t page_size;
  uint32_t banks;
  uint32_t pages;  // of each bank
  uint32_t second_bank = 0;  // where it is, from the flash's start
  // An erase of everything takes both MER1 and MER2, and WRP2xR has two more areas of the only bank.
  bool banks_joined = false;
  bool two_busy_flags = false;

  uint32_t bank_size() const { return page_size * pages; }
  uint32_t start_of(uint32_t bank) const { return bank == 0 ? 0 : second_bank; }
};

// Where a double word is.
struct Place {
  uint32_t bank, page;
};
std::optional<Place> place(const Geometry& now, uint32_t offset) {
  for (uint32_t bank = 0; bank < now.banks; ++bank) {
    const uint32_t in_bank = offset - now.start_of(bank);
    if (offset >= now.start_of(bank) && in_bank < now.bank_size()) return Place{.bank = bank, .page = in_bank / now.page_size};
  }
  return std::nullopt;
}

// CR.PNB counts the pages of the bank that BKER chooses, and firmware may write more above it
// (Zephyr's G0B1 driver has the bank in there too).
unsigned page_number_bits(Layout layout, const Geometry& chip) {
  switch (layout) {
    case Layout::G0: return 7;  // RM0444, 3.7.5
    case Layout::Wb: return 8;  // RM0434, 3.10.6
    case Layout::L4: return chip.banks == 2 || chip.pages > 128 ? 8 : 7;  // RM0351, 3.7.6; RM0394, 3.7.5
    case Layout::G4: return chip.banks == 2 ? 7 : chip.pages > 64 ? 8 : 6;  // RM0440, 3.7.6, 4.7.6 and 5.7.5
  }
  return 8;
}

// `chip`: with its banks used as those that they are.
Geometry geometry(Layout layout, const Geometry& chip, uint32_t options) {
  const uint32_t size = chip.banks * chip.bank_size();
  Geometry now = chip;
  if (chip.banks == 1) return now;
  switch (layout) {
    case Layout::L4:  // RM0351, tables 8 to 10: 1 MB always has two banks
      if (size < 1024 * 1024 && (options & kTwoBanks) == 0) now = {.page_size = chip.page_size, .banks = 1, .pages = size / chip.page_size};
      break;
    case Layout::G4:  // RM0440, tables 7 and 8
      if ((options & kG4TwoBanks) == 0) now = {.page_size = 2 * chip.page_size, .banks = 1, .pages = chip.pages, .banks_joined = true};
      break;
    case Layout::G0:
      // RM0444, table 12: 512 KB always have two banks; and DUAL_BANK "has no effect on the erase and
      // write protection (WRP) operations", so that it leaves only the question which flag is busy.
      now.two_busy_flags = size > 256 * 1024 || (options & kTwoBanks) != 0;
      break;
    case Layout::Wb: break;
  }
  return now;
}

Registers table(const PeripheralSpec& spec) {
  const Layout layout = layout_of(spec);
  Registers all = {{ACR, "ACR", static_cast<uint32_t>(int_param(spec, "reset_ACR", 0x600))}, {KEYR, "KEYR"}, {OPTKEYR, "OPTKEYR"},
                   {SR, "SR", 0, ~0u}, {CR, "CR", kLock | kOptionLock}, {ECCR, "ECCR"},
                   {OPTR, "OPTR", static_cast<uint32_t>(int_param(spec, "reset_OPTR", delivered_options(layout)))}};
  const auto protection = [&](uint32_t first, uint32_t last, const char* begins, const char* ends) {
    all.push_back({first, begins, 0xFFFF});
    all.push_back({last, ends});
  };
  const bool two = int_param(spec, "banks", 1) == 2;
  if (layout == Layout::G0 || layout == Layout::Wb) {
    protection(PCROP1SR, PCROP1ER, "PCROP1ASR", "PCROP1AER");
    protection(0x34, 0x38, "PCROP1BSR", "PCROP1BER");
  } else {
    all.push_back({PDKEYR, "PDKEYR"});
    protection(PCROP1SR, PCROP1ER, "PCROP1SR", "PCROP1ER");
    if (two) protection(PCROP2SR, PCROP2ER, "PCROP2SR", "PCROP2ER");
  }
  all.push_back({WRP1AR, "WRP1AR", 0xFF});
  all.push_back({WRP1BR, "WRP1BR", 0xFF});
  if (two) {
    all.push_back({WRP2AR, "WRP2AR", 0xFF});
    all.push_back({WRP2BR, "WRP2BR", 0xFF});
  }
  if (layout == Layout::G0) {
    all.push_back({0x80, "SECR"});
    if (two) {
      all.push_back({0x1C, "ECC2R"});
      protection(PCROP2SR, PCROP2ER, "PCROP2ASR", "PCROP2AER");
      protection(0x54, 0x58, "PCROP2BSR", "PCROP2BER");
    }
  }
  if (layout == Layout::G4) {
    all.push_back({0x70, "SEC1R", 0xFF00});
    if (two) all.push_back({0x74, "SEC2R", 0xFF00});
  }
  if (layout == Layout::Wb) {
    all.insert(all.end(), {{0x3C, "IPCCBR"}, {C2ACR, "C2ACR", 0x600}, {C2SR, "C2SR"}, {C2CR, "C2CR"}, {0x80, "SFR"}, {0x84, "SRRVR"}});
  }
  return all;
}

class FlashL4 final : public Flash {
 public:
  FlashL4(Chip& chip, const PeripheralSpec& spec)
      : Flash(chip, spec, table(spec)),
        layout_(layout_of(spec)),
        size_(static_cast<uint32_t>(int_param(spec, "size_kb", 1024)) * 1024),
        chip_geometry_(whole_chip(spec)),
        bank_bit_(static_cast<unsigned>(int_param(spec, "bank_bit", 11))),
        page_bits_(page_number_bits(layout_, chip_geometry_)),
        reset_erases_(memory_ranges(spec, "reset_erases")),
        program_time_(microseconds(static_cast<uint64_t>(int_param(spec, "program_us", 82)))),
        erase_time_(microseconds(static_cast<uint64_t>(int_param(spec, "erase_us", 22'000)))) {
    for (const Register& r : registers()) {
      const bool is_cpu2s = r.offset == C2ACR || r.offset == C2SR || r.offset == C2CR;
      if (r.offset >= OPTR && !is_cpu2s) options_.push_back({.reg = r.offset});
    }
  }

  uint32_t base() const override { return kFlashBase; }
  uint32_t size() const override { return size_; }
  unsigned wait_states() const override { return bits(reg_(ACR), 0, 4); }
  LowPowerOptions low_power() const override {
    const uint32_t options = loaded(OPTR);
    const unsigned up = layout_ == Layout::G0 ? 1 : 0;  // the G0 has the first three a bit higher
    return {.stop = (options & kNoResetAtStop << up) != 0,
            .standby = (options & kNoResetAtStandby << up) != 0,
            .shutdown = (options & kNoResetAtShutdown << up) != 0,
            .watchdog_in_stop = (options & kIwdgInStop) != 0,
            .watchdog_in_standby = (options & kIwdgInStandby) != 0};
  }
  void lose_power() override {
    lost_power_ = true;
    reset();
    lost_power_ = true;  // for the reset that brings the chip back
  }

  void program(uint32_t address, uint32_t value, unsigned width) override {
    if ((reg_(CR) & kLock) != 0 || (reg_(CR) & (kProgram | kFast)) == 0) {
      warn_once(SR | 1, std::format("a store to flash at 0x{:08x} without PG set, or locked: nothing is programmed", address));
      return fail(kSequence);
    }
    if ((reg_(SR) & kErrors) != 0 || !selects_one_operation()) return fail(kSequence);
    if (width != 4) return fail(kSize);
    if (!first_word_) {
      if (address % 8 != 0) return fail(kAlignment);
      first_word_ = value;
      first_address_ = address;
      return;
    }
    const uint32_t first = *std::exchange(first_word_, std::nullopt);
    if (address != first_address_ + 4) return fail(kAlignment);
    program_double_word(first_address_, uint64_t{value} << 32 | first);
  }

 private:
  // An option register: what it shows is what firmware wrote last, or on the G0 and WB what is loaded.
  struct Option {
    uint32_t reg;
    uint32_t written = 0;  // OPTSTRT programs this
    uint32_t stored = 0;   // in the option bytes themselves
    uint32_t loaded = 0;   // the chip goes by this
  };

  static Geometry whole_chip(const PeripheralSpec& spec) {
    const auto size = static_cast<uint32_t>(int_param(spec, "size_kb", 1024)) * 1024;
    const auto page_size = static_cast<uint32_t>(int_param(spec, "page_kb", 2)) * 1024;
    const auto banks = static_cast<uint32_t>(int_param(spec, "banks", 1));
    if (banks != 1 && banks != 2) throw std::invalid_argument(spec.name + ": banks must be 1 or 2");
    if (page_size == 0 || size == 0 || size % (page_size * banks) != 0) throw std::invalid_argument(spec.name + ": size_kb must be whole pages, in each bank");
    // The second bank of a G4 is where that of 512 KB is, with a gap before it if there is less (RM0440, table 7).
    const uint32_t second_bank = layout_of(spec) == Layout::G4 ? 256 * 1024 : size / 2;
    return {.page_size = page_size, .banks = banks, .pages = size / banks / page_size, .second_bank = banks == 2 ? second_bank : 0};
  }

  void program_double_word(uint32_t address, uint64_t value) {
    const Geometry now = geometry();
    const std::optional<Place> where = place(now, address - kFlashBase);
    std::array<uint8_t, 8> cells{};
    if (!where || !chip_.dma_read(address, cells)) {
      warn_once(CR | 5 << 8, std::format("a store to flash at 0x{:08x}, where neither bank is: nothing is programmed", address));
      return fail(kProgramError);
    }
    if (write_protected(now, where->bank, where->page, where->page)) return fail(kProtected);
    if (is_programmed(address, cells) && value != 0) return fail(kProgramError);
    for (unsigned i = 0; i < 8; ++i) cells[i] = static_cast<uint8_t>(value >> 8 * i);
    if (!program_with_ecc(address, cells)) return fail(kProgramError);
    begin(program_time_, busy_flag(now, where->bank));
  }

  // ── Option bytes ────────────────────────────────────────────────────

  Geometry geometry() const { return stm32::geometry(layout_, chip_geometry_, loaded(OPTR)); }

  const Option* option(uint32_t reg) const {
    const auto found = std::ranges::find(options_, reg, &Option::reg);
    return found == options_.end() ? nullptr : &*found;
  }
  uint32_t loaded(uint32_t reg) const { return option(reg)->loaded; }

  // After a reset: the registers show what is loaded.
  void load_options() {
    // Standby and shutdown end with a power reset, not a system reset (RM0351, 6.1).
    const bool power_reset = std::exchange(lost_power_, false) || power_on();
    const bool loads = std::exchange(loads_options_, false) || power_reset;
    for (Option& o : options_) {
      if (power_on()) o.stored = reg_(o.reg);  // as the board has them
      if (loads) o.loaded = o.stored;
      o.written = o.loaded;
    }
    if (loads) check_options();
    if (!power_reset && layout_ != Layout::G0 && (loaded(OPTR) & kKeepSram2) == 0) erase_sram2();
  }

  void erase_sram2() {
    if (reset_erases_.empty()) return unsupported("SRAM2_RST: the board doesn't say what a reset erases (reset_erases)");
    for (const MemoryRange& memory : reset_erases_) {
      if (!fill(chip_, memory, 0)) return unsupported("SRAM2_RST: reset_erases names memory that the board lacks");
    }
  }

  void check_options() {
    const uint32_t options = loaded(OPTR);
    const bool two = chip_geometry_.banks == 2;
    const bool swapped = layout_ == Layout::G0 ? (options & kG0NoSwap) == 0 && geometry().two_busy_flags : (options & kBootBank2) != 0;
    if (two && swapped) unsupported("option bytes that exchange the banks (BFB2, nSWAP_BANK)");
    if ((options & kSoftwareIwdg) == 0 || (options & kSoftwareWwdg) == 0) unsupported("a watchdog that the option bytes start (IWDG_SW, WWDG_SW)");
  }

  void program_options() {
    if (check_code_protection()) return;
    for (Option& o : options_) o.stored = o.written;
    begin(erase_time_, kBusy);
  }

  void on_reset() override {
    keys_ = option_keys_ = 0;
    locked_out_ = false;
    first_word_.reset();
    first_address_ = 0;
    busy_until_ = 0;
    busy_flags_ = 0;
    load_options();
  }
  void on_state(StateIo& io) override {
    io(keys_, option_keys_, locked_out_, first_word_, first_address_, busy_until_, busy_flags_, loads_options_, lost_power_, programmed_with_ones_);
    for (Option& o : options_) io(o.written, o.stored, o.loaded);
  }

  bool busy() const { return chip_.now() < busy_until_; }

  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == SR && chip_.now() < busy_until_ ? busy_until_ : kNever;
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == KEYR || reg == OPTKEYR || reg == PDKEYR) return 0;
    if (reg == SR) {
      const bool has_config_busy = layout_ == Layout::G0 || layout_ == Layout::Wb;
      return reg_(SR) | (busy() ? busy_flags_ : 0) | (has_config_busy && (busy() || first_word_) ? kConfigBusy : 0);
    }
    if (const Option* o = option(reg)) return layout_ == Layout::G0 || layout_ == Layout::Wb ? o->loaded : o->written;
    return reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case ACR:
        reg_(ACR) = value & ~0x1800u;  // the cache resets clear themselves
        if (rcc() != nullptr) rcc()->check_flash_speed();
        return;
      case KEYR: return unlock(value);
      case OPTKEYR: return unlock_options(value);
      case PDKEYR: return;
      case SR:
        reg_(SR) &= ~(value & (kErrors | kDone));
        return update_interrupt();
      case CR: return write_control(value);
      case ECCR: reg_(reg) = value & bit(24); return;
      default: break;
    }
    if (reg >= OPTR && (reg_(CR) & kOptionLock) != 0) {
      return warn_once(reg | 1, register_name(reg) + " is written while the option bytes are locked: ignored");
    }
    const auto written = std::ranges::find(options_, reg, &Option::reg);
    if (written != options_.end()) written->written = value; else reg_(reg) = value;
  }

  // Refuses it.  An area reaches from its start to its end, both included: with the start
  // behind the end it is empty.
  bool check_code_protection() {
    for (const Register& r : registers()) {
      const bool is_start = r.name.starts_with("PCROP") && r.name.ends_with("SR");
      if (is_start && bits(option(r.offset)->written, 0, 16) <= bits(option(r.offset + 4)->written, 0, 16)) {
        unsupported(std::format("code protection (PCROP, by {})", r.name));
        return true;
      }
    }
    return false;
  }

  // ── Locks ───────────────────────────────────────────────────────────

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

  void unlock_options(uint32_t key) {
    if ((reg_(CR) & kLock) != 0) return warn_once(OPTKEYR | 2, "a key for the option bytes while CR itself is locked: ignored");
    if (key != (option_keys_ == 0 ? kOptionKey1 : kOptionKey2)) {
      warn_once(OPTKEYR | 1, "a wrong key: the option bytes stay locked");
      option_keys_ = 0;
      return;
    }
    if (++option_keys_ == 2) {
      option_keys_ = 0;
      reg_(CR) &= ~kOptionLock;
    }
  }

  // ── Erasing ─────────────────────────────────────────────────────────

  void write_control(uint32_t value) {
    if ((reg_(CR) & kLock) != 0) return warn_once(CR | 1, "CR is written while it is locked: ignored");
    if (busy() && (value & (kStart | kOptionStart)) != 0) return warn_once(CR | 2, "an operation is started during another (SR.BSY): ignored");
    if ((reg_(CR) & kOptionLock) != 0 && (value & (kOptionStart | kLoadOptions)) != 0) {
      warn_once(CR | 4 << 8, "OPTSTRT or OBL_LAUNCH is written while the option bytes are locked: ignored");
      value &= ~(kOptionStart | kLoadOptions);
    }
    if ((value & kLoadOptions) != 0) {
      loads_options_ = true;
      return reset_to_load_options();
    }
    const uint32_t still_locked = reg_(CR) & kOptionLock;  // only OPTKEYR unlocks
    reg_(CR) = (value & ~(kStart | kOptionStart)) | still_locked;
    if ((value & kLock) != 0) reg_(CR) |= kOptionLock;
    if ((value & kProgram) == 0) first_word_.reset();
    if ((value & kStart) != 0) start_erase();
    if ((value & kOptionStart) != 0) program_options();
    update_interrupt();
  }

  // Of programming, erasing pages and erasing banks.
  bool selects_one_operation() const {
    const auto selects = [this](uint32_t operation) { return (reg_(CR) & operation) != 0 ? 1 : 0; };
    return selects(kProgram | kFast) + selects(kPageErase) + selects(kMassErase | kMassErase2) == 1;
  }

  void start_erase() {
    const uint32_t control = reg_(CR);
    const uint32_t mass = control & (kMassErase | kMassErase2);
    const Geometry now = geometry();
    if ((reg_(SR) & kErrors) != 0 || !selects_one_operation()) return fail(kSequence);
    if (mass != 0) return erase_banks(now, mass);
    const bool second = chip_geometry_.banks == 2 && (control & bit(bank_bit_)) != 0;
    const uint32_t page = bits(control, 3, page_bits_);
    if (page >= now.pages || (second && now.banks == 1)) {
      warn_once(CR | 3, std::format("erases page {}{}, which this chip doesn't have", page, second ? " of bank 2" : ""));
      return fail(kOperationError);
    }
    const uint32_t bank = second ? 1 : 0;
    if (write_protected(now, bank, page, page)) return fail(kProtected);
    if (!erase(kFlashBase + now.start_of(bank) + page * now.page_size, now.page_size)) return fail(kOperationError);
    begin(erase_time_, busy_flag(now, bank));
  }

  void erase_banks(const Geometry& now, uint32_t mass) {
    if (now.banks_joined && mass != (kMassErase | kMassErase2)) return fail(kSequence);
    const bool first = (mass & kMassErase) != 0, second = (mass & kMassErase2) != 0 && now.banks == 2;
    if (!first && !second) {
      warn_once(CR | 6 << 8, "erases bank 2 (MER2), which this chip doesn't have, or not now");
      return fail(kSequence);
    }
    // One protected page keeps both banks as they are.
    const auto is_protected = [&](uint32_t bank) { return write_protected(now, bank, 0, now.pages - 1); };
    if ((first && is_protected(0)) || (second && is_protected(1))) return fail(kProtected);
    if (first && !erase(kFlashBase, now.bank_size())) return fail(kOperationError);
    if (second && !erase(kFlashBase + now.second_bank, now.bank_size())) return fail(kOperationError);
    begin(erase_time_, (first ? busy_flag(now, 0) : 0) | (second ? busy_flag(now, 1) : 0));
  }

  // Whether an area of write protection has any of these pages of a bank.  Areas reach from
  // their start to their end, both included.
  bool write_protected(const Geometry& now, uint32_t bank, uint32_t first, uint32_t last) const {
    const unsigned width = layout_ == Layout::L4 ? 8 : page_bits_;
    const auto protects = [&](uint32_t reg) {
      const uint32_t start = bits(loaded(reg), 0, width), end = bits(loaded(reg), 16, width);
      return start <= end && start <= last && first <= end;
    };
    const bool by_first = protects(WRP1AR) || protects(WRP1BR);
    const bool by_second = chip_geometry_.banks == 2 && (protects(WRP2AR) || protects(WRP2BR));
    if (now.banks_joined) return by_first || by_second;
    return bank == 0 ? by_first : by_second;
  }

  // ── Time ────────────────────────────────────────────────────────────

  // An operation starts when the one before it is over: a chip makes the store wait.
  void begin(Time duration, uint32_t busy_flags) {
    busy_flags_ = busy_flags;
    busy_until_ = end_of(duration, busy_until_);
    chip_.schedule(*this, busy_until_);
  }

  static uint32_t busy_flag(const Geometry& now, uint32_t bank) { return now.two_busy_flags && bank == 1 ? kBusy2 : kBusy; }

  void on_time() override {
    if ((reg_(CR) & kDoneIe) != 0) reg_(SR) |= kDone;
    update_interrupt();
  }

  void fail(uint32_t flag) {
    first_word_.reset();
    reg_(SR) |= flag;
    update_interrupt();
  }

  void update_interrupt() {
    const uint32_t status = reg_(SR), control = reg_(CR);
    set_irq(0, ((status & kDone) != 0 && (control & kDoneIe) != 0) || ((status & kErrors) != 0 && (control & kErrorIe) != 0));
  }

  const Layout layout_;
  const uint32_t size_;
  const Geometry chip_geometry_;
  const unsigned bank_bit_, page_bits_;
  const std::vector<MemoryRange> reset_erases_;
  const Time program_time_, erase_time_;

  uint32_t keys_ = 0;  // correct keys so far
  uint32_t option_keys_ = 0;
  bool locked_out_ = false;  // a wrong key: locked until reset
  std::optional<uint32_t> first_word_;
  uint32_t first_address_ = 0;
  Time busy_until_ = 0;
  uint32_t busy_flags_ = 0;  // of SR, until then
  std::vector<Option> options_;
  bool loads_options_ = false;  // at the next reset
  bool lost_power_ = false;     // the next reset comes with a loss of power: standby, shutdown
};

}  // namespace

std::unique_ptr<Peripheral> make_flash_l4(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<FlashL4>(chip, spec); }

}  // namespace costar::target::stm32
