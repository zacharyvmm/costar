#include "costar/target/stm32/flash.hpp"

#include <algorithm>
#include <array>
#include <format>
#include <stdexcept>

#include "costar/target/stm32/rcc.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t { ACR = 0x00, KEYR = 0x04, OPTKEYR = 0x08, SR = 0x0C, CR = 0x10, OPTCR = 0x14, OPTCR1 = 0x18 };

constexpr uint32_t kKey1 = 0x4567'0123, kKey2 = 0xCDEF'89AB, kOptionKey1 = 0x0819'2A3B, kOptionKey2 = 0x4C5D'6E7F;
// SR
constexpr uint32_t kDone = bit(0), kOperationError = bit(1), kProtected = bit(4), kAlignment = bit(5),
                   kParallelism = bit(6), kSequence = bit(7), kBusy = bit(16);
constexpr uint32_t kErrors = kOperationError | kProtected | kAlignment | kParallelism | kSequence | bit(8);
// CR
constexpr uint32_t kProgram = bit(0), kSectorErase = bit(1), kMassErase = bit(2), kMassErase2 = bit(15),
                   kStart = bit(16), kDoneInterrupt = bit(24), kErrorInterrupt = bit(25), kLock = bit(31);
// OPTCR
constexpr uint32_t kOptionLock = bit(0), kOptionStart = bit(1), kSoftwareWatchdog = bit(5);
constexpr uint32_t kOtherModes = bit(4) | bit(30) | bit(31);  // BFB2, DB1M, SPRMOD: reserved where a chip lacks them

constexpr uint32_t kKiB = 1024;

Registers table(const PeripheralSpec& spec) {
  Registers all = {{ACR, "ACR"}, {KEYR, "KEYR"}, {OPTKEYR, "OPTKEYR"}, {SR, "SR", 0, 0xFFFF'FFFF},
                   {CR, "CR", 0x8000'0000},
                   {OPTCR, "OPTCR", static_cast<uint32_t>(int_param(spec, "reset_OPTCR", 0x0FFF'AAED))}};
  if (int_param(spec, "size_kb", 1024) > 1024) all.push_back({OPTCR1, "OPTCR1", 0x0FFF'0000});
  return all;
}

}  // namespace

Flash::Flash(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec, table(spec)),
      base_(static_cast<uint32_t>(int_param(spec, "base", 0x0800'0000))),
      size_(static_cast<uint32_t>(int_param(spec, "size_kb", 1024)) * kKiB),
      program_time_(microseconds(static_cast<uint64_t>(int_param(spec, "program_us", 16)))),
      erase_percent_(static_cast<uint64_t>(int_param(spec, "erase_percent", 100))) {
  // A bank is 4 sectors of 16 KB, one of 64 KB, then 128 KB each.  The second
  // bank's numbers start at 16.
  uint32_t offset = 0;
  while (offset < size_) {
    const uint32_t in_bank = offset % (1024 * kKiB);
    const uint32_t sector_size = in_bank < 64 * kKiB ? 16 * kKiB : in_bank < 128 * kKiB ? 64 * kKiB : 128 * kKiB;
    const uint32_t bank_start = offset / (1024 * kKiB) * 16;
    const uint32_t index = in_bank < 64 * kKiB ? in_bank / (16 * kKiB) : in_bank < 128 * kKiB ? 4 : 4 + in_bank / (128 * kKiB);
    sectors_.push_back({bank_start + index, base_ + offset, sector_size});
    offset += sector_size;
  }
  if (offset != size_) throw std::invalid_argument(name() + ": size_kb does not end at a sector's end");
}

unsigned Flash::wait_states() const { return bits(reg_(ACR), 0, 4); }

// Option bytes are flash too: a reset leaves them, apart from their lock.
bool Flash::in_backup_domain(uint32_t reg) const { return reg == OPTCR || reg == OPTCR1; }

void Flash::on_reset() {
  keys_ = option_keys_ = 0;
  locked_out_ = false;
  busy_until_ = 0;
  reg_(OPTCR) = (reg_(OPTCR) & ~kOptionStart) | kOptionLock;
}

uint32_t Flash::value(uint32_t reg) const {
  if (reg == KEYR || reg == OPTKEYR) return 0;
  if (reg == SR && chip_.now() < busy_until_) return reg_(SR) | kBusy;
  return reg_(reg);
}

void Flash::on_write(uint32_t reg, uint32_t value) {
  switch (reg) {
    case ACR:
      reg_(ACR) = value & ~0x1800u;  // the cache resets clear themselves
      if (rcc() != nullptr) rcc()->check_flash_speed();
      return;
    case KEYR: return unlock(value);
    case OPTKEYR: return unlock_options(value);
    case SR:
      reg_(SR) &= ~(value & (kErrors | kDone));
      return update_interrupt();
    case CR: return write_control(value);
    default: return write_options(reg, value);
  }
}

// ── Locks ─────────────────────────────────────────────────────────────

void Flash::unlock(uint32_t key) {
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

void Flash::unlock_options(uint32_t key) {
  if (key != (option_keys_ == 0 ? kOptionKey1 : kOptionKey2)) {
    warn_once(OPTKEYR | 1, "a wrong key: FLASH_OPTCR stays locked");
    option_keys_ = 0;
    return;
  }
  if (++option_keys_ == 2) {
    option_keys_ = 0;
    reg_(OPTCR) &= ~kOptionLock;
  }
}

// ── Erasing and programming ───────────────────────────────────────────

void Flash::write_control(uint32_t value) {
  if ((reg_(CR) & kLock) != 0) return warn_once(CR | 1, "CR is written while it is locked: ignored");
  if (chip_.now() < busy_until_) return warn_once(CR | 2, "CR is written during an operation (SR.BSY): ignored");
  reg_(CR) = value & ~kStart;
  if ((value & kStart) != 0) start_erase();
  update_interrupt();
}

void Flash::start_erase() {
  const uint32_t control = reg_(CR);
  if ((control & (kSectorErase | kMassErase | kMassErase2)) == 0) return fail(kSequence);
  uint32_t first = base_, size = 0;
  Time duration = 0;
  const auto erase = [&](const Sector& sector) {
    if (size == 0) first = sector.address;
    size += sector.size;
    duration += erase_time(sector.size);
  };
  if ((control & (kMassErase | kMassErase2)) != 0) {
    const uint32_t bank = 1024 * kKiB;
    for (const Sector& sector : sectors_) {
      const bool second = sector.address - base_ >= bank;
      if ((control & (second ? kMassErase2 : kMassErase)) == 0) continue;
      if (write_protected(sector)) return fail(kProtected);
      erase(sector);
    }
  } else {
    const uint32_t number = bits(control, 3, 5);
    const auto sector = std::ranges::find(sectors_, number, &Sector::number);
    if (sector == sectors_.end()) {
      warn_once(CR | 3, std::format("erases sector {}, which this chip doesn't have", number));
      return fail(kOperationError);
    }
    if (write_protected(*sector)) return fail(kProtected);
    erase(*sector);
  }
  const std::vector<uint8_t> erased(size, 0xFF);
  const std::optional<Time> seen = size > 0 ? chip_.program(first, erased) : std::nullopt;
  begin(duration, seen.value_or(0));
}

// Typical times of the datasheets for each parallelism (PSIZE).
Time Flash::erase_time(uint32_t size) const {
  static constexpr std::array<uint64_t, 4> k16KiB{400, 300, 250, 250}, k64KiB{1200, 700, 550, 550},
      k128KiB{2000, 1300, 1000, 1000};
  const uint32_t parallelism = bits(reg_(CR), 8, 2);
  const auto& times = size == 16 * kKiB ? k16KiB : size == 64 * kKiB ? k64KiB : k128KiB;
  return milliseconds(times[parallelism]) * erase_percent_ / 100;
}

// nWRP: a 0 protects the sector (bank 2's are in OPTCR1).
bool Flash::write_protected(const Sector& sector) const {
  const uint32_t protection = sector.number < 16 ? reg_(OPTCR) : reg_(OPTCR1);
  return (protection >> 16 & bit(sector.number % 16)) == 0;
}

const Flash::Sector* Flash::sector_at(uint32_t address) const {
  for (const Sector& sector : sectors_) {
    if (address - sector.address < sector.size) return &sector;
  }
  return nullptr;
}

void Flash::program(uint32_t address, uint32_t value, unsigned width) {
  if ((reg_(CR) & (kLock | kProgram)) != kProgram) {
    warn_once(SR | 1, std::format("a store to flash at 0x{:08x} without PG set, or locked: nothing is programmed", address));
    return fail(kSequence);
  }
  const uint32_t parallelism = bits(reg_(CR), 8, 2);
  // A double word (PSIZE = 3) arrives as two words.
  if (width != 1u << std::min(parallelism, 2u)) return fail(kParallelism);
  const Sector* sector = sector_at(address);
  if (sector != nullptr && write_protected(*sector)) return fail(kProtected);
  // Programming only clears bits.
  std::array<uint8_t, 4> old{};
  const std::span<uint8_t> cells(old.data(), width);
  if (!chip_.dma_read(address, cells)) return fail(kOperationError);
  for (unsigned i = 0; i < width; ++i) cells[i] &= static_cast<uint8_t>(value >> 8 * i);
  const std::optional<Time> seen = chip_.program(address, cells);
  begin(program_time_, seen.value_or(0));
}

// An operation takes `duration`, after the one that is running (a chip makes
// a store wait for that), and lasts at least until all cores see what it did.
void Flash::begin(Time duration, Time seen) {
  busy_until_ = std::max(std::max(busy_until_, chip_.now()) + duration, seen);
  chip_.schedule(*this, busy_until_);
}

void Flash::on_time() {
  // EOP is only set when its interrupt is enabled.
  if ((reg_(CR) & kDoneInterrupt) != 0) reg_(SR) |= kDone;
  update_interrupt();
}

void Flash::fail(uint32_t flag) {
  reg_(SR) |= flag;
  if ((reg_(CR) & kErrorInterrupt) != 0) reg_(SR) |= kOperationError;
  update_interrupt();
}

void Flash::update_interrupt() {
  const bool done = (reg_(CR) & kDoneInterrupt) != 0 && (reg_(SR) & kDone) != 0;
  const bool error = (reg_(CR) & kErrorInterrupt) != 0 && (reg_(SR) & kOperationError) != 0;
  set_irq(0, done || error);
}

// ── Option bytes ──────────────────────────────────────────────────────

void Flash::write_options(uint32_t reg, uint32_t value) {
  if ((reg_(OPTCR) & kOptionLock) != 0) return warn_once(OPTCR | 1, "option bytes are written while locked: ignored");
  const uint32_t protection = bits(value, 8, 8);
  if (reg == OPTCR && protection != 0xAA && (value & kOptionStart) != 0) {
    return unsupported("read protection (option byte RDP) is not modelled");
  }
  if (reg == OPTCR && (value & kOptionStart) != 0 && ((value & kSoftwareWatchdog) == 0 || (value & kOtherModes) != 0)) {
    return unsupported("a hardware watchdog (WDG_SW), BFB2, DB1M and SPRMOD (option bytes) are not modelled");
  }
  reg_(reg) = value & ~kOptionStart;
  if (reg == OPTCR && (value & kOptionStart) != 0) begin(program_time_);
}

void Flash::on_state(StateIo& io) { io(keys_, option_keys_, locked_out_, busy_until_); }

void FlashArray::write(uint32_t offset, uint32_t value, unsigned width) {
  if (flash_ == nullptr) return chip_.unsupported(name() + ": the board has no `flash` peripheral to program it");
  flash_->program(base_ + offset, value, width);
}

}  // namespace costar::target::stm32
