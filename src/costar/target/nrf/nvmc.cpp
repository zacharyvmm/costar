#include "costar/target/nrf/nvmc.hpp"

#include <algorithm>
#include <array>
#include <format>
#include <vector>

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  READY = 0x400, READYNEXT = 0x408, CONFIG = 0x504, ERASEPAGE = 0x508, ERASEALL = 0x50C, ERASEPCR0 = 0x510, ERASEUICR = 0x514,
  ERASEPAGEPARTIAL = 0x518, ERASEPAGEPARTIALCFG = 0x51C, ICACHECNF = 0x540, IHIT = 0x548, IMISS = 0x54C,
  ACL_ADDR = 0x800, ACL_SIZE = 0x804, ACL_PERM = 0x808,
};
constexpr unsigned kAcls = 8;
constexpr uint32_t kWrites = 1, kErases = 2;             // CONFIG.WEN
constexpr uint32_t kUicr = 0x1000'1000;
constexpr Time kWriteWord = 41'000, kErasePage = 85'000'000, kEraseAll = 169'000'000;  // the longest of each

const Registers kRegisters{
    {READY, "READY"}, {READYNEXT, "READYNEXT"}, {CONFIG, "CONFIG"}, {ERASEPAGE, "ERASEPAGE"}, {ERASEALL, "ERASEALL"},
    {ERASEPCR0, "ERASEPCR0"}, {ERASEUICR, "ERASEUICR"}, {ERASEPAGEPARTIAL, "ERASEPAGEPARTIAL"},
    {ERASEPAGEPARTIALCFG, "ERASEPAGEPARTIALCFG", 10}, {ICACHECNF, "ICACHECNF"}, {IHIT, "IHIT"}, {IMISS, "IMISS"},
    {ACL_ADDR, "ACL.ADDR", 0, kAcls, 0x10}, {ACL_SIZE, "ACL.SIZE", 0, kAcls, 0x10}, {ACL_PERM, "ACL.PERM", 0, kAcls, 0x10}};

}  // namespace

Nvmc::Nvmc(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec, kRegisters),
      size_(static_cast<uint32_t>(param<int64_t>("flash_kb", 1024)) * 1024),
      partial_(param<bool>("partial", true)) {}

uint32_t Nvmc::value(uint32_t reg) const {
  return reg == READY || reg == READYNEXT ? uint32_t{ready()} : reg_(reg);
}

void Nvmc::on_write(uint32_t reg, uint32_t value) {
  switch (reg) {
    case READY: case READYNEXT: return;
    case ERASEPAGE: case ERASEPCR0:
      if (may(kErases, "erases a page")) erase(value & ~(kPage - 1), kPage, kErasePage);
      return;
    case ERASEUICR:
      if ((value & 1) != 0 && may(kErases, "erases UICR")) erase(kUicr, kPage, kErasePage);
      return;
    case ERASEALL:
      if ((value & 1) == 0 || !may(kErases, "erases everything")) return;
      erase(0, size_, kEraseAll);
      return erase(kUicr, kPage, kEraseAll);
    case ERASEPAGEPARTIAL: {
      if (!partial_) return unsupported("ERASEPAGEPARTIAL, which this chip doesn't have");
      if (!may(kErases, "erases a page")) return;
      const uint32_t page = value & ~(kPage - 1);
      const uint32_t duration = std::max(1u, bits(reg_(ERASEPAGEPARTIALCFG), 0, 7));
      if (page != partial_page_) partial_ms_ = 0;
      partial_page_ = page;
      partial_ms_ += duration;
      const Time takes = duration * Time{1'000'000};
      if (partial_ms_ * Time{1'000'000} < kErasePage) return begin(takes);
      partial_page_ = ~0u;
      return erase(page, kPage, takes);
    }
    case ICACHECNF: case CONFIG: case ERASEPAGEPARTIALCFG: reg_(reg) = value; return;
    default:
      if (reg >= ACL_ADDR) set_protection(reg, value); else reg_(reg) = value;
  }
}

// Each of ACL's registers can be written once until the next reset.
void Nvmc::set_protection(uint32_t reg, uint32_t value) {
  if (reg_(reg) != 0) return;
  const bool is_permission = (reg & 0xF) == (ACL_PERM & 0xF);
  if (is_permission && (value & bit(2)) != 0) return unsupported("flash that the CPU may not read (ACL.PERM.READ)");
  reg_(reg) = value;
}

bool Nvmc::write_protected(uint32_t address) const {
  for (unsigned n = 0; n < kAcls; ++n) {
    const uint32_t start = reg_(ACL_ADDR + 0x10 * n), size = reg_(ACL_SIZE + 0x10 * n);
    const bool covers = address >= start && address - start < size;
    if (covers && (reg_(ACL_PERM + 0x10 * n) & bit(1)) != 0) return true;
  }
  return false;
}

bool Nvmc::may(uint32_t mode, const char* what) {
  if ((reg_(CONFIG) & 3) == mode) return true;
  warn_once(CONFIG | mode, std::format("firmware {}, but CONFIG.WEN doesn't allow it: ignored", what));
  return false;
}

// It lasts at least until all cores see what it did.
void Nvmc::begin(Time duration, Time seen) {
  busy_until_ = std::max(std::max(busy_until_, chip_.now()) + duration, seen);
}

void Nvmc::erase(uint32_t address, uint32_t size, Time duration) {
  const bool exists = address == kUicr || (address < size_ && size <= size_ - address);
  if (!exists) return warn_once(ERASEPAGE | 1, std::format("erases 0x{:08x}, which is not flash", address));
  Time seen = 0;
  for (uint32_t page = address; page < address + size; page += kPage) {
    if (write_protected(page)) {
      warn_once(ACL_PERM | 1, std::format("the page at 0x{:08x} is protected by ACL: not erased", page));
      continue;
    }
    static const std::vector<uint8_t> kErased(kPage, 0xFF);
    seen = std::max(seen, chip_.program(page, kErased).value_or(0));
  }
  begin(duration, seen);
}

void Nvmc::program(uint32_t address, uint32_t value, unsigned width) {
  if (!may(kWrites, "programs flash")) return;
  if (width != 4) return unsupported(std::format("a store of {} bytes to flash at 0x{:08x}: it takes words", width, address));
  if (write_protected(address)) {
    return warn_once(ACL_PERM | 1, std::format("0x{:08x} is protected by ACL: not programmed", address));
  }
  std::array<uint8_t, 4> bytes{};
  if (!chip_.dma_read(address, bytes)) return;
  for (unsigned i = 0; i < 4; ++i) bytes[i] &= static_cast<uint8_t>(value >> 8 * i);  // bits only go from 1 to 0
  const std::optional<Time> seen = chip_.program(address, bytes);
  begin(kWriteWord, seen.value_or(0));
}

void FlashArray::write(uint32_t offset, uint32_t value, unsigned width) {
  if (nvmc_ == nullptr) return chip_.unsupported(name() + ": the board has no `nvmc` peripheral to program it");
  nvmc_->program(base_ + offset, value, width);
}

}  // namespace costar::target::nrf
