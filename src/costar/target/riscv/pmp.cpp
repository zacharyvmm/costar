#include "costar/target/riscv/pmp.hpp"

#include <algorithm>
#include <bit>
#include <stdexcept>

namespace costar::target::riscv {

namespace {

constexpr uint8_t kLocked = 0x80, kModeMask = 0x18, kPermissions = 0x07;
constexpr uint8_t kOff = 0x00, kTopOfRange = 0x08, kFourBytes = 0x10, kPowerOfTwo = 0x18;

uint8_t legal_config(uint8_t value, uint32_t granule) {
  value &= kLocked | kModeMask | kPermissions;
  const bool writable_unreadable = (value & (kRead | kWrite)) == kWrite;
  if (writable_unreadable) value &= static_cast<uint8_t>(~kWrite);
  if (granule > 4 && (value & kModeMask) == kFourBytes) value |= kPowerOfTwo;
  return value;
}

}  // namespace

Pmp::Pmp(unsigned regions, uint32_t granule) : regions_(regions), granule_(granule) {
  if (regions > 64) throw std::invalid_argument("RISC-V: at most 64 PMP regions");
  if (granule < 4 || !std::has_single_bit(granule)) {
    throw std::invalid_argument("RISC-V: the PMP granule must be a power of two, at least 4 bytes");
  }
}

void Pmp::reset() { std::ranges::fill(regions_, Region{}); }

uint32_t Pmp::read_config(unsigned word) const {
  uint32_t value = 0;
  for (unsigned i = 0; i < 4 && word * 4 + i < regions(); ++i) {
    value |= uint32_t{regions_[word * 4 + i].config} << (8 * i);
  }
  return value;
}

// Address bits below the granule read as ones in a power-of-two region (they
// are part of its size) and as zeros otherwise.
uint32_t Pmp::read_address(unsigned region) const {
  if (region >= regions()) return 0;
  const Region& r = regions_[region];
  const uint32_t below_granule = granule_ / 4 - 1;
  if ((r.config & kModeMask) == kPowerOfTwo) return r.address | below_granule >> 1;
  return r.address & ~below_granule;
}

// A locked region keeps the region below it from moving if that is its bottom.
bool Pmp::locked(unsigned region) const {
  if ((regions_[region].config & kLocked) != 0) return true;
  if (region + 1 >= regions()) return false;
  const uint8_t above = regions_[region + 1].config;
  return (above & kLocked) != 0 && (above & kModeMask) == kTopOfRange;
}

void Pmp::write_config(unsigned word, uint32_t value) {
  for (unsigned i = 0; i < 4 && word * 4 + i < regions(); ++i) {
    Region& region = regions_[word * 4 + i];
    if ((region.config & kLocked) == 0) region.config = legal_config(static_cast<uint8_t>(value >> (8 * i)), granule_);
  }
  find_bounds();
}

void Pmp::write_address(unsigned region, uint32_t value) {
  if (region >= regions() || locked(region)) return;
  regions_[region].address = value;
  find_bounds();
}

void Pmp::find_bounds() {
  const uint64_t granule_mask = ~uint64_t{granule_ - 1};
  uint64_t below = 0;
  for (unsigned i = 0; i < regions(); ++i) {
    Region& region = regions_[i];
    const uint64_t top = uint64_t{region.address} << 2 & granule_mask;
    switch (region.config & kModeMask) {
      case kOff: region.begin = region.end = 0; break;
      case kTopOfRange:
        region.begin = below;
        region.end = std::max(below, top);
        break;
      case kFourBytes:
        region.begin = uint64_t{region.address} << 2;
        region.end = region.begin + 4;
        break;
      default: {
        const int ones = std::countr_one(read_address(i));
        const uint64_t size = uint64_t{8} << ones;
        region.begin = (uint64_t{region.address} << 2) & ~(size - 1);
        region.end = region.begin + size;
      }
    }
    below = top;
  }
}

bool Pmp::allows(uint32_t address, uint32_t size, Access access, Privilege mode) const {
  const uint64_t begin = address, end = begin + size;
  for (const Region& region : regions_) {
    if (end <= region.begin || begin >= region.end) continue;
    if (begin < region.begin || end > region.end) return false;
    if (mode == Privilege::Machine && (region.config & kLocked) == 0) return true;
    return (region.config & access) != 0;
  }
  return mode == Privilege::Machine || regions_.empty();
}

// Aligned accesses never straddle two regions, as those are at least 4 bytes.
std::optional<uint8_t> Pmp::uniform_permissions(uint32_t address, uint32_t size, Privilege mode) const {
  const uint64_t begin = address, end = begin + size;
  std::optional<uint8_t> common;
  for (const Region& region : regions_) {
    if (end <= region.begin || begin >= region.end) continue;
    const bool ignored = mode == Privilege::Machine && (region.config & kLocked) == 0;
    const uint8_t permissions = ignored ? kAll : region.config & kPermissions;
    if (common && *common != permissions) return std::nullopt;
    common = permissions;
    if (region.begin <= begin && end <= region.end) return common;
  }
  const uint8_t unmatched = mode == Privilege::Machine || regions_.empty() ? kAll : 0;
  if (common && *common != unmatched) return std::nullopt;
  return unmatched;
}

void Pmp::state(StateIo& io) {
  for (Region& region : regions_) io(region.config, region.address);
  if (io.restoring()) find_bounds();
}

}  // namespace costar::target::riscv
