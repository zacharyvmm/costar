// How the core reaches memory: attribution (SAU, IDAU), protection (MPU),
// bit-banding, and the direct accesses that skip all that once it is known to
// allow them.

#include <algorithm>
#include <cstring>

#include "costar/target/arm/cortex_m.hpp"

namespace costar::target::arm {

namespace {

// Narrow [first, last], which holds `address`, to where a region covers it as
// it covers `address`: entirely or not at all.  True: it does.
bool narrow(uint32_t address, uint32_t base, uint32_t limit, uint32_t& first, uint32_t& last) {
  if (base > limit) return false;
  if (address < base) {
    last = std::min(last, base - 1);
    return false;
  }
  if (address > limit) {
    first = std::max(first, limit + 1);
    return false;
  }
  first = std::max(first, base);
  last = std::min(last, limit);
  return true;
}

constexpr uint32_t kDefaultRegionMask = 0xE000'0000;  // the default memory map is in eighths

}  // namespace

// SecurityCheck() of the architecture.
CortexM::Attributes CortexM::attribute(uint32_t address, bool fetch, bool from_secure) const {
  Attributes result;
  if (address >= 0xE000'0000) {
    result.first = address & ~31u;
    result.last = address | 31;
    const uint32_t page = address >> 12;
    const bool exempt = page <= 0xE0002 || page == 0xE000E || page == 0xE002E || page == 0xE0040 ||
                        page == 0xE0041 || page == 0xE00FF;
    if (fetch && address >= 0xF000'0000) {
      result.secure = true;
      return result;
    }
    if (exempt || fetch) {
      result.secure = from_secure;
      return result;
    }
  } else {
    result.last = 0xDFFF'FFFF;
  }

  result.secure = true;
  if ((sau_control_ & 1) != 0) {
    bool several = false;
    for (unsigned n = 0; n < config_.sau_regions; ++n) {
      if ((sau_limit_[n] & 1) == 0) continue;
      if (!narrow(address, sau_base_[n] & ~31u, sau_limit_[n] | 31, result.first, result.last)) continue;
      several |= result.sau_region.has_value();
      result.sau_region = static_cast<uint8_t>(n);
      result.callable = (sau_limit_[n] & 2) != 0;
      result.secure = result.callable;
    }
    if (several) {
      result.secure = true;
      result.callable = false;
      result.sau_region.reset();
    }
  } else if ((sau_control_ & 2) != 0) {
    result.secure = false;
  }

  for (size_t n = 0; n < config_.idau.size(); ++n) {
    const Config::Attribution& chip = config_.idau[n];
    if (!narrow(address, chip.first, chip.last, result.first, result.last)) continue;
    result.idau_region = static_cast<uint8_t>(n);
    if (chip.secure && (!result.secure || (!chip.callable && result.callable))) {
      result.secure = true;
      result.callable = chip.callable;
    }
  }
  return result;
}

bool CortexM::mpu_bypassed(bool secure) const {
  const uint32_t control = bank_[secure].mpu_control;
  if ((control & 1) == 0) return true;
  return (control & 2) == 0 && negative_priority_requested(secure);
}

// MPUCheck() and CheckPermission().  `secure`: whose MPU.
CortexM::Permission CortexM::protect(uint32_t address, bool write, bool fetch, bool is_privileged, bool secure,
                                     bool bypass) const {
  Permission result;
  result.first = address & kDefaultRegionMask;
  result.last = result.first | ~kDefaultRegionMask;
  const uint32_t eighth = address >> 29;
  const bool default_device = eighth == 2 || eighth >= 5;
  result.device = default_device;
  bool execute_never = default_device;
  const bool private_bus = narrow(address, 0xE000'0000, 0xE00F'FFFF, result.first, result.last);
  if (private_bus || bypass) {
    result.allowed = !fetch || !execute_never;
    return result;
  }

  const Bank& bank = bank_[secure];
  bool hit = (bank.mpu_control & 4) != 0 && is_privileged;  // PRIVDEFENA: the default map, too
  bool readable = true, writable = true;
  if (isa_.v8) {
    for (unsigned n = 0; n < config_.mpu_regions; ++n) {
      const uint32_t base = bank.mpu_base[n], limit = bank.mpu_attributes[n];
      if ((limit & 1) == 0) continue;
      if (!narrow(address, base & ~31u, limit | 31, result.first, result.last)) continue;
      if (result.region) {  // two regions: no access
        result.region.reset();
        result.allowed = false;
        return result;
      }
      result.region = static_cast<uint8_t>(n);
      hit = true;
      const bool any_privilege = (base & 2) != 0, read_only = (base & 4) != 0;
      readable = is_privileged || any_privilege;
      writable = readable && !read_only;
      execute_never = (base & 1) != 0;
      const uint32_t index = limit >> 1 & 7;
      const uint32_t attribute = bank.mair[index / 4] >> (8 * (index % 4)) & 0xFF;
      result.device = attribute >> 4 == 0;
    }
  } else {
    // The highest numbered region that matches wins.
    for (unsigned n = config_.mpu_regions; n-- > 0;) {
      const uint32_t attributes = bank.mpu_attributes[n];
      if ((attributes & 1) == 0) continue;
      const uint32_t size_bits = (attributes >> 1 & 31) + 1;
      const uint32_t mask = size_bits == 32 ? ~0u : (1u << size_bits) - 1;
      const uint32_t base = bank.mpu_base[n] & ~mask;
      if (!narrow(address, base, base | mask, result.first, result.last)) continue;
      const uint32_t disabled_parts = attributes >> 8 & 0xFF;
      if (disabled_parts != 0) {
        const uint32_t part_mask = mask >> 3;
        const uint32_t part = (address & mask) >> (size_bits - 3);
        narrow(address, address & ~part_mask, address | part_mask, result.first, result.last);
        if ((disabled_parts >> part & 1) != 0) continue;
      }
      result.region = static_cast<uint8_t>(n);
      hit = true;
      const uint32_t access = attributes >> 24 & 7;
      const bool by_all = access == 2 || access == 3 || access >= 6;
      readable = is_privileged ? access != 0 && access != 4 : by_all;
      writable = is_privileged ? access >= 1 && access <= 3 : access == 3;
      execute_never = (attributes >> 28 & 1) != 0;
      break;
    }
  }
  if (address >= 0xE000'0000) execute_never = true;
  result.allowed = hit && readable && (!write || writable) && (!fetch || !execute_never);
  return result;
}

// ── One aligned access ────────────────────────────────────────────────

// MemA_with_priv_security(), with ValidateAddress().
CortexM::Raised CortexM::access(Access kind, bool write, uint32_t address, unsigned size, bool is_privileged,
                                bool secure, uint32_t& value) {
  if (isa_.security && !secure && attribute(address, false, false).secure) {
    if (kind == Access::Vector) return create(kSecureFault, true);
    secure_fault_address_ = address;
    return secure_fault((kind == Access::LazyFp ? sfsr::kLazyFp : sfsr::kAttribution) | sfsr::kAddressValid);
  }

  if (kind != Access::Vector) {
    bool bypass = mpu_bypassed(secure);
    if (kind == Access::LazyFp) {  // by the priority the frame was made at
      const bool ready = (bank_[isa_.security].fpccr & 0x10) != 0;
      const uint32_t mpu = bank_[secure].mpu_control;
      bypass = (mpu & 1) == 0 || ((mpu & 2) == 0 && !ready);
    }
    if (!protect(address, write, false, is_privileged, secure, bypass).allowed) {
      Bank& bank = bank_[secure];
      uint32_t status;
      if (kind == Access::Stack) {
        status = write ? mmfsr::kStacking : mmfsr::kUnstacking;
      } else if (kind == Access::LazyFp) {
        status = mmfsr::kLazyFp;
      } else {
        status = mmfsr::kData | mmfsr::kAddressValid;
        bank.mem_fault_address = address;
      }
      bank.mem_fault_status |= status;
      return create(kMemManage, secure, status);
    }
  }
  return reach(kind, write, address, size, is_privileged, secure, value);
}

CortexM::Raised CortexM::reach(Access kind, bool write, uint32_t address, unsigned size, bool is_privileged,
                               bool secure, uint32_t& value) {
  bool done;
  if (is_system_address(address)) {
    done = system_access(write, address, size, is_privileged, secure, value);
  } else {
    done = bus_access(write, address, size, value);
  }
  if (done) {
    if (!watchpoints_.empty() && kind != Access::Vector) check_watchpoints(address, size, write);
    if (cache_check_ && kind != Access::Vector) check_cached(write, address, size);
    return {};
  }

  if (bus_.held() != Bus::Held::No) return {.number = kHeld};
  if (!write) value = 0;
  bool negative = negative_priority_requested(secure);
  uint32_t status = 0;
  if (kind == Access::Normal) {
    status = bfsr::kData | bfsr::kAddressValid;
    bus_fault_address_ = address;
  } else if (kind == Access::Stack) {
    status = write ? bfsr::kStacking : bfsr::kUnstacking;
  } else if (kind == Access::LazyFp) {
    status = bfsr::kLazyFp;
    negative = (bank_[isa_.security].fpccr & 0x10) == 0;
  }
  bus_fault_status_ |= status;
  const bool ignored = negative && kind != Access::Vector && (bank_[isa_.security].ccr & 0x100) != 0;  // BFHFNMIGN
  return ignored ? Raised{} : create(kBusFault, secure, status);
}

// The bus, and what the core puts before it: the bit-band aliases, where a
// word stands for a bit.
bool CortexM::bus_access(bool write, uint32_t address, unsigned size, uint32_t& value) {
  if (in_disabled_tcm(address)) return false;
  const uint32_t region = address >> 25;
  const bool bit_band = config_.has_bitband && (region == 0x22000000 >> 25 || region == 0x42000000 >> 25);
  if (!bit_band) return write ? bus_.write(address, size, value) : bus_.read(address, size, value);

  const uint32_t offset = address & 0x01FF'FFFF;
  const uint32_t target = ((address & 0xF000'0000) + (offset >> 5)) & ~(size - 1);
  const uint32_t bit = (offset >> 2) & (8 * size - 1);
  if (write && !bus_.claim(target, size, true)) return false;  // before the read
  uint32_t bits = 0;
  if (!bus_.read(target, size, bits)) return false;
  if (!watchpoints_.empty()) check_watchpoints(target, size, write);
  if (!write) {
    value = bits >> bit & 1;
    return true;
  }
  bits = (bits & ~(1u << bit)) | (value & 1) << bit;
  return bus_.write(target, size, bits);
}

// Whether an instruction may make all of its accesses there, or has to be held.
bool CortexM::claim(uint32_t address, uint32_t size, bool write) {
  return is_system_address(address) || bus_.claim(address, size, write);
}

// ── Loads and stores ──────────────────────────────────────────────────

// MemU, MemA and their unprivileged forms.
bool CortexM::data_access(bool write, uint32_t address, unsigned size, unsigned flags, uint32_t& value) {
  const bool is_privileged = privileged() && (flags & Insn::kUnprivileged) == 0;
  const uint32_t following = flags >> 8;
  if (following != 0 && !claim(address, size + 4 * following, write)) return hold();
  if ((address & (size - 1)) == 0) {
    const bool ordinary = (flags & Insn::kUnprivileged) == 0;
    const bool known = ordinary && !views_stale_ && !rules_stale_ && is_allowed(write, address);
    const Raised raised = known ? reach(Access::Normal, write, address, size, is_privileged, secure_, value)
                                : access(Access::Normal, write, address, size, is_privileged, secure_, value);
    if (raised) return raise(raised);
    if (known && !views_stale_ && !rules_stale_) remember(write, address);
    return true;
  }

  const bool traps = (flags & Insn::kAligned) != 0 || trapped_offsets_ != 0 || !isa_.mainline;
  if (traps) return raise_usage_fault(ufsr::kUnaligned);
  if (isa_.v8) {
    const Permission permission = protect(address, write, false, is_privileged, secure_, mpu_bypassed(secure_));
    if (permission.allowed && permission.device) return raise_usage_fault(ufsr::kUnaligned);
  }
  if (!claim(address, size, write)) return hold();
  uint32_t loaded = 0;
  for (unsigned n = 0; n < size; ++n) {
    uint32_t byte = value >> (8 * n) & 0xFF;
    const Raised raised = access(Access::Normal, write, address + n, 1, is_privileged, secure_, byte);
    if (raised) return raise(raised);
    loaded |= byte << (8 * n);
  }
  if (!write) value = loaded;
  return true;
}

bool CortexM::load_slow(uint32_t address, unsigned size, unsigned flags, uint32_t& value) {
  if (!data_access(false, address, size, flags, value)) return false;
  if (skips_loops_ && bus_.direct_read(address, 1) == nullptr) met_loop(s.r[15]);
  return true;
}

bool CortexM::store_slow(uint32_t address, unsigned size, unsigned flags, uint32_t value) {
  if (size < 4) value &= (1u << (8 * size)) - 1;
  return data_access(true, address, size, flags, value);
}

bool CortexM::is_allowed(bool write, uint32_t address) {
  Allowed& allowed = allowed_near(address, write);
  if (allowed.contains(address)) return true;
  const Permission permission = protect(address, write, false, privileged(), secure_, mpu_bypassed(secure_));
  if (!permission.allowed) return false;
  Allowed found{permission.first, permission.last, permission.device};
  if (isa_.security) {
    const Attributes attributes = attribute(address, false, secure_);
    if (!secure_ && attributes.secure) return false;
    found.first = std::max(found.first, attributes.first);
    found.last = std::min(found.last, attributes.last);
  }
  allowed = found;
  return true;
}

// An access that is_allowed() was made: let the next ones like it go to the
// host's memory.
void CortexM::remember(bool write, uint32_t address) {
  if (in_disabled_tcm(address)) return;  // it failed, and CCR.BFHFNMIGN ignored that
  const uint8_t* host = write ? bus_.direct_write(address & ~(Bus::kPageSize - 1), 1)
                              : bus_.direct_read(address & ~(Bus::kPageSize - 1), 1);
  if (host == nullptr) return;
  const Allowed& allowed = allowed_near(address, write);
  if (!allowed.contains(address)) return;  // the view changed meanwhile
  if (find_watchpoint(address & ~(Bus::kPageSize - 1), Bus::kPageSize, write) != nullptr) return;
  if (write && pages_by_host_.contains(host)) return;  // stores there may change decoded instructions
  if (config_.has_bitband && (address >> 25 == 0x11 || address >> 25 == 0x21)) return;
  if (cache_check_ && cache_policy(address) != CacheCheck::Policy::Uncached) return;

  if (isa_.v8 && allowed.device) return;  // unaligned accesses fault
  const uint32_t first = std::max(allowed.first, address & ~(Bus::kPageSize - 1));
  const uint32_t last = std::min(allowed.last, address | (Bus::kPageSize - 1));
  auto& entries = write ? view_->write : view_->read;
  entries[(address >> Bus::kPageBits) % kDirectEntries] = {
      first, last - first - 3, reinterpret_cast<uintptr_t>(host) - (address & ~(Bus::kPageSize - 1))};
}

// ── What the data cache may hold ──────────────────────────────────────

// By the MPU's region or the default memory map (Armv7-M ARM, B3.1 and B3.5.9).
CacheCheck::Policy CortexM::cache_policy(uint32_t address) const {
  using enum CacheCheck::Policy;
  const bool on = (bank_[0].ccr >> 16 & 1) != 0;
  const bool in_tcm = address < config_.itcm_kb << 10 || address - 0x2000'0000 < config_.dtcm_kb << 10;
  if (!on || in_tcm) return Uncached;
  const bool shared_is_through = (cache_control_ & 1) != 0, always_through = (cache_control_ & 4) != 0;  // SIWT, FORCEWT
  const auto written_back = [&](CacheCheck::Policy policy) { return always_through ? WriteThrough : policy; };

  const Permission permission = protect(address, false, false, true, false, mpu_bypassed(false));
  if (!permission.region) {
    switch (address >> 29) {
      case 0:
      case 4: return WriteThrough;
      case 1:
      case 3: return written_back(WriteBackAllocate);
      default: return Uncached;
    }
  }
  const uint32_t attributes = bank_[0].mpu_attributes[*permission.region];
  const uint32_t type = attributes >> 19 & 7;
  const bool shared = (attributes >> 18 & 1) != 0;
  const uint32_t cached = attributes >> 16 & 3;  // C, B
  CacheCheck::Policy policy = Uncached;
  if (type >= 4) {  // TEX[1:0] is for outer caches
    policy = cached == 0 ? Uncached : cached == 1 ? written_back(WriteBackAllocate) : cached == 2 ? WriteThrough
                                                                                                  : written_back(WriteBack);
  } else if (type == 0 && cached >= 2) {
    policy = cached == 2 ? WriteThrough : written_back(WriteBack);
  } else if (type == 1 && cached == 3) {
    policy = written_back(WriteBackAllocate);
  }
  if (shared && policy != Uncached) return shared_is_through ? WriteThrough : Uncached;
  return policy;
}

// What it says of memory decides which accesses remember() let go past check_cached().
void CortexM::cache_policy_changed() {
  if (!cache_check_) return;
  views_stale_ = true;
  cut();
}

void CortexM::check_cached(bool write, uint32_t address, unsigned size) {
  const CacheCheck::Policy policy = cache_policy(address);
  if (write) return cache_check_->core_write(address, size, policy, s.r[15]);
  if (const auto problem = cache_check_->core_read(address, size, policy)) report(address, *problem);
}

void CortexM::dma_accessed(uint32_t address, uint32_t size, bool write) {
  if (!cache_check_) return;
  const auto problem = write ? cache_check_->dma_write(address, size) : cache_check_->dma_read(address, size);
  if (problem) report(address, *problem);
}

// ── Exclusive accesses ────────────────────────────────────────────────

// The monitor of this core alone doesn't look at addresses: a store succeeds if
// there was a load, and neither CLREX nor an exception since.  What other cores
// store there is the Bus's to watch.
bool CortexM::load_exclusive(uint32_t address, unsigned size, uint32_t& value) {
  if (const uint8_t* const memory = direct_for_tier(address, size, Insn::kAligned, false)) {
    value = 0;
    std::memcpy(&value, memory, size);
  } else if (!load_slow(address, size, Insn::kAligned, value)) {
    return false;
  }
  exclusive_ = 1;
  bus_.reserve(address, size);
  return true;
}

bool CortexM::store_exclusive(uint32_t address, unsigned size, uint32_t value, uint32_t& failed) {
  if ((address & (size - 1)) != 0) return raise_usage_fault(ufsr::kUnaligned);
  if (exclusive_ != 0 && !bus_.claim_reservation()) return hold();
  failed = exclusive_ == 0 || bus_.reservation_lost();
  if (failed != 0) return true;
  if (uint8_t* const memory = direct_for_tier(address, size, Insn::kAligned, true)) {
    std::memcpy(memory, &value, size);
  } else if (!store_slow(address, size, Insn::kAligned, value)) {
    return false;
  }
  exclusive_ = 0;
  return true;
}

// ── TT ────────────────────────────────────────────────────────────────

Flow CortexM::test_target(uint32_t address, bool other_state, bool unprivileged, uint32_t& result) {
  if (other_state && !secure_) return undefined();
  uint32_t response = 0;
  bool address_secure = false;
  if (secure_) {
    const Attributes attributes = attribute(address, false, true);
    address_secure = attributes.secure;
    if (attributes.sau_region) response |= uint32_t{*attributes.sau_region} << 8 | 1u << 17;
    if (attributes.idau_region) response |= uint32_t{*attributes.idau_region} << 24 | 1u << 23;
    response |= uint32_t{address_secure} << 22;
  }
  if (privileged() || other_state) {
    const bool secure = secure_ && !other_state;
    const bool is_privileged = !unprivileged && privileged(secure);
    const bool bypass = mpu_bypassed(secure);
    const Permission read = protect(address, false, false, is_privileged, secure, bypass);
    const Permission write = protect(address, true, false, is_privileged, secure, bypass);
    if (read.region) response |= *read.region | 1u << 16;
    response |= uint32_t{read.allowed} << 18 | uint32_t{write.allowed} << 19;
    if (secure_ && !address_secure) response |= uint32_t{read.allowed} << 20 | uint32_t{write.allowed} << 21;
  }
  result = response;
  return Flow::Next;
}

}  // namespace costar::target::arm
