// The registers on the private peripheral bus: System Control Space (SCB,
// NVIC, SysTick, MPU, SAU, FP context) and the parts of DWT and ITM that
// firmware uses.  Reserved ones read as zero and ignore writes, as in the
// architecture.

#include <bit>
#include <format>
#include <utility>

#include "costar/target/arm/cortex_m.hpp"

namespace costar::target::arm {

namespace {

enum Page : uint32_t {
  kItm = 0xE0000, kDwt = 0xE0001, kFpb = 0xE0002, kScs = 0xE000E, kScsNonSecure = 0xE002E,
  kTpiu = 0xE0040, kEtm = 0xE0041, kRomTable = 0xE00FF,
};

// Offsets in the System Control Space.
enum Scs : uint32_t {
  kIctr = 0x004, kActlr = 0x008,
  kSystControl = 0x010, kSystReload = 0x014, kSystCurrent = 0x018, kSystCalibration = 0x01C,
  kNvic = 0x100, kNvicEnd = 0x5F0,
  kCpuid = 0xD00, kIcsr = 0xD04, kVtor = 0xD08, kAircr = 0xD0C, kScr = 0xD10, kCcr = 0xD14,
  kShpr1 = 0xD18, kShpr3 = 0xD20, kShcsr = 0xD24, kCfsr = 0xD28, kHfsr = 0xD2C, kDfsr = 0xD30, kMmfar = 0xD34,
  kBfar = 0xD38, kIdFirst = 0xD40, kIdLast = 0xD74, kClidr = 0xD78, kCtr = 0xD7C, kCcsidr = 0xD80, kCsselr = 0xD84,
  kCpacr = 0xD88, kNsacr = 0xD8C, kMpu = 0xD90, kMpuEnd = 0xDC8, kSau = 0xDD0, kSauEnd = 0xDE4,
  kSfsr = 0xDE4, kSfar = 0xDE8, kDemcr = 0xDFC, kStir = 0xF00,
  kFpccr = 0xF34, kFpcar = 0xF38, kFpdscr = 0xF3C, kMvfr0 = 0xF40, kMvfr1 = 0xF44, kMvfr2 = 0xF48,
  kIciallu = 0xF50, kIcimvau = 0xF58, kDcimvac = 0xF5C, kDcisw = 0xF60, kDccmvau = 0xF64, kDccmvac = 0xF68,
  kDccsw = 0xF6C, kDccimvac = 0xF70, kDccisw = 0xF74, kBpiall = 0xF78,
  kItcmcr = 0xF90, kDtcmcr = 0xF94, kAhbpcr = 0xF98, kCacr = 0xF9C, kAhbscr = 0xFA0, kAbfsr = 0xFA8,
};

// ID_PFR0 to ID_ISAR5, from the technical reference manuals.
constexpr uint32_t kIdM3[] = {0x30, 0x200, 0x10'0000, 0, 0x30, 0, 0x100'0000, 0,
                              0x0114'1110, 0x0211'1000, 0x2111'2231, 0x0111'1110, 0x0131'0102, 0};
constexpr uint32_t kIdM4[] = {0x30, 0x200, 0x10'0000, 0, 0x30, 0, 0x100'0000, 0,
                              0x0114'1110, 0x0211'2000, 0x2123'2231, 0x0111'1131, 0x0131'0132, 0};
constexpr uint32_t kIdM7[] = {0x30, 0x200, 0x10'0000, 0, 0x10'0030, 0, 0x100'0000, 0,
                              0x0110'1110, 0x0211'2000, 0x2023'2231, 0x0111'1131, 0x0131'0132, 0};
constexpr uint32_t kIdM33[] = {0x30, 0x200, 0x20'0000, 0, 0x10'1F40, 0, 0x100'0000, 0,
                               0x0110'1110, 0x0221'2000, 0x2023'2232, 0x0111'1131, 0x0131'0132, 0};
constexpr uint32_t kIdM33NoDsp[] = {0x30, 0x200, 0x20'0000, 0, 0x10'1F40, 0, 0x100'0000, 0,
                                    0x0110'1110, 0x0221'1000, 0x2011'2232, 0x0111'1111, 0x0131'0132, 0};

uint32_t id_register(const Isa& isa, bool has_caches, unsigned index) {
  if (!isa.mainline) return 0;
  const uint32_t* ids = isa.v8 ? (isa.dsp ? kIdM33 : kIdM33NoDsp) : has_caches ? kIdM7 : isa.dsp ? kIdM4 : kIdM3;
  const bool has_security = index == 1 && isa.security;
  return ids[index] | (has_security ? 0x10 : 0);
}

// CCSIDR of the Cortex-M7's caches: lines of 32 bytes; 4 ways of data, 2 of instructions.
uint32_t cache_size_id(uint32_t kilobytes, uint32_t ways) {
  if (kilobytes == 0) return 0;
  const uint32_t sets = (kilobytes << 10) / 32 / ways;
  return 0xF000'0000 | (sets - 1) << 13 | (ways - 1) << 3 | 1;
}

// ITCMCR and DTCMCR: the size, 2^(n - 1) KB, and enabled.
uint32_t tcm_control(uint32_t kilobytes) {
  return kilobytes == 0 ? 0 : static_cast<uint32_t>(std::countr_zero(kilobytes) + 1) << 3 | 1;
}

// A system exception's bits in SHCSR.
struct Handler {
  uint8_t number, active, pended;  // bit numbers; 31: there is none
};
constexpr Handler kHandlers[] = {
    {kMemManage, 0, 13}, {kBusFault, 1, 14},      {kUsageFault, 3, 12}, {kSvCall, 7, 15},     {kDebugMonitor, 8, 31},
    {kPendSv, 10, 31},   {kSysTick, 11, 31},      {kHardFault, 2, 21},  {kSecureFault, 4, 20}, {kNmi, 5, 31},
};

}  // namespace

bool CortexM::is_system_address(uint32_t address) const {
  switch (address >> 12) {
    case kItm:
    case kTpiu:
    case kEtm: return isa_.mainline;
    case kDwt:
    case kFpb:
    case kScs:
    case kRomTable: return true;
    case kScsNonSecure: return isa_.v8;
    default: return false;
  }
}

// False: a BusFault.
bool CortexM::system_access(bool write, uint32_t address, unsigned size, bool is_privileged, bool secure,
                            uint32_t& value) {
  const uint32_t page = address >> 12, offset = address & 0xFFC;
  const uint32_t shift = 8 * (address & 3);
  const uint32_t mask = size == 4 ? ~0u : (1u << (8 * size)) - 1;
  if (!is_privileged) {
    const bool stimulus = page == kItm && offset < 0x80 && (itm_privileged_ >> (offset / 32) & 1) == 0;
    const bool software_interrupt = write && page == kScs && offset == kStir && (bank_[secure].ccr & 2) != 0;
    if (!stimulus && !software_interrupt) return false;
  }
  const bool other_state = page == kScsNonSecure;
  if (other_state && !secure) {
    if (!write) value = 0;
    return true;
  }

  if (page != kScs && page != kScsNonSecure) {
    if (write) {
      write_trace_unit(address, size, value);
    } else {
      value = read_trace_unit(address & ~3u) >> shift & mask;
    }
    return true;
  }
  const bool as_secure = secure && !other_state;
  if (!write) {
    value = read_system(offset, as_secure) >> shift & mask;
    return true;
  }
  if (size != 4) {
    const bool priorities = (offset >= 0x400 && offset < kNvicEnd) || (offset >= kShpr1 && offset <= kShpr3);
    if (!isa_.mainline || (!priorities && offset != kCfsr)) {
      chip_.unsupported(std::format("a {}-byte write to the system register at 0x{:08x} is unpredictable", size, address));
      return true;
    }
    const uint32_t rest = offset == kCfsr ? 0 : read_system(offset, as_secure) & ~(mask << shift);
    value = rest | value << shift;
  }
  write_system(offset, as_secure, value);
  return true;
}

// What system_access() would load from a register that loops wait for.
std::optional<SteadyRegister> CortexM::steady_system(uint32_t address, unsigned size) const {
  if (size != 4 || !privileged()) return std::nullopt;
  const uint32_t page = address >> 12, offset = address & 0xFFC;
  if (page == kDwt && offset == 4 && isa_.mainline) {
    if (!cycle_counter_running()) return SteadyRegister{cycle_counter_, UINT64_MAX};
    return SteadyRegister{cycle_counter_ + static_cast<uint32_t>(cycles()), UINT64_MAX, 1};
  }
  if (page != kScs || (offset != kSystControl && offset != kSystCurrent)) return std::nullopt;

  if (ticks_stopped_) return std::nullopt;  // for as long as the chip likes
  Bank bank = bank_[secure_];
  sync_tick(bank);
  const uint64_t zero = next_zero(bank), divider = tick_divider(bank);
  const uint64_t until_zero = zero == UINT64_MAX ? UINT64_MAX : zero * divider - cycles();
  if (offset == kSystControl) {
    if (bank.tick_counted != 0) return std::nullopt;  // reading clears COUNTFLAG
    return SteadyRegister{bank.tick_control, until_zero};
  }
  if (zero == UINT64_MAX) return SteadyRegister{bank.tick_value, UINT64_MAX};
  if (divider != 1 || bank.tick_value != until_zero) return std::nullopt;  // at 0, about to start again
  return SteadyRegister{bank.tick_value, until_zero + 1, ~0u};
}

uint32_t CortexM::implemented_priority(uint32_t value) const { return value & (0xFF00u >> config_.priority_bits) & 0xFF; }

// ── System Control Space ──────────────────────────────────────────────

uint32_t CortexM::read_system(uint32_t offset, bool secure) {
  Bank& bank = bank_[secure];
  const Bank& shared = bank_[isa_.security];
  // What Non-secure code doesn't see: BusFault, HardFault and NMI, unless given to it.
  const bool faults_visible = secure || !isa_.security || (aircr_ & 0x2000) != 0;
  const auto active_bit = [&](unsigned number) { return uint32_t{is_active(number, secure)}; };
  const auto pending_bit = [&](unsigned number) {
    return bank_[is_banked(number) && secure].pending >> number & 1;
  };

  if (offset >= kNvic && offset < kNvicEnd) return read_nvic(offset, secure);
  if (offset >= kMpu && offset < kMpuEnd) return read_mpu(offset, secure);
  if (offset >= kSau && offset < kSauEnd) return secure ? read_sau(offset) : 0;
  if (offset >= kIdFirst && offset <= kIdLast) {
    return id_register(isa_, config_.has_caches, (offset - kIdFirst) / 4);
  }
  if (offset >= kShpr1 && offset <= kShpr3) {
    uint32_t value = 0;
    for (unsigned byte = 0; byte < 4; ++byte) {
      const unsigned number = offset - kShpr1 + 4 + byte;
      const bool visible = is_banked(number) || (number == kSecureFault ? secure : faults_visible);
      if (visible) value |= (is_banked(number) ? bank : shared).priority[number] << (8 * byte);
    }
    return value;
  }

  switch (offset) {
    case kIctr: return isa_.mainline ? (config_.irq_lines + 31) / 32 - (config_.irq_lines != 0) : 0;
    case kActlr: return actlr_;
    case kSystControl: {
      sync_tick(secure);
      return bank.tick_control | std::exchange(bank.tick_counted, 0) << 16;
    }
    case kSystReload: return bank.tick_reload;
    case kSystCurrent:
      sync_tick(secure);
      return bank.tick_value;
    case kSystCalibration: return uint32_t{config_.systick_ref_divider == 0} << 31 | 1u << 30;
    case kCpuid: return config_.cpuid;
    case kIcsr: {
      bool interrupts = false;
      for (const uint32_t word : irq_pending_) interrupts |= word != 0;
      uint32_t value = ipsr_ | next_ << 12 | uint32_t{interrupts} << 22 | pending_bit(kSysTick) << 26 |
                       pending_bit(kPendSv) << 28;
      if (isa_.mainline && active_count_ <= 1) value |= 1u << 11;  // RETTOBASE
      if (faults_visible) value |= pending_bit(kNmi) << 31;
      return value;
    }
    case kVtor: return config_.has_vtor ? bank.vtor : 0;
    case kAircr: {
      uint32_t value = 0xFA05'0000 | bank.prigroup << 8;
      if (secure) value |= aircr_;
      if (isa_.v8 && faults_visible) value |= 0x2000;
      return value;
    }
    case kScr: return bank.scr | (shared.scr & (secure || (shared.scr & 8) == 0 ? 4 : 0)) | (secure ? shared.scr & 8 : 0);
    case kCcr: return bank.ccr | (faults_visible ? shared.ccr & 0x100 : 0);
    case kShcsr: {
      uint32_t value = 0;
      for (const Handler& handler : kHandlers) {
        const bool v8_only = handler.number == kHardFault || handler.number == kNmi || handler.number == kSecureFault;
        if (v8_only && !isa_.v8) continue;
        if (!is_banked(handler.number) && !(handler.number == kSecureFault ? secure : faults_visible)) continue;
        value |= active_bit(handler.number) << handler.active;
        if (handler.pended != 31) value |= pending_bit(handler.number) << handler.pended;
      }
      if (!isa_.mainline) return value & (1u << 15 | (isa_.v8 ? 0x20'0CA4 : 0));
      value |= bank.mem_fault_enabled << 16 | bank.usage_fault_enabled << 18;
      if (faults_visible) value |= bus_fault_enabled_ << 17;
      if (secure) value |= secure_fault_enabled_ << 19;
      return value;
    }
    case kCpacr: return bank.cpacr;
    case kNsacr: return nsacr_;
    case kDemcr: return demcr_;
    default: break;
  }
  if (!isa_.mainline) return 0;

  switch (offset) {
    case kCfsr:
      return bank.mem_fault_status | (faults_visible ? bus_fault_status_ << 8 : 0) | bank.usage_fault_status << 16;
    case kHfsr: return faults_visible ? hard_fault_status_ : 0;
    case kDfsr: return debug_fault_status_;
    case kMmfar: return bank.mem_fault_address;
    case kBfar: return faults_visible ? bus_fault_address_ : 0;
    case kSfsr: return secure ? secure_fault_status_ : 0;
    case kSfar: return secure ? secure_fault_address_ : 0;
    case kClidr: {
      const uint32_t caches = config_.has_caches ? (config_.dcache_kb != 0) << 1 | (config_.icache_kb != 0) : 0;
      return caches == 0 ? 0 : 0x0900'0000 | caches;
    }
    case kCtr: return config_.has_caches ? 0x8303'C003 : isa_.v8 ? 0x8000'C000 : 0;
    case kCcsidr:
      if (!config_.has_caches || cache_select_ > 1) return 0;
      return cache_select_ == 1 ? cache_size_id(config_.icache_kb, 2) : cache_size_id(config_.dcache_kb, 4);
    case kCsselr: return cache_select_;
    default: break;
  }
  if (config_.has_caches && offset >= kItcmcr && offset <= kAbfsr) return read_m7_control(offset);
  if (isa_.fp == Isa::None) return 0;

  const bool dp = isa_.fp == Isa::Double;
  switch (offset) {
    case kFpccr: {
      constexpr uint32_t kBanked = 0x8000'062B, kSecureOnly = 0x2C00'0080, kFaults = 0x50;
      uint32_t value = (bank.fpccr & kBanked) | (shared.fpccr & ~kBanked);
      if (secure) return value | uint32_t{fp_secure_} << 2;
      return value & ~(isa_.security ? kSecureOnly : 0) & ~(faults_visible ? 0 : kFaults);
    }
    case kFpcar: return bank.fpcar;
    case kFpdscr: return bank.fpdscr;
    case kMvfr0: return dp ? 0x1011'0221 : 0x1011'0021;
    case kMvfr1: return dp ? 0x1200'0011 : 0x1100'0011;
    case kMvfr2: return isa_.fp5 ? 0x40 : 0;
    default: return 0;
  }
}

void CortexM::write_system(uint32_t offset, bool secure, uint32_t value) {
  Bank& bank = bank_[secure];
  Bank& shared = bank_[isa_.security];
  const bool faults_visible = secure || !isa_.security || (aircr_ & 0x2000) != 0;

  if (offset >= kNvic && offset < kNvicEnd) return write_nvic(offset, secure, value);
  if (offset >= kMpu && offset < kMpuEnd) return write_mpu(offset, secure, value);
  if (offset >= kSau && offset < kSauEnd) {
    if (secure) write_sau(offset, value);
    return;
  }
  if (offset >= kShpr1 && offset <= kShpr3) {
    for (unsigned byte = 0; byte < 4; ++byte) {
      const unsigned number = offset - kShpr1 + 4 + byte;
      const bool always = number == kSvCall || number == kPendSv || number == kSysTick;
      const bool configurable = always || (isa_.mainline && (number <= kUsageFault || number == kDebugMonitor ||
                                                              (number == kSecureFault && secure)));
      if (!configurable || (!is_banked(number) && !faults_visible)) continue;
      (is_banked(number) ? bank : shared).priority[number] = implemented_priority(value >> (8 * byte) & 0xFF);
    }
    active_priority_ = active_priority();
    pending_changed();
    return;
  }

  switch (offset) {
    case kActlr: actlr_ = value; return;
    case kSystControl: write_tick_control(secure, value); return;
    case kSystReload:
      sync_tick(secure);
      bank.tick_reload = value & 0xFF'FFFF;
      ticks_changed();
      return;
    case kSystCurrent:
      sync_tick(secure);
      bank.tick_value = bank.tick_counted = 0;
      ticks_changed();
      return;
    case kIcsr:
      if ((value & 1u << 31) != 0 && faults_visible) set_pending(kNmi, targets_secure(kNmi, secure), true);
      if (isa_.v8 && (value & 1u << 30) != 0 && faults_visible) set_pending(kNmi, targets_secure(kNmi, secure), false);
      if ((value & 1u << 28) != 0) set_pending(kPendSv, secure, true);
      if ((value & 1u << 27) != 0) set_pending(kPendSv, secure, false);
      if ((value & 1u << 26) != 0) set_pending(kSysTick, secure, true);
      if ((value & 1u << 25) != 0) set_pending(kSysTick, secure, false);
      return;
    case kVtor:
      if (config_.has_vtor) bank.vtor = value & (isa_.mainline || isa_.v8 ? ~0x7Fu : ~0xFFu);
      return;
    case kAircr: {
      if (value >> 16 != 0x05FA) return;
      if ((value & 3) != 0 && !isa_.v8) {
        chip_.unsupported("AIRCR: VECTRESET and VECTCLRACTIVE are for debuggers");
        return;
      }
      if (isa_.mainline) bank.prigroup = value >> 8 & 7;
      if (secure) aircr_ = value & (isa_.mainline ? 0x6008 : 0x2008);
      if ((value & 4) != 0 && (secure || (aircr_ & 8) == 0)) chip_.request_reset();
      active_priority_ = active_priority();
      pending_changed();
      context_changed();
      return;
    }
    case kScr:
      bank.scr = (bank.scr & 0xC) | (value & 0x12);
      if (secure) shared.scr = (shared.scr & ~0xCu) | (value & 0xC);
      else if ((shared.scr & 8) == 0) shared.scr = (shared.scr & ~4u) | (value & 4);
      return;
    case kCcr: {
      if (!isa_.mainline) return;
      const uint32_t caches = (config_.icache_kb != 0) << 17 | (config_.dcache_kb != 0) << 16;
      const uint32_t writable = isa_.v8 ? 0x41A : config_.has_caches ? 0x1B | caches : 0x21B;
      const uint32_t before = std::exchange(bank.ccr, (bank.ccr & ~writable) | (value & writable));
      if (((before ^ bank.ccr) & 1u << 16) != 0) cache_policy_changed();  // DC
      if (faults_visible) shared.ccr = (shared.ccr & ~0x100u) | (value & 0x100);
      context_changed();
      return;
    }
    case kShcsr:
      for (const Handler& handler : kHandlers) {
        const bool v8_only = handler.number == kHardFault || handler.number == kNmi || handler.number == kSecureFault;
        if (v8_only && !isa_.v8) continue;
        if (!isa_.mainline && !(isa_.v8 && is_banked(handler.number) && handler.number != kMemManage &&
                                handler.number != kUsageFault)) {
          continue;
        }
        if (!is_banked(handler.number) && !(handler.number == kSecureFault ? secure : faults_visible)) continue;
        const bool target = is_banked(handler.number) ? secure : targets_secure(handler.number, secure);
        const bool active = (value >> handler.active & 1) != 0;
        const bool only_clears = handler.number == kHardFault || handler.number == kNmi;
        if (!active || !only_clears) set_active(handler.number, target, active);
        if (handler.pended != 31) set_pending(handler.number, target, (value >> handler.pended & 1) != 0);
      }
      if (isa_.mainline) {
        bank.mem_fault_enabled = value >> 16 & 1;
        bank.usage_fault_enabled = value >> 18 & 1;
        if (faults_visible) bus_fault_enabled_ = value >> 17 & 1;
        if (secure) secure_fault_enabled_ = value >> 19 & 1;
      }
      pending_changed();
      context_changed();
      return;
    case kDemcr:
      if ((value & 1u << 18) != 0) {
        chip_.unsupported("DEMCR.MON_STEP: stepping by the DebugMonitor exception isn't modelled");
        return;
      }
      sync_cycle_counter();
      demcr_ = value & (isa_.mainline ? 0x010B'07F1 : 0x0100'0401);
      restart_cycle_counter();
      if (isa_.mainline) set_pending(kDebugMonitor, targets_secure(kDebugMonitor, secure), (value >> 17 & 1) != 0);
      return;
    default: break;
  }
  if (!isa_.mainline) return;

  switch (offset) {
    case kCfsr:
      bank.mem_fault_status &= ~(value & 0xFF);
      if (faults_visible) bus_fault_status_ &= ~(value >> 8 & 0xFF);
      bank.usage_fault_status &= ~(value >> 16);
      return;
    case kHfsr:
      if (faults_visible) hard_fault_status_ &= ~value;
      return;
    case kDfsr: debug_fault_status_ &= ~value; return;
    case kMmfar: bank.mem_fault_address = value; return;
    case kBfar:
      if (faults_visible) bus_fault_address_ = value;
      return;
    case kSfsr:
      if (secure) secure_fault_status_ &= ~value;
      return;
    case kSfar:
      if (secure) secure_fault_address_ = value;
      return;
    case kCsselr: cache_select_ = config_.has_caches ? value & 0xF : 0; return;
    case kCpacr:
      if (isa_.fp == Isa::None) return;
      bank.cpacr = value & 0x00F0'0000;
      context_changed();
      return;
    case kNsacr:
      if (!secure || isa_.fp == Isa::None) return;
      nsacr_ = value & 0xC00;
      context_changed();
      return;
    case kStir: {
      const uint32_t line = value & 0x1FF;
      if (line < config_.irq_lines && (interrupt_mask(line / 32, secure) >> (line % 32) & 1) != 0) {
        set_pending(kFirstIrq + line, false, true);
      }
      return;
    }
    default: break;
  }
  if (config_.has_caches && offset >= kIciallu && offset <= kBpiall) return maintain_caches(offset, value);
  if (config_.has_caches && offset >= kItcmcr && offset <= kAbfsr) return write_m7_control(offset, value);
  if (isa_.fp == Isa::None) return;

  switch (offset) {
    case kFpccr: {
      const uint32_t banked = isa_.v8 ? 0x8000'062B : 0x8000'002B;
      uint32_t common = isa_.v8 ? 0x5000'0150 : 0x4000'0150;
      if (secure) common |= 0x2C00'0080;
      if (!secure && isa_.security) {
        if ((shared.fpccr >> 29 & 1) != 0) common &= ~0x4000'0000u;  // LSPENS
        if ((shared.fpccr >> 27 & 1) != 0) common &= ~0x1000'0000u;  // CLRONRETS
        if (!faults_visible) common &= ~0x50u;
      }
      bank.fpccr = (bank.fpccr & ~banked) | (value & banked);
      shared.fpccr = (shared.fpccr & ~common) | (value & common);
      if (secure) fp_secure_ = (value & 4) != 0;
      context_changed();
      return;
    }
    case kFpcar: bank.fpcar = value & ~7u; return;
    case kFpdscr: bank.fpdscr = value & 0x07C0'0000; return;
    default: return;
  }
}

// ── The Cortex-M7's caches, TCMs and ports ────────────────────────────

uint32_t CortexM::read_m7_control(uint32_t offset) const {
  switch (offset) {
    case kItcmcr: return config_.itcm_kb == 0 ? 0 : (tcm_control(config_.itcm_kb) & ~1u) | itcm_control_;
    case kDtcmcr: return tcm_control(config_.dtcm_kb);
    case kAhbpcr: return peripheral_port_control_;
    case kCacr: return cache_control_;
    case kAhbscr: return bus_slave_control_;
    default: return 0;  // ABFSR: bus errors are precise here
  }
}

void CortexM::write_m7_control(uint32_t offset, uint32_t value) {
  const auto must_stay = [&](const char* name, uint32_t enabled) {
    if ((enabled & 1) == 0 || (value & 1) != 0) return;
    chip_.unsupported(std::format("{} 0x{:x}: turning it off isn't modelled", name, value));
  };
  switch (offset) {
    // Read-modify-write and retry are for ECC, which finds no errors here.
    case kItcmcr: {
      if (config_.itcm_kb == 0) return;
      const uint32_t before = std::exchange(itcm_control_, value & 7);
      if (((before ^ itcm_control_) & 1) == 0) return;
      views_stale_ = true;  // direct accesses, code and windows of translated code
      cut();
      return;
    }
    case kDtcmcr: return must_stay("DTCMCR", tcm_control(config_.dtcm_kb));
    case kAhbpcr: return must_stay("AHBPCR", peripheral_port_control_);
    case kCacr:
      if (std::exchange(cache_control_, value & 7) != (value & 7)) cache_policy_changed();
      return;
    case kAhbscr: bus_slave_control_ = value & 0xFFFF; return;
    default: return;
  }
}

void CortexM::maintain_caches(uint32_t offset, uint32_t value) {
  using enum CacheCheck::Upkeep;
  if (!cache_check_) return;
  switch (offset) {
    case kDcimvac: return cache_check_->by_address(Invalidate, value);
    case kDccmvau:
    case kDccmvac: return cache_check_->by_address(Clean, value);
    case kDccimvac: return cache_check_->by_address(CleanAndInvalidate, value);
    case kDcisw: return cache_check_->by_set_and_way(Invalidate, value);
    case kDccsw: return cache_check_->by_set_and_way(Clean, value);
    case kDccisw: return cache_check_->by_set_and_way(CleanAndInvalidate, value);
    default: return;
  }
}

// ── NVIC ──────────────────────────────────────────────────────────────

uint32_t CortexM::interrupt_mask(unsigned word, bool secure) const {
  if (word >= kWords || config_.irq_lines <= 32 * word) return 0;
  const unsigned here = config_.irq_lines - 32 * word;
  const uint32_t exist = here >= 32 ? ~0u : (1u << here) - 1;
  return !isa_.security || secure ? exist : exist & irq_non_secure_[word];
}

uint32_t CortexM::read_nvic(uint32_t offset, bool secure) const {
  if (offset >= 0x400) {
    uint32_t value = 0;
    for (unsigned byte = 0; byte < 4; ++byte) {
      const unsigned line = offset - 0x400 + byte;
      if ((interrupt_mask(line / 32, secure) >> (line % 32) & 1) != 0) {
        value |= uint32_t{irq_priority_[line]} << (8 * byte);
      }
    }
    return value;
  }
  const unsigned word = (offset & 0x7F) / 4;
  const uint32_t mask = interrupt_mask(word, secure);
  if (mask == 0) return 0;
  switch (offset & ~0x7Fu) {
    case 0x100:
    case 0x180: return irq_enabled_[word] & mask;
    case 0x200:
    case 0x280: return irq_pending_[word] & mask;
    case 0x300: return isa_.mainline || isa_.v8 ? irq_active_[word] & mask : 0;
    case 0x380: return secure ? irq_non_secure_[word] & mask : 0;
    default: return 0;
  }
}

void CortexM::write_nvic(uint32_t offset, bool secure, uint32_t value) {
  if (offset >= 0x400) {
    for (unsigned byte = 0; byte < 4; ++byte) {
      const unsigned line = offset - 0x400 + byte;
      if ((interrupt_mask(line / 32, secure) >> (line % 32) & 1) != 0) {
        irq_priority_[line] = static_cast<uint8_t>(implemented_priority(value >> (8 * byte) & 0xFF));
      }
    }
    active_priority_ = active_priority();
    pending_changed();
    return;
  }
  const unsigned word = (offset & 0x7F) / 4;
  value &= interrupt_mask(word, secure);
  if (value == 0 && (offset & ~0x7Fu) != 0x380) return;
  switch (offset & ~0x7Fu) {
    case 0x100: irq_enabled_[word] |= value; break;
    case 0x180: irq_enabled_[word] &= ~value; break;
    case 0x200:
      if ((bank_[secure].scr & 0x10) != 0 && (value & ~irq_pending_[word]) != 0) event_ = true;  // SEVONPEND
      for (uint32_t newly = value & ~irq_pending_[word]; newly != 0 && exceptions_ != nullptr; newly &= newly - 1) {
        exceptions_->pended(kFirstIrq + 32 * word + static_cast<unsigned>(std::countr_zero(newly)));
      }
      irq_pending_[word] |= value;
      break;
    case 0x280: irq_pending_[word] &= ~(value & ~(irq_level_[word] & ~irq_active_[word])); break;
    case 0x380:
      if (!secure || interrupt_mask(word, true) == 0) return;
      irq_non_secure_[word] = value;
      active_priority_ = active_priority();
      break;
    default: return;
  }
  pending_changed();
}

// ── MPU and SAU ───────────────────────────────────────────────────────

uint32_t CortexM::read_mpu(uint32_t offset, bool secure) const {
  const Bank& bank = bank_[secure];
  if (config_.mpu_regions == 0) return 0;
  switch (offset - kMpu) {
    case 0x00: return config_.mpu_regions << 8;
    case 0x04: return bank.mpu_control;
    case 0x08: return bank.mpu_region;
    case 0x30:
    case 0x34: return isa_.v8 ? bank.mair[(offset - kMpu - 0x30) / 4] : 0;
    default: break;
  }
  if (offset - kMpu > 0x28) return 0;
  const unsigned alias = (offset - kMpu - 0x0C) / 8;
  const unsigned region = isa_.v8 && alias != 0 ? (bank.mpu_region & ~3u) + alias : bank.mpu_region;
  if (region >= config_.mpu_regions) return 0;
  if ((offset & 4) == 0) return bank.mpu_attributes[region];
  return bank.mpu_base[region] | (isa_.v8 ? 0 : region);
}

void CortexM::write_mpu(uint32_t offset, bool secure, uint32_t value) {
  Bank& bank = bank_[secure];
  if (config_.mpu_regions == 0) return;
  const auto check_region = [&](unsigned region) {
    if (region < config_.mpu_regions) return true;
    chip_.unsupported(std::format("MPU region {}: the core has {}", region, config_.mpu_regions));
    return false;
  };
  // It takes effect before the next instruction.
  const auto set = [&](uint32_t& rule, uint32_t to) {
    if (std::exchange(rule, to) == to) return;
    rules_stale_ = true;
    cut();
  };
  switch (offset - kMpu) {
    case 0x00: return;
    case 0x04: set(bank.mpu_control, value & 7); return;
    case 0x08:
      if (check_region(value & 0xFF)) bank.mpu_region = value & 0xFF;
      return;
    case 0x30:
    case 0x34:
      if (isa_.v8) set(bank.mair[(offset - kMpu - 0x30) / 4], value);
      return;
    default: break;
  }
  if (offset - kMpu > 0x28) return;
  const unsigned alias = (offset - kMpu - 0x0C) / 8;
  if (isa_.v8) {
    const unsigned region = alias != 0 ? (bank.mpu_region & ~3u) + alias : bank.mpu_region;
    if (!check_region(region)) return;
    set(((offset & 4) == 0 ? bank.mpu_attributes : bank.mpu_base)[region], value);
    return;
  }
  if (alias != 0 && !isa_.mainline) return;
  if ((offset & 4) != 0) {
    if ((value & 0x10) != 0) {  // VALID: the region is in the value
      if (!check_region(value & 15)) return;
      bank.mpu_region = value & 15;
    }
    set(bank.mpu_base[bank.mpu_region], value & ~31u);
    return;
  }
  const uint32_t size = value >> 1 & 31, access = value >> 24 & 7;
  const bool enabled = (value & 1) != 0;
  if (enabled && (size < (isa_.mainline ? 4u : 7u) || (size < 7 && (value & 0xFF00) != 0) || access == 4)) {
    chip_.unsupported(std::format("MPU_RASR 0x{:08x} is unpredictable", value));
    return;
  }
  set(bank.mpu_attributes[bank.mpu_region], value & 0x173F'FF3F);
}

uint32_t CortexM::read_sau(uint32_t offset) const {
  switch (offset - kSau) {
    case 0x00: return sau_control_;
    case 0x04: return config_.sau_regions;
    case 0x08: return sau_region_;
    case 0x0C: return sau_region_ < config_.sau_regions ? sau_base_[sau_region_] : 0;
    case 0x10: return sau_region_ < config_.sau_regions ? sau_limit_[sau_region_] : 0;
    default: return 0;
  }
}

void CortexM::write_sau(uint32_t offset, uint32_t value) {
  views_stale_ = true;
  cut();
  switch (offset - kSau) {
    case 0x00: sau_control_ = value & 3; return;
    case 0x08: sau_region_ = value & 0xFF; return;
    case 0x0C:
      if (sau_region_ < config_.sau_regions) sau_base_[sau_region_] = value & ~31u;
      return;
    case 0x10:
      if (sau_region_ < config_.sau_regions) sau_limit_[sau_region_] = value & ~0x1Cu;
      return;
    default: return;
  }
}

// ── DWT and ITM ───────────────────────────────────────────────────────

// DWT_CYCCNT is computed when read: while it counts, `cycle_counter_` is what
// to add to the cycles since reset.
void CortexM::sync_cycle_counter() {
  if (cycle_counter_running()) cycle_counter_ += static_cast<uint32_t>(cycles());
}
void CortexM::restart_cycle_counter() {
  if (cycle_counter_running()) cycle_counter_ -= static_cast<uint32_t>(cycles());
}

void CortexM::report(uint32_t address, std::string text) { chip_.trace("warning", address, config_.name + ": " + std::move(text)); }

uint32_t CortexM::read_trace_unit(uint32_t address) {
  const uint32_t offset = address & 0xFFF;
  if (address >> 12 == kDwt) {
    const bool counts = isa_.mainline;
    // No comparators, trace packets, external triggers or profiling counters.
    if (offset == 0) return counts ? 0x0D00'0000 | cycle_counter_enabled_ : 0x0F00'0000;
    if (offset == 4 && counts) {
      return cycle_counter_running() ? cycle_counter_ + static_cast<uint32_t>(cycles()) : cycle_counter_;
    }
    if (offset == 0x1C) return 0xFFFF'FFFF;  // PCSR: not to be sampled
    if (offset == 0xFB4 && config_.has_caches) return trace_unlocked_ ? 1 : 3;  // LSR
    return 0;
  }
  if (address >> 12 != kItm) return 0;
  if (offset < 0x80) return 1;  // a stimulus port always has room
  if (offset == 0xE00) return itm_enabled_;
  if (offset == 0xE40) return itm_privileged_;
  if (offset == 0xE80) return itm_control_;
  return 0;
}

void CortexM::write_trace_unit(uint32_t address, unsigned size, uint32_t value) {
  const uint32_t offset = address & 0xFFF;
  if (address >> 12 == kDwt && isa_.mainline) {
    // The Cortex-M7's ignores software until it is unlocked through LAR.
    const bool locked = config_.has_caches && !trace_unlocked_;
    if (offset == 0xFB0 && config_.has_caches) {
      trace_unlocked_ = value == 0xC5AC'CE55;
    } else if (locked) {
      if (std::exchange(said_trace_locked_, true)) return;
      report(address, "a write to DWT is ignored: it is locked until DWT->LAR is 0xC5ACCE55");
    } else if (offset == 0) {
      sync_cycle_counter();
      cycle_counter_enabled_ = value & 1;
      restart_cycle_counter();
    } else if (offset == 4) {
      cycle_counter_ = value;
      restart_cycle_counter();
    }
    return;
  }
  if (address >> 12 != kItm) return;
  if (offset < 0x80) {
    const bool on = (demcr_ >> 24 & 1) != 0 && (itm_control_ & 1) != 0 && (itm_enabled_ >> (offset / 4) & 1) != 0;
    if (!on || offset / 4 != 0) return;  // port 0 is text, by convention
    for (unsigned byte = 0; byte < size; ++byte) console(static_cast<char>(value >> (8 * byte)));
  } else if (offset == 0xE00) {
    itm_enabled_ = value;
  } else if (offset == 0xE40) {
    itm_privileged_ = value & 15;
  } else if (offset == 0xE80) {
    itm_control_ = value & 0x007F'0F1F;
  }
}

}  // namespace costar::target::arm
