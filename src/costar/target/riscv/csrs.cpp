#include <array>
#include <format>
#include <utility>

#include "costar/target/riscv/hart.hpp"

namespace costar::target::riscv {

namespace {

enum Csr : uint32_t {
  kFflags = 0x001, kFrm = 0x002, kFcsr = 0x003,
  kMstatus = 0x300, kMisa = 0x301, kMedeleg = 0x302, kMideleg = 0x303,
  kMie = 0x304, kMtvec = 0x305, kMcounteren = 0x306, kMenvcfg = 0x30A,
  kMstatush = 0x310, kMenvcfgh = 0x31A, kMcountinhibit = 0x320, kMhpmevent3 = 0x323, kMhpmevent31 = 0x33F,
  kMscratch = 0x340, kMepc = 0x341, kMcause = 0x342, kMtval = 0x343, kMip = 0x344,
  kPmpcfg0 = 0x3A0, kPmpaddr0 = 0x3B0,
  // The CLIC's; mintstatus was 0x346 in the drafts before February 2023.
  kMtvt = 0x307, kMnxti = 0x345, kOldMintstatus = 0x346, kMintthresh = 0x347, kMscratchcsw = 0x348, kMscratchcswl = 0x349,
  kMiselect = 0x350, kMireg = 0x351, kMireg2 = 0x352, kMintstatus = 0xFB1,
  // VexRiscv's ExternalInterruptArrayPlugin and DBusCachedPlugin.
  kVexInterruptMask = 0xBC0, kVexInterruptsPending = 0xFC0, kVexDataCache = 0xCC0,
  // Andes'.
  kMxstatus = 0x7C4, kMcacheCtl = 0x7CA, kMmiscCtl = 0x7D0,
  kTselect = 0x7A0, kTdata1 = 0x7A1, kTdata2 = 0x7A2, kTdata3 = 0x7A3, kTinfo = 0x7A4,
  kMcycle = 0xB00, kMinstret = 0xB02, kMhpmcounter31 = 0xB1F,
  kCycle = 0xC00, kTime = 0xC01, kInstret = 0xC02, kHpmcounter31 = 0xC1F,
  kMvendorid = 0xF11, kMarchid = 0xF12, kMimpid = 0xF13, kMhartid = 0xF14, kMconfigptr = 0xF15,
};
constexpr uint32_t kUpperHalf = 0x80;  // added to a counter's number

constexpr uint32_t kInterruptEnables = 0xFFFF'0000 | 1u << kSoftwareInterrupt | 1u << kTimerInterrupt |
                                       1u << kExternalInterrupt;

constexpr bool within(uint32_t number, uint32_t first, uint32_t last) { return number >= first && number <= last; }

struct NamedCsr {
  const char* name;
  uint32_t number;
};
constexpr std::array kDebuggerCsrs = {
    NamedCsr{"mstatus", kMstatus}, NamedCsr{"misa", kMisa},       NamedCsr{"mie", kMie},
    NamedCsr{"mtvec", kMtvec},     NamedCsr{"mscratch", kMscratch}, NamedCsr{"mepc", kMepc},
    NamedCsr{"mcause", kMcause},   NamedCsr{"mtval", kMtval},     NamedCsr{"mip", kMip},
    NamedCsr{"mcycle", kMcycle},   NamedCsr{"mcycleh", kMcycle + kUpperHalf},
    NamedCsr{"minstret", kMinstret}, NamedCsr{"minstreth", kMinstret + kUpperHalf},
};

constexpr unsigned kPcIndex = 32, kFirstFloatIndex = 33;

}  // namespace

// ── The instructions ──────────────────────────────────────────────────

Next Hart::access_csr(const Insn& insn, uint32_t operand, CsrOp op, bool writes) {
  const auto number = static_cast<uint32_t>(insn.imm);
  const auto lowest_privilege = number >> 8 & 3;
  const bool read_only = number >> 10 == 3;
  const bool allowed = static_cast<uint32_t>(privilege_) >= lowest_privilege && !(writes && read_only);
  if (allowed && hazard3_irqs_ && Hazard3Irqs::has(number)) {
    state_.x[insn.rd] = hazard3_irqs_->access(number, operand, op, writes, mie_);
    interrupts_changed();
    return leave_ ? Next::Leave : Next::Sequential;
  }
  if (allowed && clic_ != nullptr) {
    const bool from_user = (state_.mstatus & mstatus::kMpp) == 0;
    const bool crosses_levels = (clic_state_.previous_level == 0) != (clic_state_.level == 0);
    if (number == kMnxti) return access_next_interrupt(insn, operand, op, writes);
    if (number == kMscratchcsw) return swap_scratch(insn, operand, op, from_user);
    if (number == kMscratchcswl) return swap_scratch(insn, operand, op, crosses_levels);
  }
  const std::optional<uint32_t> old = allowed ? read_csr(number) : std::nullopt;
  if (!old) return raise(Cause::IllegalInstruction, insn.bits);
  if (writes) {
    const uint32_t value = op == CsrOp::Write ? operand : op == CsrOp::Set ? *old | operand : *old & ~operand;
    write_csr(number, value);
  }
  state_.x[insn.rd] = *old;
  return leave_ || interrupt_ready() ? Next::Leave : Next::Sequential;
}

// mnxti: the vector of the next interrupt that a handler can serve before it
// returns.  An instruction that writes also starts serving it, and what it
// sets or clears are bits of mstatus.
Next Hart::access_next_interrupt(const Insn& insn, uint32_t operand, CsrOp op, bool writes) {
  const bool immediate = (insn.bits >> 14 & 1) != 0;
  const bool defined = op == CsrOp::Set || (op == CsrOp::Clear && immediate);
  if (!defined) {
    chip_.unsupported(std::format("mnxti at 0x{:08x}: only csrr, csrrs, csrrsi and csrrci are defined for it", state_.pc));
    return Next::Leave;
  }
  const uint32_t bits = operand & 0x1F;
  if (writes) write_mstatus(op == CsrOp::Set ? state_.mstatus | bits : state_.mstatus & ~bits);

  const Clic::Choice& next = clic_->choice();
  const unsigned interrupted_level = writes && !immediate ? operand >> 16 & 0xFF : clic_state_.previous_level;
  const bool available = clic_mode() && !next.vectored && next.level > interrupted_level && next.level > clic_state_.threshold;
  const uint32_t vector = available ? clic_state_.mtvt + 4 * next.interrupt : 0;
  if (available && writes && bits != 0) {
    clic_state_.level = next.level;
    mcause_ = 1u << 31 | next.interrupt;
    clic_->claim(next.interrupt);
  }
  state_.x[insn.rd] = vector;
  return leave_ || interrupt_ready() ? Next::Leave : Next::Sequential;
}

// mscratchcsw and mscratchcswl: exchange a register with mscratch if the trap
// came from another stack.
Next Hart::swap_scratch(const Insn& insn, uint32_t operand, CsrOp op, bool differs) {
  const bool defined = op == CsrOp::Write && insn.rs1 != 0 && insn.rd != kNoRegister && (insn.bits >> 14 & 1) == 0;
  if (!defined) {
    chip_.unsupported(std::format("mscratchcsw at 0x{:08x}: only csrrw with two registers is defined for it", state_.pc));
    return Next::Leave;
  }
  state_.x[insn.rd] = differs ? std::exchange(mscratch_, operand) : operand;
  return Next::Sequential;
}

// ── Registers ─────────────────────────────────────────────────────────

// nullopt: there is no such CSR, or not for the current privilege level.
std::optional<uint32_t> Hart::read_csr(uint32_t number) const {
  switch (number) {
    case kFflags:
    case kFrm:
    case kFcsr: return read_float_csr(number);

    case kMstatus: {
      const bool dirty = (state_.mstatus & mstatus::kFs) == mstatus::kFs;
      return state_.mstatus | (dirty ? mstatus::kSd : 0);
    }
    case kMisa: return isa_.misa();
    case kMedeleg:
    case kMideleg:
      if (legacy_delegation_) return 0;
      return std::nullopt;
    case kMie: return clic_mode() ? 0 : mie_;
    case kMip: return clic_mode() ? 0 : lines_;
    case kMtvec: return mtvec_;
    case kMscratch: return mscratch_;
    case kMepc: return mepc_ & (isa_.zca ? ~1u : ~3u);
    case kMcause: {
      if (!clic_mode()) return mcause_;
      const uint32_t mpp = (state_.mstatus & mstatus::kMpp) != 0 ? 3 : 0, mpie = (state_.mstatus & mstatus::kMpie) != 0;
      return mcause_ | uint32_t{clic_state_.table_fault} << 30 | mpp << 28 | mpie << 27 | uint32_t{clic_state_.previous_level} << 16;
    }
    case kMtval: return mtval_;
    case kMstatush: return 0;
    case kMcountinhibit: return uint32_t{mcycle_.stopped} | uint32_t{minstret_.stopped} << 2;

    case kMcounteren:
    case kMenvcfg:
    case kMenvcfgh:
      if (!isa_.user) return std::nullopt;
      return number == kMcounteren ? mcounteren_ : number == kMenvcfg ? menvcfg_ : 0;

    // No triggers: this is how firmware finds out.
    case kTselect:
    case kTdata1:
    case kTdata2:
    case kTdata3: return 0;
    case kTinfo: return 1;

    case kMvendorid: return mvendorid_;
    case kMarchid: return marchid_;
    case kMimpid: return mimpid_;
    case kMhartid: return mhartid_;
    case kMconfigptr: return 0;
  }
  if (within(number, kMhpmevent3, kMhpmevent31)) return 0;
  const unsigned pmp_registers = pmp_.regions() == 0 ? 0 : pmp_.regions() <= 16 ? 16 : 64;
  if (number - kPmpcfg0 < pmp_registers / 4) return pmp_.read_config(number - kPmpcfg0);
  if (number - kPmpaddr0 < pmp_registers) return pmp_.read_address(number - kPmpaddr0);

  const uint32_t counter = number & ~kUpperHalf;
  const auto half = [&](uint64_t value) { return static_cast<uint32_t>(number == counter ? value : value >> 32); };
  if (counter == kMcycle) return half(read_counter(mcycle_, cycles_));
  if (counter == kMinstret) return half(read_counter(minstret_, retired()));
  if (within(counter, kMinstret + 1, kMhpmcounter31)) return 0;
  if (within(counter, kCycle, kHpmcounter31)) {
    const std::optional<uint64_t> value = read_user_counter(counter);
    if (value) return half(*value);
  }
  if (const auto value = isa_.xvexriscv ? read_vex_csr(number) : std::nullopt) return value;
  if (const auto value = isa_.xandes ? read_andes_csr(number) : std::nullopt) return value;
  return clic_ != nullptr ? read_clic_csr(number) : std::nullopt;
}

std::optional<uint32_t> Hart::read_clic_csr(uint32_t number) const {
  switch (number) {
    case kMtvt: return clic_state_.mtvt;
    case kMintstatus:
    case kOldMintstatus: return uint32_t{clic_state_.level} << 24;
    case kMintthresh: return clic_state_.threshold;
    case kMiselect: return clic_state_.miselect;
    case kMireg: return clic_->read_indirect(clic_state_.miselect, 1);
    case kMireg2: return clic_->read_indirect(clic_state_.miselect, 2);
    default: return std::nullopt;
  }
}

std::optional<uint32_t> Hart::read_float_csr(uint32_t number) const {
  const bool off = (state_.mstatus & mstatus::kFs) == 0;
  if (!isa_.f || off) return std::nullopt;
  if (number == kFflags) return state_.fflags;
  if (number == kFrm) return state_.frm;
  return uint32_t{state_.frm} << 5 | state_.fflags;
}

std::optional<uint64_t> Hart::read_user_counter(uint32_t number) const {
  const bool hidden = privilege_ == Privilege::User && (mcounteren_ >> (number - kCycle) & 1) == 0;
  if (hidden) return std::nullopt;
  if (number == kCycle) return read_counter(mcycle_, cycles_);
  if (number == kInstret) return read_counter(minstret_, retired());
  if (number != kTime) return 0;
  if (!time_csr_ || timer_ == nullptr) return std::nullopt;
  return timer_->time();
}

void Hart::write_csr(uint32_t number, uint32_t value) {
  switch (number) {
    case kFflags: state_.fflags = value & 0x1F; break;
    case kFrm: state_.frm = value & 7; break;
    case kFcsr:
      state_.fflags = value & 0x1F;
      state_.frm = value >> 5 & 7;
      break;

    case kMstatus: write_mstatus(value); return;
    case kMie:
      if (!clic_mode()) mie_ = value & kInterruptEnables;
      return;
    case kMtvec: {
      constexpr uint32_t kClicAlignment = 64;
      const uint32_t mode = value & 3;
      if (mode <= 1) {
        mtvec_ = value;
        clic_state_.previous_level = 0;
        clic_state_.table_fault = false;
      } else if (mode == 3 && clic_ != nullptr) {
        mtvec_ = (value & ~(kClicAlignment - 1)) | mode;
      }
      return;
    }
    case kMscratch: mscratch_ = value; return;
    case kMepc: mepc_ = value & ~1u; return;
    case kMcause: write_mcause(value); return;
    case kMtval: mtval_ = value; return;
    case kMcounteren: mcounteren_ = value; return;
    case kMenvcfg: menvcfg_ = value & 1; return;  // FIOM: fences order everything here anyway
    case kMcountinhibit:
      stop_counter(mcycle_, cycles_, (value & 1) != 0);
      stop_counter(minstret_, retired(), (value & 4) != 0);
      return;
  }
  if (number <= kFcsr) {
    state_.mstatus |= mstatus::kFs;
    return;
  }
  if (number - kPmpcfg0 < 16 || number - kPmpaddr0 < 64) {
    if (number < kPmpaddr0) {
      pmp_.write_config(number - kPmpcfg0, value);
    } else {
      pmp_.write_address(number - kPmpaddr0, value);
    }
    flush_tlbs();
    leave_ = true;  // the next instruction may no longer be executable
    return;
  }
  const uint32_t counter = number & ~kUpperHalf;
  const unsigned shift = number == counter ? 0 : 32;
  if (counter == kMcycle) write_counter(mcycle_, cycles_, shift, value);
  if (counter == kMinstret) write_counter(minstret_, retired(), shift, value);
  if (isa_.xvexriscv) write_vex_csr(number, value);
  if (isa_.xandes) write_andes_csr(number, value);
  if (clic_ != nullptr) write_clic_csr(number, value);
}

void Hart::write_clic_csr(uint32_t number, uint32_t value) {
  switch (number) {
    case kMtvt: clic_state_.mtvt = value & ~63u; return;
    case kMintthresh: clic_state_.threshold = static_cast<uint8_t>(value); return;
    case kMiselect: clic_state_.miselect = value; return;
    case kMireg: clic_->write_indirect(clic_state_.miselect, 1, value); return;
    case kMireg2: clic_->write_indirect(clic_state_.miselect, 2, value); return;
  }
}

// In CLIC mode it has mstatus.MPP and MPIE, too, to be saved with one read.
void Hart::write_mcause(uint32_t value) {
  if (!clic_mode()) {
    mcause_ = value;
    return;
  }
  constexpr uint32_t kInterruptAndCode = 0x8000'0FFF;
  mcause_ = value & kInterruptAndCode;
  clic_state_.previous_level = static_cast<uint8_t>(value >> 16);
  clic_state_.table_fault = clic_->vectoring() && (value >> 30 & 1) != 0;
  uint32_t status = state_.mstatus & ~(mstatus::kMpp | mstatus::kMpie);
  status |= (value >> 28 & 3) * (mstatus::kMpp / 3);
  status |= (value >> 27 & 1) * mstatus::kMpie;
  write_mstatus(status);
}

void Hart::write_mstatus(uint32_t value) {
  uint32_t writable = mstatus::kMie | mstatus::kMpie;
  if (isa_.f) writable |= mstatus::kFs;
  if (isa_.user) writable |= mstatus::kMprv | mstatus::kTw;
  const uint32_t mpp = value & mstatus::kMpp;
  const bool mpp_exists = mpp == 0 || mpp == mstatus::kMpp;
  if (isa_.user && mpp_exists) writable |= mstatus::kMpp;
  state_.mstatus = (state_.mstatus & ~writable) | (value & writable);
  select_tlbs();
}

// ── VexRiscv ──────────────────────────────────────────────────────────

// Its source masks what is pending before anyone reads it.
std::optional<uint32_t> Hart::read_vex_csr(uint32_t number) const {
  switch (number) {
    case kVexInterruptMask: return vex_interrupts_.mask;
    case kVexInterruptsPending: return vex_interrupts_.pending();
    case kVexDataCache: return 0;  // of a way and a line: firmware that flushes them one by one is done at once
    default: return std::nullopt;
  }
}

void Hart::write_vex_csr(uint32_t number, uint32_t value) {
  if (number != kVexInterruptMask) return;
  vex_interrupts_.mask = value;
  interrupts_changed();
}

// ── Andes V5 ──────────────────────────────────────────────────────────

std::optional<uint32_t> Hart::read_andes_csr(uint32_t number) const {
  switch (number) {
    case kMcacheCtl: return andes_.cache;
    case kMmiscCtl: return andes_.miscellaneous;
    case kMxstatus: return 0;  // no throttling (PFT_EN), and no errors in caches (DME)
    default: return std::nullopt;
  }
}

// Caches, prefetching and prediction only remember that they are on.
void Hart::write_andes_csr(uint32_t number, uint32_t value) {
  // Bits 0 to 10 and DC_WAROUND.  DC_COHEN stays 0: there is no coherence
  // manager, or firmware would wait for its DC_COHSTA.
  constexpr uint32_t kCacheWritable = 0x67FF;
  // VEC_PLIC stays 0: the PLIC has no vectored mode.
  constexpr uint32_t kCompatible = 1 << 2, kNonBlockingLoads = 1 << 8;
  constexpr uint32_t kMiscellaneousWritable =
      kCompatible | AndesControl::kBranchPrediction | AndesControl::kMisaligned | kNonBlockingLoads;
  if (number == kMcacheCtl) andes_.cache = value & kCacheWritable;
  if (number != kMmiscCtl) return;
  const bool misaligned = misaligned_allowed();
  andes_.miscellaneous = value & kMiscellaneousWritable;
  if (misaligned_allowed() != misaligned) forget_loops();  // a turn that went well may trap now
}

// ── Counters ──────────────────────────────────────────────────────────

uint64_t Hart::read_counter(const Counter& counter, uint64_t counted) const {
  return counter.stopped ? counter.value : counter.value + counted;
}

// The next instruction sees exactly what is written, and the other half as it
// was: writing takes the place of counting the instruction that does it.
void Hart::write_counter(Counter& counter, uint64_t counted, unsigned shift, uint32_t value) {
  const uint64_t now = read_counter(counter, counted);
  const uint64_t written = (now & ~(uint64_t{0xFFFF'FFFF} << shift)) | uint64_t{value} << shift;
  counter.value = counter.stopped ? written : written - (counted + 1);
}

// From the next instruction on.
void Hart::stop_counter(Counter& counter, uint64_t counted, bool stopped) {
  const uint64_t counted_next = counted + 1;
  const uint64_t now = read_counter(counter, counted_next);
  counter.stopped = stopped;
  counter.value = stopped ? now : now - counted_next;
}

// ── For debuggers ─────────────────────────────────────────────────────

void Hart::name_registers() {
  constexpr std::array kIntegers = {"zero", "ra", "sp", "gp", "tp",  "t0",  "t1", "t2", "s0", "s1", "a0",
                                    "a1",   "a2", "a3", "a4", "a5",  "a6",  "a7", "s2", "s3", "s4", "s5",
                                    "s6",   "s7", "s8", "s9", "s10", "s11", "t3", "t4", "t5", "t6"};
  constexpr std::array kFloats = {"ft0", "ft1", "ft2",  "ft3",  "ft4", "ft5", "ft6",  "ft7",  "fs0",  "fs1", "fa0",
                                  "fa1", "fa2", "fa3",  "fa4",  "fa5", "fa6", "fa7",  "fs2",  "fs3",  "fs4", "fs5",
                                  "fs6", "fs7", "fs8",  "fs9",  "fs10", "fs11", "ft8", "ft9", "ft10", "ft11"};
  for (const char* name : kIntegers) registers_.push_back({name, 32});
  registers_.push_back({"pc", 32});
  if (isa_.f) {
    for (const char* name : kFloats) registers_.push_back({name, isa_.d ? 64u : 32u});
    for (const auto& [name, number] : {NamedCsr{"fflags", kFflags}, {"frm", kFrm}, {"fcsr", kFcsr}}) {
      registers_.push_back({name, 32});
      register_csrs_.push_back(number);
    }
  }
  for (const auto& [name, number] : kDebuggerCsrs) {
    registers_.push_back({name, 32});
    register_csrs_.push_back(number);
  }
  registers_.push_back({"priv", 8});
}

uint64_t Hart::read_register(size_t index) const {
  if (index < kPcIndex) return state_.x[index];
  if (index == kPcIndex) return state_.pc;
  if (index == registers_.size() - 1) return static_cast<uint64_t>(privilege_);
  const size_t first_csr = registers_.size() - 1 - register_csrs_.size();
  if (index >= first_csr) return read_csr(register_csrs_.at(index - first_csr)).value_or(0);
  return state_.f[index - kFirstFloatIndex];
}

void Hart::write_register(size_t index, uint64_t value) {
  const auto word = static_cast<uint32_t>(value);
  if (index == 0) return;
  if (index < kPcIndex) {
    state_.x[index] = word;
  } else if (index == kPcIndex) {
    state_.pc = word & ~1u;
  } else if (index == registers_.size() - 1) {
    if (isa_.user) set_privilege(value == 0 ? Privilege::User : Privilege::Machine);
  } else if (const size_t first_csr = registers_.size() - 1 - register_csrs_.size(); index >= first_csr) {
    write_csr(register_csrs_.at(index - first_csr), word);
  } else {
    state_.f[index - kFirstFloatIndex] = isa_.d ? value : ops::kBox | word;
    if ((state_.mstatus & mstatus::kFs) != 0) state_.mstatus |= mstatus::kFs;  // or a context switch leaves it out
  }
}

}  // namespace costar::target::riscv
