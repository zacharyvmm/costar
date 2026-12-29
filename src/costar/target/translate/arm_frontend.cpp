#include "costar/target/translate/arm_frontend.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <format>
#include <string_view>

#include "costar/target/arm/follower.hpp"

namespace costar::target::translate {

namespace {

using arm::Insn;
using arm::Op;
using arm::kZero;
using Flow = Instruction::Flow;

// Numbers in a RegisterSet: r0 to r14, then these, and S registers from kS.
enum : size_t { kN = 15, kZ, kC, kV, kQ, kGe, kIt, kSpLimit, kFpscr, kFpReady, kS = 32 };
constexpr std::array<std::string_view, kFpReady - kN + 1> kNames = {"n", "z", "c", "v", "q", "ge", "it", "sp_limit",
                                                                    "fpscr", "fp_ready"};
constexpr uint8_t kSp = 13, kLr = 14, kPc = 15;

RegisterSet set_of(std::initializer_list<size_t> numbers) {
  RegisterSet set;
  for (const size_t number : numbers) set.set(number);
  return set;
}
const RegisterSet kFlags = set_of({kN, kZ, kC, kV});

// ── What an operation does with registers ─────────────────────────────

enum class Kind {
  Logical,     // rd, and N Z C if it sets flags
  Test,        // only N Z C
  Arithmetic,  // rd, and N Z C V if it sets flags
  Compare,     // only N Z C V
  Plain,       // rd
  Pair,        // rd and ra
  Saturate,    // rd, and Q perhaps
  Multiply,    // rd, and N Z if it sets flags
  Load, LoadPair, LoadBlock, Store, StoreBlock,
  Float,       // S or D registers
  FloatMemory, FloatCore,
  Branch, Other,
};

Kind kind_of(Op op) {
  using enum Op;
  switch (op) {
    case AndImm: case BicImm: case OrrImm: case OrnImm: case EorImm: case MovImm: case MvnImm:
    case AndReg: case BicReg: case OrrReg: case OrnReg: case EorReg: case MovReg: case MvnReg:
    case LslReg: case LsrReg: case AsrReg: case RorReg: return Kind::Logical;
    case TstImm: case TeqImm: case TstReg: case TeqReg: return Kind::Test;
    case AddImm: case AdcImm: case SubImm: case SbcImm: case RsbImm:
    case AddReg: case AdcReg: case SubReg: case SbcReg: case RsbReg: return Kind::Arithmetic;
    case CmpImm: case CmnImm: case CmpReg: case CmnReg: return Kind::Compare;
    case MovTop: case Pkhbt: case Pkhtb: case Bfi: case Sbfx: case Ubfx: case Clz: case Rbit: case Rev: case Rev16:
    case Revsh: case Sxtb: case Sxth: case Uxtb: case Uxth: case Sxtb16: case Uxtb16: case Sel: case Parallel:
    case Usad8: case Mls: case Smmla: case Smmls: case Sdiv: case Udiv: case Mrs: return Kind::Plain;
    case Umull: case Smull: case Umlal: case Smlal: case Umaal: case SmlalHalf: case Smlald: case Smlsld: return Kind::Pair;
    case Ssat: case Usat: case Ssat16: case Usat16: case Qadd: case Qsub: case Qdadd: case Qdsub:
    case SmlaHalf: case SmlaWide: case Smlad: case Smlsd: return Kind::Saturate;
    case Mla: return Kind::Multiply;
    case LdrImm: case LdrbImm: case LdrhImm: case LdrsbImm: case LdrshImm:
    case LdrReg: case LdrbReg: case LdrhReg: case LdrsbReg: case LdrshReg: case Ldrex: return Kind::Load;
    case Ldrd: return Kind::LoadPair;
    case Ldm: return Kind::LoadBlock;
    case StrImm: case StrbImm: case StrhImm: case StrReg: case StrbReg: case StrhReg: case Strd: return Kind::Store;
    case Stm: return Kind::StoreBlock;
    case Vldr: case Vstr: case Vldm: case Vstm: return Kind::FloatMemory;
    case VmovToCore: case VmovFromCore: case VmovToCore2: case VmovFromCore2: case Vmrs: case Vmsr: return Kind::FloatCore;
    case B: case Bl: case Bx: case Blx: case BranchReg: case Cbz: case Cbnz: case TableBranch: return Kind::Branch;
    default: return op >= Vadd && op <= VcvtFromFixed ? Kind::Float : Kind::Other;
  }
}

// Whether the core has to execute it, with its own state: it may change more
// than what masks interrupts, or need registers that translated code keeps.
bool in_core(const Insn& i, const arm::Isa& isa) {
  using namespace arm::special;
  const bool masks = i.imm == kPrimask || (isa.mainline && (i.imm == kBasepri || i.imm == kBasepriMax));
  switch (i.op) {
    case Op::Mrs: return !masks && i.imm != kIpsr && i.imm != kControl;
    case Op::Msr: return !masks;
    case Op::Cps: return i.imm != 2;  // PRIMASK only
    default: return false;
  }
}
// Whether it is left to the interpreter.
bool interpreted(Op op) {
  using enum Op;
  switch (op) {
    case Undefined: case Unpredictable: case Coprocessor: case Wfi: case Wfe: case Sev: case Svc: case Bkpt:
    case Sg: case Bxns: case Blxns: case Tt: case Vlstm: case Vlldm: return true;
    default: return false;
  }
}

void add_core(RegisterSet& set, unsigned number) {
  if (number < kPc) set.set(number);
}
void add_single(RegisterSet& set, unsigned number) {
  if (number < 32) set.set(kS + number);
}
void add_float(RegisterSet& set, unsigned number, bool is_double) {
  if (!is_double) return add_single(set, number);
  add_single(set, 2 * number);
  add_single(set, 2 * number + 1);
}

void follow_float(const Insn& i, Instruction& out) {
  const bool is_double = i.has(Insn::kDouble);
  const bool converts = i.op == Op::VcvtPrecision || i.op == Op::VcvtFromHalf || i.op == Op::VcvtToHalf ||
                        i.op == Op::VcvtToInt || i.op == Op::VcvtFromInt;
  // A conversion's operands differ in size: take the registers of both.
  for (const bool as_double : {false, true}) {
    if (as_double != is_double && !converts) continue;
    for (const uint8_t number : {i.rd, i.rn, i.rm}) add_float(out.reads, number, as_double);
    if (i.op != Op::Vcmp) add_float(out.writes, i.rd, as_double);
  }
  if (converts) out.maybe = out.writes;
  if (i.op == Op::Vsel) out.reads |= kFlags;
  out.writes.set(kFpscr);
  out.maybe.set(kFpscr);
}

void follow_float_memory(const Insn& i, Instruction& out) {
  const bool block = i.op == Op::Vldm || i.op == Op::Vstm, loads = i.op == Op::Vldr || i.op == Op::Vldm;
  const unsigned count = block ? i.amount : i.has(Insn::kDouble) ? 2 : 1;
  add_core(out.reads, i.rn);
  if (block && i.has(Insn::kWriteback)) add_core(out.writes, i.rn);
  for (unsigned n = 0; n < count; ++n) add_single(loads ? out.writes : out.reads, i.rd + n);
  out.partly = i.op == Op::Vldm;
}

void follow_float_core(const Insn& i, Instruction& out) {
  const bool two = i.op == Op::VmovToCore2 || i.op == Op::VmovFromCore2;
  const bool to_core = i.op == Op::VmovToCore || i.op == Op::VmovToCore2;
  if (i.op == Op::Vmrs) {
    if (i.rd == kPc) out.writes |= kFlags;
    else add_core(out.writes, i.rd);
  } else if (i.op == Op::Vmsr) {
    add_core(out.reads, i.rd);
    out.writes.set(kFpscr);
  } else {
    RegisterSet& core = to_core ? out.writes : out.reads;
    RegisterSet& single = to_core ? out.reads : out.writes;
    add_core(core, i.rd);
    if (two) add_core(core, i.ra);
    add_single(single, i.rm);
    if (two) add_single(single, i.rm + 1u);
  }
}

// Whether the carry stays as it was, though the flags are set.
bool keeps_carry(const Insn& i) {
  using enum Op;
  switch (i.op) {
    case AndImm: case BicImm: case OrrImm: case OrnImm: case EorImm: case MovImm: case MvnImm: case TstImm: case TeqImm:
      return i.amount == arm::kCarryKept;
    case AndReg: case BicReg: case OrrReg: case OrnReg: case EorReg: case MovReg: case MvnReg: case TstReg: case TeqReg:
      return i.shift == arm::Shift::Lsl && i.amount == 0;
    default: return false;
  }
}

void follow(const Insn& i, Instruction& out) {
  const Kind kind = kind_of(i.op);
  const bool sets_flags = i.has(Insn::kSetFlags);
  if (kind == Kind::Float || kind == Kind::FloatMemory || kind == Kind::FloatCore) {
    out.reads.set(kFpReady).set(kFpscr);
    if (kind == Kind::Float) return follow_float(i, out);
    return kind == Kind::FloatMemory ? follow_float_memory(i, out) : follow_float_core(i, out);
  }
  // More than some of them read, which costs nothing.
  for (const uint8_t number : {i.rd, i.rn, i.rm, i.ra}) add_core(out.reads, number);
  out.reads.set(kC).set(kGe);
  const bool moves_base = i.has(Insn::kWriteback);
  switch (kind) {
    case Kind::Logical:
      add_core(out.writes, i.rd);
      if (sets_flags) out.writes |= set_of({kN, kZ, kC});
      break;
    case Kind::Test: out.writes = set_of({kN, kZ, kC}); break;
    case Kind::Arithmetic:
      add_core(out.writes, i.rd);
      if (sets_flags) out.writes |= kFlags;
      break;
    case Kind::Compare: out.writes = kFlags; break;
    case Kind::Plain:
      add_core(out.writes, i.rd);
      if (i.op == Op::Parallel && (i.imm & 3) == 0) out.writes.set(kGe);
      break;
    case Kind::Pair:
    case Kind::LoadPair:
      add_core(out.writes, i.rd);
      add_core(out.writes, i.ra);
      if (kind == Kind::LoadPair && moves_base) add_core(out.writes, i.rn);
      break;
    case Kind::Saturate:
      add_core(out.writes, i.rd);
      out.writes.set(kQ);
      out.maybe.set(kQ);
      break;
    case Kind::Multiply:
      add_core(out.writes, i.rd);
      if (sets_flags) out.writes |= set_of({kN, kZ});
      break;
    case Kind::Load:
      add_core(out.writes, i.rd);
      if (moves_base) add_core(out.writes, i.rn);
      break;
    case Kind::LoadBlock:
      for (unsigned number = 0; number < kPc; ++number) {
        if ((i.imm >> number & 1) != 0) out.writes.set(number);
      }
      if (moves_base) add_core(out.writes, i.rn);
      break;
    case Kind::StoreBlock:
      for (unsigned number = 0; number < kPc; ++number) {
        if ((i.imm >> number & 1) != 0) out.reads.set(number);
      }
      [[fallthrough]];
    case Kind::Store:
      if (moves_base) add_core(out.writes, i.rn);
      break;
    case Kind::Branch:
      if (i.op == Op::Bl || i.op == Op::Blx) out.writes.set(kLr);
      break;
    default:
      if (i.op == Op::It) out.writes.set(kIt);
      if (i.op == Op::Strex) add_core(out.writes, i.ra);
      break;
  }
  if (keeps_carry(i)) out.writes.reset(kC);
}

// How the flags can be found out after the instruction, if they can.
void find_later(const Insn& i, const std::string& fields, Instruction& out) {
  const Kind kind = kind_of(i.op);
  const bool shifts_by_register = i.op == Op::LslReg || i.op == Op::LsrReg || i.op == Op::AsrReg || i.op == Op::RorReg;
  const bool takes_carry = i.op == Op::AdcImm || i.op == Op::AdcReg || i.op == Op::SbcImm || i.op == Op::SbcReg ||
                           i.shift == arm::Shift::Rrx;
  const auto found_from = [&](const RegisterSet& registers, const RegisterSet& from) {
    const std::string arguments = std::format("({}, $, {})", arm::name(i.op), fields);
    out.later.push_back({registers, from, "FLAGS_AFTER" + arguments, "FLAGS_RARELY" + arguments});
  };
  const RegisterSet written = out.writes & kFlags;
  if (written.none() || i.rd == kSp || i.rn == kPc || i.rm == kPc) return;
  RegisterSet operands;
  add_core(operands, i.rn);
  add_core(operands, i.rm);
  switch (kind) {
    case Kind::Arithmetic:
    case Kind::Compare:
      if (takes_carry || (i.rd == i.rn && i.rd == i.rm)) return;
      found_from(written, operands);
      return;
    case Kind::Test:
      if (takes_carry) return;
      found_from(written, operands);
      return;
    case Kind::Logical:
    case Kind::Multiply: {
      if (i.rd >= kPc) return;
      const std::string result = std::format("flags_of($.r[{}])", i.rd);
      out.later.push_back({set_of({kN, kZ}), set_of({i.rd}), result, result});
      const bool has_carry = written[kC] && !shifts_by_register && !takes_carry && i.rd != i.rn && i.rd != i.rm;
      if (has_carry) found_from(set_of({kC}), operands);
      return;
    }
    default: return;
  }
}

// Whether it can raise an exception, reach the core, or be left to the
// interpreter when it comes to it.
bool can_stop(const Insn& i, bool stack_limits) {
  switch (kind_of(i.op)) {
    case Kind::Load: case Kind::LoadPair: case Kind::LoadBlock: case Kind::Store: case Kind::StoreBlock:
    case Kind::Float: case Kind::FloatMemory: case Kind::FloatCore: return true;
    default: break;
  }
  if (i.op == Op::Sdiv || i.op == Op::Udiv || i.op == Op::Bx || i.op == Op::Blx || i.op == Op::TableBranch) return true;
  if (i.op == Op::Msr || i.op == Op::Cps || i.op == Op::Strex) return true;
  return stack_limits && i.rd == kSp;
}

Flow flow_of(const Insn& i) {
  using enum Op;
  switch (i.op) {
    case B: case Cbz: case Cbnz: return Flow::Jump;
    case Bl: return Flow::Call;
    case Blx: return Flow::CallRegister;
    case Bx: case BranchReg: return i.rm == kLr ? Flow::Return : Flow::JumpRegister;
    case TableBranch: return Flow::JumpRegister;
    case Ldm: return (i.imm & 0x8000) != 0 ? Flow::Return : Flow::Next;
    case LdrImm: case LdrReg:
      if (i.rd != kPc) return Flow::Next;
      return i.rn == kSp ? Flow::Return : Flow::JumpRegister;
    default: return Flow::Next;
  }
}

// The targets of a TBB or TBH whose table follows it.  Its end isn't marked,
// but compilers put the first of the code it leads to right behind it.
std::vector<uint32_t> table_targets(const Insn& i, uint32_t next, std::span<const uint8_t> code) {
  if (i.rn != kZero || i.imm != next) return {};
  const size_t width = i.amount == 0 ? 1 : 2;
  std::vector<uint32_t> targets;
  uint32_t end = ~0u;
  for (size_t at = i.length; at + width <= code.size() && next + (at - i.length) < end; at += width) {
    const uint32_t halfwords = width == 1 ? code[at] : code[at] | uint32_t{code[at + 1]} << 8;
    targets.push_back(next + 2 * halfwords);
    end = std::min(end, targets.back());
  }
  return targets;
}

}  // namespace

Instruction ArmFrontend::decode(uint32_t address, std::span<const uint8_t> code, uint8_t mode) const {
  const auto halfword = [&](size_t at) {
    return static_cast<uint16_t>(at + 2 <= code.size() ? code[at] | code[at + 1] << 8 : 0);
  };
  Insn i = arm::decode(isa_, address, halfword(0), halfword(2), mode);
  Instruction out{.address = address, .length = i.length, .mode = mode};
  // A constant, behind the function's code.  It can be read, as the code can,
  // and the core knows of watchpoints there.
  const bool is_constant = i.op == Op::LdrImm && i.rn == kZero && i.imm % 4 == 0 && i.rd < kSp && i.imm > address;
  if (const size_t at = i.imm - address; is_constant && !loads_constants_ && at + 4 <= code.size()) {
    out.used = i.imm + 4;
    i.op = Op::MovImm;
    i.flags = 0;
    i.amount = arm::kCarryKept;
    i.imm = halfword(at) | uint32_t{halfword(at + 2)} << 16;
  }
  out.next_mode = i.op == Op::It ? static_cast<uint8_t>(i.imm) : arm::advance_it(mode);
  out.target = i.imm;

  const bool for_ever = i.op == Op::B && i.cond == arm::kAlways && i.imm == address;  // the interpreter skips the time
  if (interpreted(i.op) || for_ever || (in_core(i, isa_) && mode != 0)) {
    out.flow = Flow::Interpret;
    return out;
  }
  if (in_core(i, isa_)) {
    out.flow = Flow::InCore;
    return out;
  }
  out.flow = flow_of(i);
  out.stops = can_stop(i, isa_.v8);
  if (i.op == Op::TableBranch) out.targets = table_targets(i, address + i.length, code);
  follow(i, out);
  if (isa_.v8) out.reads.set(kSpLimit);  // else it is always 0

  const bool has_condition = i.cond != arm::kAlways;
  out.conditional = out.flow != Flow::Next && (has_condition || i.op == Op::Cbz || i.op == Op::Cbnz);
  if (has_condition) {
    out.reads |= kFlags;
    out.maybe = out.writes;
  }
  const std::string fields = std::format(
      ".length = {}, .flags = {}, .rd = {}, .rn = {}, .rm = {}, .ra = {}, .shift = Shift({}), .amount = {}, .imm = {:#x}",
      i.length, i.flags, i.rd, i.rn, i.rm, i.ra, static_cast<unsigned>(i.shift), i.amount, i.imm);
  const Kind kind = kind_of(i.op);
  const bool jumps = out.flow != Flow::Next && out.stops, is_vector = i.op == Op::Vldm || i.op == Op::Vstm;
  const bool has_block = is_vector || kind == Kind::LoadBlock || kind == Kind::StoreBlock;
  const std::string block = has_block ? std::format("{:#x}, ", is_vector ? i.amount : i.imm) : "";
  out.code = std::format("RUN{}{}({}, {}{:#x}, @, {})", has_block ? "_BLOCK" : "", jumps ? "_JUMP" : "", arm::name(i.op),
                         block, address, fields);
  if (!has_condition) find_later(i, fields, out);
  if (has_condition) out.code = std::format("passed(s, {}) ? {} : How::Next", i.cond, out.code);
  if (mode != 0) {
    out.writes.set(kIt);
    out.code = std::format("in_block(s, {}, {}, {})", out.code, mode, out.next_mode);
  }
  return out;
}

bool ArmFrontend::may_wait(uint32_t start, uint32_t jump, std::span<const uint8_t> code) const {
  return arm::may_wait(isa_, start, jump, code.data());
}

std::string ArmFrontend::register_name(size_t number) const {
  if (number >= kS) return std::format("s[{}]", number - kS);
  return number < kN ? std::format("r[{}]", number) : std::string(kNames[number - kN]);
}

uint32_t ArmFrontend::code_address(uint32_t word) const { return (word & 1) != 0 ? word - 1 : 0; }

std::string ArmFrontend::prelude() const {
  return "#include \"costar/target/translate/arm_code.hpp\"\nnamespace costar::target::arm::generated {\n";
}

// Floating-point arithmetic that isn't inlined.
std::vector<std::string> ArmFrontend::support() const {
  if (isa_.fp == arm::Isa::None) return {};
  return {"#include \"costar/target/arm/fp.cpp\"\n"};
}

std::string ArmFrontend::configuration() const {
  return std::format("arm {}{}{}{}{}{}{}", isa_.mainline ? 1 : 0, isa_.v8 ? 1 : 0, isa_.dsp ? 1 : 0, isa_.security ? 1 : 0,
                     static_cast<unsigned>(isa_.fp), isa_.fp5 ? 1 : 0, loads_constants_ ? " loads constants" : "");
}

}  // namespace costar::target::translate
