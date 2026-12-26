#pragma once

#include <cstdint>
#include <string>

namespace costar::target::arm {

// What instructions a core has.
struct Isa {
  bool mainline = true;    // Armv7-M or Armv8-M Mainline; false: Armv6-M or Armv8-M Baseline
  bool v8 = false;         // Armv8-M
  bool dsp = false;        // the DSP extension
  bool security = false;   // the Security Extension (TrustZone)
  enum Fp : uint8_t { None, Single, Double } fp = None;
  bool fp5 = false;        // FPv5 (VSEL, VMAXNM, VRINT, VCVTA, ...) rather than FPv4
};

// Every operation, whatever its encodings.  ops.hpp defines what each does.
#define COSTAR_ARM_OPS(X)                                                                                         \
  /* Not executable.  Coprocessor: one the core lacks, or has disabled; its number is `imm` */ \
  X(Undefined) X(Unpredictable) X(Coprocessor)                                                     \
  /* rd = rn OP imm */                                                                                            \
  X(AndImm) X(BicImm) X(OrrImm) X(OrnImm) X(EorImm) X(MovImm) X(MvnImm) X(TstImm) X(TeqImm)                       \
  X(AddImm) X(AdcImm) X(SubImm) X(SbcImm) X(RsbImm) X(CmpImm) X(CmnImm) X(MovTop)                                 \
  /* rd = rn OP (rm shifted by a constant) */                                                                     \
  X(AndReg) X(BicReg) X(OrrReg) X(OrnReg) X(EorReg) X(MovReg) X(MvnReg) X(TstReg) X(TeqReg)                       \
  X(AddReg) X(AdcReg) X(SubReg) X(SbcReg) X(RsbReg) X(CmpReg) X(CmnReg) X(Pkhbt) X(Pkhtb)                         \
  /* rd = rn shifted by rm */                                                                                     \
  X(LslReg) X(LsrReg) X(AsrReg) X(RorReg)                                                                         \
  /* Bits */                                                                                                      \
  X(Bfi) X(Sbfx) X(Ubfx) X(Clz) X(Rbit) X(Rev) X(Rev16) X(Revsh)                                                  \
  X(Sxtb) X(Sxth) X(Uxtb) X(Uxth) X(Sxtb16) X(Uxtb16) X(Sel)                                                      \
  /* Saturation and parallel arithmetic */                                                                        \
  X(Ssat) X(Usat) X(Ssat16) X(Usat16) X(Qadd) X(Qsub) X(Qdadd) X(Qdsub) X(Parallel) X(Usad8)                      \
  /* Multiplication and division */                                                                               \
  X(Mla) X(Mls) X(Umull) X(Smull) X(Umlal) X(Smlal) X(Umaal) X(SmlaHalf) X(SmlaWide) X(SmlalHalf)                 \
  X(Smlad) X(Smlsd) X(Smlald) X(Smlsld) X(Smmla) X(Smmls) X(Sdiv) X(Udiv)                                         \
  /* Loads and stores at rn + imm, and at rn + (rm << amount) */                                                  \
  X(LdrImm) X(LdrbImm) X(LdrhImm) X(LdrsbImm) X(LdrshImm) X(StrImm) X(StrbImm) X(StrhImm)                         \
  X(LdrReg) X(LdrbReg) X(LdrhReg) X(LdrsbReg) X(LdrshReg) X(StrReg) X(StrbReg) X(StrhReg)                         \
  X(Ldrd) X(Strd) X(Ldm) X(Stm) X(Ldrex) X(Strex) X(Clrex)                                                        \
  /* Branches */                                                                                                  \
  X(B) X(Bl) X(Bx) X(Blx) X(BranchReg) X(Cbz) X(Cbnz) X(TableBranch)                                              \
  /* System */                                                                                                    \
  X(Nop) X(Wfi) X(Wfe) X(Sev) X(It) X(Svc) X(Bkpt) X(Mrs) X(Msr) X(Cps)                                           \
  X(Sg) X(Bxns) X(Blxns) X(Tt) X(Vlstm) X(Vlldm)                                                                  \
  /* Floating point: registers are S numbers, or D numbers with kDouble */                                        \
  X(Vadd) X(Vsub) X(Vmul) X(Vnmul) X(Vmla) X(Vmls) X(Vnmla) X(Vnmls) X(Vdiv) X(Vfma) X(Vfms) X(Vfnma) X(Vfnms)    \
  X(Vabs) X(Vneg) X(Vsqrt) X(VmovReg) X(VmovImm) X(Vcmp) X(Vsel) X(Vmaxnm) X(Vminnm) X(Vrint)                     \
  X(VcvtPrecision) X(VcvtFromHalf) X(VcvtToHalf) X(VcvtToInt) X(VcvtFromInt) X(VcvtToFixed) X(VcvtFromFixed)      \
  X(Vldr) X(Vstr) X(Vldm) X(Vstm) X(VmovToCore) X(VmovFromCore) X(VmovToCore2) X(VmovFromCore2) X(Vmrs) X(Vmsr)

enum class Op : uint16_t {
#define X(name) name,
  COSTAR_ARM_OPS(X)
#undef X
};
#define X(name) +1
inline constexpr unsigned kOpCount = COSTAR_ARM_OPS(X);
#undef X
const char* name(Op op);

enum class Shift : uint8_t { Lsl, Lsr, Asr, Ror, Rrx };

// In a register field: reads as zero.  Forms without the operand use it, so
// MUL is MLA with ra = kZero and a literal load is LDR at rn = kZero.
inline constexpr uint8_t kZero = 16;
inline constexpr uint8_t kAlways = 14;  // Insn::cond

// One decoded instruction, independent of how it was encoded.  No operand
// field is ever the program counter: what an instruction computes from its own
// address is already in `imm`.
struct Insn {
  enum Flag : uint8_t {
    kSetFlags = 1,      // data processing: N Z C V, as the operation defines
    kPreIndex = 2,      // loads and stores: the offset applies to the address; LDM/STM: decrement before
    kWriteback = 4,     // loads and stores: rn is updated
    kUnprivileged = 8,  // loads and stores: as unprivileged code would (LDRT); TT: the T forms
    kAligned = 16,      // loads and stores: must be aligned (load-acquire, store-release)
    kDouble = 32,       // floating point: the operands are double precision
    kUnsigned = 64,     // conversions
    kVariant = 128,     // see the operation
  };

  Op op = Op::Undefined;
  uint8_t cond = kAlways; // execute only if this condition holds; whoever executes the instruction checks it
  uint8_t length = 2;     // in bytes: 2 or 4
  uint8_t it = 0;         // the ITSTATE it was decoded under
  uint8_t flags = 0;
  uint8_t rd = kZero;     // destination, or the register stored
  uint8_t rn = kZero;
  uint8_t rm = kZero;
  uint8_t ra = kZero;     // accumulator, or second destination
  Shift shift = Shift::Lsl;
  uint8_t amount = 0;     // of the shift, or what the operation says
  uint16_t handler = 0;   // for the interpreter's own use,
  uint16_t inner = 0;     // and this
  uint32_t imm = 0;       // immediate value, offset, branch target or register list

  bool has(Flag flag) const { return (flags & flag) != 0; }
};

// Insn::amount of a logical operation with an immediate: the carry it sets.
inline constexpr uint8_t kCarryKept = 2;

// Vrint and VcvtToInt: how to round (Insn::amount).
enum class Rounding : uint8_t { Nearest, PlusInfinity, MinusInfinity, Zero, NearestAway, Fpscr };

inline bool is_wide(uint16_t first) { return first >= 0xE800; }
// Decode the instruction at `address`; `second` is only used if
// is_wide(first).  `it` is ITSTATE: an instruction in an IT block takes its
// condition from there, and 16-bit ones then don't set flags.
Insn decode(const Isa& isa, uint32_t address, uint16_t first, uint16_t second, uint8_t it);

inline uint8_t advance_it(uint8_t it) {
  return (it & 7) == 0 ? 0 : static_cast<uint8_t>((it & 0xE0) | ((it << 1) & 0x1F));
}

// For messages: the operation and its fields.
std::string describe(const Insn& insn);

}  // namespace costar::target::arm
