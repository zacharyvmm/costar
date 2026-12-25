#pragma once

#include <cstdint>

#include "costar/target/riscv/isa.hpp"

namespace costar::target::riscv {

// Every operation the core can execute.  Compressed instructions decode to
// the one they stand for.
#define COSTAR_RISCV_OPS(X)                                                                          \
  X(Illegal)                                                                                         \
  X(Lui) X(Auipc) X(Jal) X(Jalr) X(Beq) X(Bne) X(Blt) X(Bge) X(Bltu) X(Bgeu)                         \
  X(Lb) X(Lh) X(Lw) X(Lbu) X(Lhu) X(Sb) X(Sh) X(Sw)                                                  \
  X(Addi) X(Slti) X(Sltiu) X(Xori) X(Ori) X(Andi) X(Slli) X(Srli) X(Srai)                            \
  X(Add) X(Sub) X(Sll) X(Slt) X(Sltu) X(Xor) X(Srl) X(Sra) X(Or) X(And)                              \
  X(Fence) X(FenceI) X(Ecall) X(Ebreak) X(Mret) X(Wfi)                                               \
  X(Csrrw) X(Csrrs) X(Csrrc) X(Csrrwi) X(Csrrsi) X(Csrrci)                                           \
  X(Mul) X(Mulh) X(Mulhsu) X(Mulhu) X(Div) X(Divu) X(Rem) X(Remu)                                    \
  X(LrW) X(ScW) X(AmoswapW) X(AmoaddW) X(AmoxorW) X(AmoandW) X(AmoorW)                               \
  X(AmominW) X(AmomaxW) X(AmominuW) X(AmomaxuW)                                                      \
  X(Flw) X(Fsw) X(FmaddS) X(FmsubS) X(FnmsubS) X(FnmaddS) X(FaddS) X(FsubS) X(FmulS) X(FdivS)        \
  X(FsqrtS) X(FsgnjS) X(FsgnjnS) X(FsgnjxS) X(FminS) X(FmaxS) X(FeqS) X(FltS) X(FleS) X(FclassS)     \
  X(FcvtWS) X(FcvtWuS) X(FcvtSW) X(FcvtSWu) X(FmvXW) X(FmvWX)                                        \
  X(Fld) X(Fsd) X(FmaddD) X(FmsubD) X(FnmsubD) X(FnmaddD) X(FaddD) X(FsubD) X(FmulD) X(FdivD)        \
  X(FsqrtD) X(FsgnjD) X(FsgnjnD) X(FsgnjxD) X(FminD) X(FmaxD) X(FeqD) X(FltD) X(FleD) X(FclassD)     \
  X(FcvtWD) X(FcvtWuD) X(FcvtDW) X(FcvtDWu) X(FcvtSD) X(FcvtDS)                                      \
  X(Sh1add) X(Sh2add) X(Sh3add)                                                                      \
  X(Andn) X(Orn) X(Xnor) X(Clz) X(Ctz) X(Cpop) X(Max) X(Maxu) X(Min) X(Minu)                         \
  X(SextB) X(SextH) X(ZextH) X(Rol) X(Ror) X(Rori) X(OrcB) X(Rev8)                                   \
  X(Clmul) X(Clmulh) X(Clmulr)                                                                       \
  X(Bclr) X(Bext) X(Binv) X(Bset) X(Bclri) X(Bexti) X(Binvi) X(Bseti)                                \
  X(Pack) X(Packh) X(Brev8) X(Zip) X(Unzip) X(CzeroEqz) X(CzeroNez)                                  \
  X(CmPush) X(CmPop) X(CmPopret) X(CmPopretz) X(CmMvsa01) X(CmMva01s)

enum class Op : uint8_t {
#define COSTAR_RISCV_OP(name) name,
  COSTAR_RISCV_OPS(COSTAR_RISCV_OP)
#undef COSTAR_RISCV_OP
};

// Destination of instructions that write x0: State::x has a slot for it that
// is never read.
inline constexpr uint8_t kNoRegister = 32;

// One instruction, decoded: a plain value that depends on nothing but its bits
// and the core's ISA.
struct Insn {
  Op op = Op::Illegal;
  uint8_t length = 4;  // in bytes
  uint8_t rd = kNoRegister;
  uint8_t rs1 = 0;  // or the immediate of csrrwi, csrrsi and csrrci
  uint8_t rs2 = 0;  // Zcmp: how many registers are on the stack
  uint8_t rs3 = 0;
  uint8_t rm = 0;   // rounding mode, 7 for frm's
  // Sign-extended immediate, shift amount or CSR number; offsets of jumps and
  // branches are relative to the instruction.
  int32_t imm = 0;
  uint32_t bits = 0;  // as fetched
};

// `bits` holds the instruction in its low 16 or 32 bits, the rest ignored.
Insn decode(uint32_t bits, const Isa& isa);

constexpr unsigned instruction_length(uint32_t bits) { return (bits & 3) == 3 ? 4 : 2; }

// "Addi", for messages and tests.
const char* name(Op op);

}  // namespace costar::target::riscv
