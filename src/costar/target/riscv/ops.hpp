#pragma once

#include <bit>
#include <cstdint>
#include <limits>

#include "costar/target/riscv/decode.hpp"
#include "costar/target/riscv/softfloat.hpp"

// What each instruction does, once, for whoever executes it: the interpreter,
// and C++ generated from firmware.
//
// ops::Addi(state, insn, pc, env) executes one Addi.  Everything is inlined, so
// with a constant `insn` and `pc` only the operation itself is left.  `Env` is
// what surrounds the instructions (memory, traps, CSRs):
//
//   // T: uint8_t, uint16_t, uint32_t.  `more`: how many words the instruction accesses after
//   // this one, or before it if that is negative.  With several cores an instruction may have
//   // to wait for another, and is executed again: so it is told before the first access.
//   template <class T> Next load(uint32_t address, uint32_t& value, int more = 0);
//   template <class T> Next store(uint32_t address, uint32_t value, int more = 0);
//   // Replace the word at `address` by update(old), if update gives one.
//   template <class F> Next atomic(uint32_t address, uint32_t& old, F update);
//   Next raise(Cause cause, uint32_t value);
//   Next illegal(const Insn& insn);
//   bool misaligned_target(uint32_t address) const;
//   Next csr(const Insn& insn, uint32_t operand, CsrOp op, bool writes);
//   Next mret();  Next wfi();  Next ecall();  Next ebreak(uint32_t pc);  Next fence_i();
namespace costar::target::riscv {

enum class Cause : uint32_t {
  FetchMisaligned = 0,
  FetchFault = 1,
  IllegalInstruction = 2,
  Breakpoint = 3,
  LoadMisaligned = 4,
  LoadFault = 5,
  StoreMisaligned = 6,
  StoreFault = 7,
  EcallFromUser = 8,
  EcallFromMachine = 11,
};

// Where execution goes after an instruction.
enum class Next : uint8_t {
  Sequential,  // to the one behind it
  Jump,        // to State::pc
  Trap,        // the instruction had no effect but the exception env raised
  Leave,       // Sequential, but look for interrupts and requests first
  JumpLeave,   // Jump, likewise
};

enum class CsrOp : uint8_t { Write, Set, Clear };

namespace mstatus {
inline constexpr uint32_t kMie = 1u << 3, kMpie = 1u << 7, kMpp = 3u << 11, kFs = 3u << 13, kMprv = 1u << 17,
                          kTw = 1u << 21, kSd = 1u << 31;
}

struct State {
  uint32_t x[33] = {};  // x[kNoRegister] takes what is written to x0
  uint32_t pc = 0;      // of the next instruction, between instructions
  uint32_t mstatus = mstatus::kMpp;
  static constexpr uint32_t kNoReservation = 1;
  uint32_t reservation = kNoReservation;  // the address of LR.W
  uint64_t f[32] = {};                    // singles have their upper half set
  uint8_t fflags = 0;
  uint8_t frm = 0;
};

namespace ops {

namespace sf = softfloat;

#define COSTAR_RISCV_INLINE [[gnu::always_inline]] inline
// The same for a lambda.
#define COSTAR_RISCV_INLINED __attribute__((always_inline))

// ── Helpers ───────────────────────────────────────────────────────────

COSTAR_RISCV_INLINE Next set(State& s, const Insn& i, uint32_t value) {
  s.x[i.rd] = value;
  return Next::Sequential;
}

template <class Env>
COSTAR_RISCV_INLINE Next jump(State& s, uint8_t link, uint32_t return_to, uint32_t target, Env& env) {
  if (env.misaligned_target(target)) return env.raise(Cause::FetchMisaligned, target);
  s.x[link] = return_to;
  s.pc = target;
  return Next::Jump;
}

template <class Env>
COSTAR_RISCV_INLINE Next branch(State& s, const Insn& i, uint32_t pc, bool taken, Env& env) {
  return taken ? jump(s, kNoRegister, 0, pc + static_cast<uint32_t>(i.imm), env) : Next::Sequential;
}

COSTAR_RISCV_INLINE int32_t as_signed(uint32_t value) { return static_cast<int32_t>(value); }

template <class T, class Env>
COSTAR_RISCV_INLINE Next load(State& s, const Insn& i, Env& env) {
  uint32_t value;
  const Next next = env.template load<std::make_unsigned_t<T>>(s.x[i.rs1] + static_cast<uint32_t>(i.imm), value);
  if (next != Next::Trap) s.x[i.rd] = static_cast<uint32_t>(static_cast<int32_t>(static_cast<T>(value)));
  return next;
}

template <class T, class Env>
COSTAR_RISCV_INLINE Next store(State& s, const Insn& i, Env& env) {
  return env.template store<T>(s.x[i.rs1] + static_cast<uint32_t>(i.imm), s.x[i.rs2]);
}

COSTAR_RISCV_INLINE uint32_t divide(int32_t a, int32_t b) {
  if (b == 0) return ~0u;
  if (b == -1) return 0 - static_cast<uint32_t>(a);  // also the one overflow
  return static_cast<uint32_t>(a / b);
}
COSTAR_RISCV_INLINE uint32_t remainder(int32_t a, int32_t b) {
  if (b == 0) return static_cast<uint32_t>(a);
  if (b == -1) return 0;
  return static_cast<uint32_t>(a % b);
}

constexpr uint64_t carryless_multiply(uint32_t a, uint32_t b) {
  uint64_t product = 0;
  for (unsigned bit = 0; bit < 32; ++bit) {
    if ((b >> bit & 1) != 0) product ^= uint64_t{a} << bit;
  }
  return product;
}

constexpr uint32_t or_combine_bytes(uint32_t value) {
  value |= value >> 1 & 0x7F7F7F7F;
  value |= value >> 2 & 0x3F3F3F3F;
  value |= value >> 4 & 0x0F0F0F0F;
  return (value & 0x01010101) * 0xFF;
}
constexpr uint32_t reverse_bits_in_bytes(uint32_t value) {
  value = (value & 0x55555555) << 1 | (value >> 1 & 0x55555555);
  value = (value & 0x33333333) << 2 | (value >> 2 & 0x33333333);
  return (value & 0x0F0F0F0F) << 4 | (value >> 4 & 0x0F0F0F0F);
}
// The low half's bits in even places, the high half's in odd ones.
constexpr uint32_t interleave(uint32_t value) {
  uint32_t result = 0;
  for (unsigned bit = 0; bit < 16; ++bit) {
    result |= (value >> bit & 1) << (2 * bit) | (value >> (bit + 16) & 1) << (2 * bit + 1);
  }
  return result;
}
constexpr uint32_t deinterleave(uint32_t value) {
  uint32_t result = 0;
  for (unsigned bit = 0; bit < 16; ++bit) {
    result |= (value >> (2 * bit) & 1) << bit | (value >> (2 * bit + 1) & 1) << (bit + 16);
  }
  return result;
}

// ── Base ──────────────────────────────────────────────────────────────

#define COSTAR_RISCV_DEFINE(name)                                                                         \
  template <class Env>                                                                                    \
  COSTAR_RISCV_INLINE Next name([[maybe_unused]] State& s, [[maybe_unused]] const Insn& i, \
                                [[maybe_unused]] uint32_t pc, [[maybe_unused]] Env& env)

COSTAR_RISCV_DEFINE(Illegal) { return env.illegal(i); }

COSTAR_RISCV_DEFINE(Lui) { return set(s, i, static_cast<uint32_t>(i.imm)); }
COSTAR_RISCV_DEFINE(Auipc) { return set(s, i, pc + static_cast<uint32_t>(i.imm)); }
COSTAR_RISCV_DEFINE(Jal) { return jump(s, i.rd, pc + i.length, pc + static_cast<uint32_t>(i.imm), env); }
COSTAR_RISCV_DEFINE(Jalr) {
  return jump(s, i.rd, pc + i.length, (s.x[i.rs1] + static_cast<uint32_t>(i.imm)) & ~1u, env);
}
COSTAR_RISCV_DEFINE(Beq) { return branch(s, i, pc, s.x[i.rs1] == s.x[i.rs2], env); }
COSTAR_RISCV_DEFINE(Bne) { return branch(s, i, pc, s.x[i.rs1] != s.x[i.rs2], env); }
COSTAR_RISCV_DEFINE(Blt) { return branch(s, i, pc, as_signed(s.x[i.rs1]) < as_signed(s.x[i.rs2]), env); }
COSTAR_RISCV_DEFINE(Bge) { return branch(s, i, pc, as_signed(s.x[i.rs1]) >= as_signed(s.x[i.rs2]), env); }
COSTAR_RISCV_DEFINE(Bltu) { return branch(s, i, pc, s.x[i.rs1] < s.x[i.rs2], env); }
COSTAR_RISCV_DEFINE(Bgeu) { return branch(s, i, pc, s.x[i.rs1] >= s.x[i.rs2], env); }

COSTAR_RISCV_DEFINE(Lb) { return load<int8_t>(s, i, env); }
COSTAR_RISCV_DEFINE(Lh) { return load<int16_t>(s, i, env); }
COSTAR_RISCV_DEFINE(Lw) { return load<int32_t>(s, i, env); }
COSTAR_RISCV_DEFINE(Lbu) { return load<uint8_t>(s, i, env); }
COSTAR_RISCV_DEFINE(Lhu) { return load<uint16_t>(s, i, env); }
COSTAR_RISCV_DEFINE(Sb) { return store<uint8_t>(s, i, env); }
COSTAR_RISCV_DEFINE(Sh) { return store<uint16_t>(s, i, env); }
COSTAR_RISCV_DEFINE(Sw) { return store<uint32_t>(s, i, env); }

COSTAR_RISCV_DEFINE(Addi) { return set(s, i, s.x[i.rs1] + static_cast<uint32_t>(i.imm)); }
COSTAR_RISCV_DEFINE(Slti) { return set(s, i, as_signed(s.x[i.rs1]) < i.imm); }
COSTAR_RISCV_DEFINE(Sltiu) { return set(s, i, s.x[i.rs1] < static_cast<uint32_t>(i.imm)); }
COSTAR_RISCV_DEFINE(Xori) { return set(s, i, s.x[i.rs1] ^ static_cast<uint32_t>(i.imm)); }
COSTAR_RISCV_DEFINE(Ori) { return set(s, i, s.x[i.rs1] | static_cast<uint32_t>(i.imm)); }
COSTAR_RISCV_DEFINE(Andi) { return set(s, i, s.x[i.rs1] & static_cast<uint32_t>(i.imm)); }
COSTAR_RISCV_DEFINE(Slli) { return set(s, i, s.x[i.rs1] << (i.imm & 31)); }
COSTAR_RISCV_DEFINE(Srli) { return set(s, i, s.x[i.rs1] >> (i.imm & 31)); }
COSTAR_RISCV_DEFINE(Srai) { return set(s, i, static_cast<uint32_t>(as_signed(s.x[i.rs1]) >> (i.imm & 31))); }
COSTAR_RISCV_DEFINE(Add) { return set(s, i, s.x[i.rs1] + s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Sub) { return set(s, i, s.x[i.rs1] - s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Sll) { return set(s, i, s.x[i.rs1] << (s.x[i.rs2] & 31)); }
COSTAR_RISCV_DEFINE(Slt) { return set(s, i, as_signed(s.x[i.rs1]) < as_signed(s.x[i.rs2])); }
COSTAR_RISCV_DEFINE(Sltu) { return set(s, i, s.x[i.rs1] < s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Xor) { return set(s, i, s.x[i.rs1] ^ s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Srl) { return set(s, i, s.x[i.rs1] >> (s.x[i.rs2] & 31)); }
COSTAR_RISCV_DEFINE(Sra) { return set(s, i, static_cast<uint32_t>(as_signed(s.x[i.rs1]) >> (s.x[i.rs2] & 31))); }
COSTAR_RISCV_DEFINE(Or) { return set(s, i, s.x[i.rs1] | s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(And) { return set(s, i, s.x[i.rs1] & s.x[i.rs2]); }

COSTAR_RISCV_DEFINE(Fence) { return Next::Sequential; }
COSTAR_RISCV_DEFINE(FenceI) { return env.fence_i(); }
COSTAR_RISCV_DEFINE(Ecall) { return env.ecall(); }
COSTAR_RISCV_DEFINE(Ebreak) { return env.ebreak(pc); }
COSTAR_RISCV_DEFINE(Mret) { return env.mret(); }
COSTAR_RISCV_DEFINE(Wfi) { return env.wfi(); }

// csrrs and csrrc of x0 (or immediate 0) only read: rs1 names the register or
// is the immediate.
COSTAR_RISCV_DEFINE(Csrrw) { return env.csr(i, s.x[i.rs1], CsrOp::Write, true); }
COSTAR_RISCV_DEFINE(Csrrs) { return env.csr(i, s.x[i.rs1], CsrOp::Set, i.rs1 != 0); }
COSTAR_RISCV_DEFINE(Csrrc) { return env.csr(i, s.x[i.rs1], CsrOp::Clear, i.rs1 != 0); }
COSTAR_RISCV_DEFINE(Csrrwi) { return env.csr(i, i.rs1, CsrOp::Write, true); }
COSTAR_RISCV_DEFINE(Csrrsi) { return env.csr(i, i.rs1, CsrOp::Set, i.rs1 != 0); }
COSTAR_RISCV_DEFINE(Csrrci) { return env.csr(i, i.rs1, CsrOp::Clear, i.rs1 != 0); }

// ── M ─────────────────────────────────────────────────────────────────

COSTAR_RISCV_DEFINE(Mul) { return set(s, i, s.x[i.rs1] * s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Mulh) {
  const int64_t product = int64_t{as_signed(s.x[i.rs1])} * as_signed(s.x[i.rs2]);
  return set(s, i, static_cast<uint32_t>(product >> 32));
}
COSTAR_RISCV_DEFINE(Mulhsu) {
  const int64_t product = int64_t{as_signed(s.x[i.rs1])} * int64_t{s.x[i.rs2]};
  return set(s, i, static_cast<uint32_t>(product >> 32));
}
COSTAR_RISCV_DEFINE(Mulhu) { return set(s, i, static_cast<uint32_t>(uint64_t{s.x[i.rs1]} * s.x[i.rs2] >> 32)); }
COSTAR_RISCV_DEFINE(Div) { return set(s, i, divide(as_signed(s.x[i.rs1]), as_signed(s.x[i.rs2]))); }
COSTAR_RISCV_DEFINE(Divu) { return set(s, i, s.x[i.rs2] == 0 ? ~0u : s.x[i.rs1] / s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Rem) { return set(s, i, remainder(as_signed(s.x[i.rs1]), as_signed(s.x[i.rs2]))); }
COSTAR_RISCV_DEFINE(Remu) { return set(s, i, s.x[i.rs2] == 0 ? s.x[i.rs1] : s.x[i.rs1] % s.x[i.rs2]); }

// ── A ─────────────────────────────────────────────────────────────────

COSTAR_RISCV_DEFINE(LrW) {
  const uint32_t address = s.x[i.rs1];
  if (address % 4 != 0) return env.raise(Cause::LoadMisaligned, address);
  const Next next = load<int32_t>(s, i, env);
  if (next == Next::Trap) return next;
  s.reservation = address;
  env.reserved(address);
  return next;
}
COSTAR_RISCV_DEFINE(ScW) {
  const uint32_t address = s.x[i.rs1];
  if (address % 4 != 0) return env.raise(Cause::StoreMisaligned, address);
  if (s.reservation == address && !env.claim_reservation()) return Next::Trap;  // it is executed again
  const bool reserved = s.reservation == address && !env.reservation_lost();
  s.reservation = State::kNoReservation;
  if (!reserved) return set(s, i, 1);
  const Next next = store<uint32_t>(s, i, env);
  if (next != Next::Trap) s.x[i.rd] = 0;
  if (next == Next::Trap && env.held()) s.reservation = address;  // it is executed again
  return next;
}

template <class Env, class F>
COSTAR_RISCV_INLINE Next atomic(State& s, const Insn& i, Env& env, F combine) {
  const uint32_t address = s.x[i.rs1], operand = s.x[i.rs2];
  if (address % 4 != 0) return env.raise(Cause::StoreMisaligned, address);
  uint32_t old;
  const Next next = env.atomic(address, old, [&](uint32_t value) { return combine(value, operand); });
  if (next != Next::Trap) s.x[i.rd] = old;
  return next;
}
COSTAR_RISCV_DEFINE(AmoswapW) {
  return atomic(s, i, env, [](uint32_t, uint32_t b) { return b; });
}
COSTAR_RISCV_DEFINE(AmoaddW) {
  return atomic(s, i, env, [](uint32_t a, uint32_t b) { return a + b; });
}
COSTAR_RISCV_DEFINE(AmoxorW) {
  return atomic(s, i, env, [](uint32_t a, uint32_t b) { return a ^ b; });
}
COSTAR_RISCV_DEFINE(AmoandW) {
  return atomic(s, i, env, [](uint32_t a, uint32_t b) { return a & b; });
}
COSTAR_RISCV_DEFINE(AmoorW) {
  return atomic(s, i, env, [](uint32_t a, uint32_t b) { return a | b; });
}
COSTAR_RISCV_DEFINE(AmominW) {
  return atomic(s, i, env, [](uint32_t a, uint32_t b) { return as_signed(a) < as_signed(b) ? a : b; });
}
COSTAR_RISCV_DEFINE(AmomaxW) {
  return atomic(s, i, env, [](uint32_t a, uint32_t b) { return as_signed(a) < as_signed(b) ? b : a; });
}
COSTAR_RISCV_DEFINE(AmominuW) {
  return atomic(s, i, env, [](uint32_t a, uint32_t b) { return a < b ? a : b; });
}
COSTAR_RISCV_DEFINE(AmomaxuW) {
  return atomic(s, i, env, [](uint32_t a, uint32_t b) { return a < b ? b : a; });
}

// ── F and D ───────────────────────────────────────────────────────────

inline constexpr uint64_t kBox = 0xFFFF'FFFF'0000'0000;

template <class Bits>
COSTAR_RISCV_INLINE Bits read_float(const State& s, uint8_t reg) {
  if constexpr (sizeof(Bits) == 8) {
    return s.f[reg];
  } else {
    return s.f[reg] >= kBox ? static_cast<uint32_t>(s.f[reg]) : sf::kNaN<uint32_t>;
  }
}
template <class Bits>
COSTAR_RISCV_INLINE Next write_float(State& s, const Insn& i, Bits value) {
  s.f[i.rd] = sizeof(Bits) == 8 ? uint64_t{value} : kBox | uint64_t{value};
  s.mstatus |= mstatus::kFs;  // dirty
  return Next::Sequential;
}

COSTAR_RISCV_INLINE bool float_off(const State& s) { return (s.mstatus & mstatus::kFs) == 0; }

// Functions add to a copy of the flags.  Shown the State itself, a call would
// keep all of it in memory in generated code.
template <class F>
COSTAR_RISCV_INLINE Next with_flags(State& s, sf::Round round, F operation) {
  uint8_t flags = s.fflags;
  sf::Context context{round, flags};
  const Next next = operation(context);
  s.fflags = flags;
  return next;
}

// Runs `operation` with the instruction's rounding mode, unless there is none.
template <class Env, class F>
COSTAR_RISCV_INLINE Next rounded(State& s, const Insn& i, Env& env, F operation) {
  constexpr uint8_t kDynamic = 7;
  const uint8_t mode = i.rm == kDynamic ? s.frm : i.rm;
  if (float_off(s) || mode > 4) return env.illegal(i);
  s.mstatus |= mstatus::kFs;  // flags may change
  return with_flags(s, static_cast<sf::Round>(mode), operation);
}
// As rounded(), for those that don't round.
template <class Env, class F>
COSTAR_RISCV_INLINE Next unrounded(State& s, const Insn& i, Env& env, F operation) {
  if (float_off(s)) return env.illegal(i);
  s.mstatus |= mstatus::kFs;
  return with_flags(s, sf::Round::NearestEven, operation);
}

template <class Bits, class Env, class F>
COSTAR_RISCV_INLINE Next float_binary(State& s, const Insn& i, Env& env, F operation) {
  return rounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
    return write_float(s, i, operation(context, read_float<Bits>(s, i.rs1), read_float<Bits>(s, i.rs2)));
  });
}
template <class Bits, class Env>
COSTAR_RISCV_INLINE Next float_multiply_add(State& s, const Insn& i, Env& env, bool negate_product, bool negate_addend) {
  return rounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
    const auto flip = [](Bits value, bool negate) { return negate ? value ^ sf::kSign<Bits> : value; };
    const Bits a = flip(read_float<Bits>(s, i.rs1), negate_product);
    const Bits c = flip(read_float<Bits>(s, i.rs3), negate_addend);
    return write_float(s, i, sf::multiply_add(context, a, read_float<Bits>(s, i.rs2), c));
  });
}
template <class Bits, class Env, class F>
COSTAR_RISCV_INLINE Next float_sign(State& s, const Insn& i, Env& env, F sign_of) {
  if (float_off(s)) return env.illegal(i);
  const Bits a = read_float<Bits>(s, i.rs1), b = read_float<Bits>(s, i.rs2);
  return write_float<Bits>(s, i, (a & ~sf::kSign<Bits>) | (sign_of(a, b) & sf::kSign<Bits>));
}
template <class Bits, class Env, class F>
COSTAR_RISCV_INLINE Next float_compare(State& s, const Insn& i, Env& env, F holds) {
  return unrounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
    return set(s, i, holds(context, read_float<Bits>(s, i.rs1), read_float<Bits>(s, i.rs2)));
  });
}

COSTAR_RISCV_DEFINE(Flw) {
  if (float_off(s)) return env.illegal(i);
  uint32_t value;
  const Next next = env.template load<uint32_t>(s.x[i.rs1] + static_cast<uint32_t>(i.imm), value);
  if (next != Next::Trap) write_float(s, i, value);
  return next;
}
COSTAR_RISCV_DEFINE(Fsw) {
  if (float_off(s)) return env.illegal(i);
  const auto value = static_cast<uint32_t>(s.f[i.rs2]);
  return env.template store<uint32_t>(s.x[i.rs1] + static_cast<uint32_t>(i.imm), value);
}
// Doubles go through memory as two words, the lower one first.
COSTAR_RISCV_DEFINE(Fld) {
  if (float_off(s)) return env.illegal(i);
  const uint32_t address = s.x[i.rs1] + static_cast<uint32_t>(i.imm);
  uint32_t low, high;
  const Next first = env.template load<uint32_t>(address, low, 1);
  if (first == Next::Trap) return first;
  const Next second = env.template load<uint32_t>(address + 4, high);
  if (second == Next::Trap) return second;
  write_float(s, i, uint64_t{high} << 32 | low);
  return first == Next::Leave ? first : second;
}
COSTAR_RISCV_DEFINE(Fsd) {
  if (float_off(s)) return env.illegal(i);
  const uint32_t address = s.x[i.rs1] + static_cast<uint32_t>(i.imm);
  const Next first = env.template store<uint32_t>(address, static_cast<uint32_t>(s.f[i.rs2]), 1);
  if (first == Next::Trap) return first;
  const Next second = env.template store<uint32_t>(address + 4, static_cast<uint32_t>(s.f[i.rs2] >> 32));
  return second == Next::Trap || first != Next::Leave ? second : first;
}

// Defines name ## S and name ## D, with Bits the format.
#define COSTAR_RISCV_DEFINE_FLOAT(name, ...)                      \
  COSTAR_RISCV_DEFINE(name##S) { using Bits = uint32_t; __VA_ARGS__ } \
  COSTAR_RISCV_DEFINE(name##D) { using Bits = uint64_t; __VA_ARGS__ }

COSTAR_RISCV_DEFINE_FLOAT(Fmadd, return float_multiply_add<Bits>(s, i, env, false, false);)
COSTAR_RISCV_DEFINE_FLOAT(Fmsub, return float_multiply_add<Bits>(s, i, env, false, true);)
COSTAR_RISCV_DEFINE_FLOAT(Fnmsub, return float_multiply_add<Bits>(s, i, env, true, false);)
COSTAR_RISCV_DEFINE_FLOAT(Fnmadd, return float_multiply_add<Bits>(s, i, env, true, true);)
COSTAR_RISCV_DEFINE_FLOAT(Fadd, return float_binary<Bits>(s, i, env, sf::add<Bits>);)
COSTAR_RISCV_DEFINE_FLOAT(Fsub, return float_binary<Bits>(s, i, env, sf::subtract<Bits>);)
COSTAR_RISCV_DEFINE_FLOAT(Fmul, return float_binary<Bits>(s, i, env, sf::multiply<Bits>);)
COSTAR_RISCV_DEFINE_FLOAT(Fdiv, return float_binary<Bits>(s, i, env, sf::divide<Bits>);)
COSTAR_RISCV_DEFINE_FLOAT(Fsqrt, return rounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
  return write_float(s, i, sf::square_root(context, read_float<Bits>(s, i.rs1)));
});)
COSTAR_RISCV_DEFINE_FLOAT(Fsgnj, return float_sign<Bits>(s, i, env, [](Bits, Bits b) { return b; });)
COSTAR_RISCV_DEFINE_FLOAT(Fsgnjn, return float_sign<Bits>(s, i, env, [](Bits, Bits b) { return ~b; });)
COSTAR_RISCV_DEFINE_FLOAT(Fsgnjx, return float_sign<Bits>(s, i, env, [](Bits a, Bits b) { return a ^ b; });)
COSTAR_RISCV_DEFINE_FLOAT(Fmin, return unrounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
  return write_float(s, i, sf::minimum(context, read_float<Bits>(s, i.rs1), read_float<Bits>(s, i.rs2)));
});)
COSTAR_RISCV_DEFINE_FLOAT(Fmax, return unrounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
  return write_float(s, i, sf::maximum(context, read_float<Bits>(s, i.rs1), read_float<Bits>(s, i.rs2)));
});)
COSTAR_RISCV_DEFINE_FLOAT(Feq, return float_compare<Bits>(s, i, env, sf::equal<Bits>);)
COSTAR_RISCV_DEFINE_FLOAT(Flt, return float_compare<Bits>(s, i, env, sf::less<Bits>);)
COSTAR_RISCV_DEFINE_FLOAT(Fle, return float_compare<Bits>(s, i, env, sf::less_or_equal<Bits>);)
COSTAR_RISCV_DEFINE_FLOAT(Fclass, if (float_off(s)) return env.illegal(i);
                          return set(s, i, sf::classify(read_float<Bits>(s, i.rs1)));)

template <class Integer, class Bits, class Env>
COSTAR_RISCV_INLINE Next float_to_integer(State& s, const Insn& i, Env& env) {
  return rounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
    return set(s, i, static_cast<uint32_t>(sf::to_integer<Integer>(context, read_float<Bits>(s, i.rs1))));
  });
}
template <class Bits, class Integer, class Env>
COSTAR_RISCV_INLINE Next integer_to_float(State& s, const Insn& i, Env& env) {
  return rounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
    return write_float(s, i, sf::from_integer<Bits>(context, int64_t{static_cast<Integer>(s.x[i.rs1])}));
  });
}
COSTAR_RISCV_DEFINE(FcvtWS) { return float_to_integer<int32_t, uint32_t>(s, i, env); }
COSTAR_RISCV_DEFINE(FcvtWuS) { return float_to_integer<uint32_t, uint32_t>(s, i, env); }
COSTAR_RISCV_DEFINE(FcvtWD) { return float_to_integer<int32_t, uint64_t>(s, i, env); }
COSTAR_RISCV_DEFINE(FcvtWuD) { return float_to_integer<uint32_t, uint64_t>(s, i, env); }
COSTAR_RISCV_DEFINE(FcvtSW) { return integer_to_float<uint32_t, int32_t>(s, i, env); }
COSTAR_RISCV_DEFINE(FcvtSWu) { return integer_to_float<uint32_t, uint32_t>(s, i, env); }
COSTAR_RISCV_DEFINE(FcvtDW) { return integer_to_float<uint64_t, int32_t>(s, i, env); }
COSTAR_RISCV_DEFINE(FcvtDWu) { return integer_to_float<uint64_t, uint32_t>(s, i, env); }
COSTAR_RISCV_DEFINE(FcvtSD) {
  return rounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
    return write_float(s, i, sf::convert<uint32_t>(context, read_float<uint64_t>(s, i.rs1)));
  });
}
COSTAR_RISCV_DEFINE(FcvtDS) {
  return rounded(s, i, env, [&](sf::Context& context) COSTAR_RISCV_INLINED {
    return write_float(s, i, sf::convert<uint64_t>(context, read_float<uint32_t>(s, i.rs1)));
  });
}
COSTAR_RISCV_DEFINE(FmvXW) {
  if (float_off(s)) return env.illegal(i);
  return set(s, i, static_cast<uint32_t>(s.f[i.rs1]));
}
COSTAR_RISCV_DEFINE(FmvWX) {
  if (float_off(s)) return env.illegal(i);
  return write_float(s, i, s.x[i.rs1]);
}

// ── B, Zbkb and Zicond ────────────────────────────────────────────────

COSTAR_RISCV_DEFINE(Sh1add) { return set(s, i, (s.x[i.rs1] << 1) + s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Sh2add) { return set(s, i, (s.x[i.rs1] << 2) + s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Sh3add) { return set(s, i, (s.x[i.rs1] << 3) + s.x[i.rs2]); }

COSTAR_RISCV_DEFINE(Andn) { return set(s, i, s.x[i.rs1] & ~s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Orn) { return set(s, i, s.x[i.rs1] | ~s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Xnor) { return set(s, i, ~(s.x[i.rs1] ^ s.x[i.rs2])); }
COSTAR_RISCV_DEFINE(Clz) { return set(s, i, static_cast<uint32_t>(std::countl_zero(s.x[i.rs1]))); }
COSTAR_RISCV_DEFINE(Ctz) { return set(s, i, static_cast<uint32_t>(std::countr_zero(s.x[i.rs1]))); }
COSTAR_RISCV_DEFINE(Cpop) { return set(s, i, static_cast<uint32_t>(std::popcount(s.x[i.rs1]))); }
COSTAR_RISCV_DEFINE(Max) { return set(s, i, as_signed(s.x[i.rs1]) < as_signed(s.x[i.rs2]) ? s.x[i.rs2] : s.x[i.rs1]); }
COSTAR_RISCV_DEFINE(Maxu) { return set(s, i, s.x[i.rs1] < s.x[i.rs2] ? s.x[i.rs2] : s.x[i.rs1]); }
COSTAR_RISCV_DEFINE(Min) { return set(s, i, as_signed(s.x[i.rs1]) < as_signed(s.x[i.rs2]) ? s.x[i.rs1] : s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(Minu) { return set(s, i, s.x[i.rs1] < s.x[i.rs2] ? s.x[i.rs1] : s.x[i.rs2]); }
COSTAR_RISCV_DEFINE(SextB) { return set(s, i, static_cast<uint32_t>(int32_t{static_cast<int8_t>(s.x[i.rs1])})); }
COSTAR_RISCV_DEFINE(SextH) { return set(s, i, static_cast<uint32_t>(int32_t{static_cast<int16_t>(s.x[i.rs1])})); }
COSTAR_RISCV_DEFINE(ZextH) { return set(s, i, s.x[i.rs1] & 0xFFFF); }
COSTAR_RISCV_DEFINE(Rol) { return set(s, i, std::rotl(s.x[i.rs1], static_cast<int>(s.x[i.rs2] & 31))); }
COSTAR_RISCV_DEFINE(Ror) { return set(s, i, std::rotr(s.x[i.rs1], static_cast<int>(s.x[i.rs2] & 31))); }
COSTAR_RISCV_DEFINE(Rori) { return set(s, i, std::rotr(s.x[i.rs1], i.imm & 31)); }
COSTAR_RISCV_DEFINE(OrcB) { return set(s, i, or_combine_bytes(s.x[i.rs1])); }
COSTAR_RISCV_DEFINE(Rev8) { return set(s, i, __builtin_bswap32(s.x[i.rs1])); }

COSTAR_RISCV_DEFINE(Clmul) { return set(s, i, static_cast<uint32_t>(carryless_multiply(s.x[i.rs1], s.x[i.rs2]))); }
COSTAR_RISCV_DEFINE(Clmulh) {
  return set(s, i, static_cast<uint32_t>(carryless_multiply(s.x[i.rs1], s.x[i.rs2]) >> 32));
}
COSTAR_RISCV_DEFINE(Clmulr) {
  return set(s, i, static_cast<uint32_t>(carryless_multiply(s.x[i.rs1], s.x[i.rs2]) >> 31));
}

COSTAR_RISCV_DEFINE(Bclr) { return set(s, i, s.x[i.rs1] & ~(1u << (s.x[i.rs2] & 31))); }
COSTAR_RISCV_DEFINE(Bext) { return set(s, i, s.x[i.rs1] >> (s.x[i.rs2] & 31) & 1); }
COSTAR_RISCV_DEFINE(Binv) { return set(s, i, s.x[i.rs1] ^ 1u << (s.x[i.rs2] & 31)); }
COSTAR_RISCV_DEFINE(Bset) { return set(s, i, s.x[i.rs1] | 1u << (s.x[i.rs2] & 31)); }
COSTAR_RISCV_DEFINE(Bclri) { return set(s, i, s.x[i.rs1] & ~(1u << (i.imm & 31))); }
COSTAR_RISCV_DEFINE(Bexti) { return set(s, i, s.x[i.rs1] >> (i.imm & 31) & 1); }
COSTAR_RISCV_DEFINE(Binvi) { return set(s, i, s.x[i.rs1] ^ 1u << (i.imm & 31)); }
COSTAR_RISCV_DEFINE(Bseti) { return set(s, i, s.x[i.rs1] | 1u << (i.imm & 31)); }

COSTAR_RISCV_DEFINE(Pack) { return set(s, i, (s.x[i.rs1] & 0xFFFF) | s.x[i.rs2] << 16); }
COSTAR_RISCV_DEFINE(Packh) { return set(s, i, (s.x[i.rs1] & 0xFF) | (s.x[i.rs2] & 0xFF) << 8); }
COSTAR_RISCV_DEFINE(Brev8) { return set(s, i, reverse_bits_in_bytes(s.x[i.rs1])); }
COSTAR_RISCV_DEFINE(Zip) { return set(s, i, interleave(s.x[i.rs1])); }
COSTAR_RISCV_DEFINE(Unzip) { return set(s, i, deinterleave(s.x[i.rs1])); }
COSTAR_RISCV_DEFINE(CzeroEqz) { return set(s, i, s.x[i.rs2] == 0 ? 0 : s.x[i.rs1]); }
COSTAR_RISCV_DEFINE(CzeroNez) { return set(s, i, s.x[i.rs2] != 0 ? 0 : s.x[i.rs1]); }

// ── Zcmp ──────────────────────────────────────────────────────────────

inline constexpr uint8_t kRa = 1, kSp = 2, kA0 = 10, kA1 = 11;

// The registers push and pop handle: ra, s0, s1, s2, ...
constexpr uint8_t stacked_register(unsigned index) {
  if (index == 0) return kRa;
  return static_cast<uint8_t>(index < 3 ? 7 + index : 15 + index);
}

COSTAR_RISCV_DEFINE(CmPush) {
  bool leave = false;
  uint32_t address = s.x[kSp];
  for (unsigned index = i.rs2; index-- > 0;) {
    address -= 4;
    const Next next = env.template store<uint32_t>(address, s.x[stacked_register(index)], -static_cast<int>(index));
    if (next == Next::Trap) return next;
    leave |= next == Next::Leave;
  }
  s.x[kSp] -= static_cast<uint32_t>(i.imm);
  return leave ? Next::Leave : Next::Sequential;
}
// A trap halfway leaves some registers loaded, and sp as it was: executing the
// instruction again is safe.
COSTAR_RISCV_DEFINE(CmPop) {
  bool leave = false;
  uint32_t address = s.x[kSp] + static_cast<uint32_t>(i.imm);
  for (unsigned index = i.rs2; index-- > 0;) {
    address -= 4;
    uint32_t value;
    const Next next = env.template load<uint32_t>(address, value, -static_cast<int>(index));
    if (next == Next::Trap) return next;
    s.x[stacked_register(index)] = value;
    leave |= next == Next::Leave;
  }
  s.x[kSp] += static_cast<uint32_t>(i.imm);
  return leave ? Next::Leave : Next::Sequential;
}
COSTAR_RISCV_DEFINE(CmPopret) {
  const Next popped = CmPop(s, i, pc, env);
  if (popped == Next::Trap) return popped;
  s.pc = s.x[kRa] & ~1u;
  return popped == Next::Leave ? Next::JumpLeave : Next::Jump;
}
COSTAR_RISCV_DEFINE(CmPopretz) {
  const Next next = CmPopret(s, i, pc, env);
  if (next != Next::Trap) s.x[kA0] = 0;
  return next;
}
COSTAR_RISCV_DEFINE(CmMvsa01) {
  s.x[i.rs1] = s.x[kA0];
  s.x[i.rs2] = s.x[kA1];
  return Next::Sequential;
}
COSTAR_RISCV_DEFINE(CmMva01s) {
  const uint32_t second = s.x[i.rs2];
  s.x[kA0] = s.x[i.rs1];
  s.x[kA1] = second;
  return Next::Sequential;
}

#undef COSTAR_RISCV_DEFINE_FLOAT
#undef COSTAR_RISCV_DEFINE

}  // namespace ops

}  // namespace costar::target::riscv
