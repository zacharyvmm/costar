#pragma once

// What each instruction does: the one definition, shared by the interpreter
// and by code translated from an ELF.
//
//   Flow op(Is<Op::AddImm>, Cpu& c, const Insn& i);      // one overload per Op
//
// A Cpu gives the registers and everything that isn't arithmetic:
//
//   State& s;                                            // the registers
//   uint32_t next(const Insn&);                          // address of the next instruction
//   bool load<4>(uint32_t address, uint32_t& value, unsigned flags);   // also 1, 2; zero-extended
//   bool store<4>(uint32_t address, uint32_t value, unsigned flags);   // flags: Insn::kUnprivileged, kAligned
//   bool prepare_fp();                                   // make s.fp_ready true, or raise the fault
//   ...                                                  // and the rarer calls below: search for "c."
//
// Loads, stores and prepare_fp() return false if they raised an exception.
//
// With several cores an access may have to wait for another core, and the whole
// instruction is executed again then (Bus::held()).  What was done must not be
// done twice, so one that makes several accesses says at each how many words
// follow: flags | followed_by(n).  Then none is made before all can be.
//
// ── For a translator ────────────────────────────────────────────────────
// Decode with decode(), and emit for each instruction
//
//   if (passed(c.s, i.cond))                             // unless i.cond is kAlways
//     flow = op(Is<Op::AddImm>{}, c, Insn{...});         // the fields as constants
//
// With a constant Insn every test on its fields disappears, so what is left is
// the instruction's arithmetic.  Give each function its own Cpu whose `s` is a
// local copy of the State, written back before a call that leaves the
// function; the compiler then keeps the guest's registers in the host's, and
// drops flags that are overwritten before they are read.
//
// For the operations with a static target (B, Bl, Cbz, Cbnz) the translator
// can test the condition itself and jump: i.imm is the target.  It is an
// instruction's executor, not op(), that
//   - checks i.cond, and counts the instruction as a cycle either way;
//   - advances s.it after an instruction that didn't fault, other than IT
//     (inside a block known from its IT it is only needed at points where the
//     state is written back);
//   - acts on the Flow returned.

#include <array>
#include <bit>
#include <cstdint>
#include <cstring>

#include "costar/target/arm/decode.hpp"
#include "costar/target/arm/fp.hpp"
#include "costar/target/arm/state.hpp"

namespace costar::target::arm {

#define COSTAR_ALWAYS_INLINE [[gnu::always_inline]] inline

// Where execution goes after an instruction.
enum class Flow : uint8_t {
  Next,        // the next instruction
  Branch,      // the instruction at s.r[15]
  // As above, but the core's state changed (mode, masks, sleep, ...): return
  // to its run loop.
  Sync,
  SyncBranch,
  Fault,  // the instruction did not happen: an exception is pending at its address
};

template <Op>
struct Is {};

// ── Building blocks ───────────────────────────────────────────────────

COSTAR_ALWAYS_INLINE uint32_t reg(const State& s, unsigned n) {
  if (__builtin_constant_p(n) && n == kZero) return 0;
  return s.r[n];
}

COSTAR_ALWAYS_INLINE bool passed(const State& s, unsigned cond) {
  switch (cond) {
    case 0: return s.z == 0;
    case 1: return s.z != 0;
    case 2: return s.c != 0;
    case 3: return s.c == 0;
    case 4: return (s.n >> 31) != 0;
    case 5: return (s.n >> 31) == 0;
    case 6: return (s.v >> 31) != 0;
    case 7: return (s.v >> 31) == 0;
    case 8: return s.c != 0 && s.z != 0;
    case 9: return s.c == 0 || s.z == 0;
    case 10: return ((s.n ^ s.v) >> 31) == 0;
    case 11: return ((s.n ^ s.v) >> 31) != 0;
    case 12: return ((s.n ^ s.v) >> 31) == 0 && s.z != 0;
    case 13: return ((s.n ^ s.v) >> 31) != 0 || s.z == 0;
    default: return true;
  }
}

COSTAR_ALWAYS_INLINE void set_nz(State& s, uint32_t result) { s.n = s.z = result; }

// a + b + carry; SUB is a + ~b + 1, as in the architecture.
COSTAR_ALWAYS_INLINE uint32_t add(State& s, uint32_t a, uint32_t b, uint32_t carry, bool set_flags) {
  const uint32_t result = a + b + carry;
  if (set_flags) {
    set_nz(s, result);
    s.c = static_cast<uint32_t>((uint64_t{a} + b + carry) >> 32);
    s.v = (a ^ result) & (b ^ result);
  }
  return result;
}

// `value` shifted by a constant; amounts are those decode() gives.
COSTAR_ALWAYS_INLINE uint32_t shifted(const State& s, uint32_t value, Shift shift, unsigned amount, uint32_t& carry) {
  if (shift == Shift::Lsl) {
    if (amount == 0) return value;
    carry = value >> (32 - amount) & 1;
    return value << amount;
  }
  if (shift == Shift::Rrx) {
    const uint32_t result = s.c << 31 | value >> 1;
    carry = value & 1;
    return result;
  }
  carry = value >> (amount - 1) & 1;
  switch (shift) {
    case Shift::Lsr: return amount == 32 ? 0 : value >> amount;
    case Shift::Asr: return static_cast<uint32_t>(static_cast<int32_t>(value) >> (amount == 32 ? 31 : amount));
    default: return std::rotr(value, static_cast<int>(amount));
  }
}

struct Second {
  uint32_t value, carry;
};
// The second operand of a register form, and the shifter's carry.
COSTAR_ALWAYS_INLINE Second second(const State& s, const Insn& i) {
  uint32_t carry = s.c;
  const uint32_t value = shifted(s, reg(s, i.rm), i.shift, i.amount, carry);
  return {value, carry};
}
COSTAR_ALWAYS_INLINE Second immediate(const State& s, const Insn& i) {
  return {i.imm, i.amount == kCarryKept ? s.c : i.amount};
}

COSTAR_ALWAYS_INLINE void logical(State& s, const Insn& i, uint32_t result, uint32_t carry) {
  s.r[i.rd] = result;
  if (!i.has(Insn::kSetFlags)) return;
  set_nz(s, result);
  s.c = carry;
}

// For the results that may go to SP.
template <class Cpu>
COSTAR_ALWAYS_INLINE Flow write(Cpu& c, unsigned rd, uint32_t value) {
  if (rd == 13) {
    value &= ~3u;
    if (value < c.s.sp_limit) return c.stack_overflow();
  }
  c.s.r[rd] = value;
  return Flow::Next;
}

// Branch to an address whose lowest bit is the instruction set, or that means
// "return from the exception", or "from the secure function".
template <class Cpu>
COSTAR_ALWAYS_INLINE Flow exchange(Cpu& c, uint32_t target) {
  if ((target & 1) == 0 || target >= 0xFE00'0000) return c.branch_exchange(target);
  c.s.r[15] = target & ~1u;
  return Flow::Branch;
}

constexpr int32_t top_half(uint32_t value) { return static_cast<int16_t>(value >> 16); }
constexpr int32_t bottom_half(uint32_t value) { return static_cast<int16_t>(value); }
constexpr int32_t half(uint32_t value, bool top) { return top ? top_half(value) : bottom_half(value); }

constexpr int64_t kInt32Min = INT32_MIN, kInt32Max = INT32_MAX;
COSTAR_ALWAYS_INLINE uint32_t saturate(State& s, int64_t value, int64_t low, int64_t high) {
  if (value < low || value > high) {
    s.q = 1;
    value = value < low ? low : high;
  }
  return static_cast<uint32_t>(value);
}
COSTAR_ALWAYS_INLINE void overflow_to_q(State& s, int64_t value) {
  if (value != static_cast<int32_t>(value)) s.q = 1;
}

COSTAR_ALWAYS_INLINE uint64_t pair(const State& s, const Insn& i) { return uint64_t{s.r[i.ra]} << 32 | s.r[i.rd]; }
COSTAR_ALWAYS_INLINE void write_pair(State& s, const Insn& i, uint64_t value) {
  s.r[i.rd] = static_cast<uint32_t>(value);
  s.r[i.ra] = static_cast<uint32_t>(value >> 32);
}

#define COSTAR_OP(name) \
  template <class Cpu>  \
  COSTAR_ALWAYS_INLINE Flow op(Is<Op::name>, [[maybe_unused]] Cpu& c, [[maybe_unused]] const Insn& i)

// ── Data processing ───────────────────────────────────────────────────

#define COSTAR_LOGICAL(name, expression)                       \
  COSTAR_OP(name##Imm) {                                       \
    const auto [b, carry] = immediate(c.s, i);                 \
    [[maybe_unused]] const uint32_t a = reg(c.s, i.rn);        \
    logical(c.s, i, expression, carry);                        \
    return Flow::Next;                                         \
  }                                                            \
  COSTAR_OP(name##Reg) {                                       \
    const auto [b, carry] = second(c.s, i);                    \
    [[maybe_unused]] const uint32_t a = reg(c.s, i.rn);        \
    logical(c.s, i, expression, carry);                        \
    return Flow::Next;                                         \
  }
COSTAR_LOGICAL(And, a & b)
COSTAR_LOGICAL(Bic, a & ~b)
COSTAR_LOGICAL(Orr, a | b)
COSTAR_LOGICAL(Orn, a | ~b)
COSTAR_LOGICAL(Eor, a ^ b)
COSTAR_LOGICAL(Mvn, ~b)
#undef COSTAR_LOGICAL

COSTAR_OP(MovImm) {
  logical(c.s, i, i.imm, immediate(c.s, i).carry);
  return Flow::Next;
}
COSTAR_OP(MovReg) {
  const auto [value, carry] = second(c.s, i);
  if (i.rd == 13) return write(c, i.rd, value);
  logical(c.s, i, value, carry);
  return Flow::Next;
}
COSTAR_OP(MovTop) {
  c.s.r[i.rd] = (c.s.r[i.rd] & 0xFFFF) | i.imm << 16;
  return Flow::Next;
}

#define COSTAR_TEST(name, expression)                          \
  COSTAR_OP(name##Imm) {                                       \
    const auto [b, carry] = immediate(c.s, i);                 \
    const uint32_t a = reg(c.s, i.rn);                         \
    set_nz(c.s, expression);                                   \
    c.s.c = carry;                                             \
    return Flow::Next;                                         \
  }                                                            \
  COSTAR_OP(name##Reg) {                                       \
    const auto [b, carry] = second(c.s, i);                    \
    const uint32_t a = reg(c.s, i.rn);                         \
    set_nz(c.s, expression);                                   \
    c.s.c = carry;                                             \
    return Flow::Next;                                         \
  }
COSTAR_TEST(Tst, a & b)
COSTAR_TEST(Teq, a ^ b)
#undef COSTAR_TEST

// Below, `b` is the second operand; flags follow from a + b + carry.
#define COSTAR_ARITHMETIC(name, first, addend, carry, finish)                         \
  COSTAR_OP(name##Imm) {                                                              \
    const uint32_t n = reg(c.s, i.rn), b = i.imm;                                     \
    const uint32_t result = add(c.s, first, addend, carry, i.has(Insn::kSetFlags));   \
    finish;                                                                           \
  }                                                                                   \
  COSTAR_OP(name##Reg) {                                                              \
    const uint32_t n = reg(c.s, i.rn), b = second(c.s, i).value;                      \
    const uint32_t result = add(c.s, first, addend, carry, i.has(Insn::kSetFlags));   \
    finish;                                                                           \
  }
COSTAR_ARITHMETIC(Add, n, b, 0, return write(c, i.rd, result))
COSTAR_ARITHMETIC(Sub, n, ~b, 1, return write(c, i.rd, result))
COSTAR_ARITHMETIC(Adc, n, b, c.s.c, return (c.s.r[i.rd] = result, Flow::Next))
COSTAR_ARITHMETIC(Sbc, n, ~b, c.s.c, return (c.s.r[i.rd] = result, Flow::Next))
COSTAR_ARITHMETIC(Rsb, ~n, b, 1, return (c.s.r[i.rd] = result, Flow::Next))
COSTAR_ARITHMETIC(Cmp, n, ~b, 1, return (void(result), Flow::Next))
COSTAR_ARITHMETIC(Cmn, n, b, 0, return (void(result), Flow::Next))
#undef COSTAR_ARITHMETIC

// Shifts by a register: by its low byte, so by up to 255.
#define COSTAR_SHIFT(name, by_less_than_32, by_32_or_more)                      \
  COSTAR_OP(name) {                                                             \
    const uint32_t value = reg(c.s, i.rn), amount = reg(c.s, i.rm) & 0xFF;      \
    uint32_t result = value, carry = c.s.c;                                     \
    if (amount != 0) {                                                          \
      if (amount < 32) {                                                        \
        by_less_than_32;                                                        \
      } else {                                                                  \
        by_32_or_more;                                                          \
      }                                                                         \
    }                                                                           \
    logical(c.s, i, result, carry);                                             \
    return Flow::Next;                                                          \
  }
COSTAR_SHIFT(LslReg, (result = value << amount, carry = value >> (32 - amount) & 1),
             (result = 0, carry = amount == 32 ? value & 1 : 0))
COSTAR_SHIFT(LsrReg, (result = value >> amount, carry = value >> (amount - 1) & 1),
             (result = 0, carry = amount == 32 ? value >> 31 : 0))
COSTAR_SHIFT(AsrReg,
             (result = static_cast<uint32_t>(static_cast<int32_t>(value) >> amount), carry = value >> (amount - 1) & 1),
             (result = static_cast<uint32_t>(static_cast<int32_t>(value) >> 31), carry = value >> 31))
COSTAR_SHIFT(RorReg, (result = std::rotr(value, static_cast<int>(amount)), carry = result >> 31),
             (result = std::rotr(value, static_cast<int>(amount & 31)), carry = result >> 31))
#undef COSTAR_SHIFT

// ── Bits and bytes ────────────────────────────────────────────────────

COSTAR_OP(Pkhbt) {
  c.s.r[i.rd] = (reg(c.s, i.rn) & 0xFFFF) | (second(c.s, i).value & 0xFFFF'0000);
  return Flow::Next;
}
COSTAR_OP(Pkhtb) {
  c.s.r[i.rd] = (reg(c.s, i.rn) & 0xFFFF'0000) | (second(c.s, i).value & 0xFFFF);
  return Flow::Next;
}
COSTAR_ALWAYS_INLINE uint32_t low_mask(uint32_t width) { return 0xFFFF'FFFFu >> (32 - width); }
COSTAR_OP(Bfi) {
  const uint32_t mask = low_mask(i.imm) << i.amount;
  c.s.r[i.rd] = (c.s.r[i.rd] & ~mask) | (reg(c.s, i.rn) << i.amount & mask);
  return Flow::Next;
}
COSTAR_OP(Ubfx) {
  c.s.r[i.rd] = reg(c.s, i.rn) >> i.amount & low_mask(i.imm);
  return Flow::Next;
}
COSTAR_OP(Sbfx) {
  const uint32_t to_top = 32 - i.imm;
  c.s.r[i.rd] =
      static_cast<uint32_t>(static_cast<int32_t>(reg(c.s, i.rn) >> i.amount << to_top) >> to_top);
  return Flow::Next;
}
COSTAR_OP(Clz) {
  c.s.r[i.rd] = static_cast<uint32_t>(std::countl_zero(reg(c.s, i.rm)));
  return Flow::Next;
}
COSTAR_OP(Rbit) {
  uint32_t x = __builtin_bswap32(reg(c.s, i.rm));
  x = (x >> 4 & 0x0F0F'0F0F) | (x & 0x0F0F'0F0F) << 4;
  x = (x >> 2 & 0x3333'3333) | (x & 0x3333'3333) << 2;
  c.s.r[i.rd] = (x >> 1 & 0x5555'5555) | (x & 0x5555'5555) << 1;
  return Flow::Next;
}
COSTAR_OP(Rev) {
  c.s.r[i.rd] = __builtin_bswap32(reg(c.s, i.rm));
  return Flow::Next;
}
COSTAR_OP(Rev16) {
  c.s.r[i.rd] = std::rotl(__builtin_bswap32(reg(c.s, i.rm)), 16);
  return Flow::Next;
}
COSTAR_OP(Revsh) {
  c.s.r[i.rd] = static_cast<uint32_t>(static_cast<int16_t>(__builtin_bswap16(static_cast<uint16_t>(reg(c.s, i.rm)))));
  return Flow::Next;
}

// Extend a rotated operand, and add rn (SXTAB; SXTB has rn = kZero).
#define COSTAR_EXTEND(name, type)                                                                    \
  COSTAR_OP(name) {                                                                                  \
    const uint32_t value = std::rotr(reg(c.s, i.rm), i.amount);                                      \
    c.s.r[i.rd] = reg(c.s, i.rn) + static_cast<uint32_t>(static_cast<type>(value));                  \
    return Flow::Next;                                                                               \
  }
COSTAR_EXTEND(Sxtb, int8_t)
COSTAR_EXTEND(Sxth, int16_t)
COSTAR_EXTEND(Uxtb, uint8_t)
COSTAR_EXTEND(Uxth, uint16_t)
#undef COSTAR_EXTEND
#define COSTAR_EXTEND16(name, type)                                                                  \
  COSTAR_OP(name) {                                                                                  \
    const uint32_t value = std::rotr(reg(c.s, i.rm), i.amount), n = reg(c.s, i.rn);                  \
    const uint32_t low = n + static_cast<uint32_t>(static_cast<type>(value));                        \
    const uint32_t high = (n >> 16) + static_cast<uint32_t>(static_cast<type>(value >> 16));         \
    c.s.r[i.rd] = high << 16 | (low & 0xFFFF);                                                       \
    return Flow::Next;                                                                               \
  }
COSTAR_EXTEND16(Sxtb16, int8_t)
COSTAR_EXTEND16(Uxtb16, uint8_t)
#undef COSTAR_EXTEND16

COSTAR_OP(Sel) {
  uint32_t mask = 0;
  for (unsigned lane = 0; lane < 4; ++lane) {
    if ((c.s.ge >> lane & 1) != 0) mask |= 0xFFu << (8 * lane);
  }
  c.s.r[i.rd] = (reg(c.s, i.rn) & mask) | (reg(c.s, i.rm) & ~mask);
  return Flow::Next;
}

// ── Saturation and parallel arithmetic ────────────────────────────────

COSTAR_OP(Ssat) {
  const auto value = static_cast<int32_t>(second(c.s, i).value);
  const int64_t limit = int64_t{1} << (i.imm - 1);
  c.s.r[i.rd] = saturate(c.s, value, -limit, limit - 1);
  return Flow::Next;
}
COSTAR_OP(Usat) {
  const auto value = static_cast<int32_t>(second(c.s, i).value);
  c.s.r[i.rd] = saturate(c.s, value, 0, (int64_t{1} << i.imm) - 1);
  return Flow::Next;
}
COSTAR_OP(Ssat16) {
  const uint32_t m = reg(c.s, i.rm);
  const int64_t limit = int64_t{1} << (i.imm - 1);
  const uint32_t low = saturate(c.s, bottom_half(m), -limit, limit - 1);
  const uint32_t high = saturate(c.s, top_half(m), -limit, limit - 1);
  c.s.r[i.rd] = high << 16 | (low & 0xFFFF);
  return Flow::Next;
}
COSTAR_OP(Usat16) {
  const uint32_t m = reg(c.s, i.rm);
  const int64_t limit = (int64_t{1} << i.imm) - 1;
  const uint32_t low = saturate(c.s, bottom_half(m), 0, limit);
  const uint32_t high = saturate(c.s, top_half(m), 0, limit);
  c.s.r[i.rd] = high << 16 | (low & 0xFFFF);
  return Flow::Next;
}

// rd = saturate(rm +- rn), or rm +- saturate(2 rn).
COSTAR_ALWAYS_INLINE void saturating_sum(State& s, const Insn& i, bool twice, bool subtract) {
  int64_t n = static_cast<int32_t>(reg(s, i.rn));
  if (twice) n = static_cast<int32_t>(saturate(s, 2 * n, kInt32Min, kInt32Max));
  const int64_t m = static_cast<int32_t>(reg(s, i.rm));
  s.r[i.rd] = saturate(s, subtract ? m - n : m + n, kInt32Min, kInt32Max);
}
COSTAR_OP(Qadd) { return saturating_sum(c.s, i, false, false), Flow::Next; }
COSTAR_OP(Qsub) { return saturating_sum(c.s, i, false, true), Flow::Next; }
COSTAR_OP(Qdadd) { return saturating_sum(c.s, i, true, false), Flow::Next; }
COSTAR_OP(Qdsub) { return saturating_sum(c.s, i, true, true), Flow::Next; }

// The 36 lane-by-lane additions and subtractions.  `amount` is the operation
// (ADD8 ADD16 ASX - SUB8 SUB16 SAX) and `imm` the prefix: 0 plain (sets GE),
// 1 Q, 2 H, and 4 more if unsigned.
// Without the State, which a call would keep in memory in generated code.
struct Lanes {
  uint32_t result, ge;
};
inline Lanes parallel(unsigned operation, unsigned prefix, uint32_t n, uint32_t m) {
  const bool bytes = (operation & 3) == 0, is_unsigned = (prefix & 4) != 0;
  const unsigned kind = prefix & 3, width = bytes ? 8 : 16, lanes = 32 / width;
  const uint32_t lane_mask = (1u << width) - 1;
  const bool exchange = (operation & 3) == 2;  // ASX and SAX: rm's halves are swapped
  if (exchange) m = std::rotl(m, 16);
  uint32_t result = 0, ge = 0;
  for (unsigned lane = 0; lane < lanes; ++lane) {
    const unsigned shift = lane * width;
    const uint32_t n_bits = n >> shift & lane_mask, m_bits = m >> shift & lane_mask;
    const auto extend = [&](uint32_t value) {
      const auto to_top = static_cast<int>(32 - width);
      return is_unsigned ? static_cast<int32_t>(value) : static_cast<int32_t>(value << to_top) >> to_top;
    };
    const bool low_lane = lane == 0;
    // ASX adds the high halves and subtracts the low ones; SAX the reverse.
    const bool subtract = exchange ? (operation == 2) == low_lane : (operation & 4) != 0;
    int32_t value = subtract ? extend(n_bits) - extend(m_bits) : extend(n_bits) + extend(m_bits);
    if (kind == 0) {
      const bool set = is_unsigned && !subtract ? value > static_cast<int32_t>(lane_mask) : value >= 0;
      if (set) ge |= (bytes ? 1u : 3u) << (bytes ? lane : 2 * lane);
    } else if (kind == 1) {
      const int32_t low = is_unsigned ? 0 : -(1 << (width - 1));
      const int32_t high = is_unsigned ? static_cast<int32_t>(lane_mask) : (1 << (width - 1)) - 1;
      value = value < low ? low : value > high ? high : value;
    } else {
      value >>= 1;
    }
    result |= (static_cast<uint32_t>(value) & lane_mask) << shift;
  }
  return {result, ge};
}
COSTAR_OP(Parallel) {
  const Lanes lanes = parallel(i.amount, i.imm, reg(c.s, i.rn), reg(c.s, i.rm));
  if ((i.imm & 3) == 0) c.s.ge = lanes.ge;
  c.s.r[i.rd] = lanes.result;
  return Flow::Next;
}

COSTAR_OP(Usad8) {
  uint32_t sum = reg(c.s, i.ra);
  for (unsigned shift = 0; shift < 32; shift += 8) {
    const uint32_t a = reg(c.s, i.rn) >> shift & 0xFF, b = reg(c.s, i.rm) >> shift & 0xFF;
    sum += a > b ? a - b : b - a;
  }
  c.s.r[i.rd] = sum;
  return Flow::Next;
}

// ── Multiplication and division ───────────────────────────────────────

COSTAR_OP(Mla) {
  const uint32_t result = reg(c.s, i.rn) * reg(c.s, i.rm) + reg(c.s, i.ra);
  c.s.r[i.rd] = result;
  if (i.has(Insn::kSetFlags)) set_nz(c.s, result);
  return Flow::Next;
}
COSTAR_OP(Mls) {
  c.s.r[i.rd] = reg(c.s, i.ra) - reg(c.s, i.rn) * reg(c.s, i.rm);
  return Flow::Next;
}
COSTAR_ALWAYS_INLINE int64_t signed_product(const State& s, const Insn& i) {
  return int64_t{static_cast<int32_t>(reg(s, i.rn))} * static_cast<int32_t>(reg(s, i.rm));
}
COSTAR_OP(Umull) {
  write_pair(c.s, i, uint64_t{reg(c.s, i.rn)} * reg(c.s, i.rm));
  return Flow::Next;
}
COSTAR_OP(Smull) {
  write_pair(c.s, i, static_cast<uint64_t>(signed_product(c.s, i)));
  return Flow::Next;
}
COSTAR_OP(Umlal) {
  write_pair(c.s, i, pair(c.s, i) + uint64_t{reg(c.s, i.rn)} * reg(c.s, i.rm));
  return Flow::Next;
}
COSTAR_OP(Smlal) {
  write_pair(c.s, i, pair(c.s, i) + static_cast<uint64_t>(signed_product(c.s, i)));
  return Flow::Next;
}
COSTAR_OP(Umaal) {
  write_pair(c.s, i, uint64_t{reg(c.s, i.rn)} * reg(c.s, i.rm) + c.s.r[i.rd] + c.s.r[i.ra]);
  return Flow::Next;
}

// `amount`: bit 1 takes rn's top half, bit 0 rm's.
COSTAR_OP(SmlaHalf) {
  const auto product =
      static_cast<int32_t>(half(reg(c.s, i.rn), (i.amount & 2) != 0) * half(reg(c.s, i.rm), (i.amount & 1) != 0));
  int32_t result;
  c.s.q |= uint32_t{__builtin_add_overflow(product, static_cast<int32_t>(reg(c.s, i.ra)), &result)};
  c.s.r[i.rd] = static_cast<uint32_t>(result);
  return Flow::Next;
}
COSTAR_OP(SmlaWide) {
  const int64_t product = int64_t{static_cast<int32_t>(reg(c.s, i.rn))} * half(reg(c.s, i.rm), (i.amount & 1) != 0);
  int32_t result;
  c.s.q |= uint32_t{__builtin_add_overflow(static_cast<int32_t>(product >> 16), static_cast<int32_t>(reg(c.s, i.ra)), &result)};
  c.s.r[i.rd] = static_cast<uint32_t>(result);
  return Flow::Next;
}
COSTAR_OP(SmlalHalf) {
  const int64_t product = half(reg(c.s, i.rn), (i.amount & 2) != 0) * half(reg(c.s, i.rm), (i.amount & 1) != 0);
  write_pair(c.s, i, pair(c.s, i) + static_cast<uint64_t>(product));
  return Flow::Next;
}
// Both products of halves, added or subtracted; `amount` 1 exchanges rm's.
COSTAR_ALWAYS_INLINE int64_t dual_product(const State& s, const Insn& i, bool subtract) {
  const uint32_t n = reg(s, i.rn), m = std::rotl(reg(s, i.rm), (i.amount & 1) * 16);
  const int64_t low = int64_t{bottom_half(n)} * bottom_half(m), high = int64_t{top_half(n)} * top_half(m);
  return subtract ? low - high : low + high;
}
COSTAR_ALWAYS_INLINE Flow dual_accumulate(State& s, const Insn& i, bool subtract) {
  const int64_t result = dual_product(s, i, subtract) + static_cast<int32_t>(reg(s, i.ra));
  overflow_to_q(s, result);
  s.r[i.rd] = static_cast<uint32_t>(result);
  return Flow::Next;
}
COSTAR_OP(Smlad) { return dual_accumulate(c.s, i, false); }
COSTAR_OP(Smlsd) { return dual_accumulate(c.s, i, true); }
COSTAR_OP(Smlald) {
  write_pair(c.s, i, pair(c.s, i) + static_cast<uint64_t>(dual_product(c.s, i, false)));
  return Flow::Next;
}
COSTAR_OP(Smlsld) {
  write_pair(c.s, i, pair(c.s, i) + static_cast<uint64_t>(dual_product(c.s, i, true)));
  return Flow::Next;
}
// The top word of a 64-bit result; `amount` 1 rounds it.
COSTAR_OP(Smmla) {
  const uint64_t sum = (uint64_t{reg(c.s, i.ra)} << 32) + static_cast<uint64_t>(signed_product(c.s, i));
  c.s.r[i.rd] = static_cast<uint32_t>((sum + (i.amount != 0 ? 0x8000'0000u : 0)) >> 32);
  return Flow::Next;
}
COSTAR_OP(Smmls) {
  const uint64_t difference = (uint64_t{reg(c.s, i.ra)} << 32) - static_cast<uint64_t>(signed_product(c.s, i));
  c.s.r[i.rd] = static_cast<uint32_t>((difference + (i.amount != 0 ? 0x8000'0000u : 0)) >> 32);
  return Flow::Next;
}

COSTAR_OP(Udiv) {
  const uint32_t divisor = reg(c.s, i.rm);
  if (divisor == 0 && c.divide_by_zero_traps()) return Flow::Fault;
  c.s.r[i.rd] = divisor == 0 ? 0 : reg(c.s, i.rn) / divisor;
  return Flow::Next;
}
COSTAR_OP(Sdiv) {
  const int64_t divisor = static_cast<int32_t>(reg(c.s, i.rm));  // 64 bits: INT32_MIN / -1
  if (divisor == 0 && c.divide_by_zero_traps()) return Flow::Fault;
  c.s.r[i.rd] = divisor == 0 ? 0 : static_cast<uint32_t>(static_cast<int32_t>(reg(c.s, i.rn)) / divisor);
  return Flow::Next;
}

// ── Loads and stores ──────────────────────────────────────────────────

inline constexpr unsigned kAccessFlags = Insn::kUnprivileged | Insn::kAligned;

struct Address {
  uint32_t access, updated;
};
COSTAR_ALWAYS_INLINE Address address_of(const State& s, const Insn& i) {
  const uint32_t base = reg(s, i.rn), moved = base + i.imm;
  return {i.has(Insn::kPreIndex) ? moved : base, moved};
}
// A writeback that would take SP below its limit faults before the access.
template <class Cpu>
COSTAR_ALWAYS_INLINE bool within_limit(Cpu& c, unsigned rn, uint32_t updated) {
  if (rn != 13 || updated >= c.s.sp_limit) return true;
  c.stack_overflow();
  return false;
}
COSTAR_ALWAYS_INLINE void write_base(State& s, unsigned rn, uint32_t updated) {
  s.r[rn] = rn == 13 ? updated & ~3u : updated;
}

template <class Cpu>
COSTAR_ALWAYS_INLINE Flow finish_load(Cpu& c, const Insn& i, uint32_t updated, uint32_t value) {
  const uint32_t base = reg(c.s, i.rn);
  if (i.has(Insn::kWriteback)) write_base(c.s, i.rn, updated);
  if (i.rd != 15) {
    c.s.r[i.rd] = i.rd == 13 ? value & ~3u : value;
    return Flow::Next;
  }
  const Flow flow = exchange(c, value);
  if (flow == Flow::Fault && i.has(Insn::kWriteback)) c.s.r[i.rn] = base;
  return flow;
}

#define COSTAR_LOAD(name, size, convert)                                                        \
  COSTAR_OP(name##Imm) {                                                                        \
    const Address a = address_of(c.s, i);                                                       \
    if (i.has(Insn::kWriteback) && !within_limit(c, i.rn, a.updated)) return Flow::Fault;       \
    uint32_t value;                                                                             \
    if (!c.template load<size>(a.access, value, i.flags & kAccessFlags)) return Flow::Fault;    \
    return finish_load(c, i, a.updated, convert);                                               \
  }                                                                                             \
  COSTAR_OP(name##Reg) {                                                                        \
    const uint32_t address = reg(c.s, i.rn) + (reg(c.s, i.rm) << i.amount);                     \
    uint32_t value;                                                                             \
    if (!c.template load<size>(address, value, 0)) return Flow::Fault;                          \
    return finish_load(c, i, 0, convert);                                                       \
  }
COSTAR_LOAD(Ldr, 4, value)
COSTAR_LOAD(Ldrb, 1, value)
COSTAR_LOAD(Ldrh, 2, value)
COSTAR_LOAD(Ldrsb, 1, static_cast<uint32_t>(static_cast<int8_t>(value)))
COSTAR_LOAD(Ldrsh, 2, static_cast<uint32_t>(static_cast<int16_t>(value)))
#undef COSTAR_LOAD

#define COSTAR_STORE(name, size)                                                                         \
  COSTAR_OP(name##Imm) {                                                                                 \
    const Address a = address_of(c.s, i);                                                                \
    if (i.has(Insn::kWriteback) && !within_limit(c, i.rn, a.updated)) return Flow::Fault;                \
    if (!c.template store<size>(a.access, c.s.r[i.rd], i.flags & kAccessFlags)) return Flow::Fault;      \
    if (i.has(Insn::kWriteback)) write_base(c.s, i.rn, a.updated);                                       \
    return Flow::Next;                                                                                   \
  }                                                                                                      \
  COSTAR_OP(name##Reg) {                                                                                 \
    const uint32_t address = reg(c.s, i.rn) + (reg(c.s, i.rm) << i.amount);                              \
    return c.template store<size>(address, c.s.r[i.rd], 0) ? Flow::Next : Flow::Fault;                   \
  }
COSTAR_STORE(Str, 4)
COSTAR_STORE(Strb, 1)
COSTAR_STORE(Strh, 2)
#undef COSTAR_STORE

// In the flags of a load or store: the instruction accesses `words` more after it.
constexpr uint32_t followed_by(uint32_t words) { return words << 8; }
COSTAR_OP(Ldrd) {
  const Address a = address_of(c.s, i);
  if (i.has(Insn::kWriteback) && !within_limit(c, i.rn, a.updated)) return Flow::Fault;
  uint32_t first, second;
  if (!c.template load<4>(a.access, first, Insn::kAligned | followed_by(1))) return Flow::Fault;
  if (!c.template load<4>(a.access + 4, second, Insn::kAligned)) return Flow::Fault;
  if (i.has(Insn::kWriteback)) write_base(c.s, i.rn, a.updated);
  c.s.r[i.rd] = first;
  c.s.r[i.ra] = second;
  return Flow::Next;
}
COSTAR_OP(Strd) {
  const Address a = address_of(c.s, i);
  if (i.has(Insn::kWriteback) && !within_limit(c, i.rn, a.updated)) return Flow::Fault;
  if (!c.template store<4>(a.access, c.s.r[i.rd], Insn::kAligned | followed_by(1))) return Flow::Fault;
  if (!c.template store<4>(a.access + 4, c.s.r[i.ra], Insn::kAligned)) return Flow::Fault;
  if (i.has(Insn::kWriteback)) write_base(c.s, i.rn, a.updated);
  return Flow::Next;
}

// LDM and STM, with PUSH and POP; `imm` is the register list.  An access that
// faults leaves every register as it was, so the instruction can be restarted.
struct Block {
  uint32_t start, updated;
};
COSTAR_ALWAYS_INLINE Block block_of(const State& s, const Insn& i, uint32_t words) {
  const uint32_t base = reg(s, i.rn), size = words * 4;
  return i.has(Insn::kPreIndex) ? Block{base - size, base - size} : Block{base, base + size};
}
// Generated code has a Cpu for each kind of block, that accesses it as a whole:
// kBlock is i.imm, or i.amount of the floating-point operations.
template <class Cpu>
concept KnowsBlock = requires { Cpu::kBlock; };
// Calls f(n) for every n below `end`, without a loop, until one returns false.
template <unsigned end, unsigned n = 0, class Function>
COSTAR_ALWAYS_INLINE bool each(const Function& f) {
  if constexpr (n == end) {
    return true;
  } else {
    return f(n) && each<end, n + 1>(f);
  }
}
// Calls f(n) for every register in `list`.
template <uint32_t list, class Function>
COSTAR_ALWAYS_INLINE void each_register(const Function& f) {
  if constexpr (list != 0) {
    f(static_cast<unsigned>(std::countr_zero(list)));
    each_register<list & (list - 1)>(f);
  }
}
// In a register list.  std::popcount() calls a function where the host may not
// have an instruction for it.
inline constexpr auto kOnes = [] {
  std::array<uint8_t, 256> ones{};
  for (uint32_t byte = 0; byte < 256; ++byte) ones[byte] = static_cast<uint8_t>(std::popcount(byte));
  return ones;
}();
constexpr uint32_t count_registers(uint32_t list) { return uint32_t{kOnes[list & 0xFF]} + kOnes[list >> 8 & 0xFF]; }

COSTAR_OP(Ldm) {
  const uint32_t words = count_registers(i.imm);
  const Block block = block_of(c.s, i, words);
  if (i.has(Insn::kWriteback) && !within_limit(c, i.rn, block.updated)) return Flow::Fault;
  uint32_t values[16];
  unsigned count = 0;
  if constexpr (KnowsBlock<Cpu>) {
    if (!c.template load_block<std::popcount(Cpu::kBlock)>(block.start, values)) return Flow::Fault;
  } else if (const uint8_t* const memory = c.block_to_load(block.start, words)) {
    for (; count < words; ++count) {
      uint32_t word;  // memcpy() into an array whose end the compiler knows may be a call that checks it
      std::memcpy(&word, memory + 4 * count, 4);
      values[count] = word;
    }
  } else {
    uint32_t address = block.start;
    auto left = static_cast<uint32_t>(std::popcount(i.imm));
    for (uint32_t list = i.imm; list != 0; list &= list - 1) {
      if (!c.template load<4>(address, values[count++], Insn::kAligned | followed_by(--left))) return Flow::Fault;
      address += 4;
    }
  }
  const uint32_t base = reg(c.s, i.rn);
  if (i.has(Insn::kWriteback)) write_base(c.s, i.rn, block.updated);
  count = 0;
  if constexpr (KnowsBlock<Cpu>) {
    each_register<Cpu::kBlock & 0x7FFF>([&](unsigned n) __attribute__((always_inline)) { c.s.r[n] = values[count++]; });
  } else {
    for (uint32_t list = i.imm & 0x7FFF; list != 0; list &= list - 1) c.s.r[std::countr_zero(list)] = values[count++];
  }
  if ((i.imm & 0x8000) == 0) return Flow::Next;
  const Flow flow = exchange(c, values[count]);
  if (flow == Flow::Fault && i.has(Insn::kWriteback)) c.s.r[i.rn] = base;
  return flow;
}
COSTAR_OP(Stm) {
  const uint32_t words = count_registers(i.imm);
  const Block block = block_of(c.s, i, words);
  if (i.has(Insn::kWriteback) && !within_limit(c, i.rn, block.updated)) return Flow::Fault;
  if constexpr (KnowsBlock<Cpu>) {
    uint32_t values[16];
    unsigned count = 0;
    each_register<Cpu::kBlock>([&](unsigned n) __attribute__((always_inline)) { values[count++] = c.s.r[n]; });
    if (!c.template store_block<std::popcount(Cpu::kBlock)>(block.start, values)) return Flow::Fault;
  } else if (uint8_t* memory = c.block_to_store(block.start, words)) {
    for (uint32_t list = i.imm; list != 0; list &= list - 1, memory += 4) {
      std::memcpy(memory, &c.s.r[std::countr_zero(list)], 4);
    }
  } else {
    uint32_t address = block.start;
    auto left = static_cast<uint32_t>(std::popcount(i.imm));
    for (uint32_t list = i.imm; list != 0; list &= list - 1) {
      const uint32_t flags = Insn::kAligned | followed_by(--left);
      if (!c.template store<4>(address, c.s.r[std::countr_zero(list)], flags)) return Flow::Fault;
      address += 4;
    }
  }
  if (i.has(Insn::kWriteback)) write_base(c.s, i.rn, block.updated);
  return Flow::Next;
}

// Exclusives: `amount` is the size, `ra` takes the store's status.
COSTAR_OP(Ldrex) {
  uint32_t value;
  if (!c.load_exclusive(reg(c.s, i.rn) + i.imm, i.amount, value)) return Flow::Fault;
  c.s.r[i.rd] = value;
  return Flow::Next;
}
COSTAR_OP(Strex) {
  uint32_t failed;
  if (!c.store_exclusive(reg(c.s, i.rn) + i.imm, i.amount, c.s.r[i.rd], failed)) return Flow::Fault;
  c.s.r[i.ra] = failed;
  return Flow::Next;
}
COSTAR_OP(Clrex) {
  c.clear_exclusive();
  return Flow::Next;
}

// ── Branches ──────────────────────────────────────────────────────────

COSTAR_OP(B) {
  c.s.r[15] = i.imm;
  return Flow::Branch;
}
COSTAR_OP(Bl) {
  c.s.r[14] = c.next(i) | 1;
  c.s.r[15] = i.imm;
  return Flow::Branch;
}
COSTAR_OP(Bx) { return exchange(c, reg(c.s, i.rm)); }
COSTAR_OP(Blx) {
  const uint32_t target = reg(c.s, i.rm);
  c.s.r[14] = c.next(i) | 1;
  if ((target & 1) == 0) return c.leave_thumb(target);
  c.s.r[15] = target & ~1u;
  return Flow::Branch;
}
COSTAR_OP(BranchReg) {  // MOV or ADD to PC: no change of instruction set
  c.s.r[15] = (reg(c.s, i.rm) + i.imm) & ~1u;
  return Flow::Branch;
}
COSTAR_OP(Cbz) {
  if (reg(c.s, i.rn) != 0) return Flow::Next;
  c.s.r[15] = i.imm;
  return Flow::Branch;
}
COSTAR_OP(Cbnz) {
  if (reg(c.s, i.rn) == 0) return Flow::Next;
  c.s.r[15] = i.imm;
  return Flow::Branch;
}
COSTAR_OP(TableBranch) {  // `amount` 1: a table of halfwords
  const uint32_t address = reg(c.s, i.rn) + i.imm + (reg(c.s, i.rm) << i.amount);
  uint32_t halfwords;
  const bool loaded =
      i.amount == 0 ? c.template load<1>(address, halfwords, 0) : c.template load<2>(address, halfwords, 0);
  if (!loaded) return Flow::Fault;
  c.s.r[15] = c.next(i) + 2 * halfwords;
  return Flow::Branch;
}

// ── System ────────────────────────────────────────────────────────────

COSTAR_OP(Nop) { return Flow::Next; }
COSTAR_OP(It) {
  c.s.it = i.imm;
  return Flow::Next;
}
COSTAR_OP(Undefined) { return c.undefined(); }
COSTAR_OP(Unpredictable) { return c.unpredictable(i); }
COSTAR_OP(Coprocessor) { return c.coprocessor(i.imm); }
COSTAR_OP(Wfi) { return c.wait_for_interrupt(); }
COSTAR_OP(Wfe) { return c.wait_for_event(); }
COSTAR_OP(Sev) { return c.send_event(); }
COSTAR_OP(Svc) { return c.supervisor_call(); }
COSTAR_OP(Bkpt) { return c.breakpoint_instruction(i.imm); }
COSTAR_OP(Mrs) { return c.read_special(i.imm, c.s.r[i.rd]); }
COSTAR_OP(Msr) { return c.write_special(i.imm, i.amount, reg(c.s, i.rn)); }
COSTAR_OP(Cps) { return c.change_masks((i.imm & 2) != 0, (i.imm & 1) != 0, i.has(Insn::kVariant)); }
COSTAR_OP(Sg) { return Flow::Next; }  // entering Secure state by one is the core's work: here it did nothing
COSTAR_OP(Bxns) { return c.branch_non_secure(reg(c.s, i.rm), false, c.next(i)); }
COSTAR_OP(Blxns) { return c.branch_non_secure(reg(c.s, i.rm), true, c.next(i)); }
COSTAR_OP(Tt) {
  return c.test_target(reg(c.s, i.rn), i.has(Insn::kVariant), i.has(Insn::kUnprivileged), c.s.r[i.rd]);
}
COSTAR_OP(Vlstm) { return c.lazy_store_fp(reg(c.s, i.rn)); }
COSTAR_OP(Vlldm) { return c.lazy_load_fp(reg(c.s, i.rn)); }

// ── Floating point ────────────────────────────────────────────────────

template <class Cpu>
COSTAR_ALWAYS_INLINE bool fp_ready(Cpu& c) {
  return c.s.fp_ready != 0 || c.prepare_fp();
}

// FPSCR for a function that adds to its flags: a copy, which goes back at the
// end of the statement.  Shown the State itself, a call would keep all of it in
// memory in generated code.
class Status {
 public:
  COSTAR_ALWAYS_INLINE explicit Status(State& state) : state_(state), value_(state.fpscr) {}
  Status(const Status&) = delete;
  COSTAR_ALWAYS_INLINE ~Status() { state_.fpscr = value_; }
  COSTAR_ALWAYS_INLINE operator uint32_t&() { return value_; }

 private:
  State& state_;
  uint32_t value_;
};

// rd = function(rd, rn, rm), in either precision.
template <class Cpu, class Function>
COSTAR_ALWAYS_INLINE Flow fp_operation(Cpu& c, const Insn& i, Function function) {
  if (!fp_ready(c)) return Flow::Fault;
  State& s = c.s;
  if (i.has(Insn::kDouble)) {
    write_d(s, i.rd, function(read_d(s, i.rd), read_d(s, i.rn & 15), read_d(s, i.rm & 15), Status(s)));
  } else {
    s.s[i.rd] = function(s.s[i.rd], s.s[i.rn], s.s[i.rm], Status(s));
  }
  return Flow::Next;
}
#define COSTAR_FP(name, expression)                                                                              \
  COSTAR_OP(name) {                                                                                              \
    return fp_operation(c, i, []([[maybe_unused]] auto d, [[maybe_unused]] auto n, [[maybe_unused]] auto m,      \
                                 [[maybe_unused]] uint32_t& fpscr) { return expression; });                      \
  }
COSTAR_FP(Vadd, fp::add(n, m, fpscr))
COSTAR_FP(Vsub, fp::sub(n, m, fpscr))
COSTAR_FP(Vmul, fp::mul(n, m, fpscr))
COSTAR_FP(Vnmul, fp::negate(fp::mul(n, m, fpscr)))
COSTAR_FP(Vmla, fp::add(d, fp::mul(n, m, fpscr), fpscr))
COSTAR_FP(Vmls, fp::add(d, fp::negate(fp::mul(n, m, fpscr)), fpscr))
COSTAR_FP(Vnmla, fp::add(fp::negate(d), fp::negate(fp::mul(n, m, fpscr)), fpscr))
COSTAR_FP(Vnmls, fp::add(fp::negate(d), fp::mul(n, m, fpscr), fpscr))
COSTAR_FP(Vdiv, fp::div(n, m, fpscr))
COSTAR_FP(Vfma, fp::muladd(d, n, m, fpscr))
COSTAR_FP(Vfms, fp::muladd(d, fp::negate(n), m, fpscr))
COSTAR_FP(Vfnma, fp::muladd(fp::negate(d), fp::negate(n), m, fpscr))
COSTAR_FP(Vfnms, fp::muladd(fp::negate(d), n, m, fpscr))
COSTAR_FP(Vabs, fp::absolute(m))
COSTAR_FP(Vneg, fp::negate(m))
COSTAR_FP(Vsqrt, fp::sqrt(m, fpscr))
COSTAR_FP(VmovReg, m)
COSTAR_FP(Vmaxnm, fp::max_number(n, m, fpscr))
COSTAR_FP(Vminnm, fp::min_number(n, m, fpscr))
#undef COSTAR_FP

COSTAR_OP(VmovImm) {
  if (!fp_ready(c)) return Flow::Fault;
  if (i.has(Insn::kDouble)) {
    write_d(c.s, i.rd, uint64_t{i.imm} << 32);
  } else {
    c.s.s[i.rd] = i.imm;
  }
  return Flow::Next;
}
COSTAR_OP(Vsel) {
  if (!fp_ready(c)) return Flow::Fault;
  const unsigned from = passed(c.s, i.amount) ? i.rn : i.rm;
  if (i.has(Insn::kDouble)) {
    write_d(c.s, i.rd, read_d(c.s, from));
  } else {
    c.s.s[i.rd] = c.s.s[from];
  }
  return Flow::Next;
}
COSTAR_OP(Vcmp) {  // rd with rm, or with zero (kPreIndex)
  if (!fp_ready(c)) return Flow::Fault;
  State& s = c.s;
  const bool with_zero = i.has(Insn::kPreIndex), quiet_is_invalid = i.has(Insn::kVariant);
  const uint32_t flags =
      i.has(Insn::kDouble)
          ? fp::compare(read_d(s, i.rd), with_zero ? uint64_t{0} : read_d(s, i.rm & 15), quiet_is_invalid, Status(s))
          : fp::compare(s.s[i.rd], with_zero ? 0u : s.s[i.rm], quiet_is_invalid, Status(s));
  s.fpscr = (s.fpscr & 0x0FFF'FFFF) | flags;
  return Flow::Next;
}
COSTAR_OP(Vrint) {
  const auto rounding = static_cast<Rounding>(i.amount);
  const bool signal_inexact = i.has(Insn::kVariant);
  return fp_operation(c, i, [=](auto, auto, auto m, uint32_t& fpscr) {
    return fp::round_to_integral(m, rounding, signal_inexact, fpscr);
  });
}
COSTAR_OP(VcvtPrecision) {
  if (!fp_ready(c)) return Flow::Fault;
  if (i.has(Insn::kDouble)) {
    c.s.s[i.rd] = fp::to_single(read_d(c.s, i.rm & 15), Status(c.s));
  } else {
    write_d(c.s, i.rd, fp::to_double(c.s.s[i.rm], Status(c.s)));
  }
  return Flow::Next;
}
COSTAR_OP(VcvtFromHalf) {
  if (!fp_ready(c)) return Flow::Fault;
  const auto value = static_cast<uint16_t>(c.s.s[i.rm] >> (i.has(Insn::kVariant) ? 16 : 0));
  if (i.has(Insn::kDouble)) {
    write_d(c.s, i.rd, fp::from_half<uint64_t>(value, Status(c.s)));
  } else {
    c.s.s[i.rd] = fp::from_half<uint32_t>(value, Status(c.s));
  }
  return Flow::Next;
}
COSTAR_OP(VcvtToHalf) {  // the other half of rd is kept
  if (!fp_ready(c)) return Flow::Fault;
  const uint32_t value = i.has(Insn::kDouble) ? fp::to_half(read_d(c.s, i.rm & 15), Status(c.s))
                                              : fp::to_half(c.s.s[i.rm], Status(c.s));
  const uint32_t old = c.s.s[i.rd];
  c.s.s[i.rd] = i.has(Insn::kVariant) ? value << 16 | (old & 0xFFFF) : (old & 0xFFFF'0000) | value;
  return Flow::Next;
}
COSTAR_OP(VcvtToInt) {
  if (!fp_ready(c)) return Flow::Fault;
  const auto rounding = static_cast<Rounding>(i.amount);
  const bool is_unsigned = i.has(Insn::kUnsigned);
  c.s.s[i.rd] = i.has(Insn::kDouble)
                    ? fp::to_integer(read_d(c.s, i.rm & 15), 32, 0, is_unsigned, rounding, Status(c.s))
                    : fp::to_integer(c.s.s[i.rm], 32, 0, is_unsigned, rounding, Status(c.s));
  return Flow::Next;
}
COSTAR_OP(VcvtFromInt) {
  if (!fp_ready(c)) return Flow::Fault;
  const bool is_unsigned = i.has(Insn::kUnsigned);
  const uint32_t value = c.s.s[i.rm];
  if (i.has(Insn::kDouble)) {
    write_d(c.s, i.rd, fp::from_integer<uint64_t>(value, 32, 0, is_unsigned, false, Status(c.s)));
  } else {
    c.s.s[i.rd] = fp::from_integer<uint32_t>(value, 32, 0, is_unsigned, false, Status(c.s));
  }
  return Flow::Next;
}
// Fixed point, in place: `imm` bits wide, `amount` of them fraction.
COSTAR_OP(VcvtToFixed) {
  if (!fp_ready(c)) return Flow::Fault;
  const bool is_unsigned = i.has(Insn::kUnsigned), dp = i.has(Insn::kDouble);
  const uint32_t value =
      dp ? fp::to_integer(read_d(c.s, i.rd), i.imm, i.amount, is_unsigned, Rounding::Zero, Status(c.s))
         : fp::to_integer(c.s.s[i.rd], i.imm, i.amount, is_unsigned, Rounding::Zero, Status(c.s));
  if (dp) {
    const bool negative = !is_unsigned && (value >> 31) != 0;
    write_d(c.s, i.rd, negative ? 0xFFFF'FFFF'0000'0000 | value : value);
  } else {
    c.s.s[i.rd] = value;
  }
  return Flow::Next;
}
COSTAR_OP(VcvtFromFixed) {
  if (!fp_ready(c)) return Flow::Fault;
  const bool is_unsigned = i.has(Insn::kUnsigned);
  if (i.has(Insn::kDouble)) {
    const auto value = static_cast<uint32_t>(read_d(c.s, i.rd));
    write_d(c.s, i.rd, fp::from_integer<uint64_t>(value, i.imm, i.amount, is_unsigned, true, Status(c.s)));
  } else {
    c.s.s[i.rd] = fp::from_integer<uint32_t>(c.s.s[i.rd], i.imm, i.amount, is_unsigned, true, Status(c.s));
  }
  return Flow::Next;
}

// Floating-point loads and stores name S registers even for doubles: a double
// is two words in memory.
COSTAR_OP(Vldr) {
  if (!fp_ready(c)) return Flow::Fault;
  const uint32_t address = reg(c.s, i.rn) + i.imm;
  uint32_t low, high = 0;
  const uint32_t following = i.has(Insn::kDouble) ? 1 : 0;
  if (!c.template load<4>(address, low, Insn::kAligned | followed_by(following))) return Flow::Fault;
  if (i.has(Insn::kDouble)) {
    if (!c.template load<4>(address + 4, high, Insn::kAligned)) return Flow::Fault;
    c.s.s[i.rd + 1u] = high;
  }
  c.s.s[i.rd] = low;
  return Flow::Next;
}
COSTAR_OP(Vstr) {
  if (!fp_ready(c)) return Flow::Fault;
  const uint32_t address = reg(c.s, i.rn) + i.imm;
  const uint32_t following = i.has(Insn::kDouble) ? 1 : 0;
  if (!c.template store<4>(address, c.s.s[i.rd], Insn::kAligned | followed_by(following))) return Flow::Fault;
  if (!i.has(Insn::kDouble)) return Flow::Next;
  return c.template store<4>(address + 4, c.s.s[i.rd + 1u], Insn::kAligned) ? Flow::Next : Flow::Fault;
}
COSTAR_OP(Vldm) {  // `amount` registers from rd; the block is `imm` bytes
  if (!fp_ready(c)) return Flow::Fault;
  const Block block = block_of(c.s, i, i.imm / 4);
  if (i.has(Insn::kWriteback) && !within_limit(c, i.rn, block.updated)) return Flow::Fault;
  const auto load = [&](unsigned n) __attribute__((always_inline)) {
    uint32_t value;
    if (!c.template load<4>(block.start + 4 * n, value, Insn::kAligned | followed_by(i.amount - 1u - n))) return false;
    c.s.s[i.rd + n] = value;
    return true;
  };
  if constexpr (KnowsBlock<Cpu>) {
    if (!each<Cpu::kBlock>(load)) return Flow::Fault;
  } else {
    for (unsigned n = 0; n < i.amount; ++n) {
      if (!load(n)) return Flow::Fault;
    }
  }
  if (i.has(Insn::kWriteback)) write_base(c.s, i.rn, block.updated);
  return Flow::Next;
}
COSTAR_OP(Vstm) {
  if (!fp_ready(c)) return Flow::Fault;
  const Block block = block_of(c.s, i, i.imm / 4);
  if (i.has(Insn::kWriteback) && !within_limit(c, i.rn, block.updated)) return Flow::Fault;
  const auto store = [&](unsigned n) __attribute__((always_inline)) {
    return c.template store<4>(block.start + 4 * n, c.s.s[i.rd + n], Insn::kAligned | followed_by(i.amount - 1u - n));
  };
  if constexpr (KnowsBlock<Cpu>) {
    if (!each<Cpu::kBlock>(store)) return Flow::Fault;
  } else {
    for (unsigned n = 0; n < i.amount; ++n) {
      if (!store(n)) return Flow::Fault;
    }
  }
  if (i.has(Insn::kWriteback)) write_base(c.s, i.rn, block.updated);
  return Flow::Next;
}
COSTAR_OP(VmovToCore) {
  if (!fp_ready(c)) return Flow::Fault;
  c.s.r[i.rd] = c.s.s[i.rm];
  return Flow::Next;
}
COSTAR_OP(VmovFromCore) {
  if (!fp_ready(c)) return Flow::Fault;
  c.s.s[i.rm] = c.s.r[i.rd];
  return Flow::Next;
}
COSTAR_OP(VmovToCore2) {
  if (!fp_ready(c)) return Flow::Fault;
  c.s.r[i.rd] = c.s.s[i.rm];
  c.s.r[i.ra] = c.s.s[i.rm + 1u];
  return Flow::Next;
}
COSTAR_OP(VmovFromCore2) {
  if (!fp_ready(c)) return Flow::Fault;
  c.s.s[i.rm] = c.s.r[i.rd];
  c.s.s[i.rm + 1u] = c.s.r[i.ra];
  return Flow::Next;
}
COSTAR_OP(Vmrs) {
  if (!fp_ready(c)) return Flow::Fault;
  if (i.rd == 15) {
    write_nzcv(c.s, c.s.fpscr);
  } else {
    c.s.r[i.rd] = c.s.fpscr;
  }
  return Flow::Next;
}
inline constexpr uint32_t kFpscrWritable = 0xF7C0'009F;
COSTAR_OP(Vmsr) {
  if (!fp_ready(c)) return Flow::Fault;
  c.s.fpscr = c.s.r[i.rd] & kFpscrWritable;
  return Flow::Next;
}

#undef COSTAR_OP

}  // namespace costar::target::arm
