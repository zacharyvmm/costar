#pragma once

#include <bit>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <type_traits>

#include "costar/target/host_fma.hpp"
#include "costar/uint128.hpp"

// IEEE 754 binary32 and binary64 as RISC-V defines them: every rounding mode,
// the five accrued flags, tininess detected after rounding, and NaN results
// that are always the canonical one.
//
// Computed with integers, so results and flags don't depend on the host.  Once
// the inexact flag is up, most results come from the host's own arithmetic
// instead, which can then only give the same answer (see host_result).
namespace costar::target::riscv::softfloat {

enum class Round : uint8_t { NearestEven = 0, ToZero = 1, Down = 2, Up = 3, NearestMax = 4 };

enum Flag : uint8_t { kInexact = 1, kUnderflow = 2, kOverflow = 4, kDivideByZero = 8, kInvalid = 16 };

struct Context {
  Round round;
  uint8_t& flags;
};

// Bits is uint32_t for binary32 and uint64_t for binary64.
template <class Bits>
struct Format;
template <>
struct Format<uint32_t> {
  using Host = float;
  static constexpr int kPrecision = 24, kBias = 127, kMaxField = 0xFF;
};
template <>
struct Format<uint64_t> {
  using Host = double;
  static constexpr int kPrecision = 53, kBias = 1023, kMaxField = 0x7FF;
};

template <class Bits>
inline constexpr int kFractionBits = Format<Bits>::kPrecision - 1;
template <class Bits>
inline constexpr Bits kSign = Bits{1} << (sizeof(Bits) * 8 - 1);
template <class Bits>
inline constexpr Bits kInfinity = Bits(Format<Bits>::kMaxField) << kFractionBits<Bits>;
template <class Bits>
inline constexpr Bits kQuietBit = Bits{1} << (kFractionBits<Bits> - 1);
template <class Bits>
inline constexpr Bits kNaN = kInfinity<Bits> | kQuietBit<Bits>;

template <class Bits>
constexpr bool is_nan(Bits a) {
  return (a & ~kSign<Bits>) > kInfinity<Bits>;
}
template <class Bits>
constexpr bool is_signaling(Bits a) {
  return is_nan(a) && (a & kQuietBit<Bits>) == 0;
}
template <class Bits>
constexpr bool is_infinite(Bits a) {
  return (a & ~kSign<Bits>) == kInfinity<Bits>;
}
template <class Bits>
constexpr bool is_zero(Bits a) {
  return (a & ~kSign<Bits>) == 0;
}
template <class Bits>
constexpr bool is_negative(Bits a) {
  return (a & kSign<Bits>) != 0;
}

// A finite, nonzero number: significand / 2^63 * 2^exponent, with bit 63 of
// the significand set.
struct Unpacked {
  bool negative;
  int exponent;
  uint64_t significand;
};

template <class Bits>
constexpr Unpacked unpack(Bits a) {
  const int field = static_cast<int>((a & ~kSign<Bits>) >> kFractionBits<Bits>);
  const uint64_t fraction = a & ((Bits{1} << kFractionBits<Bits>) - 1);
  if (field == 0) {  // subnormal
    const int zeros = std::countl_zero(fraction);
    const int exponent = 1 - Format<Bits>::kBias + (63 - kFractionBits<Bits>) - zeros;
    return {is_negative(a), exponent, fraction << zeros};
  }
  const uint64_t significand = fraction | uint64_t{1} << kFractionBits<Bits>;
  return {is_negative(a), field - Format<Bits>::kBias, significand << (63 - kFractionBits<Bits>)};
}

// Shifted right, with any bits lost collected in the lowest one.
template <class Wide>
constexpr Wide shift_right_sticky(Wide value, unsigned count) {
  constexpr unsigned kBits = sizeof(Wide) * 8;
  if (count == 0) return value;
  if (count >= kBits) return value != 0;
  const Wide lost = value << (kBits - count);
  return value >> count | Wide(lost != 0);
}

// Whether to add one to the last place kept, given what lies below it.
constexpr bool rounds_up(Round round, bool negative, bool odd, uint64_t below, uint64_t half) {
  switch (round) {
    case Round::NearestEven: return below > half || (below == half && odd);
    case Round::NearestMax: return below >= half;
    case Round::Down: return negative && below != 0;
    case Round::Up: return !negative && below != 0;
    case Round::ToZero: return false;
  }
  return false;
}

template <class Bits>
constexpr Bits round_and_pack(Context& context, Unpacked value) {
  using F = Format<Bits>;
  constexpr int kExtra = 64 - F::kPrecision;
  constexpr uint64_t kBelow = (uint64_t{1} << kExtra) - 1;
  constexpr uint64_t kHalf = uint64_t{1} << (kExtra - 1);
  constexpr int kMinExponent = 1 - F::kBias;
  const Bits sign = value.negative ? kSign<Bits> : 0;
  const auto up = [&](uint64_t significand) {
    const bool odd = (significand >> kExtra & 1) != 0;
    return rounds_up(context.round, value.negative, odd, significand & kBelow, kHalf);
  };

  uint64_t significand = value.significand;
  if (value.exponent < kMinExponent) {
    const uint64_t all_ones = ~uint64_t{0} >> kExtra;
    const bool carries_to_normal =
        value.exponent == kMinExponent - 1 && significand >> kExtra == all_ones && up(significand);
    significand = shift_right_sticky(significand, static_cast<unsigned>(kMinExponent - value.exponent));
    const bool inexact = (significand & kBelow) != 0;
    if (inexact) context.flags |= carries_to_normal ? kInexact : kInexact | kUnderflow;
    // A carry out of the fraction gives the smallest normal number.
    return sign | static_cast<Bits>((significand >> kExtra) + up(significand));
  }

  int exponent = value.exponent;
  const bool inexact = (significand & kBelow) != 0;
  uint64_t rounded = (significand >> kExtra) + up(significand);
  if (rounded >> F::kPrecision != 0) {
    rounded >>= 1;
    ++exponent;
  }
  if (exponent > F::kBias) {
    context.flags |= kOverflow | kInexact;
    const bool to_infinity = rounds_up(context.round, value.negative, true, kHalf + 1, kHalf);
    return sign | (to_infinity ? kInfinity<Bits> : kInfinity<Bits> - 1);
  }
  if (inexact) context.flags |= kInexact;
  const Bits field = static_cast<Bits>(exponent + F::kBias) << kFractionBits<Bits>;
  const Bits fraction = static_cast<Bits>(rounded) & ((Bits{1} << kFractionBits<Bits>) - 1);
  return sign | field | fraction;
}

// A nonzero number like Unpacked, but with bit 125 as the unit.
struct Wide {
  bool negative;
  int exponent;
  u128 significand;
};

constexpr Unpacked narrow(Wide value) {
  const auto high = static_cast<uint64_t>(value.significand >> 64);
  const auto low = static_cast<uint64_t>(value.significand);
  const int zeros = high != 0 ? std::countl_zero(high) : 64 + std::countl_zero(low);
  const u128 normalized = value.significand << zeros;
  const bool sticky = static_cast<uint64_t>(normalized) != 0;
  return {value.negative, value.exponent + 2 - zeros, static_cast<uint64_t>(normalized >> 64) | sticky};
}

constexpr Wide widen(Unpacked value) { return {value.negative, value.exponent, u128{value.significand} << 62}; }

// Both have at most 106 significant bits, so whenever the smaller one loses
// bits to alignment the result keeps far more than the 53 it is rounded to.
template <class Bits>
constexpr Bits add_wide(Context& context, Wide a, Wide b) {
  if (a.exponent < b.exponent || (a.exponent == b.exponent && a.significand < b.significand)) {
    const Wide larger = b;
    b = a;
    a = larger;
  }
  const u128 aligned = shift_right_sticky(b.significand, static_cast<unsigned>(a.exponent - b.exponent));
  // With unnormalized operands (a product in [2, 4)) `b` may still be larger.
  const bool swapped = aligned > a.significand;
  Wide sum{swapped && a.negative != b.negative ? b.negative : a.negative, a.exponent, 0};
  if (a.negative == b.negative) {
    sum.significand = a.significand + aligned;
  } else {
    sum.significand = swapped ? aligned - a.significand : a.significand - aligned;
  }
  if (sum.significand == 0) return context.round == Round::Down ? kSign<Bits> : Bits{0};
  return round_and_pack<Bits>(context, narrow(sum));
}

template <class Bits>
constexpr Bits invalid(Context& context) {
  context.flags |= kInvalid;
  return kNaN<Bits>;
}

template <class Bits, class... Rest>
constexpr Bits propagate_nan(Context& context, Bits a, Rest... rest) {
  if (is_signaling(a) || (is_signaling(rest) || ...)) context.flags |= kInvalid;
  return kNaN<Bits>;
}

// ── The host's arithmetic ─────────────────────────────────────────────

template <class Bits>
typename Format<Bits>::Host to_host(Bits a) {
  return std::bit_cast<typename Format<Bits>::Host>(a);
}

// The host rounds to nearest even and its flags aren't read.  That is enough
// when inexact is already set and the result is an ordinary number: no other
// flag can go with one.
template <class Bits>
bool host_usable(const Context& context) {
  return FLT_EVAL_METHOD == 0 && context.round == Round::NearestEven && (context.flags & kInexact) != 0;
}
template <class Bits>
bool host_result(typename Format<Bits>::Host result, Bits& bits) {
  bits = std::bit_cast<Bits>(result);
  const Bits magnitude = bits & ~kSign<Bits>;
  constexpr Bits kTwiceSmallestNormal = Bits{2} << kFractionBits<Bits>;
  return magnitude >= kTwiceSmallestNormal && magnitude < kInfinity<Bits>;
}

// ── Arithmetic ────────────────────────────────────────────────────────

template <class Bits>
Bits add(Context& context, Bits a, Bits b) {
  if (Bits quick; host_usable<Bits>(context) && host_result(to_host(a) + to_host(b), quick)) return quick;
  if (is_nan(a) || is_nan(b)) return propagate_nan(context, a, b);
  if (is_infinite(a)) return is_infinite(b) && a != b ? invalid<Bits>(context) : a;
  if (is_infinite(b)) return b;
  if (is_zero(a) && is_zero(b)) {
    if (a == b) return a;
    return context.round == Round::Down ? kSign<Bits> : Bits{0};
  }
  if (is_zero(a)) return b;
  if (is_zero(b)) return a;
  return add_wide<Bits>(context, widen(unpack(a)), widen(unpack(b)));
}

template <class Bits>
Bits subtract(Context& context, Bits a, Bits b) {
  return add(context, a, is_nan(b) ? b : b ^ kSign<Bits>);
}

template <class Bits>
Bits multiply(Context& context, Bits a, Bits b) {
  if (Bits quick; host_usable<Bits>(context) && host_result(to_host(a) * to_host(b), quick)) return quick;
  if (is_nan(a) || is_nan(b)) return propagate_nan(context, a, b);
  const Bits sign = (a ^ b) & kSign<Bits>;
  if (is_infinite(a) || is_infinite(b)) {
    return is_zero(a) || is_zero(b) ? invalid<Bits>(context) : sign | kInfinity<Bits>;
  }
  if (is_zero(a) || is_zero(b)) return sign;
  const Unpacked x = unpack(a), y = unpack(b);
  const Wide product{sign != 0, x.exponent + y.exponent + 1, u128{x.significand} * y.significand >> 2};
  return round_and_pack<Bits>(context, narrow({product.negative, product.exponent, product.significand}));
}

// a * b + c, rounded once.
template <class Bits>
Bits multiply_add(Context& context, Bits a, Bits b, Bits c) {
  if (Bits quick; kHostFma && host_usable<Bits>(context) &&
                  host_result(std::fma(to_host(a), to_host(b), to_host(c)), quick)) {
    return quick;
  }
  const bool undefined_product = (is_infinite(a) && is_zero(b)) || (is_zero(a) && is_infinite(b));
  if (undefined_product) context.flags |= kInvalid;
  if (undefined_product || is_nan(a) || is_nan(b) || is_nan(c)) return propagate_nan(context, a, b, c);
  const Bits sign = (a ^ b) & kSign<Bits>;
  if (is_infinite(a) || is_infinite(b)) {
    return is_infinite(c) && (c & kSign<Bits>) != sign ? invalid<Bits>(context) : sign | kInfinity<Bits>;
  }
  if (is_infinite(c)) return c;
  if (is_zero(a) || is_zero(b)) {
    if (!is_zero(c) || c == sign) return c;
    return context.round == Round::Down ? kSign<Bits> : Bits{0};
  }
  const Unpacked x = unpack(a), y = unpack(b);
  const Wide product{sign != 0, x.exponent + y.exponent + 1, u128{x.significand} * y.significand >> 2};
  if (is_zero(c)) return round_and_pack<Bits>(context, narrow(product));
  return add_wide<Bits>(context, product, widen(unpack(c)));
}

template <class Bits>
Bits divide(Context& context, Bits a, Bits b) {
  if (Bits quick; host_usable<Bits>(context) && !is_zero(b) && host_result(to_host(a) / to_host(b), quick)) {
    return quick;
  }
  if (is_nan(a) || is_nan(b)) return propagate_nan(context, a, b);
  const Bits sign = (a ^ b) & kSign<Bits>;
  if (is_infinite(a)) return is_infinite(b) ? invalid<Bits>(context) : sign | kInfinity<Bits>;
  if (is_infinite(b)) return sign;
  if (is_zero(b)) {
    if (is_zero(a)) return invalid<Bits>(context);
    context.flags |= kDivideByZero;
    return sign | kInfinity<Bits>;
  }
  if (is_zero(a)) return sign;
  const Unpacked x = unpack(a), y = unpack(b);
  const bool below_one = x.significand < y.significand;
  const u128 dividend = u128{x.significand} << (below_one ? 64 : 63);
  const auto quotient = static_cast<uint64_t>(dividend / y.significand);
  const bool sticky = dividend % y.significand != 0;
  return round_and_pack<Bits>(context, {sign != 0, x.exponent - y.exponent - below_one, quotient | sticky});
}

constexpr uint64_t integer_sqrt(u128 value) {
  uint64_t root = 0;
  for (int bit = 63; bit >= 0; --bit) {
    const uint64_t trial = root | uint64_t{1} << bit;
    if (u128{trial} * trial <= value) root = trial;
  }
  return root;
}

template <class Bits>
Bits square_root(Context& context, Bits a) {
  if (Bits quick; host_usable<Bits>(context) && !is_negative(a) && host_result(std::sqrt(to_host(a)), quick)) {
    return quick;
  }
  if (is_nan(a)) return propagate_nan(context, a);
  if (is_zero(a)) return a;
  if (is_negative(a)) return invalid<Bits>(context);
  if (is_infinite(a)) return a;
  const Unpacked x = unpack(a);
  const bool odd = (x.exponent & 1) != 0;
  const u128 radicand = u128{x.significand} << (odd ? 64 : 63);
  const uint64_t root = integer_sqrt(radicand);
  const bool sticky = u128{root} * root != radicand;
  return round_and_pack<Bits>(context, {false, (x.exponent - odd) / 2, root | sticky});
}

// ── Comparison ────────────────────────────────────────────────────────

template <class Bits>
constexpr bool less_ordered(Bits a, Bits b) {
  if (is_zero(a) && is_zero(b)) return false;
  if (is_negative(a) != is_negative(b)) return is_negative(a);
  return is_negative(a) ? a > b : a < b;
}

template <class Bits>
constexpr bool equal(Context& context, Bits a, Bits b) {
  if (is_signaling(a) || is_signaling(b)) context.flags |= kInvalid;
  if (is_nan(a) || is_nan(b)) return false;
  return a == b || (is_zero(a) && is_zero(b));
}

template <class Bits>
constexpr bool less(Context& context, Bits a, Bits b) {
  if (is_nan(a) || is_nan(b)) {
    context.flags |= kInvalid;
    return false;
  }
  return less_ordered(a, b);
}

template <class Bits>
constexpr bool less_or_equal(Context& context, Bits a, Bits b) {
  if (is_nan(a) || is_nan(b)) {
    context.flags |= kInvalid;
    return false;
  }
  return !less_ordered(b, a);
}

// Of two zeros, -0 is the smaller.  A NaN gives way to a number.
template <class Bits>
constexpr Bits minimum(Context& context, Bits a, Bits b) {
  if (is_signaling(a) || is_signaling(b)) context.flags |= kInvalid;
  if (is_nan(a)) return is_nan(b) ? kNaN<Bits> : b;
  if (is_nan(b)) return a;
  if (is_zero(a) && is_zero(b)) return a | b;
  return less_ordered(a, b) ? a : b;
}

template <class Bits>
constexpr Bits maximum(Context& context, Bits a, Bits b) {
  if (is_signaling(a) || is_signaling(b)) context.flags |= kInvalid;
  if (is_nan(a)) return is_nan(b) ? kNaN<Bits> : b;
  if (is_nan(b)) return a;
  if (is_zero(a) && is_zero(b)) return a & b;
  return less_ordered(a, b) ? b : a;
}

// FCLASS's ten one-hot classes.
template <class Bits>
constexpr uint32_t classify(Bits a) {
  if (is_nan(a)) return is_signaling(a) ? 1u << 8 : 1u << 9;
  const bool negative = is_negative(a);
  if (is_infinite(a)) return negative ? 1u << 0 : 1u << 7;
  if (is_zero(a)) return negative ? 1u << 3 : 1u << 4;
  const bool subnormal = (a & kInfinity<Bits>) == 0;
  if (subnormal) return negative ? 1u << 2 : 1u << 5;
  return negative ? 1u << 1 : 1u << 6;
}

// ── Conversion ────────────────────────────────────────────────────────

// To int32_t or uint32_t.  Out of range gives the nearest limit, and NaN the
// largest value; both are invalid, and not inexact.
template <class Integer, class Bits>
constexpr Integer to_integer(Context& context, Bits a) {
  static_assert(sizeof(Integer) == 4);
  constexpr bool kSigned = std::is_signed_v<Integer>;
  constexpr uint64_t kLargest = kSigned ? 0x7FFF'FFFF : 0xFFFF'FFFF;
  constexpr uint64_t kLargestNegative = kSigned ? 0x8000'0000 : 0;
  const bool negative = !is_nan(a) && is_negative(a);
  const uint64_t limit = negative ? kLargestNegative : kLargest;
  const auto saturated = static_cast<Integer>(static_cast<uint32_t>(negative ? 0 - limit : limit));
  if (is_zero(a)) return 0;
  if (is_nan(a) || is_infinite(a)) return context.flags |= kInvalid, saturated;

  const Unpacked x = unpack(a);
  if (x.exponent > 32) return context.flags |= kInvalid, saturated;
  // An integer part of at most 33 bits, above 30 bits of fraction.
  const uint64_t fixed = shift_right_sticky(x.significand, static_cast<unsigned>(33 - x.exponent));
  constexpr uint64_t kOne = uint64_t{1} << 30;
  const uint64_t below = fixed & (kOne - 1);
  const uint64_t whole = fixed / kOne;
  const uint64_t magnitude = whole + rounds_up(context.round, negative, (whole & 1) != 0, below, kOne / 2);
  if (magnitude > limit) return context.flags |= kInvalid, saturated;
  if (below != 0) context.flags |= kInexact;
  return static_cast<Integer>(static_cast<uint32_t>(negative ? 0 - magnitude : magnitude));
}

template <class Bits, class Integer>
constexpr Bits from_integer(Context& context, Integer value) {
  if (value == 0) return 0;
  const bool negative = value < 0;
  const uint64_t magnitude = negative ? 0 - static_cast<uint64_t>(value) : static_cast<uint64_t>(value);
  const int zeros = std::countl_zero(magnitude);
  return round_and_pack<Bits>(context, {negative, 63 - zeros, magnitude << zeros});
}

template <class To, class From>
constexpr To convert(Context& context, From a) {
  if (is_nan(a)) {
    if (is_signaling(a)) context.flags |= kInvalid;
    return kNaN<To>;
  }
  const To sign = is_negative(a) ? kSign<To> : 0;
  if (is_infinite(a)) return sign | kInfinity<To>;
  if (is_zero(a)) return sign;
  return round_and_pack<To>(context, unpack(a));
}

}  // namespace costar::target::riscv::softfloat
