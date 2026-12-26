#pragma once

#include <bit>
#include <cmath>
#include <cstdint>

#include "costar/target/arm/decode.hpp"
#include "costar/target/host_fma.hpp"

namespace costar::target::arm::fp {

// Floating-point arithmetic exactly as the Arm architecture defines it, with
// integers only: every NaN, rounding mode, flush-to-zero and exception flag is
// the same on every host.  F is a value's bits, uint32_t (single) or uint64_t
// (double); `fpscr` gives the modes and collects the exception flags.
//
// add, sub, mul, div, sqrt and muladd first try the host's arithmetic, where
// the result is known to be the same (see `quick`).

// FPSCR
inline constexpr uint32_t kInvalid = 1u << 0, kDivideByZero = 1u << 1, kOverflow = 1u << 2, kUnderflow = 1u << 3,
                          kInexact = 1u << 4, kInputDenormal = 1u << 7;
inline constexpr uint32_t kRoundingMask = 3u << 22, kFlushToZero = 1u << 24, kDefaultNan = 1u << 25,
                          kAlternativeHalf = 1u << 26;

template <class F>
F slow_add(F a, F b, uint32_t& fpscr);
template <class F>
F slow_mul(F a, F b, uint32_t& fpscr);
template <class F>
F slow_div(F a, F b, uint32_t& fpscr);
template <class F>
F slow_sqrt(F a, uint32_t& fpscr);
template <class F>
F slow_muladd(F addend, F a, F b, uint32_t& fpscr);

// The FPSCR flags N Z C V, in bits 31 to 28.
template <class F>
uint32_t compare(F a, F b, bool quiet_is_invalid, uint32_t& fpscr);
template <class F>
F max_number(F a, F b, uint32_t& fpscr);
template <class F>
F min_number(F a, F b, uint32_t& fpscr);
template <class F>
F round_to_integral(F a, Rounding rounding, bool signal_inexact, uint32_t& fpscr);

// To an integer of `width` bits (16 or 32) with `fraction` fraction bits.
template <class F>
uint32_t to_integer(F a, unsigned width, unsigned fraction, bool is_unsigned, Rounding rounding, uint32_t& fpscr);
template <class F>
F from_integer(uint32_t value, unsigned width, unsigned fraction, bool is_unsigned, bool to_nearest, uint32_t& fpscr);

uint64_t to_double(uint32_t a, uint32_t& fpscr);
uint32_t to_single(uint64_t a, uint32_t& fpscr);
template <class F>
uint16_t to_half(F a, uint32_t& fpscr);
template <class F>
F from_half(uint16_t a, uint32_t& fpscr);

template <class F>
inline constexpr F kSign = F{1} << (sizeof(F) * 8 - 1);
template <class F>
F negate(F a) {
  return a ^ kSign<F>;
}
template <class F>
F absolute(F a) {
  return a & ~kSign<F>;
}

// ── Fast paths ────────────────────────────────────────────────────────

// Host arithmetic is used only in IEEE formats without excess precision.
#if defined(__SSE2_MATH__) || defined(__aarch64__)
inline constexpr bool kHostFp = true;
#else
inline constexpr bool kHostFp = false;
#endif

template <class F>
struct Host;
template <>
struct Host<uint32_t> {
  using Type = float;
  static constexpr uint32_t kExponent = 0x7F80'0000, kLowest = 0x0080'0000;
};
template <>
struct Host<uint64_t> {
  using Type = double;
  static constexpr uint64_t kExponent = 0x7FF0'0000'0000'0000, kLowest = 0x0010'0000'0000'0000;
};

// The host rounds to nearest, but doesn't say if a result was inexact.  Most
// often that doesn't matter, as the inexact flag is already set and nothing
// but software clears it; else it is worked out from the result, or the
// operation is done the slow way.
inline bool quick(uint32_t fpscr) { return kHostFp && (fpscr & kRoundingMask) == 0; }
// Neither zero, subnormal, infinite nor NaN.
template <class F>
bool is_normal(F a) {
  return absolute(a) - Host<F>::kLowest < Host<F>::kExponent - Host<F>::kLowest;
}
template <class F>
bool is_normal_or_zero(F a) {
  return is_normal(a) || absolute(a) == 0;
}
template <class F>
bool above_lowest(F a) {  // a result certain not to have underflowed before rounding
  return absolute(a) > Host<F>::kLowest && absolute(a) < Host<F>::kExponent;
}

template <class F>
F add(F a, F b, uint32_t& fpscr) {
  using H = typename Host<F>::Type;
  if (quick(fpscr) && is_normal_or_zero(a) && is_normal_or_zero(b)) {
    const H x = std::bit_cast<H>(a), y = std::bit_cast<H>(b);
    const H sum = x + y;
    const F result = std::bit_cast<F>(sum);
    if (above_lowest(result) || absolute(result) == 0) {  // a sum is 0 only exactly
      if ((fpscr & kInexact) == 0) {
        const H part = sum - x;  // Knuth's two-sum: the rounding error is itself a value
        const H error = (x - (sum - part)) + (y - part);
        if (error != 0) fpscr |= kInexact;
      }
      return result;
    }
  }
  return slow_add(a, b, fpscr);
}
template <class F>
bool is_nan(F a) {
  return absolute(a) > Host<F>::kExponent;
}
// A NaN operand keeps its sign.
template <class F>
F sub(F a, F b, uint32_t& fpscr) {
  return add(a, is_nan(b) ? b : negate(b), fpscr);
}
// `x * y == product` tells if a result was exact; the products of singles are
// exact in a double.  True if the inexact flag is right now.
template <class H>
bool inexact_known(uint32_t& fpscr, H x, H y, H product) {
  if ((fpscr & kInexact) != 0) return true;
  if constexpr (sizeof(H) == sizeof(double)) {
    return false;
  } else {
    if (double{x} * double{y} != double{product}) fpscr |= kInexact;
    return true;
  }
}
template <class F>
F mul(F a, F b, uint32_t& fpscr) {
  using H = typename Host<F>::Type;
  if (quick(fpscr) && is_normal(a) && is_normal(b)) {
    const H result = std::bit_cast<H>(a) * std::bit_cast<H>(b);
    if (above_lowest(std::bit_cast<F>(result)) && inexact_known(fpscr, std::bit_cast<H>(a), std::bit_cast<H>(b), result)) {
      return std::bit_cast<F>(result);
    }
  }
  return slow_mul(a, b, fpscr);
}
template <class F>
F div(F a, F b, uint32_t& fpscr) {
  using H = typename Host<F>::Type;
  if (quick(fpscr) && is_normal(a) && is_normal(b)) {
    const H result = std::bit_cast<H>(a) / std::bit_cast<H>(b);
    if (above_lowest(std::bit_cast<F>(result)) && inexact_known(fpscr, result, std::bit_cast<H>(b), std::bit_cast<H>(a))) {
      return std::bit_cast<F>(result);
    }
  }
  return slow_div(a, b, fpscr);
}
template <class F>
F sqrt(F a, uint32_t& fpscr) {
  using H = typename Host<F>::Type;
  if (quick(fpscr) && is_normal(a) && (a & kSign<F>) == 0) {
    const H root = std::sqrt(std::bit_cast<H>(a));
    if (inexact_known(fpscr, root, root, std::bit_cast<H>(a))) return std::bit_cast<F>(root);
  }
  return slow_sqrt(a, fpscr);
}
// addend + a * b, rounded once.
template <class F>
F muladd(F addend, F a, F b, uint32_t& fpscr) {
  using H = typename Host<F>::Type;
  if (kHostFma && quick(fpscr) && (fpscr & kInexact) != 0 && is_normal(a) && is_normal(b) &&
      is_normal_or_zero(addend)) {
    const F result = std::bit_cast<F>(std::fma(std::bit_cast<H>(a), std::bit_cast<H>(b), std::bit_cast<H>(addend)));
    if (above_lowest(result)) return result;
  }
  return slow_muladd(addend, a, b, fpscr);
}

}  // namespace costar::target::arm::fp
