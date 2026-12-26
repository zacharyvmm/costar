// The exact definition of each operation: operands become integers times a
// power of two, the result is computed exactly (or with a sticky lowest bit
// that stands for everything below it), and round() makes it a value.
#include "costar/target/arm/fp.hpp"

#include <algorithm>
#include <limits>

namespace costar::target::arm::fp {

namespace {

// 128-bit integers, as not every host compiler has them.
struct Wide {
  uint64_t high = 0, low = 0;

  bool zero() const { return (high | low) == 0; }
  friend auto operator<=>(const Wide&, const Wide&) = default;
};
Wide operator+(Wide a, Wide b) {
  const uint64_t low = a.low + b.low;
  return {a.high + b.high + (low < a.low), low};
}
Wide operator-(Wide a, Wide b) { return {a.high - b.high - (a.low < b.low), a.low - b.low}; }
Wide operator<<(Wide a, unsigned n) {
  if (n == 0) return a;
  if (n >= 64) return {n >= 128 ? 0 : a.low << (n - 64), 0};
  return {a.high << n | a.low >> (64 - n), a.low << n};
}
Wide operator>>(Wide a, unsigned n) {
  if (n == 0) return a;
  if (n >= 64) return {0, n >= 128 ? 0 : a.high >> (n - 64)};
  return {a.high >> n, a.low >> n | a.high << (64 - n)};
}
// Shifted right, with the lowest bit set if any bit was lost.
Wide jam(Wide a, unsigned n) {
  if (n == 0) return a;
  Wide result = a >> n;
  const Wide lost = n >= 128 ? a : a << (128 - n);
  if (!lost.zero()) result.low |= 1;
  return result;
}
unsigned leading_zeros(Wide a) {
  return static_cast<unsigned>(a.high != 0 ? std::countl_zero(a.high) : 64 + std::countl_zero(a.low));
}
Wide multiply(uint64_t a, uint64_t b) {
  const uint64_t al = a & 0xFFFF'FFFF, ah = a >> 32, bl = b & 0xFFFF'FFFF, bh = b >> 32;
  const uint64_t ll = al * bl, lh = al * bh, hl = ah * bl;
  const uint64_t middle = (ll >> 32) + (lh & 0xFFFF'FFFF) + (hl & 0xFFFF'FFFF);
  return {ah * bh + (lh >> 32) + (hl >> 32) + (middle >> 32), middle << 32 | (ll & 0xFFFF'FFFF)};
}

template <class F>
struct Format;
template <>
struct Format<uint16_t> {
  static constexpr int kExponentBits = 5, kFractionBits = 10;
};
template <>
struct Format<uint32_t> {
  static constexpr int kExponentBits = 8, kFractionBits = 23;
};
template <>
struct Format<uint64_t> {
  static constexpr int kExponentBits = 11, kFractionBits = 52;
};
template <class F>
constexpr int kBias = (1 << (Format<F>::kExponentBits - 1)) - 1;
template <class F>
constexpr int kMaxExponent = (1 << Format<F>::kExponentBits) - 1;  // as stored: infinity and NaN
template <class F>
constexpr F kFractionMask = static_cast<F>((F{1} << Format<F>::kFractionBits) - 1);
template <class F>
constexpr F kQuietBit = static_cast<F>(F{1} << (Format<F>::kFractionBits - 1));
template <class F>
constexpr F kSignBit = static_cast<F>(F{1} << (sizeof(F) * 8 - 1));

template <class F>
F compose(bool negative, int exponent, F fraction) {
  return static_cast<F>((negative ? kSignBit<F> : F{0}) | static_cast<F>(F(exponent) << Format<F>::kFractionBits) | fraction);
}
template <class F>
F infinity(bool negative) {
  return compose<F>(negative, kMaxExponent<F>, 0);
}
template <class F>
F zero(bool negative) {
  return compose<F>(negative, 0, 0);
}
template <class F>
F default_nan() {
  return compose<F>(false, kMaxExponent<F>, kQuietBit<F>);
}

enum class Kind { Zero, Finite, Infinite, Quiet, Signaling };

// An unpacked value: if finite, (negative ? -1 : 1) * mantissa * 2^exponent.
struct Number {
  Kind kind;
  bool negative;
  uint64_t mantissa = 0;
  int exponent = 0;

  bool nan() const { return kind == Kind::Quiet || kind == Kind::Signaling; }
};

template <class F>
Number unpack(F value, uint32_t& fpscr) {
  const bool negative = (value & kSignBit<F>) != 0;
  const int exponent = static_cast<int>(value >> Format<F>::kFractionBits) & kMaxExponent<F>;
  const uint64_t fraction = value & kFractionMask<F>;
  constexpr int kScale = kBias<F> + Format<F>::kFractionBits;
  if (exponent == 0) {
    if (fraction == 0) return {Kind::Zero, negative};
    if (sizeof(F) > 2 && (fpscr & kFlushToZero) != 0) {
      fpscr |= kInputDenormal;
      return {Kind::Zero, negative};
    }
    return {Kind::Finite, negative, fraction, 1 - kScale};
  }
  const bool special = exponent == kMaxExponent<F> && !(sizeof(F) == 2 && (fpscr & kAlternativeHalf) != 0);
  if (!special) return {Kind::Finite, negative, fraction | uint64_t{1} << Format<F>::kFractionBits, exponent - kScale};
  if (fraction == 0) return {Kind::Infinite, negative};
  return {(fraction & kQuietBit<F>) != 0 ? Kind::Quiet : Kind::Signaling, negative};
}

bool rounds_up(Rounding mode, bool negative, bool odd, int half /* the rest against one half: -1, 0, 1 */, bool inexact) {
  switch (mode) {
    case Rounding::Nearest: return half > 0 || (half == 0 && odd);
    case Rounding::NearestAway: return half >= 0 && inexact;
    case Rounding::PlusInfinity: return inexact && !negative;
    case Rounding::MinusInfinity: return inexact && negative;
    default: return false;
  }
}

// How a magnitude's bits below 2^n compare with one half of 2^n.
int against_half(Wide value, unsigned n) {
  if (n == 0) return -1;
  if (n > 128) return -1;
  const Wide rest = n == 128 ? value : value - ((value >> n) << n);
  const Wide half = Wide{0, 1} << (n - 1);
  return rest == half ? 0 : rest < half ? -1 : 1;
}

Rounding mode_of(uint32_t fpscr) { return static_cast<Rounding>(fpscr >> 22 & 3); }

// The value nearest to mantissa * 2^exponent, which isn't 0.
template <class F>
F round(bool negative, Wide mantissa, int exponent, uint32_t& fpscr) {
  constexpr int kFraction = Format<F>::kFractionBits;
  constexpr int kMinExponent = 1 - kBias<F>;
  const unsigned zeros = leading_zeros(mantissa);
  mantissa = mantissa << zeros;
  const int magnitude = exponent + 127 - static_cast<int>(zeros);  // 2^magnitude <= value
  if (sizeof(F) > 2 && (fpscr & kFlushToZero) != 0 && magnitude < kMinExponent) {
    fpscr |= kUnderflow;
    return zero<F>(negative);
  }
  int stored = std::max(magnitude - kMinExponent + 1, 0);
  // Bits below the last one kept; more than usual if the result is subnormal.
  const unsigned below = static_cast<unsigned>(127 - kFraction + (stored == 0 ? std::min(kMinExponent - magnitude, 200) : 0));
  F kept = below >= 128 ? F{0} : static_cast<F>((mantissa >> below).low);
  const int half = against_half(mantissa, below);
  const bool inexact = below > 128 || !(mantissa << (128 - std::min(below, 128u))).zero();
  if (stored == 0 && inexact) fpscr |= kUnderflow;  // tininess is detected before rounding

  const Rounding mode = mode_of(fpscr);
  if (rounds_up(mode, negative, (kept & 1) != 0, half, inexact)) ++kept;
  if (stored == 0 && kept == static_cast<F>(F{1} << kFraction)) stored = 1;
  if (kept == static_cast<F>(F{2} << kFraction)) {
    ++stored;
    kept = static_cast<F>(kept >> 1);
  }
  if (sizeof(F) == 2 && (fpscr & kAlternativeHalf) != 0) {
    if (stored > kMaxExponent<F>) {
      fpscr |= kInvalid;
      return static_cast<F>((negative ? kSignBit<F> : 0) | (kSignBit<F> - 1));
    }
  } else if (stored >= kMaxExponent<F>) {
    fpscr |= kOverflow | kInexact;
    const bool to_infinity = mode == Rounding::Nearest || mode == (negative ? Rounding::MinusInfinity : Rounding::PlusInfinity);
    return to_infinity ? infinity<F>(negative) : compose<F>(negative, kMaxExponent<F> - 1, kFractionMask<F>);
  }
  if (inexact) fpscr |= kInexact;
  return compose<F>(negative, stored, static_cast<F>(kept & kFractionMask<F>));
}

template <class F>
F invalid(uint32_t& fpscr) {
  fpscr |= kInvalid;
  return default_nan<F>();
}

template <class F>
F propagate(const Number& number, F value, uint32_t& fpscr) {
  if (number.kind == Kind::Signaling) fpscr |= kInvalid;
  return (fpscr & kDefaultNan) != 0 ? default_nan<F>() : static_cast<F>(value | kQuietBit<F>);
}

struct Operand {
  const Number& number;
  uint64_t value;
};
// Which NaN operand gives the result: the first signaling one, else the first.
template <class F, class... Operands>
bool propagates_nan(uint32_t& fpscr, F& result, const Operands&... operands) {
  const Operand all[] = {operands...};
  for (const Kind kind : {Kind::Signaling, Kind::Quiet}) {
    for (const Operand& operand : all) {
      if (operand.number.kind != kind) continue;
      result = propagate<F>(operand.number, static_cast<F>(operand.value), fpscr);
      return true;
    }
  }
  return false;
}

// The sum of two finite, nonzero values.
template <class F>
F round_sum(bool a_negative, Wide a, int a_exponent, bool b_negative, Wide b, int b_exponent, uint32_t& fpscr) {
  // Highest bit at 125: room for a carry, and for bits below the operands'.
  const auto normalize = [](Wide& mantissa, int& exponent) {
    const int shift = static_cast<int>(leading_zeros(mantissa)) - 2;
    mantissa = mantissa << static_cast<unsigned>(shift);
    exponent -= shift;
  };
  normalize(a, a_exponent);
  normalize(b, b_exponent);
  if (a_exponent < b_exponent) {
    std::swap(a, b);
    std::swap(a_exponent, b_exponent);
    std::swap(a_negative, b_negative);
  }
  b = jam(b, static_cast<unsigned>(a_exponent - b_exponent));
  if (a_negative == b_negative) return round<F>(a_negative, a + b, a_exponent, fpscr);
  if (a == b) return zero<F>(mode_of(fpscr) == Rounding::MinusInfinity);
  return a > b ? round<F>(a_negative, a - b, a_exponent, fpscr) : round<F>(b_negative, b - a, a_exponent, fpscr);
}

template <class F>
F round_number(const Number& number, uint32_t& fpscr) {
  return round<F>(number.negative, {0, number.mantissa}, number.exponent, fpscr);
}

}  // namespace

// ── Arithmetic ────────────────────────────────────────────────────────

template <class F>
F slow_add(F a, F b, uint32_t& fpscr) {
  const Number x = unpack(a, fpscr), y = unpack(b, fpscr);
  if (F nan; propagates_nan(fpscr, nan, Operand{x, a}, Operand{y, b})) return nan;
  if (x.kind == Kind::Infinite && y.kind == Kind::Infinite && x.negative != y.negative) return invalid<F>(fpscr);
  if (x.kind == Kind::Infinite) return infinity<F>(x.negative);
  if (y.kind == Kind::Infinite) return infinity<F>(y.negative);
  if (x.kind == Kind::Zero && y.kind == Kind::Zero) {
    return zero<F>(x.negative == y.negative ? x.negative : mode_of(fpscr) == Rounding::MinusInfinity);
  }
  if (x.kind == Kind::Zero) return round_number<F>(y, fpscr);
  if (y.kind == Kind::Zero) return round_number<F>(x, fpscr);
  return round_sum<F>(x.negative, {0, x.mantissa}, x.exponent, y.negative, {0, y.mantissa}, y.exponent, fpscr);
}

template <class F>
F slow_mul(F a, F b, uint32_t& fpscr) {
  const Number x = unpack(a, fpscr), y = unpack(b, fpscr);
  if (F nan; propagates_nan(fpscr, nan, Operand{x, a}, Operand{y, b})) return nan;
  const bool negative = x.negative != y.negative;
  const bool any_zero = x.kind == Kind::Zero || y.kind == Kind::Zero;
  if (x.kind == Kind::Infinite || y.kind == Kind::Infinite) {
    return any_zero ? invalid<F>(fpscr) : infinity<F>(negative);
  }
  if (any_zero) return zero<F>(negative);
  return round<F>(negative, multiply(x.mantissa, y.mantissa), x.exponent + y.exponent, fpscr);
}

template <class F>
F slow_div(F a, F b, uint32_t& fpscr) {
  const Number x = unpack(a, fpscr), y = unpack(b, fpscr);
  if (F nan; propagates_nan(fpscr, nan, Operand{x, a}, Operand{y, b})) return nan;
  const bool negative = x.negative != y.negative;
  if (x.kind == y.kind && (x.kind == Kind::Infinite || x.kind == Kind::Zero)) return invalid<F>(fpscr);
  if (x.kind == Kind::Infinite) return infinity<F>(negative);
  if (y.kind == Kind::Zero) {
    fpscr |= kDivideByZero;
    return infinity<F>(negative);
  }
  if (x.kind == Kind::Zero || y.kind == Kind::Infinite) return zero<F>(negative);
  // Long division for 62 quotient bits, from operands with equal highest bits.
  const int x_zeros = std::countl_zero(x.mantissa), y_zeros = std::countl_zero(y.mantissa);
  uint64_t rest = x.mantissa << x_zeros >> 1;
  const uint64_t divisor = y.mantissa << y_zeros >> 1;
  uint64_t quotient = 0;
  constexpr int kBits = 62;
  for (int i = 0; i < kBits; ++i) {
    quotient <<= 1;
    if (rest >= divisor) rest -= divisor, quotient |= 1;
    rest <<= 1;
  }
  quotient = quotient << 1 | (rest != 0);
  const int exponent = (x.exponent - x_zeros) - (y.exponent - y_zeros) - kBits;
  return round<F>(negative, {0, quotient}, exponent, fpscr);
}

template <class F>
F slow_sqrt(F a, uint32_t& fpscr) {
  const Number x = unpack(a, fpscr);
  if (x.nan()) return propagate<F>(x, a, fpscr);
  if (x.kind == Kind::Zero) return zero<F>(x.negative);
  if (x.negative) return invalid<F>(fpscr);
  if (x.kind == Kind::Infinite) return infinity<F>(false);
  // An integer square root of the mantissa scaled to 124 bits or so, bit by bit.
  int shift = 60 + std::countl_zero(x.mantissa);
  if ((x.exponent - shift) % 2 != 0) --shift;
  Wide rest = Wide{0, x.mantissa} << static_cast<unsigned>(shift);
  Wide root;
  for (Wide bit = Wide{0, 1} << 124; !bit.zero(); bit = bit >> 2) {
    const Wide trial = root + bit;
    root = root >> 1;
    if (rest >= trial) rest = rest - trial, root = root + bit;
  }
  root = root << 1;
  if (!rest.zero()) root.low |= 1;
  return round<F>(false, root, (x.exponent - shift) / 2 - 1, fpscr);
}

template <class F>
F slow_muladd(F addend, F a, F b, uint32_t& fpscr) {
  const Number z = unpack(addend, fpscr), x = unpack(a, fpscr), y = unpack(b, fpscr);
  const bool any_zero = x.kind == Kind::Zero || y.kind == Kind::Zero;
  const bool any_infinite = x.kind == Kind::Infinite || y.kind == Kind::Infinite;
  const bool bad_product = any_zero && any_infinite;
  if (z.kind == Kind::Quiet && bad_product) return invalid<F>(fpscr);
  if (F nan; propagates_nan(fpscr, nan, Operand{z, addend}, Operand{x, a}, Operand{y, b})) return nan;
  const bool negative = x.negative != y.negative;
  if (bad_product || (z.kind == Kind::Infinite && any_infinite && z.negative != negative)) return invalid<F>(fpscr);
  if (z.kind == Kind::Infinite) return infinity<F>(z.negative);
  if (any_infinite) return infinity<F>(negative);
  if (any_zero) {
    if (z.kind != Kind::Zero) return round_number<F>(z, fpscr);
    return zero<F>(z.negative == negative ? negative : mode_of(fpscr) == Rounding::MinusInfinity);
  }
  const Wide product = multiply(x.mantissa, y.mantissa);
  const int exponent = x.exponent + y.exponent;
  if (z.kind == Kind::Zero) return round<F>(negative, product, exponent, fpscr);
  return round_sum<F>(z.negative, {0, z.mantissa}, z.exponent, negative, product, exponent, fpscr);
}

// ── Comparison ────────────────────────────────────────────────────────

namespace {

// Less than, for numbers that aren't NaNs.
template <class F>
bool less(F a, const Number& x, F b, const Number& y) {
  if (x.kind == Kind::Zero && y.kind == Kind::Zero) return false;
  // Values in the order of their bits, except that zeros, and what counts as
  // zero when flushed, have either sign.
  const F magnitude_a = x.kind == Kind::Zero ? 0 : absolute(a), magnitude_b = y.kind == Kind::Zero ? 0 : absolute(b);
  if (x.negative != y.negative) return x.negative;
  return x.negative ? magnitude_a > magnitude_b : magnitude_a < magnitude_b;
}

template <class F>
F extreme(bool want_max, F a, F b, uint32_t& fpscr) {
  Number x = unpack(a, fpscr), y = unpack(b, fpscr);
  // A quiet NaN counts as missing, unless both are.
  if (x.kind == Kind::Quiet && y.kind != Kind::Quiet) {
    a = infinity<F>(want_max);
    x = {Kind::Infinite, want_max};
  } else if (y.kind == Kind::Quiet && x.kind != Kind::Quiet) {
    b = infinity<F>(want_max);
    y = {Kind::Infinite, want_max};
  }
  if (F nan; propagates_nan(fpscr, nan, Operand{x, a}, Operand{y, b})) return nan;
  if (x.kind == Kind::Zero && y.kind == Kind::Zero) {
    return zero<F>(want_max ? x.negative && y.negative : x.negative || y.negative);
  }
  const bool first = want_max ? less(b, y, a, x) : less(a, x, b, y);
  const Number& chosen = first ? x : y;
  return chosen.kind == Kind::Zero ? zero<F>(chosen.negative) : first ? a : b;
}

}  // namespace

template <class F>
uint32_t compare(F a, F b, bool quiet_is_invalid, uint32_t& fpscr) {
  const Number x = unpack(a, fpscr), y = unpack(b, fpscr);
  if (x.nan() || y.nan()) {
    if (quiet_is_invalid || x.kind == Kind::Signaling || y.kind == Kind::Signaling) fpscr |= kInvalid;
    return 0x3000'0000;
  }
  if (less(a, x, b, y)) return 0x8000'0000;
  if (less(b, y, a, x)) return 0x2000'0000;
  return 0x6000'0000;
}

template <class F>
F max_number(F a, F b, uint32_t& fpscr) {
  return extreme(true, a, b, fpscr);
}
template <class F>
F min_number(F a, F b, uint32_t& fpscr) {
  return extreme(false, a, b, fpscr);
}

// ── Integers ──────────────────────────────────────────────────────────

namespace {

// |value| * 2^scale rounded to an integer, UINT64_MAX if it is far too large.
uint64_t integer_part(const Number& number, int scale, Rounding mode, bool& inexact) {
  inexact = false;
  if (number.kind == Kind::Zero) return 0;
  const int exponent = number.exponent + scale;
  if (exponent >= 0) {
    if (exponent >= std::countl_zero(number.mantissa)) return UINT64_MAX;
    return number.mantissa << exponent;
  }
  const Wide mantissa{0, number.mantissa};
  const unsigned below = static_cast<unsigned>(std::min(-exponent, 127));
  const uint64_t whole = (mantissa >> below).low;
  inexact = !(mantissa << (128 - below)).zero();
  return whole + rounds_up(mode, number.negative, (whole & 1) != 0, against_half(mantissa, below), inexact);
}

}  // namespace

template <class F>
F round_to_integral(F a, Rounding rounding, bool signal_inexact, uint32_t& fpscr) {
  const Number x = unpack(a, fpscr);
  if (x.nan()) return propagate<F>(x, a, fpscr);
  if (x.kind == Kind::Infinite) return a;
  if (x.kind == Kind::Zero) return zero<F>(x.negative);
  if (x.exponent >= 0) return a;  // already an integer
  bool inexact;
  const uint64_t whole = integer_part(x, 0, rounding == Rounding::Fpscr ? mode_of(fpscr) : rounding, inexact);
  if (inexact && signal_inexact) fpscr |= kInexact;
  if (whole == 0) return zero<F>(x.negative);
  uint32_t unused = 0;
  return round<F>(x.negative, {0, whole}, 0, unused);
}

template <class F>
uint32_t to_integer(F a, unsigned width, unsigned fraction, bool is_unsigned, Rounding rounding, uint32_t& fpscr) {
  const Number x = unpack(a, fpscr);
  const uint64_t limit = uint64_t{1} << (is_unsigned ? width : width - 1);  // of a positive result, plus 1
  if (x.nan()) {
    fpscr |= kInvalid;
    return 0;
  }
  bool inexact = false;
  const uint64_t magnitude =
      x.kind == Kind::Infinite
          ? UINT64_MAX
          : integer_part(x, static_cast<int>(fraction), rounding == Rounding::Fpscr ? mode_of(fpscr) : rounding, inexact);
  const uint64_t lowest = is_unsigned ? 0 : limit;  // the magnitude of the most negative result
  if (x.negative ? magnitude > lowest : magnitude >= limit) {
    fpscr |= kInvalid;
    return static_cast<uint32_t>(x.negative ? 0 - lowest : limit - 1);
  }
  if (inexact) fpscr |= kInexact;
  return static_cast<uint32_t>(x.negative ? 0 - magnitude : magnitude);
}

template <class F>
F from_integer(uint32_t value, unsigned width, unsigned fraction, bool is_unsigned, bool to_nearest, uint32_t& fpscr) {
  if (width == 16) value = is_unsigned ? value & 0xFFFF : static_cast<uint32_t>(static_cast<int16_t>(value));
  if (value == 0) return zero<F>(false);
  const bool negative = !is_unsigned && (value >> 31) != 0;
  const uint64_t magnitude = negative ? 0u - value : value;
  uint32_t modes = to_nearest ? fpscr & ~kRoundingMask : fpscr;
  const F result = round<F>(negative, {0, magnitude}, -static_cast<int>(fraction), modes);
  fpscr |= modes & (kInexact | kOverflow | kUnderflow);
  return result;
}

// ── Between precisions ────────────────────────────────────────────────

namespace {

template <class To, class From>
To convert(From a, uint32_t& fpscr) {
  const Number x = unpack(a, fpscr);
  const bool no_specials = sizeof(To) == 2 && (fpscr & kAlternativeHalf) != 0;
  if (x.nan()) {
    if (no_specials || x.kind == Kind::Signaling) fpscr |= kInvalid;
    if (no_specials) return zero<To>(x.negative);
    if ((fpscr & kDefaultNan) != 0) return default_nan<To>();
    // The fraction's highest bits are kept.
    constexpr int kFrom = Format<From>::kFractionBits, kTo = Format<To>::kFractionBits;
    const uint64_t fraction = a & kFractionMask<From>;
    const uint64_t kept = kFrom > kTo ? fraction >> std::max(kFrom - kTo, 0) : fraction << std::max(kTo - kFrom, 0);
    return compose<To>(x.negative, kMaxExponent<To>, static_cast<To>(kept | kQuietBit<To>));
  }
  if (x.kind == Kind::Infinite) {
    if (!no_specials) return infinity<To>(x.negative);
    fpscr |= kInvalid;
    return static_cast<To>((x.negative ? kSignBit<To> : 0) | (kSignBit<To> - 1));
  }
  if (x.kind == Kind::Zero) return zero<To>(x.negative);
  return round_number<To>(x, fpscr);
}

}  // namespace

uint64_t to_double(uint32_t a, uint32_t& fpscr) { return convert<uint64_t>(a, fpscr); }
uint32_t to_single(uint64_t a, uint32_t& fpscr) { return convert<uint32_t>(a, fpscr); }
template <class F>
uint16_t to_half(F a, uint32_t& fpscr) {
  return convert<uint16_t>(a, fpscr);
}
template <class F>
F from_half(uint16_t a, uint32_t& fpscr) {
  return convert<F>(a, fpscr);
}

#define COSTAR_FP_INSTANTIATE(F)                                                                   \
  template F slow_add(F, F, uint32_t&);                                                            \
  template F slow_mul(F, F, uint32_t&);                                                            \
  template F slow_div(F, F, uint32_t&);                                                            \
  template F slow_sqrt(F, uint32_t&);                                                              \
  template F slow_muladd(F, F, F, uint32_t&);                                                      \
  template uint32_t compare(F, F, bool, uint32_t&);                                                \
  template F max_number(F, F, uint32_t&);                                                          \
  template F min_number(F, F, uint32_t&);                                                          \
  template F round_to_integral(F, Rounding, bool, uint32_t&);                                      \
  template uint32_t to_integer(F, unsigned, unsigned, bool, Rounding, uint32_t&);                  \
  template F from_integer(uint32_t, unsigned, unsigned, bool, bool, uint32_t&);                    \
  template uint16_t to_half(F, uint32_t&);                                                         \
  template F from_half(uint16_t, uint32_t&);
COSTAR_FP_INSTANTIATE(uint32_t)
COSTAR_FP_INSTANTIATE(uint64_t)

}  // namespace costar::target::arm::fp
