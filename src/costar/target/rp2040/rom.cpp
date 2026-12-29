// The boot ROM (rom/), and what its floating-point functions compute.
//
// The real ROM's functions are long programs for a core without floating point.
// Here each hands its registers to this part, at an address where the chip has
// nothing, and gets the result a few instructions later: they take much less
// time than on the chip (an addition about 25 cycles instead of 70).
//
// Results follow the datasheet (2.8.3.2): IEEE arithmetic, rounded to nearest,
// with denormals taken as and flushed to 0, and an infinity instead of a NaN,
// for arguments too.  add, sub, mul, div, sqrt and conversions are exact to the
// last bit.  A result just below the smallest normal number is rounded up to it, or
// flushed, as each routine of the B2 ROM does.  The others are the nearest value in single precision, and within 5
// units in the last place in double: the same on every host, but not bit for bit
// what the chip returns.
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>

#include "costar/target/arm/fp.hpp"
#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

namespace {

constexpr uint8_t kImage[] = {
#include "costar/target/rp2040/rom/rom_image.inc"
};

// A format's constants.
template <class F>
struct Format;
template <>
struct Format<uint32_t> {
  static constexpr unsigned kFraction = 23, kBias = 127;
};
template <>
struct Format<uint64_t> {
  static constexpr unsigned kFraction = 52, kBias = 1023;
};
template <class F>
constexpr F kSignBit = F{1} << (sizeof(F) * 8 - 1);
template <class F>
constexpr F kInfinity = F{2 * Format<F>::kBias + 1} << Format<F>::kFraction;

constexpr uint32_t kModes = arm::fp::kFlushToZero | arm::fp::kDefaultNan;
// For what the ROM rounds before it flushes: tidy() does that.
constexpr uint32_t kRoundsFirst = arm::fp::kDefaultNan;

// An argument, or a result, as this ROM has them: no denormals and no NaN.
template <class F>
F tidy(F value) {
  const F exponent = value & kInfinity<F>;
  if (exponent == 0) return value & kSignBit<F>;
  if (exponent == kInfinity<F>) return value & (kSignBit<F> | kInfinity<F>);
  return value;
}

// ── Conversions ───────────────────────────────────────────────────────

// value * 2^fraction, rounded down, as a whole number of `width` bits, or the
// nearest there is.
template <class F>
uint64_t to_whole(F value, int32_t fraction, unsigned width, bool is_signed) {
  constexpr unsigned kFraction = Format<F>::kFraction;
  const bool negative = (value & kSignBit<F>) != 0;
  const uint64_t most = (is_signed ? uint64_t{1} << (width - 1) : width == 64 ? 0 : uint64_t{1} << width) - 1;
  const uint64_t least = is_signed ? ~most : 0;
  if ((value & ~kSignBit<F>) == 0) return 0;
  if (negative && !is_signed) return 0;
  const auto biased = static_cast<int64_t>((value & kInfinity<F>) >> kFraction);
  const uint64_t mantissa = (value & ((F{1} << kFraction) - 1)) | F{1} << kFraction;
  const int64_t shift = biased - int64_t{Format<F>::kBias} - int64_t{kFraction} + fraction;  // of the mantissa, to the left
  const bool infinite = (value & kInfinity<F>) == kInfinity<F>;
  if (infinite || shift + kFraction >= int64_t{width}) return negative ? least : most;
  uint64_t whole = 0;
  bool inexact = false;
  if (shift >= 0) {
    whole = mantissa << shift;
  } else if (shift > -64) {
    whole = mantissa >> -shift;
    inexact = (whole << -shift) != mantissa;
  } else {
    inexact = true;
  }
  if (!negative) return std::min(whole, most);
  if (inexact) ++whole;
  return whole > most + 1 ? least : 0 - whole;
}

// whole * 2^-fraction, rounded to nearest, a tie to even.
template <class F>
F from_whole(uint64_t whole, int32_t fraction, bool is_signed) {
  constexpr unsigned kFraction = Format<F>::kFraction;
  const bool negative = is_signed && (whole >> 63) != 0;
  uint64_t rest = negative ? 0 - whole : whole;
  if (rest == 0) return 0;
  const unsigned zeros = static_cast<unsigned>(std::countl_zero(rest));
  rest <<= zeros;
  int64_t exponent = int64_t{63} - zeros - fraction + Format<F>::kBias;
  const unsigned dropped = 63 - kFraction;
  uint64_t mantissa = rest >> dropped;
  const F sign = negative ? kSignBit<F> : 0;
  if (exponent <= 0) {
    if (sizeof(F) == 8) return sign;
    // Single precision rounds first, to the smallest normal number, and loses the sign of a 0.
    const bool just_below = exponent == 0 && mantissa == (uint64_t{1} << (kFraction + 1)) - 1;
    return just_below ? sign | F{1} << kFraction : 0;
  }
  const uint64_t lost = rest & ((uint64_t{1} << dropped) - 1), half = uint64_t{1} << (dropped - 1);
  if (lost > half || (lost == half && (mantissa & 1) != 0)) ++mantissa;
  if (mantissa >> (kFraction + 1) != 0) {
    mantissa >>= 1;
    ++exponent;
  }
  if (exponent >= int64_t{2} * Format<F>::kBias + 1) return sign | kInfinity<F>;
  return sign | static_cast<F>(static_cast<F>(exponent) << kFraction) |
      static_cast<F>(mantissa & ((uint64_t{1} << kFraction) - 1));
}

// ── Functions ─────────────────────────────────────────────────────────
// Only with +, -, *, / and sqrt, which are the same everywhere, unlike a host's
// library.  (This file is compiled without fused operations.)

constexpr double kHalfPiHigh = 0x1.921fb54400000p+0, kHalfPiMiddle = 0x1.0b4611a600000p-34,
    kHalfPiLow = 0x1.3198a2e037073p-69;
constexpr double kHalfPi = 0x1.921fb54442d18p+0, kPi = 0x1.921fb54442d18p+1;
constexpr double kLn2High = 0x1.62e42fee00000p-1, kLn2Low = 0x1.a39ef35793c76p-33;

// x + x^3 c[0] + x^5 c[1] + ..., as far as `terms` go.
template <size_t N>
double odd_series(double x, const std::array<double, N>& coefficients) {
  const double square = x * x;
  double sum = 0;
  for (size_t i = N; i-- > 0;) sum = (sum + coefficients[i]) * square;
  return x + x * sum;
}

double small_sine(double x) {
  static constexpr std::array<double, 8> kTerms = {-1.0 / 6, 1.0 / 120, -1.0 / 5040, 1.0 / 362880, -1.0 / 39916800,
                                                   1.0 / 6227020800.0, -1.0 / 1307674368000.0, 1.0 / 355687428096000.0};
  return odd_series(x, kTerms);
}
double small_cosine(double x) {
  static constexpr std::array<double, 8> kTerms = {1.0 / 24, -1.0 / 720, 1.0 / 40320, -1.0 / 3628800, 1.0 / 479001600.0,
                                                   -1.0 / 87178291200.0, 1.0 / 20922789888000.0,
                                                   -1.0 / 6402373705728000.0};
  const double square = x * x;
  double sum = 0;
  for (size_t i = kTerms.size(); i-- > 0;) sum = (sum + kTerms[i]) * square;
  const double half = 0.5 * square, first = 1.0 - half;
  return first + ((1.0 - first - half) + square * sum);
}

struct SineAndCosine {
  double sine, cosine;
};
SineAndCosine sine_and_cosine(double angle) {
  if (!(std::fabs(angle) < 1e6)) return {0, 1};  // far beyond what the ROM takes
  const double turns = angle / kHalfPi;
  const auto quarter = static_cast<int64_t>(turns + (turns < 0 ? -0.5 : 0.5));
  const auto n = static_cast<double>(quarter);
  const double rest = angle - n * kHalfPiHigh - n * kHalfPiMiddle - n * kHalfPiLow;
  const double sine = small_sine(rest), cosine = small_cosine(rest);
  switch (quarter & 3) {
    case 0: return {sine, cosine};
    case 1: return {cosine, -sine};
    case 2: return {-sine, -cosine};
    default: return {-cosine, sine};
  }
}

// value * 2^by, for results in the normal range; beyond it, 0 or infinity.
double scaled(double value, int64_t by) {
  while (by > 1000) value *= 0x1p1000, by -= 1000;
  while (by < -1000) value *= 0x1p-1000, by += 1000;
  return value * std::bit_cast<double>(static_cast<uint64_t>(by + 1023) << 52);
}

double exponential(double x) {
  if (x > 1000) return std::bit_cast<double>(kInfinity<uint64_t>);
  if (x < -1000) return 0;
  const double powers = x / (kLn2High + kLn2Low);
  const auto power = static_cast<int64_t>(powers + (powers < 0 ? -0.5 : 0.5));
  const auto n = static_cast<double>(power);
  const double high = x - n * kLn2High, low = n * kLn2Low, rest = high - low;
  double sum = 0;
  for (int i = 14; i > 1; --i) sum = (sum + 1) * rest / i;
  return scaled(1 + (rest + rest * sum), power);
}

double logarithm(double x) {
  if (x == 0) return -std::bit_cast<double>(kInfinity<uint64_t>);
  if (x < 0) return std::bit_cast<double>(kInfinity<uint64_t> | kSignBit<uint64_t>);
  const auto bits = std::bit_cast<uint64_t>(x);
  if ((bits & kInfinity<uint64_t>) == kInfinity<uint64_t>) return x;
  int64_t power = static_cast<int64_t>(bits >> 52) - 1023;
  double mantissa = std::bit_cast<double>((bits & 0x000F'FFFF'FFFF'FFFF) | 0x3FF0'0000'0000'0000);
  if (mantissa > 1.4142135623730951) mantissa *= 0.5, ++power;
  const double f = mantissa - 1, s = f / (2 + f), square = s * s;
  double sum = 0;
  for (int i = 23; i > 1; i -= 2) sum = (sum + 1.0 / i) * square;
  // log(1+f) = f - f^2/2 + s (f^2/2 + 2 sum)
  const double half = 0.5 * f * f;
  const auto n = static_cast<double>(power);
  return n * kLn2High - ((half - (s * (half + 2 * sum) + n * kLn2Low)) - f);
}

double small_arctangent(double x) {  // of 0 to 1
  double doubled = 1;
  for (int i = 0; i < 2; ++i) {  // atan x = 2 atan(x / (1 + sqrt(1 + x^2)))
    x = x / (1 + std::sqrt(1 + x * x));
    doubled *= 2;
  }
  double sum = 0;
  const double square = x * x;
  for (int i = 25; i > 1; i -= 2) sum = (1.0 / i - sum) * square;
  return doubled * (x - x * sum);
}
double arctangent(double y, double x) {
  const double infinity = std::bit_cast<double>(kInfinity<uint64_t>);
  double height = std::fabs(y), width = std::fabs(x);
  if (height == infinity && width == infinity) height = width = 1;
  const bool steep = height > width;
  double angle = 0;
  if (height != 0) angle = steep ? kHalfPi - small_arctangent(width / height) : small_arctangent(height / width);
  if (std::signbit(x)) angle = kPi - angle;
  return std::signbit(y) ? -angle : angle;
}

// ── The calls ─────────────────────────────────────────────────────────

// Functions by their places in the ROM's tables (soft_float_table, 4 bytes
// each; the same for double precision).
enum Function : uint32_t {
  kAdd, kSubtract, kMultiply, kDivide, kCompare, kCompareFlags, kSquareRoot, kToInt, kToFix, kToUint, kToUfix,
  kFromInt, kFromFix,
  kFromUint, kFromUfix, kCosine, kSine, kTangent, kSineAndCosine, kExponential, kLogarithm, kCompareBasic,
  kArctangent, kFromInt64,
  kFromFix64, kFromUint64, kFromUfix64, kToInt64, kToFix64, kToUint64, kToUfix64, kOtherPrecision,
};
constexpr uint32_t kDouble = 32, kUsbBoot = 64, kNoSecondStage = 65;

using Registers4 = std::array<uint32_t, 4>;

template <class F>
F argument(const Registers4& r, unsigned n) {
  if constexpr (sizeof(F) == 4) {
    return r[n];
  } else {
    return r[2 * n] | uint64_t{r[2 * n + 1]} << 32;
  }
}
void put(Registers4& r, uint32_t value) { r[0] = value; }
void put(Registers4& r, uint64_t value) {
  r[0] = static_cast<uint32_t>(value);
  r[1] = static_cast<uint32_t>(value >> 32);
}

double widened(uint32_t value) { return static_cast<double>(std::bit_cast<float>(value)); }
double widened(uint64_t value) { return std::bit_cast<double>(value); }
template <class F>
F narrowed(double value) {
  if constexpr (sizeof(F) == 4) {
    return tidy(std::bit_cast<uint32_t>(static_cast<float>(value)));
  } else {
    return tidy(std::bit_cast<uint64_t>(value));
  }
}

template <class F>
int32_t compare(F x, F y) {
  const auto ordered = [](F value) {
    using Signed = std::make_signed_t<F>;
    const auto size = static_cast<Signed>(value & ~kSignBit<F>);
    return (value & kSignBit<F>) != 0 ? -size : size;
  };
  return ordered(x) < ordered(y) ? -1 : ordered(x) > ordered(y) ? 1 : 0;
}

template <class F>
void compute(Function function, Registers4& r) {
  constexpr unsigned kWords = sizeof(F) / 4;
  const F x = tidy(argument<F>(r, 0)), y = tidy(argument<F>(r, 1));
  uint32_t modes = kModes, rounds_first = kRoundsFirst;
  const auto fixed_point = static_cast<int32_t>(r[1]);          // after a whole number
  const auto fraction = static_cast<int32_t>(r[kWords]);        // after an F
  const auto fixed_point_64 = static_cast<int32_t>(r[2]);
  const uint64_t whole = r[0] | uint64_t{r[1]} << 32;
  const auto sign_extended = static_cast<uint64_t>(int64_t{static_cast<int32_t>(r[0])});
  const auto narrow = [&](uint64_t value) { r[0] = static_cast<uint32_t>(value); };
  const auto put_sine_and_cosine = [&] {
    const SineAndCosine both = sine_and_cosine(widened(x));
    Registers4 second{};
    put(second, narrowed<F>(both.cosine));
    put(r, narrowed<F>(both.sine));
    for (unsigned i = 0; i < kWords; ++i) r[kWords + i] = second[i];
  };
  switch (function) {
    case kAdd: return put(r, tidy(arm::fp::add(x, y, modes)));
    case kSubtract: return put(r, tidy(arm::fp::sub(x, y, modes)));
    case kMultiply: return put(r, tidy(arm::fp::mul(x, y, rounds_first)));
    case kDivide: return put(r, tidy(arm::fp::div(x, y, modes)));
    case kSquareRoot: {
      const bool negative = (x & kSignBit<F>) != 0 && x != kSignBit<F>;
      return put(r, negative ? kInfinity<F> | kSignBit<F> : tidy(arm::fp::sqrt(x, modes)));
    }
    case kCompare:
    case kCompareFlags:
    case kCompareBasic: r[0] = static_cast<uint32_t>(compare(x, y)); return;
    case kToInt: return narrow(to_whole(x, 0, 32, true));
    case kToFix: return narrow(to_whole(x, fraction, 32, true));
    case kToUint: return narrow(to_whole(x, 0, 32, false));
    case kToUfix: return narrow(to_whole(x, fraction, 32, false));
    case kToInt64: return put(r, to_whole(x, 0, 64, true));
    case kToFix64: return put(r, to_whole(x, fraction, 64, true));
    case kToUint64: return put(r, to_whole(x, 0, 64, false));
    case kToUfix64: return put(r, to_whole(x, fraction, 64, false));
    case kFromInt: return put(r, from_whole<F>(sign_extended, 0, true));
    case kFromFix: return put(r, from_whole<F>(sign_extended, fixed_point, true));
    case kFromUint: return put(r, from_whole<F>(r[0], 0, false));
    case kFromUfix: return put(r, from_whole<F>(r[0], fixed_point, false));
    case kFromInt64: return put(r, from_whole<F>(whole, 0, true));
    case kFromFix64: return put(r, from_whole<F>(whole, fixed_point_64, true));
    case kFromUint64: return put(r, from_whole<F>(whole, 0, false));
    case kFromUfix64: return put(r, from_whole<F>(whole, fixed_point_64, false));
    case kCosine: return put(r, narrowed<F>(sine_and_cosine(widened(x)).cosine));
    case kSine:
      // The SDK's sincosf() relies on the cosine beside it.
      if (sizeof(F) == 4) return put_sine_and_cosine();
      return put(r, narrowed<F>(sine_and_cosine(widened(x)).sine));
    case kTangent: {
      const SineAndCosine both = sine_and_cosine(widened(x));
      return put(r, narrowed<F>(both.sine / both.cosine));
    }
    case kSineAndCosine: return put_sine_and_cosine();
    case kExponential: return put(r, narrowed<F>(exponential(widened(x))));
    case kLogarithm: return put(r, narrowed<F>(logarithm(widened(x))));
    case kArctangent: return put(r, narrowed<F>(arctangent(widened(x), widened(y))));
    case kOtherPrecision:
      if constexpr (sizeof(F) == 4) {
        return put(r, tidy(arm::fp::to_double(x, modes)));
      } else {
        return put(r, tidy(arm::fp::to_single(x, rounds_first)));
      }
  }
}

class Rom final : public Peripheral {
 public:
  Rom(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {
    if (!spec.params.empty()) throw std::invalid_argument(spec.name + ": this part has no parameters");
  }

  void reset() override {
    if (!chip_.program(0, kImage)) throw std::invalid_argument(name() + " needs 16 KB of read-only memory at address 0");
    registers_ = {};
  }
  bool is_private(uint32_t) const override { return true; }
  uint32_t read(uint32_t offset, unsigned) override { return registers_[chip_.core_index() & 1][offset / 4 % 4]; }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    Registers4& mine = registers_[chip_.core_index() & 1];
    if (offset < 16) {
      mine[offset / 4] = value;
    } else if (value < kDouble) {
      compute<uint32_t>(static_cast<Function>(value), mine);
    } else if (value < 2 * kDouble) {
      compute<uint64_t>(static_cast<Function>(value - kDouble), mine);
    } else if (value == kUsbBoot) {
      chip_.unsupported("firmware restarts into the ROM's USB boot loader, which has no model");
    } else if (value == kNoSecondStage) {
      chip_.unsupported("the flash doesn't begin with a second stage boot loader (256 bytes with their checksum), so the chip goes "
                        "to USB boot, which has no model; an image linked for RAM only can't be started");
    }
  }
  void state(StateIo& io) override { io(registers_); }

 private:
  std::array<Registers4, 2> registers_{};
};

}  // namespace

std::unique_ptr<Peripheral> make_rom(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Rom>(chip, spec); }

}  // namespace costar::target::rp2040
