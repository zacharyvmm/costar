#pragma once

#include <compare>
#include <cstdint>

namespace costar {

// A 128-bit unsigned integer from two halves, for processors whose compilers
// have none (32-bit ones).
struct TwoHalves {
  uint64_t high = 0, low = 0;

  constexpr TwoHalves() = default;
  constexpr TwoHalves(uint64_t value) : low(value) {}
  constexpr TwoHalves(uint64_t high, uint64_t low) : high(high), low(low) {}
  constexpr explicit operator uint64_t() const { return low; }
  constexpr explicit operator bool() const { return (high | low) != 0; }

  friend constexpr bool operator==(TwoHalves, TwoHalves) = default;
  friend constexpr auto operator<=>(TwoHalves, TwoHalves) = default;  // high comes first

  friend constexpr TwoHalves operator|(TwoHalves a, TwoHalves b) { return {a.high | b.high, a.low | b.low}; }
  friend constexpr TwoHalves operator+(TwoHalves a, TwoHalves b) {
    const uint64_t low = a.low + b.low;
    return {a.high + b.high + (low < a.low), low};
  }
  friend constexpr TwoHalves operator-(TwoHalves a, TwoHalves b) {
    return {a.high - b.high - (a.low < b.low), a.low - b.low};
  }
  friend constexpr TwoHalves operator<<(TwoHalves a, unsigned count) {  // count < 128, as everywhere
    if (count == 0) return a;
    if (count >= 64) return {a.low << (count - 64), 0};
    return {a.high << count | a.low >> (64 - count), a.low << count};
  }
  friend constexpr TwoHalves operator>>(TwoHalves a, unsigned count) {
    if (count == 0) return a;
    if (count >= 64) return {0, a.high >> (count - 64)};
    return {a.high >> count, a.low >> count | a.high << (64 - count)};
  }
  friend constexpr TwoHalves operator*(TwoHalves a, TwoHalves b) {
    constexpr uint64_t kLower = UINT32_MAX;
    const uint64_t a0 = a.low & kLower, a1 = a.low >> 32, b0 = b.low & kLower, b1 = b.low >> 32;
    const uint64_t middle = a1 * b0 + (a0 * b0 >> 32);
    const uint64_t other = a0 * b1 + (middle & kLower);
    const uint64_t high = a1 * b1 + (middle >> 32) + (other >> 32);
    return {high + a.high * b.low + a.low * b.high, a.low * b.low};
  }
  // Bit by bit.
  struct Division;
  static constexpr Division divide(TwoHalves dividend, TwoHalves divisor);
  friend constexpr TwoHalves operator/(TwoHalves a, TwoHalves b);
  friend constexpr TwoHalves operator%(TwoHalves a, TwoHalves b);
};

struct TwoHalves::Division {
  TwoHalves quotient, remainder;
};
constexpr TwoHalves::Division TwoHalves::divide(TwoHalves dividend, TwoHalves divisor) {
  Division result;
  for (int bit = 127; bit >= 0; --bit) {
    const bool carry = result.remainder.high >> 63 != 0;
    result.remainder = result.remainder << 1 | ((dividend >> static_cast<unsigned>(bit)).low & 1);
    result.quotient = result.quotient << 1;
    if (carry || result.remainder >= divisor) {
      result.remainder = result.remainder - divisor;
      result.quotient.low |= 1;
    }
  }
  return result;
}
constexpr TwoHalves operator/(TwoHalves a, TwoHalves b) { return TwoHalves::divide(a, b).quotient; }
constexpr TwoHalves operator%(TwoHalves a, TwoHalves b) { return TwoHalves::divide(a, b).remainder; }

#ifdef __SIZEOF_INT128__
using u128 = unsigned __int128;
#else
using u128 = TwoHalves;
#endif

}  // namespace costar
