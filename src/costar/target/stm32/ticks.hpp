#pragma once

#include <cstdint>

#include "costar/time.hpp"

namespace costar::target::stm32 {

inline constexpr uint64_t kNsPerSecond = 1'000'000'000;

// How long `ticks` periods of a clock take, rounded up to a nanosecond.
constexpr Time ticks_to_ns(uint64_t ticks, uint64_t hz) {
  const uint64_t rest = ticks % hz * kNsPerSecond;
  return ticks / hz * kNsPerSecond + (rest + hz - 1) / hz;
}

// The whole periods of a clock in `ns`.
constexpr uint64_t ns_to_ticks(Time ns, uint64_t hz) {
  return ns / kNsPerSecond * hz + ns % kNsPerSecond * hz / kNsPerSecond;
}

// A clock that counts from a known instant, so that times derived from it
// never drift however often it is read.
struct TickClock {
  Time start = 0;
  uint64_t hz = 0;

  uint64_t ticks(Time now) const { return hz == 0 || now <= start ? 0 : ns_to_ticks(now - start, hz); }
  // The first nanosecond at which ticks() is `count`.
  Time at(uint64_t count) const { return hz == 0 ? kNever : time_add(start, ticks_to_ns(count, hz)); }
};

}  // namespace costar::target::stm32
