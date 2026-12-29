// Random numbers from a fixed seed, the same with every compiler.
#pragma once

#include <array>
#include <cstdint>
#include <random>

class Dice {
 public:
  explicit Dice(unsigned seed) : random_(seed) {}

  uint32_t bits() { return random_(); }
  uint32_t below(uint32_t limit) { return random_() % limit; }
  // One number below each limit, drawn in that order: the operands of | have none.
  template <typename... Limits>
  std::array<uint32_t, sizeof...(Limits)> draw(Limits... limits) {
    return {below(limits)...};
  }

 private:
  std::mt19937 random_;
};
