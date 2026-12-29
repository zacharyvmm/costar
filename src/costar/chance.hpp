#pragma once

#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <string_view>

namespace costar {

// A number that depends only on `parts` (a seed, whose turn it is, how many came
// before): what else happens in a world changes nothing about it.
inline uint64_t hashed(std::initializer_list<uint64_t> parts) {
  uint64_t z = 0;
  for (const uint64_t part : parts) {
    z = (z ^ part) + 0x9e37'79b9'7f4a'7c15;
    z = (z ^ z >> 30) * 0xbf58'476d'1ce4'e5b9;
    z = (z ^ z >> 27) * 0x94d0'49bb'1331'11eb;
    z ^= z >> 31;
  }
  return z;
}

// The same as a number in [0, 1): it is less than p with the probability p.
inline double chance(std::initializer_list<uint64_t> parts) {
  return std::ldexp(static_cast<double>(hashed(parts) >> 11), -53);
}

// A name as one of the parts.
inline uint64_t hashed_name(std::string_view name) {
  uint64_t z = 0xcbf2'9ce4'8422'2325;
  for (const char c : name) z = (z ^ static_cast<uint8_t>(c)) * 0x100'0000'01b3;
  return z;
}

}  // namespace costar
