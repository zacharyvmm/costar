#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

namespace costar::target::translate {

// SHA-256 (FIPS 180-4) of what is added: names a translation by all it depends on.
class Digest {
 public:
  Digest& add(std::span<const uint8_t> bytes);
  Digest& add(std::string_view text);  // and its length, so that texts don't run into each other
  Digest& add(uint32_t value);
  std::string hex();  // the last call

 private:
  void add_block(const uint8_t* block);

  std::array<uint32_t, 8> state_ = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                                    0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  std::array<uint8_t, 64> buffer_;
  uint64_t length_ = 0;
};

// Tells whether a file is damaged, fast.  No protection against forgery.
uint64_t checksum(std::span<const uint8_t> bytes);

}  // namespace costar::target::translate
