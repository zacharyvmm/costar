#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace costar::target::stm32 {

using AesBlock = std::array<uint8_t, 16>;

// AES (FIPS 197) with a key of 16, 24 or 32 bytes.
class Aes {
 public:
  explicit Aes(std::span<const uint8_t> key);
  AesBlock encrypt(AesBlock block) const;
  AesBlock decrypt(AesBlock block) const;

 private:
  std::vector<AesBlock> round_keys_;
};

// The product in GCM's field (SP 800-38D, 6.3).
AesBlock gcm_product(const AesBlock& x, const AesBlock& y);

}  // namespace costar::target::stm32
