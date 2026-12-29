#include "costar/target/stm32/cryp_aes.hpp"

#include <algorithm>
#include <stdexcept>

namespace costar::target::stm32 {

namespace {

constexpr uint8_t doubled(uint8_t x) { return static_cast<uint8_t>(x << 1 ^ ((x & 0x80) != 0 ? 0x1B : 0)); }

struct Boxes {
  std::array<uint8_t, 256> forward{}, inverse{};
};

// From the definition: the inverse in GF(2^8), then an affine map.
constexpr Boxes make_boxes() {
  Boxes boxes;
  uint8_t p = 1, q = 1;  // q is always the inverse of p
  do {
    p = static_cast<uint8_t>(p ^ doubled(p));  // times 3
    q = static_cast<uint8_t>(q ^ q << 1);      // divided by 3
    q = static_cast<uint8_t>(q ^ q << 2);
    q = static_cast<uint8_t>(q ^ q << 4);
    if ((q & 0x80) != 0) q ^= 0x09;
    const auto rotated = [&](unsigned n) { return static_cast<uint8_t>(q << n | q >> (8 - n)); };
    boxes.forward[p] = static_cast<uint8_t>(q ^ rotated(1) ^ rotated(2) ^ rotated(3) ^ rotated(4) ^ 0x63);
  } while (p != 1);
  boxes.forward[0] = 0x63;
  for (unsigned i = 0; i < 256; ++i) boxes.inverse[boxes.forward[i]] = static_cast<uint8_t>(i);
  return boxes;
}
constexpr Boxes kBoxes = make_boxes();

void add(AesBlock& to, const AesBlock& other) {
  for (size_t i = 0; i < to.size(); ++i) to[i] ^= other[i];
}

void mix_columns(AesBlock& state) {
  for (size_t column = 0; column < 16; column += 4) {
    const uint8_t a = state[column], b = state[column + 1], c = state[column + 2], d = state[column + 3];
    const auto all = static_cast<uint8_t>(a ^ b ^ c ^ d);
    state[column] = static_cast<uint8_t>(a ^ all ^ doubled(a ^ b));
    state[column + 1] = static_cast<uint8_t>(b ^ all ^ doubled(b ^ c));
    state[column + 2] = static_cast<uint8_t>(c ^ all ^ doubled(c ^ d));
    state[column + 3] = static_cast<uint8_t>(d ^ all ^ doubled(d ^ a));
  }
}

// The inverse is a multiplication by 4x^2 + 5, and then the forward one.
void unmix_columns(AesBlock& state) {
  for (size_t column = 0; column < 16; column += 4) {
    const uint8_t even = doubled(doubled(state[column] ^ state[column + 2]));
    const uint8_t odd = doubled(doubled(state[column + 1] ^ state[column + 3]));
    state[column] ^= even;
    state[column + 1] ^= odd;
    state[column + 2] ^= even;
    state[column + 3] ^= odd;
  }
  mix_columns(state);
}

}  // namespace

Aes::Aes(std::span<const uint8_t> key) {
  if (key.size() != 16 && key.size() != 24 && key.size() != 32) throw std::invalid_argument("AES: a key has 16, 24 or 32 bytes");
  const size_t rounds = key.size() / 4 + 6;
  std::vector<uint8_t> schedule(key.begin(), key.end());
  schedule.reserve(16 * (rounds + 1));
  uint8_t constant = 1;
  while (schedule.size() < 16 * (rounds + 1)) {
    std::array<uint8_t, 4> word;
    std::copy(schedule.end() - 4, schedule.end(), word.begin());
    const size_t place = schedule.size() % key.size();
    if (place == 0) std::ranges::rotate(word, word.begin() + 1);
    if (place == 0 || (key.size() == 32 && place == 16)) {
      for (uint8_t& byte : word) byte = kBoxes.forward[byte];
    }
    if (place == 0) {
      word[0] ^= constant;
      constant = doubled(constant);
    }
    for (const uint8_t byte : word) schedule.push_back(schedule[schedule.size() - key.size()] ^ byte);
  }
  round_keys_.resize(rounds + 1);
  for (size_t i = 0; i < schedule.size(); ++i) round_keys_[i / 16][i % 16] = schedule[i];
}

AesBlock Aes::encrypt(AesBlock block) const {
  add(block, round_keys_.front());
  for (size_t round = 1; round < round_keys_.size(); ++round) {
    AesBlock next;
    for (size_t i = 0; i < 16; ++i) next[i] = kBoxes.forward[block[(i + 4 * (i % 4)) % 16]];
    if (round + 1 < round_keys_.size()) mix_columns(next);
    add(next, round_keys_[round]);
    block = next;
  }
  return block;
}

AesBlock Aes::decrypt(AesBlock block) const {
  for (size_t round = round_keys_.size() - 1; round > 0; --round) {
    add(block, round_keys_[round]);
    if (round + 1 < round_keys_.size()) unmix_columns(block);
    AesBlock next;
    for (size_t i = 0; i < 16; ++i) next[(i + 4 * (i % 4)) % 16] = kBoxes.inverse[block[i]];
    block = next;
  }
  add(block, round_keys_.front());
  return block;
}

AesBlock gcm_product(const AesBlock& x, const AesBlock& y) {
  AesBlock product{}, shifted = y;
  for (size_t i = 0; i < 128; ++i) {
    if ((x[i / 8] >> (7 - i % 8) & 1) != 0) add(product, shifted);
    const bool carry = (shifted[15] & 1) != 0;
    for (size_t j = 15; j > 0; --j) shifted[j] = static_cast<uint8_t>(shifted[j] >> 1 | shifted[j - 1] << 7);
    shifted[0] = static_cast<uint8_t>(shifted[0] >> 1 ^ (carry ? 0xE1 : 0));
  }
  return product;
}

}  // namespace costar::target::stm32
