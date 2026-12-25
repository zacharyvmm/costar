#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace costar::target::nrf {

using Block = std::array<uint8_t, 16>;

// AES-128 (FIPS 197), encryption only.
class Aes {
 public:
  explicit Aes(const Block& key);
  Block encrypt(const Block& clear) const;

 private:
  std::array<Block, 11> round_keys_;
};

// A Bluetooth LE packet's counter, direction and IV, as they are in the nonce.
using Nonce = std::array<uint8_t, 13>;

// CCM as Bluetooth LE has it (Core, vol. 6 part E): a 4-byte MIC, and the first
// byte of the header, masked, as the additional data.  Encrypting appends the
// MIC to the payload; decrypting takes it off, and says whether it was right.
std::vector<uint8_t> ccm_encrypt(const Aes& aes, const Nonce& nonce, uint8_t header, std::span<const uint8_t> clear);
struct Decrypted {
  std::vector<uint8_t> clear;
  bool authentic;
};
Decrypted ccm_decrypt(const Aes& aes, const Nonce& nonce, uint8_t header, std::span<const uint8_t> payload);

// The radio, as CCM sees it: a packet that is still being received can't be
// decrypted yet.
class PacketListener {
 public:
  virtual void packet_received(uint32_t address) = 0;

 protected:
  ~PacketListener() = default;
};
class PacketReceiver {
 public:
  // Whether it is receiving a packet, or waits for one, to be stored at `address`.
  virtual bool receives_into(uint32_t address) const = 0;
  virtual void add_listener(PacketListener& listener) = 0;

 protected:
  ~PacketReceiver() = default;
};

}  // namespace costar::target::nrf
