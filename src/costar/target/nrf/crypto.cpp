// ECB (one AES block), CCM (Bluetooth LE's packet encryption) and AAR (which
// resolves its private addresses).
#include "costar/target/nrf/crypto.hpp"

#include <algorithm>
#include <format>
#include <utility>

#include "costar/target/nrf/types.hpp"

namespace costar::target::nrf {

namespace {

constexpr uint8_t doubled(uint8_t x) { return static_cast<uint8_t>(x << 1 ^ ((x & 0x80) != 0 ? 0x1B : 0)); }

// The S-box from its definition: the inverse in GF(2^8), then an affine map.
constexpr std::array<uint8_t, 256> make_sbox() {
  std::array<uint8_t, 256> sbox{};
  uint8_t p = 1, q = 1;  // q is always the inverse of p
  do {
    p = static_cast<uint8_t>(p ^ doubled(p));  // times 3
    q = static_cast<uint8_t>(q ^ q << 1);      // divided by 3
    q = static_cast<uint8_t>(q ^ q << 2);
    q = static_cast<uint8_t>(q ^ q << 4);
    if ((q & 0x80) != 0) q ^= 0x09;
    const auto rotated = [&](unsigned n) { return static_cast<uint8_t>(q << n | q >> (8 - n)); };
    sbox[p] = static_cast<uint8_t>(q ^ rotated(1) ^ rotated(2) ^ rotated(3) ^ rotated(4) ^ 0x63);
  } while (p != 1);
  sbox[0] = 0x63;
  return sbox;
}
constexpr std::array<uint8_t, 256> kSbox = make_sbox();

void add(Block& to, const Block& other) {
  for (size_t i = 0; i < to.size(); ++i) to[i] ^= other[i];
}

}  // namespace

Aes::Aes(const Block& key) : round_keys_{key} {
  uint8_t constant = 1;
  for (size_t round = 1; round < round_keys_.size(); ++round) {
    const Block& last = round_keys_[round - 1];
    Block& next = round_keys_[round];
    for (size_t i = 0; i < 4; ++i) next[i] = last[i] ^ kSbox[last[12 + (i + 1) % 4]];
    next[0] ^= constant;
    constant = doubled(constant);
    for (size_t i = 4; i < 16; ++i) next[i] = last[i] ^ next[i - 4];
  }
}

Block Aes::encrypt(const Block& clear) const {
  Block state = clear;
  add(state, round_keys_[0]);
  for (size_t round = 1; round < round_keys_.size(); ++round) {
    Block shifted;
    for (size_t i = 0; i < 16; ++i) shifted[i] = kSbox[state[(i + 4 * (i % 4)) % 16]];
    const bool mixes = round + 1 < round_keys_.size();
    for (size_t column = 0; mixes && column < 16; column += 4) {
      const uint8_t a = shifted[column], b = shifted[column + 1], c = shifted[column + 2], d = shifted[column + 3];
      const auto all = static_cast<uint8_t>(a ^ b ^ c ^ d);
      shifted[column] = static_cast<uint8_t>(a ^ all ^ doubled(a ^ b));
      shifted[column + 1] = static_cast<uint8_t>(b ^ all ^ doubled(b ^ c));
      shifted[column + 2] = static_cast<uint8_t>(c ^ all ^ doubled(c ^ d));
      shifted[column + 3] = static_cast<uint8_t>(d ^ all ^ doubled(d ^ a));
    }
    state = shifted;
    add(state, round_keys_[round]);
  }
  return state;
}

// ── CCM ───────────────────────────────────────────────────────────────

namespace {

constexpr size_t kMic = 4;

// Flags, the nonce, and a number: what starts the MIC and what makes the keystream.
Block counted(uint8_t flags, const Nonce& nonce, size_t number) {
  Block block{flags};
  std::ranges::copy(nonce, block.begin() + 1);
  block[14] = static_cast<uint8_t>(number >> 8);
  block[15] = static_cast<uint8_t>(number);
  return block;
}

// Encrypting and decrypting are the same.
std::vector<uint8_t> with_keystream(const Aes& aes, const Nonce& nonce, std::span<const uint8_t> data) {
  std::vector<uint8_t> result(data.begin(), data.end());
  for (size_t i = 0; i < result.size(); i += 16) {
    const Block key = aes.encrypt(counted(0x01, nonce, i / 16 + 1));
    for (size_t j = i; j < std::min(i + 16, result.size()); ++j) result[j] ^= key[j - i];
  }
  return result;
}

std::array<uint8_t, kMic> mic(const Aes& aes, const Nonce& nonce, uint8_t header, std::span<const uint8_t> clear) {
  constexpr uint8_t kMasked = 0xE3;  // not NESN, SN and MD, which change when a packet is sent again
  Block sum = aes.encrypt(counted(0x49, nonce, clear.size()));
  add(sum, Block{0, 1, static_cast<uint8_t>(header & kMasked)});
  sum = aes.encrypt(sum);
  for (size_t i = 0; i < clear.size(); i += 16) {
    for (size_t j = i; j < std::min(i + 16, clear.size()); ++j) sum[j - i] ^= clear[j];
    sum = aes.encrypt(sum);
  }
  add(sum, aes.encrypt(counted(0x01, nonce, 0)));
  return {sum[0], sum[1], sum[2], sum[3]};
}

}  // namespace

std::vector<uint8_t> ccm_encrypt(const Aes& aes, const Nonce& nonce, uint8_t header, std::span<const uint8_t> clear) {
  std::vector<uint8_t> payload = with_keystream(aes, nonce, clear);
  const auto check = mic(aes, nonce, header, clear);
  payload.insert(payload.end(), check.begin(), check.end());
  return payload;
}

Decrypted ccm_decrypt(const Aes& aes, const Nonce& nonce, uint8_t header, std::span<const uint8_t> payload) {
  if (payload.size() < kMic) return {{}, false};
  const auto received = payload.last(kMic);
  std::vector<uint8_t> clear = with_keystream(aes, nonce, payload.first(payload.size() - kMic));
  const bool authentic = std::ranges::equal(mic(aes, nonce, header, clear), received);
  return {std::move(clear), authentic};
}

namespace {

// ── ECB ───────────────────────────────────────────────────────────────
class Ecb final : public Model {
 public:
  Ecb(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{START, "TASKS_STARTECB"}, {STOP, "TASKS_STOPECB"}, {ENDECB, "EVENTS_ENDECB"}, {ERRORECB, "EVENTS_ERRORECB"},
               {ECBDATAPTR, "ECBDATAPTR"}}) {}

 private:
  enum : uint32_t { START = 0x000, STOP = 0x004, ENDECB = 0x100, ERRORECB = 0x104, ECBDATAPTR = 0x504 };
  static constexpr Time kBlock = 7'200;

  void on_task(uint32_t task) override {
    if (task == START) {
      busy_ = true;
      return chip_.schedule(*this, chip_.now() + kBlock);
    }
    if (busy_) event(ERRORECB);
    busy_ = false;
    chip_.schedule(*this, kNever);
  }

  // The key, the clear text, and room for the cipher text follow each other.
  void on_time() override {
    busy_ = false;
    const uint32_t data = reg_(ECBDATAPTR);
    Block key, clear;
    if (!dma_read(data, key) || !dma_read(data + 16, clear)) return;
    if (!dma_write(data + 32, Aes(key).encrypt(clear))) return;
    event(ENDECB);
  }

  void on_reset() override { busy_ = false; }
  void on_state(StateIo& io) override { io(busy_); }

  bool busy_ = false;
};

// ── CCM and AAR, which share an address ───────────────────────────────
//
// A packet in RAM is a header byte, a length, a byte that isn't sent, and the
// payload.  CCM encrypts one at once, so that the radio finds it however soon it
// is sent, and EVENTS_ENDCRYPT tells how long that takes.  A packet that the radio
// is still receiving is decrypted when it is all there.
class CcmAar final : public Model, private PacketListener {
 public:
  CcmAar(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{KSGEN, "TASKS_KSGEN"}, {CRYPT, "TASKS_CRYPT"}, {STOP, "TASKS_STOP"}, {RATEOVERRIDE_TASK, "TASKS_RATEOVERRIDE"},
               {ENDKSGEN, "EVENTS_ENDKSGEN"}, {ENDCRYPT, "EVENTS_ENDCRYPT"}, {ERROR, "EVENTS_ERROR"}, {STATUS, "STATUS"},
               {ENABLE, "ENABLE"}, {MODE, "MODE", 1}, {CNFPTR, "CNFPTR"}, {INPTR, "INPTR"}, {OUTPTR, "OUTPTR"},
               {SCRATCHPTR, "SCRATCHPTR"}, {MAXPACKETSIZE, "MAXPACKETSIZE", 0xFB}, {RATEOVERRIDE, "RATEOVERRIDE"}},
              {{0, ENDKSGEN, CRYPT}}) {}

 private:
  enum : uint32_t {
    KSGEN = 0x000, CRYPT = 0x004, STOP = 0x008, RATEOVERRIDE_TASK = 0x00C, ENDKSGEN = 0x100, ENDCRYPT = 0x104, ERROR = 0x108,
    STATUS = 0x400, MODE = 0x504, CNFPTR = 0x508, INPTR = 0x50C, OUTPTR = 0x510, SCRATCHPTR = 0x514, MAXPACKETSIZE = 0x518,
    RATEOVERRIDE = 0x51C,
    // AAR's names for some of them.
    AAR_START = KSGEN, AAR_STOP = STOP, AAR_END = ENDKSGEN, RESOLVED = ENDCRYPT, NOTRESOLVED = ERROR, NIRK = MODE,
    IRKPTR = CNFPTR, ADDRPTR = OUTPTR,
  };
  static constexpr uint32_t kCcm = 2, kAar = 3;  // ENABLE
  static constexpr Time kKeystream = 50'000, kResolveOne = 6'000, kLastBlock = 2'000;

  enum class Doing : uint8_t { Nothing, Keystream, Packet, Resolving };

  void connect() override {
    radio_ = part<PacketReceiver>("radio");
    if (radio_ != nullptr) radio_->add_listener(*this);
  }

  void on_task(uint32_t task) override {
    if (task == STOP) return stop();
    if (reg_(ENABLE) == kAar) return start(Doing::Resolving, kResolveOne * std::max(1u, bits(reg_(NIRK), 0, 5)));
    if (reg_(ENABLE) != kCcm) return warn_once(task | 2, register_name(task) + " while ENABLE is 0 does nothing");
    if (task == KSGEN) return start(Doing::Keystream, kKeystream);
    if (task != CRYPT) return;  // the rate only matters to how long it takes
    const bool encrypts = (reg_(MODE) & 1) == 0;
    if (encrypts) return start(Doing::Packet, encrypt());
    if (radio_ == nullptr || !radio_->receives_into(reg_(INPTR))) return start(Doing::Packet, kLastBlock);
    waiting_ = true;
  }

  void start(Doing what, Time duration) {
    doing_ = what;
    waiting_ = false;
    chip_.schedule(*this, chip_.now() + duration);
  }

  void stop() {
    doing_ = Doing::Nothing;
    waiting_ = false;
    chip_.schedule(*this, kNever);
  }

  void packet_received(uint32_t address) override {
    if (waiting_ && address == reg_(INPTR)) start(Doing::Packet, kLastBlock);
  }

  void on_time() override {
    switch (std::exchange(doing_, Doing::Nothing)) {
      case Doing::Nothing: return;
      case Doing::Keystream: return event(ENDKSGEN);
      case Doing::Packet:
        if ((reg_(MODE) & 1) != 0) decrypt();
        return event(ENDCRYPT);
      case Doing::Resolving: return resolve();
    }
  }

  // ── CCM ─────────────────────────────────────────────────────────────

  struct Keys {
    Block key;
    Nonce nonce;
  };

  std::optional<Keys> keys() {
    std::array<uint8_t, 33> config;  // the key, 39 bits of packet counter in 8 bytes, the direction, the IV
    if (!dma_read(reg_(CNFPTR), config)) return std::nullopt;
    Keys keys;
    std::copy_n(config.begin(), 16, keys.key.begin());
    std::copy_n(config.begin() + 16, 5, keys.nonce.begin());
    keys.nonce[4] = static_cast<uint8_t>((keys.nonce[4] & 0x7F) | (config[24] & 1) << 7);
    std::copy_n(config.begin() + 25, 8, keys.nonce.begin() + 5);
    return keys;
  }

  struct Packet {
    std::array<uint8_t, 3> header{};
    std::vector<uint8_t> payload;
  };

  std::optional<Packet> read_packet() {
    Packet packet;
    if (!dma_read(reg_(INPTR), packet.header)) return std::nullopt;
    const bool long_packets = (reg_(MODE) & bit(24)) != 0;
    packet.payload.resize(packet.header[1] & (long_packets ? 0xFF : 0x1F));
    if (!dma_read(reg_(INPTR) + 3, packet.payload)) return std::nullopt;
    return packet;
  }

  void write_packet(const Packet& packet) {
    if (dma_write(reg_(OUTPTR), packet.header)) dma_write(reg_(OUTPTR) + 3, packet.payload);
  }

  // Returns how long it takes.
  Time encrypt() {
    const std::optional<Keys> with = keys();
    std::optional<Packet> packet = read_packet();
    if (!with || !packet) return 0;
    if (!packet->payload.empty()) {  // an empty one has no MIC
      packet->payload = ccm_encrypt(Aes(with->key), with->nonce, packet->header[0], packet->payload);
      packet->header[1] = static_cast<uint8_t>(packet->payload.size());
    }
    write_packet(*packet);
    const bool is_2m = bits(reg_(MODE), 16, 2) == 1;
    return (packet->payload.size() + 2) * (is_2m ? 4'000 : 8'000);
  }

  void decrypt() {
    const std::optional<Keys> with = keys();
    std::optional<Packet> packet = read_packet();
    if (!with || !packet) return;
    bool authentic = true;
    if (!packet->payload.empty()) {
      Decrypted result = ccm_decrypt(Aes(with->key), with->nonce, packet->header[0], packet->payload);
      authentic = result.authentic;
      packet->payload = std::move(result.clear);
      packet->header[1] = static_cast<uint8_t>(packet->payload.size());
    }
    write_packet(*packet);
    reg_(STATUS) = authentic;
  }

  // ── AAR ─────────────────────────────────────────────────────────────

  // The address follows three bytes of the packet: a hash, then the random number
  // it is made from, each least significant byte first.
  void resolve() {
    std::array<uint8_t, 6> address;
    if (!dma_read(reg_(ADDRPTR) + 3, address)) return;
    Block random{};
    for (size_t i = 0; i < 3; ++i) random[15 - i] = address[3 + i];
    const uint32_t count = bits(reg_(NIRK), 0, 5);
    for (uint32_t n = 0; n < count; ++n) {
      Block key;
      if (!dma_read(reg_(IRKPTR) + 16 * n, key)) return;
      const Block hash = Aes(key).encrypt(random);
      if (hash[15] != address[0] || hash[14] != address[1] || hash[13] != address[2]) continue;
      reg_(STATUS) = n;
      event(RESOLVED);
      return event(AAR_END);
    }
    event(NOTRESOLVED);
    event(AAR_END);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == STATUS) return;
    reg_(reg) = value;
    if (reg == ENABLE && value == 0) stop();
  }

  void on_reset() override { stop(); }
  void on_state(StateIo& io) override { io(doing_, waiting_); }

  PacketReceiver* radio_ = nullptr;
  Doing doing_ = Doing::Nothing;
  bool waiting_ = false;  // for the radio to receive the packet
};

}  // namespace

std::unique_ptr<Model> make_ecb(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Ecb>(chip, spec); }
std::unique_ptr<Model> make_ccm_aar(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<CcmAar>(chip, spec); }

}  // namespace costar::target::nrf
