#include "costar/radio.hpp"

#include <algorithm>
#include <cmath>

#include "costar_radio.h"

namespace costar {

namespace {

constexpr uint64_t big_endian(std::span<const uint8_t> bytes) {
  uint64_t value = 0;
  for (const uint8_t byte : bytes) value = value << 8 | byte;
  return value;
}

void append_big_endian(Frame& frame, uint64_t value, unsigned bytes) {
  while (bytes-- > 0) frame.push_back(static_cast<uint8_t>(value >> 8 * bytes));
}

// Bluetooth's coded PHY: the coding indicator and the two terminators, of 2, 3
// and 3 bits.  The first two are always coded with S = 8.
bool is_coded(Phy phy) { return phy == Phy::BleCodedS8 || phy == Phy::BleCodedS2; }
constexpr Time kCodedS8Bit = 8'000;
constexpr Time kCodedHeader = 5 * kCodedS8Bit;
constexpr unsigned kTerminator = 3;

}  // namespace

// ── Bits ──────────────────────────────────────────────────────────────

void AirBits::push(bool bit) {
  if (size_ % 8 == 0) bytes_.push_back(0);
  bytes_.back() |= static_cast<uint8_t>(bit << size_ % 8);
  ++size_;
}

void AirBits::push(uint32_t value, unsigned count, bool msb_first) {
  for (unsigned n = 0; n < count; ++n) push((value >> (msb_first ? count - 1 - n : n) & 1) != 0);
}

uint32_t AirBits::take(size_t& position, unsigned count, bool msb_first) const {
  uint32_t value = 0;
  for (unsigned n = 0; n < count && position < size_; ++n, ++position) {
    value |= uint32_t{(*this)[position]} << (msb_first ? count - 1 - n : n);
  }
  return value;
}

void whiten(AirBits& bits, uint8_t initial) {
  if (initial == 0) return;
  // Position 0 of the register is bit 6 of `initial`, which is always 1.
  uint8_t shift = initial | 0x40;
  for (size_t n = 0; n < bits.size(); ++n) {
    const bool out = (shift & 1) != 0;
    if (out) bits.flip(n);
    shift = static_cast<uint8_t>(shift >> 1 | (out ? 0x40 : 0));
    if (out) shift ^= 0x04;
  }
}

// ── Transmissions ─────────────────────────────────────────────────────

Time bit_time(Phy phy) {
  switch (phy) {
    case Phy::Ble1M: case Phy::Nrf1M: return 1'000;
    case Phy::Ble2M: case Phy::Nrf2M: return 500;
    case Phy::BleCodedS8: return kCodedS8Bit;
    case Phy::BleCodedS2: return 2'000;
    case Phy::Ieee802154: return 4'000;
  }
  return 1'000;
}

unsigned bandwidth_mhz(Phy phy) { return phy == Phy::Ble2M || phy == Phy::Nrf2M || phy == Phy::Ieee802154 ? 2 : 1; }

int sensitivity(Phy phy) {
  switch (phy) {
    case Phy::Ble1M: return -95;
    case Phy::Ble2M: return -92;
    case Phy::BleCodedS8: return -103;
    case Phy::BleCodedS2: return -99;
    case Phy::Ieee802154: return -100;
    case Phy::Nrf1M: return -93;
    case Phy::Nrf2M: return -89;
  }
  return 0;
}

Time Transmission::body_time(size_t bits) const {
  return address_end() + (is_coded(phy) ? kCodedHeader : 0) + bits * bit_time(phy);
}

Time Transmission::end() const {
  if (cut) return start + *cut;
  return body_time(body.size() + (is_coded(phy) ? kTerminator : 0));
}

Frame Transmission::encode() const {
  Frame frame{static_cast<uint8_t>(cut ? COSTAR_RADIO_CUT : COSTAR_RADIO_PACKET), static_cast<uint8_t>(phy)};
  append_big_endian(frame, megahertz, 2);
  frame.push_back(static_cast<uint8_t>(dbm));
  frame.push_back(corrupted ? COSTAR_RADIO_CORRUPTED : 0);
  append_big_endian(frame, start, 8);
  append_big_endian(frame, cut.value_or(address_time), 4);
  if (cut) return frame;
  frame.insert(frame.end(), address.begin(), address.end());
  frame.insert(frame.end(), {address_bits, whitening, crc_bits});
  append_big_endian(frame, body.size(), 2);
  frame.insert(frame.end(), body.bytes().begin(), body.bytes().end());
  return frame;
}

std::optional<Transmission> Transmission::decode(const Frame& frame) {
  if (frame.size() < COSTAR_RADIO_CUT_LENGTH) return std::nullopt;
  const std::span<const uint8_t> bytes(frame);
  const bool known_phy = frame[1] >= COSTAR_RADIO_BLE_1M && frame[1] <= COSTAR_RADIO_NRF_2M;
  if (!known_phy) return std::nullopt;
  Transmission t{.phy = static_cast<Phy>(frame[1]),
                 .megahertz = static_cast<uint16_t>(big_endian(bytes.subspan(2, 2))),
                 .dbm = static_cast<int8_t>(frame[4]),
                 .corrupted = (frame[5] & COSTAR_RADIO_CORRUPTED) != 0,
                 .start = big_endian(bytes.subspan(6, 8)),
                 .address_time = big_endian(bytes.subspan(14, 4))};
  if (frame[0] == COSTAR_RADIO_CUT) {
    t.cut = t.address_time;
    return t;
  }
  if (frame[0] != COSTAR_RADIO_PACKET || frame.size() < COSTAR_RADIO_HEADER) return std::nullopt;
  std::copy_n(frame.begin() + 18, t.address.size(), t.address.begin());
  t.address_bits = frame[23];
  t.whitening = frame[24];
  t.crc_bits = frame[25];
  const size_t bits = big_endian(bytes.subspan(26, 2));
  const std::vector<uint8_t> body(frame.begin() + COSTAR_RADIO_HEADER, frame.end());
  if (body.size() != (bits + 7) / 8 || t.crc_bits > bits || t.address_bits > 8 * t.address.size()) return std::nullopt;
  t.body = AirBits(body, bits);
  return t;
}

std::optional<CapturedPacket> capture(const Transmission& t) {
  if (t.cut) return std::nullopt;
  const std::vector<uint8_t>& body = t.body.bytes();
  if (t.phy == Phy::Ieee802154) {
    // Without the length in front.
    if (body.empty()) return std::nullopt;
    return CapturedPacket{CapturedPacket::kIeee802154, {body.begin() + 1, body.end()}};
  }

  constexpr uint16_t kDewhitened = 0x0001, kPowerValid = 0x0002, k2M = 0x4000, kCoded = 0x8000;
  constexpr unsigned kChannel0 = 2402, kLastChannel = 2480;
  const bool nordic = t.phy == Phy::Nrf1M || t.phy == Phy::Nrf2M;
  const bool on_channel = t.megahertz >= kChannel0 && t.megahertz <= kLastChannel && t.megahertz % 2 == 0;
  if (nordic || !on_channel || t.address_bits != 32) return std::nullopt;
  uint16_t flags = kDewhitened | kPowerValid;
  if (t.phy == Phy::Ble2M) flags |= k2M;
  if (is_coded(t.phy)) flags |= kCoded;
  std::vector<uint8_t> bytes{static_cast<uint8_t>((t.megahertz - kChannel0) / 2), static_cast<uint8_t>(t.dbm)};
  bytes.insert(bytes.end(), 6, 0);  // no noise, offences or reference address are known
  bytes.push_back(static_cast<uint8_t>(flags));
  bytes.push_back(static_cast<uint8_t>(flags >> 8));
  bytes.insert(bytes.end(), t.address.begin(), t.address.begin() + 4);
  if (is_coded(t.phy)) bytes.push_back(t.phy == Phy::BleCodedS2 ? 1 : 0);  // the coding indicator
  bytes.insert(bytes.end(), body.begin(), body.end());
  return CapturedPacket{CapturedPacket::kBluetooth, std::move(bytes)};
}

// ── Reception ─────────────────────────────────────────────────────────

namespace {

// How much stronger than a disturbance `apart_mhz` away a signal must be, in dB.
// The receivers' own figures (nRF52840, 6.20.15.5 and .7), rounded: about 7 on the
// same channel, less than nothing beside it.
int needed_margin(Phy phy, unsigned apart_mhz) {
  const unsigned channels = apart_mhz / bandwidth_mhz(phy);
  switch (channels) {
    case 0: return phy == Phy::BleCodedS8 ? 3 : 7;
    case 1: return -4;
    case 2: return -30;
    default: return -45;
  }
}

unsigned distance(unsigned a, unsigned b) { return a > b ? a - b : b - a; }

}  // namespace

std::optional<Transmission> Airwaves::hear(const Frame& frame, Time now) {
  std::optional<Transmission> t = Transmission::decode(frame);
  if (!t) return std::nullopt;
  // The longest packets take 17 ms: nothing older can matter.
  constexpr Time kLongest = 20'000'000;
  std::erase_if(heard_, [&](const Heard& h) { return h.end + kLongest < now; });
  if (t->cut) {
    for (Heard& h : heard_) {
      if (h.start == t->start && h.megahertz == t->megahertz && h.dbm == t->dbm) h.end = t->end();
    }
    return std::nullopt;
  }
  heard_.push_back({t->phy, t->megahertz, t->dbm, t->start, t->end()});
  return t;
}

bool Airwaves::is_clear(const Transmission& wanted, Time from, Time until) const {
  if (wanted.dbm < sensitivity(wanted.phy)) return false;
  bool itself = false;
  for (const Heard& h : heard_) {
    const bool same = !itself && h.start == wanted.start && h.megahertz == wanted.megahertz && h.dbm == wanted.dbm;
    if (same) {
      itself = true;
      if (h.end < until) return false;  // it was cut short
      continue;
    }
    const bool overlaps = h.start < until && h.end > from;
    if (overlaps && wanted.dbm - h.dbm < needed_margin(wanted.phy, distance(h.megahertz, wanted.megahertz))) return false;
  }
  return true;
}

int Airwaves::strongest(unsigned megahertz, unsigned width_mhz, Time from, Time until) const {
  int dbm = kNoise;
  for (const Heard& h : heard_) {
    const bool near = 2 * distance(h.megahertz, megahertz) <= width_mhz;
    if (near && h.start < until && h.end > from) dbm = std::max<int>(dbm, h.dbm);
  }
  return dbm;
}

bool Airwaves::carries(Phy phy, unsigned megahertz, Time from, Time until) const {
  return std::ranges::any_of(heard_, [&](const Heard& h) {
    return h.phy == phy && h.megahertz == megahertz && h.start < until && h.end > from && h.dbm >= sensitivity(phy);
  });
}

void Airwaves::state(target::StateIo& io) { io(heard_); }

// ── The medium ────────────────────────────────────────────────────────

const RadioMedium::Link& RadioMedium::link(size_t from, size_t to) const {
  for (const Pair& pair : pairs) {
    if (pair.from == from && pair.to == to) return pair.link;
  }
  return everywhere;
}

std::optional<Frame> RadioMedium::pass(const Frame& frame, size_t from, size_t to, bool spoiled) const {
  // A number in [0, 1) that depends only on the seed, the two radios, and how
  // many transmissions there were: so one more elsewhere changes nothing here.
  const auto draw = [&](uint64_t what) {
    uint64_t z = seed;
    for (const uint64_t part : {uint64_t{from}, uint64_t{to}, sent[from], what}) {
      z = (z ^ part) + 0x9e37'79b9'7f4a'7c15;
      z = (z ^ z >> 30) * 0xbf58'476d'1ce4'e5b9;
      z = (z ^ z >> 27) * 0x94d0'49bb'1331'11eb;
      z ^= z >> 31;
    }
    return std::ldexp(static_cast<double>(z >> 11), -53);
  };
  if (frame.size() < COSTAR_RADIO_CUT_LENGTH) return frame;
  const Link& way = link(from, to);
  const bool cut = frame[0] == COSTAR_RADIO_CUT;
  if (!cut && draw(0) < way.loss) return std::nullopt;
  Frame there = frame;
  there[4] = static_cast<uint8_t>(std::clamp(static_cast<int8_t>(frame[4]) - way.path_loss_db, -128, 127));
  if (!cut && (spoiled || draw(1) < way.corrupt)) there[5] |= COSTAR_RADIO_CORRUPTED;
  return there;
}

}  // namespace costar
