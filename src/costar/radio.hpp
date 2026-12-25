#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "costar/devices.hpp"
#include "costar/target/state_io.hpp"
#include "costar/time.hpp"

namespace costar {

// The PHYs of include/costar_radio.h.
enum class Phy : uint8_t { Ble1M = 1, Ble2M, BleCodedS8, BleCodedS2, Ieee802154, Nrf1M, Nrf2M };

// Bits in the order they are on the air: bit n is bit n % 8 of byte n / 8.
class AirBits {
 public:
  AirBits() = default;
  AirBits(std::vector<uint8_t> bytes, size_t size) : bytes_(std::move(bytes)), size_(size) {}

  size_t size() const { return size_; }
  bool operator[](size_t n) const { return (bytes_[n / 8] >> n % 8 & 1) != 0; }
  void push(bool bit);
  // `count` bits of `value`, the least significant first, or the most.
  void push(uint32_t value, unsigned count, bool msb_first = false);
  uint32_t take(size_t& position, unsigned count, bool msb_first = false) const;
  void flip(size_t n) { bytes_[n / 8] ^= static_cast<uint8_t>(1u << n % 8); }
  const std::vector<uint8_t>& bytes() const { return bytes_; }

 private:
  std::vector<uint8_t> bytes_;
  size_t size_ = 0;
};

// Data whitening as Bluetooth has it (Core, vol. 6 part B, 3.2): x^7 + x^4 + 1.
// The same operation takes it off again.  0: none.
void whiten(AirBits& bits, uint8_t initial);

// One transmission: a frame of costar_radio.h.
struct Transmission {
  Phy phy = Phy::Ble1M;
  uint16_t megahertz = 0;
  int8_t dbm = 0;
  bool corrupted = false;
  Time start = 0;         // of the preamble
  Time address_time = 0;  // from there to the end of the address
  std::array<uint8_t, 5> address{};
  uint8_t address_bits = 0;
  uint8_t whitening = 0;
  uint8_t crc_bits = 0;
  AirBits body = {};
  // It stopped after this long, before its end.
  std::optional<Time> cut = {};

  Frame encode() const;
  static std::optional<Transmission> decode(const Frame& frame);

  Time address_end() const { return start + address_time; }
  // When `bits` bits of the body have been sent.
  Time body_time(size_t bits) const;
  Time end() const;  // of everything, coding tails too
};

// A packet as captures have it (https://www.tcpdump.org/linktypes.html).
struct CapturedPacket {
  // LINKTYPE_BLUETOOTH_LE_LL_WITH_PHDR: a header with the channel, the power
  // and the PHY, then the access address, the PDU and the CRC.
  static constexpr uint16_t kBluetooth = 256;
  static constexpr uint16_t kIeee802154 = 195;  // LINKTYPE_IEEE802_15_4_WITHFCS

  uint16_t link_type;
  std::vector<uint8_t> bytes;
};
// Nothing for a transmission of neither kind, or the news that one was cut.
std::optional<CapturedPacket> capture(const Transmission& transmission);

// How long a bit of the body is.
Time bit_time(Phy phy);
// The width of a channel: how far apart transmissions don't disturb each other.
unsigned bandwidth_mhz(Phy phy);

// What a receiver hears around it: the transmissions of the last moments, and
// which of them spoil each other.
class Airwaves {
 public:
  // A frame arrived from the medium.  Returns the transmission if it is a new
  // one, or nothing: it was cut short, or isn't a frame of costar_radio.h.
  std::optional<Transmission> hear(const Frame& frame, Time now);

  // Whether `wanted` can be received during [from, until): it is strong enough,
  // and nothing else is too strong beside it.
  bool is_clear(const Transmission& wanted, Time from, Time until) const;
  // The strongest signal near a frequency during [from, until), in dBm.
  int strongest(unsigned megahertz, unsigned width_mhz, Time from, Time until) const;
  // Whether a signal of this PHY is on the frequency during [from, until).
  bool carries(Phy phy, unsigned megahertz, Time from, Time until) const;
  static constexpr int kNoise = -110;  // dBm, when nothing is on the air

  void clear() { heard_.clear(); }
  void state(target::StateIo& io);

 private:
  struct Heard {
    Phy phy;
    uint16_t megahertz;
    int8_t dbm;
    Time start, end;
  };
  std::vector<Heard> heard_;
};

// The weakest signal a receiver of this PHY can receive, in dBm.
int sensitivity(Phy phy);

// ── The medium ────────────────────────────────────────────────────────

// What a wire has if it is the air between radios (a scenario's [[radio]]).
struct RadioMedium {
  // How it is between two radios, in one direction.
  struct Link {
    int path_loss_db = 50;
    double loss = 0;     // the probability that a transmission isn't heard at all
    double corrupt = 0;  // ... and that it arrives with a wrong CRC
  };
  struct Pair {
    size_t from, to;  // indices of the wire's endpoints
    Link link;
  };

  uint64_t seed = 0;
  Link everywhere = {};
  std::vector<Pair> pairs = {};  // those that are different
  // How many transmissions each endpoint has sent.
  std::vector<uint64_t> sent = {};

  const Link& link(size_t from, size_t to) const;
  // `frame` as it is at endpoint `to`, or nothing if it isn't heard there.
  // `spoiled`: a fault corrupts it.
  std::optional<Frame> pass(const Frame& frame, size_t from, size_t to, bool spoiled) const;
};

}  // namespace costar
