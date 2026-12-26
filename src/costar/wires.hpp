#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "costar/devices.hpp"
#include "costar/radio.hpp"
#include "costar/time.hpp"

namespace costar {

// A channel device on a machine.
struct Endpoint {
  uint32_t machine;
  std::string device;

  bool operator==(const Endpoint&) const = default;
};

// Something that happens to frames sent during [from, until).
struct WireFault {
  // Corrupt inverts the first byte; Delay adds `delay` to the latency, so a
  // delayed frame can arrive after later ones.
  enum class Kind { Drop, Corrupt, Delay };
  Kind kind;
  Time from = 0;
  Time until = kNever;
  Time delay = 0;
  // Only frames that start with these bytes (a CAN ID, say); empty: all.
  Frame match = {};

  bool applies(const Frame& frame, Time sent) const;
};

// A frame on its way to an endpoint.
struct Delivery {
  Time at;
  Endpoint to;
  Frame frame;
};

// Connects channel devices.  A frame sent by one endpoint reaches every other
// endpoint: a two-endpoint wire is a point-to-point link, a larger one a bus.
struct Wire {
  std::vector<Endpoint> endpoints;
  Time latency = 0;
  // Transmission speed; 0 means frames take no time on the wire.
  uint64_t bits_per_second = 0;
  // Bits on the wire per byte (10 for a UART: start, 8 data, stop).
  uint32_t bits_per_byte = 8;
  // Deliver frames byte by byte, as a UART does.
  bool byte_stream = false;
  // A shared medium (a bus such as CAN) carries one frame at a time; otherwise
  // only each sender's own frames are serialised.
  bool shared_medium = false;
  // What it carries, for captures (pcap.hpp): "ethernet", "can", ...  Changes nothing else.
  std::string protocol = {};
  std::vector<WireFault> faults = {};
  // It is the air between radios, whose frames are transmissions (see
  // costar_radio.h).  They take their time by themselves, overlap, and tell the
  // receivers when they started, so of the rest above only the latency counts:
  // how long after its start a receiver learns of a transmission.  A fault's
  // match is compared with the packet, and Corrupt spoils its CRC.
  std::optional<RadioMedium> radio = {};

  // Transmission state: when the medium, or each sender, is next free.
  Time medium_busy_until = 0;
  std::vector<std::pair<Endpoint, Time>> sender_busy_until = {};

  bool attaches(const Endpoint& endpoint) const;
  // Send `frame` from `from` at `now`.  Returns the resulting deliveries, or
  // nothing if a fault dropped the frame.
  std::optional<std::vector<Delivery>> transmit(const Endpoint& from, Frame frame, Time now);
  // How long `bytes` bytes take to send, rounded up to a whole ns (kNever if
  // that is not representable).
  Time transmission_time(uint64_t bytes) const;
  // The least time from sending a frame of a byte to its arrival.
  Time shortest_transit() const { return time_add(latency, transmission_time(1)); }

 private:
  std::optional<std::vector<Delivery>> transmit_by_radio(const Endpoint& from, const Frame& frame, Time now);
  Time& busy_until(const Endpoint& sender);
};

}  // namespace costar
