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

// Something that happens to frames sent during [from, until): to all of them,
// or to each with a probability.  On a byte stream, each byte then takes its
// own chance; what is certain happens to the frame as a whole.
struct WireFault {
  // Corrupt inverts the first byte; Delay adds `delay` to the latency, so a
  // delayed frame can arrive after later ones; Flip inverts bits; Duplicate
  // sends it a second time.  Line, on a UART's wire, tells the receivers what is
  // wrong with each byte (COSTAR_UART_*): a break puts itself in its place.
  enum class Kind { Drop, Corrupt, Delay, Flip, Duplicate, Line };
  Kind kind;
  Time from = 0;
  Time until = kNever;
  Time delay = 0;
  // Only frames that start with these bytes (a CAN ID, say); empty: all.
  Frame match = {};
  std::optional<double> probability = {};
  uint32_t bits = 0;     // Flip: so many, picked at random
  double bit_rate = 0;   // Flip: or each bit, with this probability
  uint32_t line = 0;     // Line

  bool certain() const { return !probability && kind != Kind::Flip && kind != Kind::Line; }
  bool applies(const Frame& frame, Time sent) const;
};

// A frame on its way to an endpoint.
struct Delivery {
  Time at;
  Endpoint to;
  Frame frame;
  uint32_t flags = 0;  // see Arrived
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
  // A USB cable (usb_packets.hpp), from the device to the host.  Faults happen to packets, not to its line states.
  bool usb = false;
  std::vector<WireFault> faults = {};
  bool echo = false;  // senders hear themselves, as on a single line
  // What chance picks depends on this, the wire's endpoints, the sender and how
  // many frames it has sent, and on nothing else in the world.
  uint64_t seed = 0;
  // It is the air between radios, whose frames are transmissions (see
  // costar_radio.h).  They take their time by themselves, overlap, and tell the
  // receivers when they started, so of the rest above only the latency counts:
  // how long after its start a receiver learns of a transmission.  A fault's
  // match is compared with the packet, and Corrupt spoils its CRC.
  std::optional<RadioMedium> radio = {};
  // The least DeviceSpec::quantum of its endpoints, which World::connect() finds.
  Time quantum = kNever;

  // Transmission state: when the medium, or each sender, is next free.
  Time medium_busy_until = 0;
  std::vector<std::pair<Endpoint, Time>> sender_busy_until = {};
  std::vector<uint64_t> sent_by = {};  // how many frames each endpoint has, if chance has a say

  bool attaches(const Endpoint& endpoint) const;
  // Send `frame` from `from` at `now`.  Returns the resulting deliveries, or
  // nothing if a fault dropped the frame.  `lost` counts the bytes of a frame
  // that chance took out of it.
  std::optional<std::vector<Delivery>> transmit(const Endpoint& from, Frame frame, Time now, uint32_t flags = 0,
                                                size_t* lost = nullptr);
  // How long `bytes` bytes take to send, rounded up to a whole ns (kNever if
  // that is not representable).
  Time transmission_time(uint64_t bytes) const;
  // The least time from sending a frame of a byte to its arrival.
  Time shortest_transit() const { return time_add(latency, transmission_time(1)); }

 private:
  // A number in [0, 1) for one of a frame's chances: which fault, which byte of
  // the frame, which bit.
  double draw(size_t sender, size_t fault, size_t piece, size_t bit = 0) const;
  std::optional<std::vector<Delivery>> transmit_by_radio(const Endpoint& from, const Frame& frame, Time now);
  Time& busy_until(const Endpoint& sender);
};

}  // namespace costar
