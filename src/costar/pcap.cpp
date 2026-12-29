#include "costar/pcap.hpp"

#include <algorithm>
#include <cctype>
#include <optional>
#include <sstream>
#include <vector>

#include "costar/radio.hpp"
#include "costar/usb_packets.hpp"

namespace costar {

namespace {

// ── pcapng blocks, little-endian ──────────────────────────────────────

void put(std::string& out, uint64_t value, unsigned bytes) {
  for (unsigned i = 0; i < bytes; ++i) out += static_cast<char>(value >> 8 * i);
}

void pad(std::string& out) { out.append((4 - out.size() % 4) % 4, '\0'); }

void put_option(std::string& out, uint16_t code, std::string_view value) {
  put(out, code, 2);
  put(out, value.size(), 2);
  out += value;
  pad(out);
}

std::string block(uint32_t type, const std::string& body) {
  const auto length = static_cast<uint32_t>(body.size() + 12);
  std::string out;
  put(out, type, 4);
  put(out, length, 4);
  out += body;
  put(out, length, 4);
  return out;
}

constexpr uint16_t kEndOfOptions = 0;

std::string section_header() {
  constexpr uint16_t kApplication = 4;
  std::string body;
  put(body, 0x1A2B3C4D, 4);  // the byte order
  put(body, 1, 2);           // version 1.0
  put(body, 0, 2);
  put(body, ~uint64_t{0}, 8);  // a section of unknown length
  put_option(body, kApplication, "costar");
  put_option(body, kEndOfOptions, "");
  return block(0x0A0D0D0A, body);
}

std::string interface_description(uint16_t link, const std::string& name) {
  constexpr uint16_t kName = 2, kTimeResolution = 9;
  std::string body;
  put(body, link, 2);
  put(body, 0, 2);
  put(body, 0, 4);  // frames of any length
  put_option(body, kName, name);
  put_option(body, kTimeResolution, "\x09");  // 10^-9 s
  put_option(body, kEndOfOptions, "");
  return block(1, body);
}

std::string enhanced_packet(uint32_t interface, Time at, std::string_view bytes) {
  std::string body;
  put(body, interface, 4);
  put(body, at >> 32, 4);
  put(body, at & 0xFFFF'FFFF, 4);
  put(body, bytes.size(), 4);
  put(body, bytes.size(), 4);
  body += bytes;
  pad(body);
  return block(6, body);
}

// ── Frames ────────────────────────────────────────────────────────────

// A CAN frame as Linux has it: the identifier with its flags, the length, the
// CAN FD flags, two reserved bytes and the data.  costar's frames have a flag
// for CAN FD where Linux has one for errors, and the length as a DLC (see
// ports/zephyr/module/drivers/costar_can.c).
std::optional<std::string> socketcan(std::string_view frame) {
  constexpr size_t kHeader = 5;
  constexpr uint8_t kRtr = 0x40, kFdf = 0x20, kBrs = 0x80;             // costar's, in the first and the fifth byte
  constexpr char kLinuxBrs = 0x01, kLinuxFdf = 0x04;
  if (frame.size() < kHeader) return std::nullopt;
  const auto first = static_cast<uint8_t>(frame[0]), dlc = static_cast<uint8_t>(frame[4]);
  const bool fd = (first & kFdf) != 0;
  const bool remote = (first & kRtr) != 0;  // it asks for `dlc` bytes and has none
  std::string out;
  out += static_cast<char>(first & ~kFdf);
  out += frame.substr(1, 3);
  out += static_cast<char>(remote ? dlc & 0x0F : frame.size() - kHeader);
  out += static_cast<char>(fd ? kLinuxFdf | ((dlc & kBrs) != 0 ? kLinuxBrs : 0) : 0);
  out.append(2, '\0');
  out += frame.substr(kHeader);
  return out;
}

std::string from_hex(std::string_view hex) {
  const auto digit = [](char c) { return c <= '9' ? c - '0' : c - 'a' + 10; };
  std::string bytes;
  for (size_t i = 0; i + 1 < hex.size(); i += 2) bytes += static_cast<char>(digit(hex[i]) << 4 | digit(hex[i + 1]));
  return bytes;
}

// The two events of a transfer that the USB host recorded (usb_host.hpp).
std::vector<std::string> usbmon(Time at, const std::string& text) {
  std::istringstream words(text);
  unsigned address = 0;
  std::string type, where, status, hex_data;
  if (!(words >> address >> type >> where >> status)) return {};  // what happened to the port
  words >> hex_data;
  const std::string data = from_hex(hex_data), target = from_hex(where);
  const bool control = type == "control";
  const bool in = !target.empty() && (static_cast<uint8_t>(target[0]) & usb::kDirectionIn) != 0;
  const unsigned endpoint = control ? (in ? usb::kDirectionIn : 0u) : static_cast<uint8_t>(target.at(0));
  constexpr int32_t kInProgress = -115, kPipe = -32, kProtocol = -71, kShutdown = -108;  // Linux's errors
  const int32_t result = status == "ok" ? 0 : status == "stall" ? kPipe : status == "no-answer" ? kProtocol : kShutdown;

  const auto event = [&](char what) {
    const bool submitted = what == 'S';
    const bool has_data = submitted != in && !data.empty();
    uint64_t length = data.size();
    if (submitted && control && in) length = static_cast<uint8_t>(target[6]) | uint32_t{static_cast<uint8_t>(target[7])} << 8;
    std::string out;
    put(out, at, 8);  // what pairs the two: a bus ends one transfer at a time
    out += what;
    put(out, control ? 2 : type == "bulk" ? 3 : 1, 1);
    put(out, endpoint, 1);
    put(out, address, 1);
    put(out, 1, 2);  // bus
    out += submitted && control ? '\0' : '-';
    out += has_data ? '\0' : in ? '<' : '>';
    put(out, at / 1'000'000'000, 8);
    put(out, at / 1000 % 1'000'000, 4);
    put(out, static_cast<uint32_t>(submitted ? kInProgress : result), 4);
    put(out, length, 4);
    put(out, has_data ? data.size() : 0, 4);
    out += submitted && control ? target : std::string(8, '\0');
    out.append(16, '\0');  // interval, start frame, flags and isochronous descriptors
    return has_data ? out + data : out;
  };
  return {event('S'), event('C')};
}

}  // namespace

PacketCapture::PacketCapture(const Scenario& scenario) {
  const auto name_of = [&](const Endpoint& endpoint) {
    return scenario.machines.at(endpoint.machine).name + "." + endpoint.device;
  };
  for (const Wire& wire : scenario.wires) {
    std::string name;
    for (const Endpoint& endpoint : wire.endpoints) name += (name.empty() ? "" : " ") + name_of(endpoint);
    if (wire.radio) {
      interfaces_.push_back({name + " Bluetooth", Link::Bluetooth, wire.endpoints, /*bridge=*/false});
      interfaces_.push_back({name + " 802.15.4", Link::Ieee802154, wire.endpoints, /*bridge=*/false});
      continue;
    }
    interfaces_.push_back({name, link_of(wire.protocol, wire.endpoints), wire.endpoints, /*bridge=*/false});
  }
  for (const CanWire& bus : scenario.can_wires) {
    std::string name = bus.name;
    for (const Endpoint& endpoint : bus.endpoints) name += (name.empty() ? "" : " ") + name_of(endpoint);
    interfaces_.push_back({name, Link::Can, bus.endpoints, /*bridge=*/false});
  }
  for (const BridgeSpec& bridge : scenario.bridges) {
    const bool on_a_wire = std::ranges::any_of(scenario.can_wires, [&](const CanWire& bus) {
                             return std::ranges::find(bus.endpoints, bridge.endpoint) != bus.endpoints.end();
                           }) ||
        std::ranges::any_of(scenario.wires, [&](const Wire& wire) { return wire.attaches(bridge.endpoint); });
    if (on_a_wire) continue;
    interfaces_.push_back({name_of(bridge.endpoint), link_of("", {bridge.endpoint}), {bridge.endpoint}, /*bridge=*/true});
  }
}

PacketCapture::Link PacketCapture::link_of(const std::string& protocol, const std::vector<Endpoint>& endpoints) {
  if (protocol == "ethernet") return Link::Ethernet;
  if (protocol == "can") return Link::Can;
  if (protocol == "usb") return Link::Usb;
  if (!protocol.empty()) return Link::User0;
  for (const Endpoint& endpoint : endpoints) {
    std::string name = endpoint.device;
    std::ranges::transform(name, name.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    for (const std::string_view prefix : {"eth", "enet"}) {
      if (name.starts_with(prefix)) return Link::Ethernet;
    }
    for (const std::string_view prefix : {"can", "fdcan"}) {
      if (name.starts_with(prefix)) return Link::Can;
    }
  }
  return Link::User0;
}

std::string PacketCapture::begin() const {
  std::string out = section_header();
  for (const Interface& interface : interfaces_) {
    out += interface_description(static_cast<uint16_t>(interface.link), interface.name);
  }
  return out;
}

std::string PacketCapture::packet(const TraceRecord& record) const {
  if (record.label == "usb" && record.text) {
    std::string out;
    for (uint32_t i = 0; i < interfaces_.size(); ++i) {
      const Interface& interface = interfaces_[i];
      if (interface.link != Link::Usb || std::ranges::find(interface.endpoints, record.machine, &Endpoint::machine) == interface.endpoints.end()) continue;
      for (const std::string& event : usbmon(record.at, *record.text)) out += enhanced_packet(i, record.at, event);
    }
    return out;
  }
  const bool sent = record.label == "tx", arrived = record.label == "rx";
  if ((!sent && !arrived) || !record.text) return "";
  const std::string text = *record.text;  // "<device> <hex>"
  const size_t space = text.rfind(' ');
  if (space == std::string::npos) return "";
  const Endpoint endpoint{record.machine, text.substr(0, space)};
  std::string out;
  for (uint32_t i = 0; i < interfaces_.size(); ++i) {
    const Interface& interface = interfaces_[i];
    if (!sent && !interface.bridge) continue;
    if (interface.link == Link::Usb) continue;  // its transfers are
    if (std::ranges::find(interface.endpoints, endpoint) == interface.endpoints.end()) continue;
    const std::string frame = from_hex(std::string_view(text).substr(space + 1));
    switch (interface.link) {
      case Link::Bluetooth:
      case Link::Ieee802154: {
        const std::optional<Transmission> transmission = Transmission::decode(Frame(frame.begin(), frame.end()));
        const std::optional<CapturedPacket> packet = transmission ? capture(*transmission) : std::nullopt;
        if (!packet || packet->link_type != static_cast<uint16_t>(interface.link)) break;
        out += enhanced_packet(i, transmission->start, std::string(packet->bytes.begin(), packet->bytes.end()));
        break;
      }
      case Link::Can:
        if (const std::optional<std::string> can = socketcan(frame)) out += enhanced_packet(i, record.at, *can);
        break;
      default: out += enhanced_packet(i, record.at, frame);
    }
  }
  return out;
}

std::string packet_capture(const Scenario& scenario, const TraceRecords& records) {
  const PacketCapture capture(scenario);
  std::string out = capture.begin();
  for (const TraceRecord& record : records) out += capture.packet(record);
  return out;
}

}  // namespace costar
