#pragma once

#include <cstdint>
#include <optional>
#include <span>

namespace costar::target::stm32 {

// The frame check sequence, as a number whose low byte goes first.
uint32_t ethernet_crc(std::span<const uint8_t> bytes);

// An IP packet in an Ethernet frame, as far as checksum hardware looks at it.
struct IpPacket {
  bool v6 = false;
  size_t header = 0;       // offset of the IP header
  size_t header_size = 0;  // IPv4, with its options
  size_t payload = 0;      // offset of the TCP, UDP or ICMP header
  size_t payload_size = 0;
  uint8_t protocol = 0;    // 1 ICMP, 6 TCP, 17 UDP, 58 ICMPv6
  bool fragment = false;   // a payload that no checksum can be computed for
  // Where the payload's checksum is, if it is one of those protocols.
  std::optional<size_t> checksum_at() const;
};
std::optional<IpPacket> find_ip(std::span<const uint8_t> frame);

void insert_header_checksum(std::span<uint8_t> frame, const IpPacket& ip);
// Without `pseudo_header`, software left that part's sum in the field.
void insert_payload_checksum(std::span<uint8_t> frame, const IpPacket& ip, bool pseudo_header);
bool header_checksum_good(std::span<const uint8_t> frame, const IpPacket& ip);
bool payload_checksum_good(std::span<const uint8_t> frame, const IpPacket& ip);

}  // namespace costar::target::stm32
