#include "costar/target/stm32/eth_frame.hpp"

namespace costar::target::stm32 {

namespace {

uint32_t word_at(std::span<const uint8_t> bytes, size_t at) { return uint32_t{bytes[at]} << 8 | bytes[at + 1]; }

// The one's complement sum of big-endian 16-bit words, not folded.
uint64_t sum(std::span<const uint8_t> bytes) {
  uint64_t total = 0;
  for (size_t i = 0; i + 1 < bytes.size(); i += 2) total += word_at(bytes, i);
  if (bytes.size() % 2 != 0) total += uint32_t{bytes.back()} << 8;
  return total;
}

uint16_t fold(uint64_t total) {
  while (total >> 16 != 0) total = (total & 0xFFFF) + (total >> 16);
  return static_cast<uint16_t>(total);
}

uint64_t pseudo_header_sum(std::span<const uint8_t> frame, const IpPacket& ip) {
  const auto addresses = ip.v6 ? frame.subspan(ip.header + 8, 32) : frame.subspan(ip.header + 12, 8);
  // ICMP over IPv4 has no pseudo-header.
  return ip.protocol == 1 ? 0 : sum(addresses) + ip.payload_size + ip.protocol;
}

void put(std::span<uint8_t> frame, size_t at, uint16_t value) {
  frame[at] = static_cast<uint8_t>(value >> 8);
  frame[at + 1] = static_cast<uint8_t>(value);
}

}  // namespace

uint32_t ethernet_crc(std::span<const uint8_t> bytes) {
  uint32_t crc = ~0u;
  for (const uint8_t byte : bytes) {
    crc ^= byte;
    for (int i = 0; i < 8; ++i) crc = (crc & 1) != 0 ? crc >> 1 ^ 0xEDB8'8320 : crc >> 1;
  }
  return ~crc;
}

std::optional<size_t> IpPacket::checksum_at() const {
  const size_t offset = protocol == 6 ? 16 : protocol == 17 ? 6 : protocol == 1 || protocol == 58 ? 2 : payload_size;
  if (fragment || offset + 2 > payload_size) return std::nullopt;
  return payload + offset;
}

std::optional<IpPacket> find_ip(std::span<const uint8_t> frame) {
  size_t at = 12;
  if (frame.size() < at + 2) return std::nullopt;
  uint32_t type = word_at(frame, at);
  if (type == 0x8100 && frame.size() >= at + 6) {  // a VLAN tag
    at += 4;
    type = word_at(frame, at);
  }
  IpPacket ip{.v6 = type == 0x86DD, .header = at + 2};
  if (!ip.v6 && type != 0x0800) return std::nullopt;
  if (frame.size() < ip.header + (ip.v6 ? 40 : 20)) return std::nullopt;
  const auto header = frame.subspan(ip.header);
  if (ip.v6) {
    ip.header_size = 40;
    ip.payload_size = word_at(header, 4);
    ip.protocol = header[6];  // extension headers are not looked behind
  } else {
    ip.header_size = 4 * (header[0] & 0xF);
    const size_t total = word_at(header, 2);
    if (header[0] >> 4 != 4 || ip.header_size < 20 || total < ip.header_size) return std::nullopt;
    ip.payload_size = total - ip.header_size;
    ip.protocol = header[9];
    ip.fragment = (word_at(header, 6) & 0x3FFF) != 0;
  }
  ip.payload = ip.header + ip.header_size;
  if (ip.payload + ip.payload_size > frame.size()) return std::nullopt;
  return ip;
}

void insert_header_checksum(std::span<uint8_t> frame, const IpPacket& ip) {
  if (ip.v6) return;
  put(frame, ip.header + 10, 0);
  put(frame, ip.header + 10, static_cast<uint16_t>(~fold(sum(frame.subspan(ip.header, ip.header_size)))));
}

void insert_payload_checksum(std::span<uint8_t> frame, const IpPacket& ip, bool pseudo_header) {
  const std::optional<size_t> at = ip.checksum_at();
  if (!at) return;
  if (pseudo_header) put(frame, *at, 0);
  const uint64_t total = sum(frame.subspan(ip.payload, ip.payload_size)) + (pseudo_header ? pseudo_header_sum(frame, ip) : 0);
  const auto checksum = static_cast<uint16_t>(~fold(total));
  put(frame, *at, ip.protocol == 17 && checksum == 0 ? 0xFFFF : checksum);
}

bool header_checksum_good(std::span<const uint8_t> frame, const IpPacket& ip) {
  return ip.v6 || fold(sum(frame.subspan(ip.header, ip.header_size))) == 0xFFFF;
}

bool payload_checksum_good(std::span<const uint8_t> frame, const IpPacket& ip) {
  const std::optional<size_t> at = ip.checksum_at();
  if (!at) return true;
  if (ip.protocol == 17 && word_at(frame, *at) == 0 && !ip.v6) return true;  // sent without one
  return fold(sum(frame.subspan(ip.payload, ip.payload_size)) + pseudo_header_sum(frame, ip)) == 0xFFFF;
}

}  // namespace costar::target::stm32
