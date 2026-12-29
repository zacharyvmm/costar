#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <span>
#include <utility>

#include "costar/devices.hpp"

namespace costar::usb {

// What crosses a USB cable, as frames.  The first byte is a packet's PID, or one
// of the line states below.
//
//   host    Setup  address endpoint, 8 bytes      with its data packet
//           Out    address endpoint, Data0/Data1, bytes
//           In     address endpoint
//           Ack    address endpoint               of what an In got
//   device  Ack, Nak, Stall  endpoint
//           Data0/Data1      endpoint, bytes      answers an In
//
// Endpoints have their direction in bit 7 in what the device says and in the
// host's Ack.  Starts of frame are not sent, being there every millisecond: the
// host says when they begin (Bus::Running, Bus::Resumed) and both count them.  Nor
// is a transaction repeated until the device has something to say: a device that
// answered Nak says Ready when it would no longer.
enum class Pid : uint8_t {
  Out = 0xE1, In = 0x69, Setup = 0x2D, Data0 = 0xC3, Data1 = 0x4B, Ack = 0xD2, Nak = 0x5A, Stall = 0x1E,
};
enum class Bus : uint8_t {
  // The host's
  NoPower = 0x00,
  Power = 0x01,
  Reset = 0x02,
  Running = 0x03,    // a reset ended; the frame number's two bytes, low first
  Suspended = 0x04,  // the bus falls idle
  Resuming = 0x05,
  Resumed = 0x06,    // and the frame number
  // The device's
  Detached = 0x10,
  Attached = 0x11,   // the pull-up of a full-speed device
  WakeUp = 0x12,
  Ready = 0x13,      // and the endpoint
};

constexpr uint64_t kBitsPerSecond = 12'000'000;
constexpr uint32_t kFrameTime = 1'000'000;  // ns
constexpr uint8_t kDirectionIn = 0x80;

inline bool is_line_state(const Frame& frame) { return !frame.empty() && frame[0] <= static_cast<uint8_t>(Bus::Ready); }

inline Pid data_pid(bool toggle) { return toggle ? Pid::Data1 : Pid::Data0; }

template <class First>
Frame packet(First first, std::initializer_list<uint8_t> rest = {}, std::span<const uint8_t> data = {}) {
  Frame bytes(1 + rest.size() + data.size());
  bytes[0] = static_cast<uint8_t>(first);
  std::ranges::copy(data, std::ranges::copy(rest, bytes.begin() + 1).out);
  return bytes;
}

}  // namespace costar::usb
