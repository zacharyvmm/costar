#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "costar/scenario.hpp"
#include "costar/trace.hpp"

namespace costar {

// What a scenario's wires carry, as a pcapng capture for Wireshark, tshark and
// Python: an interface for each wire, and for each channel with a host bridge
// that is on no wire, with frames at their virtual times, in nanoseconds.
//
//   ethernet       LINKTYPE_ETHERNET, frames without their check sequence
//   can            LINKTYPE_CAN_SOCKETCAN, from costar,can's channel frames
//   usb            LINKTYPE_USB_LINUX_MMAPPED, the host's transfers as Linux's usbmon
//                  has them: each twice, submitted and completed, when it ended
//   anything else  LINKTYPE_USER0: the channel's frames as they are
//
// The air between radios is two interfaces, of the radios' packets as capture()
// (radio.hpp) has them, at the times their preambles began: one for Bluetooth LE
// and one for IEEE 802.15.4.  Packets that are neither are left out.
//
// A wire's `protocol` says which it is.  Without one, the names of its devices
// do: eth0 and enet1 carry Ethernet; can0 and fdcan1, CAN.
//
// Written as the run goes: begin(), then packet() for each trace record.  Each
// frame is there once per wire, when it was sent, also if a fault then dropped
// or corrupted it.
class PacketCapture {
 public:
  explicit PacketCapture(const Scenario& scenario);

  std::string begin() const;
  // "" unless the record is a frame that is sent on one of the interfaces.
  std::string packet(const TraceRecord& record) const;

 private:
  enum class Link : uint16_t { Ethernet = 1, User0 = 147, Ieee802154 = 195, Usb = 220, Can = 227, Bluetooth = 256 };
  struct Interface {
    std::string name;  // "node.can0 tester.can0"
    Link link;
    std::vector<Endpoint> endpoints;
    bool bridge;  // what arrives is captured too
  };
  static Link link_of(const std::string& protocol, const std::vector<Endpoint>& endpoints);

  std::vector<Interface> interfaces_;
};

// The capture of a whole trace.
std::string packet_capture(const Scenario& scenario, const TraceRecords& records);

}  // namespace costar
