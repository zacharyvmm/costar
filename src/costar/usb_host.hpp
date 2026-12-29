#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "costar/devices.hpp"
#include "costar/models.hpp"

namespace costar {

// [[usb]]: a cable from a board's device controller to costar's host, a passive
// machine that does what a computer does when a device is plugged in: it resets it,
// reads its descriptors, configures it, and has drivers for some classes.  Its
// devices:
//
//   usb        the cable (usb_packets.hpp)
//   tty        CDC ACM: bytes as on a UART, both ways
//   hid        what HID interfaces report; delivering a report here sends it to
//              the device
//   disk       mass storage: delivering a request here has a SCSI command done:
//                the length of the data to read (4 bytes, little-endian),
//                the length of the command, the command, the data to write
//              and sends its result back:
//                the status (0: good), the sense key, ASC and ASCQ, the data
//   transfers  transfers of the test's own.  Delivering
//                a tag, 0, the 8 bytes of a setup packet, the data to write
//                a tag, 1, an IN endpoint, the length (4 bytes, little-endian)
//                a tag, 1, an OUT endpoint, the data
//              sends the tag, a status (UsbStatus) and the data back
//   port       registers.  To be set: 0 the cable is plugged in, 1 the bus is
//              suspended (once the device is configured), 5 the terminal's DTR (bit 0) and RTS (bit 1), 6 its bit
//              rate.  To be read: 2 the state (UsbState), 3 the device's address,
//              4 its vendor and product, 7 the disk's blocks, 8 their size
//
// Every transfer is a `usb` record:
//   "<address> control <setup> <status> <data>", "<address> bulk <endpoint> <status> <data>",
//   "<address> interrupt <endpoint> <status> <data>", in hexadecimal
// and so is what happens to the port: "port attached", "port configured 2fe3:0001 ...".
struct UsbHostSpec {
  uint32_t machine = 0;
  bool attached = true;  // the cable is plugged in from the start
};

enum class UsbStatus : uint8_t { Ok = 0, Stall = 1, NoAnswer = 2, NoDevice = 3 };
enum class UsbState : uint8_t { None = 0, Attached = 1, Default = 2, Addressed = 3, Configured = 4, Suspended = 5, Failed = 6 };

const char* name_of(UsbStatus status);

std::unique_ptr<Model> make_usb_host(UsbHostSpec spec);
// The devices of its machine.
std::vector<DeviceSpec> usb_host_devices();

}  // namespace costar
