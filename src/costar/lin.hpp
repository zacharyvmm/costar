#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "costar/models.hpp"
#include "costar/time.hpp"
#include "costar/wires.hpp"

namespace costar {

// What a scenario says about one of a LIN bus's frames.
struct LinFrame {
  uint8_t id = 0;                       // 0 to 0x3F
  std::optional<uint8_t> length = {};   // its data bytes; none: it ends when the bus falls silent
  std::optional<bool> classic = {};     // its checksum; none: as the bus's
  std::optional<Frame> response = {};   // costar answers its header with this
  std::optional<Time> period = {};      // costar sends its header this often, from `first` on
  Time first = 0;
};

// [[lin]]: a LIN bus between UARTs (a Wire with an echo), and costar's node on
// it, a passive machine with the channels
//   bus      on the wire
//   send     delivering [id] here sends the header, as the commander;
//            [id, data...] sends the whole frame
//   respond  delivering [id, data...] here sets what the node answers the id's
//            header with; [id] alone: nothing any more
// The node checks every frame that crosses the bus, and records it as `lin`.
struct LinSpec {
  uint32_t machine = 0;
  uint64_t bits_per_second = 19'200;
  bool classic = false;  // checksums without the identifier, as LIN 1.x has them
  std::vector<LinFrame> frames = {};
};

// The identifier with its parity bits.
uint8_t lin_protected_id(uint8_t id);
// The checksum of a frame; enhanced ones cover the protected identifier.
uint8_t lin_checksum(uint8_t id, const Frame& data, bool classic);

std::unique_ptr<Model> make_lin_node(LinSpec spec);
// The devices of its machine.
std::vector<DeviceSpec> lin_devices();

}  // namespace costar
