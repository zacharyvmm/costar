#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "costar/devices.hpp"
#include "costar_i2c.h"

namespace costar::target {

// An 8-register part at address 0x50 whose bus is held between requests.
struct I2cPart {
  std::array<uint8_t, 8> memory{1, 2, 3, 4, 5, 6, 7, 8};
  size_t at = 0;
  bool addressing = false;
  std::vector<std::string> log;

  std::vector<Frame> operator()(const Frame& request) {
    Frame reply{request[0], request[1], request[2], COSTAR_I2C_ACK};
    if ((request[1] & 0x7F) != 0x50) {
      reply[3] = COSTAR_I2C_NACK_ADDRESS;
      return {reply};
    }
    for (size_t i = 3; i < request.size();) {
      const uint8_t flags = request[i];
      const size_t length = static_cast<size_t>(request[i + 1]) << 8 | request[i + 2];
      i += 3;
      if ((flags & COSTAR_I2C_MSG_RESTART) != 0) log.push_back((flags & COSTAR_I2C_MSG_READ) != 0 ? "start r" : "start w"), addressing = true;
      for (size_t n = 0; n < length; ++n) {
        if ((flags & COSTAR_I2C_MSG_READ) != 0) {
          reply.push_back(memory[at++ % 8]);
        } else {
          const uint8_t byte = request[i++];
          if (std::exchange(addressing, false)) at = byte; else memory[at++ % 8] = byte;
        }
      }
      if ((flags & COSTAR_I2C_MSG_STOP) != 0) log.push_back("stop");
    }
    return {reply};
  }
};

}  // namespace costar::target
