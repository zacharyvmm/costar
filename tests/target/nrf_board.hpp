#pragma once

#include <algorithm>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "stm32_board.hpp"

namespace costar::target {

// An nRF52840 DK, driven by a test.
struct NrfBoard : TestBoard {
  static constexpr uint32_t kRam = 0x2000'1000;

  explicit NrfBoard(const Change& change = {}) : TestBoard("nrf52840dk", change) {}
  void task(const std::string& name) { write(name, 1); }
  bool happened(const std::string& event) { return read(event) != 0; }
  void store(uint32_t address, std::span<const uint8_t> bytes) {
    for (const uint8_t byte : bytes) write(address++, byte, 1);
  }
  std::vector<uint8_t> load(uint32_t address, size_t size) {
    std::vector<uint8_t> bytes(size);
    for (uint8_t& byte : bytes) byte = static_cast<uint8_t>(read(address++, 1));
    return bytes;
  }
};

// Bytes in hexadecimal, with spaces between any of them.
inline std::vector<uint8_t> from_hex(std::string_view text) {
  std::vector<uint8_t> bytes;
  for (size_t i = 0; i + 1 < text.size(); i += 2) {
    while (text[i] == ' ') ++i;
    bytes.push_back(static_cast<uint8_t>(std::stoul(std::string(text.substr(i, 2)), nullptr, 16)));
  }
  return bytes;
}

}  // namespace costar::target
