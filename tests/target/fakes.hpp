#pragma once

#include <format>
#include <string>
#include <vector>

#include "costar/target/system.hpp"

namespace costar::target {

// Keeps what a system did, one line each: "<ns> <what>".
struct Recorder : Outside {
  std::vector<std::string> events;

  void send(Time at, std::string_view device, Frame frame) override {
    std::string text = std::format("{} {} tx", at, device);
    for (const uint8_t byte : frame) text += std::format(" {:02x}", byte);
    events.push_back(std::move(text));
  }
  void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) override {
    events.push_back(std::format("{} {}[{}]={}", at, device, reg, value));
  }
  void trace(Time at, std::string_view label, uint32_t value, std::string text) override {
    events.push_back(std::format("{} {}={} {}", at, label, value, text));
  }
  void log(Time at, std::string_view text) override { events.push_back(std::format("{} log {}", at, text)); }
};

}  // namespace costar::target
