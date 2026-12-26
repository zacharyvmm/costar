#pragma once

#include <deque>
#include <format>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/gdb.hpp"

// GDB's side of the protocol, for tests without one.
namespace costar::target {

// A debugger that sends its packets one by one, without waiting, and hangs up.
struct Script final : GdbSession::Line {
  explicit Script(std::vector<std::string> packets) : packets(packets.begin(), packets.end()) {}
  std::deque<std::string> packets;
  std::string output;

  void write(std::string_view bytes) override { output += bytes; }
  std::optional<std::string> read(bool wait) override {
    if (!wait) return "";
    if (packets.empty()) return std::nullopt;
    const std::string packet = packets.front();
    packets.pop_front();
    uint8_t sum = 0;
    for (const char c : packet) sum = static_cast<uint8_t>(sum + static_cast<uint8_t>(c));
    return std::format("${}#{:02x}", packet, sum);
  }
};

// The answers to `packets`.
inline std::vector<std::string> talk(DebugTarget& target, std::vector<std::string> packets) {
  Script script(std::move(packets));
  GdbSession(target, script).serve();
  std::vector<std::string> answers;
  for (size_t at = 0; (at = script.output.find('$', at)) != std::string::npos;) {
    const size_t end = script.output.find('#', at);
    answers.push_back(script.output.substr(at + 1, end - at - 1));
    at = end;
  }
  return answers;
}

inline std::string hex(std::string_view text) {
  std::string result;
  for (const char c : text) result += std::format("{:02x}", static_cast<uint8_t>(c));
  return result;
}

}  // namespace costar::target
