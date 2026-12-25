// Semihosting: BKPT 0xAB asks the debugger for the operation in r0, with the
// arguments r1 points to; the result goes to r0.  The console, the clock and
// ending are here; files of the host are not.

#include <algorithm>
#include <format>
#include <string_view>

#include "costar/target/arm/cortex_m.hpp"

namespace costar::target::arm {

namespace {

enum Operation : uint32_t {
  kOpen = 0x01, kClose = 0x02, kWriteCharacter = 0x03, kWriteString = 0x04, kWrite = 0x05, kRead = 0x06,
  kReadCharacter = 0x07, kIsError = 0x08, kIsTerminal = 0x09, kSeek = 0x0A, kFileLength = 0x0C, kClock = 0x10,
  kTime = 0x11, kErrorNumber = 0x13, kCommandLine = 0x15, kHeapInfo = 0x16, kExit = 0x18, kExitExtended = 0x20,
  kElapsed = 0x30, kTickFrequency = 0x31,
};
constexpr uint32_t kFailed = 0xFFFF'FFFF;
constexpr uint32_t kApplicationExit = 0x20026;
constexpr uint32_t kConsoleHandle = 1;

}  // namespace

void CortexM::semihosting_call() {
  const uint32_t operation = s.r[0], argument = s.r[1];
  const auto word = [&](uint32_t index) { return bus_.peek(argument + 4 * index, 4).value_or(0); };
  const auto reply = [&](uint32_t value) { s.r[0] = value; };

  switch (operation) {
    case kWriteCharacter:
      console(static_cast<char>(bus_.peek(argument, 1).value_or(0)));
      return;
    case kWriteString:
      for (uint32_t address = argument;; ++address) {
        const uint32_t character = bus_.peek(address, 1).value_or(0);
        if (character == 0) return;
        console(static_cast<char>(character));
      }
    case kOpen: {
      std::string name;
      const uint32_t length = std::min(word(2), 256u);
      for (uint32_t n = 0; n < length; ++n) name += static_cast<char>(bus_.peek(word(0) + n, 1).value_or(0));
      if (name == ":tt") return reply(kConsoleHandle);
      chip_.unsupported(std::format("semihosting: opening \"{}\": only the console, \":tt\", is there", name));
      return reply(kFailed);
    }
    case kClose: return reply(0);
    case kWrite:
      for (uint32_t n = 0; n < word(2); ++n) {
        const auto character = bus_.peek(word(1) + n, 1);
        if (!character) return reply(word(2) - n);
        console(static_cast<char>(*character));
      }
      return reply(0);
    case kRead: return reply(word(2));  // nothing read: the end of the input
    case kReadCharacter: return reply(kFailed);
    case kIsError: return reply(static_cast<int32_t>(word(0)) < 0 ? 1 : 0);
    case kIsTerminal: return reply(1);
    case kSeek:
    case kErrorNumber:
    case kFileLength: return reply(0);
    case kClock: return reply(static_cast<uint32_t>(chip_.now() / 10'000'000));  // centiseconds
    case kTime: return reply(static_cast<uint32_t>(chip_.now() / 1'000'000'000));  // since reset: there is no date
    case kElapsed: {
      const auto now = static_cast<uint64_t>(chip_.now());
      const bool stored = bus_.write(argument, 4, static_cast<uint32_t>(now)) &&
                          bus_.write(argument + 4, 4, static_cast<uint32_t>(now >> 32));
      return reply(stored ? 0 : kFailed);
    }
    case kTickFrequency: return reply(1'000'000'000);
    case kCommandLine: {
      const bool stored = word(1) >= 1 && bus_.write(word(0), 1, 0) && bus_.write(argument + 4, 4, 0);
      return reply(stored ? 0 : kFailed);
    }
    case kHeapInfo: {
      const uint32_t block = word(0);
      for (uint32_t n = 0; n < 4; ++n) bus_.write(block + 4 * n, 4, 0);  // the program's own idea stands
      return;
    }
    case kExit:
    case kExitExtended: {
      const bool with_status = operation == kExitExtended;
      const uint32_t reason = with_status ? word(0) : argument;
      const uint32_t status = with_status ? word(1) : 0;
      flush_console();
      chip_.stop(reason == kApplicationExit ? static_cast<int>(status) : 1);
      request_stop();
      return;
    }
    default:
      chip_.unsupported(std::format("semihosting operation 0x{:x} isn't there", operation));
      reply(kFailed);
  }
}

// Text is passed on by the line.
void CortexM::console(char character) {
  console_ += character;
  if (character == '\n' || console_.size() >= 1024) flush_console();
}

void CortexM::flush_console() {
  if (console_.empty()) return;
  chip_.log(console_);
  console_.clear();
}

}  // namespace costar::target::arm
