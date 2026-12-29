#include "costar/target/semihosting_memory.hpp"

#include <algorithm>

namespace costar::target {

namespace {

enum Operation : uint32_t {
  kOpen = 0x01, kWriteCharacter = 0x03, kWriteString = 0x04, kWrite = 0x05, kRead = 0x06, kIsError = 0x08,
  kCommandLine = 0x15, kHeapInfo = 0x16, kExitExtended = 0x20, kElapsed = 0x30,
};

// Up to the zero at its end.
bool claim_string(Bus& bus, uint32_t address) {
  for (;;) {
    const uint32_t size = Bus::kPageSize - address % Bus::kPageSize;
    if (!bus.claim(address, size, false)) return false;
    const uint8_t* const text = bus.fetch(address, size);
    if (text == nullptr || std::find(text, text + size, 0) != text + size) return true;
    address += size;
  }
}

}  // namespace

bool claim_for_semihosting(Bus& bus, uint32_t operation, uint32_t argument) {
  if (!bus.shared()) return true;
  const auto word = [&](uint32_t index) { return bus.peek(argument + 4 * index, 4).value_or(0); };
  switch (operation) {
    case kWriteCharacter: return bus.claim(argument, 1, false);
    case kWriteString: return claim_string(bus, argument);
    case kOpen: return bus.claim(argument, 12, false) && bus.claim(word(0), word(2), false);
    case kWrite: return bus.claim(argument, 12, false) && bus.claim(word(1), word(2), false);
    case kRead: return bus.claim(argument, 12, false);
    case kIsError: return bus.claim(argument, 4, false);
    case kExitExtended: return bus.claim(argument, 8, false);
    case kElapsed: return bus.claim(argument, 8, true);
    case kCommandLine: return bus.claim(argument, 8, true) && bus.claim(word(0), 1, true);
    case kHeapInfo: return bus.claim(argument, 4, false) && bus.claim(word(0), 16, true);
    default: return true;
  }
}

}  // namespace costar::target
