#include "costar/target/riscv/semihosting.hpp"

#include <algorithm>
#include <format>
#include <span>

namespace costar::target::riscv {

namespace {

enum Operation : uint32_t {
  kOpen = 0x01, kClose = 0x02, kWriteChar = 0x03, kWriteText = 0x04, kWrite = 0x05, kRead = 0x06,
  kIsError = 0x08, kIsTerminal = 0x09, kSeek = 0x0A, kFileLength = 0x0C, kClock = 0x10, kTime = 0x11,
  kErrno = 0x13, kCommandLine = 0x15, kHeapInfo = 0x16, kExit = 0x18, kExitExtended = 0x20,
  kElapsed = 0x30, kTickFrequency = 0x31,
};
constexpr uint32_t kFailed = ~0u;
constexpr uint32_t kApplicationExit = 0x20026;
constexpr uint32_t kNsPerSecond = 1'000'000'000;

}  // namespace

uint32_t Semihosting::call(uint32_t operation, uint32_t parameter) {
  switch (operation) {
    case kOpen: return open(parameter);
    case kClose: return 0;
    case kWriteChar: print(text(parameter, 1)); return 0;
    case kWriteText: print(text(parameter)); return 0;
    case kWrite: print(text(argument(parameter, 1), argument(parameter, 2))); return 0;
    case kRead: return argument(parameter, 2);  // the console has no input: none of it was read
    case kIsError: return static_cast<int32_t>(argument(parameter, 0)) < 0;
    case kIsTerminal: return 1;
    case kSeek: return kFailed;
    case kFileLength: return 0;
    case kClock: return static_cast<uint32_t>(chip_.now() / (kNsPerSecond / 100));
    case kTime: return static_cast<uint32_t>(chip_.now() / kNsPerSecond);
    case kErrno: return errno_;
    case kCommandLine: {
      const uint8_t end = 0;
      const uint32_t buffer = argument(parameter, 0), size = argument(parameter, 1);
      if (size == 0 || !bus_.write_block(buffer, {&end, 1})) return kFailed;
      bus_.write(parameter + 4, 4, 0);
      return 0;
    }
    case kHeapInfo: {  // zeros: use the linker's idea of heap and stack
      const uint32_t block = argument(parameter, 0);
      for (uint32_t offset = 0; offset < 16; offset += 4) bus_.write(block + offset, 4, 0);
      return 0;
    }
    case kExit: exit(parameter == kApplicationExit ? 0 : 1); return 0;
    case kExitExtended: {
      const bool ended = argument(parameter, 0) == kApplicationExit;
      exit(ended ? static_cast<int32_t>(argument(parameter, 1)) : 1);
      return 0;
    }
    case kElapsed: {
      const uint64_t ticks = chip_.now();
      bus_.write(parameter, 4, static_cast<uint32_t>(ticks));
      bus_.write(parameter + 4, 4, static_cast<uint32_t>(ticks >> 32));
      return 0;
    }
    case kTickFrequency: return kNsPerSecond;
    default: chip_.unsupported(std::format("semihosting operation 0x{:02x}", operation)); return kFailed;
  }
}

uint32_t Semihosting::open(uint32_t block) {
  constexpr std::string_view kConsole = ":tt", kFeatures = ":semihosting-features";
  constexpr uint32_t kNoSuchFile = 2;
  const std::string name = text(argument(block, 0), argument(block, 2));
  const uint32_t mode = argument(block, 1);
  if (name == kConsole) return 1 + std::min(mode / 4, 2u);  // input, output, errors
  if (name != kFeatures) chip_.unsupported(std::format("semihosting: opening the host's file \"{}\"", name));
  errno_ = kNoSuchFile;
  return kFailed;
}

void Semihosting::exit(int status) {
  if (!line_.empty()) print("\n");
  chip_.stop(status);
}

// One log entry per line, however few characters come at a time.
void Semihosting::print(std::string_view text) {
  constexpr size_t kLongestLine = 1024;
  for (const char character : text) {
    if (character != '\n') line_ += character;
    if (character == '\n' || line_.size() == kLongestLine) {
      chip_.log(line_ + '\n');
      line_.clear();
    }
  }
}

uint32_t Semihosting::argument(uint32_t block, unsigned index) const {
  return bus_.peek(block + 4 * index, 4).value_or(0);
}

std::string Semihosting::text(uint32_t address, uint32_t size) const {
  constexpr uint32_t kMost = 1 << 20;
  std::string result(std::min(size, kMost), '\0');
  if (bus_.read_block(address, {reinterpret_cast<uint8_t*>(result.data()), result.size()})) return result;
  chip_.unsupported(std::format("semihosting: {} bytes at 0x{:08x} are not in memory", size, address));
  return {};
}

std::string Semihosting::text(uint32_t address) const {
  std::string result;
  for (uint8_t byte; bus_.read_block(address, {&byte, 1}) && byte != 0; ++address) result += static_cast<char>(byte);
  return result;
}

}  // namespace costar::target::riscv
