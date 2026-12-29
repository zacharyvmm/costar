#include "costar/target/interrupt_names.hpp"

#include <algorithm>
#include <array>
#include <format>

#include "costar/target/core.hpp"

namespace costar::target {

std::string line_name(const BoardSpec& board, unsigned line) {
  std::string name;
  for (const PeripheralSpec& peripheral : board.peripherals) {
    if (std::ranges::find(peripheral.irqs, line) != peripheral.irqs.end()) name += (name.empty() ? "" : "/") + peripheral.name;
  }
  return name;
}

std::string exception_name(const BoardSpec& board, uint32_t number) {
  if (!board.core.type.starts_with("rv")) {
    constexpr std::array<const char*, 16> kNames = {"thread",     "reset",      "NMI", "HardFault", "MemManage", "BusFault",
                                                    "UsageFault", "SecureFault", "",    "",          "",          "SVCall",
                                                    "DebugMonitor", "",          "PendSV", "SysTick"};
    if (number < kNames.size()) return kNames[number];
    const unsigned line = number - static_cast<unsigned>(kNames.size());
    const std::string name = line_name(board, line);
    return name.empty() ? std::format("interrupt {}", line) : name;
  }
  const uint32_t cause = number & ~ExceptionObserver::kRiscvInterrupt;
  if ((number & ExceptionObserver::kRiscvInterrupt) != 0) {
    switch (cause) {
      case 3: return "software interrupt";
      case 7: return "timer interrupt";
      case 11: return "external interrupt";
      default: break;
    }
    const std::string name = cause < 16 ? "" : line_name(board, cause - 16);  // a hart without an interrupt controller
    return name.empty() ? std::format("interrupt {}", cause) : name;
  }
  switch (cause) {
    case 0: return "misaligned instruction address";
    case 1: return "instruction access fault";
    case 2: return "illegal instruction";
    case 3: return "breakpoint";
    case 4: return "misaligned load";
    case 5: return "load access fault";
    case 6: return "misaligned store";
    case 7: return "store access fault";
    case 8: case 11: return "ecall";
    default: return std::format("exception {}", cause);
  }
}

}  // namespace costar::target
