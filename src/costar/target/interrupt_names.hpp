#pragma once

#include <cstdint>
#include <string>

#include "costar/target/board.hpp"

namespace costar::target {

// The peripherals of `board` that raise interrupt line `line`, "/" between them;
// empty: none does.
std::string line_name(const BoardSpec& board, unsigned line);

// What people call an exception of a core, by its number as an
// ExceptionObserver is told it: "SysTick", "usart2", "timer interrupt".
std::string exception_name(const BoardSpec& board, uint32_t number);

}  // namespace costar::target
