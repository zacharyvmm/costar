#pragma once

#include "costar/time.hpp"

namespace costar::target {

// DeviceSpec::quantum of an SPI controller.  A request and its answer cross a wire that
// takes no time within twice this, so before the master's data frame ends: 8 bits at
// 62.5 MHz take 128 ns, and no slave is that fast.
constexpr Time kSpiQuantum = 50;

}  // namespace costar::target
