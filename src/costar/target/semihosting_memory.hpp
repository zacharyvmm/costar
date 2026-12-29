#pragma once

#include <cstdint>

#include "costar/target/bus.hpp"

namespace costar::target {

// Whether a semihosting call may read and write all the memory it is about to,
// or has to be held for another core (Bus::held()).  Asked before anything is
// done, as the call is made again if not.  True on a chip with one core.
bool claim_for_semihosting(Bus& bus, uint32_t operation, uint32_t argument);

}  // namespace costar::target
