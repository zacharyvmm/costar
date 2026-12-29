#pragma once

#include <string>
#include <vector>

#include "costar/scenario.hpp"
#include "costar/world.hpp"

namespace costar {

// One thing that a run depends on.
struct FingerprintPart {
  std::string difference;  // what to say if another's is not the same: "it has other wires"
  std::string digest;
};

// What a run of `scenario` does depends on, besides costar itself: with the same,
// what happens after a point is the same.  `world` is one that build_world() made
// of it, and has the firmware as it was loaded, whatever its files hold by now.
//
// For each machine: its board (the core, memories, peripherals and stubs with all
// their parameters, the SVD file's registers, what happens to unmodelled ones), its
// devices, its firmware (bytes, entry and symbols), and its hooks, those of
// [[expect.call]] and log_calls too.  Then the wires, models with the files of their
// parts, plants, inputs, and the quantum.
//
// Not in it, as they change nothing of what happens: names of machines, boards and
// files; how the firmware is executed (translate); when the run ends, and what is
// expected, captured or measured of it.  Nor is the debug information of the
// firmware's ELF files, which hooks only read when they need a type.
std::vector<FingerprintPart> fingerprint(const Scenario& scenario, World& world);

}  // namespace costar
