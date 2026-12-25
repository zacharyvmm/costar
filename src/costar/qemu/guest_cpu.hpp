#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "costar/cpu.hpp"
#include "costar/qemu/spec.hpp"

namespace costar::qemu {

// A machine's CPU that QEMU emulates: a Board, driven ahead of the world to
// its horizons.  `name` is the machine's, for messages and MAC addresses.
// Each of `devices` is one of the spec's attachments.  Lines that `console`, a
// serial one, prints are logged.
//
// A guest that powers itself off is recorded as `stop`, and one that panics as
// `panic`; either is Exited then.  One that resets is recorded as `reset` and
// boots again.  Drives and the levels the world drives on inputs outlive the
// power.  When QEMU can't go on, that is the CPU's failure().
//
// Throws where costar can't run QEMU machines: they need Linux.
std::unique_ptr<Cpu> make_guest_cpu(std::string name, Spec spec, std::vector<DeviceSpec> devices,
                                    std::optional<std::string> console, Outside& machine);

}  // namespace costar::qemu
