#include <stdexcept>

#include "costar/qemu/guest_cpu.hpp"

namespace costar::qemu {

std::unique_ptr<Cpu> make_guest_cpu(std::string name, Spec, std::vector<DeviceSpec>, std::optional<std::string>,
                                    Outside&) {
  throw std::runtime_error("machine '" + name + "': costar runs machines that QEMU emulates on Linux only");
}

}  // namespace costar::qemu
