#pragma once

#include <cstdint>

#include "costar/target/board.hpp"

namespace costar::target::riscv {

struct VirtOptions {
  std::string isa = "rv32imafdc_zicsr_zifencei_zicntr_zba_zbb_zbc_zbs_zcb";
  // The real machine has no speed; `-icount shift=3` gives it this one.
  uint64_t hz = 125'000'000;
  uint32_t ram_size = 16 << 20;
};

// boards/qemu_virt_riscv32.toml with another ISA, clock or size: for test suites,
// which bring their own.
BoardSpec qemu_virt(const VirtOptions& options = {});

}  // namespace costar::target::riscv
