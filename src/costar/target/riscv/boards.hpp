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

// QEMU's `virt` machine for riscv32 with one hart, without its flash, PCI and
// virtio devices.
BoardSpec qemu_virt(const VirtOptions& options = {});

// SiFive's HiFive1 with an FE310-G002, flash at 0x2000'0000.  I2C and SPI are
// missing: using them is a bus fault.
BoardSpec hifive1();

}  // namespace costar::target::riscv
