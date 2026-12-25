#include "costar/target/riscv/boards.hpp"

#include "costar/target/riscv/interrupts.hpp"

namespace costar::target::riscv {

BoardSpec qemu_virt(const VirtOptions& options) {
  return {
      .name = "qemu-virt-riscv32",
      .core = {.type = "rv32", .hz = options.hz, .irq_lines = 96, .params = {{"isa", options.isa}, {"misaligned", true}}},
      .memories = {{.name = "ram", .base = 0x8000'0000, .size = options.ram_size}},
      .peripherals = {
          {.type = "sifive-test", .name = "test", .base = 0x0010'0000, .size = 0x1000},
          {.type = "riscv-clint", .name = "clint", .base = 0x0200'0000, .size = 0x1'0000},
          {.type = "riscv-plic", .name = "plic", .base = 0x0C00'0000, .size = 0x60'0000,
           .params = {{"sources", int64_t{95}}, {"contexts", int64_t{2}}}},
          {.type = "ns16550", .name = "uart0", .base = 0x1000'0000, .size = 0x100, .irqs = {10},
           .params = {{"clock_hz", int64_t{3'686'400}}}},
      }};
}

}  // namespace costar::target::riscv
