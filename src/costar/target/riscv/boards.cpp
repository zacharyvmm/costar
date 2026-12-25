#include "costar/target/riscv/boards.hpp"

#include <numeric>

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

BoardSpec hifive1() {
  std::vector<unsigned> pin_irqs(32);
  std::iota(pin_irqs.begin(), pin_irqs.end(), 8);
  const auto pwm = [](const char* name, uint32_t base, unsigned first_irq, int64_t width) {
    return PeripheralSpec{.type = "sifive-pwm", .name = name, .base = base, .size = 0x1000,
                          .irqs = {first_irq, first_irq + 1, first_irq + 2, first_irq + 3},
                          .params = {{"compare_width", width}}};
  };
  return {
      .name = "hifive1",
      .core = {.type = "rv32imac", .hz = 14'400'000, .irq_lines = 53,
               .params = {{"pmp_regions", int64_t{8}}, {"time_csr", false}, {"mvendorid", int64_t{0x489}},
                          {"marchid", int64_t{0x8000'0002}}, {"mimpid", int64_t{0x2018'1004}}}},
      .memories = {{.name = "otp", .base = 0x0002'0000, .size = 0x2000, .writable = false},
                   {.name = "itim", .base = 0x0800'0000, .size = 0x2000},
                   // The first half of the largest flash fitted (revision A's).
                   {.name = "flash", .base = 0x2000'0000, .size = 8 << 20, .writable = false},
                   {.name = "dtim", .base = 0x8000'0000, .size = 0x4000}},
      .peripherals = {
          {.type = "riscv-clint", .name = "clint", .base = 0x0200'0000, .size = 0x1'0000,
           .params = {{"timebase_hz", int64_t{32'768}}}},
          {.type = "riscv-plic", .name = "plic", .base = 0x0C00'0000, .size = 0x400'0000, .params = {{"sources", int64_t{52}}}},
          {.type = "sifive-aon", .name = "aon", .base = 0x1000'0000, .size = 0x1000, .irqs = {1, 2}},
          {.type = "sifive-prci", .name = "prci", .base = 0x1000'8000, .size = 0x1000,
           .params = {{"peripherals", std::string("uart0 uart1 pwm0 pwm1 pwm2")}}},
          {.type = "sifive-gpio", .name = "gpio0", .base = 0x1001'2000, .size = 0x1000, .irqs = pin_irqs},
          {.type = "sifive-uart", .name = "uart0", .base = 0x1001'3000, .size = 0x1000, .irqs = {3}},
          {.type = "sifive-uart", .name = "uart1", .base = 0x1002'3000, .size = 0x1000, .irqs = {4}},
          pwm("pwm0", 0x1001'5000, 40, 8),
          pwm("pwm1", 0x1002'5000, 44, 16),
          pwm("pwm2", 0x1003'5000, 48, 16),
      }};
}

}  // namespace costar::target::riscv
