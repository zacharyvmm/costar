#include "costar/target/riscv/peripherals.hpp"

#include <format>

#include "costar/target/riscv/hart.hpp"
#include "costar/uint128.hpp"

namespace costar::target::riscv {

uint32_t WordPeripheral::read(uint32_t offset, unsigned width) {
  if (width == 4 && value(offset)) return read_word(offset);
  unsupported(std::format("a {}-byte read at offset 0x{:x}", width, offset));
  return 0;
}

void WordPeripheral::write(uint32_t offset, uint32_t value, unsigned width) {
  if (width == 4 && this->value(offset)) return write_word(offset, value);
  unsupported(std::format("a {}-byte write of 0x{:x} at offset 0x{:x}", width, value, offset));
}

std::optional<uint32_t> WordPeripheral::peek(uint32_t offset, unsigned width) const {
  const std::optional<uint32_t> word = value(offset & ~3u);
  if (!word) return std::nullopt;
  const uint32_t shifted = *word >> 8 * (offset & 3);
  return width == 4 ? shifted : shifted & ((1u << 8 * width) - 1);
}

std::optional<Steady> WordPeripheral::steady(uint32_t offset, unsigned width) const {
  if (width != 4) return std::nullopt;
  const std::optional<uint32_t> word = value(offset);
  const std::optional<Time> until = word ? steady_until(offset) : std::nullopt;
  if (!until) return std::nullopt;
  return Steady{*word, *until};
}

constexpr uint64_t kNsPerSecond = 1'000'000'000;

uint64_t ticks_at(Time at, uint64_t hz) { return static_cast<uint64_t>(u128{at} * hz / kNsPerSecond); }

Time time_of_tick(uint64_t ticks, uint64_t hz) {
  if (hz == 0) return kNever;
  const u128 at = (u128{ticks} * kNsPerSecond + hz - 1) / hz;
  return at >= kNever ? kNever : static_cast<Time>(at);
}

void add_types(Catalog& types) {
  // The name says the ISA; "rv32" takes it from parameter `isa`.
  for (const char* isa : {"rv32", "rv32i", "rv32im", "rv32imc", "rv32ima", "rv32imac", "rv32imafc", "rv32imafdc", "rv32gc",
                          "rv32e", "rv32ec", "rv32emc", "rv32imac_zba_zbb_zbs", "rv32imafdc_zba_zbb_zbc_zbs_zcb"}) {
    types.cores[isa] = [isa](Chip& chip, Bus& bus, const CoreSpec& spec) {
      return std::make_unique<Hart>(chip, bus, spec, isa);
    };
  }
  types.peripherals["riscv-clint"] = make_clint;
  types.peripherals["riscv-plic"] = make_plic;
  types.peripherals["andes-nceplic100"] = make_andes_plic;
  types.peripherals["andes-plic-sw"] = make_andes_plic_sw;
  types.peripherals["andes-plmt100"] = make_andes_plmt;
  types.peripherals["andes-atcpit100"] = make_andes_pit;
  types.peripherals["andes-atcwdt200"] = make_andes_wdt;
  types.peripherals["andes-atcgpio100"] = make_andes_gpio;
  types.peripherals["egis-et171-aosmu"] = make_egis_aosmu;
  types.peripherals["riscv-clic"] = make_clic;
  types.peripherals["ns16550"] = make_ns16550;
  types.peripherals["litex-uart"] = make_litex_uart;
  types.peripherals["litex-timer"] = make_litex_timer;
  types.peripherals["sifive-uart"] = make_sifive_uart;
  types.peripherals["sifive-test"] = make_sifive_test;
  types.peripherals["sifive-prci"] = make_sifive_prci;
  types.peripherals["sifive-gpio"] = make_sifive_gpio;
  types.peripherals["sifive-aon"] = make_sifive_aon;
  types.peripherals["sifive-pwm"] = make_sifive_pwm;
  types.peripherals["sifive-spi"] = make_sifive_spi;
  types.peripherals["opencores-i2c"] = make_opencores_i2c;
  types.peripherals["miv-coretimer"] = make_miv_coretimer;
  types.peripherals["miv-coreuart"] = make_miv_coreuart;
  types.peripherals["coregpio"] = make_coregpio;
}

}  // namespace costar::target::riscv
