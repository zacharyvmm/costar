#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/peripheral.hpp"

namespace costar::target::riscv {

// A peripheral whose registers are 32 bits wide and accessed whole by default.
class WordPeripheral : public Peripheral {
 public:
  using Peripheral::Peripheral;

  uint32_t read(uint32_t offset, unsigned width) final;
  void write(uint32_t offset, uint32_t value, unsigned width) override;
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const final;
  std::optional<Steady> steady(uint32_t offset, unsigned width) const final;

 protected:
  virtual uint32_t read_word(uint32_t offset) { return value(offset).value_or(0); }
  virtual void write_word(uint32_t offset, uint32_t value) = 0;
  // What the register at `offset` holds, without side effects; nullopt if
  // there is none.
  virtual std::optional<uint32_t> value(uint32_t offset) const = 0;
  // Until when read_word() returns the same, for steady().
  virtual std::optional<Time> steady_until(uint32_t offset) const { return (void)offset, std::nullopt; }

  void unsupported(const std::string& what) { chip_.unsupported(name() + ": " + what); }
};

// The whole periods of an `hz` clock from time 0 to `at`, and the first
// nanosecond by which `ticks` of them have passed (kNever if out of range).
uint64_t ticks_at(Time at, uint64_t hz);
Time time_of_tick(uint64_t ticks, uint64_t hz);

// Each file says what its registers, parameters and devices are.
std::unique_ptr<Peripheral> make_clint(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_plic(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_andes_plic(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_andes_plic_sw(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_andes_plmt(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_andes_pit(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_andes_wdt(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_andes_gpio(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_egis_aosmu(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_ns16550(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_litex_uart(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_litex_timer(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sifive_uart(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sifive_test(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sifive_prci(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sifive_gpio(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sifive_aon(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sifive_pwm(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sifive_spi(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_opencores_i2c(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_miv_coretimer(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_miv_coreuart(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_coregpio(Chip& chip, const PeripheralSpec& spec);

}  // namespace costar::target::riscv
