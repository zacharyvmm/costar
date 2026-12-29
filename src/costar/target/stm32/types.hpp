#pragma once

#include <memory>

#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

// The peripherals nothing else in the chip needs to know the class of.  Each
// file says what its board parameters, interrupts and devices are.
std::unique_ptr<Peripheral> make_usart(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_spi(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_i2c(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_adc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_adc_common(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_dac(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_iwdg(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_wwdg(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rtc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_can(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rng(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_crc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_dbgmcu(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_device_info(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sdio(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_otg(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_eth(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_not_modelled(Chip& chip, const PeripheralSpec& spec);

}  // namespace costar::target::stm32
