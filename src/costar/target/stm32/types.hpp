#pragma once

#include <memory>

#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

// The peripherals nothing else in the chip needs to know the class of.  Each
// file says what its board parameters, interrupts and devices are.
std::unique_ptr<Peripheral> make_rcc_f4(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_pwr_f4(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_flash_f4(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_syscfg_f4(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_exti_f4(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_exti_v2(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_dma_v1(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_dmamux(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rcc_f7(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_f746_fmc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_f746_sdram_window(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_f746_ltdc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_f746_dma2d(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_f746_dcmi(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_f746_spdifrx(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rcc_h7(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_pwr_f7(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_pwr_h7(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_flash_f7(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_flash_h7(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_syscfg_f7(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_syscfg_h7(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_mdma(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_lptim(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_crc_v2(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_ipcc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_hsem(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_usart(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_spi(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_spi_v2(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_spi_v3(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_i2c(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_usart_v2(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_i2c_v2(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_adc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_comp(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_adc_common(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_dac(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_iwdg(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_wwdg(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rtc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rtc_v3(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_tamp(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_can(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_fdcan(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_fdcan_ccu(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_crs(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_cryp(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rng(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_crc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_fmc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_dbgmcu(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_device_info(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sdio(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_otg(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_usb_fs(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_sdmmc_v2(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_eth(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_eth_v2(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_quadspi(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_quadspi_window(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_not_modelled(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rcc_f1(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rcc_l4(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rcc_g0(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rcc_l0(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_pwr_v1(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_pwr_l4(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_gpio_f1(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_afio(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_syscfg_v2(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_flash_f1(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_flash_l4(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_flash_l0(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_adc_v3(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_adc_common_v3(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rtc_f1(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_bkp(Chip& chip, const PeripheralSpec& spec);

}  // namespace costar::target::stm32
