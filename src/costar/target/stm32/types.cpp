#include "costar/target/stm32/types.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/tim.hpp"

namespace costar::target::stm32 {

namespace {

template <class T>
std::unique_ptr<Peripheral> make(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<T>(chip, spec);
}

using Keys = std::vector<std::string_view>;

// A misspelt key in a board file must not go unnoticed: a type names the
// parameters it takes.  "reset_*" allows any key that begins so.
PeripheralFactory with_keys(PeripheralFactory factory, Keys keys) {
  return [factory = std::move(factory), keys = std::move(keys)](Chip& chip, const PeripheralSpec& spec) {
    for (const auto& [name, value] : spec.params) {
      const bool known = std::ranges::any_of(keys, [&](std::string_view key) {
        return key.ends_with('*') ? name.starts_with(key.substr(0, key.size() - 1)) : name == key;
      });
      if (!known) throw std::invalid_argument(std::format("{}: {} has no parameter '{}'", spec.name, spec.type, name));
    }
    return factory(chip, spec);
  };
}

}  // namespace

void add_types(PeripheralTypes& types) {
  const auto add = [&](const char* type, PeripheralFactory factory, Keys keys = {}) {
    keys.insert(keys.end(), {"clock", "reset", "trace_registers", "out_of_reach", "second_port"});  // Model's own
    types[type] = with_keys(std::move(factory), std::move(keys));
  };
  add("stm32-rcc", make_rcc_f4, {"hse_hz", "lse_hz", "lsi_hz", "lse_startup_us", "ahb3", "plli2s", "pllsai", "dckcfgr", "ck48_mux",
                               "vco_max_mhz", "max_hclk_mhz", "mhz_per_wait_state", "reset_*"});
  add("stm32-rcc-f7", make_rcc_f7, {"hse_hz", "lse_hz", "lsi_hz", "lse_startup_us", "ahb3", "plli2s", "pllsai", "vco_max_mhz",
                                   "max_hclk_mhz", "mhz_per_wait_state", "reset_*"});
  add("stm32-rcc-h7", make_rcc_h7, {"hse_hz", "lse_hz", "lsi_hz", "lse_startup_us", "max_cpu_mhz"});
  add("stm32-pwr-f7", make_pwr_f7);
  add("stm32-pwr-h7", make_pwr_h7);
  add("stm32-flash-f7", make_flash_f7, {"size_kb", "base", "program_us", "erase_percent", "reset_OPTCR"});
  add("stm32-flash-h7", make_flash_h7, {"size_kb", "base", "erase_percent"});
  add("stm32-f746-fmc", make_f746_fmc, {"sdram_array"});
  add("stm32-f746-sdram-window", make_f746_sdram_window);
  add("stm32-f746-ltdc", make_f746_ltdc, {"hse_hz"});
  add("stm32-f746-dma2d", make_f746_dma2d);
  add("stm32-f746-dcmi", make_f746_dcmi);
  add("stm32-f746-spdifrx", make_f746_spdifrx);
  add("stm32-syscfg-f7", make_syscfg_f7, {"cbr"});
  add("stm32-syscfg-h7", make_syscfg_h7);
  add("stm32-pwr", make_pwr_f4, {"over_drive", "reset_CR"});
  add("stm32-flash", make_flash_f4, {"size_kb", "base", "program_us", "erase_percent", "reset_OPTCR"});
  add("stm32-flash-array", make<FlashArray>);
  add("stm32-gpio", make<Gpio>, {"pulled_up", "jumpers", "brr", "ascr", "reset_MODER", "reset_OSPEEDR", "reset_PUPDR"});
  add("stm32-syscfg", make_syscfg_f4, {"fm_plus"});
  add("stm32-exti", make_exti_f4);
  add("stm32-exti-v2", make_exti_v2, {"layout", "lines", "edges1", "edges2", "edges3", "reset_*"});
  add("stm32-dma", make<Dma>, {"memory_to_memory", "stream0", "stream1", "stream2", "stream3", "stream4", "stream5", "stream6",
                               "stream7"});
  add("stm32-dma-v1", make_dma_v1, {"channels", "channel1", "channel2", "channel3", "channel4", "channel5", "channel6",
                                     "channel7", "channel8"});
  add("stm32-mdma", make_mdma, {"requests"});
  add("stm32-dmamux", make_dmamux, {"outputs", "requests", "generators", "signals"});
  add("stm32-timer", make<Timer>, {"channels", "bits", "advanced", "triggers", "remap", "layout", "clock_inputs", "clock_input_bit"});
  add("stm32-usart", make_usart, {"loopback", "line_errors"});
  add("stm32-spi", make_spi, {"cs", "loopback", "slave_hz"});
  add("stm32-spi-v2", make_spi_v2, {"cs", "loopback", "slave_hz"});
  add("stm32-spi-v3", make_spi_v3, {"cs", "loopback", "slave_hz", "fifo_bytes"});
  add("stm32-i2c", make_i2c, {"fltr", "slave_hz", "nack_others"});
  add("stm32-usart-v2", make_usart_v2, {"fifo", "prescaler", "lpuart", "loopback", "line_errors", "allow_brr_while_enabled"});
  add("stm32-i2c-v2", make_i2c_v2, {"slave_hz", "nack_others"});
  add("stm32-adc", make_adc, {"vref_mv", "temperature_channel", "vbat_divider", "f1", "f7"});
  add("stm32-adc-common", make_adc_common, {"single"});
  add("stm32-dac", make_dac, {"vref_mv", "layout", "triggers"});
  add("stm32-iwdg", make_iwdg, {"window"});
  add("stm32-wwdg", make_wwdg, {"divides_by_128"});
  add("stm32-rtc", make_rtc, {"af2", "tampers", "backups", "exti_alarm", "exti_tamper", "exti_wakeup"});
  add("stm32-rtc-v3", make_rtc_v3, {"tampers", "exti_alarm", "exti_tamper", "exti_wakeup"});
  add("stm32-tamp", make_tamp, {"backups", "reset_CR1"});
  add("stm32-can", make_can, {"filter_banks", "master"});
  add("stm32-fdcan", make_fdcan, {"layout", "ram", "ram_kb", "divider"});
  add("stm32-fdcan-ccu", make_fdcan_ccu);
  add("stm32-cryp", make_cryp);
  add("stm32-rng", make_rng, {"seed"});
  add("stm32-crc", make_crc);
  add("stm32-comp", make_comp, {"plus1", "minus1", "plus2", "minus2", "exti_lines", "vdd_mv", "vrefint_mv"});
  add("stm32-crc-v2", make_crc_v2, {"idr_bits"});
  add("stm32-crs", make_crs, {"trim_bits"});
  add("stm32-lptim", make_lptim, {"reset_counter", "options"});
  add("stm32-ipcc", make_ipcc);
  add("stm32-hsem", make_hsem, {"core_id"});
  add("stm32-sdio", make_sdio, {"card_mb", "card_access_us", "card_program_us"});
  add("stm32-sdmmc-v2", make_sdmmc_v2, {"card_mb", "card_access_us", "card_program_us"});
  add("stm32-eth", make_eth, {"phy", "phy_address", "link_up_ms"});
  add("stm32-otg", make_otg, {"endpoints", "fifo_words", "guid", "high_speed", "release", "hwcfg2", "hwcfg3", "hwcfg4"});
  add("stm32-usb-fs", make_usb_fs, {"pma_bytes"});
  add("stm32-eth-v2", make_eth_v2, {"phy", "phy_address", "link_up_ms"});
  add("stm32-quadspi", make_quadspi, {"flash"});
  add("stm32-quadspi-window", make_quadspi_window, {"controller"});
  add("stm32-dbgmcu", make_dbgmcu, {"idcode", "freeze", "freeze_at"});
  add("stm32-device-info", make_device_info, {"flash_kb", "uid", "uid_at", "flash_size_at", "vrefint_at", "vrefint", "temperature30_at",
                                                "temperature30", "temperature110_at", "temperature110"});
  const auto rcc_keys = [](Keys own) {
    own.insert(own.end(), {"hse_hz", "lse_hz", "lsi_hz", "lse_startup_us", "max_hclk_mhz", "mhz_per_wait_state", "stop2", "reset_*"});
    return own;
  };
  add("stm32-rcc-f1", make_rcc_f1, rcc_keys({"family", "predivider"}));
  add("stm32-rcc-l4", make_rcc_l4, rcc_keys({"family", "pllsai", "hsi48", "ccipr2", "pdiv", "msi_ppm"}));
  add("stm32-rcc-g0", make_rcc_g0, rcc_keys({"hsi48"}));
  add("stm32-rcc-l0", make_rcc_l0, rcc_keys({"msi_ppm"}));
  add("stm32-pwr-v1", make_pwr_v1, {"wakeup", "sram", "sram2", "voltage_scaling", "reset_*"});
  add("stm32-pwr-l4", make_pwr_l4, {"wakeup", "sram", "sram2", "layout", "ports", "cr5", "reset_*"});
  add("stm32-gpio-f1", make_gpio_f1, {"pulled_up", "jumpers"});
  add("stm32-afio", make_afio);
  add("stm32-syscfg-v2", make_syscfg_v2, {"family", "sram_kb", "itline*"});
  add("stm32-flash-f1", make_flash_f1, {"size_kb", "page_kb", "program_us", "erase_us", "option_byte_load", "reset_OBR"});
  add("stm32-flash-l4", make_flash_l4, {"size_kb", "page_kb", "banks", "bank_bit", "program_us", "erase_us", "layout", "reset_*"});
  add("stm32-flash-l0", make_flash_l0, {"size_kb", "program_us", "reset_OPTR"});
  add("stm32-adc-v3", make_adc_v3, {"layout", "triggers", "injected_triggers", "internal", "vref_mv", "common"});
  add("stm32-adc-common-v3", make_adc_common_v3, {"adcs", "small"});
  add("stm32-rtc-f1", make_rtc_f1, {"exti_alarm"});
  add("stm32-bkp", make_bkp, {"registers", "tamper"});
  add("stm32-fmc", make_fmc);
  add("stm32-not-modelled", make_not_modelled);
}

}  // namespace costar::target::stm32
