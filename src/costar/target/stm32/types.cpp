#include "costar/target/stm32/types.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/pwr.hpp"
#include "costar/target/stm32/rcc.hpp"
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
    keys.insert(keys.end(), {"clock", "reset", "trace_registers"});  // Model's own
    types[type] = with_keys(std::move(factory), std::move(keys));
  };
  add("stm32-rcc", make<Rcc>, {"hse_hz", "lse_hz", "lsi_hz", "lse_startup_us", "ahb3", "plli2s", "pllsai", "dckcfgr", "ck48_mux",
                               "vco_max_mhz", "max_hclk_mhz", "mhz_per_wait_state", "reset_*"});
  add("stm32-pwr", make<Pwr>, {"over_drive", "reset_CR"});
  add("stm32-flash", make<Flash>, {"size_kb", "base", "program_us", "erase_percent", "reset_OPTCR"});
  add("stm32-flash-array", make<FlashArray>);
  add("stm32-gpio", make<Gpio>, {"pulled_up", "jumpers", "reset_MODER", "reset_OSPEEDR", "reset_PUPDR"});
  add("stm32-syscfg", make<Syscfg>, {"fm_plus"});
  add("stm32-exti", make<Exti>);
  add("stm32-dma", make<Dma>, {"memory_to_memory", "stream0", "stream1", "stream2", "stream3", "stream4", "stream5", "stream6",
                               "stream7"});
  add("stm32-timer", make<Timer>, {"channels", "bits", "advanced", "triggers", "remap"});
  add("stm32-usart", make_usart, {"loopback", "line_errors"});
  add("stm32-spi", make_spi, {"cs", "loopback", "slave_hz"});
  add("stm32-i2c", make_i2c, {"fltr", "slave_hz", "nack_others"});
  add("stm32-adc", make_adc, {"vref_mv", "temperature_channel", "vbat_divider"});
  add("stm32-adc-common", make_adc_common, {"single"});
  add("stm32-dac", make_dac, {"vref_mv"});
  add("stm32-iwdg", make_iwdg);
  add("stm32-wwdg", make_wwdg);
  add("stm32-rtc", make_rtc, {"af2"});
  add("stm32-can", make_can, {"filter_banks", "master"});
  add("stm32-rng", make_rng, {"seed"});
  add("stm32-crc", make_crc);
  add("stm32-sdio", make_sdio, {"card_mb", "card_access_us", "card_program_us"});
  add("stm32-eth", make_eth, {"phy", "phy_address", "link_up_ms"});
  add("stm32-otg", make_otg, {"endpoints", "fifo_words", "guid", "high_speed", "release", "hwcfg2", "hwcfg3", "hwcfg4"});
  add("stm32-dbgmcu", make_dbgmcu, {"idcode"});
  add("stm32-device-info", make_device_info, {"flash_kb", "uid"});
  add("stm32-not-modelled", make_not_modelled);
}

}  // namespace costar::target::stm32
