#include "costar/target/nrf/types.hpp"

#include <utility>

#include "costar/target/nrf/clock.hpp"
#include "costar/target/nrf/gpio.hpp"
#include "costar/target/nrf/nvmc.hpp"
#include "costar/target/nrf/ppi.hpp"

namespace costar::target::nrf {

namespace {

// A misspelt parameter in a board file must not go unnoticed.
PeripheralFactory checked(std::unique_ptr<Model> (*make)(Chip&, const PeripheralSpec&)) {
  return [make](Chip& chip, const PeripheralSpec& spec) -> std::unique_ptr<Peripheral> {
    std::unique_ptr<Model> model = make(chip, spec);
    model->check_parameters();
    return model;
  };
}

template <class T>
std::unique_ptr<Model> make(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<T>(chip, spec);
}

}  // namespace

void add_types(PeripheralTypes& types) {
  types["nrf-ccm-aar"] = checked(make_ccm_aar);
  types["nrf-clock"] = checked(make<Clock>);
  types["nrf-comp"] = checked(make_comp);
  types["nrf-ecb"] = checked(make_ecb);
  types["nrf-egu"] = checked(make_egu);
  types["nrf-ficr"] = make_ficr;
  types["nrf-flash-array"] = [](Chip& chip, const PeripheralSpec& spec) { return std::make_unique<FlashArray>(chip, spec); };
  types["nrf-gpio"] = checked(make<Gpio>);
  types["nrf-gpiote"] = checked(make<Gpiote>);
  types["nrf-not-modelled"] = make_not_modelled;
  types["nrf-nvmc"] = checked(make<Nvmc>);
  types["nrf-ppi"] = checked(make<Ppi>);
  types["nrf-pwm"] = checked(make_pwm);
  types["nrf-qspi"] = checked(make_qspi);
  types["nrf-qspi-xip"] = make_qspi_window;
  types["nrf-radio"] = checked(make_radio);
  types["nrf-rng"] = checked(make_rng);
  types["nrf-rom-table"] = make_rom_table;
  types["nrf-rtc"] = checked(make_rtc);
  types["nrf-saadc"] = checked(make_saadc);
  types["nrf-serial"] = checked(make_serial);
  types["nrf-temp"] = checked(make_temp);
  types["nrf-timer"] = checked(make_timer);
  types["nrf-uart"] = checked(make_uart);
  types["nrf-usbd"] = checked(make_usbd);
  types["nrf-usbd-trim"] = make_usbd_trim;
  types["nrf-wdt"] = checked(make_wdt);
}

}  // namespace costar::target::nrf
