#include "costar/target/rp2040/types.hpp"

#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/dma.hpp"
#include "costar/target/rp2040/pins.hpp"
#include "costar/target/rp2040/pwm.hpp"
#include "costar/target/rp2040/resets.hpp"

namespace costar::target::rp2040 {

namespace {

template <class T>
std::unique_ptr<Model> make(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<T>(chip, spec);
}

}  // namespace

void add_types(PeripheralTypes& types) {
  using MakeModel = std::unique_ptr<Model> (*)(Chip&, const PeripheralSpec&);
  const auto add = [&types](const char* type, MakeModel make_model) {
    types[type] = [make_model](Chip& chip, const PeripheralSpec& spec) -> std::unique_ptr<Peripheral> {
      std::unique_ptr<Model> model = make_model(chip, spec);
      model->check_parameters();
      return model;
    };
  };
  add("rp2040-clocks", make<Clocks>);
  add("rp2040-xosc", make_xosc);
  add("rp2040-rosc", make_rosc);
  add("rp2040-pll", make_pll);
  add("rp2040-resets", make<Resets>);
  add("rp2040-psm", make<Psm>);
  add("rp2040-watchdog", make<Watchdog>);
  add("rp2040-vreg", make_vreg);
  add("rp2040-timer", make_timer);
  add("rp2040-rtc", make_rtc);
  add("rp2040-io-bank", make<IoBank>);
  add("rp2040-pads", make<Pads>);
  add("rp2040-sio", make_sio);
  add("rp2040-uart", make_uart);
  add("rp2040-spi", make_spi);
  add("rp2040-i2c", make_i2c);
  add("rp2040-adc", make_adc);
  add("rp2040-pwm", make<Pwm>);
  add("rp2040-dma", make<Dma>);
  add("rp2040-pio", make_pio);
  add("rp2040-ssi", make_ssi);
  add("rp2040-xip-ctrl", make_xip_ctrl);
  add("rp2040-xip-aux", make_xip_aux);
  add("rp2040-syscfg", make_syscfg);
  add("rp2040-sysinfo", make_sysinfo);
  add("rp2040-tbman", make_tbman);
  add("rp2040-busctrl", make_busctrl);
  add("rp2040-usb", make_usb);
  types["rp2040-rom"] = make_rom;
}

}  // namespace costar::target::rp2040
