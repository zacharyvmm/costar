#pragma once

#include <memory>

#include "costar/target/rp2040/model.hpp"

namespace costar::target::rp2040 {

// The types that no other model needs to know; types.cpp puts them in the catalog.
std::unique_ptr<Model> make_xosc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_rosc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_pll(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_timer(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_rtc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_uart(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_spi(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_i2c(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_adc(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_sio(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_pio(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_ssi(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_xip_aux(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_xip_ctrl(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_rom(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_vreg(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_syscfg(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_sysinfo(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_tbman(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_busctrl(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Model> make_usb(Chip& chip, const PeripheralSpec& spec);

}  // namespace costar::target::rp2040
