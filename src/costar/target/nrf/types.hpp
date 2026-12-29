#pragma once

#include <memory>

#include "costar/target/nrf/model.hpp"

// The peripherals that no other part needs to know.  Each says what it is, and
// what parameters it has, at the top of its file.
namespace costar::target::nrf {

std::unique_ptr<Model> make_ccm_aar(Chip& chip, const PeripheralSpec& spec);      // crypto.cpp
std::unique_ptr<Model> make_comp(Chip& chip, const PeripheralSpec& spec);         // comp.cpp
std::unique_ptr<Model> make_ecb(Chip& chip, const PeripheralSpec& spec);          // crypto.cpp
std::unique_ptr<Model> make_egu(Chip& chip, const PeripheralSpec& spec);          // small.cpp
std::unique_ptr<Peripheral> make_ficr(Chip& chip, const PeripheralSpec& spec);    // small.cpp
std::unique_ptr<Peripheral> make_rom_table(Chip& chip, const PeripheralSpec& spec);
std::unique_ptr<Peripheral> make_not_modelled(Chip& chip, const PeripheralSpec& spec);  // small.cpp
std::unique_ptr<Model> make_pwm(Chip& chip, const PeripheralSpec& spec);          // pwm.cpp
std::unique_ptr<Model> make_qspi(Chip& chip, const PeripheralSpec& spec);         // qspi.cpp
std::unique_ptr<Peripheral> make_qspi_window(Chip& chip, const PeripheralSpec& spec);   // qspi.cpp
std::unique_ptr<Model> make_radio(Chip& chip, const PeripheralSpec& spec);        // radio.cpp
std::unique_ptr<Model> make_rng(Chip& chip, const PeripheralSpec& spec);          // small.cpp
std::unique_ptr<Model> make_rtc(Chip& chip, const PeripheralSpec& spec);          // rtc.cpp
std::unique_ptr<Model> make_saadc(Chip& chip, const PeripheralSpec& spec);        // saadc.cpp
std::unique_ptr<Model> make_serial(Chip& chip, const PeripheralSpec& spec);       // serial.cpp
std::unique_ptr<Model> make_temp(Chip& chip, const PeripheralSpec& spec);         // small.cpp
std::unique_ptr<Model> make_timer(Chip& chip, const PeripheralSpec& spec);        // timer.cpp
std::unique_ptr<Model> make_uart(Chip& chip, const PeripheralSpec& spec);         // uart.cpp
std::unique_ptr<Model> make_usbd(Chip& chip, const PeripheralSpec& spec);         // usbd.cpp
std::unique_ptr<Peripheral> make_usbd_trim(Chip& chip, const PeripheralSpec& spec);     // usbd.cpp
std::unique_ptr<Model> make_wdt(Chip& chip, const PeripheralSpec& spec);          // small.cpp

}  // namespace costar::target::nrf
