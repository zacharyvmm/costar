#pragma once

#include <cstdint>

#include "costar/target/nrf/model.hpp"

namespace costar::target::nrf {

// NVMC, the flash's controller, and ACL, which protects parts of it.
//
// Firmware programs flash and UICR with ordinary stores.  Those reach this model
// through the board's `nrf-flash-array` peripherals, which cover their addresses
// (reads go straight to memory).  A chip halts the CPU while it erases, and while
// it programs when a second word comes; here the code runs on, and READY tells
// the time.
//
// A word that is programmed more often than nWRITE allows isn't noticed.
//
// Parameters:
//   flash_kb     the flash's size (1024)
//   partial      it can erase a page in parts (true)
class Nvmc final : public Model {
 public:
  Nvmc(Chip& chip, const PeripheralSpec& spec);

  // A store by firmware to an address in flash or UICR.
  void program(uint32_t address, uint32_t value, unsigned width);

 private:
  static constexpr uint32_t kPage = 4096;

  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t) const override { return ready() ? kNever : busy_until_; }
  bool ready() const { return chip_.now() >= busy_until_; }
  void on_reset() override { busy_until_ = 0; }
  void on_state(StateIo& io) override { io(busy_until_, partial_page_, partial_ms_); }

  void set_protection(uint32_t reg, uint32_t value);
  bool write_protected(uint32_t address) const;
  bool may(uint32_t mode, const char* what);
  void erase(uint32_t address, uint32_t size, Time duration);
  void begin(Time duration, Time seen = 0);

  const uint32_t size_;
  const bool partial_;
  Time busy_until_ = 0;
  // How long the page that is being erased in parts has been, in total.
  uint32_t partial_page_ = ~0u;
  uint32_t partial_ms_ = 0;
};

// Flash as stores see it.
class FlashArray final : public Peripheral {
 public:
  FlashArray(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), base_(spec.base) {}
  uint32_t read(uint32_t, unsigned) override { return 0; }  // memory answers reads
  void write(uint32_t offset, uint32_t value, unsigned width) override;
  void reset() override { nvmc_ = dynamic_cast<Nvmc*>(chip_.find("nvmc")); }
  void state(StateIo&) override {}

 private:
  const uint32_t base_;
  Nvmc* nvmc_ = nullptr;
};

}  // namespace costar::target::nrf
