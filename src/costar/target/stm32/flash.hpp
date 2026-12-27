#pragma once

#include <cstdint>
#include <vector>

#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

// The embedded flash's controller (RM0090 ch. 3): wait states, unlocking,
// programming and erasing with the datasheet's typical times, option bytes.
//
// Firmware programs flash with ordinary stores to it.  Those reach this model
// through the board's `stm32-flash-array` peripheral, which covers the flash's
// addresses (reads go straight to memory).  A chip stalls code that runs from
// flash while it is programmed or erased; here the code runs on, and BSY, the
// interrupts and the order of operations tell the time.
//
// Board parameters:
//   size_kb       the flash's size (a chip with 2 MB has two banks)
//   base          its address (0x08000000)
//   program_us    time to program one unit of any size (16)
//   erase_percent all erase times, in percent of the typical ones (100)
class Flash final : public Model {
 public:
  Flash(Chip& chip, const PeripheralSpec& spec);

  uint32_t base() const { return base_; }
  uint32_t size() const { return size_; }
  unsigned wait_states() const;
  // A store by firmware (or DMA) to an address in flash.
  void program(uint32_t address, uint32_t value, unsigned width);

 private:
  struct Sector {
    uint32_t number;  // as FLASH_CR.SNB wants it
    uint32_t address;
    uint32_t size;
  };

  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == 0x0C && chip_.now() < busy_until_ ? busy_until_ : kNever;  // SR
  }
  void on_reset() override;
  bool in_backup_domain(uint32_t reg) const override;
  void on_time() override;
  void on_state(StateIo& io) override;

  void unlock(uint32_t key);
  void unlock_options(uint32_t key);
  void write_control(uint32_t value);
  void write_options(uint32_t reg, uint32_t value);
  void start_erase();
  Time erase_time(uint32_t size) const;
  bool write_protected(const Sector& sector) const;
  const Sector* sector_at(uint32_t address) const;
  void begin(Time duration);
  void fail(uint32_t flag);
  void update_interrupt();

  const uint32_t base_, size_;
  const Time program_time_;
  const uint64_t erase_percent_;
  std::vector<Sector> sectors_;

  uint32_t keys_ = 0;         // correct keys so far
  uint32_t option_keys_ = 0;
  bool locked_out_ = false;  // a wrong key: locked until reset
  Time busy_until_ = 0;
};

// The flash as stores see it.
class FlashArray final : public Peripheral {
 public:
  FlashArray(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), base_(spec.base) {}
  uint32_t read(uint32_t, unsigned) override { return 0; }  // memory answers reads
  void write(uint32_t offset, uint32_t value, unsigned width) override;
  void reset() override { flash_ = dynamic_cast<Flash*>(chip_.find("flash")); }
  void state(StateIo&) override {}

 private:
  const uint32_t base_;
  Flash* flash_ = nullptr;
};

}  // namespace costar::target::stm32
