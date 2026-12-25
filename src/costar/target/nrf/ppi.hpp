#pragma once

#include <cstdint>

#include "costar/target/nrf/model.hpp"

namespace costar::target::nrf {

// The programmable peripheral interconnect: a channel starts one or two tasks,
// anywhere on the chip, when an event happens, without the CPU.  Channels 20
// to 31 are wired in the chip.  A task starts at the instant of its event (a
// chip takes up to one 16 MHz cycle).
class Ppi final : public Model {
 public:
  Ppi(Chip& chip, const PeripheralSpec& spec);

  // The event register at `address` was set.
  void event(uint32_t address);
  // Whether an enabled channel waits for it.
  bool is_connected(uint32_t address) const;

 private:
  static constexpr unsigned kChannels = 32, kOwn = 20, kGroups = 6;

  void on_task(uint32_t task) override;
  void on_write(uint32_t reg, uint32_t value) override;
  uint32_t value(uint32_t reg) const override;
  uint32_t event_of(unsigned channel) const;
  void start(uint32_t task_address);
};

}  // namespace costar::target::nrf
