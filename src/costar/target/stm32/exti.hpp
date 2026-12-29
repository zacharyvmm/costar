#pragma once

#include <cstdint>

#include "costar/target/stm32/model.hpp"
#include "costar/target/stm32/trigger.hpp"

namespace costar::target::stm32 {

// The external interrupt controller, as the chip's other parts see it: edges on
// pins and on the chip's own wake-up lines, latched until firmware clears them.
// Each family has its own (exti.cpp has the F4's).
class Exti : public Model, public TriggerSource {
 public:
  // A pin's level changed.
  virtual void pin_changed(char port, unsigned pin, bool level) = 0;
  // The level of an internal line changed.
  virtual void set_line(unsigned line, bool level) = 0;
  // Other ports were connected to the lines: that is no edge.
  virtual void ports_changed() = 0;
  // A line that is pending and not masked: for the registers that say who raised a
  // shared interrupt.
  virtual bool line_active(unsigned line) const { return (void)line, false; }

 protected:
  using Model::Model;
  // In every family, only writes and edges change the registers.
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
};

}  // namespace costar::target::stm32
