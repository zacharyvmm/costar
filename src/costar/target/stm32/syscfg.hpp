#pragma once

namespace costar::target::stm32 {

// What SYSCFG (the F1's AFIO) decides for other parts.

// Which port's pin feeds each EXTI line: 'a', 'b', ...
class ExtiPorts {
 public:
  virtual char exti_port(unsigned line) const = 0;

 protected:
  ~ExtiPorts() = default;
};

// SYSCFG_CFGR1, some bits of which move DMA requests to other channels (F0, F3).
class DmaRemap {
 public:
  virtual uint32_t dma_remaps() const = 0;

 protected:
  ~DmaRemap() = default;
};

// Told when one changes.
class RemappedDma {
 public:
  virtual void requests_moved() = 0;

 protected:
  ~RemappedDma() = default;
};

}  // namespace costar::target::stm32
