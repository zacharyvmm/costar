#pragma once

#include <cstdint>
#include <deque>
#include <string>

#include "costar/target/board.hpp"
#include "costar/target/peripheral.hpp"

namespace costar::target::arm {

// The UART of TI's Stellaris chips (Arm's PL011).  Its channel device has its
// name, and carries a frame per character.  Sending takes no time: the FIFO is
// always empty again, whatever the baud rate.
class StellarisUart final : public Peripheral {
 public:
  StellarisUart(Chip& chip, const PeripheralSpec& spec);

  uint32_t read(uint32_t offset, unsigned width) override;
  void write(uint32_t offset, uint32_t value, unsigned width) override;
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override;
  void reset() override;
  std::vector<DeviceSpec> devices() const override { return {{name(), DeviceKind::Channel, irq_}}; }
  void receive(std::string_view device, Frame frame) override;
  void state(StateIo& io) override;

 private:
  void accept(uint8_t character);
  void update();  // the interrupts, from what they depend on

  unsigned irq_;
  std::deque<uint8_t> received_;
  uint32_t integer_divisor_, fraction_divisor_, line_control_, control_, fifo_levels_;
  uint32_t interrupt_mask_, interrupts_;  // raw
  bool overrun_;
};

// System control as far as start-up code goes: clock gates and clock
// configuration keep what is written, without effect.
class StellarisSystemControl final : public Peripheral {
 public:
  StellarisSystemControl(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {}

  uint32_t read(uint32_t offset, unsigned width) override { return peek(offset, width).value_or(0); }
  void write(uint32_t offset, uint32_t value, unsigned width) override;
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override;
  void reset() override;
  void state(StateIo& io) override { io(clock_, clock2_, gates_); }

 private:
  uint32_t clock_ = 0, clock2_ = 0;
  uint32_t gates_[9] = {};  // RCGC, SCGC, DCGC 0 to 2
};

void add_stellaris_types(PeripheralTypes& types);

// The LM3S6965 evaluation board, with the parts above: QEMU's lm3s6965evb and
// Zephyr's qemu_cortex_m3.
BoardSpec lm3s6965evb();

}  // namespace costar::target::arm
