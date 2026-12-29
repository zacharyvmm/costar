#pragma once

#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

#include "costar/target/spi_wire.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

// The bus side of an SPI controller, which all generations of ST's share: a
// costar channel device of the same name, with the frames of
// include/costar_spi.h: one request per data frame, so the parts of costar's
// SPI models answer.  The registers, FIFOs and flags are the derived class's.
//
// The parts' chip selects are ordinary pins that firmware drives, or the
// controller's NSS output.  The board names them; a part's chip select in the
// protocol is its pin's place in that list.  A transaction starts with the
// first data after the pin goes low and ends when it goes high.
//
// An answer must arrive before the data frame ends on the bus: a wire to a SPI
// part needs no latency.  Without one, MISO reads 1s.
//
// As a slave, the peripheral answers when it has what it sends (costar_spi.h),
// for any chip select.  Its own data frames end at slave_hz, or when the master
// begins the next one or lets go of the chip select.
//
// Costar's frames are bytes, so to a part (or a master) a data frame has 8, 16,
// 24 or 32 bits; with `loopback` it may have any number.
//
// Board: `irqs` = the interrupt.  Parameters:
//   cs         "gpioe.3 gpioa.4": the chip select pins; "nss" for the NSS
//              output; "low" for a part whose chip select is tied low, which
//              gets the data while no other is selected
//   loopback   MOSI is wired to MISO
//   slave_hz   the bit rate of a master elsewhere (1000000)
class SpiBus : public Model, public PinListener {
 public:
  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel, .quantum = kSpiQuantum}}; }
  void receive(std::string_view device, Frame frame) override;
  void pin_changed(const Gpio& port, unsigned pin, bool level) override;

 protected:
  SpiBus(Chip& chip, const PeripheralSpec& spec, Registers registers);

  // ── What the registers say ──────────────────────────────────────────
  virtual bool on() const = 0;
  virtual bool master() const = 0;
  virtual unsigned data_bits() const = 0;
  virtual bool lsb_first() const = 0;
  // The rate the bit clock is made from.
  virtual uint64_t input_hz() const { return clock_hz(); }

  // A data frame has ended at `end`, and `in` came with it.
  virtual void frame_done(uint32_t in, Time end) = 0;
  // As a slave: what goes out in the frame that begins.  frame_done() ends it.
  virtual uint32_t slave_data() = 0;
  // Flags, interrupts and DMA requests after either.
  virtual void update() = 0;

  // ── For the derived class ───────────────────────────────────────────
  // Clock a data frame out as a master: it begins at `at` and lasts `duration`.
  void shift_out(uint32_t data, Time at, Time duration);
  bool shifting() const { return shifting_; }
  // Leave the bus idle from `at` on; pause_over() follows.
  void pause(Time at, Time duration);
  bool pausing() const { return pausing_; }
  virtual void pause_over(Time end) { (void)end; }
  // Give up the data frame that is being clocked, or the pause.
  void stop_shifting();
  // The NSS output is active.
  void drive_nss(bool active);
  // End the transaction, and begin another with the next data (NSS pulses).
  void pulse_nss();

  bool has_clock() const override { return input_hz() != 0; }
  void connect() override;
  void on_reset() override;
  void on_time() override;
  void on_clock() override;
  void on_state(StateIo& io) override;

 private:
  unsigned data_bytes() const { return (data_bits() + 7) / 8; }
  Frame on_wire(uint32_t data) const;
  uint32_t from_wire(const uint8_t* bytes) const;
  void select(uint8_t index, bool active);
  void release(uint8_t index);
  void request_part(uint32_t data);
  void serve_master(Frame request);
  bool slave_frame_left() const;
  void next_slave_frame();
  void slave_frame_done();
  void answer_master();

  const bool loopback_;
  const uint64_t slave_hz_;
  std::vector<PinName> pins_;  // the chip selects; an empty port is the NSS output or `tied_`
  std::optional<uint8_t> nss_;
  std::optional<uint8_t> tied_;

  std::optional<uint8_t> selected_;  // the chip select that is active
  std::optional<uint8_t> opened_;    // the one with a transaction open
  uint8_t tag_ = 0;
  bool awaiting_ = false;
  bool shifting_ = false;
  bool pausing_ = false;
  Time done_at_ = kNever;
  Time left_ = kNever;  // of a data frame or pause, when the clock went off during it
  uint32_t miso_ = ~0u;  // the data of this frame on MISO, a part's
  uint32_t mosi_ = 0;    // and as a slave, the master's
  Frame request_, reply_;  // a master's, as a slave
  uint64_t position_ = 0;
};

}  // namespace costar::target::stm32
