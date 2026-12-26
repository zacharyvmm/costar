#pragma once

#include <cstdint>
#include <vector>

#include "costar/target/state_io.hpp"
#include "costar/wires.hpp"

namespace costar {

class World;

// A part on a bus, whichever kind.
class BusPart {
 public:
  virtual ~BusPart() = default;
  // The machines whose devices it keeps its state in, and those whose
  // registers it changes with World::change_register().
  virtual std::vector<uint32_t> touches() const = 0;
  virtual std::vector<uint32_t> drives() const { return {}; }
  // Power comes on.  `model` and `part` say whose World::start_model_timer() is.
  virtual void begin(World&, uint32_t /*model*/, uint32_t /*part*/) {}
  // A timer it started is due.
  virtual void wake(uint32_t /*timer*/, uint64_t /*start*/, World&) {}
  // Whether what it measures changed since it last looked, and to look.
  virtual bool changed(const World&) const { return false; }
  virtual void look(World&) {}
  virtual void state(target::StateIo& io) = 0;
};

// One part on an I2C bus, as the bus sees it: a byte at a time.
class I2cTarget : public virtual BusPart {
 public:
  virtual bool answers(uint16_t address) const = 0;
  // A start or repeated start addressed to the part; false: it NACKs.
  virtual bool start(uint16_t address, bool read, World& world) = 0;
  // A byte written to the part; false: it NACKs.
  virtual bool write(uint8_t byte, World& world) = 0;
  virtual uint8_t read(World& world) = 0;
  // The transaction ends: a stop, or the controller gave up after a NACK.
  virtual void stop(World& world) = 0;
};

// One part on a SPI bus, as the bus sees it: a byte each way at a time.
class SpiTarget : public virtual BusPart {
 public:
  virtual uint8_t chip_select() const = 0;
  // Chip select goes active: a transaction starts.
  virtual void select(World& world) = 0;
  // One byte out (MOSI), one byte back (MISO).
  virtual uint8_t exchange(uint8_t mosi, World& world) = 0;
  // Chip select is released: the part acts on a command that needs it.
  virtual void deselect(World& world) = 0;
};

}  // namespace costar
