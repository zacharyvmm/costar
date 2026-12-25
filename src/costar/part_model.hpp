#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "costar/bus_parts.hpp"
#include "costar/devices.hpp"
#include "costar/models.hpp"
#include "costar/part_file.hpp"
#include "costar/part_script.hpp"

namespace costar {

// A part described in a file (PartType), on an I2C or SPI bus.
//
// Its device has what it measures, which the scenario, tests and plants set,
// its outputs, and from kPartRegisters on the registers that keep what is
// written to them: so all of these are in the trace.  Variables, FIFOs and
// timers are its own.
class PartModel final : public I2cTarget, public SpiTarget, private ScriptMachine {
 public:
  // Throws std::invalid_argument if the spec doesn't fit the type.
  explicit PartModel(PartSpec spec);

  std::vector<uint32_t> touches() const override { return {spec_.device.machine}; }
  std::vector<uint32_t> drives() const override;
  void begin(World& world, uint32_t model, uint32_t part) override;
  void wake(uint32_t timer, uint64_t start, World& world) override;
  bool changed(const World& world) const override;
  void look(World& world) override;
  void state(target::StateIo& io) override;

  // ── On I2C ──────────────────────────────────────────────────────────
  bool answers(uint16_t address) const override { return address == spec_.address; }
  bool start(uint16_t address, bool read, World& world) override;
  bool write(uint8_t byte, World& world) override;
  uint8_t read(World& world) override;
  void stop(World& world) override;

  // ── On SPI ──────────────────────────────────────────────────────────
  uint8_t chip_select() const override { return spec_.address; }
  void select(World& world) override;
  uint8_t exchange(uint8_t mosi, World& world) override;
  void deselect(World& world) override { stop(world); }

 private:
  const PartType& type() const { return *spec_.type; }
  const PartType::Bus& bus() const { return spec_.spi ? *type().spi : *type().i2c; }

  void take_address_byte(uint8_t byte);
  void address_complete();
  void take_data_byte(uint8_t byte);
  uint8_t next_byte();
  void commit();
  void go_on();
  void run(const Script& script) { if (!script.empty()) script.run(*this); }
  // Bring the outputs and pins up to date with everything else.
  void update();

  const Registers& device() const;
  uint32_t kept(const PartType::Register& reg) const;
  void keep(const PartType::Register& reg, uint64_t value);
  uint64_t reads_as(const PartType::Register& reg) const;
  std::vector<uint32_t> measured(const World& world) const;

  // ── What scripts see ────────────────────────────────────────────────
  Value get(int name) const override;
  void set(int name, Value value) override;
  int64_t time_us() const override;
  void start_timer(int timer, double microseconds) override;
  void stop_timer(int timer) override;
  bool timer_runs(int timer) const override { return timers_[static_cast<size_t>(timer)].running != 0; }
  int64_t fifo_count(int fifo) const override { return static_cast<int64_t>(fifos_[static_cast<size_t>(fifo)].size()); }
  int64_t fifo_front(int fifo, size_t value) const override;
  void fifo_push(int fifo, std::vector<int64_t> entry) override;
  void fifo_pop(int fifo) override;
  void fifo_clear(int fifo) override { fifos_[static_cast<size_t>(fifo)].clear(); }
  void reset() override;

  // A timer runs if its last start still counts.
  struct Timer {
    uint64_t start = 0;
    uint64_t running = 0;
  };

  PartSpec spec_;
  World* world_ = nullptr;
  uint32_t model_ = 0, part_ = 0;  // World::start_model_timer()'s

  uint32_t pointer_ = 0;       // the register address
  uint32_t address_ = 0;       // one being written, with its flag bits
  uint32_t address_left_ = 0;  // its bytes still to come
  bool increments_ = true;     // as the flag bit of the last address says
  bool reads_ = false;         // SPI: this transaction does
  uint32_t lane_ = 0;          // the byte within the register
  uint64_t reading_ = 0;       // the register being read, as it was at its first byte
  uint64_t writing_ = 0;       // the register being written, with the bytes that came so far
  bool is_writing_ = false;
  uint64_t written_ = 0, previous_ = 0;  // what on_write sees

  std::vector<Value> variables_;
  std::vector<Timer> timers_;
  std::vector<std::vector<std::vector<int64_t>>> fifos_;
  std::vector<uint32_t> measured_;  // the quantities' registers, when it last looked
  std::vector<int64_t> levels_;     // of its pins, as last driven
  bool resetting_ = false;          // only within reset()
};

}  // namespace costar
