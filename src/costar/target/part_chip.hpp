#pragma once

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/target/system.hpp"

namespace costar::target {

// The chip as seen by a peripheral that belongs to some of the cores.
class System::PartChip final : public Chip {
 public:
  PartChip(System& system, unsigned owner, std::vector<unsigned> irq_cores)
      : system_(system), owner_(owner), irq_cores_(std::move(irq_cores)) {}

  Time now() const override { return system_.now(); }
  uint64_t cycles_until(Time at) const override { return system_.cycles_until(at); }
  void set_irq(unsigned line, bool level) override {
    for (const unsigned core : irq_cores_) system_.set_irq_of(core, line, level);
  }
  void set_irq_of(unsigned core, unsigned line, bool level) override { system_.set_irq_of(core, line, level); }
  void schedule(Peripheral& peripheral, Time at) override { chip().schedule(peripheral, at); }
  bool dma_read(uint32_t address, std::span<uint8_t> to) override { return system_.read_for_dma(owner_, address, to); }
  bool dma_write(uint32_t address, std::span<const uint8_t> from) override {
    return system_.write_for_dma(owner_, address, from);
  }
  Time dma_waits_until(uint32_t address, uint32_t size, bool write) override {
    return system_.dma_waits_until_for(owner_, address, size, write);
  }
  const uint8_t* memory_at(uint32_t address, uint32_t size, bool write) const override {
    return system_.memory_for(owner_, address, size, write);
  }
  Time undisturbed_until() const override { return system_.undisturbed_until(); }
  void work_beside(const Waiter& waiter) override { system_.work_beside(waiter); }
  std::optional<Time> program(uint32_t address, std::span<const uint8_t> bytes) override {
    return system_.program_for(owner_, address, bytes);
  }
  void map_alias(uint32_t base, uint32_t target, uint32_t size) override {
    system_.show_alias(owner_, base, target, size);
  }
  Peripheral* find(std::string_view name) override { return system_.find(name); }
  uint64_t serial() const override { return system_.serial_; }
  void set_core_clock(uint64_t hz) override {
    for (const unsigned core : irq_cores_) system_.influence({Influence::Kind::Clock, core, hz, false});
  }
  void request_reset() override { chip().request_reset(); }
  unsigned core_count() const override { return static_cast<unsigned>(system_.cores()); }
  unsigned core_index() const override { return static_cast<unsigned>(system_.present_); }
  void hold_in_reset(unsigned core, bool on) override { chip().hold_in_reset(core, on); }
  void signal_event() override { chip().signal_event(); }
  void send_event() override {
    for (const unsigned core : irq_cores_) system_.influence({Influence::Kind::Event, core, 0, false});
  }
  void send(std::string_view device, Frame frame) override { chip().send(device, std::move(frame)); }
  void set_output(std::string_view device, uint32_t reg, uint32_t value) override { chip().set_output(device, reg, value); }
  void trace(std::string_view label, uint32_t value, std::string text) override { chip().trace(label, value, std::move(text)); }
  void log(std::string_view text) override { chip().log(text); }
  void stop(int status) override { chip().stop(status); }
  void unsupported(std::string message) override { chip().unsupported(std::move(message)); }

 private:
  Chip& chip() { return system_; }

  System& system_;
  const unsigned owner_;  // the core whose addresses it uses as a bus master
  const std::vector<unsigned> irq_cores_;
};

}  // namespace costar::target
