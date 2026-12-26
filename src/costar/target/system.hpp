#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/bus.hpp"
#include "costar/target/core.hpp"
#include "costar/target/elf.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/time.hpp"

namespace costar::target {

// Where a system's effects go: its machine, or a test.  Each call comes with
// the time it happened at, which may be later than the world's.
class Outside {
 public:
  virtual void send(Time at, std::string_view device, Frame frame) = 0;
  virtual void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) = 0;
  virtual void trace(Time at, std::string_view label, uint32_t value, std::string text) = 0;
  virtual void log(Time at, std::string_view text) = 0;

 protected:
  ~Outside() = default;
};

// A chip built from a BoardSpec, running a target ELF: core, bus, peripherals,
// and the clock they share.
//
// It runs ahead of the world up to a horizon, on its own clock.  Everything
// inside it happens at an exact time: a peripheral's deadline falls between
// two instructions, whatever slices it is run in.
class System final : private Chip {
 public:
  System(const BoardSpec& board, const ElfImage& firmware, Outside& outside, Time now = 0,
         const Catalog& types = catalog());
  ~System();

  // ── Running ─────────────────────────────────────────────────────────
  enum class Stop {
    Horizon,     // time reached the horizon
    Sent,        // a frame was sent during the last instruction: others may answer it
    Breakpoint,  // the core is about to execute an instruction with one
    Stopped,     // firmware ended, or did what a model can't
  };
  // Run until `horizon` at the latest.  An instruction that starts before the
  // horizon is executed, so now() may end up less than one cycle after it.
  Stop run(Time horizon);
  Time now() const override;
  // When something will happen by itself: now() if the core is awake, else
  // the next deadline or core timer (kNever: only the outside can wake it).
  Time next_event() const;
  bool stopped() const { return status_.has_value(); }
  // The status firmware ended with; nullopt while running.
  std::optional<int> status() const { return status_; }

  // The outside acts at now() (run to that time first).
  void receive(std::string_view device, Frame frame);
  void input(std::string_view device, uint32_t reg, uint32_t value);
  // Chip reset: cores and peripherals, not memory contents.
  void reset();

  // ── Parts ───────────────────────────────────────────────────────────
  Core& core() { return *core_; }
  Bus& bus() { return bus_; }
  const ElfImage& firmware() const { return firmware_; }
  Peripheral* find(std::string_view name) override;
  // Every peripheral's devices, in board order.
  std::vector<DeviceSpec> devices() const;

  // Everything that changes at run time: a snapshot of the machine.
  std::vector<uint8_t> save();
  void restore(std::span<const uint8_t> snapshot);

 private:
  struct Part {
    std::unique_ptr<Peripheral> peripheral;
    Time deadline = kNever;
  };

  // Chip, for the peripherals and the core.
  void set_irq(unsigned line, bool level) override { core_->set_irq(line, level); }
  void schedule(Peripheral& peripheral, Time at) override;
  bool dma_read(uint32_t address, std::span<uint8_t> to) override;
  bool dma_write(uint32_t address, std::span<const uint8_t> from) override;
  void set_core_clock(uint64_t hz) override;
  void request_reset() override;
  void send(std::string_view device, Frame frame) override;
  void set_output(std::string_view device, uint32_t reg, uint32_t value) override;
  void trace(std::string_view label, uint32_t value, std::string text) override;
  void log(std::string_view text) override;
  void stop(int status) override;
  void unsupported(std::string message) override;

  void run_deadlines();
  void find_next_deadline();
  Time time_at(uint64_t cycles) const;
  uint64_t cycles_until(Time at) const;  // rounded up: the first cycle not before `at`
  void rebase();
  Peripheral& owner_of(std::string_view device) const;
  void state(StateIo& io);

  Outside& outside_;
  ElfImage firmware_;
  Bus bus_;
  std::vector<Part> parts_;  // in board order
  std::unique_ptr<Core> core_;

  // Cycle `base_cycles_` starts at `base_time_`, and cycles take 1/hz_ s.
  uint64_t hz_;
  uint64_t base_cycles_ = 0;
  Time base_time_;
  Time next_deadline_ = kNever;
  bool sent_ = false;
  bool reset_requested_ = false;
  std::optional<int> status_;
};

}  // namespace costar::target
