#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/debug_target.hpp"

namespace costar::target {

// A target whose past can be visited.  It keeps snapshots; to go back is to
// restore one and run forward again, which leads through the same states.
//
// When the snapshots outgrow the limit, every other one is dropped, so the
// whole past stays, at the price of running further to get to a point in it.
class ReversibleTarget : public DebugTarget {
 public:
  struct Limits {
    Time interval = milliseconds(1);  // between snapshots, to begin with
    size_t bytes = 256 << 20;
  };

  bool reversible() const override { return true; }
  bool step_back() override;
  System::Stop run_back() override;
  // What was recorded beyond now() no longer follows from now().
  void changed() override;

 protected:
  // Where a run is.  Above 1 GHz, the time alone doesn't say.
  struct Position {
    Time at;
    uint64_t cycles;
    auto operator<=>(const Position&) const = default;
  };
  Position position() const { return {now(), cycles()}; }

  explicit ReversibleTarget(Limits limits) : limits_(limits), interval_(limits.interval) {}
  System::Stop go(Time horizon, uint64_t pause) override;
  // The past begins now.
  void begin();

  // Everything that run() changes, and the reverse.
  virtual std::vector<uint8_t> save() = 0;
  virtual void restore(std::span<const uint8_t> saved) = 0;
  // As go(), with what is known to arrive meanwhile.
  virtual System::Stop advance(Time horizon, uint64_t pause = System::kNoPause) = 0;
  // now() is followed by another future than the one that was visited.
  virtual void forget_future() = 0;
  // Whether the core has an instruction to execute now.
  virtual bool executes() const { return system().idle_cycles() == 0; }

 private:
  struct Snapshot {
    Position at;
    bool keep;  // a change by the debugger, which running again doesn't repeat
    std::vector<uint8_t> state;
  };

  // Towards a position ahead.  It may stop before, as go() does.
  System::Stop go_towards(Position to);
  void take_snapshot(bool keep);
  void thin_out();
  void go_to(size_t snapshot) { restore(snapshots_[snapshot].state); }
  size_t snapshot_before(Position end) const;
  size_t come_closer(size_t snapshot, Position end);
  std::optional<Position> last_instruction_before(Position end, Time from);

  Limits limits_;
  Time interval_;
  std::vector<Snapshot> snapshots_;  // in order; the first is where the past begins
  size_t bytes_ = 0;
};

// The past of a system that runs alone: also what arrived from the outside.
//
//   History history(outside);
//   System system(board, elf, history);
//   history.start(system);
//
// The real outside sees every effect once: visiting the past repeats none.
class History final : public ReversibleTarget, public Outside {
 public:
  explicit History(Outside& outside) : History(outside, Limits{}) {}
  History(Outside& outside, Limits limits) : ReversibleTarget(limits), outside_(outside) {}
  void start(System& system);

  // ── What arrives: use these instead of the System's ─────────────────
  void receive(std::string_view device, Frame frame, uint32_t flags = 0);
  void input(std::string_view device, uint32_t reg, uint32_t value);

 private:
  struct Arrival {
    Position at;
    std::string device;
    std::optional<Frame> frame;  // nullopt: a register write
    uint32_t reg = 0, value = 0;
    uint32_t flags = 0;          // the frame's
  };

  std::vector<uint8_t> save() override;
  void restore(std::span<const uint8_t> saved) override;
  System::Stop advance(Time horizon, uint64_t pause) override;
  void forget_future() override;

  // ── Outside ─────────────────────────────────────────────────────────
  void send(Time at, std::string_view device, Frame frame) override { send_flagged(at, device, std::move(frame), 0); }
  void send_flagged(Time at, std::string_view device, Frame frame, uint32_t flags) override;
  void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) override;
  void trace(Time at, std::string_view label, uint32_t value, std::string text) override;
  void log(Time at, std::string_view text) override;
  void drive_pins(Time at, std::string_view device, const PinDrive& drive) override;
  bool pins_wired(std::string_view device) const override { return outside_.pins_wired(device); }
  uint32_t medium_of(std::string_view device) const override { return outside_.medium_of(device); }
  bool is_new_effect();

  void arrive(Arrival arrival);
  void settle();

  Outside& outside_;
  std::vector<Arrival> arrivals_;  // in order
  uint64_t next_arrival_ = 0;      // the first after now()
  uint64_t effects_ = 0;           // before now()
  uint64_t effects_shown_ = 0;     // to the outside
};

}  // namespace costar::target
