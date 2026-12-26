#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/debug_target.hpp"

namespace costar::target {

// A system whose past can be visited.  It keeps snapshots and what arrived
// from the outside; to go back is to restore a snapshot and run forward again,
// which leads through the same states.
//
//   History history(outside);
//   System system(board, elf, history);
//   history.start(system);
//
// The real outside sees every effect once: visiting the past repeats none.
// When the snapshots outgrow the limit, every other one is dropped, so the
// whole past stays, at the price of running further to get to a point in it.
class History final : public DebugTarget, public Outside {
 public:
  struct Limits {
    Time interval = milliseconds(1);  // between snapshots, to begin with
    size_t bytes = 256 << 20;
  };
  explicit History(Outside& outside) : History(outside, Limits{}) {}
  History(Outside& outside, Limits limits) : outside_(outside), limits_(limits), interval_(limits.interval) {}
  void start(System& system);

  // ── DebugTarget ─────────────────────────────────────────────────────
  System::Stop run(Time horizon) override;
  bool reversible() const override { return true; }
  bool step_back() override;
  System::Stop run_back() override;
  // What was recorded beyond now() no longer follows from now().
  void changed() override;

  // ── What arrives: use these instead of the System's ─────────────────
  void receive(std::string_view device, Frame frame);
  void input(std::string_view device, uint32_t reg, uint32_t value);

 private:
  struct Arrival {
    Time at;
    std::string device;
    std::optional<Frame> frame;  // nullopt: a register write
    uint32_t reg = 0, value = 0;
  };
  struct Snapshot {
    Time at;
    size_t arrivals;   // delivered before it
    uint64_t effects;  // had before it
    bool keep;         // a change by the debugger, which running again doesn't repeat
    std::vector<uint8_t> state;
  };

  // ── Outside ─────────────────────────────────────────────────────────
  void send(Time at, std::string_view device, Frame frame) override;
  void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) override;
  void trace(Time at, std::string_view label, uint32_t value, std::string text) override;
  void log(Time at, std::string_view text) override;
  bool is_new_effect();

  void arrive(Arrival arrival);
  void settle();
  void take_snapshot(bool keep);
  void thin_out();
  void go_to(size_t snapshot);
  size_t snapshot_before(Time at) const;
  System::Stop advance(Time horizon);
  size_t come_closer(size_t snapshot, Time end);
  std::optional<Time> last_instruction_before(Time end, Time from);

  Outside& outside_;
  Limits limits_;
  Time interval_;
  std::vector<Snapshot> snapshots_;  // by time; the first is where the past begins
  size_t bytes_ = 0;
  std::vector<Arrival> arrivals_;  // by time
  size_t next_arrival_ = 0;        // the first after now()
  uint64_t effects_ = 0;           // before now()
  uint64_t effects_shown_ = 0;     // to the outside
};

}  // namespace costar::target
