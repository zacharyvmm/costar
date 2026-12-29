#pragma once

#include <cstdint>
#include <functional>
#include <queue>
#include <variant>
#include <vector>

#include "costar/gpio_wires.hpp"
#include "costar/time.hpp"
#include "costar/wires.hpp"

namespace costar {

inline constexpr uint32_t kEveryMachine = ~0u;
// The world itself: what follows for machines is scheduled for each.
inline constexpr uint32_t kNoMachine = ~0u - 1;

// Something the world does at a virtual time.
struct HostEvent {
  // A scenario injection, say.  Actions are numbered in the order they were
  // scheduled: a world built again gives each the same number.
  struct Action {
    std::function<void()> run;
    uint64_t number;
  };
  struct PlantStep {
    uint32_t plant;
  };
  // Model::wake().
  struct ModelTimer {
    uint32_t model;
    uint32_t part;
    uint32_t timer;
    uint64_t start;
  };
  // Set the bits `mask` of a register to those of `value`.
  struct RegisterChange {
    Endpoint to;
    uint32_t reg;
    uint32_t mask;
    uint32_t value;
  };
  // A GPIO wire's new level reaches one of its pins, or its contacts bounce.
  struct PinLevel {
    uint32_t wire;
    uint32_t pin;
    Level level;
    bool bounce;
    uint64_t change;  // which of the changes that reach this pin it is part of
  };
  // CanBus::step().
  struct CanStep {
    uint32_t bus;
  };
  using What = std::variant<Action, Delivery, PlantStep, ModelTimer, RegisterChange, PinLevel, CanStep>;

  Time at;
  uint64_t sequence;
  uint32_t machine;  // the only one it touches, or kEveryMachine or kNoMachine
  What what;
};

// The world's events.  Events at the same time run in the order they were
// scheduled.
class EventQueue {
 public:
  void schedule(Time at, uint32_t machine, HostEvent::What what);
  // kNever: none.
  Time next_time() const { return heap_.empty() ? kNever : heap_.front().at; }
  HostEvent take_next();

  // From now on, also know when the next event for each of `machines` is.
  void track(size_t machines);
  // The next event for `machine` alone, and the next for all of them.  Only
  // when tracked.
  Time next_for(uint32_t machine) const { return earliest(times_[machine + 1]); }
  Time next_for_every() const { return earliest(times_[0]); }

  // For snapshots: what is waiting, in no particular order, and the reverse.
  const std::vector<HostEvent>& waiting() const { return heap_; }
  uint64_t next_sequence() const { return next_sequence_; }
  void restore(std::vector<HostEvent> events, uint64_t next_sequence);

 private:
  using Times = std::priority_queue<Time, std::vector<Time>, std::greater<>>;

  static bool later(const HostEvent& a, const HostEvent& b) {
    return a.at != b.at ? a.at > b.at : a.sequence > b.sequence;
  }
  static Time earliest(const Times& times) { return times.empty() ? kNever : times.top(); }
  // Null: nobody has to know.
  Times* times_of(uint32_t machine) {
    if (times_.empty() || machine == kNoMachine) return nullptr;
    return &times_[machine == kEveryMachine ? 0 : machine + 1];
  }

  std::vector<HostEvent> heap_;
  uint64_t next_sequence_ = 0;
  std::vector<Times> times_;  // of the events for every machine, then for each; empty: not tracked
};

}  // namespace costar
