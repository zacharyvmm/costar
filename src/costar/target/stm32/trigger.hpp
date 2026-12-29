#pragma once

#include <algorithm>
#include <vector>

#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

// The trigger outputs that connect timers and EXTI lines to timers, ADCs and
// DACs inside the chip.
enum class Trigger : unsigned { Output, Capture1, Capture2, Capture3, Capture4, ExtiLine, Output2 };

// What a trigger output does.  A level changes one way at a time; an event is a pulse, which
// is over before anything else happens and so has both edges.  The values are those of
// EXTEN and JEXTEN in the ADCs.
enum Edges : unsigned { kRisingEdge = 1, kFallingEdge = 2, kPulse = kRisingEdge | kFallingEdge };

class TriggerListener {
 public:
  // Whether the listener's registers have it react to this.  Sources ask, so that a timer
  // needs to be scheduled only for triggers that do something.
  virtual bool listens(const TriggerSource& source, Trigger what, unsigned line) const = 0;
  // The listener picks the edges that it reacts to.
  virtual void triggered(const TriggerSource& source, Trigger what, unsigned line, Edges edges) = 0;

 protected:
  ~TriggerListener() = default;
};

// Listeners connect once, when the board is built.  One whose clock is off hears nothing.
class TriggerSource {
 public:
  template <class Part>
  void add_listener(Part& part) {
    listeners_.push_back({&part, &part});
    part.triggered_by(*this);
  }
  // A listener is about to change what it listens to: what is past is not for it.
  virtual void listeners_change() {}
  // It has.
  virtual void listeners_changed() {}

 protected:
  ~TriggerSource() = default;

  bool heard(Trigger what, unsigned line = 0) const {
    return std::ranges::any_of(listeners_, [&](const Listener& to) { return hears(to, what, line); });
  }
  void fire(Trigger what, Edges edges, unsigned line = 0) {
    for (const Listener& to : listeners_) {
      if (hears(to, what, line)) to.listener->triggered(*this, what, line, edges);
    }
  }

 private:
  struct Listener {
    TriggerListener* listener;
    const Model* part;
  };
  bool hears(const Listener& to, Trigger what, unsigned line) const {
    return to.part->works() && to.listener->listens(*this, what, line);
  }

  std::vector<Listener> listeners_;
};

}  // namespace costar::target::stm32
