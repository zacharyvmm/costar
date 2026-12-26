#pragma once

#include <vector>

#include "costar/target/peripheral.hpp"

namespace costar::target::stm32 {

// The trigger outputs that connect timers and EXTI lines to timers, ADCs and
// DACs inside the chip.
enum class Trigger : unsigned { Output, Capture1, Capture2, Capture3, Capture4, ExtiLine };

class TriggerSource;

class TriggerListener {
 public:
  // Whether the listener reacts to it now.  Sources ask, so that a timer needs
  // to be scheduled only for triggers that do something.
  virtual bool listens(const TriggerSource& source, Trigger what, unsigned line) const = 0;
  virtual void triggered(const TriggerSource& source, Trigger what, unsigned line) = 0;

 protected:
  ~TriggerListener() = default;
};

// Listeners connect once, when the board is built.
class TriggerSource {
 public:
  void add_listener(TriggerListener& listener) { listeners_.push_back(&listener); }
  // A listener is about to change what it listens to: what is past is not for it.
  virtual void listeners_change() {}
  // It has.
  virtual void listeners_changed() {}

 protected:
  ~TriggerSource() = default;

  bool heard(Trigger what, unsigned line = 0) const {
    for (const TriggerListener* listener : listeners_) {
      if (listener->listens(*this, what, line)) return true;
    }
    return false;
  }
  void fire(Trigger what, unsigned line = 0) {
    for (TriggerListener* listener : listeners_) {
      if (listener->listens(*this, what, line)) listener->triggered(*this, what, line);
    }
  }

 private:
  std::vector<TriggerListener*> listeners_;
};

}  // namespace costar::target::stm32
