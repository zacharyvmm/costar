#pragma once

#include "costar/target/state_io.hpp"
#include "costar/time.hpp"

namespace costar {

class World;

// A model of the physical world around the machines (a vehicle, a room).
// World::add_plant() steps it periodically; it reads actuators and writes
// sensors through the machines' devices.
class Plant {
 public:
  virtual ~Plant() = default;
  virtual void step(Time now, World& world) = 0;
  // For World::save(): whether state() covers everything that changes.
  // Without it a seek replays the run instead of going to a saved point.
  virtual bool can_save() const { return false; }
  virtual void state(target::StateIo&) {}
};

}  // namespace costar
