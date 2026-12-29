#pragma once

#include <cstdint>
#include <vector>

#include "costar/target/bus.hpp"
#include "costar/target/state_io.hpp"

namespace costar::target {

// Which core of a chip may use which page of memory directly.
//
// The cores run one after the other on the host, each for as long as the
// others can't notice.  A page that only one core uses is that core's own, and
// one that nobody writes is everybody's: both are accessed without asking.  Any
// other page is used in turns: a core has to wait until the others have come as
// far, so that every load sees exactly the stores that came before it.
//
// Between two epochs all cores are at the same time.  In an epoch some are
// ahead, so a page can't pass from one to another there: whoever asks for it
// waits for the epoch's end.
//
// Everything here is decided by accesses in the order of virtual time, so it is
// the same however the cores are run.  What it is follows from the guest's
// program: a core that computes on its own data soon owns it.
class Sharing {
 public:
  // `strict`: the cores take turns after every instruction, so all memory is
  // everybody's at all times.
  explicit Sharing(bool strict) : strict_(strict) {}

  void add(Bus& bus) { views_.push_back(&bus); }
  void add(Bus::Memory& memory);

  // Between these, one core may be ahead of another.
  void begin_epoch() { in_epoch_ = true; }
  void end_epoch();

  // Whether core `lane` may access the page now.  `has_turn`: no other core
  // still has anything to do before.
  Bus::Held ask(Bus::PageUse& use, unsigned lane, bool write, bool has_turn);
  // The same for another bus master, which is always asked in turn.
  bool free_for_dma(Bus::PageUse& use, bool write);

  void mark_code(Bus::PageUse& use, unsigned lane);
  void monitor(Bus::PageUse& use);
  // The core whose instruction writes next; nullptr: something else.
  void storing(const Bus* by) { storing_ = by; }
  // Tell the other cores about a store that `seen_by` made.
  void written(const Bus::PageUse& use, uint32_t offset, uint32_t size, const Bus& seen_by);
  // Let the core have the direct accesses it may.
  void show(const Bus::PageUse& use, Bus& bus);

  void state(StateIo& io);

 private:
  // Owners that are no core.
  static constexpr int8_t kEverybody = -1;  // may read
  static constexpr int8_t kInTurns = -2;
  static constexpr int8_t kFree = -3;    // to read and write at any time
  static constexpr int8_t kNobody = -4;  // not used yet

  struct Wish {
    Bus::PageUse* use;
    int8_t owner;
  };
  void give(Bus::PageUse& use, int8_t owner);
  void wish(Bus::PageUse& use, int8_t owner);
  void used(Bus::PageUse& use, unsigned lane, bool write);
  bool visible(const Bus& bus, const Bus::PageUse& use, uint32_t address) const;
  template <class Function>
  void at_each_address(const Bus& bus, const Bus::PageUse& use, Function function) const;

  const bool strict_;
  bool in_epoch_ = false;
  std::vector<Bus*> views_;  // by core
  std::vector<Bus::Memory*> memories_;
  std::vector<Wish> wishes_;  // for the epoch's end
  const Bus* storing_ = nullptr;
};

}  // namespace costar::target
