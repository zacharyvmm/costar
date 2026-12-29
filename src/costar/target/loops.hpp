#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace costar::target {

// Loops that wait, and how to go round them many times at once.
//
//   while (!(UART->SR & TXE));      do { n--; } while (n != 0);
//
// Most firmware spends most of its time in such loops.  A core executes one
// turn of a loop and follows it with a LoopRecorder: which values decided
// where it went, and what became of registers and memory.  Each value is a sum
// of what was there when the turn began, so the recorder can tell whether every
// turn is like this one, with some values growing by the same step each time.
// If so it makes a Loop, which knows for how many turns that holds.  All but
// the last of these are then skipped: values with a step take it that many
// times, and the last one is executed, which leaves everything else as if all
// had been.
//
// Nothing else may happen meanwhile, so the core offers only the cycles until
// something may: an interrupt, a deadline, the end of its budget.

// What a turn finds somewhere: in a register, in memory or in a device.
struct Term {
  struct Part {
    uint16_t source;  // whose value counts,
    uint32_t factor;  // so many times
  };
  static constexpr unsigned kMostParts = 3;

  uint32_t value = 0;  // in the turn that was recorded, or that is about to begin
  uint8_t count = 0;
  std::array<Part, kMostParts> parts{};
};

// Between two terms, as unsigned or signed numbers.
enum class Relation : uint8_t { Equal, Below, Less };

// For how many turns a + k * a_step and b + k * b_step are related as in turn
// 0, at least; UINT64_MAX: for ever.
uint64_t turns_alike(Relation relation, uint32_t a, uint32_t a_step, uint32_t b, uint32_t b_step);

// A device's register that reads as `value` now, and as that plus `per_cycle`
// for each cycle later, for the next `cycles`.
struct SteadyRegister {
  uint32_t value;
  uint64_t cycles;
  uint32_t per_cycle = 0;
};

// What a Loop needs from its core.
class LoopHost {
 public:
  virtual uint32_t read_place(unsigned place) const = 0;
  virtual void write_place(unsigned place, uint32_t value) = 0;
  // Memory that the present mode may access without anybody noticing; nullptr: it isn't.
  virtual const uint8_t* readable(uint32_t address, unsigned size) const = 0;
  virtual uint8_t* writable(uint32_t address, unsigned size) const = 0;
  // nullopt: it can't be told, or reading it does something.  A core may give its
  // own registers here too, with `size` 0 and their number.
  virtual std::optional<SteadyRegister> steady(uint32_t address, unsigned size) const = 0;

 protected:
  ~LoopHost() = default;
};

struct Loop {
  struct Source {
    enum class Kind : uint8_t { Place, Memory, Device } kind;
    uint8_t size = 4;
    bool still = false;   // the turn is only like this with this very value
    uint32_t where = 0;   // the place, or an address
    uint32_t value = 0;   // in the recorded turn
    uint32_t step = 0;    // from one turn to the next
    uint32_t per_cycle = 0;
    uint64_t at = 0;      // cycles into the turn at which a device is read
  };
  struct Guard {
    Relation relation;
    Term a, b;
  };
  struct Store {
    uint32_t address;
    unsigned size;
  };

  uint64_t period = 0;  // cycles
  std::vector<Source> sources;
  std::vector<Guard> guards;  // turns are alike while these have the same outcome
  std::vector<Store> stores;

  // Goes round as often as it can within `cycles`, which must have room for one
  // more turn.  Returns the cycles that took: 0 if it isn't possible now.
  uint64_t skip(LoopHost& host, uint64_t cycles) const;
  // How many turns are like the recorded one from here on, of `most`; 0 if that can't be told.
  uint64_t turns(const LoopHost& host, uint64_t most) const;

 private:
  bool stores_by_two_names(const LoopHost& host) const;
};

// Follows one turn, an instruction at a time.  Any step it can't follow makes
// it give up: failed().
class LoopRecorder {
 public:
  bool failed() const { return failed_; }
  // Whether memory is still as the turn has left it, if others could write to it meanwhile.
  bool holds(const LoopHost& host) const;
  void fail() { failed_ = true; }

  // Places are registers, or anything else of the core that instructions use.
  static constexpr unsigned kPlaces = 64;
  Term read(unsigned place, uint32_t value);
  void write(unsigned place, const Term& term);
  // Whether the turn read it before writing it.
  bool is_source(unsigned place) const { return places_[place].source != kNoSource; }

  // Memory.
  Term load(uint32_t address, unsigned size, uint32_t value);
  void store(uint32_t address, unsigned size, const Term& term);
  // A device's register, read `at` cycles into the turn.
  Term load_device(uint32_t address, unsigned size, const SteadyRegister& found, uint64_t at);

  static Term constant(uint32_t value) { return {.value = value}; }
  Term add(const Term& a, const Term& b) { return sum(a, b, 1); }
  Term subtract(const Term& a, const Term& b) { return sum(a, b, ~0u); }
  Term times(const Term& a, uint32_t factor);
  // For what isn't a sum: then the term has to be the same in every turn.
  uint32_t still(const Term& term);
  // The turn goes on like this only while the relation has the same outcome.
  void guard(Relation relation, const Term& a, const Term& b);

  // The turn is over after `period` cycles.
  std::optional<Loop> finish(uint64_t period);

 private:
  static constexpr uint16_t kNoSource = 0xFFFF;
  static constexpr size_t kMostSources = 96, kMostCells = 64, kMostGuards = 256;
  struct Place {
    bool known = false;
    uint16_t source = kNoSource;
    Term now;
  };
  struct Cell {
    uint32_t address;
    unsigned size;
    bool stored;
    uint16_t source;
    Term now;
  };

  Term source(Loop::Source source);
  Term sum(const Term& a, const Term& b, uint32_t b_factor);
  Cell* find_cell(uint32_t address, unsigned size);
  void end_with(uint16_t source, const Term& last);

  std::array<Place, kPlaces> places_{};
  std::vector<Cell> cells_;
  std::vector<Loop::Source> sources_;
  std::vector<Loop::Guard> guards_;
  bool failed_ = false;
};

// A loop, and when what was recorded of it still holds.
struct KnownLoop {
  struct Code {
    uint32_t first, last;
  };
  Loop loop;
  uint32_t head = 1;           // the instruction before which a turn begins
  uint64_t mode = 0;           // the core's, in whatever way it numbers what instructions depend on
  uint64_t code_version = 0;   // the core's count of changes to code
  bool changes_masks = false;  // of interrupts
  std::vector<Code> code;      // that is executed, by page

  // The instruction in [first, last] is part of it.
  void add_code(uint32_t first, uint32_t last);
};

// A place in the code that a core came by several times in a row, and what it
// knows about the loop there.
struct MetLoop {
  uint32_t at = 1;  // an instruction's address (odd: none)
  unsigned visits = 0;
  uint64_t last_visit = 0;
  // Not every loop can be skipped: how many visits to wait before it is tried
  // again, and the next time.
  static constexpr unsigned kFirstRest = 4, kLongestRest = 4096;
  unsigned rest = 0, next_rest = kFirstRest;

  std::optional<KnownLoop> known;
  uint64_t checked = 0;  // the core's count of changes to memory protection when that allowed a turn
  unsigned misses = 0;   // times in a row that no turn could be skipped
  // How many turns usually remain after those that could be: the ones that find
  // what the loop waited for.
  uint16_t last_turns = 0;
  // Times in a row that there was no room to save more than trying costs, as in the
  // short slices of a board on a wire that takes no time.  No more than the longest rest.
  static constexpr unsigned kLeastRoom = 24;  // cycles
  static constexpr uint16_t kUsuallyCramped = 16, kLongestCrampedRest = 64;
  uint16_t cramped = 0;

  void learn(KnownLoop loop, uint64_t protection_version) {
    known = std::move(loop);
    checked = protection_version;
    misses = 0;
  }
  // After Loop::skip() with room for `turns`.
  void tried(bool skipped, uint64_t turns) {
    const bool no_room = turns < 2 || turns * known->loop.period < kLeastRoom;
    if (!no_room) cramped = 0;
    else if (cramped < kLongestCrampedRest) ++cramped;
    if (skipped) {
      misses = 0;
      next_rest = kFirstRest;
      rest = last_turns;
    } else if (turns >= 2) {
      // Trying takes as long as some hundred instructions.
      const bool shorter = (last_turns + 1) * known->loop.period <= 200;
      if (misses == 0 && last_turns < 3 && shorter) ++last_turns;
      if (++misses == 4) failed();
    }
    if (cramped > kUsuallyCramped) rest = std::max<unsigned>(rest, cramped);
  }
  void failed() {
    known.reset();
    visits = misses = 0;
    rest = next_rest;
    if (next_rest < kLongestRest) next_rest *= 2;
  }
  // Before it is tried again, compared with the first time.
  unsigned caution() const { return next_rest / kFirstRest; }
  // Something else came first, which says nothing about the loop.
  void interrupted() { rest = next_rest; }
};

class MetLoops {
 public:
  // The core is at `at` once more.  nullptr: it's not time to try anything.
  MetLoop* visit(uint32_t at, uint64_t now) {
    MetLoop& met = slot(at);
    if (met.at != at) {
      met = {};
      met.at = at;
    }
    const bool soon = now - met.last_visit < kSoon;
    met.last_visit = now;
    if (met.rest != 0) {
      --met.rest;
      return nullptr;
    }
    if (met.known) return &met;
    met.visits = soon ? met.visits + 1 : 1;
    return met.visits > kUsual ? &met : nullptr;
  }
  // The core has gone round the loop at `at` for long.  nullptr: that's hopeless.
  MetLoop* visit_long(uint32_t at) {
    if (is_hopeless(at)) return nullptr;
    MetLoop& met = slot(at);
    if (met.at != at) {
      met = {};
      met.at = at;
    }
    return &met;
  }
  // It failed so often that nobody should come here any more.
  bool is_hopeless(uint32_t at) const { return slot(at).at == at && slot(at).next_rest == MetLoop::kLongestRest; }
  void forget() { loops_.fill({}); }

 private:
  static constexpr uint64_t kSoon = 10'000;  // cycles
  static constexpr unsigned kUsual = 2;
  MetLoop& slot(uint32_t at) { return loops_[at / 2 % loops_.size()]; }
  const MetLoop& slot(uint32_t at) const { return loops_[at / 2 % loops_.size()]; }
  std::array<MetLoop, 64> loops_{};
};

}  // namespace costar::target
