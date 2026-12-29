#include "costar/target/loops.hpp"

#include <algorithm>
#include <bit>
#include <cstring>

namespace costar::target {

namespace {

constexpr uint64_t kForEver = UINT64_MAX;

// Turn 0 and those after it whose `value` + k * `step` stays in [low, high].
uint64_t turns_within(int64_t value, int64_t step, int64_t low, int64_t high) {
  if (step == 0) return kForEver;
  const int64_t room = step > 0 ? (high - value) / step : (value - low) / -step;
  return static_cast<uint64_t>(room) + 1;
}

// x with odd * x = 1 modulo 2^32.
uint32_t inverse(uint32_t odd) {
  uint32_t x = odd;  // right in the last 3 bits; each round doubles them
  for (int round = 0; round < 4; ++round) x *= 2 - odd * x;
  return x;
}

uint64_t turns_equal(uint32_t difference, uint32_t step) {
  if (step == 0) return kForEver;
  if (difference == 0) return 1;
  // The first k with difference + k * step = 0 modulo 2^32.
  const int even = std::countr_zero(step);
  if (std::countr_zero(difference) < even) return kForEver;
  const uint32_t k = (0 - (difference >> even)) * inverse(step >> even);
  return even == 0 ? k : k & ((1u << (32 - even)) - 1);
}

uint32_t get(const uint8_t* memory, unsigned size) {
  uint32_t value = 0;
  std::memcpy(&value, memory, size);
  return value;
}

bool overlap(uint32_t a, unsigned a_size, uint32_t b, unsigned b_size) { return a - b < b_size || b - a < a_size; }

}  // namespace

uint64_t turns_alike(Relation relation, uint32_t a, uint32_t a_step, uint32_t b, uint32_t b_step) {
  if (relation == Relation::Equal) return turns_equal(a - b, a_step - b_step);
  // As numbers without a limit, until one of them would wrap around.
  const bool is_signed = relation == Relation::Less;
  const auto number = [&](uint32_t bits) { return is_signed ? int64_t{static_cast<int32_t>(bits)} : int64_t{bits}; };
  const int64_t low = is_signed ? INT32_MIN : 0, high = is_signed ? INT32_MAX : UINT32_MAX;
  const int64_t a_step_wide = static_cast<int32_t>(a_step), b_step_wide = static_cast<int32_t>(b_step);
  const uint64_t unwrapped = std::min(turns_within(number(a), a_step_wide, low, high),
                                      turns_within(number(b), b_step_wide, low, high));
  const int64_t difference = number(a) - number(b), step = a_step_wide - b_step_wide;
  const uint64_t same_side = difference < 0 ? turns_within(difference, std::max<int64_t>(step, 0), INT64_MIN, -1)
                                            : turns_within(difference, std::min<int64_t>(step, 0), 0, INT64_MAX);
  return std::min(unwrapped, same_side);
}

// ── Skipping ──────────────────────────────────────────────────────────

uint64_t Loop::turns(const LoopHost& host, uint64_t most) const {
  constexpr size_t kMost = 96;
  std::array<uint32_t, kMost> ahead;  // of each source's value when it was recorded
  uint64_t turns = most;              // that are like the recorded one, for all that is known

  for (size_t n = 0; n < sources.size(); ++n) {
    const Source& source = sources[n];
    uint32_t now = 0;
    switch (source.kind) {
      case Source::Kind::Place: now = host.read_place(source.where); break;
      case Source::Kind::Memory: {
        const uint8_t* const memory = host.readable(source.where, source.size);
        if (memory == nullptr) return 0;
        now = get(memory, source.size);
        break;
      }
      case Source::Kind::Device: {
        const std::optional<SteadyRegister> found = host.steady(source.where, source.size);
        if (!found || found->per_cycle != source.per_cycle || found->cycles <= source.at) return 0;
        now = found->value + found->per_cycle * static_cast<uint32_t>(source.at);
        turns = std::min(turns, (found->cycles - source.at - 1) / period + 1);
        break;
      }
    }
    ahead[n] = now - source.value;
    if (source.still && ahead[n] != 0) return 0;
  }
  if (!stores.empty() && stores_by_two_names(host)) return 0;

  const auto value_of = [&](const Term& term) {
    uint32_t value = term.value;
    for (unsigned n = 0; n < term.count; ++n) value += term.parts[n].factor * ahead[term.parts[n].source];
    return value;
  };
  const auto step_of = [&](const Term& term) {
    uint32_t step = 0;
    for (unsigned n = 0; n < term.count; ++n) step += term.parts[n].factor * sources[term.parts[n].source].step;
    return step;
  };
  const auto holds = [](Relation relation, uint32_t a, uint32_t b) {
    if (relation == Relation::Equal) return a == b;
    return relation == Relation::Below ? a < b : static_cast<int32_t>(a) < static_cast<int32_t>(b);
  };
  for (const Guard& guard : guards) {
    const uint32_t a = value_of(guard.a), b = value_of(guard.b);
    if (holds(guard.relation, a, b) != holds(guard.relation, guard.a.value, guard.b.value)) return 0;
    turns = std::min(turns, turns_alike(guard.relation, a, step_of(guard.a), b, step_of(guard.b)));
  }
  return turns;
}

uint64_t Loop::skip(LoopHost& host, uint64_t cycles) const {
  const uint64_t most = cycles / period, alike = most < 2 ? 0 : turns(host, most);
  if (alike < 2) return 0;

  const uint64_t skipped = alike - 1;
  for (const Source& source : sources) {
    if (source.step == 0) continue;
    const uint32_t moved = source.step * static_cast<uint32_t>(skipped);
    if (source.kind == Source::Kind::Place) {
      host.write_place(source.where, host.read_place(source.where) + moved);
    } else if (source.kind == Source::Kind::Memory) {
      uint8_t* const memory = host.writable(source.where, source.size);
      const uint32_t value = get(memory, source.size) + moved;
      std::memcpy(memory, &value, source.size);
    }
  }
  return skipped * period;
}

// Whether something is stored where it can't be, or is also used at another
// address (Bus::map_alias), which the recorder took for something else.
bool Loop::stores_by_two_names(const LoopHost& host) const {
  for (const Store& store : stores) {
    const uint8_t* const memory = host.writable(store.address, store.size);
    if (memory == nullptr) return true;
    const auto is_there = [&](uint32_t address, unsigned size) {
      const uint8_t* const other = host.readable(address, size);
      return address != store.address && other != nullptr && other < memory + store.size && memory < other + size;
    };
    const bool twice =
        std::ranges::any_of(stores, [&](const Store& other) { return is_there(other.address, other.size); }) ||
        std::ranges::any_of(sources, [&](const Source& source) {
          return source.kind == Source::Kind::Memory && is_there(source.where, source.size);
        });
    if (twice) return true;
  }
  return false;
}

void KnownLoop::add_code(uint32_t first, uint32_t last) {
  constexpr uint32_t kPage = 1024;
  for (Code& known : code) {
    if (known.first / kPage != first / kPage) continue;
    known.first = std::min(known.first, first);
    known.last = std::max(known.last, last);
    return;
  }
  code.push_back({first, last});
}

// ── Recording ─────────────────────────────────────────────────────────

Term LoopRecorder::source(Loop::Source source) {
  if (sources_.size() == kMostSources) fail();
  if (failed_) return constant(source.value);
  sources_.push_back(source);
  return {.value = source.value, .count = 1, .parts = {{{static_cast<uint16_t>(sources_.size() - 1), 1}}}};
}

Term LoopRecorder::read(unsigned place, uint32_t value) {
  Place& at = places_[place];
  if (!at.known) {
    at.known = true;
    at.now = source({.kind = Loop::Source::Kind::Place, .where = place, .value = value});
    at.source = failed_ ? kNoSource : at.now.parts[0].source;
  }
  return at.now;
}

void LoopRecorder::write(unsigned place, const Term& term) {
  places_[place].known = true;
  places_[place].now = term;
}

// The one that is exactly there.  Others in the way: too hard.
LoopRecorder::Cell* LoopRecorder::find_cell(uint32_t address, unsigned size) {
  Cell* found = nullptr;
  for (Cell& cell : cells_) {
    if (cell.address == address && cell.size == size) {
      found = &cell;
    } else if (overlap(cell.address, cell.size, address, size)) {
      fail();
    }
  }
  return found;
}

Term LoopRecorder::load(uint32_t address, unsigned size, uint32_t value) {
  if (Cell* const cell = find_cell(address, size)) return cell->now;
  if (cells_.size() == kMostCells) fail();
  const Term term = source({.kind = Loop::Source::Kind::Memory, .size = static_cast<uint8_t>(size), .where = address, .value = value});
  if (failed_) return term;
  cells_.push_back({address, size, false, term.parts[0].source, term});
  return term;
}

void LoopRecorder::store(uint32_t address, unsigned size, const Term& term) {
  // A sum may not fit in fewer bytes.
  const Term stored = size == 4 ? term : constant(still(term) & ((1u << (8 * size)) - 1));
  if (Cell* const cell = find_cell(address, size)) {
    cell->stored = true;
    cell->now = stored;
    return;
  }
  if (cells_.size() == kMostCells) return fail();
  cells_.push_back({address, size, true, kNoSource, stored});
}

bool LoopRecorder::holds(const LoopHost& host) const {
  return std::ranges::all_of(cells_, [&](const Cell& cell) {
    const uint8_t* const memory = host.readable(cell.address, cell.size);
    return memory != nullptr && get(memory, cell.size) == cell.now.value;
  });
}

Term LoopRecorder::load_device(uint32_t address, unsigned size, const SteadyRegister& found, uint64_t at) {
  return source({.kind = Loop::Source::Kind::Device, .size = static_cast<uint8_t>(size), .where = address,
                 .value = found.value, .per_cycle = found.per_cycle, .at = at});
}

Term LoopRecorder::times(const Term& a, uint32_t factor) {
  Term result = a;
  result.value *= factor;
  for (unsigned n = 0; n < result.count; ++n) result.parts[n].factor *= factor;
  return result;
}

Term LoopRecorder::sum(const Term& a, const Term& b, uint32_t b_factor) {
  Term result = a;
  result.value += b.value * b_factor;
  for (unsigned n = 0; n < b.count; ++n) {
    const Term::Part part{b.parts[n].source, b.parts[n].factor * b_factor};
    const auto end = result.parts.begin() + result.count;
    const auto same = std::find_if(result.parts.begin(), end, [&](const Term::Part& p) { return p.source == part.source; });
    if (same != end) {
      same->factor += part.factor;
      if (same->factor == 0) *same = result.parts[--result.count];
    } else if (result.count < Term::kMostParts) {
      result.parts[result.count++] = part;
    } else {
      still(a);
      still(b);
      return constant(a.value + b.value * b_factor);
    }
  }
  return result;
}

uint32_t LoopRecorder::still(const Term& term) {
  for (unsigned n = 0; n < term.count; ++n) sources_[term.parts[n].source].still = true;
  return term.value;
}

void LoopRecorder::guard(Relation relation, const Term& a, const Term& b) {
  if (a.count == 0 && b.count == 0) return;
  if (guards_.size() == kMostGuards) return fail();
  guards_.push_back({relation, a, b});
}

// What the next turn finds at `source` is `last`: it has to be what this one
// found, and a step.
void LoopRecorder::end_with(uint16_t source, const Term& last) {
  Loop::Source& begun = sources_[source];
  const uint32_t step = last.value - begun.value;
  uint32_t own_factor = 0;
  for (unsigned n = 0; n < last.count; ++n) {
    if (last.parts[n].source == source) own_factor = last.parts[n].factor;
    else sources_[last.parts[n].source].still = true;  // the step depends on it
  }
  if (own_factor == 1) {
    begun.step = step;  // in 4 bytes: store() has it that no others are counted in
  } else if (own_factor == 0 && step == 0) {
    begun.still = true;  // it is always overwritten with this
  } else {
    fail();
  }
}

std::optional<Loop> LoopRecorder::finish(uint64_t period) {
  for (const Place& place : places_) {
    if (place.source != kNoSource) end_with(place.source, place.now);
  }
  for (const Cell& cell : cells_) {
    if (cell.source != kNoSource) end_with(cell.source, cell.now);
  }
  for (Loop::Source& source : sources_) {
    if (source.kind == Loop::Source::Kind::Device) source.step = source.per_cycle * static_cast<uint32_t>(period);
    if (source.still && source.step != 0) fail();
  }
  if (failed_ || period == 0) return std::nullopt;

  Loop loop;
  loop.period = period;
  loop.sources = std::move(sources_);
  const auto varies = [&](const Term& term) {
    return std::any_of(term.parts.begin(), term.parts.begin() + term.count,
                       [&](const Term::Part& part) { return !loop.sources[part.source].still; });
  };
  for (const Loop::Guard& guard : guards_) {
    if (varies(guard.a) || varies(guard.b)) loop.guards.push_back(guard);
  }
  for (const Cell& cell : cells_) {
    if (cell.stored) loop.stores.push_back({cell.address, cell.size});
  }
  return loop;
}

}  // namespace costar::target
