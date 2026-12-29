#include "costar/target/sharing.hpp"

#include <algorithm>

namespace costar::target {

void Sharing::add(Bus::Memory& memory) {
  const int8_t first = !memory.writable ? kEverybody : strict_ ? kFree : kNobody;
  memory.uses.reserve(memory.size / Bus::kPageSize);
  for (uint32_t offset = 0; offset < memory.size; offset += Bus::kPageSize) {
    memory.uses.push_back({.bytes = memory.bytes.data() + offset, .address = memory.base + offset,
                           .writable = memory.writable, .owner = first});
  }
  memories_.push_back(&memory);
}

// ── Asking ────────────────────────────────────────────────────────────

Bus::Held Sharing::ask(Bus::PageUse& use, unsigned lane, bool write, bool has_turn) {
  const bool mine = use.owner == static_cast<int8_t>(lane) || use.owner == kFree;
  if (mine || (use.owner == kEverybody && !write)) return Bus::Held::No;
  if (!has_turn) return Bus::Held::Turn;
  if (!use.writable) return Bus::Held::No;  // the store is for a flash controller, or a fault
  if (use.owner == kNobody) {  // so nobody can be ahead with it
    give(use, static_cast<int8_t>(lane));
    return Bus::Held::No;
  }
  if (use.owner == kInTurns) {
    used(use, lane, write);
    return Bus::Held::No;
  }
  // Another core's, or everybody's to read: from now on it is used in turns.
  if (use.patience < 10) ++use.patience;
  use.streak = use.reads = 0;
  use.last_user = static_cast<uint8_t>(lane);
  wish(use, kInTurns);
  return in_epoch_ ? Bus::Held::Epoch : Bus::Held::No;
}

bool Sharing::free_for_dma(Bus::PageUse& use, bool write) {
  if (!in_epoch_ || use.owner == kInTurns || use.owner == kFree || use.owner == kNobody) return true;
  if (use.owner == kEverybody && !write) return true;
  wish(use, kInTurns);
  return false;
}

// A page that one core has used many times in a row is given to it, and one
// that is only read to everybody.  Whoever wants it back has to wait, so this
// takes longer each time that was a mistake.
void Sharing::used(Bus::PageUse& use, unsigned lane, bool write) {
  constexpr uint32_t kStreak = 32, kReads = 256;
  if (use.last_user != lane) use.streak = 0;
  use.last_user = static_cast<uint8_t>(lane);
  use.reads = write ? 0 : use.reads + 1;
  if (++use.streak >= kStreak << use.patience) {
    wish(use, static_cast<int8_t>(lane));
  } else if (use.reads >= kReads << use.patience) {
    wish(use, kEverybody);
  }
}

void Sharing::wish(Bus::PageUse& use, int8_t owner) {
  if (!in_epoch_) return give(use, owner);
  // Someone who waits for it goes before someone who would only like to have it.
  const auto other = std::ranges::find(wishes_, &use, &Wish::use);
  if (other == wishes_.end()) {
    wishes_.push_back({&use, owner});
  } else if (owner == kInTurns) {
    other->owner = owner;
  }
}

void Sharing::end_epoch() {
  in_epoch_ = false;
  for (const Wish& wish : wishes_) give(*wish.use, wish.owner);
  wishes_.clear();
}

void Sharing::give(Bus::PageUse& use, int8_t owner) {
  use.owner = owner;
  use.streak = use.reads = 0;
  for (Bus* bus : views_) show(use, *bus);
}

// ── Showing ───────────────────────────────────────────────────────────

template <class Function>
void Sharing::at_each_address(const Bus& bus, const Bus::PageUse& use, Function function) const {
  if (bus.page(use.address).use == &use) function(use.address);
  for (const Bus::Alias& alias : bus.aliases_) {
    const uint32_t address = alias.base + (use.address - alias.target);
    if (use.address - alias.target < alias.size && bus.page(address).use == &use) function(address);
  }
}

void Sharing::show(const Bus::PageUse& use, Bus& bus) {
  const auto lane = static_cast<int8_t>(bus.lane_);
  const bool mine = use.owner == lane || use.owner == kFree;
  const bool readable = mine || use.owner == kEverybody;
  // A core looks after the code it has decoded itself, but others' stores have to be reported to it.
  const bool holds_others_code = (use.code & ~(1u << bus.lane_)) != 0;
  const bool writable = mine && use.writable && !use.monitored && !holds_others_code;
  uint8_t* const read = readable ? use.bytes : nullptr;
  uint8_t* const write = writable ? use.bytes : nullptr;
  at_each_address(bus, use, [&](uint32_t address) {
    Bus::Page& page = bus.page_to_change(address);
    if (page.read == read && page.write == write) return;
    page.read = read;
    page.write = write;
    bus.showing_ = true;
    bus.changed(address, Bus::kPageSize);
    bus.showing_ = false;
  });
}

void Sharing::mark_code(Bus::PageUse& use, unsigned lane) {
  const auto bit = static_cast<uint8_t>(1u << lane);
  if (!use.writable || (use.code & bit) != 0) return;
  use.code |= bit;
  for (Bus* bus : views_) show(use, *bus);
}

void Sharing::monitor(Bus::PageUse& use) {
  if (!use.writable || use.monitored) return;
  use.monitored = true;
  for (Bus* bus : views_) show(use, *bus);
}

// ── Stores ────────────────────────────────────────────────────────────

void Sharing::written(const Bus::PageUse& use, uint32_t offset, uint32_t size, const Bus& seen_by) {
  for (Bus* bus : views_) {
    const uint64_t first = bus->reserved_, end = first + bus->reserved_size_;
    bool told = bus == &seen_by;  // it tells its core itself
    at_each_address(*bus, use, [&](uint32_t address) {
      const uint64_t from = uint64_t{address} + offset;
      if (bus != storing_ && from < end && first < from + size) bus->reserved_size_ = 0;
      if (told) return;
      told = true;
      bus->changed(address + offset, size);
    });
  }
}

void Sharing::state(StateIo& io) {
  io(in_epoch_);
  wishes_.resize(io.count(wishes_.size()));
  for (Wish& wish : wishes_) {
    uint32_t memory = 0, page = 0;
    for (uint32_t n = 0; n < memories_.size() && !io.restoring(); ++n) {
      const std::vector<Bus::PageUse>& uses = memories_[n]->uses;
      if (wish.use < uses.data() || wish.use >= uses.data() + uses.size()) continue;
      memory = n;
      page = static_cast<uint32_t>(wish.use - uses.data());
    }
    io(memory, page, wish.owner);
    wish.use = &memories_.at(memory)->uses.at(page);
  }
  for (Bus::Memory* memory : memories_) {
    if (!memory->writable) continue;
    for (Bus::PageUse& use : memory->uses) {
      io(use.owner, use.monitored, use.last_user, use.patience, use.streak, use.reads);
      if (!io.restoring()) continue;
      for (Bus* bus : views_) show(use, *bus);
    }
  }
}

}  // namespace costar::target
