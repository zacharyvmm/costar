#include "costar/target/translate/tier.hpp"

#include <algorithm>
#include <cstring>

namespace costar::target::translate {

namespace {

constexpr uint32_t page_of(uint32_t address) { return address & ~(Bus::kPageSize - 1); }

// Huge if `at` is before `start`.
uint64_t offset_in(const uint8_t* start, const uint8_t* at) {
  return reinterpret_cast<uintptr_t>(at) - uint64_t{reinterpret_cast<uintptr_t>(start)};
}

std::span<const LibraryTable::Function> functions_of(const LibraryTable& table) {
  return {table.functions, table.function_count};
}

}  // namespace

Tier::Tier(const Bus& bus, std::shared_ptr<const Library> library)
    : context_{},
      bus_(bus),
      library_(std::move(library)),
      functions_(library_->table->function_count),
      runnable_(library_->table->function_count, &Tier::nothing) {
  context_.functions = runnable_.data();
  context_.find = &Tier::find;
  const auto made = functions_of(*library_->table).subspan(1);
  first_ = std::ranges::min(made, {}, &LibraryTable::Function::first).first;
  end_ = std::ranges::max(made, {}, &LibraryTable::Function::end).end;
  for (Context::Known& known : context_.known) known = {.address = 1, .function = 0};  // no instruction's
  std::ranges::fill(context_.patience, Context::kFirstPatience);
  find_pages();
  find_memories();
}

// ── Functions ─────────────────────────────────────────────────────────

Exit Tier::nothing(Context&, uint32_t pc, uint64_t left) { return {pc, left}; }

uint32_t Tier::find(Context& context, uint32_t address) {
  const Tier& tier = reinterpret_cast<const Tier&>(context);  // its first member
  const LibraryTable& table = *tier.library_->table;
  const std::span entries(table.entries, table.entry_count);
  const auto entry = std::ranges::lower_bound(entries, address, {}, &LibraryTable::Entry::address);
  const bool found = entry != entries.end() && entry->address == address;
  const uint32_t number = found ? entry->function : 0;
  context.known[address / 2 % Context::kKnown] = {address, number};
  return number;
}

bool Tier::same_as_memory(uint32_t first, uint32_t end) const {
  const auto holds_function = [&](const ElfImage::Segment& segment) {
    return first >= segment.address && end - segment.address <= segment.bytes.size();
  };
  const auto segment = std::ranges::find_if(library_->code, holds_function);
  if (segment == library_->code.end()) return false;
  while (first < end) {
    const uint32_t part = std::min(end, page_of(first) + Bus::kPageSize) - first;
    const uint8_t* memory = bus_.fetch(first, part);
    if (memory == nullptr || std::memcmp(memory, &segment->bytes[first - segment->address], part) != 0) return false;
    first += part;
  }
  return true;
}

bool Tier::verify(uint32_t number) {
  Function& function = functions_[number];
  const LibraryTable::Function& made = library_->table->functions[number];
  if (function.status == Status::Unverified) {
    function.status = same_as_memory(made.first, made.end) ? Status::Enabled : Status::Different;
  }
  const bool may_run = function.status == Status::Enabled && function.breakpoints == 0;
  if (may_run) runnable_[number] = made.code;
  return may_run;
}

bool Tier::enters(uint32_t pc) {
  const uint32_t number = find(context_, pc);
  return number != 0 && verify(number);
}

Exit Tier::run(uint32_t pc, uint64_t left) {
  const char here = 0;
  context_.stack_limit = reinterpret_cast<const char*>(reinterpret_cast<uintptr_t>(&here) - kStack);
  return context_.at(pc)(context_, pc, left);
}

// ── Changes ───────────────────────────────────────────────────────────

// Functions that overlap [first, end) have to be verified again.
bool Tier::drop(uint32_t first, uint32_t end) {
  // By address, but the last ones before may reach far.
  bool dropped = false;
  const auto made = functions_of(*library_->table);
  for (uint32_t number = 1; number < made.size(); ++number) {
    if (made[number].first >= end || made[number].end <= first) continue;
    functions_[number].status = Status::Unverified;
    runnable_[number] = &Tier::nothing;
    dropped = true;
  }
  return dropped;
}

bool Tier::written(const uint8_t* memory, uint32_t size) {
  bool dropped = false;
  for (const Pages& pages : pages_) {
    const uint64_t offset = offset_in(pages.memory, memory);
    if (offset >= pages.size) continue;
    const uint32_t first = pages.address + static_cast<uint32_t>(offset);
    dropped |= drop(first, first + size);
  }
  return dropped;
}

bool Tier::remapped(uint32_t page, const uint8_t* memory) {
  const auto seen_in = [&](const std::vector<Pages>& all) -> const uint8_t* {
    for (const Pages& pages : all) {
      if (page - pages.address < pages.size) return pages.memory + (page - pages.address);
    }
    return nullptr;
  };
  bool changed = false;
  const bool may_hold_functions = page >= page_of(first_) && page < end_;
  if (may_hold_functions && seen_in(pages_) != memory && drop(page, page + Bus::kPageSize)) {
    find_pages();
    changed = true;
  }
  const auto covers = [&](const auto& one) { return page - one->base < one->size; };
  const uint8_t* const open = memory == nullptr ? nullptr : directly_accessible(page);
  if (seen_in(memories_) != open && std::ranges::any_of(bus_.memories(), covers)) {
    find_memories();
    changed = true;
  }
  return changed;
}

void Tier::set_breakpoint(uint32_t address, bool on) {
  const auto made = functions_of(*library_->table);
  for (uint32_t number = 1; number < made.size(); ++number) {
    if (address < made[number].first || address >= made[number].end) continue;
    functions_[number].breakpoints += on ? 1 : -1u;
    runnable_[number] = &Tier::nothing;
  }
}

// ── Pages ─────────────────────────────────────────────────────────────

void Tier::find_pages() {
  pages_.clear();
  uint64_t done = 0;  // pages below this address
  for (const LibraryTable::Function& function : functions_of(*library_->table).subspan(1)) {
    const uint64_t end = uint64_t{page_of(function.end - 1)} + Bus::kPageSize;
    for (uint64_t at = std::max<uint64_t>(done, page_of(function.first)); at < end; at += Bus::kPageSize) {
      const auto page = static_cast<uint32_t>(at);
      const uint8_t* memory = bus_.fetch(page, Bus::kPageSize);
      if (memory == nullptr) continue;
      if (!pages_.empty()) {
        Pages& last = pages_.back();
        if (last.address + last.size == page && last.memory + last.size == memory) {
          last.size += Bus::kPageSize;
          continue;
        }
      }
      pages_.push_back({page, Bus::kPageSize, memory});
    }
    done = std::max(done, end);
  }
}

// Not where another core has a say: windows are for what needs no asking.
const uint8_t* Tier::directly_accessible(uint32_t page) const {
  const uint8_t* const read = bus_.direct_read(page, 1);
  const bool is_ram = bus_.fetch(page, 1) != nullptr && bus_.stores_reach(page);
  return is_ram && bus_.direct_write(page, 1) == nullptr ? nullptr : read;
}

void Tier::find_memories() {
  memories_.clear();
  for (const auto& memory : bus_.memories()) {
    bool goes_on = false;
    for (uint32_t offset = 0; offset < memory->size; offset += Bus::kPageSize) {
      const uint8_t* const own = memory->bytes.data() + offset;
      if (directly_accessible(memory->base + offset) != own) {
        goes_on = false;
        continue;
      }
      if (!goes_on) memories_.push_back({memory->base + offset, 0, own, memory->writable});
      memories_.back().size += Bus::kPageSize;
      goes_on = true;
    }
  }
}

bool Tier::holds(const uint8_t* page) const {
  return std::ranges::any_of(pages_, [&](const Pages& pages) { return offset_in(pages.memory, page) < pages.size; });
}

bool Tier::in_code(uint32_t address, uint32_t size) const {
  return std::ranges::any_of(pages_, [&](const Pages& pages) {
    return address < uint64_t{pages.address} + pages.size && pages.address < uint64_t{address} + size;
  });
}

bool Tier::may_run(const Allowed& allowed) const {
  for (const Pages& pages : pages_) {
    const uint32_t end = pages.address + pages.size - 1;
    for (uint32_t at = pages.address;;) {
      const Answer answer = allowed(at);
      if (!answer.allowed) return false;
      if (answer.last >= end) break;
      at = answer.last + 1;
    }
  }
  return true;
}

// ── Windows ───────────────────────────────────────────────────────────

Window Tier::window_for_loads(const Allowed& allowed) {
  const Window read_only = window(false, false, allowed);
  return read_only.count[0] != 0 ? read_only : window(true, false, allowed);
}

// Adds [address, + size), at `memory`, to runs_, without the code in it if it
// is for stores.
void Tier::add_run(uint32_t address, uint32_t size, bool stores, const uint8_t* memory) {
  if (stores) {
    const auto split_at = [&](const uint8_t* code, uint32_t code_size) {
      const uint64_t from = offset_in(memory, code), to = from + code_size;  // `from` is huge if it is before
      if (from >= size && offset_in(code, memory) >= code_size) return false;
      const uint32_t before = from < size ? static_cast<uint32_t>(from) : 0;
      const uint64_t after = std::min<uint64_t>(size, to);
      if (before != 0) add_run(address, before, stores, memory);
      if (after < size) add_run(address + static_cast<uint32_t>(after), size - static_cast<uint32_t>(after), stores, memory + after);
      return true;
    };
    for (const Pages& pages : pages_) {
      if (split_at(pages.memory, pages.size)) return;
    }
    for (const uint8_t* page : held_) {
      if (split_at(page, Bus::kPageSize)) return;
    }
  }
  if (!runs_.empty() && runs_.back().address + runs_.back().size == address) {
    runs_.back().size += size;
  } else {
    runs_.push_back({address, size});
  }
}

Window Tier::window(bool writable, bool stores, const Allowed& allowed, std::optional<uint32_t> around) {
  Window largest{};
  for (const Pages& memory : memories_) {
    if (memory.writable != writable || memory.size <= largest.count[0]) continue;
    if (around && *around - memory.address >= memory.size) continue;
    runs_.clear();
    const auto host = [&](uint32_t address) { return const_cast<uint8_t*>(memory.memory) + (address - memory.address); };
    const uint32_t end = memory.address + (memory.size - 1);
    for (uint32_t at = memory.address;;) {
      const Answer answer = allowed(at);
      const uint32_t last = std::min(answer.last, end);
      if (answer.allowed) add_run(at, last - at + 1, stores, host(at));
      if (last == end) break;
      at = last + 1;
    }
    for (const Range& run : runs_) {
      if (run.size <= largest.count[0] || (around && *around - run.address >= run.size)) continue;
      largest = {.host = host(run.address), .base = run.address, .count = {run.size, run.size / 2, run.size / 4}};
    }
  }
  return largest;
}

}  // namespace costar::target::translate
