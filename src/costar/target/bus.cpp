#include "costar/target/bus.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace costar::target {

namespace {

uint32_t get(const uint8_t* from, unsigned width) {
  uint32_t value = 0;
  for (unsigned i = 0; i < width; ++i) value |= static_cast<uint32_t>(from[i]) << (8 * i);
  return value;
}

void put(uint8_t* to, uint32_t value, unsigned width) {
  for (unsigned i = 0; i < width; ++i) to[i] = static_cast<uint8_t>(value >> (8 * i));
}

bool overlap(uint32_t a, uint32_t a_size, uint32_t b, uint32_t b_size) {
  return a < uint64_t{b} + b_size && b < uint64_t{a} + a_size;
}

}  // namespace

const Bus::Leaf Bus::kEmptyLeaf{};

Bus::Bus() : table_(1u << (32 - kPageBits - kLeafBits), &kEmptyLeaf) {}

// ── Building ──────────────────────────────────────────────────────────

void Bus::add_memory(std::string name, uint32_t base, uint32_t size, bool writable, uint8_t fill) {
  if (size == 0 || base % kPageSize != 0 || size % kPageSize != 0 || uint64_t{base} + size > uint64_t{1} << 32) {
    throw std::invalid_argument(std::format("memory {}: base and size must be multiples of {}", name, kPageSize));
  }
  for (const auto& other : memories_) {
    if (overlap(base, size, other->base, other->size)) {
      throw std::invalid_argument(std::format("memories {} and {} overlap", other->name, name));
    }
  }
  Memory& memory = *memories_.emplace_back(std::make_unique<Memory>(
      Memory{std::move(name), base, size, writable, std::vector<uint8_t>(size, fill)}));
  for (uint32_t offset = 0; offset < size; offset += kPageSize) {
    uint8_t* bytes = memory.bytes.data() + offset;
    page_to_change(base + offset) = {bytes, writable ? bytes : nullptr};
  }
}

void Bus::add_peripheral(uint32_t base, uint32_t size, Peripheral& peripheral) {
  if (size == 0 || uint64_t{base} + size > uint64_t{1} << 32) {
    throw std::invalid_argument(std::format("peripheral {}: bad size", peripheral.name()));
  }
  for (const Range& other : ranges_) {
    if (overlap(base, size, other.base, other.size)) {
      throw std::invalid_argument(
          std::format("peripherals {} and {} overlap", other.peripheral->name(), peripheral.name()));
    }
  }
  const auto after = std::ranges::upper_bound(ranges_, base, {}, &Range::base);
  ranges_.insert(after, {base, size, &peripheral});
}

void Bus::map_alias(uint32_t base, uint32_t target, uint32_t size) {
  if ((base | target | size) % kPageSize != 0) throw std::invalid_argument("an alias must cover whole pages");
  for (uint32_t offset = 0; offset < size; offset += kPageSize) {
    page_to_change(base + offset) = Page(page(target + offset));
  }
  std::erase_if(aliases_, [&](const Alias& a) { return a.base == base && a.size <= size; });
  aliases_.push_back({base, target, size});
  changed(base, size);
}

Bus::Page& Bus::page_to_change(uint32_t address) {
  const Leaf*& entry = table_[address >> (kPageBits + kLeafBits)];
  if (entry == &kEmptyLeaf) entry = leaves_.emplace_back(std::make_unique<Leaf>()).get();
  Leaf& leaf = const_cast<Leaf&>(*entry);  // every leaf but the shared empty one is ours
  return leaf[(address >> kPageBits) & ((1u << kLeafBits) - 1)];
}

Bus::Memory* Bus::memory(std::string_view name) const {
  const auto it = std::ranges::find_if(memories_, [&](const auto& m) { return m->name == name; });
  return it == memories_.end() ? nullptr : it->get();
}

// ── Access ────────────────────────────────────────────────────────────

void Bus::replace_peripheral(const Peripheral& peripheral, Peripheral& by) {
  for (Range& range : ranges_) {
    if (range.peripheral == &peripheral) range.peripheral = &by;
  }
}

std::vector<std::pair<uint32_t, Peripheral*>> Bus::peripherals() const {
  std::vector<std::pair<uint32_t, Peripheral*>> all;
  for (const Range& range : ranges_) all.emplace_back(range.base, range.peripheral);
  return all;
}

const Bus::Range* Bus::range(uint32_t address) const {
  if (ranges_.empty()) return nullptr;
  if (const Range& last = ranges_[last_range_]; address - last.base < last.size) return &last;
  const auto after = std::ranges::upper_bound(ranges_, address, {}, &Range::base);
  if (after == ranges_.begin()) return nullptr;
  const Range& found = *std::prev(after);
  if (address - found.base >= found.size) return nullptr;
  last_range_ = static_cast<size_t>(&found - ranges_.data());
  return &found;
}

// Memory answers for itself also what it can't do, such as a write to flash.
bool Bus::is_elsewhere(uint32_t address, unsigned width) const {
  if (elsewhere_ == nullptr) return false;
  const auto known = [&](uint32_t at) { return direct_read(at, 1) != nullptr || range(at) != nullptr; };
  return !known(address) && !known(address + width - 1);
}

bool Bus::read(uint32_t address, unsigned width, uint32_t& value) {
  if (const uint8_t* memory = direct_read(address, width)) {
    value = get(memory, width);
    return true;
  }
  if (const Range* io = range(address)) {
    if (address % width != 0) return false;
    value = io->peripheral->read(address - io->base, width);
    return true;
  }
  uint8_t bytes[4];  // unaligned, across two pages
  if (!read_block(address, {bytes, width})) return is_elsewhere(address, width) && elsewhere_->read(address, width, value);
  value = get(bytes, width);
  return true;
}

bool Bus::write(uint32_t address, unsigned width, uint32_t value) {
  if (uint8_t* memory = direct_write(address, width)) {
    put(memory, value, width);
    changed(address, width);
    return true;
  }
  if (const Range* io = range(address)) {
    if (address % width != 0) return false;
    io->peripheral->write(address - io->base, value, width);
    return true;
  }
  uint8_t bytes[4];
  put(bytes, value, width);
  return write_block(address, {bytes, width}) || (is_elsewhere(address, width) && elsewhere_->write(address, width, value));
}

bool Bus::read_block(uint32_t address, std::span<uint8_t> to) const {
  while (!to.empty()) {
    const size_t part = std::min<size_t>(to.size(), kPageSize - address % kPageSize);
    const uint8_t* from = direct_read(address, static_cast<uint32_t>(part));
    if (from == nullptr) return false;
    std::copy_n(from, part, to.begin());
    to = to.subspan(part);
    address += static_cast<uint32_t>(part);
  }
  return true;
}

bool Bus::copy_in(uint32_t address, std::span<const uint8_t> from, uint8_t* Page::* side) {
  const uint32_t start = address;
  while (!from.empty()) {
    const size_t part = std::min<size_t>(from.size(), kPageSize - address % kPageSize);
    uint8_t* to = direct(address, static_cast<uint32_t>(part), side);
    if (to == nullptr) break;
    std::copy_n(from.begin(), part, to);
    from = from.subspan(part);
    address += static_cast<uint32_t>(part);
  }
  if (address != start) changed(start, address - start);  // what was written stays, even if not all could be
  return from.empty();
}

bool Bus::write_block(uint32_t address, std::span<const uint8_t> from) { return copy_in(address, from, &Page::write); }
bool Bus::load(uint32_t address, std::span<const uint8_t> from) { return copy_in(address, from, &Page::read); }

std::optional<uint32_t> Bus::peek(uint32_t address, unsigned width) const {
  uint8_t bytes[4];
  if (read_block(address, {bytes, width})) return get(bytes, width);
  const Range* io = range(address);
  if (is_elsewhere(address, width)) return elsewhere_->peek(address, width);
  if (io == nullptr || address % width != 0) return std::nullopt;
  return io->peripheral->peek(address - io->base, width);
}

void Bus::state(StateIo& io) {
  for (const auto& memory : memories_) io.raw(memory->bytes.data(), memory->bytes.size());
  std::vector<Alias> aliases = aliases_;
  io(aliases);
  if (!io.restoring()) return;
  for (const Alias& alias : aliases) map_alias(alias.base, alias.target, alias.size);
  for (const auto& memory : memories_) changed(memory->base, memory->size);
}

}  // namespace costar::target
