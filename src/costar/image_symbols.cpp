#include "costar/image_symbols.hpp"

#include <algorithm>
#include <stdexcept>

namespace costar {

namespace {

// The image's memory as the firmware left it.  AddressSanitizer may have
// poisoned what lies between its variables.
[[gnu::no_sanitize("address")]] void copy_bytes(volatile uint8_t* to, const volatile uint8_t* from, size_t size) {
  for (size_t i = 0; i < size; ++i) to[i] = from[i];
}

}  // namespace

void ImageSymbols::add(std::string_view name, Symbol symbol) {
  if (name.empty()) return;
  std::vector<Symbol>& same = symbols_[std::string(name)];
  if (std::ranges::find(same, symbol.address, &Symbol::address) == same.end()) same.push_back(symbol);
}

Symbol ImageSymbols::symbol(std::string_view name) const {
  const auto found = symbols_.find(std::string(name));
  if (found == symbols_.end()) {
    throw std::invalid_argument(file_ + (symbols_.empty() ? " is stripped: it has no symbols"
                                                          : " has no variable or function " + std::string(name) +
                                                                " (the compiler drops unused ones)"));
  }
  if (found->second.size() > 1) {
    throw std::invalid_argument(file_ + " has several symbols named " + std::string(name));
  }
  return found->second.front();
}

const ImageSymbols::Range* ImageSymbols::find(uint64_t address, size_t size) const {
  const auto range = std::ranges::find_if(loaded_, [&](const Range& r) { return address >= r.begin && address < r.end; });
  return range == loaded_.end() || size > range->end - address ? nullptr : &*range;
}

bool ImageSymbols::read(uint64_t address, std::span<uint8_t> to) const {
  if (find(address, to.size()) == nullptr) return false;
  copy_bytes(to.data(), reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(address)), to.size());
  return true;
}

bool ImageSymbols::can_write(uint64_t address, size_t size) const {
  const Range* range = find(address, size);
  return range != nullptr && range->writable;
}

bool ImageSymbols::write(uint64_t address, std::span<const uint8_t> from) {
  if (!can_write(address, from.size())) return false;
  copy_bytes(reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(address)), from.data(), from.size());
  return true;
}

}  // namespace costar
