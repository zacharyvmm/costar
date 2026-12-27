#include "costar/target/riscv/code_cache.hpp"

#include <algorithm>

namespace costar::target::riscv {

// Only `op` changes: a store may clear the slot of the instruction it is.
void CodePage::clear() {
  for (Insn& slot : slots) slot.op = kNotDecoded;
  slots[kSlots].op = kEndOfPage;
  stores = 0;
}

CodePage& CodeCache::page(uint32_t address, const uint8_t* memory) {
  std::unique_ptr<CodePage>& page = pages_[address];
  if (page == nullptr) {
    page = std::make_unique<CodePage>();
    page->address = address;
    page->clear();
  }
  if (page->memory != memory) {
    if (page->memory != nullptr) drop(*page);
    page->memory = memory;
    by_memory_[memory].push_back(page.get());
  }
  return *page;
}

void CodeCache::drop(CodePage& page) {
  const auto it = by_memory_.find(page.memory);
  std::erase(it->second, &page);
  if (it->second.empty()) by_memory_.erase(it);
  page.memory = nullptr;
  page.clear();
}

void CodeCache::written(const uint8_t* memory, uint32_t offset, uint32_t size) {
  const auto it = by_memory_.find(memory);
  if (it == by_memory_.end()) return;
  // Stores to a page with code are slow.  Data that merely shares the page, or
  // took the code's place, soon gets it back; code there is then decoded anew.
  constexpr unsigned kEnoughStores = 64;
  // Dropping a page removes it from this list, and the last one the list itself.
  std::vector<CodePage*>& pages = it->second;
  for (size_t index = pages.size(); index-- > 0;) {
    CodePage* page = pages[index];
    if (++page->stores >= kEnoughStores) {
      drop(*page);
      continue;
    }
    // A 4-byte instruction may begin one halfword earlier.
    const uint32_t first = offset / 2 == 0 ? 0 : offset / 2 - 1;
    const uint32_t last = (offset + size - 1) / 2;
    for (uint32_t slot = first; slot <= last; ++slot) page->slots[slot].op = kNotDecoded;
  }
}

bool CodeCache::is_other_at(uint32_t address, const uint8_t* memory) const {
  const auto it = pages_.find(address);
  return it != pages_.end() && it->second->memory != nullptr && it->second->memory != memory;
}

void CodeCache::remapped(uint32_t address, const uint8_t* memory) {
  const auto it = pages_.find(address);
  if (it == pages_.end()) return;
  CodePage& page = *it->second;
  if (page.memory != nullptr && page.memory != memory) drop(page);
}

void CodeCache::forget(uint32_t address) {
  const auto it = pages_.find(address & ~(Bus::kPageSize - 1));
  if (it != pages_.end()) it->second->slots[address % Bus::kPageSize / 2].op = kNotDecoded;
}

void CodeCache::forget_all() {
  for (const auto& [address, page] : pages_) page->clear();
}

}  // namespace costar::target::riscv
