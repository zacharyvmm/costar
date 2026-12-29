#include "costar/target/arm/cache_check.hpp"

#include <algorithm>
#include <bit>
#include <format>

namespace costar::target::arm {

namespace {

// Calls visit(address, bytes) for each line in [address, address + size), with
// a bit for each of its bytes there.
template <class Visit>
void for_each_line(uint32_t address, uint32_t size, Visit visit) {
  while (size != 0) {
    const uint32_t offset = address % CacheCheck::kLineSize;
    const uint32_t count = std::min(size, CacheCheck::kLineSize - offset);
    const uint32_t bytes = (count == 32 ? ~0u : (1u << count) - 1) << offset;
    visit(address, bytes);
    address += count;
    size -= count;
  }
}

}  // namespace

CacheCheck::Line* CacheCheck::find(uint32_t address) {
  const auto page = pages_.find(address & ~(kPageSize - 1));
  return page == pages_.end() ? nullptr : &page->second[address % kPageSize / kLineSize];
}

// A buffer is reported by its first line.
bool CacheCheck::first_time(uint32_t address, Wrong wrong) {
  Line& here = line(address);
  if ((here.said & wrong) != 0) return false;
  here.said |= wrong;
  const Line* const before = find(address - kLineSize);
  return before == nullptr || (before->said & wrong) == 0;
}

std::optional<std::string> CacheCheck::core_read(uint32_t address, uint32_t size, Policy policy) {
  if (policy == Policy::Uncached) return std::nullopt;
  std::optional<std::string> problem;
  for_each_line(address, size, [&](uint32_t at, uint32_t bytes) {
    Line& read = line(at);
    read.cached = 1;
    if ((read.older & bytes) == 0 || !first_time(at, kReadsOld)) return;
    problem = std::format("the core reads 0x{:08x}, which DMA wrote while the data cache may have held its older value: "
                          "invalidate it between the two (SCB_InvalidateDCache_by_Addr)", at);
  });
  return problem;
}

void CacheCheck::core_write(uint32_t address, uint32_t size, Policy policy, uint32_t pc) {
  if (policy == Policy::Uncached) return;
  for_each_line(address, size, [&](uint32_t at, uint32_t bytes) {
    Line& written = line(at);
    written.older &= ~bytes;
    if (policy == Policy::WriteBackAllocate) written.cached = 1;
    if (policy == Policy::WriteThrough || written.cached == 0) return;
    written.newer |= bytes;
    written.writer = pc;
  });
}

std::optional<std::string> CacheCheck::dma_read(uint32_t address, uint32_t size) {
  std::optional<std::string> problem;
  for_each_line(address, size, [&](uint32_t at, uint32_t bytes) {
    const Line* const read = find(at);
    if (read == nullptr || (read->newer & bytes) == 0 || !first_time(at, kMissesNew)) return;
    const uint32_t first = (at & ~(kLineSize - 1)) + static_cast<uint32_t>(std::countr_zero(read->newer & bytes));
    problem = std::format("DMA reads 0x{:08x}, but what the core wrote there (the line last at pc 0x{:08x}) may still "
                          "be in its data cache: clean it first (SCB_CleanDCache_by_Addr)", first, read->writer);
  });
  return problem;
}

std::optional<std::string> CacheCheck::dma_write(uint32_t address, uint32_t size) {
  std::optional<std::string> problem;
  for_each_line(address, size, [&](uint32_t at, uint32_t bytes) {
    Line* const written = find(at);
    if (written == nullptr || written->cached == 0) return;
    const bool may_be_evicted = written->newer != 0;
    written->older |= bytes;
    written->newer &= ~bytes;
    if (!may_be_evicted || !first_time(at, kIsOverwritten)) return;
    problem = std::format("DMA writes 0x{:08x}, in a line that the core wrote to (last at pc 0x{:08x}) and didn't clean: "
                          "when the data cache evicts it, what DMA wrote is lost", at, written->writer);
  });
  return problem;
}

void CacheCheck::maintain(Line& line, Upkeep upkeep) {
  line.newer = 0;
  if (upkeep != Upkeep::Clean) line.cached = line.older = 0;
}

void CacheCheck::by_address(Upkeep upkeep, uint32_t address) {
  if (Line* const found = find(address)) maintain(*found, upkeep);
}

void CacheCheck::by_set_and_way(Upkeep upkeep, uint32_t value) {
  if ((value & 0xE) != 0) return;  // there is only level 1
  const uint32_t set = value / kLineSize % sets_, way = value >> 30;
  uint8_t& done = ways_done_[static_cast<size_t>(upkeep)][set];
  done |= static_cast<uint8_t>(1u << way);
  if (done != (1u << kWays) - 1) return;
  done = 0;
  for (auto& [address, page] : pages_) {
    for (uint32_t n = 0; n < kLines; ++n) {
      if ((address / kLineSize + n) % sets_ == set) maintain(page[n], upkeep);
    }
  }
}

void CacheCheck::reset() {
  pages_.clear();
  ways_done_ = {};
}

}  // namespace costar::target::arm
