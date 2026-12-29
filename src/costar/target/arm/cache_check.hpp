#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>

#include "costar/target/state_io.hpp"

namespace costar::target::arm {

// Finds firmware that shares memory with a DMA controller through the
// Cortex-M7's data cache and doesn't clean or invalidate it.  Memory itself is
// always up to date here, so such firmware works; on a chip it works or not
// depending on which lines happen to be evicted.
//
// For each byte that the core reached through the cache this knows whether
// the cache may hold something newer than memory (the core wrote it) or
// older (DMA did).  Lines are never evicted, as nothing says when a chip
// would.
class CacheCheck {
 public:
  static constexpr uint32_t kLineSize = 32;
  enum class Policy : uint8_t { Uncached, WriteThrough, WriteBack, WriteBackAllocate };
  enum class Upkeep : uint8_t { Clean, Invalidate, CleanAndInvalidate };

  // `size` is the data cache's; it has 4 ways.
  explicit CacheCheck(uint32_t size) : sets_(size / kLineSize / kWays) {}

  // Each returns what is wrong with the access, if it is and wasn't said
  // about this line or the one before it.
  std::optional<std::string> core_read(uint32_t address, uint32_t size, Policy policy);
  void core_write(uint32_t address, uint32_t size, Policy policy, uint32_t pc);
  std::optional<std::string> dma_read(uint32_t address, uint32_t size);
  std::optional<std::string> dma_write(uint32_t address, uint32_t size);

  void by_address(Upkeep upkeep, uint32_t address);
  void by_set_and_way(Upkeep upkeep, uint32_t value);
  void reset();
  void state(StateIo& io) { io(pages_, ways_done_); }

 private:
  static constexpr uint32_t kWays = 4, kPageSize = 1024, kLines = kPageSize / kLineSize, kMaxSets = 512;
  enum Wrong : uint32_t { kReadsOld = 1, kMissesNew = 2, kIsOverwritten = 4 };
  struct Line {
    uint32_t newer, older;  // than memory, a bit for each byte
    uint32_t cached;        // may be in the cache
    uint32_t writer;        // the last instruction that wrote to it
    uint32_t said;          // which Wrongs were reported
  };
  using Page = std::array<Line, kLines>;

  Line* find(uint32_t address);
  Line& line(uint32_t address) { return pages_[address & ~(kPageSize - 1)][address % kPageSize / kLineSize]; }
  bool first_time(uint32_t address, Wrong wrong);
  static void maintain(Line& line, Upkeep upkeep);

  uint32_t sets_;
  std::map<uint32_t, Page> pages_;
  // Which ways an operation by set was done for: only once it was for all of
  // them is it known to have reached a line.
  std::array<std::array<uint8_t, kMaxSets>, 3> ways_done_{};
};

}  // namespace costar::target::arm
