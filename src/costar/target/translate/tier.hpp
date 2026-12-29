#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "costar/target/bus.hpp"
#include "costar/target/elf.hpp"
#include "costar/target/translate/runtime.hpp"

namespace costar::target::translate {

// Translated code that is ready to run, and the firmware it was made from.
// Several cores, on several threads, may share it.
struct Library {
  const LibraryTable* table;
  std::vector<ElfImage::Segment> code;  // the executable ones
  std::shared_ptr<void> loaded;         // keeps the shared library in memory
};

// One core's use of a Library: which of its functions may run now, and what
// memory they may use directly.  The core's interpreter executes everything
// else, and enters translated code where that has an entry.
class Tier {
 public:
  Tier(const Bus& bus, std::shared_ptr<const Library> library);
  Tier(const Tier&) = delete;
  Tier& operator=(const Tier&) = delete;

  // The core sets Context::state, core and the calls.
  Context& context() { return context_; }

  // Whether a function has an entry at `pc` and may run.
  bool enters(uint32_t pc);
  // Execute from `pc`, with fewer than `left` cycles.  If nothing was executed
  // the result is `pc` and `left`, and the interpreter has to go on from there.
  Exit run(uint32_t pc, uint64_t left);

  // [memory, + size), in one page of the Bus, was written.  True: a function
  // changed, and must not go on, though it may be running.
  bool written(const uint8_t* memory, uint32_t size);
  // Other memory may be seen at the page now.  True: it is, and that matters
  // to functions, as for written(), or to windows.
  bool remapped(uint32_t page, const uint8_t* memory);
  void set_breakpoint(uint32_t address, bool on);

  // Whether stores to the page have to be reported by written().
  bool holds(const uint8_t* page) const;
  // The interpreter has decoded code from this page: windows for stores leave it out.
  void hold(const uint8_t* page) { held_.push_back(page); }

  // ── What is allowed ─────────────────────────────────────────────────
  // Whether some kind of access is allowed at an address; the answer is the
  // same up to `last`.
  struct Answer {
    bool allowed;
    uint32_t last;
  };
  using Allowed = std::function<Answer(uint32_t address)>;
  // Whether all of the pages that hold functions may be executed.
  bool may_run(const Allowed& allowed) const;
  // Whether [address, + size) is in one of these pages.
  bool in_code(uint32_t address, uint32_t size) const;
  // The largest part of a writable memory that loads and stores may use, or
  // only loads.
  Window window_for_stores(const Allowed& allowed) { return window(true, true, allowed); }
  Window window_for_loads(const Allowed& allowed);
  // The part for both that `address` is in.  None if it isn't in one.
  Window window_around(uint32_t address, const Allowed& allowed) { return window(true, true, allowed, address); }

 private:
  enum class Status : uint8_t {
    Unverified,  // compare it with memory before it is entered
    Enabled,
    Different,  // memory holds something else
  };
  struct Function {
    Status status = Status::Unverified;
    uint32_t breakpoints = 0;
  };
  struct Range {
    uint32_t address, size;
  };
  // Next to each other, in the guest's memory and in the host's.
  struct Pages {
    uint32_t address, size;
    const uint8_t* memory;
    bool writable = false;
  };
  static constexpr uint32_t kStack = 128 * 1024;  // that translated code may use of the host's

  static uint32_t find(Context& context, uint32_t address);
  static Exit nothing(Context& context, uint32_t pc, uint64_t left);
  bool verify(uint32_t number);
  bool drop(uint32_t first, uint32_t end);
  void drop_all();
  void find_pages();
  void find_memories();
  const uint8_t* directly_accessible(uint32_t page) const;
  Window window(bool writable, bool stores, const Allowed& allowed, std::optional<uint32_t> around = {});
  void add_run(uint32_t address, uint32_t size, bool stores, const uint8_t* memory);
  bool same_as_memory(uint32_t first, uint32_t end) const;

  Context context_;
  const Bus& bus_;
  std::shared_ptr<const Library> library_;
  std::vector<Function> functions_;  // by number
  std::vector<Code> runnable_;       // what the context calls, by number
  uint32_t first_, end_;             // of the functions, all together
  std::vector<Pages> pages_;     // that hold functions
  std::vector<Pages> memories_;  // the Bus's, where nothing else is mapped over them
  std::vector<const uint8_t*> held_;
  std::vector<Range> runs_;  // of window(), kept for its memory
};

}  // namespace costar::target::translate
