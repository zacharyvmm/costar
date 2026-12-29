#pragma once

#include <cstdint>
#include <cstring>

// What translated code and the core that runs it agree on.  Generated files
// include this, compiled by whatever compiler the user has, so it is plain
// data and function pointers.
namespace costar::target::translate {

struct Context;

// Where execution goes on after a translated function: an address, and why.
struct Exit {
  uint64_t where;  // the address of the next instruction, and one of the flags below
  uint64_t left;   // cycles left at that point
};
// The instruction at the address raised an exception, and hasn't been counted.
inline constexpr uint64_t kTrapped = uint64_t{1} << 32;
// The core has to look for interrupts and requests before going on.
inline constexpr uint64_t kLeave = uint64_t{1} << 33;
// The address begins a loop that only waits, and has done so for a while: the
// core may know a shorter way (loops.hpp).
inline constexpr uint64_t kWaits = uint64_t{1} << 34;

// Runs from `pc`, one of the function's entries, with `left` cycles to go.
// Registers are in Context::state, except while it runs.  A function returns
// where its last instruction went.  That is its caller's next instruction,
// usually: any other address, or a flag, unwinds the host's stack until the
// core takes over.
using Code = Exit (*)(Context&, uint32_t pc, uint64_t left);

// Memory that loads and stores may use directly.
struct Window {
  uint8_t* host;
  uint32_t base;
  // How many aligned accesses fit, by the logarithm of their size.  None: closed.
  uint32_t count[3];
};

// What a load or store that isn't in a window did.
enum class Outcome : uint32_t { Done, Leave, Trapped };
struct Loaded {
  uint32_t value;
  Outcome outcome;
};

struct Context {
  void* state;  // the core's registers: ops.hpp's State
  Window ram;    // read and written
  Window stack;  // where the stack pointer is: perhaps protection keeps it apart from the rest
  Window rom;    // only read
  // By number.  Those that may not run now are a function that returns at once.
  const Code* functions;
  const char* stack_limit;  // a function entered with the host's stack below this returns at once

  // Recently called addresses, and the number of their function.
  struct Known {
    uint32_t address;
    uint32_t function;
  };
  static constexpr uint32_t kKnown = 512;
  Known known[kKnown];

  // By where a loop that waits begins: after how many turns it says so.
  static constexpr uint32_t kLoops = 64, kFirstPatience = 128;
  uint32_t patience[kLoops];
  uint32_t& patience_at(uint32_t address) { return patience[address / 2 % kLoops]; }

  // ── The core ────────────────────────────────────────────────────────
  // `pc` is the instruction doing it, and `left` the cycles left before it.
  void* core;
  Loaded (*load)(Context&, uint32_t address, uint32_t how, uint32_t pc, uint64_t left);
  Outcome (*store)(Context&, uint32_t address, uint32_t how, uint32_t value, uint32_t pc, uint64_t left);
  // `count` words, one after the other, for one instruction.
  Outcome (*load_block)(Context&, uint32_t address, uint32_t* values, uint32_t count, uint32_t pc, uint64_t left);
  Outcome (*store_block)(Context&, uint32_t address, const uint32_t* values, uint32_t count, uint32_t pc, uint64_t left);
  // Executes one instruction, with the registers in `state`.
  Exit (*execute)(Context&, uint32_t pc, uint64_t left);
  void (*raise)(Context&, uint32_t cause, uint32_t value);
  // Of the Arm cores: the registers that mask interrupts and those that tell
  // the mode, by MRS's number; and whether a store-exclusive will succeed.
  uint32_t (*read_special)(Context&, uint32_t number);
  Outcome (*write_mask)(Context&, uint32_t number, uint32_t value, uint32_t pc, uint64_t left);
  uint32_t* exclusive;
  bool other_cores;  // may spoil that: the core has to do it
  // The number of the function with this entry, 0 if there is none.
  uint32_t (*find)(Context&, uint32_t address);

  Code at(uint32_t address) {
    const Known& recent = known[address / 2 % kKnown];
    if (recent.address == address) [[likely]] return functions[recent.function];
    return functions[find(*this, address)];
  }
};

// Everything a translated library exports: one of these, named costar_translation.
struct LibraryTable {
  struct Function {
    Code code;
    uint32_t first, end;  // it was made from the bytes in [first, end)
  };
  struct Entry {
    uint32_t address;
    uint32_t function;
  };
  const char* key;
  uint32_t function_count, entry_count;
  const Function* functions;  // by number: 0 is none
  const Entry* entries;       // by address
};

template <class T>
inline constexpr unsigned kLogSize = sizeof(T) == 4 ? 2 : sizeof(T) == 2 ? 1 : 0;

inline bool is_in(const Window& window, uint32_t address) { return address - window.base < window.count[0]; }

[[gnu::always_inline]] inline uint8_t* host_address(const Window& window, uint32_t offset) {
  uint8_t* const address = window.host + offset;
  if (address == nullptr) __builtin_unreachable();  // so it isn't compared with nullptr again
  return address;
}

// The host's address of an aligned T in `window`, else nullptr.
template <class T>
[[gnu::always_inline]] inline uint8_t* find_aligned(const Window& window, uint32_t address) {
  constexpr unsigned kLog = kLogSize<T>;
  const uint32_t offset = address - window.base;
  // Misaligned ones have a high bit set after the rotation.
  const uint32_t index = kLog == 0 ? offset : offset >> kLog | offset << (32 - kLog);
  return index < window.count[kLog] ? host_address(window, offset) : nullptr;
}

// The same for `words` words.
[[gnu::always_inline]] inline uint8_t* find_block(const Window& window, uint32_t address, uint32_t words) {
  const uint32_t offset = address - window.base;
  const uint32_t index = offset >> 2 | offset << 30;
  return uint64_t{index} + words <= window.count[2] ? host_address(window, offset) : nullptr;
}

}  // namespace costar::target::translate
