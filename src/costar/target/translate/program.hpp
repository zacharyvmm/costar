#pragma once

#include <bitset>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "costar/target/elf.hpp"

namespace costar::target::translate {

// The registers of State that a translated function keeps in local variables.
using RegisterSet = std::bitset<96>;

// One instruction as the translator sees it: C++ that executes it, and what it
// does to registers and control flow.
struct Instruction {
  enum class Flow : uint8_t {
    Next,
    Jump,          // to `target`
    Call,          // to `target`, which returns to the next instruction
    CallRegister,  // to State::pc
    JumpRegister,  // to State::pc: a switch, or a tail call
    Return,        // to State::pc
    InCore,        // the core executes it, and goes on with the next one if nothing else happened
    Interpret,     // left to the interpreter, which goes on from there
  };

  uint32_t address = 0;
  uint8_t length = 0;
  // What the decoder has to know of the instructions before (Thumb: the IT
  // block), before this one and after it.  Code is only entered where it is 0.
  uint8_t mode = 0, next_mode = 0;
  Flow flow = Flow::Next;
  bool conditional = false;  // `flow` is taken only if the code says so, else the next instruction follows
  bool stops = false;        // it can raise an exception, or tell the core to look for interrupts
  bool waits = false;        // it jumps back to go round a loop that may do no more than wait or count
  bool partly = false;       // an exception may leave some of `writes` written
  uint32_t target = 0;
  uint32_t used = 0;  // the end of the bytes that it was made from, if that isn't its own
  std::vector<uint32_t> targets = {};  // where JumpRegister probably goes, if the code shows it
  RegisterSet reads = {};
  RegisterSet writes = {};
  RegisterSet maybe = {};     // those of `writes` that may stay as they were, even without an exception
  std::string code = {};      // an expression; @ stands for the cycles left before it
  // Some of `writes` can be found out later, from what the registers `from`
  // hold after the instruction: where the function is left.
  struct Later {
    RegisterSet registers, from;
    // Expressions with a member for each register; $ stands for the State to
    // look in.  One is small, for places that are rarely reached.
    std::string fast, small;
  };
  std::vector<Later> later = {};
};

// What the translator has to know about an instruction set.
class Frontend {
 public:
  virtual ~Frontend() = default;
  // The instruction at `address`, whose bytes `code` starts with.
  virtual Instruction decode(uint32_t address, std::span<const uint8_t> code, uint8_t mode) const = 0;
  // Whether the loop from `start` to the conditional jump back at `jump` may be
  // one that a core can skip (loops.hpp).  `code` starts at `start`, and holds the jump.
  virtual bool may_wait(uint32_t start, uint32_t jump, std::span<const uint8_t> code) const = 0;
  // The member of State with this number, as in "x[5]".
  virtual std::string register_name(size_t number) const = 0;
  // Of the function whose address a word of data holds; 0 if it can't be one.
  virtual uint32_t code_address(uint32_t word) const = 0;
  // What generated files begin with: includes and definitions.
  virtual std::string prelude() const = 0;
  // More files that the generated ones need.
  virtual std::vector<std::string> support() const { return {}; }
  // Every property of the core that the code depends on.
  virtual std::string configuration() const = 0;
};

// The C++ files made from a program, and how large it is.
struct Source {
  std::vector<std::string> files;
  size_t functions = 0, instructions = 0;
};

struct SourceOptions {
  size_t instructions_per_file = 2'000;
  unsigned longest_unchecked = 64;  // instructions between two looks at the cycles left
  // Where the program was, now and then.  If this isn't empty, only functions
  // that it was in are translated: most often first, up to `most_bytes` of them.
  std::vector<uint32_t> seen_at = {};
  uint32_t most_bytes = 0;
};

// Translates every function of `firmware` that has a symbol and is loaded
// where it runs, unless the options say less.  Exports a LibraryTable with this `key`.  No files: there is
// nothing to translate.
Source translate(const ElfImage& firmware, const Frontend& frontend, const std::string& key,
                 const SourceOptions& options = {});

}  // namespace costar::target::translate
