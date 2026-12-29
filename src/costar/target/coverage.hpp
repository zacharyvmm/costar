#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <ostream>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

#include "costar/target/core.hpp"
#include "costar/target/elf.hpp"
#include "costar/target/line_table.hpp"
#include "costar/target/system.hpp"

namespace costar::target {

// Observers for Core::observe().  They see what the core executes and change
// nothing; a core without one runs at full speed.

// Which lines, functions and branches of the firmware were executed, and how
// often: the coverage of the very binary that ships, uninstrumented.
//
//   Coverage coverage;
//   system.core().observe(&coverage);
//   ... run ...
//   coverage.write_lcov(out, load_elf(file), load_line_table(file));
//
// The report is a tracefile for lcov, genhtml and what else reads it.  A
// line's count is that of its most executed instruction.  Its branches are its
// conditional branch instructions, each with the count of going on and of
// jumping, so an optimizing compiler's branches are not always the source's.
class Coverage final : public InstructionObserver {
 public:
  void executed(uint32_t pc, uint32_t next) override {
    Counts& counts = page_of(pc)[pc / 2 % kSlots];
    ++counts.executed;
    if (next == pc + 2) ++counts.next_after_2;
    if (next == pc + 4) ++counts.next_after_4;
  }

  uint64_t count(uint32_t pc) const;
  void clear() { pages_.clear(), page_ = nullptr; }
  // Add another run's counts, of the same binary.
  void add(const Coverage& other);
  // The counts as bytes, and adding them.
  std::vector<uint8_t> save() const;
  void add(std::span<const uint8_t> saved);
  void write_lcov(std::ostream& out, const ElfImage& firmware, const LineTable& lines) const;

 private:
  static constexpr uint32_t kSlots = 2048;  // instructions start at multiples of 2
  // The length of an instruction is left for the report to find out.
  struct Counts {
    uint64_t executed = 0, next_after_2 = 0, next_after_4 = 0;
    void operator+=(const Counts& other) {
      executed += other.executed, next_after_2 += other.next_after_2, next_after_4 += other.next_after_4;
    }
  };
  using Page = std::array<Counts, kSlots>;

  Page& page_of(uint32_t pc) {
    const uint32_t number = pc / (2 * kSlots);
    if (page_ == nullptr || number != page_number_) select_page(number);
    return *page_;
  }
  void select_page(uint32_t number);
  Counts counts(uint32_t pc) const;

  std::unordered_map<uint32_t, std::unique_ptr<Page>> pages_;
  Page* page_ = nullptr;  // the last one used
  uint32_t page_number_ = 0;
};

// Every instruction executed, as text: a line for each run of instructions
// that follow each other in memory, with the cycle it started in, its first
// and last address, and where that is:
//
//   1042 80000120-8000012e finish+0x0 main.c:27
//
// A line starts where the last one didn't lead by itself: a jump's target, or
// the handler of an exception or interrupt.  A run that is repeated at once, as
// in a loop, is one line that ends with how often: " x12".
//
// With several cores each has a trace, whose lines begin with the core's name.
// Those of all cores may go to the same `out`: System::keep_together() has them
// come in the order of virtual time.
class ExecutionTrace final : public InstructionObserver {
 public:
  ExecutionTrace(std::ostream& out, System& system, const LineTable& lines, size_t core = 0)
      : out_(out), system_(system), lines_(lines), core_(core) {}
  ~ExecutionTrace() { finish(); }

  void executed(uint32_t pc, uint32_t next) override;
  // Write what is still held back.
  void finish();

 private:
  struct Run {
    uint64_t started;
    uint32_t first, last;
    uint64_t times;
  };
  void end_run();
  void write(const Run& run);

  std::ostream& out_;
  System& system_;
  const LineTable& lines_;
  const size_t core_;
  std::optional<Run> run_;       // going on
  std::optional<Run> repeated_;  // the one before, which run_ may repeat
  uint32_t behind_ = 0;          // the address after the last instruction
};

// The instruction at the start of `code`, for an ELF machine: its length, and
// whether it is a branch that may or may not be taken.
struct InstructionShape {
  uint32_t length;
  bool conditional_branch;
};
InstructionShape shape_of(std::span<const uint8_t> code, uint16_t machine);

}  // namespace costar::target
