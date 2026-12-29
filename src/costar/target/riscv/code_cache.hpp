#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

#include "costar/target/bus.hpp"
#include "costar/target/riscv/decode.hpp"

namespace costar::target::riscv {

// What the interpreter does at a place that holds no executable instruction.
// These share the numbering of Op.
inline constexpr uint8_t kInstructionOps = static_cast<uint8_t>(Op::CmMva01s) + 1;
inline constexpr Op kNotDecoded = static_cast<Op>(kInstructionOps);         // decode it, then execute it
inline constexpr Op kEndOfPage = static_cast<Op>(kInstructionOps + 1);      // go to the next page
inline constexpr Op kBreakpointHere = static_cast<Op>(kInstructionOps + 2);
inline constexpr Op kTranslatedHere = static_cast<Op>(kInstructionOps + 3);  // enter translated code
// A branch back in a loop that may only wait; which one, Insn::rm says.
inline constexpr Op kWaitingHere = static_cast<Op>(kInstructionOps + 4);
inline constexpr unsigned kInterpreterOps = kInstructionOps + 5;

// The decoded instructions of one Bus page, one slot per halfword.
struct CodePage {
  static constexpr unsigned kSlots = Bus::kPageSize / 2;

  uint32_t address = 0;
  const uint8_t* memory = nullptr;  // of the page: nullptr while nothing in it is decoded
  unsigned stores = 0;              // to the page, since it was last empty
  // A 4-byte instruction in the last slot is never kept here, so execution
  // leaves the page through slot kSlots exactly.
  std::array<Insn, kSlots + 1> slots;

  void clear();
};

// Every decoded instruction, by address.  Pages are never freed, as the
// interpreter may be in the middle of one: they are cleared.
class CodeCache {
 public:
  // The page at `address`, whose bytes are at `memory`.
  CodePage& page(uint32_t address, const uint8_t* memory);
  bool holds(const uint8_t* memory) const { return by_memory_.contains(memory); }
  // Whether the page at `address` was decoded from other memory.
  bool is_other_at(uint32_t address, const uint8_t* memory) const;

  // [memory + offset, + size), in one page, was written.
  void written(const uint8_t* memory, uint32_t offset, uint32_t size);
  // Other memory may be seen at the page now.
  void remapped(uint32_t address, const uint8_t* memory);
  // Decode the instruction at `address` again when it is next executed.
  void forget(uint32_t address);
  void forget_all();

 private:
  void drop(CodePage& page);

  std::unordered_map<uint32_t, std::unique_ptr<CodePage>> pages_;
  // Aliases show the same memory at several addresses.
  std::unordered_map<const uint8_t*, std::vector<CodePage*>> by_memory_;
};

}  // namespace costar::target::riscv
