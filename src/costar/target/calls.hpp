#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "costar/debug_types.hpp"
#include "costar/target/image_file.hpp"
#include "costar/target/system.hpp"

namespace costar::target {

// The functions of a firmware, and what they are called with: read from the
// registers and the stack as its ABI has them (AAPCS, RISC-V ELF psABI), by the
// types in its debug information.
class Calls {
 public:
  explicit Calls(const Firmware& firmware);
  ~Calls();

  // Those that `pattern` names, by address: a name, with * and ? for any text and
  // any character, "module:" before it for one ELF's only, or an address.  The
  // compiler's own versions of a function (name.isra.0) go by its name.  Throws
  // std::invalid_argument if there are none.
  std::vector<const ElfImage::Symbol*> matching(std::string_view pattern) const;
  // The one that `address` is in; nullptr: none.  One without a size, as
  // assembly often has it, goes up to the next.
  struct Range {
    uint32_t begin, end;
    const ElfImage::Symbol* function;
  };
  const Range* range_at(uint32_t address) const;
  const ElfImage::Symbol* at(uint32_t address) const {
    const Range* range = range_at(address);
    return range == nullptr ? nullptr : range->function;
  }

  struct Value {
    std::string name;                 // the parameter's; empty: not known
    const DataType* type = nullptr;   // nullptr: not known
    std::vector<uint32_t> words = {}; // empty: it can't be told where it is
  };
  // While the first instruction of `function` is next, on core `core`.  Without
  // debug information, the registers that arguments are passed in, without a name.
  std::vector<Value> arguments(System& system, const ElfImage::Symbol& function, size_t core = 0) const;
  // As it returns; nullopt: nothing.
  std::optional<Value> result(System& system, const ElfImage::Symbol& function, size_t core = 0) const;
  // While the first instruction of `function` is next: returns from it at once, with
  // `value`, or with the float that it is.  What it says is why it can't, and then
  // nothing has changed; empty: it has.
  std::string leave(System& system, const ElfImage::Symbol& function, int64_t value, size_t core = 0) const;
  // What leave() would say, whatever the value.
  std::string why_stay(System& system, const ElfImage::Symbol& function, size_t core = 0) const;
  // What it says where Core::returns_to() is nullopt.
  static std::string no_caller(const ElfImage::Symbol& function);

  // As C has it: 5, "text", SENSOR_CHAN_ALL, 0x20000400 <my_sem>.
  std::string text(System& system, const Value& value, size_t core = 0) const;
  // "k_sem_take(sem=0x20000400 <my_sem>, timeout=...)"
  std::string text(System& system, const ElfImage::Symbol& function, const std::vector<Value>& arguments, size_t core = 0) const;
  // Whether `value` is `wanted`: a number, a string that it points to, or the
  // name of an enumerator or of what it points to.
  bool is(System& system, const Value& value, std::string_view wanted, size_t core = 0) const;

  // Registers with a part in calls, by their place in Core::registers().
  size_t stack_pointer() const { return riscv_ ? 2 : 13; }
  size_t return_address() const { return riscv_ ? 1 : 14; }  // while it has one: Core::returns_to()
  size_t first_argument() const { return riscv_ ? 10 : 0; }
  size_t program_counter() const { return riscv_ ? 32 : 15; }

  // 0x20000400 <my_sem+4>
  std::string place(uint32_t address) const;

 private:
  class Placer;
  // The latter only if it has the parameters of its declaration.
  std::optional<DebugTypes::Function> as_declared(const ElfImage::Symbol& function) const;
  std::optional<DebugTypes::Function> declaration(const ElfImage::Symbol& function) const;
  uint32_t abi_of(const ElfImage::Symbol& function) const;  // flags in its ELF's header

  const Firmware& firmware_;
  const bool riscv_;
  struct Module;
  std::vector<Range> ranges_;                     // by address
  std::vector<std::unique_ptr<Module>> modules_;  // one for each of firmware_.elfs
};

// Whether `text` is as `pattern` has it: * stands for any text, ? for any character.
bool matches_pattern(std::string_view text, std::string_view pattern);
// Whether a longer text can be that begins with `start`.
bool can_start(std::string_view start, std::string_view pattern);

}  // namespace costar::target
