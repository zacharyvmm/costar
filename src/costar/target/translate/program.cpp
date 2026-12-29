#include "costar/target/translate/program.hpp"

#include <algorithm>
#include <cstring>
#include <format>
#include <functional>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <utility>

namespace costar::target::translate {

namespace {

using Flow = Instruction::Flow;

// ── Functions ─────────────────────────────────────────────────────────

// Where an exit finds registers that it can find out later (Instruction::later).
// They are in groups, those of one that every instruction treats alike.  The
// place is the address of the instruction that set them last, or one of these,
// which are no instruction's:
constexpr uint32_t kKept = 1;      // in a variable of their own
constexpr uint32_t kInMemory = 3;  // unchanged since the registers were loaded
// In the address of an instruction: registers that Later::from names have been
// overwritten since, and are in variables of the group.
constexpr uint32_t kSaved = 1;
constexpr bool is_instruction(uint32_t place) { return place != kKept && place != kInMemory; }
// By group: every place that is possible.  If there are several, a variable tells.
using Places = std::vector<std::set<uint32_t>>;

// A run of instructions that is entered at the top only.
struct Block {
  std::vector<Instruction> instructions;
  std::vector<uint32_t> successors = {};    // reached with the registers still in local variables
  std::optional<uint32_t> resumes = {};     // reached after a call, with the registers in memory
  // Whether the cycles left are looked at here, and may be entered from outside.
  bool checkpoint = false;
  unsigned longest_path = 0;                // instructions to the next checkpoint, at most
  RegisterSet changed = {};                 // at the start: those that memory may not have
  RegisterSet needed = {};                  // at the start: those that must be in local variables
  Places places = {};                       // at the start
  std::vector<size_t> kept = {};            // groups that come from too many places: kept at the start

  uint32_t end() const { return instructions.back().address + instructions.back().length; }
};

struct Function {
  uint32_t address = 0, limit = 0;  // where the next one or its segment begins, at most
  std::string name = {};
  std::map<uint32_t, Block> blocks = {};
  uint32_t first = 0, end = 0;  // of its bytes
  size_t instructions = 0;
  bool checks_stack = false;    // the host's, when it is entered
  std::vector<RegisterSet> groups = {};  // of registers that may be found out later
  std::map<uint32_t, std::vector<const Instruction::Later*>> later = {};  // by address, and group; or nullptr

  RegisterSet grouped() const {
    RegisterSet all;
    for (const RegisterSet& group : groups) all |= group;
    return all;
  }
};

bool ends_block(const Instruction& instruction) { return instruction.flow != Flow::Next; }

bool goes_on(const Instruction& instruction) {
  switch (instruction.flow) {
    case Flow::Next:
    case Flow::Call:
    case Flow::CallRegister:
    case Flow::InCore: return true;
    default: return instruction.conditional;
  }
}

bool resumes(const Instruction& instruction) {
  return instruction.flow == Flow::Call || instruction.flow == Flow::CallRegister || instruction.flow == Flow::InCore;
}

// The bytes of `firmware` from `address` to the end of their segment.
std::span<const uint8_t> code_at(const ElfImage& firmware, uint32_t address) {
  for (const ElfImage::Segment& segment : firmware.segments) {
    const uint32_t offset = address - segment.address;
    if (segment.executable && offset < segment.bytes.size()) return std::span(segment.bytes).subspan(offset);
  }
  return {};
}

// By address: the functions that have a symbol and whose bytes are where they
// run.  Code that is copied to RAM has them elsewhere.
std::vector<Function> find_functions(const ElfImage& firmware) {
  std::map<uint32_t, Function> found;
  std::map<uint32_t, uint32_t> sizes;
  for (const ElfImage::Symbol& symbol : firmware.symbols) {
    if (symbol.kind != ElfImage::Symbol::Kind::Function || symbol.address % 2 != 0) continue;
    if (code_at(firmware, symbol.address).empty()) continue;
    found.try_emplace(symbol.address, Function{.address = symbol.address, .name = symbol.name});
    sizes[symbol.address] = std::max(sizes[symbol.address], symbol.size);
  }
  std::vector<Function> functions;
  for (auto it = found.begin(); it != found.end(); ++it) {
    Function& function = it->second;
    const uint32_t size = sizes[function.address];
    const auto to_segment_end = static_cast<uint32_t>(code_at(firmware, function.address).size());
    function.limit = function.address + std::min(size != 0 ? size : to_segment_end, to_segment_end);
    // Written in assembly, perhaps: up to the next one.
    if (size == 0 && std::next(it) != found.end()) function.limit = std::min(function.limit, std::next(it)->first);
    functions.push_back(std::move(function));
  }
  return functions;
}

// Leaves those that nearly all of the time went into, or as many as there is room for.
void keep_hottest(std::vector<Function>& functions, const std::vector<uint32_t>& seen_at, uint32_t most_bytes) {
  std::map<uint32_t, size_t> times;  // by address
  size_t all = 0;
  for (const uint32_t pc : seen_at) {
    const auto after = std::ranges::upper_bound(functions, pc, {}, &Function::address);
    if (after == functions.begin() || pc >= std::prev(after)->limit) continue;
    ++times[std::prev(after)->address];
    ++all;
  }
  std::ranges::stable_sort(functions, std::ranges::greater{}, [&](const Function& f) { return times[f.address]; });
  size_t kept = 0, covered = 0;
  for (uint32_t bytes = 0; kept < functions.size() && covered < all - all / 50; ++kept) {
    bytes += functions[kept].limit - functions[kept].address;
    if (bytes > most_bytes && kept != 0) break;
    covered += times[functions[kept].address];
  }
  functions.erase(functions.begin() + static_cast<std::ptrdiff_t>(kept), functions.end());
  std::ranges::sort(functions, {}, &Function::address);
}

// Every address of code that the firmware's data mentions: jump tables are
// among them.
std::vector<uint32_t> mentioned_addresses(const ElfImage& firmware, const Frontend& frontend) {
  std::vector<uint32_t> addresses;
  for (const ElfImage::Segment& segment : firmware.segments) {
    for (size_t at = -segment.address % 4; at + 4 <= segment.bytes.size(); at += 4) {
      uint32_t word;
      std::memcpy(&word, &segment.bytes[at], 4);
      const uint32_t address = frontend.code_address(word);
      if (address != 0 && !code_at(firmware, address).empty()) addresses.push_back(address);
    }
  }
  std::ranges::sort(addresses);
  const auto repeated = std::ranges::unique(addresses);
  addresses.erase(repeated.begin(), repeated.end());
  return addresses;
}

// ── From bytes to blocks ──────────────────────────────────────────────

// Follows the code from the function's first instruction.  What isn't reached
// is data, or is only known when it runs.
class BlockFinder {
 public:
  BlockFinder(const ElfImage& firmware, const Frontend& frontend, std::span<const uint32_t> mentioned)
      : firmware_(firmware), frontend_(frontend), mentioned_(mentioned) {}

  void find(Function& function) {
    decoded_.clear();
    leaders_.clear();
    checkpoints_.clear();
    function_ = &function;
    enter(function.address);
    checkpoints_.insert(function.address);
    while (!pending_.empty()) {
      const uint32_t address = pending_.back();
      pending_.pop_back();
      follow(address);
    }
    for (const uint32_t leader : leaders_) add_block(leader);
    for (const uint32_t checkpoint : checkpoints_) {
      const auto block = function.blocks.find(checkpoint);
      if (block != function.blocks.end()) block->second.checkpoint = true;
    }
  }

 private:
  bool inside(uint32_t address) const { return address >= function_->address && address < function_->limit; }

  void enter(uint32_t address) {
    if (inside(address) && leaders_.insert(address).second) pending_.push_back(address);
  }

  void follow(uint32_t address) {
    uint8_t mode = 0;
    while (inside(address)) {
      const auto known = decoded_.find(address);
      if (known != decoded_.end()) {
        if (known->second.mode != mode) leave_to_interpreter(known->second);
        leaders_.insert(address);
        return;
      }
      Instruction instruction = frontend_.decode(address, code_at(firmware_, address), mode);
      const uint32_t next = address + instruction.length;
      const bool cut_off = next > function_->limit;
      const bool unenterable = resumes(instruction) && instruction.next_mode != 0;
      if (cut_off || unenterable) leave_to_interpreter(instruction);
      const Instruction& kept = decoded_.emplace(address, std::move(instruction)).first->second;

      if (kept.flow == Flow::Jump) {
        enter(kept.target);
        if (kept.target <= address) checkpoints_.insert(kept.target);  // every loop has such a jump
      }
      if (kept.flow == Flow::JumpRegister) enter_table(kept);
      if (!goes_on(kept)) return;
      if (ends_block(kept)) leaders_.insert(next);
      if (resumes(kept)) checkpoints_.insert(next);
      mode = kept.next_mode;
      address = next;
    }
  }

  static void leave_to_interpreter(Instruction& instruction) {
    instruction.flow = Flow::Interpret;
    instruction.conditional = instruction.stops = false;
    instruction.reads = instruction.writes = {};
  }

  void enter_table(const Instruction& jump) {
    std::vector<uint32_t> targets = jump.targets;
    if (targets.empty()) {
      const auto from = std::ranges::lower_bound(mentioned_, function_->address + 1);
      const auto to = std::ranges::lower_bound(mentioned_, function_->limit);
      targets.assign(from, to);
    }
    for (const uint32_t target : targets) {
      enter(target);
      checkpoints_.insert(target);
      if (inside(target)) tables_[jump.address].push_back(target);
    }
  }

  void add_block(uint32_t leader) {
    Block block;
    for (auto it = decoded_.find(leader); it != decoded_.end();) {
      block.instructions.push_back(it->second);
      const Instruction& instruction = block.instructions.back();
      const uint32_t next = instruction.address + instruction.length;
      it = ends_block(instruction) || leaders_.contains(next) ? decoded_.end() : decoded_.find(next);
    }
    if (block.instructions.empty()) return;
    Instruction& last = block.instructions.back();
    if (last.flow == Flow::JumpRegister) {
      last.targets = tables_[last.address];
      block.successors = last.targets;
    }
    if (last.flow == Flow::Jump && inside(last.target)) block.successors.push_back(last.target);
    constexpr uint32_t kLongestWait = 64;  // bytes
    if (last.flow == Flow::Jump && last.conditional && last.target < last.address && inside(last.target) &&
        last.address - last.target <= kLongestWait) {
      last.waits = frontend_.may_wait(last.target, last.address, code_at(firmware_, last.target));
    }
    const uint32_t next = block.end();
    if (goes_on(last) && decoded_.contains(next)) {
      if (resumes(last)) block.resumes = next;
      if (!resumes(last) || last.conditional) block.successors.push_back(next);
    }
    function_->first = function_->blocks.empty() ? leader : std::min(function_->first, leader);
    function_->end = std::max(function_->end, next);
    for (const Instruction& instruction : block.instructions) function_->end = std::max(function_->end, instruction.used);
    function_->instructions += block.instructions.size();
    function_->blocks.emplace(leader, std::move(block));
  }

  const ElfImage& firmware_;
  const Frontend& frontend_;
  std::span<const uint32_t> mentioned_;
  Function* function_ = nullptr;
  std::map<uint32_t, Instruction> decoded_;
  std::set<uint32_t> leaders_, checkpoints_;
  std::map<uint32_t, std::vector<uint32_t>> tables_;
  std::vector<uint32_t> pending_;
};

// ── What is known at each place ───────────────────────────────────────

// Between two checkpoints there is no loop, as each has a jump backwards,
// which ends at one.
void place_checkpoints(Function& function, unsigned longest_unchecked) {
  for (auto it = function.blocks.rbegin(); it != function.blocks.rend(); ++it) {
    Block& block = it->second;
    unsigned beyond = 0;
    for (const uint32_t successor : block.successors) {
      const auto next = function.blocks.find(successor);
      if (next != function.blocks.end() && !next->second.checkpoint) beyond = std::max(beyond, next->second.longest_path);
    }
    block.longest_path = static_cast<unsigned>(block.instructions.size()) + beyond;
    const bool enterable = block.instructions.front().mode == 0;
    if (block.longest_path > longest_unchecked && enterable) block.checkpoint = true;
  }
}

// Registers changed after `instruction`, given those before.  After a call
// they are all in memory.
RegisterSet changed_after(const Instruction& instruction, const RegisterSet& before) {
  return before | instruction.writes;
}

// What an exit in the middle of an instruction writes back.
RegisterSet saved_by_exception(const Instruction& instruction, const RegisterSet& changed) {
  return instruction.partly ? changed | instruction.writes : changed;
}

// Registers whose local variable is used after a block's last instruction,
// when it goes elsewhere than to a successor.
bool leaves_function(const Block& block, const Function& function) {
  const Instruction& last = block.instructions.back();
  if (last.flow == Flow::Next) return !function.blocks.contains(block.end());
  if (last.flow == Flow::Jump) {
    const bool falls_out = last.conditional && !function.blocks.contains(block.end());
    return falls_out || !function.blocks.contains(last.target);
  }
  return true;
}

// ── Registers that are found out later ────────────────────────────────

// How each instruction that writes a register does it: its address, and which
// of Instruction::later finds the register.
constexpr size_t kNever = ~size_t{0};
using Writers = std::vector<std::pair<uint32_t, size_t>>;

Writers writers_of(const Function& function, size_t number) {
  Writers writers;
  for (const auto& [address, block] : function.blocks) {
    for (const Instruction& instruction : block.instructions) {
      if (!instruction.writes[number]) continue;
      const auto finds = [&](const Instruction::Later& later) { return later.registers[number]; };
      const auto it = std::ranges::find_if(instruction.later, finds);
      const bool never = it == instruction.later.end();
      writers.emplace_back(instruction.address, never ? kNever : static_cast<size_t>(it - instruction.later.begin()));
    }
  }
  return writers;
}

void find_groups(Function& function) {
  RegisterSet all;
  std::map<uint32_t, const Instruction*> instructions;
  for (const auto& [address, block] : function.blocks) {
    for (const Instruction& instruction : block.instructions) {
      instructions[instruction.address] = &instruction;
      for (const Instruction::Later& later : instruction.later) all |= later.registers;
    }
  }
  std::map<Writers, RegisterSet> alike;
  for (size_t number = 0; number < all.size(); ++number) {
    if (all[number]) alike[writers_of(function, number)].set(number);
  }
  for (const auto& [writers, registers] : alike) {
    for (const auto& [address, index] : writers) {
      std::vector<const Instruction::Later*>& later = function.later[address];
      later.resize(alike.size());
      if (index != kNever) later[function.groups.size()] = &instructions[address]->later[index];
    }
    function.groups.push_back(registers);
  }
}

// What an instruction does to the groups.
struct Regrouped {
  std::vector<size_t> kept_before, kept_after, postponed;
  std::vector<std::pair<size_t, RegisterSet>> saved_before;  // with the registers
  Places before;  // the places if it raises an exception
};
Regrouped regroup(const Function& function, const Instruction& instruction, Places& places) {
  Regrouped out;
  for (size_t group = 0; group < places.size(); ++group) {
    std::set<uint32_t>& possible = places[group];
    const bool writes = (instruction.writes & function.groups[group]).any();
    const bool replaces = writes && (instruction.writes & instruction.maybe & function.groups[group]).none();
    // What the registers would be found from, and which of that the instruction overwrites.
    RegisterSet unsaved, saved;
    for (const uint32_t place : possible) {
      if (!is_instruction(place)) continue;
      ((place & kSaved) != 0 ? saved : unsaved) |= function.later.at(place & ~kSaved)[group]->from;
    }
    const bool overwrites = (unsaved & instruction.writes).any();
    if (overwrites && (!replaces || instruction.stops)) {
      std::set<uint32_t> after;
      if ((unsaved & saved).any()) {  // their variables are taken
        out.kept_before.push_back(group);
        after = {kKept};
        if (possible.contains(kInMemory)) after.insert(kInMemory);
      } else {
        out.saved_before.emplace_back(group, unsaved);
        for (const uint32_t place : possible) after.insert(place | kSaved);
      }
      possible = std::move(after);
    }
    out.before.push_back(possible);
    if (!writes) continue;
    const bool later = function.later.at(instruction.address)[group] != nullptr;
    (later ? out.postponed : out.kept_after).push_back(group);
    possible = {later ? instruction.address : kKept};
  }
  return out;
}

void follow_places(Function& function) {
  constexpr size_t kMostPlaces = 6;
  find_groups(function);
  const size_t count = function.groups.size();
  if (count == 0) return;
  std::set<uint32_t> resumed;
  for (auto& [address, block] : function.blocks) {
    block.places.resize(count);
    if (block.resumes) resumed.insert(*block.resumes);
  }
  for (auto& [address, block] : function.blocks) {
    if (!block.checkpoint && !resumed.contains(address) && address != function.address) continue;
    for (std::set<uint32_t>& places : block.places) places.insert(kInMemory);
  }
  for (bool again = true; again;) {
    again = false;
    for (auto& [address, block] : function.blocks) {
      Places places = block.places;
      if (std::ranges::any_of(places, &std::set<uint32_t>::empty)) continue;  // not reached yet
      for (const size_t group : block.kept) places[group] = {kKept, kInMemory};
      for (const Instruction& instruction : block.instructions) regroup(function, instruction, places);
      for (const uint32_t successor : block.successors) {
        const auto next = function.blocks.find(successor);
        if (next == function.blocks.end()) continue;
        for (size_t group = 0; group < count; ++group) {
          std::set<uint32_t>& possible = next->second.places[group];
          const size_t before = possible.size();
          possible.insert(places[group].begin(), places[group].end());
          again |= possible.size() != before;
          std::vector<size_t>& kept = next->second.kept;
          if (possible.size() > kMostPlaces && std::ranges::find(kept, group) == kept.end()) {
            kept.push_back(group);
            again = true;
          }
        }
      }
    }
  }
}

void follow_registers(Function& function) {
  const RegisterSet grouped = function.grouped();
  // Forwards: what has been changed since the registers were loaded.
  for (bool again = true; again;) {
    again = false;
    for (auto& [address, block] : function.blocks) {
      RegisterSet changed = block.changed;
      for (const Instruction& instruction : block.instructions) changed = changed_after(instruction, changed);
      for (const uint32_t successor : block.successors) {
        const auto next = function.blocks.find(successor);
        if (next == function.blocks.end()) continue;
        const RegisterSet merged = next->second.changed | changed;
        again |= merged != next->second.changed;
        next->second.changed = merged;
      }
    }
  }
  // Backwards: what will be read, or written back.
  for (bool again = true; again;) {
    again = false;
    for (auto it = function.blocks.rbegin(); it != function.blocks.rend(); ++it) {
      Block& block = it->second;
      std::vector<RegisterSet> changed{block.changed};
      for (const Instruction& instruction : block.instructions) {
        changed.push_back(changed_after(instruction, changed.back()));
      }
      RegisterSet needed;
      for (const uint32_t successor : block.successors) {
        const auto next = function.blocks.find(successor);
        if (next != function.blocks.end()) needed |= next->second.needed;
      }
      if (leaves_function(block, function)) needed |= changed.back() & ~grouped;
      for (size_t i = block.instructions.size(); i-- > 0;) {
        const Instruction& instruction = block.instructions[i];
        if (instruction.stops) needed |= changed[i + 1] & ~grouped;
        needed |= instruction.maybe & grouped;  // kept, written or not
        if (!instruction.conditional) needed &= ~(instruction.writes & ~instruction.maybe);
        if (instruction.stops) needed |= saved_by_exception(instruction, changed[i]) & ~grouped;
        needed |= instruction.reads;
      }
      if (block.checkpoint) needed |= block.changed & ~grouped;
      again |= needed != block.needed;
      block.needed = needed;
    }
  }
}

// ── The host's stack ──────────────────────────────────────────────────

// Decides which functions look at how much of the host's stack is left, so
// that one of any few that call each other does.
class StackChecks {
 public:
  explicit StackChecks(std::vector<Function>& functions) {
    for (Function& function : functions) functions_.emplace(function.address, Visited{&function});
    for (auto& [address, visited] : functions_) visit(visited);
  }

 private:
  static constexpr unsigned kDeepest = 8;  // calls without a check
  struct Visited {
    Function* function;
    enum class State : uint8_t { New, Open, Done } state = State::New;
    unsigned depth = 0;  // of calls without a check, itself included
  };

  void visit(Visited& visited) {
    Function& function = *visited.function;
    visited.state = Visited::State::Open;
    unsigned deepest = 0;
    // Its tail calls are calls too: the host's compiler may not see them as such.
    const auto call = [&](uint32_t target) {
      const auto found = functions_.find(target);
      if (found == functions_.end()) return;
      Visited& callee = found->second;
      if (callee.state == Visited::State::New) visit(callee);
      if (callee.state == Visited::State::Open) callee.function->checks_stack = true;  // recursion
      if (!callee.function->checks_stack) deepest = std::max(deepest, callee.depth);
    };
    for (const auto& [address, block] : function.blocks) {
      const Instruction& last = block.instructions.back();
      const bool to_anywhere = last.flow == Flow::CallRegister || last.flow == Flow::JumpRegister;
      if (to_anywhere) function.checks_stack = true;
      const auto leaves_for = [&](uint32_t target) { return !function.blocks.contains(target); };
      if (last.flow == Flow::Call || (last.flow == Flow::Jump && leaves_for(last.target))) call(last.target);
      if (goes_on(last) && leaves_for(block.end())) call(block.end());
    }
    visited.depth = deepest + 1;
    if (visited.depth > kDeepest) function.checks_stack = true;
    visited.state = Visited::State::Done;
  }

  std::map<uint32_t, Visited> functions_;
};

// ── C++ ───────────────────────────────────────────────────────────────

class Writer {
 public:
  Writer(const Frontend& frontend, const std::map<uint32_t, uint32_t>& numbers) : frontend_(frontend), numbers_(numbers) {}

  std::string write(const Function& function) {
    function_ = &function;
    exits_.clear();
    text_.clear();
    add("\n// {}\nExit f_{:x}(Context& c, uint32_t pc, uint64_t left) {{\n", function.name, function.address);
    if (function.checks_stack) add("  if (STACK_IS_LOW(c)) [[unlikely]] return {{pc, left}};\n");
    add("  State& g = *static_cast<State*>(c.state);\n  State s;\n  START(s);\n  Exit out;\n");
    for (size_t group = 0; group < function.groups.size(); ++group) {
      add("  uint32_t place_{} = {};\n", group, kInMemory);
      for_each(function.groups[group], [&](size_t number) {
        add("  std::remove_cvref_t<decltype(s.{})> kept_{};\n", frontend_.register_name(number), number);
      });
      RegisterSet from;
      for (const auto& [address, later] : function.later) {
        if (later[group] != nullptr) from |= later[group]->from;
      }
      for_each(from, [&](size_t number) {
        add("  std::remove_cvref_t<decltype(s.{})> saved_{}_{};\n", frontend_.register_name(number), group, number);
      });
    }
    for (const auto& [address, block] : function.blocks) {
      if (block.instructions.back().waits) add("  uint32_t turns_{:x} = 0;\n", block.instructions.back().address);
    }
    // Most often it is called.
    add("  if (pc == {:#x}) [[likely]] {{ {}goto L_{:x}; }}\n", function.address,
        moves("L", function.blocks.at(function.address).needed), function.address);
    add("  switch (pc) {{\n");
    for (const auto& [address, block] : function.blocks) {
      if (!block.checkpoint || address == function.address) continue;
      add("    case {:#x}: {}goto L_{:x};\n", address, moves("L", block.needed), address);
    }
    add("    default: return {{pc, left}};\n  }}\n");
    for (const auto& [address, block] : function.blocks) write(address, block);
    for (const auto& [saves, number] : exits_) add("x_{}: {}return out;\n", number, saves);
    add("}}\n");
    return std::move(text_);
  }

 private:
  template <class... Args>
  void add(std::format_string<Args...> format, Args&&... args) {
    std::format_to(std::back_inserter(text_), format, std::forward<Args>(args)...);
  }

  // "L(x[1]) L(x[2]) "
  std::string moves(std::string_view macro, const RegisterSet& registers) const {
    std::string out;
    for (size_t number = 0; number < registers.size(); ++number) {
      if (registers[number]) std::format_to(std::back_inserter(out), "{}({}) ", macro, frontend_.register_name(number));
    }
    return out;
  }

  template <class F>
  static void for_each(const RegisterSet& registers, const F& f) {
    for (size_t number = 0; number < registers.size(); ++number) {
      if (registers[number]) f(number);
    }
  }

  // Leave the function for `where`, an expression.
  std::string exit(const std::string& where, const std::string& left, const RegisterSet& changed, const Places& places) {
    std::string saves = moves("S", changed & ~function_->grouped());
    for (size_t group = 0; group < places.size(); ++group) saves += finds(group, places[group], true);
    const auto number = exits_.try_emplace(std::move(saves), exits_.size()).first->second;
    return std::format("{{ out = {{{}, {}}}; goto x_{}; }}", where, left, number);
  }

  // Writes everything back where the function is left in the ordinary way.
  std::string saves(const RegisterSet& changed, const Places& places) const {
    // Taken from where it was set, it would be computed there: in every round
    // of a loop before this.
    const auto was_just_set = [&](const std::set<uint32_t>& possible) {
      if (possible.size() != 1 || !is_instruction(*possible.begin())) return false;
      const uint32_t setter = *possible.begin() & ~kSaved;
      return setter >= block_address_ && setter < block_end_;
    };
    RegisterSet known = changed & ~function_->grouped();
    std::string others;
    for (size_t group = 0; group < places.size(); ++group) {
      if (was_just_set(places[group])) known |= function_->groups[group];  // the compiler sees where
      else others += finds(group, places[group], false);
    }
    return moves("S", known) + others;
  }

  // Writes the group back from where it is.
  std::string finds(size_t group, const std::set<uint32_t>& places, bool rarely) const {
    std::string cases;
    const bool several = places.size() > 1;
    for (const uint32_t place : places) {
      std::string found;
      const Instruction::Later* later = nullptr;
      if (place == kInMemory) continue;
      if (is_instruction(place)) {
        later = function_->later.at(place & ~kSaved)[group];
        const bool saved = (place & kSaved) != 0;
        if (saved) {
          found += "State then; ";
          for_each(later->from, [&](size_t number) {
            std::format_to(std::back_inserter(found), "then.{} = saved_{}_{}; ", frontend_.register_name(number), group, number);
          });
        }
        std::string code = rarely ? later->small : later->fast;
        code.replace(code.find('$'), 1, saved ? "then" : "s");
        found += std::format("const auto found = {}; ", code);
      }
      for_each(function_->groups[group], [&](size_t number) {
        const std::string name = frontend_.register_name(number);
        found += later != nullptr ? std::format("g.{0} = found.{0}; ", name) : std::format("g.{} = kept_{}; ", name, number);
      });
      cases += several ? std::format("case {:#x}: {{ {}break; }} ", place, found) : std::format("{{ {}}} ", found);
    }
    return several ? std::format("switch (place_{}) {{ {}}} ", group, cases) : cases;
  }

  void keep(size_t group, bool perhaps_in_memory) {
    if (perhaps_in_memory) add("  if (place_{} != {}) {{\n", group, kInMemory);
    for_each(function_->groups[group], [&](size_t number) {
      add("  kept_{} = s.{};\n", number, frontend_.register_name(number));
    });
    add("  place_{} = {};\n", group, kKept);
    if (perhaps_in_memory) add("  }}\n");
  }
  void save(size_t group, const RegisterSet& registers) {
    for_each(registers, [&](size_t number) {
      add("  saved_{}_{} = s.{};\n", group, number, frontend_.register_name(number));
    });
    add("  place_{} |= {};\n", group, kSaved);
  }
  void place(const Regrouped& regrouped, const Instruction& instruction) {
    for (const size_t group : regrouped.kept_after) keep(group, false);
    for (const size_t group : regrouped.postponed) add("  place_{} = {:#x};\n", group, instruction.address);
  }

  std::string go_to(uint32_t target, const RegisterSet& changed, const Places& places) {
    if (function_->blocks.contains(target)) return std::format("goto L_{:x};", target);
    const auto number = numbers_.find(target);
    if (number == numbers_.end()) return exit(std::format("{:#x}", target), "left", changed, places);
    return std::format("{{ {}return c.functions[{}](c, {:#x}, left); }}", saves(changed, places), number->second, target);
  }

  void write(uint32_t address, const Block& block) {
    block_address_ = address;
    block_end_ = block.end();
    add("L_{:x}:\n", address);
    if (block.checkpoint) {
      add("  if (left < {}) [[unlikely]] {}\n", block.longest_path, exit(std::format("{:#x}", address), "left", block.changed, block.places));
    }
    Places places = block.places;
    for (const size_t group : block.kept) {
      keep(group, true);
      places[group] = {kKept, kInMemory};
    }
    const Flow last_flow = block.instructions.back().flow;
    const bool last_is_counted = last_flow != Flow::InCore && last_flow != Flow::Interpret;
    const size_t counted = block.instructions.size() - (last_is_counted ? 0 : 1);
    if (counted != 0) add("  left -= {};\n", counted);
    RegisterSet changed = block.changed;
    for (size_t i = 0; i < block.instructions.size(); ++i) {
      const Instruction& instruction = block.instructions[i];
      const size_t uncounted = counted - std::min(i, counted);
      const RegisterSet after = changed_after(instruction, changed);
      const Regrouped regrouped = regroup(*function_, instruction, places);
      for (const auto& [group, registers] : regrouped.saved_before) save(group, registers);
      for (const size_t group : regrouped.kept_before) keep(group, regrouped.before[group].contains(kInMemory));
      write(instruction, uncounted, changed, after, regrouped, places);
      changed = after;
    }
    write_end(block, changed, places);
  }

  static std::string plus(size_t cycles) { return cycles == 0 ? "left" : std::format("left + {}", cycles); }

  // The instruction itself.  Where it goes, unless that is the next one, is
  // for write_end(), which finds it in `how`.
  void write(const Instruction& instruction, size_t uncounted, const RegisterSet& changed, const RegisterSet& after,
             const Regrouped& regrouped, const Places& places) {
    if (instruction.flow == Flow::InCore || instruction.flow == Flow::Interpret) return;
    std::string code = instruction.code;
    if (const size_t at = code.find('@'); at != std::string::npos) code.replace(at, 1, plus(uncounted));
    if (!uses_how(instruction)) {
      add("  {};\n", code);
      place(regrouped, instruction);
      return;
    }
    add("  {{ const auto how = {};\n", code);
    const bool in_block = !ends_block(instruction);
    if (instruction.stops) {
      const std::string next = in_block ? std::format("{:#x}", instruction.address + instruction.length) : "next_pc(s)";
      add("  if (stopped(how)) [[unlikely]] {{\n");
      add("    if (undone(how)) {}\n", exit(std::format("{:#x} | why(how)", instruction.address), plus(uncounted),
                                             saved_by_exception(instruction, changed), regrouped.before));
      place(regrouped, instruction);
      add("    {}\n  }}\n", exit(next + " | kLeave", plus(uncounted - 1), after, places));
    }
    place(regrouped, instruction);
    if (in_block) add("  }}\n");
  }

  // Whether the instruction is in braces, with what it returned in `how`.
  static bool uses_how(const Instruction& instruction) {
    if (instruction.flow == Flow::InCore || instruction.flow == Flow::Interpret) return false;
    return instruction.stops || instruction.conditional;
  }

  void write_end(const Block& block, const RegisterSet& changed, const Places& places) {
    const Instruction& last = block.instructions.back();
    const uint32_t next = block.end();
    const bool opened = ends_block(last) && uses_how(last);
    if (opened) add("  {}{{\n", last.conditional ? "if (taken(how)) " : "");
    switch (last.flow) {
      case Flow::Next: break;
      case Flow::Jump:
        if (last.waits) {
          add("  if (++turns_{:x} > c.patience_at({:#x})) [[unlikely]] {}\n", last.address, last.target,
              exit(std::format("{:#x} | kWaits", last.target), "left", changed, places));
        }
        add("  {}\n", go_to(last.target, changed, places));
        break;
      case Flow::Return: add("  {}return {{next_pc(s), left}};\n", saves(changed, places)); break;
      case Flow::Interpret: add("  {}\n", exit(std::format("{:#x}", last.address), "left", changed, places)); break;
      case Flow::JumpRegister:
        if (!last.targets.empty()) {
          add("  switch (next_pc(s)) {{\n");
          for (const uint32_t target : std::set(last.targets.begin(), last.targets.end())) {
            if (function_->blocks.contains(target)) add("    case {:#x}: goto L_{:x};\n", target, target);
          }
          add("  }}\n");
        }
        add("  {}return c.at(next_pc(s))(c, next_pc(s), left);\n", saves(changed, places));
        break;
      case Flow::Call:
        if (const auto number = numbers_.find(last.target); number != numbers_.end()) {
          add("  {}out = c.functions[{}](c, {:#x}, left);\n", saves(changed, places), number->second, last.target);
          write_resumption(next);
        } else {
          add("  {}\n", exit(std::format("{:#x}", last.target), "left", changed, places));
        }
        break;
      case Flow::CallRegister:
        add("  {}out = c.at(next_pc(s))(c, next_pc(s), left);\n", saves(changed, places));
        write_resumption(next);
        break;
      case Flow::InCore:
        add("  {}out = c.execute(c, {:#x}, left);\n", saves(changed, places), last.address);
        write_resumption(next);
        break;
    }
    if (opened) add("  }} }}\n");
    if (last.flow == Flow::Next || (last.conditional && goes_on(last))) add("  {}\n", go_to(next, changed, places));
  }

  void write_resumption(uint32_t next) {
    const auto block = function_->blocks.find(next);
    if (block == function_->blocks.end()) {
      add("  return out;\n");
      return;
    }
    add("  if (out.where != {:#x}) [[unlikely]] return out;\n  left = out.left;\n", next);
    for (size_t group = 0; group < function_->groups.size(); ++group) add("  place_{} = {};\n", group, kInMemory);
    add("  {}goto L_{:x};\n", moves("L", block->second.needed), next);
  }

  const Frontend& frontend_;
  const std::map<uint32_t, uint32_t>& numbers_;  // of functions, by address
  const Function* function_ = nullptr;
  uint32_t block_address_ = 0, block_end_ = 0;  // of the one being written
  std::map<std::string, size_t> exits_;  // what they write back, and their number
  std::string text_;
};

std::string library_table(const std::vector<Function>& functions, const std::string& key) {
  std::string declared, table = "const LibraryTable::Function kFunctions[] = {{nullptr, 0, 0},\n";
  std::map<uint32_t, uint32_t> entries;
  for (uint32_t number = 1; const Function& function : functions) {
    declared += std::format("Exit f_{:x}(Context&, uint32_t, uint64_t);\n", function.address);
    table += std::format("  {{f_{:x}, {:#x}, {:#x}}},\n", function.address, function.first, function.end);
    for (const auto& [address, block] : function.blocks) {
      if (block.checkpoint) entries.try_emplace(address, number);
    }
    entries[function.address] = number;
    ++number;
  }
  table += "};\nconst LibraryTable::Entry kEntries[] = {\n";
  for (const auto& [address, number] : entries) table += std::format("  {{{:#x}, {}}},\n", address, number);
  return std::format("{}namespace {{\n{}}};\n}}\n"
                     "extern \"C\" [[gnu::visibility(\"default\")]] const LibraryTable costar_translation;\n"
                     "const LibraryTable costar_translation = {{\"{}\", {}, {}, kFunctions, kEntries}};\n}}\n",
                     declared, table, key, functions.size() + 1, entries.size());
}

}  // namespace

Source translate(const ElfImage& firmware, const Frontend& frontend, const std::string& key, const SourceOptions& options) {
  std::vector<Function> functions = find_functions(firmware);
  if (!options.seen_at.empty()) keep_hottest(functions, options.seen_at, options.most_bytes);
  const std::vector<uint32_t> mentioned = mentioned_addresses(firmware, frontend);
  BlockFinder blocks(firmware, frontend, mentioned);
  std::map<uint32_t, uint32_t> numbers;
  for (Function& function : functions) {
    blocks.find(function);
    place_checkpoints(function, options.longest_unchecked);
    follow_places(function);
    follow_registers(function);
    numbers.emplace(function.address, static_cast<uint32_t>(numbers.size()) + 1);
  }
  StackChecks{functions};
  if (functions.empty()) return {};

  Source source{.files = {}, .functions = functions.size()};
  Writer writer(frontend, numbers);
  const std::string begin = frontend.prelude();
  std::string file;
  size_t in_file = 0;
  const auto finish_file = [&] {
    if (!file.empty()) source.files.push_back(begin + file + "}\n");
    file.clear();
    in_file = 0;
  };
  for (const Function& function : functions) {
    if (in_file != 0 && in_file + function.instructions > options.instructions_per_file) finish_file();
    file += writer.write(function);
    in_file += function.instructions;
    source.instructions += function.instructions;
  }
  finish_file();
  source.files.push_back(begin + library_table(functions, key));
  std::ranges::move(frontend.support(), std::back_inserter(source.files));
  return source;
}

}  // namespace costar::target::translate
