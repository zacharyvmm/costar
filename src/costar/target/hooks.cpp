#include "costar/target/hooks.hpp"

#include <algorithm>
#include <bit>
#include <cctype>
#include <charconv>
#include <format>
#include <stdexcept>

#include "costar/target/interrupt_names.hpp"

namespace costar::target {

namespace {

std::string lower(std::string_view text) {
  std::string out(text);
  std::ranges::transform(out, out.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return out;
}

bool any_matches(const std::vector<std::string>& patterns, std::string_view text) {
  return std::ranges::any_of(patterns, [&](const std::string& pattern) { return matches_pattern(lower(text), lower(pattern)); });
}

std::optional<uint32_t> as_address(std::string_view text) {
  if (!text.starts_with("0x")) return std::nullopt;
  uint32_t value = 0;
  const auto [end, error] = std::from_chars(text.data() + 2, text.data() + text.size(), value, 16);
  return error == std::errc() && end == text.data() + text.size() ? std::optional(value) : std::nullopt;
}

// "10 times so far" is said at 10, 100, 1000...
bool is_round(uint64_t times) {
  while (times >= 10 && times % 10 == 0) times /= 10;
  return times == 1;
}

uint64_t number_in(const Hook::Named& set) {
  const char* const end = set.value.data() + set.value.size();
  if (set.value.starts_with('-')) {
    int64_t negative = 0;
    const auto [stopped, error] = std::from_chars(set.value.data(), end, negative);
    if (error == std::errc() && stopped == end) return static_cast<uint64_t>(negative);
  }
  const bool hexadecimal = set.value.starts_with("0x");
  uint64_t value = 0;
  const auto [stopped, error] = std::from_chars(set.value.data() + (hexadecimal ? 2 : 0), end, value, hexadecimal ? 16 : 10);
  if (error != std::errc() || stopped != end) {
    throw std::invalid_argument(std::format("register {}: {} is no number", set.name, set.value));
  }
  return value;
}

}  // namespace

void Hook::state(StateIo& io) {
  const auto named = [&io](std::vector<Named>& all) {
    const size_t count = io.count(all.size());
    if (io.restoring()) all.resize(count);
    for (Named& one : all) io(one.name, one.value);
  };
  io(on, what, name, from, until, after, times);
  named(arguments);
  bool has_returned = returned.has_value();
  io(has_returned);
  if (has_returned) {
    if (io.restoring()) returned.emplace();
    io(*returned);
  } else {
    returned.reset();
  }
  io(reads, writes, size, log, log_return, result);
  named(set);
}

// ── Peripherals that are watched ──────────────────────────────────────

class Hooks::Watched final : public Peripheral {
 public:
  Watched(Chip& chip, Hooks& hooks, uint32_t base, Peripheral& watched)
      : Peripheral(chip, watched.name()), hooks_(hooks), base_(base), watched_(watched) {}

  Peripheral& watched() const { return watched_; }

  uint32_t read(uint32_t offset, unsigned width) override {
    const uint32_t value = watched_.read(offset, width);
    hooks_.accessed(&watched_, base_ + offset, offset, false, value);
    return value;
  }
  void write(uint32_t offset, uint32_t value, unsigned width) override {
    const uint32_t mask = width == 4 ? UINT32_MAX : (1u << 8 * width) - 1;
    hooks_.accessed(&watched_, base_ + offset, offset, true, value & mask);
    watched_.write(offset, value, width);
  }
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override { return watched_.peek(offset, width); }
  void reset() override {}
  void state(StateIo&) override {}

 private:
  Hooks& hooks_;
  const uint32_t base_;
  Peripheral& watched_;
};

class Hooks::WatchedElsewhere final : public Bus::Elsewhere {
 public:
  WatchedElsewhere(Hooks& hooks, Bus::Elsewhere& watched) : hooks_(hooks), watched_(watched) {}
  Bus::Elsewhere& watched() const { return watched_; }

  bool read(uint32_t address, unsigned width, uint32_t& value) override {
    if (!watched_.read(address, width, value)) return false;
    hooks_.accessed(nullptr, address, 0, false, value);
    return true;
  }
  bool write(uint32_t address, unsigned width, uint32_t value) override {
    if (!watched_.write(address, width, value)) return false;
    hooks_.accessed(nullptr, address, 0, true, value);
    return true;
  }
  std::optional<uint32_t> peek(uint32_t address, unsigned width) const override { return watched_.peek(address, width); }

 private:
  Hooks& hooks_;
  Bus::Elsewhere& watched_;
};

// ── Hooks ─────────────────────────────────────────────────────────────

Hooks::Hooks(const Firmware& firmware, const BoardSpec& board, Trace trace)
    : firmware_(firmware), board_(board), trace_(std::move(trace)), calls_(firmware) {}

Hooks::~Hooks() { detach(); }

std::shared_ptr<const Hooks::Compiled> Hooks::compile(const Hook& hook) const {
  auto compiled = std::make_shared<Compiled>(Compiled{.hook = hook});
  if (hook.what.empty()) throw std::invalid_argument("a hook needs something to wait for");
  const std::string& what = hook.what.front();
  const auto fail = [&](const std::string& why) { throw std::invalid_argument(what + ": " + why); };
  // A symbol and what is added to it, or an address.
  const auto place = [&]() -> std::pair<uint32_t, uint32_t> {
    if (hook.what.size() != 1) fail("give one place, not several");
    if (const auto address = as_address(what)) return {*address, 0};
    const size_t plus = what.find('+');
    const ElfImage::Qualified name = firmware_.image.qualified(std::string_view(what).substr(0, plus));
    const ElfImage::Symbol* found = nullptr;
    for (const ElfImage::Symbol& symbol : firmware_.image.symbols) {
      if (symbol.name != name.name || (name.module && symbol.module != *name.module)) continue;
      if (found != nullptr && found->address != symbol.address) fail("several symbols have this name: use an address");
      if (found == nullptr || symbol.size > found->size) found = &symbol;
    }
    if (found == nullptr) fail("the firmware has no such symbol");
    uint32_t offset = 0;
    if (plus != std::string::npos) {
      const std::string_view text = std::string_view(what).substr(plus + 1);
      const bool hexadecimal = text.starts_with("0x");
      const char* const begin = text.data() + (hexadecimal ? 2 : 0);
      const auto [end, error] = std::from_chars(begin, text.data() + text.size(), offset, hexadecimal ? 16 : 10);
      if (error != std::errc() || end != text.data() + text.size()) fail("what comes after + is no number");
    }
    return {found->address + offset, found->size > offset ? found->size - offset : 0};
  };

  switch (hook.on) {
    case Hook::On::Call:
      for (const std::string& pattern : hook.what) {
        for (const ElfImage::Symbol* function : calls_.matching(pattern)) {
          const auto same = [&](const ElfImage::Symbol* f) { return f->address == function->address; };
          const bool known = std::ranges::any_of(compiled->functions, same);
          if (!known) compiled->functions.push_back(function);
        }
      }
      if (hook.result && hook.returned) fail("a call that a hook answers isn't one to wait for the result of");
      break;
    case Hook::On::Address: compiled->address = place().first & ~1u; break;
    case Hook::On::Watch: {
      const auto [address, size] = place();
      compiled->address = address;
      compiled->size = hook.size != 0 ? hook.size : size != 0 ? size : 4;
      break;
    }
    case Hook::On::Interrupt:
      for (const std::string& pattern : hook.what) check_interrupt(pattern);
      break;
    case Hook::On::Access:
      for (const std::string& pattern : hook.what) check_access(pattern);
      break;
  }
  if (hook.on != Hook::On::Call && (!hook.arguments.empty() || hook.returned || hook.result || hook.log_return)) {
    fail("arguments and results are those of a function");
  }
  if (hook.on != Hook::On::Call && hook.on != Hook::On::Address && !hook.set.empty()) {
    fail("registers can be set at a function or an address");
  }
  for (const Hook::Named& set : hook.set) number_in(set);  // throws
  if (system_ != nullptr) check_registers(hook, system_->core());
  return compiled;
}

void Hooks::check_interrupt(const std::string& pattern) const {
  using Kind = ElfImage::Symbol::Kind;
  const bool riscv = board_.core.type.starts_with("rv");
  const auto known = [&](uint32_t number) {
    return matches_pattern(exception_name(board_, number), pattern) || matches_pattern(std::to_string(number & ~kRiscvInterrupt), pattern);
  };
  for (uint32_t number = 0; number < 1024 + 16; ++number) {
    if (known(number) || (riscv && known(number | kRiscvInterrupt))) return;
  }
  const bool handles = std::ranges::any_of(firmware_.image.symbols, [&](const ElfImage::Symbol& symbol) {
    return symbol.kind == Kind::Function && matches_pattern(symbol.name, pattern);
  });
  if (!handles) throw std::invalid_argument(pattern + ": no interrupt or exception of the board, and no function, is called that");
}

// Whose registers they are: not every model has names for them.
void Hooks::check_access(const std::string& pattern) const {
  const auto known = [&](std::string_view owner) {
    if (owner.empty()) return false;
    const std::string start(owner);
    return matches_pattern(owner, pattern) || can_start(start + ".", pattern) || can_start(start + "+", pattern);
  };
  const bool gaps = board_.unmodelled != Unmodelled::Stop;  // these go by their addresses, or by the SVD file's names
  for (const PeripheralSpec& peripheral : board_.peripherals) {
    if (known(peripheral.name) && !(gaps && peripheral.type.ends_with("-not-modelled"))) return;
  }
  if (const Svd* svd = board_.svd.get()) {
    if (std::ranges::any_of(svd->blocks(), known, &Svd::Block::peripheral)) return;
    if (std::ranges::any_of(svd->registers(), known, &Svd::Register::peripheral)) return;
  }
  if (gaps && can_start("0x", pattern)) return;
  throw std::invalid_argument(std::format("{}: no peripheral of {} is called that{}", pattern, board_.name,
                                          gaps && board_.svd == nullptr ? " (what has no model goes by its address: 0x40001000)" : ""));
}

// While a trace_ is told about something, the hooks, and the core, are in use.
struct Hooks::Dispatch {
  explicit Dispatch(Hooks& in) : hooks(in) { hooks.dispatching_ = true; }
  ~Dispatch() { hooks.dispatching_ = false; }
  Dispatch(const Dispatch&) = delete;
  Dispatch& operator=(const Dispatch&) = delete;
  Hooks& hooks;
};

void Hooks::change(Change change) {
  if (dispatching_) {
    changes_.push_back(std::move(change));
    return system_->core().request_stop();
  }
  // Those that are still to come at this place are to come after it.
  if (change.added == nullptr) {
    std::erase_if(changes_, [&](const Change& c) { return c.added != nullptr && c.added->hook.name == change.removed; });
  }
  apply(change);
}

// A debugger may have stopped before some hooks of this place: they are still what they were.
void Hooks::stands() {
  const bool more_to_tell =
      system_ != nullptr && stands_there() && (place_.next == 0 || active_.lower_bound(place_.next) != active_.end());
  if (!more_to_tell) apply_changes();
}

void Hooks::apply_changes() {
  for (const Change& change : std::exchange(changes_, {})) apply(change);
}

void Hooks::apply(const Change& change) {
  if (change.added != nullptr) return start(next_++, change.added);
  remove_now(change.removed);
}

void Hooks::start(uint64_t id, std::shared_ptr<const Compiled> compiled) {
  const Active& active = active_.emplace(id, Active{.compiled = std::move(compiled)}).first->second;
  if (system_ == nullptr) return;
  install(active, true);
  if (wants_accesses()) watch_peripherals(true);
}

void Hooks::add(const Hook& hook) { change({.added = compile(hook), .removed = {}}); }

void Hooks::remove(std::string_view name) { change({.added = nullptr, .removed = std::string(name)}); }

void Hooks::add_first(Hook hook) {
  uint64_t id = kFirst;
  for (auto it = active_.begin(); it != active_.end() && it->first < kOthers; ++it) {
    id = it->first + 1;
    Hook same = it->second.compiled->hook;
    const std::vector<std::string> has = std::exchange(same.what, hook.what);
    if (same == hook) std::erase_if(hook.what, [&](const std::string& pattern) { return std::ranges::find(has, pattern) != has.end(); });
  }
  if (!hook.what.empty()) start(id, compile(hook));
}

void Hooks::remove_now(const std::string& name) {
  for (auto it = active_.begin(); it != active_.end();) {
    if (it->second.compiled->hook.name != name) {
      ++it;
      continue;
    }
    if (system_ != nullptr) install(it->second, false);
    for (size_t i = returns_.size(); i-- > 0;) {
      if (returns_[i].hook == it->first) erase_return(i);
    }
    it = active_.erase(it);
  }
  if (system_ != nullptr && !wants_accesses()) watch_peripherals(false);
}

void Hooks::check_registers(const Hook& hook, const Core& core) {
  for (const Hook::Named& set : hook.set) {
    if (std::ranges::find(core.registers(), set.name, &Core::Register::name) != core.registers().end()) continue;
    throw std::invalid_argument("a hook sets register " + set.name + ", which this core doesn't have");
  }
}

void Hooks::install(const Active& active, bool on) {
  const Compiled& compiled = *active.compiled;
  switch (compiled.hook.on) {
    case Hook::On::Call:
      for (const ElfImage::Symbol* function : compiled.functions) stop_at(function->address, on);
      break;
    case Hook::On::Address: stop_at(compiled.address, on); break;
    case Hook::On::Watch: {
      const auto kind = compiled.hook.reads && compiled.hook.writes ? Core::Watch::Access
                        : compiled.hook.reads                       ? Core::Watch::Read
                                                                    : Core::Watch::Write;
      stop_after({compiled.address, compiled.size, kind}, on);
      break;
    }
    case Hook::On::Interrupt:
    case Hook::On::Access: break;
  }
}

namespace {

// Whether that was the first to want it, or the last.
template <typename Key>
bool count(std::map<Key, uint32_t>& wanted, const Key& key, bool on) {
  if (on) return ++wanted[key] == 1;
  if (--wanted[key] != 0) return false;
  wanted.erase(key);
  return true;
}

}  // namespace

void Hooks::stop_at(uint32_t address, bool on) {
  if (count(stops_, address, on)) system_->set_breakpoint(address, on, System::StopOf::Handler);
}

void Hooks::stop_after(const Watch& watch, bool on) {
  if (!count(watches_, watch, on)) return;
  if (!system_->set_watchpoint(watch.address, watch.size, watch.kind, on, System::StopOf::Handler)) {
    throw std::invalid_argument("this core has no watchpoints");
  }
}

void Hooks::erase_return(size_t index) {
  if (system_ != nullptr) stop_at(returns_[index].address, false);
  returns_.erase(returns_.begin() + static_cast<std::ptrdiff_t>(index));
}

bool Hooks::wants_accesses() const {
  return std::ranges::any_of(active_, [](const auto& a) { return a.second.compiled->hook.on == Hook::On::Access; });
}

void Hooks::watch_peripherals(bool on) {
  if (std::exchange(watching_, on) == on) return;
  Bus& bus = system_->bus();
  if (!on) {
    for (const std::unique_ptr<Watched>& watched : watched_) bus.replace_peripheral(*watched, watched->watched());
    watched_.clear();
    if (elsewhere_) bus.set_elsewhere(&elsewhere_->watched());
    elsewhere_.reset();
    return;
  }
  for (const auto& [base, peripheral] : bus.peripherals()) {
    watched_.push_back(std::make_unique<Watched>(system_->chip(), *this, base, *peripheral));
    bus.replace_peripheral(*peripheral, *watched_.back());
  }
  if (bus.elsewhere() != nullptr) {
    elsewhere_ = std::make_unique<WatchedElsewhere>(*this, *bus.elsewhere());
    bus.set_elsewhere(elsewhere_.get());
  }
}

void Hooks::attach(System& system) {
  system_ = &system;
  system.handle_stops(this);
  system.observe_exceptions(*this, true);
  for (const auto& [id, active] : active_) {
    check_registers(active.compiled->hook, system.core());
    install(active, true);
  }
  for (const Return& call : returns_) stop_at(call.address, true);
  if (wants_accesses()) watch_peripherals(true);
}

void Hooks::detach() {
  apply_changes();
  if (system_ == nullptr) return;
  watch_peripherals(false);
  for (const auto& [id, active] : active_) install(active, false);
  for (const Return& call : returns_) stop_at(call.address, false);
  system_->observe_exceptions(*this, false);
  system_->handle_stops(nullptr);
  system_ = nullptr;
  returns_.clear();
  place_ = {};
  circle_ = {};
}

// ── What happens ──────────────────────────────────────────────────────

bool Hooks::acts_next(const Active& active) const {
  const Hook& hook = active.compiled->hook;
  const Time now = system_->now();
  if (now < hook.from || now > hook.until) return false;
  return active.seen >= hook.after && (hook.times == 0 || active.seen - hook.after < hook.times);
}

bool Hooks::due(Active& active) {
  const Hook& hook = active.compiled->hook;
  const Time now = system_->now();
  if (now < hook.from || now > hook.until) return false;
  const bool acts = acts_next(active);
  ++active.seen;
  return acts;
}

void Hooks::say(const Hook& hook, const char* label, uint32_t value, std::string text) {
  if (hook.name.empty()) return trace_(system_->now(), label, value, std::move(text));
  trace_(system_->now(), "hook", value, hook.name + ": " + text);
}

std::string Hooks::where(uint32_t pc) const {
  const ElfImage::Symbol* function = calls_.at(pc);
  return function != nullptr ? "in " + function->name : std::format("at 0x{:x}", pc);
}

bool Hooks::Circle::closed_by(std::vector<uint64_t> now) {
  if (now == before) return true;
  if (std::has_single_bit(++moves + 1)) before = std::move(now);
  return false;
}

std::vector<uint64_t> Hooks::standing() const {
  std::vector<uint64_t> all;
  const Core& core = system_->core();
  for (size_t i = 0; i < core.registers().size(); ++i) all.push_back(core.read_register(i));
  for (const auto& [id, active] : active_) {
    // Beyond these a count changes nothing.
    const Hook& hook = active.compiled->hook;
    const uint64_t last = hook.times == 0 || hook.times > UINT64_MAX - hook.after ? hook.after : hook.after + hook.times;
    all.push_back(id);
    all.push_back(std::min<uint64_t>(active.seen, last));
  }
  for (const Return& call : returns_) all.insert(all.end(), {call.address, call.stack, call.function, call.hook});
  return all;
}

bool Hooks::goes_on() {
  if (!system_->core().watched().empty()) {
    const Dispatch dispatch(*this);
    at_watch(system_->core().watched());
    return !system_->debugger_stops();
  }
  arrive();
  return tell_places(false);
}

// Not only what was left when it stopped: hooks may have been added since, and the program put elsewhere.
bool Hooks::resumes() {
  arrive();
  return tell_places(true);
}

void Hooks::arrive() {
  // Not at every stop: where hooks lead out of an interrupt's handler, it can come again at once.
  if (place_.cycle != system_->cycles()) circle_ = {};
  if (!stands_there()) place_ = {.cycle = system_->cycles(), .pc = system_->core().pc()};
}

bool Hooks::tell_places(bool seen) {
  constexpr uint64_t kMostMoves = 10'000;
  const Dispatch dispatch(*this);
  Core& core = system_->core();
  for (;;) {
    const uint32_t from = core.pc();
    const Told told = tell_place(seen);
    if (told == Told::Before) return false;
    apply_changes();
    if (told == Told::All) {
      place_.next = next_;
      return seen || !system_->debugger_stops();
    }

    seen = false;
    place_ = {.cycle = system_->cycles(), .pc = core.pc()};
    const bool for_ever = circle_.closed_by(standing());
    if (!for_ever && circle_.moves < kMostMoves) continue;
    system_->chip().unsupported(std::format("hooks lead from {} to {} and {}", calls_.place(from), calls_.place(core.pc()),
                                            for_ever ? "back, for ever" : std::format("on, {} times in a row", kMostMoves)));
    return true;
  }
}

Hooks::Told Hooks::tell_place(bool seen) {
  const Core& core = system_->core();
  const uint32_t pc = core.pc(), stack = reg(calls_.stack_pointer());
  const bool stops = !seen && system_->debugger_stops();
  // Before a hook changes the registers that tell.
  const bool has_caller = core.returns_to().has_value();

  if (place_.next == 0) {
    for (size_t i = 0; i < returns_.size();) {
      const Return call = returns_[i];
      if (call.address != pc || call.stack != stack) {
        ++i;
        continue;
      }
      const Active& active = active_.at(call.hook);
      const Hook& hook = active.compiled->hook;
      const bool changes = hook.returned && !hook.set.empty() && wanted(call) && acts_next(active);
      if (stops && changes) return Told::Before;
      erase_return(i);
      at_return(call);
    }
    if (core.pc() != pc) return Told::Moved;
  }

  for (auto it = active_.lower_bound(place_.next); it != active_.end(); ++it) {
    auto& [id, active] = *it;
    const Compiled& compiled = *active.compiled;
    const Hook& hook = compiled.hook;
    place_.next = id + 1;
    const ElfImage::Symbol* function = nullptr;
    if (hook.on == Hook::On::Call) {
      const auto found = std::ranges::find(compiled.functions, pc, &ElfImage::Symbol::address);
      if (found == compiled.functions.end() || !wanted(hook, **found)) continue;
      function = *found;
    } else if (hook.on != Hook::On::Address || compiled.address != pc) {
      continue;
    }
    const bool changes = hook.result || (!hook.set.empty() && !hook.returned);
    if (stops && changes && acts_next(active)) {
      place_.next = id;
      return Told::Before;
    }
    if (function != nullptr) {
      if (at_call(id, active, *function, has_caller)) return Told::Moved;
    } else {
      at_address(active);
      if (core.pc() != pc) return Told::Moved;
    }
  }
  return Told::All;
}

void Hooks::set_registers(const Hook& hook) {
  Core& core = system_->core();
  for (const Hook::Named& set : hook.set) {
    const auto found = std::ranges::find(core.registers(), set.name, &Core::Register::name);
    core.write_register(static_cast<size_t>(found - core.registers().begin()), number_in(set));
  }
}

void Hooks::at_address(Active& active) {
  if (!due(active)) return;
  const Hook& hook = active.compiled->hook;
  const uint32_t pc = system_->core().pc();
  set_registers(hook);
  if (hook.log) say(hook, "address", pc, calls_.place(pc));
}

bool Hooks::wanted(const Hook& hook, const ElfImage::Symbol& function) const {
  if (hook.arguments.empty()) return true;
  const std::vector<Calls::Value> arguments = calls_.arguments(*system_, function);
  for (const Hook::Named& wanted : hook.arguments) {
    const bool by_number = !wanted.name.empty() && std::ranges::all_of(wanted.name, [](unsigned char c) { return std::isdigit(c); });
    size_t number = arguments.size();
    if (by_number) std::from_chars(wanted.name.data(), wanted.name.data() + wanted.name.size(), number);  // too big: unchanged
    const auto argument = by_number ? arguments.begin() + static_cast<std::ptrdiff_t>(std::min<size_t>(number, arguments.size()))
                                    : std::ranges::find(arguments, wanted.name, &Calls::Value::name);
    if (argument == arguments.end()) {
      std::string names;
      for (const Calls::Value& a : arguments) names += (names.empty() ? "" : ", ") + (a.name.empty() ? "0 to 3" : a.name);
      throw std::runtime_error(std::format("{} has no argument {}: it has {}", function.name, wanted.name,
                                           names.empty() ? "none" : arguments[0].name.empty() ? "no debug information, only 0 to 3" : names));
    }
    if (!calls_.is(*system_, *argument, wanted.value)) return false;
  }
  return true;
}

bool Hooks::at_call(uint64_t id, Active& active, const ElfImage::Symbol& function, bool has_caller) {
  const Hook& hook = active.compiled->hook;
  const bool counted = !hook.returned;
  if (counted) {
    if (!due(active)) return false;
    if (hook.result && !has_caller) throw std::runtime_error("a hook can't return from " + Calls::no_caller(function));
    if (hook.log) say(hook, "call", function.address, calls_.text(*system_, function, calls_.arguments(*system_, function)));
    set_registers(hook);
    if (system_->core().pc() != function.address) return true;
  }

  if (hook.result) {
    const std::string problem = calls_.leave(*system_, function, *hook.result);
    if (!problem.empty()) throw std::runtime_error("a hook can't return from " + problem);
    return true;
  }
  const std::optional<uint32_t> back = has_caller ? system_->core().returns_to() : std::nullopt;
  if ((hook.log_return || hook.returned) && back) {
    const Return call{.address = *back, .stack = reg(calls_.stack_pointer()), .function = function.address, .hook = id,
                      .called_at = system_->now(), .counted = counted};
    // One that never returned, by longjmp() or because its thread ended.
    for (size_t i = returns_.size(); i-- > 0;) {
      if (returns_[i].address == call.address && returns_[i].stack == call.stack && returns_[i].hook == id) erase_return(i);
    }
    returns_.push_back(call);
    stop_at(call.address, true);
  }
  return false;
}

bool Hooks::wanted(const Return& call) const {
  const Hook& hook = active_.at(call.hook).compiled->hook;
  if (!hook.returned) return true;
  const std::optional<Calls::Value> result = calls_.result(*system_, *calls_.at(call.function));
  return result && calls_.is(*system_, *result, *hook.returned);
}

void Hooks::at_return(const Return& call) {
  Active& active = active_.at(call.hook);
  const Hook& hook = active.compiled->hook;
  if (!wanted(call) || (!call.counted && !due(active))) return;
  if (hook.log) {
    const ElfImage::Symbol* function = calls_.at(call.function);
    const std::optional<Calls::Value> result = calls_.result(*system_, *function);
    const uint32_t value = result && !result->words.empty() ? result->words[0] : 0;
    say(hook, "return", value, std::format("{}{} after {} ns", function->name, result ? " = " + calls_.text(*system_, *result) : "()",
                                           system_->now() - call.called_at));
  }
  if (hook.returned) set_registers(hook);
}

// Of a register it takes a word that has them.
uint32_t Hooks::peek(uint32_t address, unsigned width) const {
  const Bus& bus = system_->bus();
  if (width != 3) {
    if (const std::optional<uint32_t> value = bus.peek(address, width)) return *value;
  }
  uint32_t value = 0;
  for (unsigned i = 0; i < width; ++i) {
    const uint32_t at = address + i;
    const uint32_t word = bus.peek(at & ~3u, 4).value_or(0);
    value |= (word >> 8 * (at % 4) & 0xFF) << 8 * i;
  }
  return value;
}

void Hooks::at_watch(std::span<const Core::Touch> accesses) {
  // The core has gone on to the next instruction.
  const uint32_t next = system_->core().pc();
  const std::string place = calls_.at(next - 1) != nullptr ? where(next - 1) : std::format("before 0x{:x}", next);
  for (auto& [id, active] : active_) {
    const Compiled& compiled = *active.compiled;
    const Hook& hook = compiled.hook;
    if (hook.on != Hook::On::Watch) continue;
    // Once for an instruction.  One that reads and writes has written by now.
    const auto its = [&](Core::Watch kind) {
      return std::ranges::find_if(accesses, [&](const Core::Touch& a) { return a.touches(compiled.address, compiled.size, kind); });
    };
    auto access = hook.writes ? its(Core::Watch::Write) : accesses.end();
    if (access == accesses.end() && hook.reads) access = its(Core::Watch::Read);
    if (access == accesses.end() || !due(active) || !hook.log) continue;
    // To the end of the word, or of an access that goes beyond it.
    const uint32_t address = std::max(access->address, compiled.address);
    const uint64_t end = std::min(uint64_t{compiled.address} + compiled.size,
                                  std::max(uint64_t{address | 3u} + 1, uint64_t{access->address} + access->size));
    const uint32_t value = peek(address, static_cast<unsigned>(std::min<uint64_t>(end - address, 4)));
    say(hook, "watch", value, std::format("{} {} = 0x{:x}, {}", access->write ? "write" : "read", calls_.place(address), value, place));
  }
}

void Hooks::entered(uint32_t number, uint32_t handler) {
  if (dispatching_) return;
  const Dispatch dispatch(*this);
  for (auto& [id, active] : active_) {
    const Hook& hook = active.compiled->hook;
    if (hook.on != Hook::On::Interrupt) continue;
    const std::string name = exception_name(board_, number);
    const uint32_t bare = number & ~kRiscvInterrupt;
    const ElfImage::Symbol* function = calls_.at(handler);
    const bool wanted = any_matches(hook.what, name) || any_matches(hook.what, std::to_string(bare)) ||
                        (function != nullptr && any_matches(hook.what, function->name));
    if (!wanted || !due(active) || !hook.log) continue;
    say(hook, "interrupt", bare, std::format("{} ({}), {}", name, bare, function != nullptr ? function->name : calls_.place(handler)));
  }
}

void Hooks::accessed(const Peripheral* peripheral, uint32_t address, uint32_t offset, bool write, uint32_t value) {
  if (dispatching_) return;  // by what is told about another
  const Dispatch dispatch(*this);
  const Svd* svd = board_.svd.get();
  const Svd::Register* known = svd == nullptr ? nullptr : svd->at(address);
  const std::string owner = peripheral != nullptr   ? peripheral->name()
                            : known != nullptr      ? known->peripheral
                            : svd != nullptr        ? std::string(svd->peripheral_at(address))
                                                    : "";
  const std::string name = known != nullptr ? known->name : peripheral != nullptr ? peripheral->register_name(offset) : "";
  const std::string whole = owner.empty() ? std::format("0x{:08x}", address)
                            : name.empty() ? std::format("{}+0x{:x}", owner, offset)
                                           : owner + "." + name;

  for (auto& [id, active] : active_) {
    const Hook& hook = active.compiled->hook;
    if (hook.on != Hook::On::Access || !(write ? hook.writes : hook.reads)) continue;
    const bool wanted = any_matches(hook.what, whole) || (!owner.empty() && any_matches(hook.what, owner)) ||
                        (known != nullptr && (any_matches(hook.what, known->peripheral) || any_matches(hook.what, known->full_name())));
    if (!wanted || !due(active) || !hook.log) continue;

    const uint32_t pc = system_->in_dma() ? 0 : system_->core().pc();
    Repeated& last = active.last;
    if (last.times != 0 && last.pc == pc && last.address == address && last.write == write && last.value == value) {
      if (is_round(++last.times)) {
        say(hook, "access", value, std::format("{} {} = 0x{:x} again, {} times so far", write ? "write" : "read", whole, value, last.times));
      }
      continue;
    }
    if (last.times > 1 && !is_round(last.times)) {
      say(hook, "access", last.value, std::format("{} {} = 0x{:x} again, {} times", last.write ? "write" : "read", last.name, last.value,
                                                  last.times));
    }
    last = {.pc = pc, .address = address, .value = value, .write = write, .times = 1, .name = whole};
    const std::string fields = known == nullptr ? "" : describe_fields(*known, value);
    say(hook, "access", value, std::format("{} {} = 0x{:x}{}, {}", write ? "write" : "read", whole, value,
                                           fields.empty() ? "" : " [" + fields + "]", system_->in_dma() ? "by DMA" : where(pc)));
  }
}

// ── Snapshots ─────────────────────────────────────────────────────────

void Hooks::state(StateIo& io) {
  io(next_, place_.cycle, place_.pc, place_.next, circle_.before, circle_.moves);
  const size_t count = io.count(active_.size());
  if (io.restoring()) {
    active_.clear();
    for (size_t i = 0; i < count; ++i) {
      uint64_t id = 0;
      Hook hook;
      Active active;
      io(id);
      hook.state(io);
      io(active.seen, active.last.pc, active.last.address, active.last.value, active.last.write, active.last.times,
         active.last.name);
      active.compiled = compile(hook);
      active_.emplace(id, std::move(active));
    }
  } else {
    for (auto& [key, active] : active_) {
      uint64_t id = key;
      Hook hook = active.compiled->hook;
      io(id);
      hook.state(io);
      io(active.seen, active.last.pc, active.last.address, active.last.value, active.last.write, active.last.times,
         active.last.name);
    }
  }
  const size_t calls = io.count(returns_.size());
  if (io.restoring()) returns_.resize(calls);
  for (Return& call : returns_) io(call.address, call.stack, call.function, call.hook, call.called_at, call.counted);
  const size_t changes = io.count(changes_.size());
  if (io.restoring()) changes_.assign(changes, {});
  for (Change& change : changes_) {
    bool adds = change.added != nullptr;
    Hook hook = adds ? change.added->hook : Hook{};
    io(adds, change.removed);
    if (adds) hook.state(io);
    if (adds && io.restoring()) change.added = compile(hook);
  }
}

}  // namespace costar::target
