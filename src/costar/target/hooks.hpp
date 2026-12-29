#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/target/calls.hpp"
#include "costar/target/system.hpp"
#include "costar/time.hpp"

namespace costar::target {

// Something to note, or to do, whenever firmware comes to some point.  It takes
// no virtual time: a run with hooks that only log is the run without them.
struct Hook {
  enum class On : uint8_t {
    Call,       // functions, by name (Calls::matching())
    Address,    // an instruction: "0x8000100", "main+0x10"
    Watch,      // an access to a variable, or to an address: "counter", "0x20000000"
    Interrupt,  // the entry to a handler, by the exception's name or number, or by the handler's
    Access,     // an access to a peripheral's registers: "usart2", "usart2.CR1", "*"
  };
  struct Named {
    std::string name, value;
    bool operator==(const Named&) const = default;
  };

  On on = On::Call;
  std::vector<std::string> what = {};  // any of these; but for Address and Watch, * and ? are wildcards
  // Its records are labelled "hook", and start with this.  Empty: the label is
  // "call" ("return"), "address", "watch", "interrupt" or "access".
  std::string name = {};

  // ── When ────────────────────────────────────────────────────────────
  Time from = 0, until = kNever;
  uint64_t after = 0;                  // not the first ones
  uint64_t times = 0;                  // no more than this; 0: always
  std::vector<Named> arguments = {};   // Call: only with these (Calls::is()), by a parameter's name or number, from 0
  std::optional<std::string> returned = {};  // Call: only those that return this, and once they do
  bool reads = true, writes = true;    // Watch, Access
  uint32_t size = 0;                   // Watch: bytes from there; 0: the variable's, or 4

  // ── What ────────────────────────────────────────────────────────────
  bool log = true;
  bool log_return = false;                // Call: when it returns, too
  std::optional<int64_t> result = {};     // Call: it isn't executed, but returns this at once
  // Call, Address: registers, by GDB's names, and numbers.  With `returned` it is
  // when the call returns that, as all else.
  std::vector<Named> set = {};

  bool operator==(const Hook&) const = default;
  void state(StateIo& io);
};

// The hooks of one machine, over all its Systems.  In what order they act:
// docs/ARCHITECTURE.md, Hooks.
class Hooks final : private StopHandler {
 public:
  using Trace = std::function<void(Time at, std::string_view label, uint32_t value, std::string text)>;
  Hooks(const Firmware& firmware, const BoardSpec& board, Trace trace);
  ~Hooks();

  // Throws std::invalid_argument if the hook's names mean nothing in this firmware.
  void check(const Hook& hook) const { compile(hook); }
  // The same, if it sets registers that no core of `system` has.
  static void check_registers(const Hook& hook, const System& system);
  // What a Trace adds or removes changes nothing for the event that it is told
  // about: all hooks there were have that first.  What it does itself to the
  // machine is no event.
  void add(const Hook& hook);
  // Before all that add() added, in front of one that answers a call.  Patterns that
  // such a hook from a saved state has already are left out.
  void add_first(Hook hook);
  // Those with this name.
  void remove(std::string_view name);
  // `system` has just been made, or is about to go.
  void attach(System& system);
  void detach();

  const Calls& calls() const { return calls_; }

  // The hooks themselves, and what they have counted.
  void state(StateIo& io);

 private:
  struct Compiled {
    Hook hook;
    std::vector<const ElfImage::Symbol*> functions = {};  // Call
    uint32_t address = 0, size = 0;                       // Address, Watch
  };
  struct Repeated {  // the last access that was logged
    uint32_t pc = 0, address = 0, value = 0;
    bool write = false;
    uint64_t times = 0;
    std::string name = {};
  };
  struct Active {
    std::shared_ptr<const Compiled> compiled;
    uint64_t seen = 0;
    std::vector<Repeated> last = {};  // by each core
  };
  // A call that a hook wants to know the end of.
  struct Return {
    uint32_t core;
    uint32_t address, stack;  // it returns there, with this stack pointer
    uint32_t function;
    uint64_t hook;
    uint64_t called_at;
    bool counted;
  };
  // Tells of a core's interrupts, and of its reset, before which it won't finish anything.
  struct CoreObserver final : ExceptionObserver {
    CoreObserver(Hooks& all, size_t core) : all(all), core(core) {}
    void entered(uint32_t number, uint32_t handler) override { all.entered(core, number, handler); }
    void held() override { all.places_[core] = {}; }
    Hooks& all;
    const size_t core;
  };
  class Watched;           // a peripheral whose accesses are logged
  class WatchedElsewhere;  // and what no model has
  friend class Watched;

  // The System's stops for hooks and returns, counted: two can want the same.
  struct Watch {
    uint32_t address, size;
    Core::Watch kind;
    auto operator<=>(const Watch&) const = default;
  };
  struct Change {
    std::shared_ptr<const Compiled> added;  // or, if there is none:
    std::string removed;                    // hooks with this name
  };
  // Where a core is, and which hooks have been told that: a debugger can stop there
  // before the others, a snapshot be taken, hooks be added that have this place too,
  // and the core come again after it had to wait for another one.
  struct Place {
    uint64_t cycle = UINT64_MAX;  // System::executed()
    uint32_t pc = 0;
    uint64_t next = 0;  // hooks from this one on haven't; 0: nor have those that wait for a return to there
  };
  enum class Told : uint8_t {
    All,
    Moved,   // one led the program elsewhere
    Before,  // the next one changes the machine, and a debugger wants to see this place first
  };
  struct Dispatch;  // while there is one, hooks are told about something that a core did
  // Hooks that lead to each other's places with nothing executed do so for ever once
  // all is as it was before.  Where they were is remembered at ever longer distances,
  // so a circle is found however long the way into it is.
  struct Circle {
    std::vector<uint64_t> before = {};
    uint64_t moves = 0;
    bool closed_by(std::vector<uint64_t> now);
  };

  std::shared_ptr<const Compiled> compile(const Hook& hook) const;
  // Throw std::invalid_argument if nothing can match.
  void check_interrupt(const std::string& pattern) const;
  void check_access(const std::string& pattern) const;
  void change(Change change);
  void apply(const Change& change);
  void apply_changes();
  void remove_now(const std::string& name);
  void start(uint64_t id, std::shared_ptr<const Compiled> compiled);
  void install(const Active& active, bool on);
  void stop_at(uint32_t address, bool on);
  void stop_after(const Watch& watch, bool on);
  void watch_peripherals(bool on);
  bool wants_accesses() const;
  void erase_return(size_t index);
  // That core stands where it was when hooks were last told about its place.
  bool stands_there(size_t core) const {
    return places_[core].cycle == system_->executed(core) && places_[core].pc == system_->core(core).pc();
  }
  // And some have not been told yet.
  bool has_more_to_tell(size_t core) const {
    const uint64_t next = places_[core].next;
    return stands_there(core) && (next == 0 || active_.lower_bound(next) != active_.end());
  }
  // That core stands at a place, maybe one that it stood at before.
  void arrive(size_t core);
  // Tells what is left to tell where that core is, and wherever hooks lead it from
  // there.  Whether it goes on then.  `seen`: a debugger has stopped it here already.
  bool tell_places(size_t core, bool seen);
  Told tell_place(bool seen);
  // All that decides what hooks do as long as nothing is executed.
  std::vector<uint64_t> standing() const;

  bool goes_on(size_t core) override;
  bool resumes(size_t core) override;
  void stands() override;
  void entered(size_t core, uint32_t number, uint32_t handler);
  void accessed(const Peripheral* peripheral, uint32_t address, uint32_t offset, bool write, uint32_t value);

  // What follows is about core core_, at at_.
  void at_watch(std::span<const Core::Touch> accesses);
  // Whether the call returned what its hook waits for.
  bool wanted(const Return& call) const;
  void at_return(const Return& call);
  void at_address(Active& active);
  // Whether the arguments are those that the hook waits for.
  bool wanted(const Hook& hook, const ElfImage::Symbol& function) const;
  // Whether it led the program elsewhere, if only to the place of this very call.
  bool at_call(uint64_t id, Active& active, const ElfImage::Symbol& function, bool has_caller);
  // Whether the hook acts the next time that what it waits for happens now.
  bool acts_next(const Active& active) const;
  // The same, and that is now.
  bool due(Active& active);
  uint32_t peek(uint32_t address, unsigned width) const;
  void say(const Hook& hook, const char* label, uint32_t value, std::string text);
  std::string where(uint32_t pc) const;
  void set_registers(const Hook& hook);

  uint32_t reg(size_t index) const { return static_cast<uint32_t>(core().read_register(index)); }
  Core& core() const { return system_->core(core_); }

  const Firmware& firmware_;
  const BoardSpec& board_;
  const Trace trace_;
  const Calls calls_;
  System* system_ = nullptr;
  std::map<uint64_t, Active> active_;  // in the order they were added
  static constexpr uint64_t kFirst = 1, kOthers = 1 << 16;  // from there on: add_first()'s, all others
  uint64_t next_ = kOthers;
  std::vector<Return> returns_;
  std::map<uint32_t, uint32_t> stops_;  // how many want each of them
  std::map<Watch, uint32_t> watches_;
  bool dispatching_ = false;
  std::vector<Change> changes_;  // for when all have been told
  // Of each core: the last one that hooks were told about, and how it came there.
  std::vector<Place> places_;
  std::vector<Circle> circles_;
  size_t core_ = 0;
  Time at_ = 0;
  std::vector<std::unique_ptr<CoreObserver>> observers_;
  bool watching_ = false;  // the two below are in place
  std::vector<std::unique_ptr<Watched>> watched_;
  std::unique_ptr<WatchedElsewhere> elsewhere_;
};

}  // namespace costar::target
