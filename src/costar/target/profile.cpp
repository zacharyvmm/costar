#include "costar/target/profile.hpp"

#include <algorithm>
#include <format>
#include <set>
#include <utility>

#include "costar/target/interrupt_names.hpp"

namespace costar::target {

// ── The timeline ──────────────────────────────────────────────────────

namespace {

std::string json_text(std::string_view text) {
  std::string out = "\"";
  for (const char c : text) {
    if (c == '"' || c == '\\') out += '\\', out += c;
    else if (static_cast<unsigned char>(c) < 0x20) out += std::format("\\u{:04x}", c);
    else out += c;
  }
  return out + "\"";
}

// Microseconds, as trace events have them, to the nanosecond.
std::string microseconds_text(Time ns) { return std::format("{}.{:03}", ns / 1000, ns % 1000); }

}  // namespace

void Timeline::event(const std::string& text) {
  write_(std::exchange(first_, false) ? "\n" : ",\n");
  write_(text);
}

void Timeline::name_machine(uint32_t machine, std::string_view name) {
  event(std::format(R"({{"ph":"M","pid":{},"name":"process_name","args":{{"name":{}}}}})", machine, json_text(name)));
}

void Timeline::name_track(uint32_t machine, uint32_t track, std::string_view name) {
  event(std::format(R"({{"ph":"M","pid":{},"tid":{},"name":"thread_name","args":{{"name":{}}}}})", machine, track, json_text(name)));
  event(std::format(R"({{"ph":"M","pid":{},"tid":{},"name":"thread_sort_index","args":{{"sort_index":{}}}}})", machine, track, track));
}

void Timeline::slice(uint32_t machine, uint32_t track, std::string_view name, Time from, Time to) {
  event(std::format(R"({{"ph":"X","pid":{},"tid":{},"ts":{},"dur":{},"name":{}}})", machine, track, microseconds_text(from),
                    microseconds_text(to - from), json_text(name)));
}

// ── The profile ───────────────────────────────────────────────────────

namespace {

// Counted from Profile::first_track_.
constexpr uint32_t kRunningTrack = 1, kInterruptTrack = 2, kFirstThreadTrack = 3;
constexpr uint32_t kTracksOfCore = 10'000;
constexpr uint32_t kNoStack = UINT32_MAX;  // of a stack's first frame: nothing returns from it

std::string name_of_core(const BoardSpec& board, size_t core) {
  if (board.other_cores.empty()) return "";
  const std::string& name = core == 0 ? board.core.name : board.other_cores.at(core - 1).name;
  return name.empty() ? std::format("core{}", core) : name;
}

}  // namespace

Profile::Profile(const Firmware& firmware, const BoardSpec& board, std::string machine, const Settings& settings, Timeline* timeline,
                 uint32_t machine_id, size_t core)
    : firmware_(firmware),
      board_(board),
      core_(core),
      core_name_(name_of_core(board, core)),
      machine_(std::move(machine)),
      settings_(settings),
      windowed_(settings.from != 0 || settings.until != kNever),
      timeline_(timeline),
      machine_id_(machine_id),
      first_track_(static_cast<uint32_t>(core) * kTracksOfCore),
      calls_(firmware),
      rtos_(firmware) {
  if (timeline_ == nullptr) return;
  if (core == 0) timeline_->name_machine(machine_id_, machine_);
  name_track(kRunningTrack, "running");
  name_track(kInterruptTrack, "interrupts");
}

void Profile::name_track(uint32_t track, const std::string& name) {
  timeline_->name_track(machine_id_, first_track_ + track, core_name_.empty() ? name : core_name_ + ": " + name);
}

void Profile::attach(System& system) {
  system_ = &system;
  last_ = run_began_ = now();
  start();
  system.keep_together(true);  // a stack belongs to a time that all cores have reached
  system.core(core_).observe(this);
  system.observe_exceptions(*this, true, core_);
}

void Profile::start() {
  threads_.clear();
  interrupts_.clear();
  pended_.clear();
  thread_ = 0;
  // Until an RTOS runs its first thread.
  threads_[0] = begin(root_named("startup"), kFirstThreadTrack, system_->core(core_).pc());
  if (system_->in_reset(core_)) --nodes_[threads_[0].frames.back().node].calls;  // it isn't anywhere yet
  if (tracks_.empty() && timeline_ != nullptr) name_track(kFirstThreadTrack, "startup");
  tracks_.try_emplace(0, kFirstThreadTrack);
  context_ = &threads_[0];
  function_ = nodes_[context_->frames.back().node].function;
  check_thread_ = returning_ = false;
}

void Profile::detach() {
  if (system_ == nullptr) return;
  if (returning_) finish_return();
  charge();
  if (last_ < system_->now()) {  // the clock of a core that sleeps, or is held in reset, isn't up to date
    const Time since = std::exchange(last_, system_->now());
    if (system_->in_reset(core_)) stood_still(since, "held in reset");
    else if (system_->core(core_).idle_cycles() != 0) stood_still(since, "asleep");
  }
  end_run();
  while (!interrupts_.empty()) end_interrupt();
  for (auto& [id, context] : threads_) end_context(context);
  let_go();
  threads_.clear();
  context_ = nullptr;
  function_ = &unknown_;
}

void Profile::let_go() {
  if (system_ == nullptr) return;
  system_->core(core_).observe(nullptr);
  system_->observe_exceptions(*this, false, core_);
  system_ = nullptr;
}

// ── Names and the tree ────────────────────────────────────────────────

const Profile::Function* Profile::function_at(uint32_t address) {
  if (function_->has(address)) return function_;
  if (const Calls::Range* range = calls_.range_at(address)) {
    std::unique_ptr<Function>& function = functions_[range->begin];
    if (function == nullptr) {
      function = std::make_unique<Function>(Function{range->function->name, range->begin, range->end - range->begin, range->function->module});
    }
    return function.get();
  }
  // Instructions in an array, as for an exact delay.
  const auto [known, is_new] = others_.try_emplace(address, &unknown_);
  if (!is_new) return known->second;
  const ElfImage::Symbol* object = firmware_.image.at(address);
  if (object == nullptr) return &unknown_;
  std::unique_ptr<Function>& function = functions_[object->address];
  if (function == nullptr) function = std::make_unique<Function>(Function{object->name, object->address, object->size, object->module});
  return known->second = function.get();
}

uint32_t Profile::node_of(uint32_t parent, const Function* function) {
  const auto [place, is_new] = nodes_[parent].callees.try_emplace(function, static_cast<uint32_t>(nodes_.size()));
  const uint32_t node = place->second;
  if (is_new) nodes_.push_back({.function = function, .name = {}, .parent = parent});
  return node;
}

uint32_t Profile::root_named(const std::string& name) {
  const auto [place, is_new] = roots_.try_emplace(name, static_cast<uint32_t>(nodes_.size()));
  const uint32_t node = place->second;
  if (is_new) nodes_.push_back({.function = nullptr, .name = name, .parent = node});
  return node;
}

std::string Profile::thread_name(uint32_t thread) const {
  const auto module = modules_.find(thread);
  const std::string name = module == modules_.end() ? "" : rtos_.name(*system_, module->second, thread, core_);
  return name.empty() ? std::format("thread {}", calls_.place(thread)) : name;
}

// ── Time ──────────────────────────────────────────────────────────────

Time Profile::counted(Time from, Time to) const {
  from = std::max(from, settings_.from);
  to = std::min(to, settings_.until);
  return to > from ? to - from : 0;
}

void Profile::charge() {
  const Time now = this->now(), time = counted(last_, now);
  Node& node = nodes_[context_->frames.back().node];
  node.self += time;
  node.instructions += instructions_ - charged_instructions_;
  context_->self += time;
  ran_ += time;
  charged_instructions_ = instructions_;
  last_ = now;
}

void Profile::slept(uint64_t cycles) {
  if (returning_) finish_return();
  charge();
  const Time began = system_->before_now(cycles, core_), slept = counted(began, last_);
  nodes_[context_->frames.back().node].self -= slept;
  context_->self -= slept;
  ran_ -= slept;
  stood_still(began, "asleep");
}

void Profile::stood_still(Time from, std::string_view how) {
  asleep_ += counted(from, last_);
  end_run();
  slice(kRunningTrack, how, from, last_, true);
}

void Profile::released() {
  while (!interrupts_.empty()) end_interrupt();
  for (auto& [id, context] : threads_) end_context(context);
  const Time since = std::exchange(last_, now());
  run_began_ = last_;
  stood_still(since, "held in reset");
  start();
}

void Profile::slice(uint32_t track, std::string_view name, Time from, Time to, bool always) {
  if (timeline_ == nullptr) return;
  from = std::max(from, settings_.from);
  to = std::min(to, settings_.until);
  if (to <= from || (!always && to - from < settings_.shortest)) return;
  timeline_->slice(machine_id_, first_track_ + track, name, from, to);
}

// What ran since the last change ran until now.
void Profile::end_run() {
  slice(kRunningTrack, nodes_[context_->root].name, run_began_, last_, true);
  run_began_ = last_;
}

void Profile::select(Context& context) {
  end_run();
  context_ = &context;
  function_ = nodes_[context.frames.back().node].function;
}

// ── Stacks ────────────────────────────────────────────────────────────

Profile::Context Profile::begin(uint32_t root, uint32_t track, uint32_t address) {
  const uint32_t node = node_of(root, function_at(address));
  ++nodes_[node].calls;
  return {.root = root, .track = track, .frames = {{.node = node, .return_to = 0, .stack = kNoStack, .began = last_}}, .began = last_};
}

void Profile::enter(uint32_t function, uint32_t return_to, uint32_t stack) {
  const uint32_t node = node_of(context_->frames.back().node, function_at(function));
  ++nodes_[node].calls;
  context_->frames.push_back({.node = node, .return_to = return_to, .stack = stack, .began = last_});
  function_ = nodes_[node].function;
}

void Profile::leave() {
  const Frame& frame = context_->frames.back();
  slice(context_->track, nodes_[frame.node].function->name, frame.began, last_);
  context_->frames.pop_back();
  function_ = nodes_[context_->frames.back().node].function;
}

void Profile::replace(uint32_t address) {
  Frame& frame = context_->frames.back();
  slice(context_->track, nodes_[frame.node].function->name, frame.began, last_);
  frame.node = node_of(nodes_[frame.node].parent, function_at(address));
  frame.began = last_;
  ++nodes_[frame.node].calls;
  function_ = nodes_[frame.node].function;
}

bool Profile::returns(const Context& context, uint32_t next, uint32_t stack) const {
  const Frame& frame = context.frames.back();
  return frame.stack == stack && frame.return_to == next;
}

void Profile::end_context(Context& context) {
  for (; !context.frames.empty(); context.frames.pop_back()) {
    slice(context.track, nodes_[context.frames.back().node].function->name, context.frames.back().began, last_);
  }
}

bool Profile::follow_thread(uint32_t next, bool starts) {
  check_thread_ = false;
  const uint16_t module = function_at(next)->module;
  const uint32_t thread = rtos_.current(*system_, module, core_);
  if (thread == thread_ && !starts) return false;
  if (thread == 0 && !starts) return false;  // the RTOS has no thread now: whoever ran goes on
  charge();
  modules_[thread] = module;
  const auto known = threads_.find(thread);
  if (known == threads_.end() || starts) {
    const auto [track, is_new] = tracks_.try_emplace(thread, kFirstThreadTrack + static_cast<uint32_t>(tracks_.size()));
    const std::string name = thread_name(thread);
    if (is_new && timeline_ != nullptr) name_track(track->second, name);
    if (known != threads_.end() && thread != 0) end_context(known->second);  // another thread in the old one's memory
    threads_[thread] = begin(root_named(name), track->second, next);
  }
  thread_ = thread;
  select(threads_.at(thread));
  return true;
}

bool Profile::is_call(uint32_t pc) const {
  uint8_t code[4] = {};
  system_->bus(core_).read_block(pc, code);
  const uint32_t first = code[0] | code[1] << 8, second = code[2] | code[3] << 8;
  uint32_t length = 0;
  if (firmware_.image.machine == ElfImage::kArm) {
    if ((first & 0xF800) == 0xF000 && (second & 0xD000) == 0xD000) length = 4;  // BL
    if ((first & 0xFF83) == 0x4780) length = 2;                                  // BLX, BLXNS
    return length != 0 && (reg(calls_.return_address()) | 1) == (pc + length) + 1;
  }
  // The link register is ra, or t0 for the compiler's helpers.
  const uint32_t rd = first >> 7 & 31;
  const bool full = (first & 3) == 3;
  if (full && ((first & 0x7F) == 0x6F || (first & 0x7F) == 0x67) && (rd == 1 || rd == 5)) return reg(rd) == pc + 4;
  const bool compressed_jalr = (first & 0xF07F) == 0x9002 && rd != 0, compressed_jal = (first & 0xE003) == 0x2001;
  const bool table_call = (first & 0xFC03) == 0xA002 && (first >> 2 & 0xFF) >= 32;  // cm.jalt
  return !full && (compressed_jalr || compressed_jal || table_call) && reg(1) == pc + 2;
}

// Anything but going on to the next instruction in the same function.
void Profile::transfer(uint32_t pc, uint32_t next) {
  if (returning_) finish_return();
  // An SVC or a fault on Arm: `next` is the handler that entered() is about to tell of.
  if (firmware_.image.machine == ElfImage::kArm && reg(calls_.program_counter()) != next) return;
  // A debugger or a hook ended the call before this instruction.
  if (!function_->has(pc) && context_->frames.size() > 1 && context_->frames.back().return_to == pc) leave();
  if (check_thread_ && interrupts_.empty()) follow_thread(next);

  const uint32_t stack = reg(calls_.stack_pointer());
  if (is_call(pc)) {
    charge();
    if (rtos_.starts_thread(next) && interrupts_.empty()) {
      follow_thread(next, /*starts=*/true);
      return;
    }
    enter(next, reg(calls_.return_address()) & ~1u, stack);
    return;
  }
  if (returns(*context_, next, stack)) {
    charge();
    leave();
    return;
  }
  if (function_->has(next) || (function_ == &unknown_ && function_at(next) == &unknown_)) return;

  charge();
  if (interrupts_.empty()) {
    follow_thread(next);
  } else if (const uint32_t thread = rtos_.current(*system_, function_at(next)->module, core_); threads_.contains(thread)) {
    // RISC-V: a handler can switch to a thread that gave up the processor by
    // itself, and goes on without an MRET.
    if (returns(threads_.at(thread), next, stack)) {
      while (!interrupts_.empty()) end_interrupt();
      thread_ = thread;
      select(threads_.at(thread));
    }
  }
  while (context_->frames.size() > 1 && context_->frames.back().stack < stack) leave();  // longjmp()
  if (returns(*context_, next, stack)) leave();
  if (!function_->has(next)) replace(next);
}

// ── Exceptions ────────────────────────────────────────────────────────

// Again without a handler in between: something cleared it, and the wait begins now.
void Profile::pended(uint32_t number) { pended_.insert_or_assign(number, now()); }

void Profile::entered(uint32_t number, uint32_t handler) {
  if (returning_) finish_return();
  charge();
  Handled& handled = handled_[number];
  const bool counts = last_ >= settings_.from && last_ <= settings_.until;
  if (counts) ++handled.times;
  if (const auto pended = pended_.find(number); pended != pended_.end()) {
    const Time waited = last_ - pended->second;
    if (counts) {
      ++handled.waits;
      handled.waited += waited;
      handled.longest_wait = std::max(handled.longest_wait, waited);
      handled.shortest_wait = std::min(handled.shortest_wait, waited);
    }
    pended_.erase(pended);
  }
  const std::string name = exception_name(board_, number);
  Context context = begin(root_named("[" + (name.empty() ? std::to_string(number) : name) + "]"), kInterruptTrack, handler);
  context.exception = number;
  end_run();
  interrupts_.push_back(std::move(context));
  context_ = &interrupts_.back();
  function_ = nodes_[context_->frames.back().node].function;
}

// The instruction that returns is still the handler's: finish_return() is next.
void Profile::returned() { returning_ = check_thread_ = true; }

void Profile::finish_return() {
  returning_ = false;
  charge();
  if (!interrupts_.empty()) end_interrupt();
}

void Profile::end_interrupt() {
  end_run();
  Context& ended = interrupts_.back();
  end_context(ended);
  Handled& handled = handled_[ended.exception];
  handled.self += ended.self;
  handled.longest = std::max(handled.longest, counted(ended.began, last_));
  slice(kInterruptTrack, nodes_[ended.root].name, ended.began, last_, true);
  interrupts_.pop_back();
  context_ = interrupts_.empty() ? &threads_.at(thread_) : &interrupts_.back();
  function_ = nodes_[context_->frames.back().node].function;
}

// ── What it found ─────────────────────────────────────────────────────

void Profile::write_folded(std::ostream& out) const {
  std::map<std::string, Time> stacks;
  for (uint32_t i = 0; i < nodes_.size(); ++i) {
    if (nodes_[i].self == 0) continue;
    std::string stack;
    for (uint32_t at = i;; at = nodes_[at].parent) {
      const Node& node = nodes_[at];
      stack = (node.function != nullptr ? node.function->name : node.name) + (stack.empty() ? "" : ";" + stack);
      if (node.function == nullptr) break;
    }
    stacks[machine_ + ";" + (core_name_.empty() ? "" : core_name_ + ";") + stack] += nodes_[i].self;
  }
  for (const auto& [stack, time] : stacks) out << stack << ' ' << time << '\n';
}

namespace {

enum Class { Arithmetic, Multiply, Load, Store, Jump, FloatingPoint, Other, kClasses };
constexpr std::array<const char*, kClasses> kClassNames = {"arithmetic and logic", "multiply and divide", "load", "store",
                                                           "branch and call",      "floating point",      "other"};

Class arm_class(uint32_t first, uint32_t second) {
  if (first < 0xE800) {
    const uint32_t op = first >> 10;
    if (op == 0x10 && (first & 0x3C0) == 0x340) return Multiply;
    if (op == 0x11) return (first >> 8 & 3) == 3 ? Jump : Arithmetic;
    if (op < 0x12) return Arithmetic;
    switch (first >> 11) {
      case 0x09: return Load;                                             // LDR (literal)
      case 0x0A: return (first >> 9 & 7) < 3 ? Store : Load;              // register offset
      case 0x0B: return Load;
      case 0x0C: case 0x0E: case 0x10: case 0x12: case 0x18: return Store;
      case 0x0D: case 0x0F: case 0x11: case 0x13: case 0x19: return Load;
      case 0x14: case 0x15: return Arithmetic;
      case 0x16: if ((first & 0xFE00) == 0xB400) return Store; return (first & 0xF500) == 0xB100 ? Jump : Arithmetic;
      case 0x17: if ((first & 0xFE00) == 0xBC00) return Load; return (first & 0xFD00) == 0xB900 ? Jump : Other;
      case 0x1A: case 0x1B: case 0x1C: return Jump;
      default: return Other;
    }
  }
  const uint32_t op1 = first >> 11 & 3, op2 = first >> 4 & 0x7F;
  if ((op2 & 0x40) != 0 && op1 != 2) return FloatingPoint;
  if (op1 == 1) {
    if ((op2 & 0x64) == 0x04 && (first & 0xFFF0) == 0xE8D0 && (second & 0xFFE0) == 0xF000) return Jump;  // TBB, TBH
    return (op2 & 0x60) == 0 ? ((first & 0x10) != 0 ? Load : Store) : Arithmetic;
  }
  if (op1 == 2) return (second & 0x8000) == 0 ? Arithmetic : (second & 0x5000) == 0 && (first >> 6 & 0xE) == 0xE ? Other : Jump;
  if ((op2 & 0x71) == 0) return Store;
  if ((op2 & 0x60) == 0) return Load;
  return (op2 & 0x70) == 0x30 ? Multiply : Arithmetic;
}

Class riscv_class(uint32_t code) {
  if ((code & 3) == 3) {
    switch (code >> 2 & 31) {
      case 0x00: return Load;
      case 0x08: return Store;
      case 0x0B: return (code >> 27 & 31) == 2 ? Load : Store;  // atomic
      case 0x0C: return code >> 25 == 1 ? Multiply : Arithmetic;
      case 0x04: case 0x05: case 0x0D: return Arithmetic;
      case 0x18: case 0x19: case 0x1B: return Jump;
      case 0x01: case 0x09: case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: return FloatingPoint;
      default: return Other;
    }
  }
  const uint32_t half = code & 0xFFFF, group = (half & 3) << 3 | half >> 13;
  switch (group) {
    case 0x02: case 0x12: return Load;
    case 0x06: case 0x16: return Store;
    case 0x01: case 0x03: case 0x05: case 0x07: case 0x11: case 0x13: case 0x17: return FloatingPoint;
    case 0x09: case 0x0D: case 0x0E: case 0x0F: return Jump;
    case 0x04: return (half >> 10 & 7) < 2 ? Load : Store;                      // Zcb: c.lbu, c.sb, ...
    case 0x14: return (half & 0x7C) == 0 && (half & 0xF80) != 0 ? Jump : Arithmetic;  // c.jr, c.jalr
    case 0x15: return (half >> 8 & 0x1F) == 0x18 ? Store : (half & 0x1C00) == 0 ? Jump : Load;  // cm.push, cm.pop, cm.jt
    default: return Arithmetic;
  }
}

std::string milliseconds_text(Time ns) { return std::format("{}.{:06}", ns / 1'000'000, ns % 1'000'000); }
std::string percent(Time part, Time whole) {
  return whole == 0 ? "-" : std::format("{:.2f}%", 100.0 * static_cast<double>(part) / static_cast<double>(whole));
}

}  // namespace

void Profile::write_report(std::ostream& out) const {
  const Time whole = ran_ + asleep_;
  out << std::format("{}: {} ms, of which {} ms ({}) asleep, and {} instructions\n",
                     core_name_.empty() ? machine_ : machine_ + ", " + core_name_, milliseconds_text(whole),
                     milliseconds_text(asleep_), percent(asleep_, whole), instructions_);

  // A function's whole time is that of its topmost calls: not again of itself within itself.
  struct Total {
    Time self = 0, all = 0;
    uint64_t calls = 0, instructions = 0;
  };
  std::vector<Time> below(nodes_.size());  // with what they call; callees come after their callers
  for (size_t i = nodes_.size(); i-- > 0;) {
    below[i] += nodes_[i].self;
    if (nodes_[i].function != nullptr) below[nodes_[i].parent] += below[i];
  }
  std::map<const Function*, Total> totals;
  for (uint32_t i = 0; i < nodes_.size(); ++i) {
    const Node& node = nodes_[i];
    if (node.function == nullptr) continue;
    Total& total = totals[node.function];
    total.self += node.self;
    total.calls += node.calls;
    total.instructions += node.instructions;
    bool within_itself = false;
    for (uint32_t at = node.parent; nodes_[at].function != nullptr; at = nodes_[at].parent) {
      within_itself |= nodes_[at].function == node.function;
    }
    if (!within_itself) total.all += below[i];
  }

  out << "\nThreads and interrupts\n" << std::format("{:>14} {:>8}  {}\n", "ms", "of all", "name");
  std::vector<std::pair<Time, std::string>> roots;
  for (const auto& [name, node] : roots_) roots.emplace_back(below[node], name);
  std::ranges::sort(roots, [](const auto& a, const auto& b) { return a.first != b.first ? a.first > b.first : a.second < b.second; });
  for (const auto& [time, name] : roots) out << std::format("{:>14} {:>8}  {}\n", milliseconds_text(time), percent(time, whole), name);

  if (!handled_.empty()) {
    out << "\nInterrupts: how long from pending to the handler's first instruction, and in handlers\n"
        << std::format("{:>8} {:>10} {:>10} {:>10} {:>12} {:>10}  {}\n", "times", "wait min", "mean", "max ns", "total ns", "max ns", "name");
    for (const auto& [number, h] : handled_) {
      if (h.times == 0) continue;
      const auto wait = [&](Time ns) { return h.waits == 0 ? std::string("-") : std::to_string(ns); };
      out << std::format("{:>8} {:>10} {:>10} {:>10} {:>12} {:>10}  {}\n", h.times, wait(h.shortest_wait),
                         wait(h.waits == 0 ? 0 : h.waited / h.waits), wait(h.longest_wait), h.self, h.longest, exception_name(board_, number));
    }
  }

  out << "\nFunctions\n"
      << std::format("{:>14} {:>8} {:>14} {:>12} {:>14}  {}\n", "self ms", "of all", "with calls ms", "calls", "instructions", "name");
  std::vector<std::pair<const Function*, Total>> sorted(totals.begin(), totals.end());
  std::ranges::sort(sorted, [](const auto& a, const auto& b) {
    if (a.second.self != b.second.self) return a.second.self > b.second.self;
    return std::pair(a.first->name, a.first->begin) < std::pair(b.first->name, b.first->begin);
  });
  for (const auto& [function, total] : sorted) {
    if (total.calls == 0 && total.instructions == 0) continue;
    out << std::format("{:>14} {:>8} {:>14} {:>12} {:>14}  {}\n", milliseconds_text(total.self), percent(total.self, whole),
                       milliseconds_text(total.all), total.calls, total.instructions, function->name);
  }

  std::array<uint64_t, kClasses> classes{};
  uint64_t known = 0;
  for (const ElfImage::Segment& segment : firmware_.image.segments) {
    if (!segment.executable) continue;
    for (size_t at = 0; at + 2 <= segment.bytes.size(); at += 2) {
      const uint64_t count = counts_.count(segment.address + static_cast<uint32_t>(at));
      if (count == 0) continue;
      const auto half = [&](size_t i) -> uint32_t {
        return i + 1 < segment.bytes.size() ? static_cast<uint32_t>(segment.bytes[i] | segment.bytes[i + 1] << 8) : 0;
      };
      const uint32_t first = half(at), second = half(at + 2);
      classes[firmware_.image.machine == ElfImage::kArm ? arm_class(first, second) : riscv_class(first | second << 16)] += count;
      known += count;
    }
  }
  out << "\nInstructions by class\n";
  for (size_t i = 0; i < kClasses; ++i) {
    out << std::format("{:>14} {:>8}  {}\n", classes[i], percent(classes[i], instructions_), kClassNames[i]);
  }
  if (const uint64_t unknown = instructions_ - known; unknown != 0) {
    out << std::format("{:>14} {:>8}  in RAM, not told apart\n", unknown, percent(unknown, instructions_));
  }
}

}  // namespace costar::target
