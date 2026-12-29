#include "costar/session.hpp"

#include <algorithm>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string_view>

#include "costar/saved_state.hpp"
#include "costar/session_engine.hpp"

namespace costar {

// ── Records to stop at ────────────────────────────────────────────────

namespace {

// Whether hex digits, two a byte, have `bytes` somewhere.
bool hex_contains(std::string_view hex, const Frame& bytes) {
  const auto digit = [](char c) { return c <= '9' ? c - '0' : c - 'a' + 10; };
  for (size_t at = 0; at + 2 * bytes.size() <= hex.size(); at += 2) {
    size_t same = 0;
    while (same < bytes.size() && (digit(hex[at + 2 * same]) << 4 | digit(hex[at + 2 * same + 1])) == bytes[same]) ++same;
    if (same == bytes.size()) return true;
  }
  return false;
}

// Its text is "<device> <hex>" (tx, rx), "<device>" (drop) or
// "<device>[<register>]=<value>" (reg, set).
bool text_matches(const TraceMatch& match, const TraceRecord& record) {
  const std::string text = *record.text;
  std::string_view rest = text;
  if (match.device) {
    if (!rest.starts_with(*match.device)) return false;
    rest.remove_prefix(match.device->size());
    if (!rest.empty() && rest[0] != ' ' && rest[0] != '[') return false;
  }
  if (match.reg) {
    const size_t open = text.rfind('[');
    if (open == std::string::npos || !std::string_view(text).substr(open).starts_with("[" + std::to_string(*match.reg) + "]=")) {
      return false;
    }
  }
  if (match.contains.empty()) return true;
  const bool frame = record.label == "tx" || record.label == "rx";
  if (frame) return hex_contains(std::string_view(text).substr(text.rfind(' ') + 1), match.contains);
  return text.find(std::string(match.contains.begin(), match.contains.end())) != std::string::npos;
}

}  // namespace

bool TraceMatch::matches(const TraceRecord& record) const {
  if (machine && *machine != record.machine) return false;
  if (label && *label != record.label) return false;
  if (value && *value != record.value) return false;
  const bool looks_at_text = device || reg || !contains.empty();
  return !looks_at_text || (record.text && text_matches(*this, record));
}

// ── A session and its thread ──────────────────────────────────────────

// Owned by the session's thread.
struct Session::State {
  std::unique_ptr<SessionEngine> engine;
  std::vector<std::promise<SessionStatus>> waiters = {};  // stopped() callers, until the run stops
};

Session::Session(Scenario scenario, PlantFactories plants, bool debuggable)
    : Session(std::make_shared<const SessionSetup>(SessionSetup{std::move(scenario), std::move(plants), debuggable}), {}) {}

Session::Session(std::shared_ptr<const SessionSetup> setup, EngineMaker make_engine) : setup_(std::move(setup)) {
  if (!make_engine) make_engine = [this] { return std::make_unique<LocalEngine>(setup_); };
  std::promise<void> built;
  std::future<void> ready = built.get_future();
  thread_ = std::thread([this, make_engine = std::move(make_engine), built = std::move(built)]() mutable {
    loop(make_engine, std::move(built));
  });
  try {
    ready.get();
  } catch (...) {
    thread_.join();
    throw;
  }
}

Session::~Session() { close(); }

void Session::close() {
  {
    std::lock_guard lock(mutex_);
    closing_ = true;
  }
  commands_ready_.notify_all();
  trace_grew_.notify_all();
  std::lock_guard join_lock(join_mutex_);
  if (thread_.joinable()) thread_.join();
}

const std::string& Session::name() const { return setup_->scenario.name; }
const Scenario& Session::scenario() const { return setup_->scenario; }

// ── Commands ──────────────────────────────────────────────────────────

template <class F>
auto Session::call(F f) -> decltype(f(std::declval<State&>())) {
  using Result = decltype(f(std::declval<State&>()));
  std::packaged_task<Result(State&)> task(std::move(f));
  std::future<Result> result = task.get_future();
  {
    std::lock_guard lock(mutex_);
    if (closing_) throw std::runtime_error("session is closing");
    commands_.push_back([&task](State& state) { task(state); });
  }
  commands_ready_.notify_one();
  return result.get();
}

SessionStatus Session::run(const RunGoal& goal) {
  return call([&](State& s) {
    s.engine->start(goal);
    return s.engine->status();
  });
}

SessionStatus Session::run(Time until, bool realtime, std::optional<TraceMatch> stop_on) {
  RunGoal goal{.until = until, .realtime = realtime};
  if (stop_on) goal.stop_on.push_back(std::move(*stop_on));
  return run(goal);
}

SessionStatus Session::run_to(uint32_t machine, const std::string& symbol, Time until) {
  return run({.until = until, .stop_at = SymbolStop{machine, symbol}});
}

std::future<SessionStatus> Session::stopped() {
  return call([&](State& s) {
    std::promise<SessionStatus> promise;
    std::future<SessionStatus> result = promise.get_future();
    const SessionStatus status = s.engine->status();
    if (status.running) {
      s.waiters.push_back(std::move(promise));
    } else {
      promise.set_value(status);
    }
    return result;
  });
}

SessionStatus Session::pause() {
  return call([&](State& s) {
    s.engine->pause();
    return s.engine->status();
  });
}

SessionStatus Session::input(Input input) {
  return call([&](State& s) {
    s.engine->input(std::move(input));
    return s.engine->status();
  });
}

Frame Session::read_variable(uint32_t machine, const std::string& name, uint64_t offset, size_t size) {
  return call([&](State& s) { return s.engine->read_variable(machine, name, offset, size); });
}

FoundVariable Session::find_variable(uint32_t machine, const std::string& expression) {
  return call([&](State& s) { return s.engine->find_variable(machine, expression); });
}

std::vector<CpuRegister> Session::read_registers(uint32_t machine) {
  return call([&](State& s) { return s.engine->read_registers(machine); });
}

std::optional<target::TargetCpu::Call> Session::read_call(uint32_t machine) {
  return call([&](State& s) { return s.engine->read_call(machine); });
}

void Session::start_profile(ProfileSpec profile) {
  call([&](State& s) { s.engine->start_profile(profile); });
}

void Session::stop_profile() {
  call([](State& s) { s.engine->stop_profile(); });
}

SessionStatus Session::status() {
  return call([&](State& s) { return s.engine->status(); });
}

Snapshot Session::inspect() {
  return call([&](State& s) { return s.engine->inspect(); });
}

void Session::check_can_go_back(const char* what) const {
  if (setup_->scenario.bridges.empty()) return;
  throw std::invalid_argument(std::string("a session with host bridges cannot ") + what +
                              ": host traffic is not recorded");
}

void Session::save_state(const std::filesystem::path& file) {
  write_state(file, call([](State& s) { return s.engine->saved_state(); }));
}

SessionStatus Session::seek(Time time) {
  check_can_go_back("seek");
  return call([&](State& s) {
    s.engine->seek(time);
    publish(s);  // before the caller hears of it, and looks
    return s.engine->status();
  });
}

uint64_t Session::save_point() {
  check_can_go_back("be saved");
  return call([&](State& s) { return s.engine->save_point(); });
}

SessionStatus Session::restore_point(uint64_t point) {
  return call([&](State& s) {
    s.engine->restore_point(point);
    publish(s);
    return s.engine->status();
  });
}

std::unique_ptr<Session> Session::clone() {
  check_can_go_back("be cloned");
  EngineMaker make_copy = call([](State& s) { return s.engine->clone(); });
  return std::make_unique<Session>(setup_, std::move(make_copy));
}

// ── The trace, for others ─────────────────────────────────────────────

std::optional<std::vector<TraceRecord>> Session::wait_trace(TraceCursor& cursor, std::chrono::milliseconds timeout) {
  std::unique_lock lock(mutex_);
  if (!cursor.rewinds) cursor.rewinds = rewinds_;
  trace_grew_.wait_for(lock, timeout, [&] {
    return closing_ || rewinds_ != *cursor.rewinds || published_.size() > cursor.next;
  });
  if (closing_ || rewinds_ != *cursor.rewinds) return std::nullopt;
  std::vector<TraceRecord> records(published_.begin() + std::min(cursor.next, published_.size()), published_.end());
  cursor.next = std::max(cursor.next, published_.size());
  return records;
}

Session::TracePart Session::read_trace(size_t from, size_t most) {
  std::lock_guard lock(mutex_);
  if (closing_) throw std::runtime_error("session is closing");
  const auto begin = published_.begin() + static_cast<std::ptrdiff_t>(std::min(from, published_.size()));
  const auto end = begin + static_cast<std::ptrdiff_t>(std::min<size_t>(most, static_cast<size_t>(published_.end() - begin)));
  return {.records = {begin, end}, .length = published_.size(), .rewinds = rewinds_};
}

void Session::publish(State& state) {
  std::vector<TraceRecord> records;
  const bool rewound = state.engine->take_trace(records);
  if (!rewound && records.empty()) return;
  {
    std::lock_guard lock(mutex_);
    if (rewound) {
      published_.clear();
      ++rewinds_;
    }
    std::ranges::move(records, std::back_inserter(published_));
  }
  trace_grew_.notify_all();
}

// ── The session's thread ──────────────────────────────────────────────

void Session::loop(const EngineMaker& make_engine, std::promise<void> built) {
  State state;
  try {
    state.engine = make_engine();
    publish(state);  // a clone's
  } catch (...) {
    built.set_exception(std::current_exception());
    return;
  }
  built.set_value();

  std::chrono::nanoseconds wait{0};  // a real-time session waiting for the wall clock
  bool running = false;
  for (;;) {
    std::vector<Command> commands;
    bool closing;
    {
      std::unique_lock lock(mutex_);
      const auto ready = [&] {
        return closing_ || !commands_.empty() || (running && wait == std::chrono::nanoseconds::zero());
      };
      if (wait > std::chrono::nanoseconds::zero()) {
        // Once, and in whole milliseconds: Windows returns at once from a
        // shorter wait.  run_slice() looks at the clock again.
        if (!ready()) commands_ready_.wait_for(lock, std::chrono::ceil<std::chrono::milliseconds>(wait));
      } else {
        commands_ready_.wait(lock, ready);
      }
      commands.swap(commands_);
      closing = closing_;
    }
    for (Command& command : commands) {
      command(state);  // answers callers even when closing
      // A run can stop and start again in one batch (pause, then run):
      // stopped() callers see it stop.
      answer_waiters(state);
    }
    if (closing) {
      for (std::promise<SessionStatus>& waiter : state.waiters) {
        waiter.set_exception(std::make_exception_ptr(std::runtime_error("session is closing")));
      }
      return;
    }

    wait = std::chrono::nanoseconds::zero();
    if (!commands.empty()) running = state.engine->status().running;
    if (running) {
      wait = state.engine->run_slice();
      running = state.engine->status().running;
    }
    publish(state);
    answer_waiters(state);
  }
}

void Session::answer_waiters(State& state) {
  if (state.waiters.empty()) return;
  const SessionStatus status = state.engine->status();
  if (status.running) return;
  publish(state);  // stopped() promises the trace by then
  for (std::promise<SessionStatus>& waiter : state.waiters) waiter.set_value(status);
  state.waiters.clear();
}

}  // namespace costar
