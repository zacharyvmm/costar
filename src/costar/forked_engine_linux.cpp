#include "costar/forked_engine.hpp"

#include <fcntl.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <iterator>
#include <optional>
#include <span>
#include <stdexcept>
#include <system_error>
#include <type_traits>
#include <utility>

#include "costar/saved_state.hpp"
#include "costar/target/state_io.hpp"

namespace costar {

namespace {

using Bytes = std::vector<uint8_t>;
using target::StateIo;

// ── Sockets ───────────────────────────────────────────────────────────

// Closed when it goes.
class Socket {
 public:
  Socket() = default;
  explicit Socket(int fd) : fd_(fd) {}
  Socket(Socket&& other) noexcept : fd_(std::exchange(other.fd_, -1)) {}
  Socket& operator=(Socket&& other) noexcept {
    std::swap(fd_, other.fd_);
    return *this;
  }
  ~Socket() { close(); }

  int fd() const { return fd_; }
  int release() { return std::exchange(fd_, -1); }
  void close() {
    if (fd_ >= 0) ::close(std::exchange(fd_, -1));
  }

 private:
  int fd_ = -1;
};

struct Gone : std::runtime_error {
  Gone() : std::runtime_error("the session's process ended (did its firmware crash?)") {}
};

std::pair<Socket, Socket> socket_pair() {
  int ends[2];
  if (::socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, ends) != 0) {
    throw std::system_error(errno, std::generic_category(), "socketpair");
  }
  return {Socket(ends[0]), Socket(ends[1])};
}

void write_all(int fd, std::span<const uint8_t> bytes) {
  while (!bytes.empty()) {
    const ssize_t sent = ::send(fd, bytes.data(), bytes.size(), MSG_NOSIGNAL);
    if (sent < 0 && errno == EINTR) continue;
    if (sent <= 0) throw Gone();
    bytes = bytes.subspan(static_cast<size_t>(sent));
  }
}

void read_all(int fd, std::span<uint8_t> bytes) {
  while (!bytes.empty()) {
    const ssize_t got = ::recv(fd, bytes.data(), bytes.size(), 0);
    if (got < 0 && errno == EINTR) continue;
    if (got <= 0) throw Gone();
    bytes = bytes.subspan(static_cast<size_t>(got));
  }
}

void send_message(int fd, const Bytes& message) {
  const uint64_t size = message.size();
  Bytes whole(sizeof size);
  std::memcpy(whole.data(), &size, sizeof size);
  whole.insert(whole.end(), message.begin(), message.end());
  write_all(fd, whole);
}

Bytes receive_message(int fd) {
  uint64_t size = 0;
  read_all(fd, {reinterpret_cast<uint8_t*>(&size), sizeof size});
  Bytes message(size);
  read_all(fd, message);
  return message;
}

// One byte with a descriptor, which the other side gets a copy of.
void send_socket(int over, int fd) {
  uint8_t byte = 0;
  iovec data{&byte, 1};
  alignas(cmsghdr) std::array<char, CMSG_SPACE(sizeof(int))> control{};
  msghdr message{};
  message.msg_iov = &data;
  message.msg_iovlen = 1;
  message.msg_control = control.data();
  message.msg_controllen = control.size();
  cmsghdr* header = CMSG_FIRSTHDR(&message);
  header->cmsg_level = SOL_SOCKET;
  header->cmsg_type = SCM_RIGHTS;
  header->cmsg_len = CMSG_LEN(sizeof(int));
  std::memcpy(CMSG_DATA(header), &fd, sizeof fd);
  while (::sendmsg(over, &message, MSG_NOSIGNAL) != 1) {
    if (errno != EINTR) throw Gone();
  }
}

Socket receive_socket(int over) {
  uint8_t byte = 0;
  iovec data{&byte, 1};
  alignas(cmsghdr) std::array<char, CMSG_SPACE(sizeof(int))> control{};
  msghdr message{};
  message.msg_iov = &data;
  message.msg_iovlen = 1;
  message.msg_control = control.data();
  message.msg_controllen = control.size();
  ssize_t got;
  do {
    got = ::recvmsg(over, &message, MSG_CMSG_CLOEXEC);
  } while (got < 0 && errno == EINTR);
  const cmsghdr* header = got == 1 ? CMSG_FIRSTHDR(&message) : nullptr;
  if (header == nullptr || header->cmsg_type != SCM_RIGHTS) throw Gone();
  int fd = -1;
  std::memcpy(&fd, CMSG_DATA(header), sizeof fd);
  return Socket(fd);
}

// ── What goes over them ───────────────────────────────────────────────

// StateIo knows numbers, strings and lists of them: here is the rest.
template <class T>
  requires std::is_trivially_copyable_v<T>
void travel(StateIo& io, T& value) {
  io(value);
}
void travel(StateIo& io, std::string& text) { io(text); }
void travel(StateIo& io, Bytes& bytes) { io(bytes); }
template <class T>
  requires(!std::is_trivially_copyable_v<T>)
void travel(StateIo& io, std::optional<T>& item);
template <class A, class B>
void travel(StateIo& io, std::pair<A, B>& both);
template <class T>
  requires(!std::is_same_v<T, uint8_t>)
void travel(StateIo& io, std::vector<T>& items);

void travel(StateIo& io, SessionStatus& s) {
  io(s.now, s.running, s.realtime, s.run_until, s.trace_length, s.error, s.at_symbol, s.symbol_hits, s.inputs);
}
void travel(StateIo& io, TraceRecord& r) {
  io(r.at, r.machine, r.label, r.value);
  r.text.state(io);
}
void travel(StateIo& io, TraceMatch& m) {
  io(m.machine);
  travel(io, m.label);
  io(m.value);
  travel(io, m.device);
  io(m.reg, m.contains);
}
void travel(StateIo& io, SymbolStop& s) { io(s.machine, s.symbol, s.hits); }
void travel(StateIo& io, RunGoal& g) {
  io(g.until, g.realtime);
  travel(io, g.stop_on);
  travel(io, g.stop_at);
}
void travel(StateIo& io, Input& i) {
  i.state(io);
}
void travel(StateIo& io, std::optional<target::TargetCpu::Call>& call) {
  bool present = call.has_value();
  io(present);
  if (!present) return;
  if (!call) call.emplace();
  uint64_t count = call->arguments.size();
  io(call->function, count);
  call->arguments.resize(count);
  for (auto& [name, value] : call->arguments) io(name, value);
}
void travel(StateIo& io, CpuRegister& r) { io(r.name, r.bits, r.value); }
void travel(StateIo& io, FlatType::Field& f) { io(f.name, f.offset, f.type, f.bit_offset, f.bit_size); }
void travel(StateIo& io, FlatType& t) {
  io(t.kind, t.name, t.size, t.is_signed, t.element, t.count);
  travel(io, t.fields);
  travel(io, t.values);
}
void travel(StateIo& io, FoundVariable& v) {
  io(v.name, v.offset, v.address, v.size, v.bit_offset, v.bit_size);
  travel(io, v.types);
}
void travel(StateIo& io, ThreadStack& t) { io(t.name, t.declared, t.limit, t.used); }
void travel(StateIo& io, DeviceSnapshot& d) { io(d.name, d.kind, d.irq, d.queued_frames, d.registers, d.memory, d.pins, d.first_pin_register); }
void travel(StateIo& io, MachineSnapshot& m) {
  io(m.id, m.name, m.firmware, m.cpu_state);
  travel(io, m.devices);
  travel(io, m.threads);
  travel(io, m.failure);
}
void travel(StateIo& io, Snapshot& s) {
  io(s.now);
  travel(io, s.machines);
}
void travel(StateIo& io, LocalEngine::RecordedInput& r) {
  travel(io, r.input);
  io(r.submitted_at, r.id, r.dropped);
}
void travel(StateIo& io, LocalEngine::Target& t) { io(t.time, t.position, t.at_symbol); }
void travel(StateIo& io, LocalEngine::Past::Point& p) {
  travel(io, p.inputs);
  travel(io, p.target);
}
void travel(StateIo& io, LocalEngine::Past& p) {
  travel(io, p.inputs);
  travel(io, p.points);
  io(p.next_input);
}

template <class T>
  requires(!std::is_trivially_copyable_v<T>)
void travel(StateIo& io, std::optional<T>& item) {
  bool present = item.has_value();
  io(present);
  if (io.restoring()) item = present ? std::optional<T>(T{}) : std::nullopt;
  if (item) travel(io, *item);
}
template <class A, class B>
void travel(StateIo& io, std::pair<A, B>& both) {
  travel(io, both.first);
  travel(io, both.second);
}
template <class T>
  requires(!std::is_same_v<T, uint8_t>)
void travel(StateIo& io, std::vector<T>& items) {
  const size_t count = io.count(items.size());
  if (io.restoring()) items.resize(count);
  for (T& item : items) travel(io, item);
}

template <class... T>
Bytes packed(T... values) {
  StateIo io;
  (travel(io, values), ...);
  return io.take();
}
template <class T>
T unpacked(StateIo& io) {
  T value{};
  travel(io, value);
  return value;
}

// What a request asks for.
enum class Call : uint8_t {
  Start, Pause, RunSlice, Input, ReadVariable, FindVariable, ReadRegisters, ReadCall, Inspect, Seek, SavePoint, RestorePoint, Clone
};

// How a call went, before its result.
enum class Outcome : uint8_t { Done, InvalidArgument, Failed };

Outcome outcome_of(const std::exception& error) {
  const bool asked_wrongly = dynamic_cast<const std::invalid_argument*>(&error) != nullptr ||
                             dynamic_cast<const std::out_of_range*>(&error) != nullptr;
  return asked_wrongly ? Outcome::InvalidArgument : Outcome::Failed;
}

// ── A session's process ───────────────────────────────────────────────

using Clock = std::chrono::steady_clock;

// Keyframes: this much computing apart at first, and twice as much each time
// there are more than this.  To split a process costs some 0.1 ms, and more for
// the pages that are written after it, so this loses little; and what is replayed
// to go back takes about as long.  Which points are kept depends on how fast this
// computer is, then, but no result does.
constexpr Clock::duration kSpacing = std::chrono::milliseconds(10);
constexpr size_t kMostKept = 16;

// How long a slice may take: longer than an engine's own, so that little time
// goes into telling the server.
constexpr std::chrono::milliseconds kSlice{2};

// Runs one session's world, for a ForkedEngine at the other end of `server`.
class Worker {
 public:
  Worker(Socket server, std::unique_ptr<LocalEngine> engine) : server_(std::move(server)), engine_(std::move(engine)) {}

  // Answer until the session ends, beginning with a call that asked for nothing.
  [[noreturn]] void serve() {
    try {
      reply(packed(Outcome::Done));
      for (;;) answer(receive_message(server_.fd()));
    } catch (const Gone&) {
    }
    finish();
  }

 private:
  // The world as it was at some point, in a process that waits.
  struct Kept {
    Position position;
    size_t inputs;   // submitted by then
    Socket control;  // takes a socket to talk to it
  };

  // The world ends as it does in a server without other processes: images are
  // unloaded, which writes their coverage data.
  [[noreturn]] void finish() {
    kept_.clear();
    engine_.reset();
    ::_exit(0);
  }

  // Every answer begins with the status and the new trace, which the server
  // needs each time.
  void reply(const Bytes& result) {
    std::vector<TraceRecord> records;
    const bool rewound = engine_->take_trace(records);
    Bytes message = packed(engine_->status(), rewound, std::move(records));
    message.insert(message.end(), result.begin(), result.end());
    send_message(server_.fd(), message);
  }

  void answer(const Bytes& request) {
    StateIo in(request);
    Bytes result;
    Socket clone;
    try {
      const auto call = unpacked<Call>(in);
      if (call == Call::Clone) clone = split_off();
      result = call == Call::Clone ? packed(Outcome::Done) : handle(call, in);
    } catch (const Gone&) {
      throw;
    } catch (const std::exception& error) {
      result = packed(outcome_of(error), std::string(error.what()));
    }
    reply(result);
    if (clone.fd() >= 0) send_socket(server_.fd(), clone.fd());
  }

  Bytes handle(Call call, StateIo& in) {
    constexpr Outcome kDone = Outcome::Done;
    switch (call) {
      case Call::Start: engine_->start(unpacked<RunGoal>(in)); return packed(kDone);
      case Call::Pause: engine_->pause(); return packed(kDone);
      case Call::RunSlice: return packed(kDone, run_slice().count());
      case Call::Input: engine_->input(unpacked<Input>(in)); return packed(kDone);
      case Call::ReadVariable: {
        const auto machine = unpacked<uint32_t>(in);
        const auto name = unpacked<std::string>(in);
        const auto offset = unpacked<uint64_t>(in);
        const auto size = unpacked<uint64_t>(in);
        return packed(kDone, engine_->read_variable(machine, name, offset, size));
      }
      case Call::FindVariable: {
        const auto machine = unpacked<uint32_t>(in);
        const auto expression = unpacked<std::string>(in);
        return packed(kDone, engine_->find_variable(machine, expression));
      }
      case Call::ReadRegisters: return packed(kDone, engine_->read_registers(unpacked<uint32_t>(in)));
      case Call::ReadCall: return packed(kDone, engine_->read_call(unpacked<uint32_t>(in)));
      case Call::Inspect: return packed(kDone, engine_->inspect());
      case Call::Seek: {
        const auto time = unpacked<Time>(in);
        go(engine_->past_until(time), engine_->target_at(time));
        return packed(kDone);
      }
      case Call::SavePoint: {
        const uint64_t point = engine_->save_point();
        keep();
        return packed(kDone, point);
      }
      case Call::RestorePoint: {
        LocalEngine::Target target;
        LocalEngine::Past past = engine_->past_of(unpacked<uint64_t>(in), target);
        go(std::move(past), target);
        return packed(kDone);
      }
      case Call::Clone: break;
    }
    throw std::logic_error("a session's process got an unknown request");
  }

  std::chrono::nanoseconds run_slice() {
    const Clock::time_point begin = Clock::now();
    for (;;) {
      const std::chrono::nanoseconds wait = engine_->run_slice();
      const SessionStatus now = engine_->status();
      const Clock::duration took = Clock::now() - begin;
      if (wait.count() == 0 && now.running && took < kSlice) continue;
      computed_ += took;
      if (now.error.empty() && computed_ >= spacing_) keep();
      return wait;
    }
  }

  // ── Splitting ───────────────────────────────────────────────────────

  // Keep the world as it is now, in a process that waits.
  void keep() {
    const Position position = engine_->position();
    const size_t inputs = engine_->input_count();
    computed_ = Clock::duration::zero();
    if (!kept_.empty() && kept_.back().position == position && kept_.back().inputs == inputs) return;
    auto [control, theirs] = socket_pair();
    const pid_t child = ::fork();
    if (child == 0) {
      server_.close();
      kept_.clear();
      control.close();
      wait_at(std::move(theirs));
    }
    if (child < 0) return;  // no room for another process: going back takes longer
    kept_.push_back({position, inputs, std::move(control)});
    if (kept_.size() <= kMostKept) return;
    std::vector<Kept> fewer;
    for (size_t i = 1; i < kept_.size(); i += 2) fewer.push_back(std::move(kept_[i]));
    kept_ = std::move(fewer);
    spacing_ *= 2;
  }

  // Wait to be asked to go on from here.  Another process does, each time, and
  // this one waits on.
  [[noreturn]] void wait_at(Socket control) {
    for (;;) {
      Socket talk;
      try {
        talk = receive_socket(control.fd());
      } catch (const Gone&) {
        ::_exit(0);  // nobody can ask any more
      }
      if (::fork() != 0) continue;  // if there was no room, closing `talk` tells
      control.close();
      take_over(std::move(talk));
    }
  }

  // Go on in the run with `past` to `target`: from the last kept process that is
  // part of it, if there is one.  Then that is the session's, and this one ends.
  void go(LocalEngine::Past past, const LocalEngine::Target& target) {
    const LocalEngine::Past now = engine_->past();
    const auto same = [](const LocalEngine::RecordedInput& a, const LocalEngine::RecordedInput& b) {
      return a.id == b.id && a.dropped == b.dropped;
    };
    // An input that the kept world doesn't have, though it was given before that
    // point: that world went on without it, in another branch of the run.
    const auto missed = [](const Kept& kept, const LocalEngine::RecordedInput& r) {
      return !r.dropped && !kept.position.leads_to(r.submitted_at);
    };
    std::erase_if(kept_, [&](const Kept& kept) {
      const auto inputs = static_cast<std::ptrdiff_t>(kept.inputs);
      return !target.follows(kept.position) || kept.inputs > past.inputs.size() ||
             !std::equal(now.inputs.begin(), now.inputs.begin() + inputs, past.inputs.begin(), same) ||
             std::any_of(past.inputs.begin() + inputs, past.inputs.end(), [&](const auto& r) { return missed(kept, r); });
    });
    if (!kept_.empty() && hand_over(past, target)) finish();
    engine_->go_to(std::move(past), target);
  }

  // False: it couldn't, and this process is still the session's.
  bool hand_over(const LocalEngine::Past& past, const LocalEngine::Target& target) {
    try {
      auto [talk, theirs] = socket_pair();
      send_socket(kept_.back().control.fd(), theirs.fd());
      theirs.close();
      std::vector<std::pair<Position, uint64_t>> kept;
      for (const Kept& each : kept_) kept.emplace_back(each.position, each.inputs);
      send_message(talk.fd(), packed(past, target, spacing_.count(), std::move(kept)));
      send_socket(talk.fd(), server_.fd());
      for (const Kept& each : kept_) send_socket(talk.fd(), each.control.fd());
      const Bytes answer = receive_message(talk.fd());
      StateIo in(answer);
      return unpacked<Outcome>(in) == Outcome::Done;
    } catch (const Gone&) {
      return false;
    }
  }

  // The other side of it, in a copy of the kept process.
  [[noreturn]] void take_over(Socket talk) {
    try {
      const Bytes message = receive_message(talk.fd());
      StateIo in(message);
      auto past = unpacked<LocalEngine::Past>(in);
      const auto target = unpacked<LocalEngine::Target>(in);
      spacing_ = Clock::duration(unpacked<Clock::duration::rep>(in));
      computed_ = Clock::duration::zero();
      const auto kept = unpacked<std::vector<std::pair<Position, uint64_t>>>(in);
      server_ = receive_socket(talk.fd());
      for (const auto& [position, inputs] : kept) {
        kept_.push_back({position, static_cast<size_t>(inputs), receive_socket(talk.fd())});
      }
      engine_->go_on(std::move(past), target);
      send_message(talk.fd(), packed(Outcome::Done));
    } catch (const std::exception&) {
      // The other process is still the session's, and finds out what is wrong.
      ::_exit(1);
    }
    talk.close();
    serve();
  }

  // Another session's process, at this very point.  Returns the server's end of
  // its socket.
  Socket split_off() {
    auto [mine, theirs] = socket_pair();
    const pid_t child = ::fork();
    if (child < 0) throw std::system_error(errno, std::generic_category(), "fork");
    if (child > 0) return std::move(mine);
    mine.close();
    server_.close();  // the other session's: it ends when nobody has it open
    server_ = std::move(theirs);
    engine_->branch();
    serve();
  }

  Socket server_;
  std::unique_ptr<LocalEngine> engine_;
  std::vector<Kept> kept_;  // by time
  Clock::duration spacing_ = kSpacing;
  Clock::duration computed_{};  // since the last one, or since it went back
};

// The process that waits: each socket it gets is a new session's.
[[noreturn]] void wait_for_sessions(Socket server, const PlantFactories& plants, const BoardSource& boards) {
  ::setpgid(0, 0);             // with those that it splits into: a group to end
  ::signal(SIGCHLD, SIG_IGN);  // nobody waits for these processes
  ::signal(SIGINT, SIG_IGN);   // Ctrl-C is the server's: it closes its sessions
  for (;;) {
    Socket session;
    try {
      session = receive_socket(server.fd());
    } catch (const Gone&) {
      // Closed sessions have ended by now.  If the server was killed, one whose
      // firmware is in an endless loop never looks at its socket again.
      ::kill(0, SIGKILL);
    }
    if (::fork() != 0) continue;
    server.close();
    try {
      const Bytes message = receive_message(session.fd());
      StateIo in(message);
      const auto toml = unpacked<std::string>(in);
      const auto path = unpacked<std::string>(in);
      const auto dirs = unpacked<std::vector<std::string>>(in);
      std::unique_ptr<LocalEngine> engine;
      try {
        const std::vector<std::filesystem::path> image_dirs(dirs.begin(), dirs.end());
        SessionSetup setup{.scenario = parse_scenario(toml, path, image_dirs, {}, boards), .plants = plants};
        engine = std::make_unique<LocalEngine>(std::make_shared<const SessionSetup>(std::move(setup)));
      } catch (const std::exception& error) {
        send_message(session.fd(), packed(outcome_of(error), std::string(error.what())));
        ::_exit(1);
      }
      send_message(session.fd(), packed(Outcome::Done));
      Worker(std::move(session), std::move(engine)).serve();
    } catch (const Gone&) {
      ::_exit(1);
    }
  }
}

// ── In the server ─────────────────────────────────────────────────────

[[noreturn]] void throw_failure(Outcome outcome, const std::string& why) {
  if (outcome == Outcome::InvalidArgument) throw std::invalid_argument(why);
  throw std::runtime_error(why);
}

class ForkedEngine final : public SessionEngine {
 public:
  explicit ForkedEngine(Socket process) : process_(std::move(process)) { hear(); }

  // Until its process ended, so that what its images write then is written.
  ~ForkedEngine() override {
    ::shutdown(process_.fd(), SHUT_WR);
    uint8_t byte;
    while (::recv(process_.fd(), &byte, 1, 0) > 0 || errno == EINTR) errno = 0;
  }

  SessionStatus status() override { return status_; }
  void start(const RunGoal& goal) override { ask(Call::Start, goal); }
  void pause() override { ask(Call::Pause); }
  std::chrono::nanoseconds run_slice() override {
    try {
      return std::chrono::nanoseconds(result<std::chrono::nanoseconds::rep>(ask(Call::RunSlice)));
    } catch (const std::exception&) {  // status() has the error
      status_.running = false;
      return std::chrono::nanoseconds::zero();
    }
  }
  bool take_trace(std::vector<TraceRecord>& records) override {
    std::ranges::move(records_, std::back_inserter(records));
    records_.clear();
    return std::exchange(rewound_, false);
  }
  void input(costar::Input input) override { ask(Call::Input, std::move(input)); }
  Frame read_variable(uint32_t machine, const std::string& name, uint64_t offset, size_t size) override {
    return result<Frame>(ask(Call::ReadVariable, machine, name, offset, uint64_t{size}));
  }
  SavedState saved_state() override {
    throw std::invalid_argument("no state to save: a machine runs an image built for the host");
  }
  FoundVariable find_variable(uint32_t machine, const std::string& expression) override {
    return result<FoundVariable>(ask(Call::FindVariable, machine, expression));
  }
  std::vector<CpuRegister> read_registers(uint32_t machine) override {
    return result<std::vector<CpuRegister>>(ask(Call::ReadRegisters, machine));
  }
  std::optional<target::TargetCpu::Call> read_call(uint32_t machine) override {
    return result<std::optional<target::TargetCpu::Call>>(ask(Call::ReadCall, machine));
  }
  void start_profile(const ProfileSpec&) override {
    throw std::invalid_argument("no profile: a machine runs an image built for the host");
  }
  void stop_profile() override { throw std::invalid_argument("there is no profile to stop"); }
  Snapshot inspect() override { return result<Snapshot>(ask(Call::Inspect)); }
  void seek(Time time) override { ask(Call::Seek, time); }
  uint64_t save_point() override { return result<uint64_t>(ask(Call::SavePoint)); }
  void restore_point(uint64_t point) override { ask(Call::RestorePoint, point); }
  Maker clone() override {
    ask(Call::Clone);
    return [process = std::make_shared<Socket>(receive_socket(process_.fd()))] {
      return std::make_unique<ForkedEngine>(std::move(*process));
    };
  }

 private:
  // What the process answered, but for its news.
  struct Answer {
    Bytes message;
    StateIo result;  // the rest of it
  };

  template <class... Arguments>
  Answer ask(Call call, Arguments... arguments) {
    try {
      send_message(process_.fd(), packed(call, std::move(arguments)...));
      return hear();
    } catch (const Gone& gone) {
      status_.running = false;
      status_.error = gone.what();
      throw;
    }
  }

  Answer hear() {
    Bytes message = receive_message(process_.fd());
    StateIo in(message);
    status_ = unpacked<SessionStatus>(in);
    if (unpacked<bool>(in)) {
      records_.clear();
      rewound_ = true;
    }
    auto records = unpacked<std::vector<TraceRecord>>(in);
    std::ranges::move(records, std::back_inserter(records_));
    if (const auto outcome = unpacked<Outcome>(in); outcome != Outcome::Done) throw_failure(outcome, unpacked<std::string>(in));
    return {std::move(message), std::move(in)};
  }

  template <class T>
  static T result(Answer answer) {
    return unpacked<T>(answer.result);
  }

  Socket process_;
  SessionStatus status_;
  std::vector<TraceRecord> records_;  // that take_trace() hasn't given yet
  bool rewound_ = false;
};

bool has_one_thread() {
  std::error_code error;
  const std::filesystem::directory_iterator threads("/proc/self/task", error);
  return !error && std::distance(begin(threads), end(threads)) == 1;
}

}  // namespace

std::unique_ptr<ForkServer> ForkServer::start(PlantFactories plants, const BoardSource& boards) {
  if (!has_one_thread()) return nullptr;
  auto [mine, theirs] = socket_pair();
  const pid_t child = ::fork();
  if (child < 0) return nullptr;
  if (child == 0) {
    mine.close();
    wait_for_sessions(std::move(theirs), plants, boards);
  }
  return std::unique_ptr<ForkServer>(new ForkServer(mine.release(), child));
}

ForkServer::~ForkServer() {
  ::close(socket_);
  ::waitpid(process_, nullptr, 0);
}

bool ForkServer::suits(const Scenario& scenario) {
  const auto is_outside = [](const MachineSpec& machine) { return machine.qemu.has_value(); };
  const auto has_no_snapshots = [](const MachineSpec& machine) { return machine.image && !machine.target; };
  return scenario.bridges.empty() && std::ranges::none_of(scenario.machines, is_outside) &&
         std::ranges::any_of(scenario.machines, has_no_snapshots);
}

SessionEngine::Maker ForkServer::engine(Text text) {
  return [this, text = std::move(text)] {
    auto [mine, theirs] = socket_pair();
    send_socket(socket_, theirs.fd());
    theirs.close();
    std::vector<std::string> dirs;
    for (const std::filesystem::path& dir : text.image_dirs) dirs.push_back(dir.string());
    send_message(mine.fd(), packed(text.toml, text.path, std::move(dirs)));
    const Bytes built = receive_message(mine.fd());
    StateIo in(built);
    if (const auto outcome = unpacked<Outcome>(in); outcome != Outcome::Done) throw_failure(outcome, unpacked<std::string>(in));
    return std::make_unique<ForkedEngine>(std::move(mine));
  };
}

}  // namespace costar
