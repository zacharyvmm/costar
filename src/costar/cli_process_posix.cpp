#include "costar/cli_process.hpp"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

#include <fcntl.h>
#include <poll.h>
#include <sys/wait.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/prctl.h>
#include <sys/resource.h>
#endif

#if defined(__SANITIZE_ADDRESS__)
#define COSTAR_ASAN 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define COSTAR_ASAN 1
#endif
#endif
#ifdef COSTAR_ASAN
#include <sanitizer/common_interface_defs.h>
#endif

namespace costar::cli {

namespace {

[[noreturn]] void fail(const char* what) { throw std::system_error(errno, std::generic_category(), what); }

// A pipe that programs started from this process don't inherit.
struct Ends {
  int read = -1, write = -1;
};

Ends open_pipe() {
  int fds[2];
  if (pipe(fds) != 0) fail("cannot make a pipe");
  for (const int fd : fds) fcntl(fd, F_SETFD, FD_CLOEXEC);
  return {fds[0], fds[1]};
}

void write_all(int fd, std::string_view text) {
  while (!text.empty()) {
    const ssize_t n = write(fd, text.data(), text.size());
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) return;  // the parent is gone
    text.remove_prefix(static_cast<size_t>(n));
  }
}

// Read what there is, without waiting for more than one read's worth.
// Closes the pipe at its end.
void read_some(int& fd, std::string& text) {
  char buffer[64 * 1024];
  const ssize_t n = read(fd, buffer, sizeof(buffer));
  if (n < 0 && errno == EINTR) return;
  if (n > 0) {
    text.append(buffer, static_cast<size_t>(n));
    return;
  }
  close(fd);
  fd = -1;
}

// Everything already in the pipe.  A process the firmware started may still
// hold its other end, so its end may never come.
void drain(int& fd, std::string& text) {
  while (fd >= 0) {
    pollfd ready{fd, POLLIN, 0};
    if (poll(&ready, 1, 0) <= 0) break;
    read_some(fd, text);
  }
  if (fd >= 0) close(fd);
  fd = -1;
}

std::string crashed_with(int signal) {
  static constexpr struct {
    int number;
    const char* name;
  } kNames[] = {{SIGSEGV, "SIGSEGV"}, {SIGABRT, "SIGABRT"}, {SIGBUS, "SIGBUS"}, {SIGFPE, "SIGFPE"},
                {SIGILL, "SIGILL"},   {SIGTRAP, "SIGTRAP"}, {SIGSYS, "SIGSYS"}, {SIGKILL, "SIGKILL"},
                {SIGTERM, "SIGTERM"}, {SIGINT, "SIGINT"},   {SIGHUP, "SIGHUP"}, {SIGPIPE, "SIGPIPE"},
                {SIGALRM, "SIGALRM"}, {SIGXCPU, "SIGXCPU"}, {SIGXFSZ, "SIGXFSZ"}};
  const auto* found = std::ranges::find(kNames, signal, [](const auto& entry) { return entry.number; });
  const std::string name = found == std::end(kNames) ? "signal " + std::to_string(signal) : found->name;
  return "crashed with " + name + " (" + strsignal(signal) + ")";
}

using Clock = std::chrono::steady_clock;

struct Pipe {
  int fd = -1;  // the end this process reads; -1 once everything is read
  std::string text = {};
};

[[noreturn]] void run_child(const ProcessPool::Work& work, int report, int out, int err) {
  dup2(out, STDOUT_FILENO);
  dup2(err, STDERR_FILENO);
  close(out);
  close(err);
  int status = 0;
  try {
    work([report](std::string_view text) { write_all(report, text); });
  } catch (const std::exception& error) {
    std::cerr << "costar: " << error.what() << '\n';
    status = 1;
  }
  // The ordinary way out: coverage counts are written, leaks are found.
  std::exit(status);
}

}  // namespace

struct ProcessPool::Child {
  size_t id;
  int pid;
  Pipe report, out, err;
  Clock::time_point started;
  std::optional<Clock::time_point> deadline;
  bool overdue = false;  // killed at its deadline

  WorkResult finish(int status);
};

ProcessPool::ProcessPool(bool isolated) : isolated_(isolated) {}

ProcessPool::~ProcessPool() {
  for (const std::unique_ptr<Child>& child : running_) {
    kill(child->pid, SIGKILL);
    child->finish(0);
    waitpid(child->pid, nullptr, 0);
  }
}

std::optional<size_t> ProcessPool::given_work() { return std::nullopt; }  // fork()ed ones have theirs
void ProcessPool::do_given_work(const Work&) { throw std::logic_error("this process was given no work"); }

void ProcessPool::start(size_t id, std::optional<std::chrono::milliseconds> limit, const Work& work) {
  const Clock::time_point started = Clock::now();
  if (!isolated_) {
    WorkResult result{.id = id};
    work([&result](std::string_view text) { result.report += text; });
    result.seconds = std::chrono::duration<double>(Clock::now() - started).count();
    finished_.push_back(std::move(result));
    return;
  }
  // What is buffered must come out once, before what the child writes.
  std::cout.flush();
  std::cerr.flush();
  std::fflush(nullptr);
  const int parent = getpid();
  Ends report, out, err;
  int pid = -1;
  try {
    for (Ends* ends : {&report, &out, &err}) *ends = open_pipe();
    pid = fork();
    if (pid < 0) fail("cannot start a process");
  } catch (...) {
    for (const Ends& ends : {report, out, err}) {
      if (ends.read >= 0) close(ends.read), close(ends.write);
    }
    throw;
  }
  if (pid == 0) {
#ifdef __linux__
    prctl(PR_SET_PDEATHSIG, SIGKILL);  // however costar ends, its children end with it
    if (getppid() != parent) std::_Exit(1);
#else
    static_cast<void>(parent);
#endif
    for (const Ends& ends : {report, out, err}) close(ends.read);
    for (const std::unique_ptr<Child>& other : running_) {
      for (const int fd : {other->report.fd, other->out.fd, other->err.fd}) {
        if (fd >= 0) close(fd);
      }
    }
    running_.clear();
    run_child(work, report.write, out.write, err.write);
  }
  for (const Ends& ends : {report, out, err}) close(ends.write);
  auto child = std::make_unique<Child>(Child{.id = id, .pid = pid, .report = {report.read}, .out = {out.read},
                                             .err = {err.read}, .started = started, .deadline = {}});
  if (limit) child->deadline = started + *limit;
  running_.push_back(std::move(child));
}

WorkResult ProcessPool::wait() {
  for (;;) {
    if (!finished_.empty()) {
      WorkResult result = std::move(finished_.front());
      finished_.erase(finished_.begin());
      return result;
    }
    if (running_.empty()) throw std::logic_error("no work to wait for");

    std::vector<pollfd> fds;
    std::vector<Pipe*> pipes;
    bool ending = false;  // a child has closed its pipes, and is about to be gone
    for (const std::unique_ptr<Child>& child : running_) {
      ending = ending || (child->report.fd < 0 && child->out.fd < 0 && child->err.fd < 0);
      for (Pipe* pipe : {&child->report, &child->out, &child->err}) {
        if (pipe->fd < 0) continue;
        fds.push_back({pipe->fd, POLLIN, 0});
        pipes.push_back(pipe);
      }
    }
    // A child's end closes its pipes, which wakes this at once.  The time
    // limit is for deadlines, and for children whose pipes stay open: a
    // process that the firmware started may hold them.
    poll(fds.data(), static_cast<nfds_t>(fds.size()), ending ? 1 : 100);
    for (size_t i = 0; i < fds.size(); ++i) {
      if (fds[i].revents != 0) read_some(pipes[i]->fd, pipes[i]->text);
    }
    for (size_t i = 0; i < running_.size();) {
      Child& child = *running_[i];
      if (child.deadline && !child.overdue && Clock::now() >= *child.deadline) {
        child.overdue = true;
        kill(child.pid, SIGKILL);
      }
      int status = 0;
      if (waitpid(child.pid, &status, WNOHANG) != child.pid) {
        ++i;
        continue;
      }
      finished_.push_back(child.finish(status));
      running_.erase(running_.begin() + static_cast<std::ptrdiff_t>(i));
    }
  }
}

WorkResult ProcessPool::Child::finish(int status) {
  for (Pipe* pipe : {&report, &out, &err}) drain(pipe->fd, pipe->text);
  WorkResult result{.id = id,
                    .report = std::move(report.text),
                    .out = std::move(out.text),
                    .err = std::move(err.text),
                    .ended = {},
                    .seconds = std::chrono::duration<double>(Clock::now() - started).count()};
  if (overdue) {
    result.ended = "hung, and was killed";
    result.killed = true;
  } else if (WIFSIGNALED(status)) {
    result.ended = crashed_with(WTERMSIG(status));
    result.killed = WTERMSIG(status) == SIGKILL;
  } else if (WEXITSTATUS(status) != 0) {
    result.ended = "its process exited with status " + std::to_string(WEXITSTATUS(status));
  }
  return result;
}

// ── Crashes ───────────────────────────────────────────────────────────

// A signal handler can do next to nothing: it wakes the thread that saves,
// through a pipe, and waits for its answer.
struct CrashGuard::State {
#ifdef COSTAR_ASAN
  // AddressSanitizer reports the others itself, then calls back.
  static constexpr int kSignals[] = {SIGABRT, SIGTRAP, SIGSYS};
#else
  static constexpr int kSignals[] = {SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT, SIGTRAP, SIGSYS};
#endif
  static constexpr int kGraceMs = 2000;
  static inline State* active = nullptr;  // process-wide, as signal handlers are

  std::function<void(const std::string&)> save;
  volatile sig_atomic_t signal = 0;  // 0: a sanitizer ends the process
  Ends crashed = open_pipe();
  Ends saved = open_pipe();
  // Firmware may have run out of stack.
  std::vector<char> stack = std::vector<char>(64 * 1024);
  stack_t outer_stack{};
  struct sigaction outer[std::size(kSignals)]{};
  std::thread saver;

  static void save_now() {
    if (active == nullptr) return;
    const int error = errno;
    if (write(active->crashed.write, "x", 1) == 1) {
      pollfd answer{active->saved.read, POLLIN, 0};
      while (poll(&answer, 1, kGraceMs) < 0 && errno == EINTR) {
      }
    }
    errno = error;
  }
  static void on_signal(int signal) {
    if (active != nullptr) active->signal = signal;
    save_now();
#ifdef __linux__
    // Without core files, a system's crash reporter (Ubuntu's apport) would
    // still get this one, and take a second or more over it.
    rlimit core{};
    if (getrlimit(RLIMIT_CORE, &core) == 0 && core.rlim_cur == 0) prctl(PR_SET_DUMPABLE, 0);
#endif
    std::signal(signal, SIG_DFL);
    std::raise(signal);
  }
};

CrashGuard::CrashGuard(std::function<void(const std::string&)> save) : state_(std::make_unique<State>()) {
  State& state = *state_;
  state.save = std::move(save);
  state.saver = std::thread([&state] {
    char why = 0;
    while (read(state.crashed.read, &why, 1) < 0 && errno == EINTR) {
    }
    if (why != 'x') return;  // no crash: the guard is ending
    state.save(state.signal != 0 ? crashed_with(state.signal) : "crashed: see the sanitizer's report");
    write_all(state.saved.write, "x");
  });
  State::active = &state;
#ifdef COSTAR_ASAN
  __sanitizer_set_death_callback(State::save_now);  // it has a signal stack already
#else
  stack_t stack{};  // systems order its fields differently
  stack.ss_sp = state.stack.data();
  stack.ss_size = state.stack.size();
  sigaltstack(&stack, &state.outer_stack);
#endif
  struct sigaction action{};
  action.sa_handler = State::on_signal;
  action.sa_flags = SA_ONSTACK | SA_NODEFER;
  sigemptyset(&action.sa_mask);
  for (size_t i = 0; i < std::size(State::kSignals); ++i) sigaction(State::kSignals[i], &action, &state.outer[i]);
}

CrashGuard::~CrashGuard() {
  State& state = *state_;
  State::active = nullptr;
  for (size_t i = 0; i < std::size(State::kSignals); ++i) sigaction(State::kSignals[i], &state.outer[i], nullptr);
#ifndef COSTAR_ASAN
  sigaltstack(&state.outer_stack, nullptr);
#endif
  write_all(state.crashed.write, "-");
  state.saver.join();
  for (const int fd : {state.crashed.read, state.crashed.write, state.saved.read, state.saved.write}) close(fd);
}

}  // namespace costar::cli
