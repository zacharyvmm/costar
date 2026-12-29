#include "costar/cli_process.hpp"

#include <windows.h>

#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

namespace costar::cli {

namespace {

using Clock = std::chrono::steady_clock;

// How a process learns which piece of work it is there for: "<id> <handle to
// write the report to>".
constexpr const wchar_t* kGivenWork = L"COSTAR_GIVEN_WORK";

// The exit status of a process that called abort().
constexpr DWORD kAborted = 0xe0000006;

[[noreturn]] void fail(const char* what) {
  throw std::system_error(static_cast<int>(GetLastError()), std::system_category(), what);
}

class Handle {
 public:
  explicit Handle(HANDLE handle = nullptr) : handle_(handle) {}
  Handle(Handle&& other) noexcept : handle_(std::exchange(other.handle_, nullptr)) {}
  Handle& operator=(Handle&& other) noexcept {
    std::swap(handle_, other.handle_);
    return *this;
  }
  ~Handle() {
    if (handle_ != nullptr) CloseHandle(handle_);
  }
  HANDLE get() const { return handle_; }

 private:
  HANDLE handle_;
};

// A pipe from a process that this one starts.  Its write end is inherited.
struct Pipe {
  Handle read, write;
  std::string text = {};

  Pipe() {
    // Room for what a process writes between two looks at the pipe.
    constexpr DWORD kRoom = 1 << 20;
    SECURITY_ATTRIBUTES inherited{sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
    HANDLE read_end = nullptr, write_end = nullptr;
    if (!CreatePipe(&read_end, &write_end, &inherited, kRoom)) fail("cannot make a pipe");
    read = Handle(read_end);
    write = Handle(write_end);
    SetHandleInformation(read_end, HANDLE_FLAG_INHERIT, 0);
  }

  // Everything already in the pipe.  A process the firmware started may still
  // hold its other end, so its end may never come.
  void drain() {
    DWORD waiting = 0;
    while (PeekNamedPipe(read.get(), nullptr, 0, nullptr, &waiting, nullptr) && waiting > 0) {
      const size_t had = text.size();
      DWORD count = 0;
      text.resize(had + waiting);
      if (!ReadFile(read.get(), text.data() + had, waiting, &count, nullptr)) count = 0;
      text.resize(had + count);
      if (count == 0) return;
    }
  }
};

void write_all(HANDLE pipe, std::string_view text) {
  while (!text.empty()) {
    DWORD count = 0;
    if (!WriteFile(pipe, text.data(), static_cast<DWORD>(std::min<size_t>(text.size(), 1 << 20)), &count, nullptr)) return;
    text.remove_prefix(count);
  }
}

// What a crash is called, from its exception's code, which is also the exit
// status of a process that it ends.  None if the code is no crash's.
std::optional<std::string> crashed_with(DWORD code) {
  static constexpr struct {
    DWORD code;
    const char* what;
  } kCrashes[] = {{EXCEPTION_ACCESS_VIOLATION, "an access violation"},
                  {EXCEPTION_IN_PAGE_ERROR, "a failure to load memory"},
                  {EXCEPTION_DATATYPE_MISALIGNMENT, "a misaligned access"},
                  {EXCEPTION_ILLEGAL_INSTRUCTION, "an illegal instruction"},
                  {EXCEPTION_PRIV_INSTRUCTION, "a privileged instruction"},
                  {EXCEPTION_INT_DIVIDE_BY_ZERO, "a division by zero"},
                  {EXCEPTION_INT_OVERFLOW, "an integer overflow"},
                  {EXCEPTION_FLT_DIVIDE_BY_ZERO, "a floating-point division by zero"},
                  {EXCEPTION_FLT_INVALID_OPERATION, "an invalid floating-point operation"},
                  {EXCEPTION_STACK_OVERFLOW, "a stack overflow"},
                  {EXCEPTION_BREAKPOINT, "a breakpoint"},
                  {0xc0000374 /* STATUS_HEAP_CORRUPTION */, "a corrupted heap"},
                  {0xc0000409 /* STATUS_STACK_BUFFER_OVERRUN */, "a fast fail"},
                  {kAborted, "abort()"}};
  const auto* found = std::ranges::find(kCrashes, code, [](const auto& crash) { return crash.code; });
  if (found == std::end(kCrashes)) return std::nullopt;
  if (code == kAborted) return "crashed with abort()";
  return std::format("crashed with {} (0x{:08x})", found->what, static_cast<uint32_t>(code));
}

struct GivenWork {
  size_t id;
  HANDLE report;
};

std::optional<GivenWork> read_given_work() {
  wchar_t text[64];
  const DWORD length = GetEnvironmentVariableW(kGivenWork, text, static_cast<DWORD>(std::size(text)));
  if (length == 0 || length >= std::size(text)) return std::nullopt;
  wchar_t* end = nullptr;
  const size_t id = std::wcstoull(text, &end, 10);
  const uintptr_t report = std::wcstoull(end, nullptr, 10);
  return GivenWork{id, reinterpret_cast<HANDLE>(report)};
}

std::wstring this_program() {
  std::wstring path(32768, L'\0');  // as long as a path can be
  const DWORD length = GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size()));
  if (length == 0) fail("cannot find this program's file");
  path.resize(length);
  return path;
}

// However this process ends, the ones in this job end with it.
HANDLE children_job() {
  static const Handle job = [] {
    Handle created(CreateJobObjectW(nullptr, nullptr));
    JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
    limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
    SetInformationJobObject(created.get(), JobObjectExtendedLimitInformation, &limits, sizeof(limits));
    return created;
  }();
  return job.get();
}

}  // namespace

struct ProcessPool::Child {
  size_t id;
  Handle process = Handle();
  Pipe report = {}, out = {}, err = {};
  Clock::time_point started = Clock::now();
  std::optional<Clock::time_point> deadline = {};
  bool overdue = false;  // killed at its deadline

  void drain() {
    for (Pipe* pipe : {&report, &out, &err}) pipe->drain();
  }
  WorkResult finish();
};

ProcessPool::ProcessPool(bool isolated) : isolated_(isolated) {}

ProcessPool::~ProcessPool() {
  for (const std::unique_ptr<Child>& child : running_) TerminateProcess(child->process.get(), 1);
}

void ProcessPool::start(size_t id, std::optional<std::chrono::milliseconds> limit, const Work& work) {
  if (!isolated_) {
    const Clock::time_point started = Clock::now();
    WorkResult result{.id = id};
    work([&result](std::string_view text) { result.report += text; });
    result.seconds = std::chrono::duration<double>(Clock::now() - started).count();
    finished_.push_back(std::move(result));
    return;
  }
  auto child = std::make_unique<Child>(Child{.id = id});
  if (limit) child->deadline = child->started + *limit;

  STARTUPINFOW startup{};
  startup.cb = sizeof(startup);
  startup.dwFlags = STARTF_USESTDHANDLES;
  startup.hStdInput = GetStdHandle(STD_INPUT_HANDLE);
  startup.hStdOutput = child->out.write.get();
  startup.hStdError = child->err.write.get();
  const std::wstring given =
      std::to_wstring(id) + L" " + std::to_wstring(reinterpret_cast<uintptr_t>(child->report.write.get()));
  std::wstring command_line = GetCommandLineW();  // CreateProcess() may write to it
  PROCESS_INFORMATION process{};
  SetEnvironmentVariableW(kGivenWork, given.c_str());
  const BOOL created = CreateProcessW(this_program().c_str(), command_line.data(), nullptr, nullptr,
                                      /*bInheritHandles=*/TRUE, CREATE_SUSPENDED, nullptr, nullptr, &startup, &process);
  SetEnvironmentVariableW(kGivenWork, nullptr);
  if (!created) fail("cannot start a process");
  child->process = Handle(process.hProcess);
  const Handle thread(process.hThread);
  AssignProcessToJobObject(children_job(), process.hProcess);
  ResumeThread(thread.get());
  // Only the new process has these now, and the next one won't inherit them.
  for (Pipe* pipe : {&child->report, &child->out, &child->err}) pipe->write = Handle();
  running_.push_back(std::move(child));
}

std::optional<size_t> ProcessPool::given_work() {
  const std::optional<GivenWork> given = read_given_work();
  return given ? std::optional(given->id) : std::nullopt;
}

void ProcessPool::do_given_work(const Work& work) {
  const HANDLE report = read_given_work().value().report;
  SetEnvironmentVariableW(kGivenWork, nullptr);  // not for programs that the firmware starts
  SetHandleInformation(report, HANDLE_FLAG_INHERIT, 0);
  SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);  // no window about a crash: costar reports it
  int status = 0;
  try {
    work([report](std::string_view text) { write_all(report, text); });
  } catch (const std::exception& error) {
    std::cerr << "costar: " << error.what() << '\n';
    status = 1;
  }
  std::exit(status);
}

WorkResult ProcessPool::wait() {
  for (;;) {
    if (!finished_.empty()) {
      WorkResult result = std::move(finished_.front());
      finished_.erase(finished_.begin());
      return result;
    }
    if (running_.empty()) throw std::logic_error("no work to wait for");

    // The end of a process wakes this at once, if it is one of the first 64:
    // Windows waits for no more.  Pipes are looked at every time.
    std::vector<HANDLE> processes;
    for (const std::unique_ptr<Child>& child : running_) {
      if (processes.size() < MAXIMUM_WAIT_OBJECTS) processes.push_back(child->process.get());
    }
    WaitForMultipleObjects(static_cast<DWORD>(processes.size()), processes.data(), /*bWaitAll=*/FALSE, 10);
    for (size_t i = 0; i < running_.size();) {
      Child& child = *running_[i];
      child.drain();
      if (child.deadline && !child.overdue && Clock::now() >= *child.deadline) {
        child.overdue = true;
        TerminateProcess(child.process.get(), 1);
      }
      if (WaitForSingleObject(child.process.get(), 0) != WAIT_OBJECT_0) {
        ++i;
        continue;
      }
      finished_.push_back(child.finish());
      running_.erase(running_.begin() + static_cast<std::ptrdiff_t>(i));
    }
  }
}

WorkResult ProcessPool::Child::finish() {
  drain();
  WorkResult result{.id = id,
                    .report = std::move(report.text),
                    .out = std::move(out.text),
                    .err = std::move(err.text),
                    .ended = {},
                    .seconds = std::chrono::duration<double>(Clock::now() - started).count()};
  DWORD status = 0;
  GetExitCodeProcess(process.get(), &status);
  if (overdue) {
    result.ended = "hung, and was killed";
    result.killed = true;
  } else if (std::optional<std::string> crash = crashed_with(status)) {
    result.ended = std::move(crash);
  } else if (status != 0) {
    result.ended = "its process exited with status " + std::to_string(status);
  }
  return result;
}

// ── Crashes ───────────────────────────────────────────────────────────

// The crashed thread wakes the one that saves, and waits for its answer.
struct CrashGuard::State {
  static constexpr DWORD kGraceMs = 2000;
  static inline std::atomic<State*> active = nullptr;  // process-wide, as exception handlers are

  std::function<void(const std::string&)> save;
  std::atomic<DWORD> code = 0;  // 0: no crash, the guard is ending
  Handle crashed{CreateEventW(nullptr, FALSE, FALSE, nullptr)};
  Handle saved{CreateEventW(nullptr, FALSE, FALSE, nullptr)};
  void* handler = nullptr;
  void (*outer_abort)(int) = SIG_DFL;
  std::thread saver;

  static void save_now(DWORD code) {
    State* const state = active.exchange(nullptr);
    if (state == nullptr) return;
    state->code = code;
    SetEvent(state->crashed.get());
    WaitForSingleObject(state->saved.get(), kGraceMs);
  }

  // Called before any other handler.  Firmware runs on stacks where Windows
  // doesn't find the last one, which would be the place for this.
  static LONG CALLBACK on_exception(EXCEPTION_POINTERS* exception) {
    const DWORD code = exception->ExceptionRecord->ExceptionCode;
    if (!crashed_with(code)) return EXCEPTION_CONTINUE_SEARCH;  // such as a C++ exception
    save_now(code);
    TerminateProcess(GetCurrentProcess(), code);
    return EXCEPTION_CONTINUE_SEARCH;
  }

  static void on_abort(int) {
    save_now(kAborted);
    TerminateProcess(GetCurrentProcess(), kAborted);
  }
};

CrashGuard::CrashGuard(std::function<void(const std::string&)> save) : state_(std::make_unique<State>()) {
  State& state = *state_;
  state.save = std::move(save);
  state.saver = std::thread([&state] {
    WaitForSingleObject(state.crashed.get(), INFINITE);
    if (state.code == 0) return;
    state.save(crashed_with(state.code).value());
    SetEvent(state.saved.get());
  });
  State::active = &state;
  state.handler = AddVectoredExceptionHandler(/*First=*/1, State::on_exception);
  state.outer_abort = std::signal(SIGABRT, State::on_abort);
}

CrashGuard::~CrashGuard() {
  State& state = *state_;
  State::active = nullptr;
  RemoveVectoredExceptionHandler(state.handler);
  std::signal(SIGABRT, state.outer_abort);
  SetEvent(state.crashed.get());
  state.saver.join();
}

}  // namespace costar::cli
