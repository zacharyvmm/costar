#include "costar/qemu/process.hpp"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <format>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

namespace costar::qemu {

namespace {

[[noreturn]] void throw_errno(const std::string& what) {
  throw std::system_error(errno, std::generic_category(), what);
}

// In the child, between fork() and execve(): only async-signal-safe calls, as
// costar may have other threads.  Returns only if something failed.
void become(char* const* argv, char* const* environment, const std::vector<int>& inherited, int null, int errors,
            pid_t parent) {
  if (prctl(PR_SET_PDEATHSIG, SIGKILL) != 0) return;
  if (getppid() != parent) _exit(1);  // it had already gone
  setpgid(0, 0);  // Ctrl-C is costar's to handle
  for (const int signal : {SIGINT, SIGTERM, SIGHUP, SIGPIPE}) {
    struct sigaction action{};
    action.sa_handler = SIG_DFL;
    sigaction(signal, &action, nullptr);
  }
  sigset_t none;
  sigemptyset(&none);
  sigprocmask(SIG_SETMASK, &none, nullptr);
  if (dup2(null, STDIN_FILENO) < 0 || dup2(null, STDOUT_FILENO) < 0 || dup2(errors, STDERR_FILENO) < 0) return;
  for (const int fd : inherited) {
    if (fcntl(fd, F_SETFD, 0) != 0) return;
  }
  execve(argv[0], argv, environment);
}

std::string describe_status(int status) {
  if (WIFEXITED(status)) return std::format("exit status {}", WEXITSTATUS(status));
  return std::format("signal {} ({})", WTERMSIG(status), strsignal(WTERMSIG(status)));
}

}  // namespace

Fd& Fd::operator=(Fd&& other) noexcept {
  if (this != &other) {
    if (fd_ >= 0) close(fd_);
    fd_ = other.release();
  }
  return *this;
}

Fd::~Fd() {
  if (fd_ >= 0) close(fd_);
}

int Fd::release() { return std::exchange(fd_, -1); }

Process::Process(const std::vector<std::string>& argv, const std::vector<std::string>& environment,
                 const std::vector<int>& inherited) {
  errors_ = Fd(memfd_create("costar-qemu-errors", MFD_CLOEXEC));
  const Fd null(open("/dev/null", O_RDWR | O_CLOEXEC));
  if (errors_.get() < 0 || null.get() < 0) throw_errno("starting " + argv[0]);
  std::vector<char*> arguments;
  for (const std::string& argument : argv) arguments.push_back(const_cast<char*>(argument.c_str()));
  arguments.push_back(nullptr);
  std::vector<char*> variables;
  for (const std::string& variable : environment) variables.push_back(const_cast<char*>(variable.c_str()));
  variables.push_back(nullptr);

  // The child reports why it couldn't start on a pipe that a successful
  // execve() closes.
  int failure[2];
  if (pipe2(failure, O_CLOEXEC) != 0) throw_errno("starting " + argv[0]);
  const Fd failure_read(failure[0]);
  Fd failure_write(failure[1]);
  const pid_t parent = getpid();
  pid_ = fork();
  if (pid_ < 0) throw_errno("starting " + argv[0]);
  if (pid_ == 0) {
    become(arguments.data(), variables.data(), inherited, null.get(), errors_.get(), parent);
    const int error = errno;
    [[maybe_unused]] const ssize_t written = write(failure_write.get(), &error, sizeof(error));
    _exit(127);
  }
  failure_write = Fd();
  int error = 0;
  ssize_t n;
  while ((n = read(failure_read.get(), &error, sizeof(error))) < 0 && errno == EINTR) {
  }
  if (n == sizeof(error)) {
    waitpid(pid_, nullptr, 0);
    pid_ = -1;
    throw std::runtime_error("can't run " + argv[0] + ": " + std::strerror(error));
  }
}

Process::~Process() {
  if (pid_ < 0) return;
  kill(pid_, SIGKILL);
  while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {
  }
}

std::optional<std::string> Process::wait(std::chrono::milliseconds patience) {
  const auto deadline = std::chrono::steady_clock::now() + patience;
  while (pid_ >= 0) {
    int status = 0;
    const pid_t ended = waitpid(pid_, &status, WNOHANG);
    if (ended == pid_) {
      pid_ = -1;
      ending_ = describe_status(status);
    } else if (std::chrono::steady_clock::now() >= deadline) {
      return std::nullopt;
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  return ending_;
}

std::string Process::errors() const {
  constexpr off_t kMost = 4096;
  struct stat info{};
  if (fstat(errors_.get(), &info) != 0) return {};
  const off_t from = std::max<off_t>(0, info.st_size - kMost);
  std::string text(static_cast<size_t>(info.st_size - from), '\0');
  const ssize_t n = pread(errors_.get(), text.data(), text.size(), from);
  text.resize(static_cast<size_t>(std::max<ssize_t>(n, 0)));
  while (text.ends_with('\n')) text.pop_back();
  return text;
}

}  // namespace costar::qemu
