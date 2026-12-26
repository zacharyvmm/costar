#pragma once

#include <sys/types.h>

#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace costar::qemu {

// A file descriptor, closed with its owner.
class Fd {
 public:
  Fd() = default;
  explicit Fd(int fd) : fd_(fd) {}
  Fd(Fd&& other) noexcept : fd_(other.release()) {}
  Fd& operator=(Fd&& other) noexcept;
  ~Fd();

  int get() const { return fd_; }
  int release();

 private:
  int fd_ = -1;
};

// A child process that doesn't outlive its owner, nor the thread that started
// it (so it dies with costar, however costar ends).  Its standard input and
// output are /dev/null; what it writes to standard error is kept.
class Process {
 public:
  // Runs `argv` with the variables in `environment` ("NAME=value"), and the
  // descriptors in `inherited` open under the same numbers.  Throws if
  // argv[0], a path, can't be run.
  Process(const std::vector<std::string>& argv, const std::vector<std::string>& environment,
          const std::vector<int>& inherited);
  ~Process();  // kills it
  Process(const Process&) = delete;
  Process& operator=(const Process&) = delete;

  // Wait for it to end by itself: "exit status 1", "signal 11 (Segmentation
  // fault)", or nullopt if it's still running after `patience`.
  std::optional<std::string> wait(std::chrono::milliseconds patience);
  // What it wrote to standard error so far, at most the last 4 KiB.
  std::string errors() const;

 private:
  pid_t pid_ = -1;  // -1: ended, and waited for
  std::string ending_;
  Fd errors_;
};

}  // namespace costar::qemu
