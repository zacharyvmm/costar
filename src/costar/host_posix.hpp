#pragma once

#include <unistd.h>

#include <utility>

// For host_posix.cpp, host_linux.cpp and host_macos.cpp.
namespace costar::host_os {

// An owned file descriptor.
class Fd {
 public:
  explicit Fd(int fd = -1) : fd_(fd) {}
  ~Fd() { reset(); }
  Fd(Fd&& other) noexcept : fd_(std::exchange(other.fd_, -1)) {}
  Fd& operator=(Fd&& other) noexcept {
    reset(std::exchange(other.fd_, -1));
    return *this;
  }
  int get() const { return fd_; }
  int release() { return std::exchange(fd_, -1); }
  explicit operator bool() const { return fd_ >= 0; }
  void reset(int fd = -1) {
    if (fd_ >= 0) ::close(fd_);
    fd_ = fd;
  }

 private:
  int fd_;
};

enum class Direction { Read, Write };
// Wait up to `wait_ms` until reading or writing `fd` won't block: 1, or 0 if
// it still would, or -1 (errno).
int wait_ready(int fd, Direction direction, int wait_ms);

}  // namespace costar::host_os
