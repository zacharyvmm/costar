#include <fcntl.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <sys/time.h>

#include <cerrno>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string_view>

#include "costar/host.hpp"
#include "costar/host_os.hpp"
#include "costar/host_posix.hpp"

namespace costar::host_os {

namespace {

// macOS sets with separate calls what Linux's socket() and accept4() take as flags.
SocketHandle set_up(Fd socket) {
  const int on = 1;
  const bool ready = socket && ::fcntl(socket.get(), F_SETFD, FD_CLOEXEC) == 0 &&
                     ::fcntl(socket.get(), F_SETFL, O_NONBLOCK) == 0 &&
                     ::setsockopt(socket.get(), SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof(on)) == 0;
  return ready ? socket.release() : kNoSocket;
}

}  // namespace

SocketHandle open_socket(int type) { return set_up(Fd(::socket(AF_INET, type, 0))); }

SocketHandle accept_socket(SocketHandle listener) { return set_up(Fd(::accept(listener, nullptr, nullptr))); }

// select(), as macOS's poll() doesn't support terminals.
int wait_ready(int fd, Direction direction, int wait_ms) {
  if (fd >= FD_SETSIZE) {
    errno = EBADF;
    return -1;
  }
  fd_set set;
  FD_ZERO(&set);
  FD_SET(fd, &set);
  timeval wait{wait_ms / 1000, wait_ms % 1000 * 1000};
  return direction == Direction::Read ? ::select(fd + 1, &set, nullptr, nullptr, &wait)
                                      : ::select(fd + 1, nullptr, &set, nullptr, &wait);
}

// The terminal is opened by name, and checked to be the same file.  (Opening
// /dev/fd/N gives `out`'s own file description again, whose flags other
// programs share.)  An alias (/dev/tty, /dev/console) isn't opened again: it
// names whichever terminal it stands for now, which may not be `out`'s.
int open_unblocking(int out) {
  if (!::isatty(out)) return -1;
  const auto fail = [](const std::string& why) {
    throw std::runtime_error("can't open the console's terminal again, non-blocking: " + why);
  };
  char path[128];
  if (const int error = ::ttyname_r(out, path, sizeof(path)); error != 0) fail(std::strerror(error));
  if (std::string_view(path) == "/dev/tty" || std::string_view(path) == "/dev/console") {
    fail("standard output is an alias for a terminal (/dev/tty, /dev/console); use the terminal itself");
  }
  Fd own(::open(path, O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC));
  if (!own) fail(std::string(path) + ": " + std::strerror(errno));
  struct stat shared{}, opened{};
  if (::fstat(out, &shared) != 0 || ::fstat(own.get(), &opened) != 0 || opened.st_rdev != shared.st_rdev) {
    fail(std::string(path) + ": not the same terminal");
  }
  return own.release();
}

}  // namespace costar::host_os

namespace costar {

std::unique_ptr<HostLink> tap_link(const std::string&) {
  throw std::runtime_error("TAP bridges need Linux: they are not supported on macOS");
}

}  // namespace costar
