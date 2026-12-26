#include <fcntl.h>
#include <linux/if.h>
#include <linux/if_tun.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>

#include <cerrno>
#include <cstring>
#include <memory>
#include <stdexcept>

#include "costar/host.hpp"
#include "costar/host_os.hpp"
#include "costar/host_posix.hpp"

namespace costar::host_os {

SocketHandle open_socket(int type) { return ::socket(AF_INET, type | SOCK_CLOEXEC | SOCK_NONBLOCK, 0); }

SocketHandle accept_socket(SocketHandle listener) {
  return ::accept4(listener, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
}

int wait_ready(int fd, Direction direction, int wait_ms) {
  pollfd p{fd, static_cast<short>(direction == Direction::Read ? POLLIN : POLLOUT), 0};
  return ::poll(&p, 1, wait_ms);
}

// The terminal is opened through /proc/self/fd, which opens the very file
// `out` is (a name from ttyname() may name another), and checked to be the
// same file and terminal.  That gives costar a file description of its own to
// make non-blocking.  An alias for a terminal (/dev/tty, /dev/console,
// /dev/tty0) isn't opened again: it names whichever terminal it stands for
// now, which may not be `out`'s.
int open_unblocking(int out) {
  if (!::isatty(out)) return -1;
  const auto fail = [](const std::string& why) {
    throw std::runtime_error("can't open the console's terminal again, non-blocking: " + why);
  };
  struct stat shared{};
  if (::fstat(out, &shared) != 0) fail(std::strerror(errno));
  if (major(shared.st_rdev) == 5 || shared.st_rdev == makedev(4, 0)) {
    fail("standard output is an alias for a terminal (/dev/tty, /dev/console, /dev/tty0); use the terminal itself");
  }
  const std::string path = "/proc/self/fd/" + std::to_string(out);
  Fd own(::open(path.c_str(), O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC));
  if (!own) fail(path + ": " + std::strerror(errno));
  struct stat opened{};
  unsigned shared_tty = 0, own_tty = 0;  // the terminals' device numbers
  if (::fstat(own.get(), &opened) != 0 || opened.st_dev != shared.st_dev || opened.st_ino != shared.st_ino ||
      ::ioctl(out, TIOCGDEV, &shared_tty) != 0 || ::ioctl(own.get(), TIOCGDEV, &own_tty) != 0 ||
      own_tty != shared_tty) {
    fail(path + ": not the same terminal");
  }
  return own.release();
}

}  // namespace costar::host_os

namespace costar {

using namespace host_os;

namespace {

class TapLink final : public HostLink {
 public:
  explicit TapLink(const std::string& interface) : tap_(::open("/dev/net/tun", O_RDWR | O_NONBLOCK | O_CLOEXEC)) {
    if (!tap_) fail("open /dev/net/tun", errno);
    ifreq request{};
    request.ifr_flags = IFF_TAP | IFF_NO_PI;
    std::strncpy(request.ifr_name, interface.c_str(), IFNAMSIZ - 1);
    if (::ioctl(tap_.get(), TUNSETIFF, &request) != 0) fail("attach to TAP interface " + interface, errno);
  }

  void send(const Frame& frame) override { (void)!::write(tap_.get(), frame.data(), frame.size()); }

  std::vector<Frame> receive() override {
    std::vector<Frame> frames;
    for (;;) {
      const ssize_t n = ::read(tap_.get(), buffer_.data(), buffer_.size());
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) break;
      frames.emplace_back(buffer_.begin(), buffer_.begin() + n);
    }
    return frames;
  }

 private:
  Fd tap_;
  Frame buffer_ = Frame(kMaxFrame);
};

}  // namespace

std::unique_ptr<HostLink> tap_link(const std::string& interface) { return std::make_unique<TapLink>(interface); }

}  // namespace costar
