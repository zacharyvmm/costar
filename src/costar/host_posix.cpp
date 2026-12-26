#include "costar/host_posix.hpp"

#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <system_error>

#include "costar/host.hpp"
#include "costar/host_os.hpp"

namespace costar::host_os {

void close_socket(SocketHandle socket) noexcept { ::close(socket); }

void allow_rebind(SocketHandle socket) {
  const int on = 1;
  setsockopt(socket, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
}

int last_error() { return errno; }
bool interrupted(int error) { return error == EINTR; }
bool would_block(int error) { return error == EAGAIN || error == EWOULDBLOCK || error == EINPROGRESS; }
void fail(const std::string& what, int error) { throw std::system_error(error, std::generic_category(), what); }

bool writable(SocketHandle socket, int wait_ms) {
  pollfd p{socket, POLLOUT, 0};
  return ::poll(&p, 1, wait_ms) == 1;
}

bool readable(SocketHandle socket, int wait_ms) {
  pollfd p{socket, POLLIN, 0};
  return ::poll(&p, 1, wait_ms) == 1;
}

// `fd` may be shared with other programs (a terminal), so it is never made
// non-blocking, and read only once that won't block.
ReadResult read_available(int fd, size_t most) {
  if (wait_ready(fd, Direction::Read, 0) != 1) return {};
  Frame buffer(most);
  ssize_t n;
  do {
    n = ::read(fd, buffer.data(), buffer.size());
  } while (n < 0 && errno == EINTR);
  if (n < 0 && would_block(errno)) return {};
  if (n <= 0) return {.ended = true};
  buffer.resize(static_cast<size_t>(n));
  return {.bytes = std::move(buffer)};
}

// At most PIPE_BUF bytes, which a pipe that can be written takes at once; a
// terminal's writes don't block (open_unblocking()).
ptrdiff_t write_some(int fd, const uint8_t* data, size_t size, int wait_ms) {
  const int ready = wait_ready(fd, Direction::Write, wait_ms);
  if (ready == 0 || (ready < 0 && errno == EINTR)) return 0;
  if (ready < 0) return -1;
  const ssize_t n = ::write(fd, data, std::min<size_t>(size, PIPE_BUF));
  if (n < 0 && (errno == EINTR || would_block(errno))) return 0;
  return n > 0 ? n : -1;
}

void close_stream(int fd) noexcept { ::close(fd); }

}  // namespace costar::host_os

namespace costar {

using namespace host_os;

namespace {

// ── Pseudo-terminal ───────────────────────────────────────────────────

// costar holds the terminal's own side open too, so the pty stays usable
// while no program is attached (reads would fail otherwise) and a program
// can leave and come back.
class PtyLink final : public HostLink {
 public:
  explicit PtyLink(const std::string& link) : master_(::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC)) {
    if (!master_) fail("open a pseudo-terminal", errno);
    char path[128];
    if (::grantpt(master_.get()) != 0 || ::unlockpt(master_.get()) != 0 ||
        ::ptsname_r(master_.get(), path, sizeof(path)) != 0) {
      fail("set up a pseudo-terminal", errno);
    }
    path_ = path;
    terminal_.reset(::open(path, O_RDWR | O_NOCTTY | O_CLOEXEC));
    if (!terminal_) fail("open " + path_, errno);
    termios mode{};
    if (::tcgetattr(terminal_.get(), &mode) != 0) fail("tcgetattr " + path_, errno);
    ::cfmakeraw(&mode);
    if (::tcsetattr(terminal_.get(), TCSANOW, &mode) != 0) fail("tcsetattr " + path_, errno);
    if (::fcntl(master_.get(), F_SETFL, O_NONBLOCK) != 0) fail("fcntl " + path_, errno);
    if (!link.empty()) make_link(link);
  }
  ~PtyLink() override {
    if (link_.empty()) return;
    std::error_code error;
    if (std::filesystem::read_symlink(link_, error) == path_) std::filesystem::remove(link_, error);
  }

  void send(const Frame& frame) override {
    if (output_.size() + frame.size() > kMaxQueued) return;  // nobody is reading
    output_.insert(output_.end(), frame.begin(), frame.end());
    flush();
  }

  std::vector<Frame> receive() override {
    flush();
    for (;;) {
      const ssize_t n = ::read(master_.get(), buffer_.data(), buffer_.size());
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) break;
      input_.insert(input_.end(), buffer_.begin(), buffer_.begin() + n);
    }
    return raw_frames(input_);
  }

  std::string address() const override { return path_; }

 private:
  static constexpr size_t kMaxQueued = 1 << 20;

  // Write as much queued output as the terminal takes now.
  void flush() {
    size_t sent = 0;
    while (sent < output_.size()) {
      const ssize_t n = ::write(master_.get(), output_.data() + sent, output_.size() - sent);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) break;
      sent += static_cast<size_t>(n);
    }
    output_.erase(output_.begin(), output_.begin() + sent);
  }

  // A symbolic link at `link` to the terminal.  A stale one from an earlier
  // run is replaced; a file is not.
  void make_link(const std::string& link) {
    std::error_code error;
    const auto status = std::filesystem::symlink_status(link, error);
    if (std::filesystem::exists(status) && !std::filesystem::is_symlink(status)) {
      throw std::runtime_error("pty link " + link + " exists and is not a symbolic link");
    }
    const std::string temporary = link + ".costar-" + std::to_string(::getpid());
    if (::symlink(path_.c_str(), temporary.c_str()) != 0) fail("symlink " + temporary, errno);
    if (::rename(temporary.c_str(), link.c_str()) != 0) {
      const int error = errno;
      ::unlink(temporary.c_str());
      fail("rename " + temporary + " to " + link, error);
    }
    link_ = link;
  }

  Fd master_;
  Fd terminal_;
  std::string path_;
  std::string link_;
  Frame buffer_ = Frame(kMaxFrame);
  Frame input_;
  Frame output_;
};

}  // namespace

std::unique_ptr<HostLink> pty_link(const std::string& link) { return std::make_unique<PtyLink>(link); }

}  // namespace costar
