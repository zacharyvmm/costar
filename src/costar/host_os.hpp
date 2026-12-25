#pragma once

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#endif

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "costar/devices.hpp"

// What host.cpp's links ask of the operating system: sockets as each has
// them, and streams.  Implemented in host_windows.cpp, or in host_posix.cpp
// with host_linux.cpp or host_macos.cpp.  tap_link() and pty_link()
// (host.hpp) are there too.
namespace costar::host_os {

// ── Sockets ───────────────────────────────────────────────────────────

#ifdef _WIN32
using SocketHandle = SOCKET;
constexpr SocketHandle kNoSocket = INVALID_SOCKET;
#else
using SocketHandle = int;
constexpr SocketHandle kNoSocket = -1;
#endif

// For send() and sendto(): a closed connection is an error, not a signal.
#ifdef __linux__
constexpr int kSendFlags = MSG_NOSIGNAL;
#else
constexpr int kSendFlags = 0;  // macOS sets this per socket, and Windows has no such signal
#endif

// Sockets are IPv4, non-blocking and not inherited by child processes.
SocketHandle open_socket(int type);                 // SOCK_STREAM, SOCK_DGRAM; kNoSocket: see last_error()
SocketHandle accept_socket(SocketHandle listener);  // kNoSocket: no client is waiting
void close_socket(SocketHandle socket) noexcept;
// Let a listener bind an address that a closed connection still occupies.
void allow_rebind(SocketHandle socket);

// The calling thread's last socket error, and what it means.
int last_error();
bool interrupted(int error);
bool would_block(int error);  // or, from connect(), is under way
[[noreturn]] void fail(const std::string& what, int error);

// Whether the socket can be written (a connection has been made or has failed),
// or read (or a client is waiting, or the peer has closed it), within `wait_ms`;
// negative: however long that takes, but a signal can end the wait.
bool writable(SocketHandle socket, int wait_ms = 0);
bool readable(SocketHandle socket, int wait_ms = 0);

// An owned socket.
class Socket {
 public:
  Socket() = default;
  explicit Socket(int type) : handle_(open_socket(type)) {
    if (!*this) fail("socket", last_error());
  }
  ~Socket() { reset(); }
  Socket(Socket&& other) noexcept : handle_(std::exchange(other.handle_, kNoSocket)) {}
  Socket& operator=(Socket&& other) noexcept {
    reset(std::exchange(other.handle_, kNoSocket));
    return *this;
  }
  SocketHandle get() const { return handle_; }
  explicit operator bool() const { return handle_ != kNoSocket; }
  void reset(SocketHandle handle = kNoSocket) {
    if (*this) close_socket(handle_);
    handle_ = handle;
  }

 private:
  SocketHandle handle_ = kNoSocket;
};

// ── Streams (StreamLink), on file descriptors ─────────────────────────

struct ReadResult {
  Frame bytes = {};
  bool ended = false;  // the end of the file, or an error
};
// What there is to read now, up to `most` bytes.
ReadResult read_available(int fd, size_t most);

// Wait up to `wait_ms` until `fd` takes output, and write some.  Returns the
// bytes written, 0 if it took none yet, or -1 if it can't be written any more.
ptrdiff_t write_some(int fd, const uint8_t* data, size_t size, int wait_ms);

// A terminal `out` opened again, so that writes to it never block, or -1 if
// `out` needs no such thing.  Throws if it does and that can't be done.
int open_unblocking(int out);
void close_stream(int fd) noexcept;

// ── For the links ─────────────────────────────────────────────────────

constexpr size_t kMaxFrame = 65536;

// A byte stream's input as frames of at most kMaxFrame bytes.  Empties it.
std::vector<Frame> raw_frames(Frame& input);

}  // namespace costar::host_os
