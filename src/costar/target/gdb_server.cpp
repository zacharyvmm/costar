#include <array>
#include <format>
#include <utility>

#include "costar/host_os.hpp"
#include "costar/target/gdb.hpp"

namespace costar::target {

using namespace host_os;

namespace {

constexpr int kForever = -1;

class TcpLine final : public GdbSession::Line {
 public:
  explicit TcpLine(Socket socket) : socket_(std::move(socket)) {
    const int on = 1;
    setsockopt(socket_.get(), IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&on), sizeof on);
  }

  void write(std::string_view bytes) override {
    while (!bytes.empty()) {
      const auto sent = ::send(socket_.get(), bytes.data(), bytes.size(), kSendFlags);
      if (sent > 0) {
        bytes.remove_prefix(static_cast<size_t>(sent));
      } else if (sent < 0 && would_block(last_error())) {
        writable(socket_.get(), kForever);
      } else if (sent == 0 || !interrupted(last_error())) {
        return;  // read() will find out
      }
    }
  }

  std::optional<std::string> read(bool wait) override {
    for (;;) {
      if (!readable(socket_.get(), wait ? kForever : 0)) {
        if (wait) continue;
        return "";
      }
      std::array<char, 4096> buffer;
      const auto size = ::recv(socket_.get(), buffer.data(), buffer.size(), 0);
      if (size > 0) return std::string(buffer.data(), static_cast<size_t>(size));
      const bool try_again = size < 0 && (interrupted(last_error()) || would_block(last_error()));
      if (!try_again) return std::nullopt;
    }
  }

 private:
  Socket socket_;
};

}  // namespace

struct GdbServer::Listener {
  Socket socket{SOCK_STREAM};
};

GdbServer::GdbServer(uint16_t port) : listener_(std::make_unique<Listener>()) {
  const SocketHandle listener = listener_->socket.get();
  allow_rebind(listener);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = htons(port);
  socklen_t size = sizeof address;
  const bool listening = ::bind(listener, reinterpret_cast<const sockaddr*>(&address), sizeof address) == 0 &&
                         ::listen(listener, 1) == 0 &&
                         ::getsockname(listener, reinterpret_cast<sockaddr*>(&address), &size) == 0;
  if (!listening) fail(std::format("GDB server: port {}", port), last_error());
  port_ = ntohs(address.sin_port);
}

GdbServer::~GdbServer() = default;

GdbSession::End GdbServer::serve(DebugTarget& target) {
  Socket debugger;
  while (!debugger) {
    readable(listener_->socket.get(), kForever);
    debugger.reset(accept_socket(listener_->socket.get()));
    if (!debugger && !interrupted(last_error()) && !would_block(last_error())) fail("GDB server: accept", last_error());
  }
  TcpLine line(std::move(debugger));
  return GdbSession(target, line).serve();
}

}  // namespace costar::target
