#include "costar/host.hpp"

#include <algorithm>
#include <charconv>
#include <stdexcept>
#include <utility>

#include "costar/host_os.hpp"

namespace costar {

using namespace host_os;

std::vector<Frame> host_os::raw_frames(Frame& input) {
  std::vector<Frame> frames;
  for (size_t offset = 0; offset < input.size(); offset += kMaxFrame) {
    frames.emplace_back(input.begin() + offset, input.begin() + std::min(input.size(), offset + kMaxFrame));
  }
  input.clear();
  return frames;
}

namespace {

// A from_chars result that read a valid number up to `end`.
bool parsed_whole(std::from_chars_result result, const char* end) {
  return result.ec == std::errc() && result.ptr == end;
}

// "a.b.c.d:port" (IPv4), with a port of 0..65535.
sockaddr_in parse_address(const std::string& text) {
  const size_t colon = text.rfind(':');
  sockaddr_in address{};
  address.sin_family = AF_INET;
  unsigned port = 0;
  const char* digits = colon == std::string::npos ? nullptr : text.data() + colon + 1;
  const char* end = text.data() + text.size();
  if (digits == nullptr || inet_pton(AF_INET, text.substr(0, colon).c_str(), &address.sin_addr) != 1 ||
      digits == end || !parsed_whole(std::from_chars(digits, end, port), end) || port > 65535) {
    throw std::invalid_argument("host address should be a.b.c.d:port (port 0..65535), not '" + text + "'");
  }
  address.sin_port = htons(static_cast<uint16_t>(port));
  return address;
}

std::string format_address(const sockaddr_in& address) {
  char host[INET_ADDRSTRLEN];
  inet_ntop(AF_INET, &address.sin_addr, host, sizeof(host));
  return std::string(host) + ":" + std::to_string(ntohs(address.sin_port));
}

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

std::string bound_address(SocketHandle socket) {
  sockaddr_in address{};
  socklen_t length = sizeof(address);
  if (getsockname(socket, reinterpret_cast<sockaddr*>(&address), &length) != 0) fail("getsockname", last_error());
  return format_address(address);
}

// UDP binds exclusively (address reuse would let another program take the
// traffic); TCP listeners reuse addresses so a restart need not wait out
// TIME_WAIT.
void bind_to(SocketHandle socket, const std::string& local, bool reuse_address) {
  const sockaddr_in address = parse_address(local);
  if (reuse_address) allow_rebind(socket);
  if (::bind(socket, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
    fail("bind " + local, last_error());
  }
}

// ── UDP ───────────────────────────────────────────────────────────────

class UdpLink final : public HostLink {
 public:
  UdpLink(const std::string& local, const std::string& remote) : socket_(SOCK_DGRAM) {
    bind_to(socket_.get(), local, false);
    if (!remote.empty()) {
      remote_ = parse_address(remote);
      fixed_remote_ = has_remote_ = true;
    }
  }

  void send(const Frame& frame) override {
    if (!has_remote_) return;  // nobody to send to yet
    ::sendto(socket_.get(), reinterpret_cast<const char*>(frame.data()), frame.size(), kSendFlags,
             reinterpret_cast<const sockaddr*>(&remote_), sizeof(remote_));
  }

  std::vector<Frame> receive() override {
    std::vector<Frame> frames;
    for (;;) {
      sockaddr_in sender{};
      socklen_t length = sizeof(sender);
      const auto n = ::recvfrom(socket_.get(), reinterpret_cast<char*>(buffer_.data()), buffer_.size(), 0,
                                reinterpret_cast<sockaddr*>(&sender), &length);
      if (n < 0 && interrupted(last_error())) continue;
      if (n < 0) break;
      frames.emplace_back(buffer_.begin(), buffer_.begin() + n);
      if (!fixed_remote_) remote_ = sender, has_remote_ = true;
    }
    return frames;
  }

  std::string address() const override { return bound_address(socket_.get()); }

 private:
  Socket socket_;
  Frame buffer_ = Frame(kMaxFrame);
  sockaddr_in remote_{};
  bool has_remote_ = false;
  bool fixed_remote_ = false;
};

// ── TCP ───────────────────────────────────────────────────────────────

// Frames on a stream, each preceded by its length (2 bytes, big endian), or
// a raw byte stream.  Every socket is non-blocking: output waits in a queue
// (kept across partial writes) so a peer that stops reading never stalls the
// simulation.
class TcpLink final : public HostLink {
 public:
  static std::unique_ptr<TcpLink> listening(const std::string& address, Framing framing) {
    auto link = std::unique_ptr<TcpLink>(new TcpLink(address, framing));
    link->listener_ = Socket(SOCK_STREAM);
    bind_to(link->listener_.get(), address, true);
    if (::listen(link->listener_.get(), 1) != 0) fail("listen " + address, last_error());
    return link;
  }

  // Connects in the background; a failure surfaces on a later poll.
  static std::unique_ptr<TcpLink> connecting(const std::string& address, Framing framing) {
    auto link = std::unique_ptr<TcpLink>(new TcpLink(address, framing));
    link->peer_ = Socket(SOCK_STREAM);
    const sockaddr_in remote = parse_address(address);
    if (::connect(link->peer_.get(), reinterpret_cast<const sockaddr*>(&remote), sizeof(remote)) == 0) {
      link->connected_ = true;
    } else if (const int error = last_error(); !would_block(error)) {
      fail("connect " + address, error);
    }
    return link;
  }

  void send(const Frame& frame) override {
    const bool length = framing_ == Framing::Length;
    if (length && frame.size() > 0xFFFF) throw std::length_error("TCP link frames are at most 65535 bytes");
    update_peer();
    if (!peer_) return;  // no client yet: nobody to send to
    if (output_.size() + frame.size() + 2 > kMaxQueued) {
      if (listener_) {
        drop_peer();  // a client that stopped reading; wait for the next
        return;
      }
      throw std::runtime_error("TCP link to " + address_ + ": the peer is not reading");
    }
    if (length) {
      output_.push_back(static_cast<uint8_t>(frame.size() >> 8));
      output_.push_back(static_cast<uint8_t>(frame.size()));
    }
    output_.insert(output_.end(), frame.begin(), frame.end());
    flush();
  }

  std::vector<Frame> receive() override {
    update_peer();
    if (!peer_) return {};
    flush();
    while (peer_ && !read_closed_) {
      const auto n = ::recv(peer_.get(), reinterpret_cast<char*>(buffer_.data()), buffer_.size(), 0);
      const int error = n < 0 ? last_error() : 0;
      if (n > 0) {
        input_.insert(input_.end(), buffer_.begin(), buffer_.begin() + n);
      } else if (n == 0) {
        read_closed_ = true;  // the peer finished sending; it may still read
      } else if (interrupted(error)) {
        continue;
      } else if (would_block(error)) {
        break;
      } else {
        lost("receive failed", error);
      }
    }
    return decode();
  }

  std::string address() const override { return listener_ ? bound_address(listener_.get()) : std::string(); }

 private:
  static constexpr size_t kMaxQueued = 16 << 20;

  TcpLink(std::string address, Framing framing) : address_(std::move(address)), framing_(framing) {}

  // Finish connecting, or accept a client (replacing one that has finished
  // sending).
  void update_peer() {
    if (!listener_ && !connected_) {
      if (!writable(peer_.get())) return;
      int error = 0;
      socklen_t length = sizeof(error);
      getsockopt(peer_.get(), SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&error), &length);
      if (error != 0) fail("connect " + address_, error);
      connected_ = true;
    }
    if (listener_ && (!peer_ || read_closed_)) {
      const SocketHandle client = accept_socket(listener_.get());
      if (client != kNoSocket) {
        drop_peer();
        peer_.reset(client);
      }
    }
  }

  // Write as much queued output as the socket takes now.
  void flush() {
    if (!connected_ && !listener_) return;
    size_t sent = 0;
    int error = 0;
    while (sent < output_.size() && !would_block(error)) {
      const size_t chunk = std::min(output_.size() - sent, kMaxFrame);
      const auto n = ::send(peer_.get(), reinterpret_cast<const char*>(output_.data() + sent), chunk, kSendFlags);
      if (n > 0) {
        sent += static_cast<size_t>(n);
        continue;
      }
      error = last_error();
      if (!interrupted(error) && !would_block(error)) return lost("send failed", error);
    }
    output_.erase(output_.begin(), output_.begin() + sent);
  }

  std::vector<Frame> decode() {
    if (framing_ == Framing::Raw) return raw_frames(input_);
    std::vector<Frame> frames;
    size_t offset = 0;
    while (input_.size() - offset >= 2) {
      const size_t length = static_cast<size_t>(input_[offset]) << 8 | input_[offset + 1];
      if (input_.size() - offset - 2 < length) break;
      frames.emplace_back(input_.begin() + offset + 2, input_.begin() + offset + 2 + length);
      offset += 2 + length;
    }
    input_.erase(input_.begin(), input_.begin() + offset);
    return frames;
  }

  // The connection broke.  A listener waits for its next client; an outbound
  // link has nowhere to go, so the run stops with an error.
  void lost(const char* what, int error) {
    drop_peer();
    if (!listener_) fail("TCP link to " + address_ + ": " + what, error);
  }

  void drop_peer() {
    peer_.reset();
    read_closed_ = false;
    input_.clear();
    output_.clear();
  }

  std::string address_;
  Framing framing_;
  Socket listener_;
  Socket peer_;
  bool connected_ = false;  // outbound links only
  bool read_closed_ = false;
  Frame buffer_ = Frame(kMaxFrame);
  Frame input_;
  Frame output_;
};

}  // namespace

// ── Streams on file descriptors ───────────────────────────────────────

// `out` may be shared with other programs too, so its flags stay as they are
// (blocking, usually).  A terminal is opened again, so that a write to one
// that takes no more (stopped with Ctrl-S, say) returns at once instead of
// blocking.  A terminal that can't be opened again is an error: a blocking
// write could keep a run from stopping.
StreamLink::StreamLink(int in, int out, std::optional<uint8_t> escape, std::function<bool()> stopping)
    : in_(in), out_(out), own_out_(open_unblocking(out)), escape_(escape), stopping_(std::move(stopping)) {
  if (own_out_ >= 0) out_ = own_out_;
}

StreamLink::~StreamLink() {
  if (own_out_ >= 0) close_stream(own_out_);
}

// A write waits until `out` can take it, waking now and then to see if the
// run is stopping.  So a stop is seen within kStopCheckMs, and drops the rest
// of the output.
void StreamLink::send(const Frame& frame) {
  for (size_t done = 0; done < frame.size() && !closed_;) {
    if (stopping_ && stopping_()) return;
    const ptrdiff_t n = write_some(out_, frame.data() + done, frame.size() - done, kStopCheckMs);
    if (n < 0) {
      closed_ = true;  // nobody reads it any more, or it broke
      return;
    }
    done += static_cast<size_t>(n);
    written_ += static_cast<uint64_t>(n);
  }
}

// One read per poll.
std::vector<Frame> StreamLink::receive() {
  if (ended_) return {};
  auto [bytes, ended] = read_available(in_, kMaxFrame);
  ended_ = ended;
  if (escape_) {
    if (const auto at = std::ranges::find(bytes, *escape_); at != bytes.end()) {
      bytes.erase(at, bytes.end());
      ended_ = escaped_ = true;
    }
  }
  if (bytes.empty()) return {};
  return {std::move(bytes)};
}

std::unique_ptr<HostLink> udp_link(const std::string& local, const std::string& remote) {
  return std::make_unique<UdpLink>(local, remote);
}

std::unique_ptr<HostLink> tcp_listen_link(const std::string& address, Framing framing) {
  return TcpLink::listening(address, framing);
}

std::unique_ptr<HostLink> tcp_connect_link(const std::string& address, Framing framing) {
  return TcpLink::connecting(address, framing);
}

}  // namespace costar
