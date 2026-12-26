#include <doctest/doctest.h>

#include "costar/host_os.hpp"

#ifdef _WIN32
#include <windows.h>

#include <fcntl.h>
#include <io.h>
#else
#include <sys/select.h>
#include <unistd.h>
#endif

#include <chrono>
#include <ctime>
#include <thread>
#include <string>
#include <system_error>
#include <utility>

#include "costar/session.hpp"
#include "costar/world.hpp"

using costar::DeviceKind;
using costar::Endpoint;
using costar::Frame;
using costar::milliseconds;
using costar::Time;
using costar::World;
using costar::host_os::SocketHandle;

namespace {

SocketHandle blocking_socket(int type) {
  static const auto first = costar::udp_link("127.0.0.1:0", "");  // Windows has no sockets before costar's first
  return ::socket(AF_INET, type, 0);
}

// The host's side of a link: a plain (blocking) socket, closed on scope exit.
struct Socket {
  SocketHandle fd;
  explicit Socket(int type) : Socket(blocking_socket(type), Open{}) {}
  struct Open {};
  Socket(SocketHandle handle, Open) : fd(handle) { REQUIRE(fd != costar::host_os::kNoSocket); }
  ~Socket() { costar::host_os::close_socket(fd); }
  Socket(const Socket&) = delete;
  Socket& operator=(const Socket&) = delete;
};

int send_bytes(const Socket& socket, const Frame& bytes) {
  return static_cast<int>(::send(socket.fd, reinterpret_cast<const char*>(bytes.data()), bytes.size(), 0));
}

int send_to(const Socket& socket, const Frame& bytes, const sockaddr_in& to) {
  return static_cast<int>(::sendto(socket.fd, reinterpret_cast<const char*>(bytes.data()), bytes.size(), 0,
                                   reinterpret_cast<const sockaddr*>(&to), sizeof(to)));
}

// CPU time this process has used.
double cpu_seconds() {
#ifdef _WIN32  // its clock() is the wall clock
  FILETIME created, exited, kernel, user;
  GetProcessTimes(GetCurrentProcess(), &created, &exited, &kernel, &user);
  const auto ticks = [](const FILETIME& time) { return time.dwHighDateTime * 4294967296.0 + time.dwLowDateTime; };
  return (ticks(kernel) + ticks(user)) / 1e7;
#else
  return double(std::clock()) / CLOCKS_PER_SEC;
#endif
}

int make_pipe(int (&ends)[2]) {
#ifdef _WIN32
  return ::_pipe(ends, 4096, _O_BINARY);
#else
  return ::pipe(ends);
#endif
}

sockaddr_in address_of(const std::string& text) {
  const size_t colon = text.rfind(':');
  sockaddr_in address{};
  address.sin_family = AF_INET;
  inet_pton(AF_INET, text.substr(0, colon).c_str(), &address.sin_addr);
  address.sin_port = htons(static_cast<uint16_t>(std::stoul(text.substr(colon + 1))));
  return address;
}

// Read whatever arrives within 1 s.
Frame read_some(const Socket& socket) {
  fd_set readable;
  FD_ZERO(&readable);
  FD_SET(socket.fd, &readable);
  timeval second{1, 0};
  if (::select(static_cast<int>(socket.fd) + 1, &readable, nullptr, nullptr, &second) != 1) return {};
  Frame buffer(1024);
  const auto n = ::recv(socket.fd, reinterpret_cast<char*>(buffer.data()), buffer.size(), 0);
  buffer.resize(n > 0 ? static_cast<size_t>(n) : 0);
  return buffer;
}

// A FreeRTOS link node answering pings ("P", n -> "R", n) on its "link".
World& add_responder(World& world) {
  world.add_machine(LINK_NODE, {{.name = "link", .kind = DeviceKind::Channel, .irq = 1},
                                {.name = "node", .kind = DeviceKind::Registers}})
      .set_register("node", 0, 1);
  return world;
}

}  // namespace

TEST_CASE("a UDP bridge connects firmware to a host socket") {
  World world;
  add_responder(world);
  world.bridge({0, "link"}, costar::udp_link("127.0.0.1:0", ""));
  const std::string bridge = world.bridge_addresses().at(0).second;

  Socket host(SOCK_DGRAM);
  const sockaddr_in to = address_of(bridge);
  const Frame ping = {'P', 7};
  REQUIRE(send_to(host, ping, to) == 2);

  world.run_realtime(milliseconds(50));
  CHECK(read_some(host) == Frame{'R', 7});  // answered to the last sender
}

TEST_CASE("what the host sent can be recorded, and sent again without it") {
  // Frames that are there when polled at 5, 5 and 12 ms, two of them at once,
  // among a plant-like timer's events and a wire's.
  struct FakeLink final : costar::HostLink {
    std::vector<Frame> waiting;
    void send(const Frame&) override {}
    std::vector<Frame> receive() override { return std::exchange(waiting, {}); }
  };
  const auto build = [](World& world) {
    add_responder(world);
    world.at(milliseconds(5) + 1, [&world] { world.machine(0).deliver("link", {'P', 9}); });
  };
  struct Arrival {
    Time at;
    Endpoint endpoint;
    Frame frame;
  };
  std::vector<Arrival> recorded;
  World live;
  build(live);
  auto owned = std::make_unique<FakeLink>();
  FakeLink& link = *owned;
  live.bridge({0, "link"}, std::move(owned));
  live.record_host([&](Time at, const Endpoint& endpoint, const Frame& frame) { recorded.push_back({at, endpoint, frame}); });
  for (const auto& [at, frames] : {std::pair{milliseconds(5), std::vector<Frame>{{'P', 1}, {'P', 2}}},
                                   {milliseconds(12), std::vector<Frame>{{'P', 3}}}}) {
    live.run_until(at);
    link.waiting = frames;
    live.poll_host();
  }
  live.run_until(milliseconds(20));
  REQUIRE(recorded.size() == 3);
  CHECK(recorded[0].at > milliseconds(5) + 1);  // the instant that something else had already
  CHECK(recorded[1].at > recorded[0].at);

  World again;
  build(again);
  for (const Arrival& arrival : recorded) {
    again.at(arrival.at, [&again, &arrival] { again.machine(0).deliver(arrival.endpoint.device, arrival.frame); });
  }
  again.run_until(milliseconds(20));
  CHECK(again.trace().format() == live.trace().format());
}

TEST_CASE("a TCP bridge carries length-prefixed frames, listening or connecting") {
  SUBCASE("listening") {
    World world;
    add_responder(world);
    world.bridge({0, "link"}, costar::tcp_listen_link("127.0.0.1:0"));

    Socket host(SOCK_STREAM);
    const sockaddr_in to = address_of(world.bridge_addresses().at(0).second);
    REQUIRE(::connect(host.fd, reinterpret_cast<const sockaddr*>(&to), sizeof(to)) == 0);
    const Frame ping = {0, 2, 'P', 3};
    REQUIRE(send_bytes(host, ping) == 4);

    world.run_realtime(milliseconds(50));
    CHECK(read_some(host) == Frame{0, 2, 'R', 3});
  }
  SUBCASE("connecting") {
    Socket listener(SOCK_STREAM);
    sockaddr_in any = address_of("127.0.0.1:0");
    REQUIRE(::bind(listener.fd, reinterpret_cast<const sockaddr*>(&any), sizeof(any)) == 0);
    REQUIRE(::listen(listener.fd, 1) == 0);
    socklen_t length = sizeof(any);
    ::getsockname(listener.fd, reinterpret_cast<sockaddr*>(&any), &length);

    World world;
    add_responder(world);
    world.bridge({0, "link"}, costar::tcp_connect_link("127.0.0.1:" + std::to_string(ntohs(any.sin_port))));
    const Socket host(::accept(listener.fd, nullptr, nullptr), Socket::Open{});
    const Frame ping = {0, 2, 'P', 9};
    REQUIRE(send_bytes(host, ping) == 4);

    world.run_realtime(milliseconds(50));
    CHECK(read_some(host) == Frame{0, 2, 'R', 9});
  }
}

TEST_CASE("real-time runs keep pace with the wall clock") {
  World world;
  add_responder(world);
  const auto start = std::chrono::steady_clock::now();
  world.run_realtime(milliseconds(30));
  CHECK(std::chrono::steady_clock::now() - start >= std::chrono::milliseconds(30));
  CHECK(world.now() == milliseconds(30));
}

TEST_CASE("a real-time session keeps pace with the wall clock") {
  costar::Scenario scenario;
  scenario.machines.push_back({.name = "idle", .image = std::nullopt, .devices = {}});
  costar::Session session(scenario, {});
  const auto start = std::chrono::steady_clock::now();
  CHECK(session.run(milliseconds(30), true).realtime);
  while (session.status().running) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  CHECK(std::chrono::steady_clock::now() - start >= std::chrono::milliseconds(30));
  CHECK(session.status().now == milliseconds(30));
}

TEST_CASE("a TCP peer that stops reading does not stall the simulation") {
  World world;
  world.add_passive_machine({{.name = "link", .kind = DeviceKind::Channel}});
  world.bridge({0, "link"}, costar::tcp_listen_link("127.0.0.1:0"));
  Socket host(SOCK_STREAM);
  const sockaddr_in to = address_of(world.bridge_addresses().at(0).second);
  REQUIRE(::connect(host.fd, reinterpret_cast<const sockaddr*>(&to), sizeof(to)) == 0);  // and never reads

  world.run_realtime(milliseconds(5));  // the bridge accepts the client
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 200; ++i) world.machine(0).send("link", Frame(60'000, 'x'));  // ~12 MB
  world.run_realtime(milliseconds(25));
  // A blocking write would never return.  The bound is loose because tracing
  // 12 MB of frames takes seconds in sanitizer builds.
  CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(30));
}

TEST_CASE("a TCP connection is made in the background, and its failure is reported") {
  const auto start = std::chrono::steady_clock::now();
  auto unreachable = costar::tcp_connect_link("192.0.2.1:9");  // TEST-NET-1: never answers
  CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(500));

  // A local port that nobody has refuses at once.  (macOS doesn't answer for
  // one that is bound, though nobody listens on it.)
  sockaddr_in any = address_of("127.0.0.1:0");
  {
    Socket probe(SOCK_STREAM);
    REQUIRE(::bind(probe.fd, reinterpret_cast<const sockaddr*>(&any), sizeof(any)) == 0);
    socklen_t length = sizeof(any);
    ::getsockname(probe.fd, reinterpret_cast<sockaddr*>(&any), &length);
  }
  auto refused = costar::tcp_connect_link("127.0.0.1:" + std::to_string(ntohs(any.sin_port)));
  bool reported = false;
  for (int i = 0; i < 100 && !reported; ++i) {
    try {
      refused->receive();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } catch (const std::system_error&) {
      reported = true;
    }
  }
  CHECK(reported);
}

TEST_CASE("frames sent before the peer closes its side still arrive, and the reply goes back") {
  World world;
  add_responder(world);
  world.bridge({0, "link"}, costar::tcp_listen_link("127.0.0.1:0"));
  Socket host(SOCK_STREAM);
  const sockaddr_in to = address_of(world.bridge_addresses().at(0).second);
  REQUIRE(::connect(host.fd, reinterpret_cast<const sockaddr*>(&to), sizeof(to)) == 0);
  const Frame ping = {0, 2, 'P', 4};
  REQUIRE(send_bytes(host, ping) == 4);
  ::shutdown(host.fd, 1);  // no more to send

  world.run_realtime(milliseconds(50));
  CHECK(read_some(host) == Frame{0, 2, 'R', 4});
}

TEST_CASE("an idle real-time session sleeps instead of spinning") {
  costar::Scenario scenario;
  scenario.machines.push_back({.name = "idle", .image = std::nullopt, .devices = {}});
  costar::Session session(scenario, {});
  const double cpu_start = cpu_seconds();
  session.run(milliseconds(300), true);
  while (session.status().running) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  CHECK(cpu_seconds() - cpu_start < 0.1);  // spinning would use ~0.3 s
}

TEST_CASE("a real-time run stops at a record from the host") {
  // A free port for the bridge.
  sockaddr_in local{};
  {
    Socket probe(SOCK_DGRAM);
    sockaddr_in any = address_of("127.0.0.1:0");
    REQUIRE(::bind(probe.fd, reinterpret_cast<const sockaddr*>(&any), sizeof(any)) == 0);
    socklen_t length = sizeof(local);
    REQUIRE(::getsockname(probe.fd, reinterpret_cast<sockaddr*>(&local), &length) == 0);
  }
  const std::string address = "127.0.0.1:" + std::to_string(ntohs(local.sin_port));
  costar::Session session(costar::parse_scenario(R"(
[[machine]]
name = "m"
devices = [{ name = "link", kind = "channel" }]
[[bridge]]
endpoint = "m.link"
kind = "udp"
local = ")" + address + R"("
)", "bridged.toml"), {});

  // Waiting when the run starts, so the first poll records it at 0 ns.
  Socket host(SOCK_DGRAM);
  const sockaddr_in to = address_of(address);
  REQUIRE(send_to(host, Frame{'p', 'i', 'n', 'g'}, to) == 4);
  session.run(milliseconds(15), true, costar::TraceMatch{.label = "rx"});
  CHECK(session.stopped().get().now == 0);
}

TEST_CASE("a session with host bridges refuses to seek") {
  costar::Session session(costar::parse_scenario(R"(
[[machine]]
name = "m"
devices = [{ name = "link", kind = "channel" }]
[[bridge]]
endpoint = "m.link"
kind = "udp"
local = "127.0.0.1:0"
)", "bridged.toml"), {});
  CHECK_THROWS_AS(session.seek(0), std::invalid_argument);
}

TEST_CASE("UDP bridges bind exclusively, and addresses are parsed strictly") {
  const auto first = costar::udp_link("127.0.0.1:0", "");
  CHECK_THROWS_AS(costar::udp_link(first->address(), ""), std::system_error);
  for (const char* bad : {"127.0.0.1:65536", "127.0.0.1:4294967296", "127.0.0.1:99999999999999999999",
                          "127.0.0.1:0junk", "127.0.0.1:-1", "127.0.0.1:", "localhost:80"}) {
    CHECK_THROWS_AS(costar::udp_link(bad, ""), std::invalid_argument);
  }
}

TEST_CASE("a raw TCP bridge is a byte stream, as a UART is") {
  World world;
  add_responder(world);
  world.bridge({0, "link"}, costar::tcp_listen_link("127.0.0.1:0", costar::Framing::Raw));

  Socket host(SOCK_STREAM);
  const sockaddr_in to = address_of(world.bridge_addresses().at(0).second);
  REQUIRE(::connect(host.fd, reinterpret_cast<const sockaddr*>(&to), sizeof(to)) == 0);
  const Frame ping = {'P', 6};  // no length prefix
  REQUIRE(send_bytes(host, ping) == 2);

  world.run_realtime(milliseconds(50));
  CHECK(read_some(host) == Frame{'R', 6});

  // Frames go out as they are, with no limit of 65535 bytes.
  world.machine(0).send("link", Frame(70'000, 'x'));
  world.run_realtime(milliseconds(60));
  size_t received = 0;
  for (Frame chunk; !(chunk = read_some(host)).empty();) received += chunk.size();
  CHECK(received == 70'000);
}

TEST_CASE("a stream link carries bytes both ways, and an escape byte ends its input") {
  int in[2], out[2];
  REQUIRE(make_pipe(in) == 0);
  REQUIRE(make_pipe(out) == 0);
  costar::StreamLink link(in[0], out[1], 0x1d);
  CHECK(link.receive().empty());  // nothing yet, and no blocking

  REQUIRE(::write(in[1], "ab\x1d" "cd", 5) == 5);
  CHECK(link.receive() == std::vector<Frame>{Frame{'a', 'b'}});
  CHECK(link.ended());
  CHECK(link.escaped());
  CHECK(link.receive().empty());  // what follows the escape is not read

  link.send(Frame{'h', 'i'});
  CHECK(link.written() == 2);
  char got[2] = {};
  CHECK(::read(out[0], got, 2) == 2);
  CHECK(std::string(got, 2) == "hi");

  // Without an escape byte, the input ends at its end of file.
  costar::StreamLink plain(out[0], in[1]);
  ::close(out[1]);
  CHECK(plain.receive().empty());
  CHECK(plain.ended());
  CHECK_FALSE(plain.escaped());
  for (const int fd : {in[0], in[1], out[0]}) ::close(fd);
}
