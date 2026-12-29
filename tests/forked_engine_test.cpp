// Sessions in processes of their own (costar/forked_engine.hpp): what comes out
// must be what a session in this process gives.  A program of its own, because
// ForkServer::start() must come before any thread.
#define DOCTEST_CONFIG_IMPLEMENT
#include <doctest/doctest.h>

#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "costar/forked_engine.hpp"
#include "costar/plant.hpp"
#include "costar/session.hpp"
#include "costar/session_engine.hpp"
#include "costar/target/hooks.hpp"
#include "costar/world.hpp"

using costar::ForkServer;
using costar::Input;
using costar::milliseconds;
using costar::Session;
using costar::Time;

namespace {

std::unique_ptr<ForkServer> server;

// A room whose temperature depends on every step so far.  It can't be saved.
class Room : public costar::Plant {
 public:
  void step(Time, costar::World& world) override {
    costar::Machine& machine = world.machine(0);
    noise_ = noise_ * 1103515245 + 12345;
    heat_ += (machine.devices().get<costar::Registers>("thermo").values[1] != 0 ? 7 : -5) + static_cast<int>(noise_ >> 16 & 3);
    machine.set_register("thermo", 0, static_cast<uint32_t>(heat_));
  }

 private:
  uint32_t noise_ = 1;
  int heat_ = 180;
};

// Ends its process, as firmware that crashes does.
class Crash : public costar::Plant {
 public:
  void step(Time now, costar::World&) override {
    if (now >= milliseconds(200)) ::raise(SIGKILL);
  }
};

// Never returns, as firmware in an endless loop.  A byte on file 3 tells.
class Hang : public costar::Plant {
 public:
  void step(Time, costar::World&) override {
    if (::write(3, "h", 1) != 1) return;
    volatile bool ever = true;
    while (ever) {
    }
  }
};

const costar::PlantFactories kPlants = {
    {"hang", [](const costar::PlantParams&, const costar::Scenario&) { return std::make_unique<Hang>(); }},
    {"room", [](const costar::PlantParams&, const costar::Scenario&) { return std::make_unique<Room>(); }},
    {"crash", [](const costar::PlantParams&, const costar::Scenario&) { return std::make_unique<Crash>(); }},
};

const std::string kRoom = R"(
[[machine]]
name = "thermostat"
image = "freertos_thermostat.so"
devices = [{ name = "thermo", kind = "registers" }, { name = "log", kind = "memory", size = 256 }]
[[plant]]
type = "room"
period_ms = 7
)";

const std::string kLinkNodes = R"(
[[machine]]
name = "initiator"
image = "freertos_link_node.so"
devices = [{ name = "link", kind = "channel", irq = 1 }, { name = "node", kind = "registers" }]
[[machine]]
name = "responder"
image = "freertos_link_node.so"
devices = [{ name = "link", kind = "channel", irq = 1 }, { name = "node", kind = "registers" }]
[[wire]]
endpoints = ["initiator.link", "responder.link"]
latency_ms = 2
[[input]]
target = "responder.node"
register = 0
value = 1
)";

const std::vector<std::filesystem::path> kImages = {std::filesystem::path(LINK_NODE).parent_path()};

std::unique_ptr<Session> in_this_process(const std::string& toml) {
  return std::make_unique<Session>(costar::parse_scenario(toml, "test.toml", kImages), kPlants);
}
std::unique_ptr<Session> in_its_own(const std::string& toml) {
  auto setup = std::make_shared<const costar::SessionSetup>(
      costar::SessionSetup{costar::parse_scenario(toml, "test.toml", kImages), kPlants});
  return std::make_unique<Session>(setup, server->engine({toml, "test.toml", kImages}));
}

costar::SessionStatus run(Session& session, Time until) {
  session.run(until);
  return session.stopped().get();
}

// Everything that a client can see of a session.
std::string seen(Session& session) {
  std::ostringstream out;
  const costar::SessionStatus status = session.status();
  out << status.now << ' ' << status.running << ' ' << status.trace_length << ' ' << status.error << '\n';
  for (const costar::MachineSnapshot& machine : session.inspect().machines) {
    out << machine.name << ' ' << machine.firmware << ' ' << machine.cpu_state << '\n';
    for (const costar::DeviceSnapshot& device : machine.devices) {
      out << ' ' << device.name << ' ' << device.queued_frames;
      for (const auto& [reg, value] : device.registers) out << ' ' << reg << '=' << value;
      for (const uint8_t byte : device.memory) out << std::format(" {:02x}", byte);
      out << '\n';
    }
    for (const costar::ThreadStack& thread : machine.threads) out << ' ' << thread.name << ' ' << thread.limit << '\n';
  }
  for (const costar::TraceRecord& r : session.read_trace(0, 1'000'000).records) {
    out << r.at << " m" << r.machine << ' ' << r.label << ' ' << r.value << ' ' << (r.text ? std::string(*r.text) : "") << '\n';
  }
  return out.str();
}

Input set_register(Time at, const char* device, uint32_t reg, uint32_t value) {
  return {.kind = Input::Kind::SetRegister, .at = at, .target = {0, device}, .reg = reg, .value = value};
}
Input reset(Time at, uint32_t machine) {
  return {.kind = Input::Kind::Power, .at = at, .target = {machine, ""}, .power = Input::Power::Reset};
}

// Runs `script` on both kinds of session, and compares what it writes down.
void same_on_both(const std::string& toml, const std::function<void(Session&, std::vector<std::string>&)>& script) {
  std::vector<std::string> here, there;
  script(*in_this_process(toml), here);
  script(*in_its_own(toml), there);
  REQUIRE(here.size() == there.size());
  for (size_t i = 0; i < here.size(); ++i) {
    CAPTURE(i);
    CHECK(here[i] == there[i]);
  }
}

}  // namespace

TEST_CASE("which scenarios gain by processes of their own") {
  const auto suits = [](const std::string& toml) { return ForkServer::suits(costar::parse_scenario(toml, "test.toml", kImages)); };
  CHECK(suits(kRoom));
  CHECK_FALSE(suits("[[machine]]\nname = \"a\"\n"));  // it can be saved
  CHECK_FALSE(suits(kLinkNodes + "[[bridge]]\nendpoint = \"initiator.link\"\nkind = \"pty\"\n"));
}

TEST_CASE("it only starts in a process without other threads") {
  std::thread([] {
    CHECK(ForkServer::start(kPlants) == nullptr);
  }).join();
}

TEST_CASE("a run, inputs and going back give the same as in one process") {
  same_on_both(kRoom, [](Session& s, std::vector<std::string>& log) {
    run(s, milliseconds(950));
    log.push_back(seen(s));
    s.input(set_register(milliseconds(1200), "thermo", 0, 50));
    run(s, milliseconds(2000));
    log.push_back(seen(s));
    for (const int at : {1500, 1100, 1000, 333, 5, 0}) {  // each drops what is later
      s.seek(milliseconds(at));
      log.push_back(seen(s));
    }
    s.input(reset(milliseconds(40), 0));
    run(s, milliseconds(700));
    log.push_back(seen(s));
    s.seek(milliseconds(650));
    log.push_back(seen(s));
    run(s, milliseconds(700));
    log.push_back(seen(s));
  });
}

TEST_CASE("a long run has points to go back to all along it") {
  // With a save point each second there are many times more than are kept.
  same_on_both(kRoom, [](Session& s, std::vector<std::string>& log) {
    for (int at = 1000; at <= 40'000; at += 1000) {
      run(s, milliseconds(at));
      s.save_point();
    }
    for (int at = 39'999; at > 0; at -= 5'714) {
      s.seek(milliseconds(at));
      log.push_back(seen(s));
      run(s, milliseconds(at + 90));
      log.push_back(seen(s));
    }
  });
}

TEST_CASE("save points come back as often as wanted, whatever happened since") {
  same_on_both(kLinkNodes, [](Session& s, std::vector<std::string>& log) {
    run(s, milliseconds(11));
    s.input(reset(milliseconds(14), 1));  // queued, and part of the point
    const uint64_t early = s.save_point();
    run(s, milliseconds(16));
    s.input(set_register(milliseconds(16), "node", 5, 9));  // for now, not applied yet
    const uint64_t late = s.save_point();
    for (const uint64_t point : {late, early, early}) {
      s.restore_point(point);
      log.push_back(seen(s));
      s.input(set_register(milliseconds(20), "node", 7, static_cast<uint32_t>(log.size())));
      run(s, milliseconds(40));
      log.push_back(seen(s));
    }
    // From before the late point, forward to it.
    s.seek(milliseconds(2));
    s.restore_point(late);
    log.push_back(seen(s));
  });
}

TEST_CASE("a point of another branch isn't gone to from a process of this one") {
  same_on_both(kRoom, [](Session& s, std::vector<std::string>& log) {
    run(s, milliseconds(100));
    const uint64_t fork = s.save_point();
    run(s, milliseconds(200));
    s.input(set_register(0, "thermo", 5, 77));
    run(s, milliseconds(500));
    const uint64_t with_input = s.save_point();
    log.push_back(seen(s));
    s.restore_point(fork);
    run(s, milliseconds(400));
    s.save_point();  // kept, later than the input and without it
    s.restore_point(with_input);
    log.push_back(seen(s));
  });
}

TEST_CASE("a clone goes on by itself, also when its original is gone") {
  same_on_both(kRoom, [](Session& s, std::vector<std::string>& log) {
    s.input(set_register(milliseconds(300), "thermo", 0, 400));
    run(s, milliseconds(250));
    const uint64_t point = s.save_point();
    run(s, milliseconds(280));
    std::unique_ptr<Session> clone = s.clone();
    log.push_back(seen(*clone));
    clone->input(set_register(milliseconds(310), "thermo", 0, 90));
    run(*clone, milliseconds(1000));
    run(s, milliseconds(1000));
    log.push_back(seen(*clone));
    log.push_back(seen(s));
    std::unique_ptr<Session> second = clone->clone();
    clone->close();
    second->seek(milliseconds(305));
    log.push_back(seen(*second));
    s.close();
    CHECK_THROWS_AS(second->restore_point(point), std::invalid_argument);  // the original's
    run(*second, milliseconds(500));
    log.push_back(seen(*second));
  });
}

TEST_CASE("runs stop at records, and pause") {
  same_on_both(kLinkNodes, [](Session& s, std::vector<std::string>& log) {
    s.run({.stop_on = {{.machine = 1, .label = "got_ping", .value = 2}}});
    s.stopped().get();
    log.push_back(seen(s));
    s.run({.stop_on = {{.label = "rx", .device = "link", .contains = {'R', 3}}, {.label = "nothing"}}});
    s.stopped().get();
    log.push_back(seen(s));
    run(s, costar::kNever);  // until nothing is left to happen
    log.push_back(seen(s));
  });
  const auto session = in_its_own(kRoom);
  session->run(costar::kNever);
  const costar::SessionStatus paused = session->pause();
  CHECK_FALSE(paused.running);
  CHECK(session->status().now == paused.now);
}

TEST_CASE("what is done where a run came to a symbol is part of that point") {
  // A target binary beside an image whose state is only in its process.
  const std::string mixed = kRoom + "[[machine]]\nname = \"mcu\"\nboard = \"hifive1\"\nimage = \"" TOOLING_ELF "\"\nlog_calls = \"print\"\n";
  same_on_both(mixed, [](Session& s, std::vector<std::string>& log) {
    const auto run_to = [&](const char* symbol) {
      s.run_to(1, symbol, milliseconds(100));
      const costar::SessionStatus status = s.stopped().get();
      CHECK(status.at_symbol);
      log.push_back(seen(s));
      return status.now;
    };
    const auto print = [](const char* name) {
      costar::target::Hook hook{.what = {"print"}, .name = name};
      return Input{.kind = Input::Kind::AddHook, .at = 0, .target = {1, ""}, .hook = std::make_shared<const costar::target::Hook>(hook)};
    };
    const Time first = run_to("print");
    run(s, first);  // there already
    const uint64_t before = s.save_point();
    s.input(print("one"));
    const uint64_t early = s.save_point();
    run(s, first + 1000);
    run(s, milliseconds(20));
    s.save_point();
    for (const uint64_t point : {early, before}) {
      s.restore_point(point);
      CHECK(s.status().at_symbol);
      log.push_back(seen(s));
      s.input(print("two"));
      run(s, milliseconds(21));
      log.push_back(seen(s));
      s.restore_point(point);
      s.seek(s.status().now);
      CHECK(s.status().at_symbol);
      s.input({.kind = Input::Kind::ReturnFromCall, .at = 0, .target = {1, ""}, .result = 3});
      run(s, milliseconds(21));
      log.push_back(seen(s));
    }
  });
}

TEST_CASE("the time of a stop is before that stop, in every branch of a run") {
  const std::string mixed = kRoom + "[[machine]]\nname = \"mcu\"\nboard = \"hifive1\"\nimage = \"" TOOLING_ELF "\"\n"
                                    "[[hook]]\nmachine = \"mcu\"\ncall = \"print\"\nname = \"there\"\n";
  same_on_both(mixed, [](Session& s, std::vector<std::string>& log) {
    const auto run_to_print = [&] {
      s.run_to(1, "print", milliseconds(100));
      const costar::SessionStatus status = s.stopped().get();
      CHECK(status.at_symbol);
      log.push_back(seen(s));
      return status.now;
    };
    const auto told = [&] {  // a record shows once time has passed it
      run(s, s.status().now + 1000);
      log.push_back(seen(s));
      return log.back().find("there: print") != std::string::npos;
    };
    const uint64_t start = s.save_point();
    const Time stop = run_to_print();
    const uint64_t there = s.save_point();
    CHECK(told());
    s.seek(stop);
    CHECK_FALSE(s.status().at_symbol);
    s.input({.kind = Input::Kind::RemoveHook, .at = 0, .target = {1, ""}, .symbol = "there"});
    run_to_print();
    const uint64_t without = s.save_point();
    CHECK_FALSE(told());
    const uint64_t later = s.save_point();
    s.restore_point(start);  // and to the stop in another branch, which had no input just before it
    run_to_print();
    const uint64_t other = s.save_point();
    CHECK(told());
    s.restore_point(without);
    CHECK(s.status().at_symbol);
    CHECK_FALSE(told());
    s.restore_point(other);
    s.restore_point(later);
    CHECK_FALSE(told());
    s.restore_point(there);
    CHECK(s.status().at_symbol);
    CHECK(told());
  });
}

TEST_CASE("variables are read and changed") {
  same_on_both(kLinkNodes, [](Session& s, std::vector<std::string>& log) {
    run(s, milliseconds(5));
    const auto read = [&] { log.push_back(std::to_string(s.read_variable(0, "xLink").at(0))); };
    read();
    s.input({.kind = Input::Kind::WriteVariable, .at = 0, .target = {0, ""}, .data = {1, 0, 0, 0}, .symbol = "xLink"});
    run(s, milliseconds(6));
    read();
    s.seek(milliseconds(4));
    read();
  });
}

TEST_CASE("errors are the same ones") {
  const auto message = [](const std::function<void()>& f) -> std::string {
    try {
      f();
    } catch (const std::invalid_argument& error) {
      return std::string("invalid: ") + error.what();
    } catch (const std::exception& error) {
      return error.what();
    }
    return "none";
  };
  same_on_both(kRoom, [&](Session& s, std::vector<std::string>& log) {
    log.push_back(message([&] { s.read_variable(0, "nonsense"); }));
    log.push_back(message([&] { s.input(set_register(0, "nonsense", 0, 0)); }));
    log.push_back(message([&] { s.restore_point(12345); }));
    log.push_back(message([&] { s.read_registers(0); }));
    run(s, milliseconds(100));
    log.push_back(seen(s));  // and they do no harm
  });
  CHECK(message([&] { in_its_own("[[machine]]\nname = \"a\"\nimage = \"missing.so\"\n"); }) != "none");
}

TEST_CASE("a crash ends only its session") {
  std::string toml = kRoom;
  toml.replace(toml.find("\"room\""), 6, "\"crash\"");
  const auto doomed = in_its_own(toml);
  const auto other = in_its_own(kRoom);
  run(*doomed, milliseconds(100));
  run(*other, milliseconds(100));
  const costar::SessionStatus status = run(*doomed, milliseconds(300));
  CHECK_FALSE(status.running);
  CHECK(status.error.find("process ended") != std::string::npos);
  CHECK_THROWS(doomed->inspect());
  CHECK(run(*other, milliseconds(300)).now == milliseconds(300));
}

TEST_CASE("no process is left behind") {
  // The last holder of a pipe's end closes it by ending.
  int ends[2];
  REQUIRE(::pipe(ends) == 0);
  // The threads of the sessions above have ended, but may be listed a little longer.
  auto own = ForkServer::start(kPlants);
  for (int i = 0; i < 1000 && !own; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    own = ForkServer::start(kPlants);
  }
  REQUIRE(own);
  ::close(ends[1]);
  {
    const std::string toml = kRoom;
    auto setup = std::make_shared<const costar::SessionSetup>(
        costar::SessionSetup{costar::parse_scenario(toml, "test.toml", kImages), kPlants});
    Session session(setup, own->engine({toml, "test.toml", kImages}));
    run(session, milliseconds(500));
    session.save_point();
    const auto clone = session.clone();
    session.seek(milliseconds(200));
    run(*clone, milliseconds(600));
  }
  own.reset();
  char byte;
  CHECK(::read(ends[0], &byte, 1) == 0);
  ::close(ends[0]);
}

// What the test below starts, and kills.
int hang() {
  server = ForkServer::start(kPlants);
  std::string toml = kRoom;
  toml.replace(toml.find("\"room\""), 6, "\"hang\"");
  const auto session = in_its_own(toml);
  run(*session, milliseconds(100));
  return 0;
}

TEST_CASE("a session that hangs ends with a server that is killed") {
  int ends[2];
  REQUIRE(::pipe(ends) == 0);
  const pid_t child = ::fork();
  if (child == 0) {
    ::dup2(ends[1], 3);
    ::closefrom(4);
    ::execl("/proc/self/exe", "costar_fork_tests", "--hang", nullptr);
    ::_exit(1);
  }
  ::close(ends[1]);
  const auto read_byte = [&] {  // 1: one came, 0: all processes that could write one have ended
    pollfd ready{.fd = ends[0], .events = POLLIN, .revents = 0};
    char byte;
    return ::poll(&ready, 1, 20'000) == 1 ? ::read(ends[0], &byte, 1) : -1;
  };
  CHECK(read_byte() == 1);
  ::kill(child, SIGKILL);
  ::waitpid(child, nullptr, 0);
  CHECK(read_byte() == 0);
  ::close(ends[0]);
}

int main(int argc, char** argv) {
  if (argc == 2 && std::string(argv[1]) == "--hang") return hang();
  server = ForkServer::start(kPlants);
  if (!server) {  // on this system, or with a sanitizer that has a thread of its own
    std::puts("SKIP: this process can't be split");
    return 0;
  }
  doctest::Context context(argc, argv);
  const int result = context.run();
  server.reset();
  return result;
}
