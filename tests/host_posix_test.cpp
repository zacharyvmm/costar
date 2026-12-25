// Host bridges that only POSIX systems have.
#include <doctest/doctest.h>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>

#include "costar/world.hpp"

using costar::DeviceKind;
using costar::Frame;
using costar::milliseconds;
using costar::World;

TEST_CASE("a TAP bridge without the rights to the interface fails clearly") {
#ifdef __linux__
  CHECK_THROWS_AS(costar::tap_link("costar-test0"), std::system_error);
#else
  CHECK_THROWS_WITH(costar::tap_link("costar-test0"), doctest::Contains("TAP bridges need Linux"));
#endif
}

TEST_CASE("a pty bridge is a terminal that programs can attach to, leave, and attach to again") {
  const std::filesystem::path dir = std::filesystem::temp_directory_path() / ("costar-pty-" + std::to_string(::getpid()));
  std::filesystem::create_directories(dir);
  const std::filesystem::path link = dir / "uart";
  {
    World world;
    world.add_machine(LINK_NODE, {{.name = "link", .kind = DeviceKind::Channel, .irq = 1},
                                  {.name = "node", .kind = DeviceKind::Registers}})
        .set_register("node", 0, 1);
    world.bridge({0, "link"}, costar::pty_link(link.string()));
    const std::string path = world.bridge_addresses().at(0).second;
    CHECK(path.starts_with("/dev/"));
    CHECK(std::filesystem::read_symlink(link) == path);

    for (const uint8_t n : {1, 2}) {
      const int terminal = ::open(link.c_str(), O_RDWR | O_NOCTTY);
      REQUIRE(terminal >= 0);
      CHECK(::isatty(terminal) == 1);
      termios mode{};
      REQUIRE(::tcgetattr(terminal, &mode) == 0);
      CHECK((mode.c_lflag & (ICANON | ECHO)) == 0);  // raw: bytes as they come, no echo
      const uint8_t ping[2] = {'P', n};
      REQUIRE(::write(terminal, ping, 2) == 2);
      world.run_realtime(world.now() + milliseconds(50));
      pollfd p{terminal, POLLIN, 0};
      REQUIRE(::poll(&p, 1, 1000) == 1);
      uint8_t reply[2] = {};
      CHECK(::read(terminal, reply, 2) == 2);
      CHECK(Frame(reply, reply + 2) == Frame{'R', n});
      ::close(terminal);  // the program leaves
    }

    // Output with nobody attached doesn't block the simulation.
    for (int i = 0; i < 100; ++i) world.machine(0).send("link", Frame(4096, 'x'));
    world.run_realtime(world.now() + milliseconds(5));
  }
  CHECK_FALSE(std::filesystem::exists(std::filesystem::symlink_status(link)));  // removed with the pty

  // A stale link from an earlier run is replaced; a file is never.
  std::filesystem::create_symlink("/nonexistent", link);
  CHECK(costar::pty_link(link.string())->address() != "");
  CHECK_FALSE(std::filesystem::exists(std::filesystem::symlink_status(link)));
  std::ofstream(link) << "mine";
  CHECK_THROWS_WITH(costar::pty_link(link.string()), doctest::Contains("is not a symbolic link"));
  CHECK(std::filesystem::is_regular_file(link));
  std::filesystem::remove_all(dir);
}
