#pragma once

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "costar/scenario.hpp"
#include "costar/session_engine.hpp"

namespace costar {

// Sessions whose worlds are in processes of their own.
//
// An image built for the host can't be saved: its threads' stacks and its data
// are this process' memory, full of addresses.  But a process can be split in
// two, and one half kept as it is: a keyframe.  To go back, the kept half is
// split again, and one of these runs on.
//
// Only a process with one thread can be split safely (another thread's locks
// would stay locked for ever), and a server has many.  So the server starts
// this before it has any: one process that waits, and from which each session
// gets one.  The session's thread in the server sends it what it is asked.
//
// What costar computes is the same as in one process: the same code runs from
// the same inputs.  A crash of the firmware ends only its session.
class ForkServer {
 public:
  // nullptr: not on this system, or this process has other threads already.
  static std::unique_ptr<ForkServer> start(PlantFactories plants, const BoardSource& boards = board_files());
  ~ForkServer();
  ForkServer(const ForkServer&) = delete;
  ForkServer& operator=(const ForkServer&) = delete;

  // What parse_scenario() takes.
  struct Text {
    std::string toml;
    std::string path;
    std::vector<std::filesystem::path> image_dirs;
  };
  // Whether a session of `scenario` gains by it (a machine runs an image built
  // for the host) and can have it (nothing in it is outside the process, as a
  // host bridge is, or QEMU).
  static bool suits(const Scenario& scenario);
  // For Session: an engine of the scenario that `text` describes.
  SessionEngine::Maker engine(Text text);

 private:
  ForkServer(int socket, int process) : socket_(socket), process_(process) {}
  [[maybe_unused]] int socket_;   // to the process that waits
  [[maybe_unused]] int process_;  // its number
};

}  // namespace costar
