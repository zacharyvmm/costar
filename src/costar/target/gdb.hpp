#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/debug_target.hpp"

namespace costar::target {

// GDB's remote serial protocol, for a system of any architecture:
//
//   (gdb) target remote :3333
//
// Registers, memory (peripherals too, without side effects), breakpoints,
// watchpoints, stepping and continuing, backwards too if the target can, and
// `monitor` commands for virtual time (`monitor help`).
//
// Each core of the chip is a thread, numbered from 1 in board order.  They stop
// together, and while one steps the others go on.
//
// Virtual time stands still while the system is stopped, and where a stop or
// a step ends doesn't depend on the debugger: only Ctrl-C lands anywhere.
//
// Firmware that ends with a failure, or because a model can't do what it asked,
// stops once with SIGABRT, to be looked at; going on ends the program.
class GdbSession {
 public:
  // The connection to the debugger.
  class Line {
   public:
    virtual void write(std::string_view bytes) = 0;
    // What has arrived, waiting for something if `wait`; nullopt: it hung up.
    virtual std::optional<std::string> read(bool wait) = 0;

   protected:
    ~Line() = default;
  };
  enum class End { Detached, Killed, HungUp };

  GdbSession(DebugTarget& target, Line& line) : target_(target), line_(line) {}
  // Answer the debugger until it leaves.  Its breakpoints are gone after that.
  End serve();

 private:
  struct Watchpoint {
    uint32_t address, size;
    Core::Watch kind;
    auto operator<=>(const Watchpoint&) const = default;
  };
  // Why the system is not running.
  enum class Why { Attached, Stepped, Breakpoint, Interrupted, PastBegins, Failed, Ended };

  std::optional<std::string> next_packet();
  bool receive(bool wait);
  void send(std::string_view packet);
  // The answer to a packet; empty for one that isn't supported.
  std::string answer(std::string_view packet);
  std::string query(std::string_view packet);
  std::string resume(std::string_view actions);

  std::string read_registers();
  std::string write_registers(std::string_view hex);
  std::string read_register(std::string_view arguments);
  std::string write_register(std::string_view arguments);
  std::string read_memory(std::string_view arguments);
  std::string write_memory(std::string_view arguments, bool binary);
  std::string change_breakpoint(char type, std::string_view arguments, bool on);
  std::string description() const;  // target.xml
  std::string threads() const;
  std::optional<size_t> thread_named(std::string_view thread) const;
  std::string select(char what, std::string_view thread);
  std::string monitor(const std::string& command);

  Why run_on();
  Why step();
  Why step_back();
  Why step_range(uint32_t begin, uint32_t end);
  Why after(System::Stop stop);
  bool interrupted();
  std::string stop_reply();
  void remove_breakpoints();

  Core& core() const { return target_.system().core(thread_); }

  DebugTarget& target_;
  Line& line_;
  std::string input_;
  bool hung_up_ = false;
  bool acknowledges_ = true;
  bool names_breakpoints_ = false;  // GDB knows the swbreak and hwbreak stop reasons
  Why stopped_ = Why::Attached;
  size_t thread_ = 0;  // the core that the debugger looks at, or that stopped
  std::optional<size_t> steps_;  // the one that it wants to step, if it said so
  bool failure_shown_ = false;
  std::set<uint32_t> software_, hardware_;
  std::set<Watchpoint> watchpoints_;
  std::optional<End> end_;
};

// Waits for debuggers on a TCP port of this computer only.
class GdbServer {
 public:
  explicit GdbServer(uint16_t port);  // 0: any that is free
  ~GdbServer();
  GdbServer(const GdbServer&) = delete;
  GdbServer& operator=(const GdbServer&) = delete;

  uint16_t port() const { return port_; }
  // Wait for one debugger and serve it.
  GdbSession::End serve(DebugTarget& target);

 private:
  struct Listener;
  std::unique_ptr<Listener> listener_;
  uint16_t port_;
};

}  // namespace costar::target
