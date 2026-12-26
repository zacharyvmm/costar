#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "costar/devices.hpp"
#include "costar/qemu/process.hpp"
#include "costar/qemu/spec.hpp"
#include "costar/time.hpp"

struct costar_qemu_report;

namespace costar::qemu {

// Where qemu-system-<system> is: `binary`, or else in $COSTAR_QEMU_DIR, or
// else in $PATH.  Throws if it isn't there.
std::filesystem::path find_binary(const Spec& spec);

// A machine that runs in a QEMU process of its own (which ends with the thread
// that switched the power on, at the latest), held to the virtual time
// it is given.  It has its power switched on and off, as a board has.
//
// Time.  The guest executes an instruction every 2^icount_shift ns, and skips
// to its next timer while its CPUs are idle, in no real time.  run() stops it
// at `horizon`, before the first instruction that would start later.
//
// What the guest sends leaves at a settling point: when all CPUs go idle, or
// after each `quantum` of execution without that.  Its disk and network
// requests finish at settling points too.  Those depend on virtual time only,
// so a run repeats exactly however busy the host is, and wherever run() is
// told to stop.  A shorter quantum means frames leave sooner after a busy
// guest sent them, and more work for the host.
//
// Errors (QEMU isn't there, refuses its arguments, crashes, or doesn't answer
// in time) throw std::runtime_error with what QEMU said.
class Board {
 public:
  Board(Spec spec, std::string name);  // copies the writable drives; powered off
  ~Board();
  Board(const Board&) = delete;
  Board& operator=(const Board&) = delete;

  struct Output {
    size_t attachment;  // its position in the spec
    Frame frame;        // Gpio: empty
    uint32_t levels = 0;  // Gpio: every output line's level (bit n: line n)
  };
  enum class Ending { PowerOff, Reset, Panic };

  void power_on(Time now);
  void power_off();
  bool powered() const { return process_ != nullptr; }

  // The virtual time the guest has reached.
  Time now() const { return now_; }
  // It's on, and hasn't ended itself.
  bool alive() const { return powered() && !ending_; }
  // It does nothing before this, unless something reaches it: now(), or,
  // asleep, when its next timer is due (kNever: it has none).
  Time next_event() const { return next_event_; }
  // Since when all its CPUs wait for an interrupt, with nothing outstanding.
  std::optional<Time> asleep_since() const {
    return next_event_ > now_ ? std::optional(asleep_since_) : std::nullopt;
  }
  Time quantum() const { return spec_.quantum; }
  // Run to `horizon` (not before now()), or until it sends something or ends:
  // then now() says when that was.
  void run(Time horizon);
  // How the guest ended itself, if it did.  It stays off until power_on().
  std::optional<Ending> ending() const { return ending_; }

  // What it sent, all at now().
  std::vector<Output> take_outputs() { return std::exchange(outputs_, {}); }
  bool has_outputs() const { return !outputs_.empty(); }
  // These reach the guest at now().
  void send(size_t attachment, const Frame& frame);
  void set_levels(size_t attachment, uint32_t levels);

  // How many settling points there were since power-on, and a hash of their
  // times: runs that executed alike have the same.
  uint64_t settling_points() const { return settling_points_; }
  uint64_t fingerprint() const { return fingerprint_; }

 private:
  std::vector<std::string> command(const std::filesystem::path& plugin, int socket, std::vector<Fd>& inherited) const;
  void queue_input(size_t attachment, const uint8_t* data, size_t size);
  // Send a grant, and wait for the report that answers it.
  void exchange(Time horizon);
  void read_report();
  void write_all(const void* data, size_t size);
  void read_all(void* data, size_t size);
  [[noreturn]] void fail(const std::string& what);

  const Spec spec_;
  const std::string name_;  // for made-up MAC addresses
  std::vector<Fd> drives_;
  std::unique_ptr<Process> process_;
  Fd socket_;
  std::vector<uint8_t> inputs_;  // records for the next grant
  std::vector<Output> outputs_;
  Time powered_on_at_ = 0;
  Time now_ = 0;
  Time next_event_ = 0;
  Time asleep_since_ = 0;
  std::optional<Ending> ending_;
  uint64_t settling_points_ = 0;
  uint64_t fingerprint_ = 0;
};

}  // namespace costar::qemu
