#pragma once

// The terminal and the signals that end a run, for `costar run` in real time.
// terminal_posix.cpp and terminal_windows.cpp implement it.  Their state is
// the process's, as a terminal and signals are.
namespace costar::cli {

// While a real-time run (bridges, a console) lasts, the first request to end
// it (SIGINT, SIGTERM or SIGHUP; on Windows Ctrl-C, Ctrl-Break or closing the
// console) ends it as its end time would: the trace is written, bridges are
// closed (a pty's link removed) and expectations are checked.  A second one
// ends the process.
class StopSignals {
 public:
  StopSignals();
  ~StopSignals();
  StopSignals(const StopSignals&) = delete;
  StopSignals& operator=(const StopSignals&) = delete;

  static bool raised();
};

// Standard input for a console: if it is a terminal, it goes into raw mode,
// so that keys reach the firmware as typed (Ctrl-C included, as a byte),
// without local echo; output still starts a new line at '\n'.  It is put
// back afterwards.  Meanwhile, writing to a standard output whose reader has
// gone fails (as at the end of the input) rather than end the process with
// the terminal still raw.
class RawInput {
 public:
  RawInput();
  ~RawInput();
  RawInput(const RawInput&) = delete;
  RawInput& operator=(const RawInput&) = delete;

  bool terminal() const { return terminal_; }

 private:
  bool terminal_;
};

// Put back a terminal that a RawInput has put in raw mode.  Safe in a signal
// handler, and on any thread.
void restore_terminal() noexcept;

}  // namespace costar::cli
