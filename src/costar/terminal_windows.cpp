#include "costar/terminal.hpp"

#include <windows.h>

#include <atomic>

namespace costar::cli {

namespace {

std::atomic<bool> g_stop{false};

struct ConsoleModes {
  DWORD input = 0;
  DWORD output = 0;
};
ConsoleModes g_saved;
std::atomic<bool> g_terminal_raw{false};
bool g_output_is_console = false;

// Windows calls it on a thread of its own.  False: end the process, as
// without a handler.
BOOL WINAPI on_stop_request(DWORD) {
  const bool first = !g_stop.exchange(true);
  if (!first) restore_terminal();
  return first ? TRUE : FALSE;
}

HANDLE input() { return GetStdHandle(STD_INPUT_HANDLE); }
HANDLE output() { return GetStdHandle(STD_OUTPUT_HANDLE); }

}  // namespace

StopSignals::StopSignals() { SetConsoleCtrlHandler(on_stop_request, TRUE); }

StopSignals::~StopSignals() {
  SetConsoleCtrlHandler(on_stop_request, FALSE);
  g_stop = false;
}

bool StopSignals::raised() { return g_stop; }

// Windows has no SIGPIPE: such a write just fails.
RawInput::RawInput() : terminal_(GetConsoleMode(input(), &g_saved.input) != 0) {
  if (!terminal_) return;
  g_output_is_console = GetConsoleMode(output(), &g_saved.output) != 0;
  g_terminal_raw = true;
  SetConsoleMode(input(), ENABLE_VIRTUAL_TERMINAL_INPUT);
  if (g_output_is_console) SetConsoleMode(output(), ENABLE_PROCESSED_OUTPUT | ENABLE_WRAP_AT_EOL_OUTPUT |
                                                        ENABLE_VIRTUAL_TERMINAL_PROCESSING);
}

RawInput::~RawInput() {
  restore_terminal();
  g_terminal_raw = false;
}

void restore_terminal() noexcept {
  if (!g_terminal_raw) return;
  SetConsoleMode(input(), g_saved.input);
  if (g_output_is_console) SetConsoleMode(output(), g_saved.output);
}

}  // namespace costar::cli
