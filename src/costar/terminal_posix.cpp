#include "costar/terminal.hpp"

#include <termios.h>
#include <unistd.h>

#include <csignal>
#include <cstddef>
#include <iterator>

namespace costar::cli {

namespace {

constexpr int kStopSignals[] = {SIGINT, SIGTERM, SIGHUP};
struct sigaction g_saved_stops[std::size(kStopSignals)];
struct sigaction g_saved_pipe;
volatile sig_atomic_t g_stop_signal = 0;

termios g_saved_terminal;
volatile sig_atomic_t g_terminal_raw = 0;

extern "C" void on_stop_signal(int signal) {
  if (g_stop_signal != 0) {
    restore_terminal();
    std::signal(signal, SIG_DFL);
    std::raise(signal);
  }
  g_stop_signal = signal;
}

void handle(int signal, void (*handler)(int), struct sigaction* saved) {
  struct sigaction action{};
  action.sa_handler = handler;
  sigemptyset(&action.sa_mask);
  sigaction(signal, &action, saved);
}

}  // namespace

StopSignals::StopSignals() {
  for (size_t i = 0; i < std::size(kStopSignals); ++i) handle(kStopSignals[i], on_stop_signal, &g_saved_stops[i]);
}

StopSignals::~StopSignals() {
  for (size_t i = 0; i < std::size(kStopSignals); ++i) sigaction(kStopSignals[i], &g_saved_stops[i], nullptr);
  g_stop_signal = 0;
}

bool StopSignals::raised() { return g_stop_signal != 0; }

RawInput::RawInput() : terminal_(isatty(STDIN_FILENO) == 1) {
  handle(SIGPIPE, SIG_IGN, &g_saved_pipe);
  if (!terminal_ || tcgetattr(STDIN_FILENO, &g_saved_terminal) != 0) return;
  termios raw = g_saved_terminal;
  cfmakeraw(&raw);
  raw.c_oflag |= OPOST | ONLCR;
  g_terminal_raw = 1;
  tcsetattr(STDIN_FILENO, TCSANOW, &raw);
}

RawInput::~RawInput() {
  restore_terminal();
  g_terminal_raw = 0;
  sigaction(SIGPIPE, &g_saved_pipe, nullptr);
}

void restore_terminal() noexcept {
  if (g_terminal_raw) tcsetattr(STDIN_FILENO, TCSANOW, &g_saved_terminal);
}

}  // namespace costar::cli
