// winsock2.h, which host_os.hpp includes, must come before windows.h.
#include "costar/host_os.hpp"

#include <windows.h>

#include <io.h>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <system_error>

#include "costar/host.hpp"

namespace costar::host_os {

namespace {

// Winsock is started once, and stopped with the process.
void start_winsock() {
  static const int error = [] {
    WSADATA data;
    return WSAStartup(MAKEWORD(2, 2), &data);
  }();
  if (error != 0) fail("start Winsock", error);
}

SocketHandle set_up(SocketHandle socket) {
  u_long non_blocking = 1;
  if (socket == kNoSocket) return kNoSocket;
  SetHandleInformation(reinterpret_cast<HANDLE>(socket), HANDLE_FLAG_INHERIT, 0);
  if (ioctlsocket(socket, FIONBIO, &non_blocking) == 0) return socket;
  const int error = last_error();
  closesocket(socket);
  WSASetLastError(error);
  return kNoSocket;
}

timeval time_limit(int wait_ms) {
  timeval limit{};
  limit.tv_sec = wait_ms / 1000;
  limit.tv_usec = wait_ms % 1000 * 1000;
  return limit;
}

HANDLE handle_of(int fd) { return reinterpret_cast<HANDLE>(_get_osfhandle(fd)); }

// The keys typed so far, as UTF-8.  A console's handle says it is ready for
// any event (a window that changed size, a key released), and ReadFile() then
// waits for a key, so the events are read one by one.
ReadResult read_console(HANDLE console, size_t most) {
  static wchar_t high_surrogate = 0;  // of a character whose other half comes later
  ReadResult result;
  DWORD waiting = 0;
  while (result.bytes.size() + 4 <= most && GetNumberOfConsoleInputEvents(console, &waiting) && waiting > 0) {
    INPUT_RECORD event;
    DWORD count = 0;
    if (!ReadConsoleInputW(console, &event, 1, &count) || count == 0) break;
    const KEY_EVENT_RECORD& key = event.Event.KeyEvent;
    if (event.EventType != KEY_EVENT || !key.bKeyDown || key.uChar.UnicodeChar == 0) continue;
    wchar_t text[2] = {high_surrogate, key.uChar.UnicodeChar};
    if (IS_HIGH_SURROGATE(text[1])) {
      high_surrogate = text[1];
      continue;
    }
    const wchar_t* first = high_surrogate != 0 ? text : text + 1;
    high_surrogate = 0;
    char utf8[8];
    const int length = WideCharToMultiByte(CP_UTF8, 0, first, static_cast<int>(text + 2 - first), utf8, sizeof(utf8),
                                           nullptr, nullptr);
    for (WORD repeat = 0; repeat < std::max<WORD>(key.wRepeatCount, 1); ++repeat) {
      result.bytes.insert(result.bytes.end(), utf8, utf8 + length);
    }
  }
  return result;
}

}  // namespace

SocketHandle open_socket(int type) {
  start_winsock();
  const SocketHandle socket = set_up(::socket(AF_INET, type, 0));
  if (type == SOCK_DGRAM && socket != kNoSocket) {
    // As elsewhere, a datagram that nobody received doesn't fail the next receive.
    constexpr DWORD kReportUnreachable = _WSAIOW(IOC_VENDOR, 12);  // SIO_UDP_CONNRESET, which MinGW's headers lack
    BOOL report = FALSE;
    DWORD returned = 0;
    WSAIoctl(socket, kReportUnreachable, &report, sizeof(report), nullptr, 0, &returned, nullptr, nullptr);
  }
  return socket;
}

SocketHandle accept_socket(SocketHandle listener) { return set_up(::accept(listener, nullptr, nullptr)); }

void close_socket(SocketHandle socket) noexcept { closesocket(socket); }

// Windows lets a listener do that anyway.  SO_REUSEADDR would let another
// program take the address over; this option forbids it.
void allow_rebind(SocketHandle socket) {
  const BOOL on = TRUE;
  setsockopt(socket, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char*>(&on), sizeof(on));
}

int last_error() { return WSAGetLastError(); }
bool interrupted(int error) { return error == WSAEINTR; }
bool would_block(int error) { return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS; }
void fail(const std::string& what, int error) { throw std::system_error(error, std::system_category(), what); }

// select(), as WSAPoll() doesn't report a failed connection on older systems.
bool writable(SocketHandle socket, int wait_ms) {
  fd_set can_write, failed;
  FD_ZERO(&can_write);
  FD_ZERO(&failed);
  FD_SET(socket, &can_write);
  FD_SET(socket, &failed);
  const timeval limit = time_limit(wait_ms);
  return ::select(0, nullptr, &can_write, &failed, wait_ms < 0 ? nullptr : &limit) > 0;
}

bool readable(SocketHandle socket, int wait_ms) {
  fd_set can_read;
  FD_ZERO(&can_read);
  FD_SET(socket, &can_read);
  const timeval limit = time_limit(wait_ms);
  return ::select(0, &can_read, nullptr, nullptr, wait_ms < 0 ? nullptr : &limit) > 0;
}

ReadResult read_available(int fd, size_t most) {
  const HANDLE input = handle_of(fd);
  DWORD mode = 0;
  if (GetConsoleMode(input, &mode)) return read_console(input, most);
  if (GetFileType(input) == FILE_TYPE_PIPE) {
    DWORD waiting = 0;
    if (!PeekNamedPipe(input, nullptr, 0, nullptr, &waiting, nullptr)) {
      const DWORD error = GetLastError();
      if (error == ERROR_BROKEN_PIPE) return {.ended = true};  // the writer has gone
      throw std::runtime_error("cannot read input from this pipe without waiting (Windows error " +
                               std::to_string(error) + "): use a file or a console");
    }
    if (waiting == 0) return {};
  }
  Frame buffer(most);
  DWORD count = 0;
  if (!ReadFile(input, buffer.data(), static_cast<DWORD>(buffer.size()), &count, nullptr) || count == 0) {
    return {.ended = true};
  }
  buffer.resize(count);
  return {.bytes = std::move(buffer)};
}

// Windows can't say whether a write to a pipe or a console will wait, so this
// one may, without a limit: a run whose output nobody reads then ends at the
// second Ctrl-C (terminal.hpp), not at the first.
ptrdiff_t write_some(int fd, const uint8_t* data, size_t size, int /*wait_ms*/) {
  DWORD count = 0;
  const DWORD chunk = static_cast<DWORD>(std::min<size_t>(size, 4096));
  if (!WriteFile(handle_of(fd), data, chunk, &count, nullptr)) return -1;
  return static_cast<ptrdiff_t>(count);
}

int open_unblocking(int) { return -1; }
void close_stream(int fd) noexcept { _close(fd); }

}  // namespace costar::host_os

namespace costar {

std::unique_ptr<HostLink> pty_link(const std::string&) {
  throw std::runtime_error("pty bridges are not supported on Windows: use a raw TCP bridge");
}

std::unique_ptr<HostLink> tap_link(const std::string&) {
  throw std::runtime_error("TAP bridges are not supported on Windows: they need Linux");
}

}  // namespace costar
