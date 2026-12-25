#include <windows.h>

#include <fcntl.h>
#include <io.h>
#include <sys/stat.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <stdexcept>
#include <string>
#include <system_error>

#include "costar/os.hpp"

namespace costar::os {

void* load_library(const std::filesystem::path& file) {
  HMODULE library = LoadLibraryW(file.c_str());
  if (library == nullptr) {
    throw std::runtime_error(std::system_category().message(static_cast<int>(GetLastError())));
  }
  return library;
}

void* library_symbol(void* library, const char* name) noexcept {
  return reinterpret_cast<void*>(GetProcAddress(static_cast<HMODULE>(library), name));
}

void unload_library(void* library) noexcept { FreeLibrary(static_cast<HMODULE>(library)); }

bool can_delete_loaded_library() noexcept { return false; }

// Unique to this process by its number, and in it by a count; the time tells
// it from a file that a process with the same number left behind.
int create_unique_file(std::string& path) noexcept {
  static constexpr char kDigits[] = "0123456789abcdefghijklmnopqrstuvwxyz";
  static std::atomic<unsigned long long> count{0};
  const size_t at = path.rfind("XXXXXX");
  for (int attempt = 0; attempt < 1000; ++attempt) {
    unsigned long long value = (GetTickCount64() << 24) ^ (GetCurrentProcessId() * 2654435761ull) ^ (count++ * 7919);
    for (size_t i = 0; i < 6; ++i, value /= 36) path[at + i] = kDigits[value % 36];
    const int fd = _open(path.c_str(), _O_CREAT | _O_EXCL | _O_RDWR | _O_BINARY | _O_NOINHERIT, _S_IREAD | _S_IWRITE);
    if (fd >= 0 || errno != EEXIST) return fd;
  }
  return -1;
}

bool allow_usual_access(int) noexcept { return true; }  // it has its directory's already

bool write_all(int fd, std::string_view text) noexcept {
  while (!text.empty()) {
    const int n = _write(fd, text.data(), static_cast<unsigned>(std::min<size_t>(text.size(), 1 << 20)));
    if (n <= 0) return false;
    text.remove_prefix(static_cast<size_t>(n));
  }
  return true;
}

bool close_file(int fd) noexcept { return _close(fd) == 0; }

void keep_newlines() noexcept {
  _setmode(_fileno(stdout), _O_BINARY);
  _setmode(_fileno(stderr), _O_BINARY);
}

std::from_chars_result read_number(const char* first, const char* last, double& value) noexcept {
  return std::from_chars(first, last, value);
}

bool debugger_attached() { return IsDebuggerPresent() != 0; }

void break_into_debugger() { DebugBreak(); }

std::filesystem::path program_file() {
  std::wstring path(32768, L'\0');  // as long as a path can be
  path.resize(GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size())));
  return path;
}

std::span<const char> thread_stack() {
  ULONG_PTR low = 0, high = 0;
  GetCurrentThreadStackLimits(&low, &high);
  return {reinterpret_cast<const char*>(low), static_cast<size_t>(high - low)};
}

}  // namespace costar::os
