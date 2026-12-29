#include <dlfcn.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <stdexcept>

#include "costar/os.hpp"

namespace costar::os {

void* load_library(const std::filesystem::path& file) {
  void* library = dlopen(file.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (library == nullptr) throw std::runtime_error(dlerror());
  return library;
}

void* library_symbol(void* library, const char* name) noexcept { return dlsym(library, name); }

void unload_library(void* library) noexcept { dlclose(library); }

bool can_delete_loaded_library() noexcept { return true; }  // its mapping keeps it alive

int create_unique_file(std::string& path) noexcept {
  const size_t suffix = path.size() - (path.rfind("XXXXXX") + 6);
  // Not for the programs this one starts (QEMU), which would keep it open.
  return mkostemps(path.data(), static_cast<int>(suffix), O_CLOEXEC);
}

bool allow_usual_access(int fd) noexcept {
  const mode_t mask = umask(0);
  umask(mask);
  return fchmod(fd, 0666 & ~mask) == 0;
}

bool write_all(int fd, std::string_view text) noexcept {
  while (!text.empty()) {
    const ssize_t n = write(fd, text.data(), text.size());
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) return false;
    text.remove_prefix(static_cast<size_t>(n));
  }
  return true;
}

bool has_room(int fd) noexcept {
  pollfd room{.fd = fd, .events = POLLOUT, .revents = 0};
  return poll(&room, 1, 0) == 1 && (room.revents & POLLOUT) != 0;
}

bool close_file(int fd) noexcept { return close(fd) == 0; }

void keep_newlines() noexcept {}

void break_into_debugger() { raise(SIGTRAP); }

}  // namespace costar::os
