#include <fcntl.h>
#include <pwd.h>
#include <signal.h>
#include <spawn.h>
#include <sys/file.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "costar/target/translate/host.hpp"

extern "C" char** environ;

namespace costar::target::translate::host {

namespace fs = std::filesystem;

// ── Processes ─────────────────────────────────────────────────────────

Process::Process(const std::vector<std::string>& command, const fs::path& output) {
  std::vector<char*> arguments;
  for (const std::string& argument : command) arguments.push_back(const_cast<char*>(argument.c_str()));
  arguments.push_back(nullptr);

  posix_spawn_file_actions_t files;
  posix_spawn_file_actions_init(&files);
  posix_spawn_file_actions_addopen(&files, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_addopen(&files, STDOUT_FILENO, output.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
  posix_spawn_file_actions_adddup2(&files, STDOUT_FILENO, STDERR_FILENO);
  // Its own process group, as a compiler starts programs of its own.
  posix_spawnattr_t attributes;
  posix_spawnattr_init(&attributes);
  posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP);
  posix_spawnattr_setpgroup(&attributes, 0);
  pid_t child = 0;
  const int error = posix_spawn(&child, arguments[0], &files, &attributes, arguments.data(), environ);
  posix_spawnattr_destroy(&attributes);
  posix_spawn_file_actions_destroy(&files);
  if (error != 0) throw std::runtime_error("cannot start " + command[0] + ": " + std::strerror(error));
  setpriority(PRIO_PGRP, static_cast<id_t>(child), 10);  // the simulation goes first; harmless if it fails
  handle_ = child;
}

Process::~Process() {
  if (handle_ == 0) return;
  kill(static_cast<pid_t>(-handle_), SIGKILL);
  while (waitpid(static_cast<pid_t>(handle_), nullptr, 0) < 0 && errno == EINTR) {
  }
}

Process::Process(Process&& other) noexcept : handle_(std::exchange(other.handle_, 0)) {}

std::optional<bool> Process::poll() {
  if (handle_ == 0) return false;
  int status = 0;
  const pid_t ended = waitpid(static_cast<pid_t>(handle_), &status, WNOHANG);
  if (ended == 0 || (ended < 0 && errno == EINTR)) return std::nullopt;
  handle_ = 0;
  return ended > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

std::optional<fs::path> find_program(const std::string& name) {
  const auto runs = [](const fs::path& file) {
    struct stat info;
    return stat(file.c_str(), &info) == 0 && S_ISREG(info.st_mode) && access(file.c_str(), X_OK) == 0;
  };
  if (name.find('/') != std::string::npos) return runs(name) ? std::optional(fs::path(name)) : std::nullopt;
  const char* path = std::getenv("PATH");
  std::string_view left = path == nullptr ? "/usr/bin:/bin" : path;
  while (!left.empty()) {
    const size_t end = std::min(left.find(':'), left.size());
    const fs::path file = fs::path(left.substr(0, end)) / name;
    if (file.is_absolute() && runs(file)) return file;
    left.remove_prefix(std::min(end + 1, left.size()));
  }
  return std::nullopt;
}

// ── Files ─────────────────────────────────────────────────────────────

std::optional<fs::path> user_cache_directory() {
  const auto absolute = [](const char* path) { return path != nullptr && path[0] == '/'; };
  if (const char* cache = std::getenv("XDG_CACHE_HOME"); absolute(cache)) return cache;
  if (const char* home = std::getenv("HOME"); absolute(home)) return fs::path(home) / ".cache";
  const passwd* user = getpwuid(getuid());
  if (user != nullptr && absolute(user->pw_dir)) return fs::path(user->pw_dir) / ".cache";
  return std::nullopt;
}

bool make_private_directory(const fs::path& directory) {
  std::error_code error;
  if (directory.has_parent_path()) fs::create_directories(directory.parent_path(), error);
  if (mkdir(directory.c_str(), 0700) != 0 && errno != EEXIST) return false;
  struct stat info;
  if (lstat(directory.c_str(), &info) != 0 || !S_ISDIR(info.st_mode)) return false;
  if (info.st_uid != geteuid() || (info.st_mode & 022) != 0) return false;
  return (info.st_mode & 077) == 0 || chmod(directory.c_str(), 0700) == 0;
}

std::optional<FileLock> FileLock::try_lock(const fs::path& file) {
  const int fd = open(file.c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
  if (fd < 0) throw std::runtime_error("cannot open " + file.string() + ": " + std::strerror(errno));
  if (flock(fd, LOCK_EX | LOCK_NB) == 0) return FileLock(fd);
  close(fd);
  return std::nullopt;
}

FileLock::~FileLock() {
  if (handle_ >= 0) close(static_cast<int>(handle_));
}

FileLock::FileLock(FileLock&& other) noexcept : handle_(std::exchange(other.handle_, -1)) {}

}  // namespace costar::target::translate::host
