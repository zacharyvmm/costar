#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// What compiling and keeping translations asks of the operating system.
// Implemented in host_posix.cpp and host_windows.cpp.
namespace costar::target::translate::host {

// A program started in the background, with a low priority.
class Process {
 public:
  // `command[0]` is the program's path.  What it writes goes to `output`.
  // Throws std::runtime_error if it can't be started.
  Process(const std::vector<std::string>& command, const std::filesystem::path& output);
  // Ends it if it is still running.
  ~Process();
  Process(Process&& other) noexcept;
  Process& operator=(Process&& other) noexcept { return std::swap(handle_, other.handle_), *this; }

  // Whether it succeeded; nullopt while it runs.
  std::optional<bool> poll();

 private:
  intptr_t handle_ = 0;  // 0: it has ended
};

// The file of a program in PATH, or `name` itself if it is a path.
std::optional<std::filesystem::path> find_program(const std::string& name);

// The directory where this user's programs keep caches.
std::optional<std::filesystem::path> user_cache_directory();

// Makes the directory and those above it, for this user only.  False: it is
// someone else's, or others may write to it, so nothing in it can be trusted.
bool make_private_directory(const std::filesystem::path& directory);

// Held by one process at a time, and let go when that ends in whatever way.
class FileLock {
 public:
  // nullopt: another process holds it.
  static std::optional<FileLock> try_lock(const std::filesystem::path& file);
  ~FileLock();
  FileLock(FileLock&& other) noexcept;
  FileLock& operator=(FileLock&& other) noexcept { return std::swap(handle_, other.handle_), *this; }

 private:
  explicit FileLock(intptr_t handle) : handle_(handle) {}
  intptr_t handle_;  // -1: moved from
};

}  // namespace costar::target::translate::host
