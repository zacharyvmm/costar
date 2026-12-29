#pragma once

#include <charconv>
#include <filesystem>
#include <iosfwd>
#include <span>
#include <string>
#include <string_view>

// What the engine asks of the operating system, beyond the C++ library and
// what host_os.hpp (bridges, consoles) and terminal.hpp have.  Implemented in
// os_windows.cpp, or in os_posix.cpp with os_linux.cpp or os_macos.cpp.
namespace costar::os {

// Shared libraries.  A library that can't be loaded throws the loader's reason.
void* load_library(const std::filesystem::path& file);
void* library_symbol(void* library, const char* name) noexcept;  // null: not exported
void unload_library(void* library) noexcept;
// Whether a library's file can be deleted while it is loaded.
bool can_delete_loaded_library() noexcept;
// Write to `fd`, an empty file, as much of the library `file` as loading it
// takes: most of a library is debugging information.  False: this system or
// file has to be copied whole.
bool copy_loaded_parts(const std::filesystem::path& file, int fd) noexcept;

// Create and open (to write) a new file that only this user can read, named
// `path` with other characters for its XXXXXX.  Returns its descriptor, or -1.
int create_unique_file(std::string& path) noexcept;
// Give it the permissions that a file the user creates normally has.
bool allow_usual_access(int fd) noexcept;
// Write all of `text`, waiting as needed.  False: it failed.
bool write_all(int fd, std::string_view text) noexcept;
// Whether `fd` takes a line of text at once.  A full pipe that nobody reads
// doesn't.  (Windows can't tell, and says yes.)
bool has_room(int fd) noexcept;
bool close_file(int fd) noexcept;

// Standard output takes bytes as they are written: '\n' stays one byte.
void keep_newlines() noexcept;

// std::from_chars for a double, which the C++ library of macOS has only since
// macOS 26.
std::from_chars_result read_number(const char* first, const char* last, double& value) noexcept;

// How many processors this process may keep busy: those it is allowed to run
// on, or fewer if its container has a limit.  At least 1.
unsigned usable_processors();
#ifdef __linux__
// What the process's control groups and those above them allow, in either
// version, from the texts of /proc/self/mountinfo and /proc/self/cgroup.  0: no
// limit.  1 also if they are limited somewhere that can't be told from here.
unsigned processor_quota(std::istream& mountinfo, std::istream& cgroup);
#endif

bool debugger_attached();
// Stop in the debugger that is attached.
void break_into_debugger();

// This program's own file; empty if the system won't say.
std::filesystem::path program_file();

// The stack that this host thread runs on (AddressSanitizer needs to know).
std::span<const char> thread_stack();

}  // namespace costar::os
