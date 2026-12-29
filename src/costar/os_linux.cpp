#include <elf.h>
#include <fcntl.h>
#include <link.h>
#include <pthread.h>
#include <sched.h>
#include <sys/sendfile.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "costar/os.hpp"

namespace costar::os {

std::from_chars_result read_number(const char* first, const char* last, double& value) noexcept {
  return std::from_chars(first, last, value);
}

namespace {

bool copy_range(int from, int to, off_t start, size_t size) {
  if (lseek(to, start, SEEK_SET) != start) return false;
  while (size > 0) {
    const ssize_t n = sendfile(to, from, &start, size);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) return false;
    size -= static_cast<size_t>(n);
  }
  return true;
}

// What the loader reads and maps: the headers and the PT_LOAD segments.  The
// rest is a hole of the same size.
bool copy_segments(int from, int to) {
  ElfW(Ehdr) header;
  struct stat status{};
  if (fstat(from, &status) != 0 || !S_ISREG(status.st_mode)) return false;
  if (pread(from, &header, sizeof(header), 0) != sizeof(header)) return false;
  if (std::memcmp(header.e_ident, ELFMAG, SELFMAG) != 0 || header.e_phentsize != sizeof(ElfW(Phdr))) return false;
  std::vector<ElfW(Phdr)> segments(header.e_phnum);
  const size_t table = segments.size() * sizeof(ElfW(Phdr));
  if (pread(from, segments.data(), table, static_cast<off_t>(header.e_phoff)) != static_cast<ssize_t>(table)) return false;

  const auto copy = [&](uint64_t start, uint64_t size) {
    const auto length = static_cast<uint64_t>(status.st_size);
    if (start > length || size > length - start) return false;  // cut short: let the loader say so
    return copy_range(from, to, static_cast<off_t>(start), size);
  };
  if (ftruncate(to, status.st_size) != 0) return false;
  if (!copy(0, sizeof(header)) || !copy(header.e_phoff, table)) return false;
  return std::ranges::all_of(segments, [&](const ElfW(Phdr)& segment) {
    return segment.p_type != PT_LOAD || copy(segment.p_offset, segment.p_filesz);
  });
}

}  // namespace

bool copy_loaded_parts(const std::filesystem::path& file, int fd) noexcept {
  const int from = open(file.c_str(), O_RDONLY | O_CLOEXEC | O_NONBLOCK);  // a pipe isn't worth waiting for
  if (from < 0) return false;
  bool copied = false;
  try {
    copied = copy_segments(from, fd);
  } catch (const std::bad_alloc&) {
  }
  close(from);
  return copied;
}

namespace {

// A path of mountinfo, where a space is \040.
std::string unescaped(std::string_view text) {
  std::string path;
  for (size_t i = 0; i < text.size(); ++i) {
    unsigned code = 0;
    const auto digits = text.substr(std::min(i + 1, text.size()), 3);
    if (text[i] == '\\' && digits.size() == 3 && std::from_chars(digits.data(), digits.data() + 3, code, 8).ec == std::errc{}) {
      path += static_cast<char>(code);
      i += 3;
    } else {
      path += text[i];
    }
  }
  return path;
}

// Whether a list with commas between its items has one.
bool lists(std::string_view items, std::string_view item) {
  return ("," + std::string(items) + ",").find("," + std::string(item) + ",") != std::string::npos;
}

// Where a hierarchy of control groups that limits processor time is mounted.
struct GroupMount {
  std::string point;
  std::string root;  // the group that the mount point shows
  bool version1 = false;
};

std::vector<GroupMount> group_mounts(std::istream& mountinfo) {
  std::vector<GroupMount> mounts;
  std::vector<std::string> ids;                          // of `mounts`
  std::set<std::pair<std::string, std::string>> covers;  // the mount under one, and the point of both
  for (std::string line; std::getline(mountinfo, line);) {
    std::istringstream fields(line);
    std::string skipped, id, parent, root, point, field, type, options;
    fields >> id >> parent >> skipped >> root >> point;
    while (fields >> field && field != "-") {}
    fields >> type >> skipped >> options;
    if (id != parent) covers.emplace(parent, point);
    if (type != "cgroup2" && (type != "cgroup" || !lists(options, "cpu"))) continue;
    ids.push_back(id);
    mounts.push_back({point, unescaped(root), type == "cgroup"});
  }
  // Only the top one of several at a point can be seen, wherever it is in the list.
  std::vector<GroupMount> seen;
  for (size_t i = 0; i < mounts.size(); ++i) {
    if (covers.contains({ids[i], mounts[i].point})) continue;
    mounts[i].point = unescaped(mounts[i].point);
    seen.push_back(std::move(mounts[i]));
  }
  return seen;
}

// A group's limit in whole processors, at least 1; 0: none.
unsigned group_quota(const std::filesystem::path& group, bool version1) {
  std::ifstream limit(group / (version1 ? "cpu.cfs_quota_us" : "cpu.max"));
  std::ifstream version1_period(group / "cpu.cfs_period_us");
  int64_t quota = 0;
  int64_t period = 0;
  // Without a limit there is "max", which is no number, or -1.
  if (!(limit >> quota) || !((version1 ? version1_period : limit) >> period) || quota <= 0 || period <= 0) return 0;
  return static_cast<unsigned>(std::clamp<int64_t>(quota / period, 1, 1 << 16));
}

}  // namespace

unsigned processor_quota(std::istream& mountinfo, std::istream& cgroup) {
  const std::vector<GroupMount> mounts = group_mounts(mountinfo);
  unsigned least = 0;
  const auto limit_to = [&](unsigned processors) {
    if (processors != 0) least = least == 0 ? processors : std::min(least, processors);
  };
  for (std::string line; std::getline(cgroup, line);) {  // hierarchy:controllers:group
    const size_t controllers = line.find(':') + 1;
    const size_t end = line.find(':', controllers);
    if (controllers == 0 || end == std::string::npos) continue;
    const bool version1 = end != controllers;
    if (version1 && !lists(std::string_view(line).substr(controllers, end - controllers), "cpu")) continue;
    const std::string group = line.substr(end + 1);
    bool mounted = false;
    bool found = false;
    for (const GroupMount& mount : mounts) {
      if (mount.version1 != version1) continue;
      mounted = true;
      const std::string root = mount.root == "/" ? "" : mount.root;
      if (group != root && !group.starts_with(root + "/")) continue;
      if ((group + "/").find("/../") != std::string::npos) continue;  // outside of this namespace
      found = true;
      // The limits of the groups above it hold too.
      for (std::string path = group.substr(root.size());; path.resize(path.rfind('/'))) {
        while (path.ends_with('/')) path.pop_back();
        limit_to(group_quota(mount.point + path, version1));
        if (path.empty()) break;
      }
    }
    // There are limits to see, but not which are this process's: don't promise more than one.
    if (mounted && !found) limit_to(1);
  }
  return least;
}

unsigned usable_processors() {
  unsigned processors = std::max(1u, std::thread::hardware_concurrency());
  // The set has to have room for every processor the kernel can have.
  for (int most = 1024; most <= 1 << 16; most *= 2) {
    cpu_set_t* const allowed = CPU_ALLOC(most);
    if (allowed == nullptr) break;
    const size_t size = CPU_ALLOC_SIZE(most);
    const bool known = sched_getaffinity(0, size, allowed) == 0;
    const bool too_small = !known && errno == EINVAL;
    if (known) processors = static_cast<unsigned>(std::max(1, CPU_COUNT_S(size, allowed)));
    CPU_FREE(allowed);
    if (!too_small) break;
  }
  std::ifstream mountinfo("/proc/self/mountinfo");
  std::ifstream cgroup("/proc/self/cgroup");
  const unsigned quota = processor_quota(mountinfo, cgroup);
  return quota == 0 ? processors : std::min(processors, quota);
}

bool debugger_attached() {
  std::ifstream status("/proc/self/status");
  for (std::string line; std::getline(status, line);) {
    if (line.starts_with("TracerPid:")) return std::stol(line.substr(10)) != 0;
  }
  return false;
}

std::filesystem::path program_file() {
  std::error_code error;
  return std::filesystem::read_symlink("/proc/self/exe", error);
}

std::span<const char> thread_stack() {
  pthread_attr_t attributes;
  void* bottom = nullptr;
  size_t size = 0;
  if (pthread_getattr_np(pthread_self(), &attributes) != 0) std::abort();
  pthread_attr_getstack(&attributes, &bottom, &size);
  pthread_attr_destroy(&attributes);
  return {static_cast<const char*>(bottom), size};
}

}  // namespace costar::os
