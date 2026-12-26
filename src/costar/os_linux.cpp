#include <pthread.h>

#include <cstdlib>
#include <fstream>
#include <string>
#include <system_error>

#include "costar/os.hpp"

namespace costar::os {

std::from_chars_result read_number(const char* first, const char* last, double& value) noexcept {
  return std::from_chars(first, last, value);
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
