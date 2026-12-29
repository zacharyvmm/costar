#include <mach-o/dyld.h>
#include <pthread.h>
#include <sys/sysctl.h>
#include <sys/types.h>
#include <unistd.h>
#include <xlocale.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <system_error>
#include <thread>

#include "costar/os.hpp"

namespace costar::os {

std::from_chars_result read_number(const char* first, const char* last, double& value) noexcept {
  // strtod() also takes spaces, a plus and hexadecimal, which from_chars() doesn't.
  const char* const digits = first != last && *first == '-' ? first + 1 : first;
  if (digits == last || !std::strchr("0123456789.iInN", *digits) || *digits == '\0') return {first, std::errc::invalid_argument};
  const bool hexadecimal = last - digits > 1 && digits[0] == '0' && (digits[1] == 'x' || digits[1] == 'X');
  const std::string text(first, hexadecimal ? digits + 1 : last);  // ends with a zero, as strtod() needs
  char* end = nullptr;
  errno = 0;
  const double number = strtod_l(text.c_str(), &end, LC_C_LOCALE);
  if (end == text.c_str()) return {first, std::errc::invalid_argument};
  const char* const stop = first + (end - text.c_str());
  if (errno == ERANGE && (std::isinf(number) || number == 0)) return {stop, std::errc::result_out_of_range};
  value = number;
  return {stop, std::errc()};
}

bool copy_loaded_parts(const std::filesystem::path&, int) noexcept { return false; }

unsigned usable_processors() { return std::max(1u, std::thread::hardware_concurrency()); }

bool debugger_attached() {
  int query[] = {CTL_KERN, KERN_PROC, KERN_PROC_PID, getpid()};
  kinfo_proc process{};
  size_t size = sizeof(process);
  if (sysctl(query, 4, &process, &size, nullptr, 0) != 0) return false;
  return (process.kp_proc.p_flag & P_TRACED) != 0;
}

std::filesystem::path program_file() {
  uint32_t size = 0;
  _NSGetExecutablePath(nullptr, &size);  // how long it is
  std::string path(size, '\0');
  if (_NSGetExecutablePath(path.data(), &size) != 0) return {};
  std::error_code error;
  return std::filesystem::canonical(path.c_str(), error);  // it can be a link, or relative
}

std::span<const char> thread_stack() {
  const pthread_t self = pthread_self();
  const size_t size = pthread_get_stacksize_np(self);
  const char* top = static_cast<const char*>(pthread_get_stackaddr_np(self));  // unlike elsewhere, its highest address
  return {top - size, size};
}

}  // namespace costar::os
