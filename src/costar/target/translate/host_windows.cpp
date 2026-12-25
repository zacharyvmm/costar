#include <windows.h>

#include <aclapi.h>
#include <sddl.h>

#include <cstdlib>
#include <stdexcept>
#include <utility>

#include "costar/target/translate/host.hpp"

namespace costar::target::translate::host {

namespace fs = std::filesystem;

namespace {

HANDLE as_handle(intptr_t handle) { return reinterpret_cast<HANDLE>(handle); }

std::wstring wide(const std::string& text) { return fs::path(text).wstring(); }

// As CommandLineToArgvW reads it back: backslashes are doubled before a quote.
std::wstring quoted(const std::string& argument) {
  std::wstring out = L"\"";
  size_t backslashes = 0;  // at the end of `out`
  for (const wchar_t c : wide(argument)) {
    if (c == L'"') out.append(backslashes + 1, L'\\');
    backslashes = c == L'\\' ? backslashes + 1 : 0;
    out += c;
  }
  out.append(backslashes, L'\\');
  return out + L"\"";
}

}  // namespace

// ── Processes ─────────────────────────────────────────────────────────

Process::Process(const std::vector<std::string>& command, const fs::path& output) {
  std::wstring line;
  for (const std::string& argument : command) line += (line.empty() ? L"" : L" ") + quoted(argument);
  SECURITY_ATTRIBUTES inherited{sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
  const HANDLE file = CreateFileW(output.c_str(), GENERIC_WRITE, FILE_SHARE_READ, &inherited, CREATE_ALWAYS,
                                  FILE_ATTRIBUTE_NORMAL, nullptr);
  STARTUPINFOW start{};
  start.cb = sizeof start;
  start.dwFlags = STARTF_USESTDHANDLES;
  start.hStdOutput = start.hStdError = file;
  PROCESS_INFORMATION process{};
  const BOOL started = CreateProcessW(wide(command[0]).c_str(), line.data(), nullptr, nullptr, TRUE,
                                      CREATE_NO_WINDOW | BELOW_NORMAL_PRIORITY_CLASS | CREATE_SUSPENDED, nullptr,
                                      nullptr, &start, &process);
  if (file != INVALID_HANDLE_VALUE) CloseHandle(file);
  if (!started) throw std::runtime_error("cannot start " + command[0]);
  // A job, as a compiler starts programs of its own: closing it ends them all.
  const HANDLE job = CreateJobObjectW(nullptr, nullptr);
  JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
  limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
  SetInformationJobObject(job, JobObjectExtendedLimitInformation, &limits, sizeof limits);
  AssignProcessToJobObject(job, process.hProcess);
  ResumeThread(process.hThread);
  CloseHandle(process.hThread);
  handle_ = reinterpret_cast<intptr_t>(new std::pair(process.hProcess, job));
}

Process::~Process() {
  if (handle_ == 0) return;
  const auto* handles = reinterpret_cast<std::pair<HANDLE, HANDLE>*>(handle_);
  CloseHandle(handles->second);
  WaitForSingleObject(handles->first, INFINITE);
  CloseHandle(handles->first);
  delete handles;
}

Process::Process(Process&& other) noexcept : handle_(std::exchange(other.handle_, 0)) {}

std::optional<bool> Process::poll() {
  if (handle_ == 0) return false;
  const auto* handles = reinterpret_cast<std::pair<HANDLE, HANDLE>*>(handle_);
  if (WaitForSingleObject(handles->first, 0) == WAIT_TIMEOUT) return std::nullopt;
  DWORD status = 1;
  GetExitCodeProcess(handles->first, &status);
  CloseHandle(handles->first);
  CloseHandle(handles->second);
  delete handles;
  handle_ = 0;
  return status == 0;
}

std::optional<fs::path> find_program(const std::string& name) {
  wchar_t found[MAX_PATH];
  const DWORD length = SearchPathW(nullptr, wide(name).c_str(), L".exe", MAX_PATH, found, nullptr);
  if (length == 0 || length >= MAX_PATH) return std::nullopt;
  return fs::path(found);
}

// ── Files ─────────────────────────────────────────────────────────────

std::optional<fs::path> user_cache_directory() {
  const wchar_t* local = _wgetenv(L"LOCALAPPDATA");
  if (local == nullptr || *local == 0) return std::nullopt;
  return fs::path(local);
}

// Owned by this user, with an access list that names nobody else.
bool make_private_directory(const fs::path& directory) {
  std::error_code error;
  if (directory.has_parent_path()) fs::create_directories(directory.parent_path(), error);
  PSECURITY_DESCRIPTOR descriptor = nullptr;
  // Protected from what the directory above allows: only its owner.
  if (!ConvertStringSecurityDescriptorToSecurityDescriptorW(L"D:P(A;OICI;FA;;;OW)", SDDL_REVISION_1, &descriptor, nullptr)) {
    return false;
  }
  SECURITY_ATTRIBUTES owner_only{sizeof(SECURITY_ATTRIBUTES), descriptor, FALSE};
  const bool created = CreateDirectoryW(directory.c_str(), &owner_only) != 0;
  const bool existed = !created && GetLastError() == ERROR_ALREADY_EXISTS;
  LocalFree(descriptor);
  if (created) return true;
  if (!existed) return false;

  PSID owner = nullptr;
  if (GetNamedSecurityInfoW(directory.c_str(), SE_FILE_OBJECT, OWNER_SECURITY_INFORMATION, &owner, nullptr, nullptr,
                            nullptr, &descriptor) != ERROR_SUCCESS) {
    return false;
  }
  HANDLE token = nullptr;
  alignas(TOKEN_USER) char user[256];
  DWORD size = 0;
  const bool ours = OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token) != 0 &&
                    GetTokenInformation(token, TokenUser, user, sizeof user, &size) != 0 &&
                    EqualSid(owner, reinterpret_cast<TOKEN_USER*>(user)->User.Sid) != 0;
  if (token != nullptr) CloseHandle(token);
  LocalFree(descriptor);
  return ours;
}

std::optional<FileLock> FileLock::try_lock(const fs::path& file) {
  // Nobody else may open it meanwhile.
  const HANDLE handle = CreateFileW(file.c_str(), GENERIC_WRITE, 0, nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
  if (handle != INVALID_HANDLE_VALUE) return FileLock(reinterpret_cast<intptr_t>(handle));
  if (GetLastError() == ERROR_SHARING_VIOLATION) return std::nullopt;
  throw std::runtime_error("cannot open " + file.string());
}

FileLock::~FileLock() {
  if (handle_ != -1) CloseHandle(as_handle(handle_));
}

FileLock::FileLock(FileLock&& other) noexcept : handle_(std::exchange(other.handle_, -1)) {}

}  // namespace costar::target::translate::host
