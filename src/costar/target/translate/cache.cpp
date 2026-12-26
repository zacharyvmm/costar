#include "costar/target/translate/cache.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <format>
#include <fstream>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/os.hpp"
#include "costar/target/translate/digest.hpp"

namespace costar::target::translate {

namespace fs = std::filesystem;

namespace {

constexpr const char* kLibrary = "library.so";  // whatever the host calls them
constexpr const char* kManifest = "manifest";

std::string contents(const fs::path& file) {
  std::ifstream in(file, std::ios::binary | std::ios::ate);
  if (!in) return {};
  std::string text(static_cast<size_t>(in.tellg()), '\0');
  in.seekg(0);
  in.read(text.data(), static_cast<std::streamsize>(text.size()));
  return in ? text : std::string();
}

std::string manifest(const std::string& key, std::string_view library) {
  const std::span bytes(reinterpret_cast<const uint8_t*>(library.data()), library.size());
  return std::format("costar translation 1\nkey {}\nlibrary {} {:016x}\n", key, library.size(), checksum(bytes));
}

fs::path cache_directory() {
  if (const char* chosen = std::getenv("COSTAR_CACHE_DIR"); chosen != nullptr && *chosen != 0) return fs::absolute(chosen);
  const std::optional<fs::path> caches = host::user_cache_directory();
  if (!caches) throw std::runtime_error("there is no home directory for a cache: set COSTAR_CACHE_DIR");
  return *caches / "costar";
}

uint64_t cache_size() {
  constexpr uint64_t kMiB = 1024 * 1024, kDefault = 512;
  const char* chosen = std::getenv("COSTAR_CACHE_SIZE");
  if (chosen == nullptr || *chosen == 0) return kDefault * kMiB;
  char* end = nullptr;
  const unsigned long long number = std::strtoull(chosen, &end, 10);
  if (*end != 0) throw std::runtime_error(std::format("COSTAR_CACHE_SIZE is \"{}\", not a number of MiB", chosen));
  return number * kMiB;
}

}  // namespace

Cache::Cache() : directory_(cache_directory()), size_limit_(cache_size()) {
  if (!host::make_private_directory(directory_)) {
    throw std::runtime_error(directory_.string() + " can't be used for code: it must be a directory that you own and "
                             "only you can write to (or set COSTAR_CACHE_DIR)");
  }
}

// Shorter than the key, which is in the manifest: paths are limited on Windows.
fs::path Cache::entry(const CacheKey& key) const {
  return directory_ / (key.source.substr(0, 32) + "-" + key.compiler.substr(0, 16));
}

fs::path Cache::work(const CacheKey& key) const { return entry(key) += ".work"; }

std::optional<host::FileLock> Cache::try_lock(const CacheKey& key) const {
  return host::FileLock::try_lock(entry(key) += ".lock");
}

std::shared_ptr<void> Cache::load(const CacheKey& key) const {
  if (!key.compiler.empty()) return load_entry(entry(key), key);
  std::vector<fs::path> entries;
  std::error_code error;
  for (const fs::directory_entry& file : fs::directory_iterator(directory_, error)) {
    const bool ours = file.path().filename().string().starts_with(key.source.substr(0, 32) + "-");
    if (ours && !file.path().has_extension()) entries.push_back(file.path());
  }
  std::ranges::sort(entries);
  for (const fs::path& found : entries) {
    if (std::shared_ptr<void> library = load_entry(found, key)) return library;
  }
  return nullptr;
}

std::shared_ptr<void> Cache::load_entry(const fs::path& entry, const CacheKey& key) const {
  const std::string stated = contents(entry / kManifest);
  if (stated.empty()) return nullptr;
  // Another compiler's key is as good as ours, if we have none.
  constexpr std::string_view kBefore = "costar translation 1\nkey ";
  const std::string stated_key = stated.substr(std::min(kBefore.size(), stated.size()), key.source.size() * 2 + 1);
  const bool right_key = key.compiler.empty() ? stated_key.starts_with(key.source + "-") : stated_key == key.text();
  if (!right_key || stated != manifest(stated_key, contents(entry / kLibrary))) return nullptr;

  std::error_code ignored;  // it was used now: make_room() removes others first
  fs::last_write_time(entry / kManifest, fs::file_time_type::clock::now(), ignored);
  try {
    return {os::load_library(entry / kLibrary), [](void* library) { os::unload_library(library); }};
  } catch (const std::exception&) {
    return nullptr;  // removed meanwhile, or it is for another machine
  }
}

void Cache::store(const CacheKey& key, const fs::path& library) const {
  const fs::path in_work = work(key) / "entry";
  if (!host::make_private_directory(in_work)) throw std::runtime_error("cannot write to " + in_work.string());
  fs::rename(library, in_work / kLibrary);
  std::ofstream out(in_work / kManifest, std::ios::binary);
  out << manifest(key.text(), contents(in_work / kLibrary));
  out.close();
  if (!out) throw std::runtime_error("cannot write to " + in_work.string());
  std::error_code ignored;
  fs::remove_all(entry(key), ignored);  // a damaged one
  fs::rename(in_work, entry(key));
  fs::remove_all(work(key), ignored);
  make_room();
}

// Removes the entries that were not used for longest, and work that nobody
// goes on with.
void Cache::make_room() const {
  struct Entry {
    fs::file_time_type used;
    fs::path path;
    uint64_t size;
  };
  std::vector<Entry> entries;
  uint64_t size = 0;
  std::error_code error;
  const auto now = fs::file_time_type::clock::now();
  for (const fs::directory_entry& file : fs::directory_iterator(directory_, error)) {
    const fs::path& path = file.path();
    if (path.extension() == ".work") {
      const bool abandoned = now - fs::last_write_time(path, error) > std::chrono::hours(24);
      if (!abandoned || error) continue;
      const auto lock = host::FileLock::try_lock(fs::path(path).replace_extension(".lock"));
      if (lock) fs::remove_all(path, error);
    } else if (!path.has_extension()) {
      const fs::file_time_type used = fs::last_write_time(path / kManifest, error);
      const uint64_t bytes = error ? 0 : fs::file_size(path / kLibrary, error);
      if (error) continue;  // removed by another process, or not ours
      entries.push_back({used, path, bytes});
      size += bytes;
    }
  }
  std::ranges::sort(entries, {}, &Entry::used);
  if (!entries.empty()) entries.pop_back();  // just used, by this process or one beside it
  for (const Entry& entry : entries) {
    if (size <= size_limit_) break;
    // First its manifest, as half an entry must not look like one.
    fs::remove(entry.path / kManifest, error);
    fs::remove_all(entry.path, error);
    size -= entry.size;
  }
}

}  // namespace costar::target::translate
