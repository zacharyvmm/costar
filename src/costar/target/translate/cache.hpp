#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include "costar/target/translate/host.hpp"

namespace costar::target::translate {

// What a compiled translation was made from, and with what: two digests.
struct CacheKey {
  std::string source;    // the firmware, the core and the translator
  std::string compiler;  // it and its options; empty: any will do, as none is there

  std::string text() const { return source + "-" + compiler; }
};

// Compiled translations in a directory of this user, for the next run.
//
//   KEY/library.so   the translation
//   KEY/manifest     the key and the library's checksum
//   KEY.work/        being compiled, by the process that has locked KEY.lock
//
// Entries are renamed into place whole, and loaded only if the manifest is
// right, so processes that run side by side, or crash, do no harm.
class Cache {
 public:
  // In $COSTAR_CACHE_DIR, else in "costar" where the user's programs keep
  // caches.  Throws std::runtime_error if there is no private directory.
  Cache();

  const std::filesystem::path& directory() const { return directory_; }

  // The loaded library; nullptr: there is none.
  std::shared_ptr<void> load(const CacheKey& key) const;
  // Makes `library`, a file in work(key), the entry.
  void store(const CacheKey& key, const std::filesystem::path& library) const;

  // For the one process that compiles `key`.  Its files stay there if it is
  // interrupted, for the next one.
  std::filesystem::path work(const CacheKey& key) const;
  std::optional<host::FileLock> try_lock(const CacheKey& key) const;

 private:
  std::filesystem::path entry(const CacheKey& key) const;
  std::shared_ptr<void> load_entry(const std::filesystem::path& entry, const CacheKey& key) const;
  void make_room() const;

  std::filesystem::path directory_;
  uint64_t size_limit_;  // of the libraries, in bytes: $COSTAR_CACHE_SIZE in MiB
};

}  // namespace costar::target::translate
