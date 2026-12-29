#include "costar/image.hpp"

#include <stdexcept>
#include <string>

#include "costar/os.hpp"

namespace costar {

namespace {

#if defined(__SANITIZE_ADDRESS__)
#define COSTAR_ASAN 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define COSTAR_ASAN 1
#endif
#endif

// AddressSanitizer reads a module's symbols from its file when it reports,
// so in ASan builds the copy stays until the image is unloaded.  So does a
// debugger, which may read them again later, and Windows, which never deletes
// a file in use.  Otherwise the copy goes at once and can never be left behind.
#ifdef COSTAR_ASAN
constexpr bool kKeepCopy = true;
#else
constexpr bool kKeepCopy = false;
#endif

// The loader hands back the already-loaded object for a file it has seen, so
// each Image loads its own copy of the file: /tmp/costar-<name>-XXXXXX.so.
// `whole`: something may read more of it than the loader does.
std::filesystem::path private_copy(const std::filesystem::path& file, bool whole) {
  std::string path =
      (std::filesystem::temp_directory_path() / ("costar-" + file.stem().string() + "-XXXXXX.so")).string();
  const int fd = os::create_unique_file(path);
  if (fd < 0) throw std::runtime_error("cannot create a temporary copy of " + file.string());
  const bool copied = !whole && os::copy_loaded_parts(file, fd);
  if (os::close_file(fd) && copied) return path;  // closing can report that a write failed
  try {
    std::filesystem::copy_file(file, path, std::filesystem::copy_options::overwrite_existing);
  } catch (...) {
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
    throw;
  }
  return path;
}

}  // namespace

Image::Image(const std::filesystem::path& file) : file_(file) {
  const bool keep = kKeepCopy || os::debugger_attached() || !os::can_delete_loaded_library();
  const std::filesystem::path copy = private_copy(file, /*whole=*/keep);
  std::error_code ignored;
  try {
    handle_ = os::load_library(copy);
  } catch (const std::exception& error) {
    std::filesystem::remove(copy, ignored);
    throw std::runtime_error("cannot load " + file.string() + ": " + error.what());
  }
  if (keep) {
    copy_ = copy;
  } else {
    std::filesystem::remove(copy, ignored);
  }
}

Image::~Image() {
  if (handle_ != nullptr) os::unload_library(handle_);
  std::error_code error;
  if (!copy_.empty()) std::filesystem::remove(copy_, error);
}

void Image::attach(const costar_host& host, void* machine) {
  auto attach = reinterpret_cast<costar_image_attach_fn>(symbol(COSTAR_IMAGE_ATTACH_SYMBOL));
  if (attach(&host, machine) != 0) {
    throw std::runtime_error(file_.string() + " was built for a different costar ABI version");
  }
}

costar_image_reset_fn Image::reset() const {
  return reinterpret_cast<costar_image_reset_fn>(symbol(COSTAR_IMAGE_RESET_SYMBOL));
}

void* Image::symbol(const char* name) const {
  void* address = os::library_symbol(handle_, name);
  if (address == nullptr) throw std::runtime_error(file_.string() + " does not export " + name);
  return address;
}

}  // namespace costar
