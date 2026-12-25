#pragma once

// What tests of translated code have in common.
#include <doctest/doctest.h>

#include <algorithm>
#include <bit>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "costar/target/system.hpp"
#include "costar/target/translate/compiler.hpp"
#include "costar/target/translate/digest.hpp"
#include "costar/target/translate/translation.hpp"

namespace costar::target {

inline void set_environment(const char* name, const std::string& value) {
#ifdef _WIN32
  _putenv_s(name, value.c_str());
#else
  setenv(name, value.c_str(), 1);
#endif
}

// Sets an environment variable while it lives.
class Setting {
 public:
  Setting(const char* name, const std::string& value) : name_(name) {
    if (const char* before = std::getenv(name)) before_ = before;
    set_environment(name, value);
  }
  ~Setting() { set_environment(name_, before_); }  // empty is as good as unset
  Setting(const Setting&) = delete;
  Setting& operator=(const Setting&) = delete;

 private:
  const char* name_;
  std::string before_;
};

inline const std::string kCache = COSTAR_TARGET_TEST_CACHE;
// Never the user's own.
inline const Setting kSharedCache("COSTAR_CACHE_DIR", kCache + "/shared");

inline bool can_translate() {
  if (translate::Compiler::find()) return true;
  MESSAGE("skipped: there is no C++ compiler on this machine");
  return false;
}

using Functions = std::vector<uint32_t>;

inline ElfImage with_functions(ElfImage image, const Functions& addresses) {
  for (const uint32_t address : addresses) image.symbols.push_back({"function", address, 0, ElfImage::Symbol::Kind::Function});
  std::ranges::sort(image.symbols, {}, &ElfImage::Symbol::address);
  return image;
}

inline std::shared_ptr<translate::Translation> translation_of(System& system, translate::Mode mode = translate::Mode::Wait) {
  return translate::Translation::of(system.firmware(), "test", system.core().translator(), mode);
}

// A system that runs translated code from the start; `out` is an Outside.
template <class Out>
struct TranslatedSystem {
  TranslatedSystem(const ElfImage& image, const BoardSpec& spec, const Catalog& types = catalog())
      : system(spec, image, out, 0, types) {
    const auto translation = translation_of(system);
    REQUIRE(translation->failure() == "");
    library = translation->poll(0);
    REQUIRE(library != nullptr);
    system.core().use(library);
  }
  Out out;
  System system;
  std::shared_ptr<const translate::Library> library;
};

inline uint64_t state_of(System& system) { return translate::checksum(system.save()); }

// All that a debugger sees first, as snapshots of large memories take long.
inline bool same_registers(System& one, System& other) {
  for (size_t index = 0; index < std::min<size_t>(one.core().registers().size(), 33); ++index) {
    if (one.core().read_register(index) != other.core().read_register(index)) return false;
  }
  return true;
}

// Runs both `slice` ns at a time to `end`, comparing registers after each, and
// snapshots after each of the `first` slices and then now and then.
inline void check_same(System& interpreted, System& translated, Time slice, Time end, uint64_t first = 200) {
  for (uint64_t step = 0; interpreted.now() < end && !interpreted.stopped(); ++step) {
    const Time until = std::min(end, interpreted.now() + slice);
    // There may be millions of these: an assertion takes longer than the slice.
    const bool same = translated.run(until) == interpreted.run(until) && translated.now() == interpreted.now() &&
                      same_registers(translated, interpreted);
    if (!same) {
      FAIL("step ", step, ": pc ", translated.core().pc(), " at ", translated.now(), " ns, for the interpreter ",
           interpreted.core().pc(), " at ", interpreted.now(), " ns; or other registers differ");
    }
    const bool look = step < first || std::has_single_bit(step);
    if (!look) continue;
    INFO("step ", step, ", at ", interpreted.now(), " ns, pc ", interpreted.core().pc());
    REQUIRE(state_of(translated) == state_of(interpreted));
  }
  CHECK(state_of(translated) == state_of(interpreted));
}

}  // namespace costar::target
