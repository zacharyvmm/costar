#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "costar/target/elf.hpp"
#include "costar/target/translate/cache.hpp"
#include "costar/target/translate/program.hpp"
#include "costar/target/translate/tier.hpp"

namespace costar::target::translate {

// Whether a target binary's code is translated to the host's.  Only the speed
// depends on it.
enum class Mode : uint8_t {
  Off,   // interpret
  // Interpret, and translate in the background if it goes on for long enough to
  // be worth it: what runs most first, and everything if it goes on for longer.
  Auto,
  Wait,  // translate before running
};
// "off", "auto" or "wait"; else nullopt.
std::optional<Mode> parse_mode(std::string_view text);

// One firmware's translation for one kind of core: found in the cache, or
// made.  The machines of this process that run the same share it.
class Translation {
 public:
  // `name` is the firmware's, for messages.  With Mode::Wait it is ready or
  // failed on return.  nullptr: the mode is Off.
  static std::shared_ptr<Translation> of(const ElfImage& firmware, std::string_view name,
                                         std::shared_ptr<const Frontend> frontend, Mode mode);
  ~Translation();
  Translation(const Translation&) = delete;
  Translation& operator=(const Translation&) = delete;

  // Another `instructions` were executed.  The library, once there is one.
  std::shared_ptr<const Library> poll(uint64_t instructions);
  // How many libraries there have been: poll() returns another one if this changes.
  unsigned made() const { return made_; }
  // It may still change.
  bool pending() const { return state_ != State::Ready && state_ != State::Failed; }
  // Where a machine was, every so many instructions, to find out what runs most.
  bool wants_samples() const { return state_ == State::NotStarted; }
  void sample(uint32_t address);
  // Translate now, and wait for it.
  void finish();
  // Why the interpreter has to do; empty if it doesn't.
  std::string failure() const;
  // How many instructions were translated just now; 0: it was in the cache.
  size_t instructions() const { return instructions_; }

 private:
  enum class State : uint8_t {
    NotStarted,
    Beginning,  // with the hottest functions
    Partly,     // they are ready
    Working,    // on everything
    Ready,
    Failed,
  };

  Translation(const ElfImage& firmware, std::string_view name, std::shared_ptr<const Frontend> frontend);
  void look_in_cache();
  void start(State from, unsigned jobs);
  void work(State end, unsigned jobs);
  void make(const std::string& digest, const SourceOptions& options, unsigned jobs);
  bool load(const CacheKey& key);
  void fail(const std::string& reason);

  const std::string name_;
  const std::shared_ptr<const Frontend> frontend_;
  ElfImage firmware_;
  std::string source_digest_, hottest_digest_;  // of everything, and of the hottest functions

  std::atomic<State> state_ = State::NotStarted;
  std::atomic<uint64_t> executed_ = 0;  // instructions
  std::atomic<unsigned> made_ = 0;
  std::atomic<size_t> instructions_ = 0;
  std::atomic<bool> stop_ = false;
  mutable std::mutex mutex_;  // of what follows
  std::shared_ptr<const Library> library_;
  std::vector<uint32_t> seen_at_;
  std::string failure_;
  std::thread worker_;
};

}  // namespace costar::target::translate
