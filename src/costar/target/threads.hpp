#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "costar/target/image_file.hpp"
#include "costar/target/system.hpp"

namespace costar::target {

// Which thread of an RTOS is running, from the RTOS's own variables: Zephyr and
// FreeRTOS, found by the firmware's symbols and debug information.  Without
// debug information there are no threads.
class Threads {
 public:
  explicit Threads(const Firmware& firmware);

  // While core `core` runs code of `module`: the address of the thread's own
  // structure; 0: there is no RTOS, or it hasn't started, or not on this core.
  uint32_t current(const System& system, uint16_t module, size_t core = 0) const;
  // Its name, or its variable's; empty: it has none (yet).
  std::string name(const System& system, uint16_t module, uint32_t thread, size_t core = 0) const;
  // Whether every new thread starts with the function at `address`.
  bool starts_thread(uint32_t address) const;

 private:
  struct Rtos {
    uint16_t module;
    uint32_t current;                  // where the pointer to the running thread is
    uint32_t cores = 1, stride = 0;    // one for each core that it runs threads on, and how far apart
    std::optional<uint32_t> running;   // where a word is that is 0 until the scheduler runs
    uint32_t name_offset = 0, name_size = 0;  // in a thread's structure; size 0: it has none
    uint32_t entry = 0;                // Zephyr: z_thread_entry()
  };
  const Rtos* of(uint16_t module) const;

  const Firmware& firmware_;
  std::vector<Rtos> found_;
};

}  // namespace costar::target
