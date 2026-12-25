#pragma once

// Firmware for tests of whole worlds that need no compiler, and what they ask
// of a world.

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "costar/world.hpp"

namespace costar {

constexpr uint32_t kRam = 0x2000'0000;

// Firmware that goes through a list of register accesses, for tests that need
// no compiler.  In flash: a vector table, the program, and at offset 0x100 the
// list, four words an entry: what to do, address, mask, value.
class RegisterScript {
 public:
  explicit RegisterScript(uint32_t flash = 0x0800'0000) : flash_(flash) {}

  RegisterScript& write(uint32_t address, uint32_t value) { return add(1, address, 0, value); }
  // Reads until the masked bits are `value`.
  RegisterScript& wait(uint32_t address, uint32_t mask, uint32_t value) { return add(2, address, mask, value); }
  // Reads a register into the n-th word of RAM.
  RegisterScript& read(uint32_t address, uint32_t n) { return add(3, address, 0, kRam + 4 * n); }

  // The firmware as an ELF file, in a directory that goes with this object.
  std::filesystem::path file() {
    constexpr uint32_t kProgram = 0x40, kList = 0x100, kFileOffset = 0x100;
    // loop: ldmia r0!, {r1-r4}; 1: str r4, [r2]; 2: ldr r5, [r2] until
    // (r5 & r3) == r4; 3: ldr r5, [r2], str r5, [r4]; else sleep for good
    const uint16_t program[] = {0x4809, 0xc81e, 0x2901, 0xd005, 0x2902, 0xd005, 0x2903, 0xd008, 0xbf30, 0xe7fd, 0x6014,
                                0xe7f4, 0x6815, 0x401d, 0x42a5, 0xd1fb, 0xe7ef, 0x6815, 0x6025, 0xe7ec,
                                static_cast<uint16_t>(flash_ + kList), static_cast<uint16_t>((flash_ + kList) >> 16)};
    std::vector<uint8_t> flash(kList + 4 * list_.size() + 16, 0);
    const uint32_t vectors[] = {kRam + 0x1000, flash_ + kProgram + 1};
    std::memcpy(flash.data(), vectors, sizeof vectors);
    std::memcpy(&flash[kProgram], program, sizeof program);
    std::memcpy(&flash[kList], list_.data(), 4 * list_.size());

    std::vector<uint8_t> elf(kFileOffset, 0);
    const auto put = [&](size_t at, uint32_t value, unsigned width) { std::memcpy(&elf[at], &value, width); };
    std::memcpy(elf.data(), "\x7f" "ELF\1\1\1", 7);
    put(16, 2, 2), put(18, 40, 2), put(20, 1, 4), put(24, flash_ + kProgram + 1, 4), put(28, 0x40, 4);
    put(40, 52, 2), put(42, 32, 2), put(44, 1, 2);
    const auto size = static_cast<uint32_t>(flash.size());
    const uint32_t segment[] = {1, kFileOffset, flash_, flash_, size, size, 5, 4};
    std::memcpy(&elf[0x40], segment, sizeof segment);
    elf.insert(elf.end(), flash.begin(), flash.end());

    const std::filesystem::path path = directory_.path / "script.elf";
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(elf.data()), static_cast<std::streamsize>(elf.size()));
    return path;
  }

 private:
  struct Directory {
    std::filesystem::path path;
    Directory() {
      do {
        path = std::filesystem::temp_directory_path() / ("costar-script-" + std::to_string(std::random_device{}()));
      } while (!std::filesystem::create_directory(path));
    }
    Directory(const Directory&) = delete;
    ~Directory() {
      std::error_code ignored;
      std::filesystem::remove_all(path, ignored);
    }
  };

  RegisterScript& add(uint32_t what, uint32_t address, uint32_t mask, uint32_t value) {
    list_.insert(list_.end(), {what, address, mask, value});
    return *this;
  }

  uint32_t flash_;
  Directory directory_;
  std::vector<uint32_t> list_;
};

inline std::string machine(const std::string& name, const std::filesystem::path& firmware, const std::string& board) {
  return "[[machine]]\nname = \"" + name + "\"\nimage = \"" + firmware.generic_string() + "\"\nboard = \"" + board + "\"\n";
}

inline uint32_t ram_word(World& world, uint32_t machine, uint32_t n) {
  const Frame bytes = world.machine(machine).read_variable("0x20000000", 4 * n, 4);
  uint32_t word = 0;
  std::memcpy(&word, bytes.data(), 4);
  return word;
}

inline std::string warnings(const World& world) {
  std::string all;
  for (const TraceRecord& r : world.trace().records()) {
    if (r.label == "warning" || r.label == "unsupported") all += format(r) + "\n";
  }
  return all;
}

}  // namespace costar
