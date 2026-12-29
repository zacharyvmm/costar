#pragma once

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "costar/target/elf.hpp"

// Test programs as ELF files, so that the tests need no toolchain.
namespace costar::target {

// An executable with one segment, and symbols that are all in it.
inline std::vector<uint8_t> elf_file(uint16_t machine, uint32_t entry, const std::vector<uint8_t>& code,
                                     const std::vector<ElfImage::Symbol>& symbols, uint32_t before_entry = 0) {
  std::string names(1, '\0');
  std::vector<uint32_t> table(4, 0);  // the null symbol
  for (const ElfImage::Symbol& symbol : symbols) {
    const uint32_t info = symbol.kind == ElfImage::Symbol::Kind::Function ? 0x12 : 0x11;
    table.insert(table.end(), {static_cast<uint32_t>(names.size()), symbol.address, symbol.size, info | 1u << 16});
    names += symbol.name + '\0';
  }

  std::vector<uint8_t> file(0x200);
  const auto put = [&](size_t at, uint32_t value, unsigned width) { std::memcpy(&file[at], &value, width); };
  const auto append = [&](const void* data, size_t size) {
    const size_t at = file.size();
    file.resize(at + (size + 3) / 4 * 4);
    if (size != 0) std::memcpy(&file[at], data, size);
    return static_cast<uint32_t>(at);
  };
  const uint32_t address = entry - before_entry;
  const auto code_size = static_cast<uint32_t>(code.size());
  const auto symbols_size = static_cast<uint32_t>(table.size() * 4);
  const uint32_t code_at = append(code.data(), code_size);
  const uint32_t symbols_at = append(table.data(), symbols_size);
  const uint32_t names_at = append(names.data(), names.size());
  std::memcpy(file.data(), "\x7f" "ELF\1\1\1", 7);
  put(16, 2, 2), put(18, machine, 2), put(24, entry, 4);
  put(28, 0x40, 4), put(42, 32, 2), put(44, 1, 2);
  put(32, 0x80, 4), put(46, 40, 2), put(48, 3, 2);
  put(0x40, 1, 4), put(0x44, code_at, 4), put(0x48, address, 4), put(0x4c, address, 4), put(0x50, code_size, 4);
  put(0x54, code_size, 4), put(0x58, 5, 4);
  put(0xa8 + 4, 2, 4), put(0xa8 + 16, symbols_at, 4), put(0xa8 + 20, symbols_size, 4), put(0xa8 + 24, 2, 4);
  put(0xd0 + 4, 3, 4), put(0xd0 + 16, names_at, 4), put(0xd0 + 20, static_cast<uint32_t>(names.size()), 4);
  return file;
}

// Writes it into this process's own directory.
inline std::filesystem::path write_elf(const std::string& name, const std::vector<uint8_t>& file) {
  static const std::filesystem::path dir = [] {
    std::filesystem::path pattern;
    do {
      pattern = std::filesystem::temp_directory_path() / ("costar-toy-" + std::to_string(std::random_device{}()));
    } while (!std::filesystem::create_directory(pattern));
    static const struct Remove {
      std::filesystem::path dir;
      ~Remove() { std::filesystem::remove_all(dir); }
    } remove{pattern};
    return remove.dir;
  }();
  const std::filesystem::path path = dir / (name + ".elf");
  std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
  return path;
}

}  // namespace costar::target
