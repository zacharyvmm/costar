#include <doctest/doctest.h>

#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "costar/target/elf.hpp"

using namespace costar::target;

namespace {

void put(std::vector<uint8_t>& file, size_t at, uint32_t value, unsigned width) {
  if (file.size() < at + width) file.resize(at + width);
  for (unsigned i = 0; i < width; ++i) file[at + i] = static_cast<uint8_t>(value >> (8 * i));
}

// One loaded segment at 0x08000000 (run at 0x20000000) and one Thumb function.
std::vector<uint8_t> small_elf() {
  std::vector<uint8_t> file(0x200);
  std::memcpy(file.data(), "\x7f" "ELF\1\1\1", 7);
  put(file, 16, 2, 2);            // ET_EXEC
  put(file, 18, 40, 2);           // EM_ARM
  put(file, 24, 0x0800'0001, 4);  // entry
  put(file, 28, 0x40, 4), put(file, 42, 32, 2), put(file, 44, 1, 2);
  put(file, 32, 0x80, 4), put(file, 46, 40, 2), put(file, 48, 3, 2);
  // Program header.
  put(file, 0x40, 1, 4), put(file, 0x44, 0x180, 4), put(file, 0x48, 0x2000'0000, 4), put(file, 0x4c, 0x0800'0000, 4);
  put(file, 0x50, 4, 4), put(file, 0x54, 8, 4), put(file, 0x58, 5, 4);
  // Section headers: null, symbols, strings.
  put(file, 0xa8 + 4, 2, 4), put(file, 0xa8 + 16, 0x140, 4), put(file, 0xa8 + 20, 32, 4), put(file, 0xa8 + 24, 2, 4);
  put(file, 0xd0 + 4, 3, 4), put(file, 0xd0 + 16, 0x190, 4), put(file, 0xd0 + 20, 6, 4);
  // Symbol 1: main.
  put(file, 0x150, 1, 4), put(file, 0x154, 0x0800'0001, 4), put(file, 0x158, 4, 4), put(file, 0x15c, 0x12, 1);
  std::memcpy(&file[0x180], "\1\2\3\4", 4);
  std::memcpy(&file[0x190], "\0main", 6);
  return file;
}

}  // namespace

TEST_CASE("an ELF loads at its physical addresses, with symbols without the Thumb bit") {
  const ElfImage image = parse_elf(small_elf(), "small");
  CHECK(image.machine == ElfImage::kArm);
  CHECK(image.entry == 0x0800'0001);
  REQUIRE(image.segments.size() == 1);
  CHECK(image.segments[0].address == 0x0800'0000);
  CHECK(image.segments[0].bytes == std::vector<uint8_t>{1, 2, 3, 4});
  CHECK(image.segments[0].executable);
  REQUIRE(image.find("main") != nullptr);
  CHECK(image.find("main")->address == 0x0800'0000);
  REQUIRE(image.at(0x0800'0002) != nullptr);
  CHECK(image.at(0x0800'0002)->name == "main");
  CHECK(image.at(0x0800'0004) == nullptr);
}

TEST_CASE("a malformed ELF is an error, wherever it is cut") {
  const std::vector<uint8_t> file = small_elf();
  for (size_t size = 0; size < 0x196; ++size) {
    const std::vector<uint8_t> cut(file.begin(), file.begin() + static_cast<std::ptrdiff_t>(size));
    CHECK_THROWS_AS(parse_elf(cut, "cut"), std::runtime_error);
  }
}
