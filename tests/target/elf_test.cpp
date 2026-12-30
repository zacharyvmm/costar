#include <doctest/doctest.h>

#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/target/elf.hpp"
#include "costar/target/image_file.hpp"
#include "elf_file.hpp"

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

constexpr size_t kSegment = 0x34, kSections = 0x80, kSection = kSections + 40, kNames = kSection + 40;

// A linked image as objcopy flattens it, laid out as Hubris's: ET_REL, a segment
// that is only readable, its section, and the names of sections.
std::vector<uint8_t> flattened_elf() {
  std::vector<uint8_t> file(0x100);
  std::memcpy(file.data(), "\x7f" "ELF\1\1\1\x61", 8);
  put(file, 16, 1, 2);            // ET_REL
  put(file, 18, 40, 2);           // EM_ARM
  put(file, 20, 1, 4);
  put(file, 24, 0x0800'0009, 4);  // entry
  put(file, 28, kSegment, 4), put(file, 40, 52, 2), put(file, 42, 32, 2), put(file, 44, 1, 2);
  put(file, 32, kSections, 4), put(file, 46, 40, 2), put(file, 48, 3, 2), put(file, 50, 2, 2);
  put(file, kSegment, 1, 4), put(file, kSegment + 4, 0x54, 4);
  put(file, kSegment + 8, 0x0800'0000, 4), put(file, kSegment + 12, 0x0800'0000, 4);
  put(file, kSegment + 16, 12, 4), put(file, kSegment + 20, 12, 4), put(file, kSegment + 24, 4, 4);
  put(file, kSegment + 28, 0x20, 4);
  put(file, 0x54, 0x2000'0400, 4), put(file, 0x58, 0x0800'0009, 4), put(file, 0x5c, 0xe7fe, 4);
  put(file, kSection, 11, 4), put(file, kSection + 4, 1, 4), put(file, kSection + 8, 3, 4);
  put(file, kSection + 12, 0x0800'0000, 4), put(file, kSection + 16, 0x54, 4), put(file, kSection + 20, 12, 4);
  put(file, kNames, 1, 4), put(file, kNames + 4, 3, 4), put(file, kNames + 16, 0x60, 4), put(file, kNames + 20, 17, 4);
  std::memcpy(&file[0x60], "\0.shstrtab\0.sec1", 17);
  return file;
}

std::string error_of(const std::vector<uint8_t>& file) {
  try {
    parse_elf(file, "file");
  } catch (const std::runtime_error& error) {
    return error.what();
  }
  return "no error";
}

// What is wrong with the flattened image once `width` bytes at `at` are `value`.
std::string error_with(size_t at, uint32_t value, unsigned width = 4) {
  std::vector<uint8_t> file = flattened_elf();
  put(file, at, value, width);
  return error_of(file);
}

bool has(const std::string& text, std::string_view part) { return text.find(part) != std::string::npos; }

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

TEST_CASE("a linked image that was flattened to a relocatable ELF loads as an executable") {
  const std::vector<uint8_t> file = flattened_elf();
  const ElfImage image = parse_elf(file, "flattened");
  CHECK(image.machine == ElfImage::kArm);
  CHECK(image.entry == 0x0800'0009);
  REQUIRE(image.segments.size() == 1);
  CHECK(image.segments[0].address == 0x0800'0000);
  CHECK(image.segments[0].bytes == std::vector<uint8_t>(file.begin() + 0x54, file.begin() + 0x60));
  CHECK(image.segments[0].executable);  // though its flags don't say so
  CHECK(image.symbols.empty());

  const std::filesystem::path path = write_elf("flattened", file);
  CHECK(image_format(path) == ImageFormat::Elf);
  const BoardSpec board{.name = "small",
                        .core = {.type = "cortex-m4"},
                        .memories = {{.name = "flash", .base = 0x0800'0000, .size = 0x1000, .writable = false}}};
  const Firmware firmware = load_firmware({{.file = path}}, {}, board);
  CHECK(firmware.image.entry == image.entry);
  REQUIRE(firmware.image.segments.size() == 1);
  CHECK(firmware.image.segments[0].bytes == image.segments[0].bytes);
}

TEST_CASE("an object file is not a target image") {
  std::vector<uint8_t> object = flattened_elf();
  put(object, 28, 0, 4), put(object, 42, 0, 2), put(object, 44, 0, 2);
  CHECK(has(error_of(object), "is not a 32-bit little-endian Arm or RISC-V executable"));
  CHECK_FALSE(is_target_elf(write_elf("object", object)));
  // Nor are those of other kinds, with program headers or not.
  // ET_DYN, EM_RISCV, EM_386, 64-bit
  for (const auto& [at, value] : {std::pair{16, 3}, {18, 243}, {18, 3}, {4, 2}}) {
    CAPTURE(at);
    std::vector<uint8_t> other = flattened_elf();
    put(other, static_cast<size_t>(at), static_cast<uint32_t>(value), at == 4 ? 1 : 2);
    CHECK_FALSE(is_target_elf(write_elf("other", other)));
    CHECK(has(error_of(other), "is not a 32-bit little-endian Arm or RISC-V executable"));
  }
}

TEST_CASE("a relocatable ELF that has yet to be linked is an error") {
  CHECK(has(error_with(kNames + 4, 9), "has relocations"));
  CHECK(has(error_with(kNames + 4, 4), "has relocations"));
  CHECK(has(error_with(kNames + 4, 2), "has symbols"));
  CHECK(has(error_with(kNames + 4, 19), "has a section of type 19"));  // SHT_RELR
  CHECK(has(error_with(kSection + 4, 8), "has a section of type 8"));  // SHT_NOBITS
  CHECK(has(error_with(48, 0, 2), "has no sections"));
  CHECK(has(error_with(kSection + 8, 0), "has no section that is loaded"));
  CHECK(has(error_with(kSection + 12, 0), "no segment loads at its address"));
  CHECK(has(error_with(kSection + 12, 0x0800'0004), "no segment loads at its address"));
  CHECK(has(error_with(kSection + 16, 0x58), "no segment loads at its address"));
  CHECK(has(error_with(kSection + 20, 13), "no segment loads at its address"));
}

TEST_CASE("a flattened image with a malformed layout is an error") {
  CHECK(has(error_with(6, 0, 1), "header is malformed"));
  CHECK(has(error_with(28, 0), "header is malformed"));
  CHECK(has(error_with(kSections + 4, 9), "section zero"));
  CHECK(has(error_with(kSection + 4, 3), "loadable string table"));
  CHECK(has(error_with(20, 0), "header is malformed"));
  CHECK(has(error_with(42, 0, 2), "header is malformed"));
  CHECK(has(error_with(46, 0, 2), "header is malformed"));
  CHECK(has(error_with(28, 0xffff'fff0), "is truncated or malformed"));
  CHECK(has(error_with(32, 0xffff'fff0), "is truncated or malformed"));
  CHECK(has(error_with(kSegment, 2), "not to be loaded"));  // PT_DYNAMIC
  CHECK(has(error_with(kSegment + 4, 0xffff'fff0), "is truncated or malformed"));
  CHECK(has(error_with(kSegment + 8, 0x2000'0000), "runs elsewhere"));
  CHECK(has(error_with(kSegment + 16, 8), "not all in the file"));
  CHECK(has(error_with(kSegment + 20, 16), "not all in the file"));
  CHECK(has(error_with(kNames + 16, 0xffff'fff0), "is truncated or malformed"));
  CHECK(has(error_with(24, 0x0800'0008), "entry point"));
  CHECK(has(error_with(24, 0x0800'000d), "entry point"));
  CHECK(has(error_with(24, 0x07ff'ffff), "entry point"));

  std::vector<uint8_t> beyond = flattened_elf();
  put(beyond, kSegment + 8, 0xffff'fff8, 4), put(beyond, kSegment + 12, 0xffff'fff8, 4);
  CHECK(has(error_of(beyond), "beyond the last address"));

  std::vector<uint8_t> overlapping = flattened_elf();
  const std::vector<uint8_t> segment(overlapping.begin() + kSegment, overlapping.begin() + kSegment + 32);
  put(overlapping, 28, 0x100, 4), put(overlapping, 44, 2, 2);
  overlapping.insert(overlapping.end(), segment.begin(), segment.end());
  overlapping.insert(overlapping.end(), segment.begin(), segment.end());
  CHECK(has(error_of(overlapping), "segments that overlap"));
  put(overlapping, 0x120 + 8, 0x0800'000c, 4), put(overlapping, 0x120 + 12, 0x0800'000c, 4);
  CHECK(parse_elf(overlapping, "adjacent").segments.size() == 2);

  const std::vector<uint8_t> file = flattened_elf();
  for (size_t size = 0; size < kNames + 40; ++size) {
    const std::vector<uint8_t> cut(file.begin(), file.begin() + static_cast<std::ptrdiff_t>(size));
    CHECK_THROWS_AS(parse_elf(cut, "cut"), std::runtime_error);
  }
}
