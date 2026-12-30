#include <doctest/doctest.h>

#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/image_file.hpp"
#include "costar/world.hpp"
#include "elf_file.hpp"
#include "toy.hpp"

using namespace costar::target;
namespace fs = std::filesystem;

namespace {

using Bytes = std::vector<uint8_t>;

// A directory of this test's own.
class Directory {
 public:
  Directory() {
    do {
      path_ = fs::temp_directory_path() / ("costar-images-" + std::to_string(std::random_device{}()));
    } while (!fs::create_directory(path_));
  }
  ~Directory() { fs::remove_all(path_); }
  fs::path write(const std::string& name, std::string_view text) const {
    std::ofstream(path_ / name, std::ios::binary) << text;
    return path_ / name;
  }
  fs::path write(const std::string& name, const Bytes& bytes) const {
    return write(name, std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size()));
  }

 private:
  fs::path path_;
};

BoardSpec arm_board() {
  return {.name = "small",
          .core = {.type = "cortex-m4"},
          .memories = {{.name = "flash", .base = 0x0800'0000, .size = 0x10000, .writable = false},
                       {.name = "ram", .base = 0x2000'0000, .size = 0x1000}}};
}

Firmware load(std::vector<ImageFile> images, std::vector<SymbolFile> symbols = {}) {
  return load_firmware(images, symbols, arm_board());
}

std::string error_of(const std::function<void()>& f) {
  try {
    f();
  } catch (const std::exception& error) {
    return error.what();
  }
  return "no error";
}

bool has(const std::string& text, std::string_view part) { return text.find(part) != std::string::npos; }

std::string hex(std::initializer_list<unsigned> bytes) {
  std::string text = ":";
  unsigned sum = 0;
  for (const unsigned byte : bytes) text += std::format("{:02X}", byte), sum += byte;
  return text + std::format("{:02X}\r\n", -sum & 0xff);
}

std::string srec(char type, std::initializer_list<unsigned> rest) {
  unsigned sum = static_cast<unsigned>(rest.size()) + 1;
  std::string text = std::format("S{}{:02X}", type, sum);
  for (const unsigned byte : rest) text += std::format("{:02X}", byte), sum += byte;
  return text + std::format("{:02X}\n", ~sum & 0xff);
}

void put(Bytes& to, size_t at, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) to[at + i] = static_cast<uint8_t>(value >> (8 * i));
}
void put_big(Bytes& to, size_t at, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) to[at + i] = static_cast<uint8_t>(value >> (24 - 8 * i));
}

Bytes uf2_block(uint32_t address, const Bytes& data, uint32_t number, uint32_t count, uint32_t family, uint32_t flags = 0x2000) {
  Bytes block(512);
  put(block, 0, 0x0a32'4655), put(block, 4, 0x9e5d'5157), put(block, 508, 0x0ab1'6f30);
  put(block, 8, flags), put(block, 12, address), put(block, 16, static_cast<uint32_t>(data.size()));
  put(block, 20, number), put(block, 24, count), put(block, 28, family);
  std::ranges::copy(data, block.begin() + 32);
  return block;
}

Bytes operator+(Bytes a, const Bytes& b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

uint32_t crc32(std::span<const uint8_t> bytes) {
  uint32_t crc = ~0u;
  for (const uint8_t byte : bytes) {
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) crc = crc >> 1 ^ (crc & 1 ? 0xedb8'8320u : 0);
  }
  return ~crc;
}

Bytes uimage(const Bytes& data, uint32_t load, uint32_t entry, uint8_t architecture = 2, uint8_t type = 5, uint8_t compression = 0) {
  Bytes header(64);
  put_big(header, 0, 0x2705'1956), put_big(header, 12, static_cast<uint32_t>(data.size()));
  put_big(header, 16, load), put_big(header, 20, entry), put_big(header, 24, crc32(data));
  header[29] = architecture, header[30] = type, header[31] = compression;
  put_big(header, 4, crc32(header));
  return header + data;
}

}  // namespace

// Add a fourth section to elf_file(), with one vendor record and one scope.
static Bytes with_attributes(const Bytes& data, uint8_t scope = 1) {
  Bytes file = elf_file(ElfImage::kArm, 0x0800'0000, {0, 0, 0, 0}, {});
  Bytes section = Bytes{'A', 0, 0, 0, 0, 'a', 'e', 'a', 'b', 'i', 0, scope, 0, 0, 0, 0} + data;
  put(section, 1, section.size() - 1);
  put(section, 12, section.size() - 11);
  file[48] = 4;
  put(file, 0xf8 + 4, 0x7000'0003);
  put(file, 0xf8 + 16, file.size());
  put(file, 0xf8 + 20, section.size());
  return file + section;
}

TEST_CASE("Cortex-M boards reject Arm ELFs that require another profile before reset") {
  const Directory dir;
  const auto attempt = [&](const Bytes& data) {
    const auto file = dir.write("app.elf", with_attributes(data));
    return error_of([&] { load({{.file = file}}); });
  };
  CHECK(has(attempt({5, 'R', '8', 0, 6, 10, 7, 'R'}), "is for Cortex-R, and board small has a cortex-m4"));
  CHECK(has(attempt({6, 10, 7, 'A'}), "Cortex-A"));
  CHECK(has(attempt({6, 10, 7, 'S'}), "Cortex-A or Cortex-R"));
  CHECK(has(attempt({6, 15, 7, 0}), "Cortex-R"));  // Armv8-R needs no explicit profile
  CHECK(has(attempt({6, 14}), "Cortex-A"));
  CHECK(attempt({6, 10}) == "no error");  // generic Armv7
  CHECK(attempt({6, 17}) == "no error");
  CHECK(attempt({6, 13, 7, 'M'}) == "no error");
  CHECK(attempt({5, 7, 'R', 0, 6, 10, 7, 0}) == "no error");  // embedded in a name
  CHECK(has(attempt({32, 1, 'v', 0, 128, 1, 128, 1, 7, 'R'}), "Cortex-R"));

  Bytes other = with_attributes({7, 'R'});
  other[other.size() - 13] = 'x';  // another vendor
  CHECK(parse_elf(other, "vendor").arm_profile == 0);
  CHECK(parse_elf(with_attributes({1, 0, 7, 'R'}, 2), "section").arm_profile == 0);
  const auto symbols = dir.write("symbols.elf", with_attributes({7, 'A'}));
  CHECK(has(error_of([&] { load({}, {{.file = symbols}}); }), "Cortex-A"));
}

TEST_CASE("Arm build attributes stay inside their vendor and file records") {
  const auto malformed = [](const Bytes& file) {
    return has(error_of([&] { parse_elf(file, "bad"); }), "malformed Arm build attributes");
  };
  CHECK(malformed(with_attributes({5, 'x'})));  // no terminator
  CHECK(malformed(with_attributes({7, 128})));
  CHECK(malformed(with_attributes({7, 128, 128, 128, 128, 16})));
  Bytes file = with_attributes({7, 'M'});
  put(file, file.size() - 6, 4);  // length smaller than the scope header
  CHECK(malformed(file));
  put(file, file.size() - 6, 8);  // extends beyond the vendor
  CHECK(malformed(file));
  put(file, file.size() - 17, 0);
  CHECK(malformed(file));
}

TEST_CASE("Intel HEX loads its data, over all three kinds of addresses") {
  const Directory dir;
  const fs::path file = dir.write("a.hex", hex({2, 0, 0, 4, 0x08, 0x00}) + hex({4, 0, 4, 0, 5, 6, 7, 8}) +
                                               hex({4, 0, 0, 0, 1, 2, 3, 4}) + hex({2, 0x01, 0x00, 0, 9, 10}) +
                                               hex({2, 0, 0, 2, 0x20, 0x00}) + hex({4, 0, 0, 5, 0x08, 0, 0, 0xc1}) +
                                               hex({0, 0, 0, 1}));
  CHECK(image_format(file) == ImageFormat::Hex);
  BoardSpec board = arm_board();
  const ElfImage image = load_firmware({{.file = file}}, {}, board).image;
  REQUIRE(image.segments.size() == 2);
  CHECK(image.segments[0].address == 0x0800'0000);
  CHECK(image.segments[0].bytes == Bytes{1, 2, 3, 4, 5, 6, 7, 8});
  CHECK(image.segments[1].address == 0x0800'0100);
  CHECK(image.segments[1].bytes == Bytes{9, 10});
  CHECK(image.entry == 0x0800'00c1);
  CHECK(image.machine == ElfImage::kArm);
  CHECK(image.symbols.empty());

  // A segment's addresses wrap at 64 KiB.
  board.memories.push_back({.name = "low", .base = 0, .size = 0x40000});
  const fs::path low = dir.write("low.hex", hex({2, 0, 0, 2, 0x20, 0x00}) + hex({4, 0xff, 0xfe, 0, 1, 2, 3, 4}) + hex({0, 0, 0, 1}));
  const ElfImage wrapped = load_firmware({{.file = low}}, {}, board).image;
  REQUIRE(wrapped.segments.size() == 2);
  CHECK(wrapped.segments[0].address == 0x2'0000);
  CHECK(wrapped.segments[0].bytes == Bytes{3, 4});
  CHECK(wrapped.segments[1].address == 0x2'fffe);
}

TEST_CASE("a damaged HEX file says in which line") {
  const Directory dir;
  const std::string base = hex({2, 0, 0, 4, 0x08, 0x00}), end = hex({0, 0, 0, 1});
  const auto error = [&](const std::string& text) {
    const fs::path file = dir.write("bad.hex", text);
    return error_of([&] { load({{.file = file, .format = ImageFormat::Hex}}); });
  };
  CHECK(has(error(base + ":0400000001020304F3\n" + end), "line 2 has a wrong checksum"));
  CHECK(has(error(base + ":04000000010203\n" + end), "line 2 is not an Intel HEX record"));
  CHECK(has(error(base + hex({1, 0, 0, 0, 1})), "has no end record"));
  CHECK(has(error(base + hex({1, 0, 0, 7, 1}) + end), "line 2 has the unknown record type 0x07"));
  CHECK(has(error(base + hex({1, 0, 0, 0, 1}) + hex({1, 0, 0, 0, 2}) + end), "has both 0x01 and 0x02 for 0x08000000 (line 3)"));
  CHECK(error(base + hex({1, 0, 0, 0, 1}) + hex({1, 0, 0, 0, 1}) + end) == "no error");
}

TEST_CASE("S-records load with addresses of any width") {
  const Directory dir;
  const std::string text = srec('0', {0, 0, 'h', 'i'}) + srec('3', {0x08, 0, 0, 0, 1, 2}) + srec('3', {0x08, 0, 0, 2, 3}) +
                           srec('5', {0, 2}) + srec('7', {0x08, 0, 0, 1});
  const fs::path file = dir.write("a.srec", text);
  CHECK(image_format(file) == ImageFormat::Srec);
  const ElfImage image = load({{.file = file}}).image;
  REQUIRE(image.segments.size() == 1);
  CHECK(image.segments[0].bytes == Bytes{1, 2, 3});
  CHECK(image.entry == 0x0800'0001);
  const auto error = [&](const std::string& bad) {
    const fs::path other = dir.write("bad.srec", bad);
    return error_of([&] { load({{.file = other}}); });
  };
  CHECK(has(error(srec('3', {0x08, 0, 0, 0, 1}) + srec('5', {0, 2}) + srec('7', {0, 0, 0, 0})), "counts 2 records, and there are 1"));
  CHECK(has(error(srec('3', {0x08, 0, 0, 0, 1})), "has no end record"));
  CHECK(has(error(srec('1', {0x40, 0, 1}) + srec('9', {0, 0})), "1 bytes at 0x00004000 are outside small's memory"));
}

TEST_CASE("UF2 files load the blocks of one family") {
  const Directory dir;
  const Bytes a = uf2_block(0x0800'0100, {3, 4}, 1, 2, 7), b = uf2_block(0x0800'0000, {1, 2}, 0, 2, 7);
  const fs::path file = dir.write("a.uf2", a + b);
  CHECK(image_format(file) == ImageFormat::Uf2);
  const ElfImage image = load({{.file = file}}).image;
  REQUIRE(image.segments.size() == 2);
  CHECK(image.segments[0].bytes == Bytes{1, 2});
  CHECK(has(error_of([&] { load({{.file = dir.write("cut.uf2", a)}}); }), "has 1 of 2 blocks"));
  const fs::path two = dir.write("two.uf2", a + b + uf2_block(0x0800'0000, {9}, 0, 1, 8) + uf2_block(0, {9}, 0, 1, 9, 1));
  CHECK(has(error_of([&] { load({{.file = two}}); }), "family = (0x00000007, 0x00000008)"));
  CHECK(load({{.file = two, .family = 8}}).image.segments.front().bytes == Bytes{9});
  CHECK(has(error_of([&] { load({{.file = two, .family = 5}}); }), "has no blocks of family 0x00000005"));
}

TEST_CASE("UF2 blocks that are for no memory count, and load nothing") {
  constexpr uint32_t kFamily = 0x2000, kNotMainFlash = 1;
  const Directory dir;
  const auto loads = [&](const char* name, const Bytes& file, std::optional<uint32_t> family = {}) {
    const Firmware firmware = load({{.file = dir.write(name, file), .family = family}});
    return firmware.image.segments.size() == 1 && firmware.image.segments[0].bytes == Bytes{1, 2};
  };
  const Bytes flash = uf2_block(0x0800'0000, {1, 2}, 0, 2, 7);
  const Bytes comment = uf2_block(0, {9}, 1, 2, 7, kFamily | kNotMainFlash);
  CHECK(loads("comment.uf2", flash + comment));
  CHECK(loads("first.uf2", comment + flash));
  CHECK(loads("anyone's.uf2", flash + uf2_block(0, {9}, 1, 2, 0, kNotMainFlash)));
  CHECK(has(error_of([&] { loads("only.uf2", comment); }), "has nothing for a flash memory"));
  CHECK(has(error_of([&] { loads("three.uf2", flash + uf2_block(0, {9}, 1, 3, 7, kFamily | kNotMainFlash)); }), "has 2 of 3 blocks"));
  // Another family's say nothing about this one's.
  const Bytes other = uf2_block(0x0800'0000, {1, 2}, 0, 1, 8);
  CHECK(has(error_of([&] { loads("theirs.uf2", flash + other + uf2_block(0, {9}, 1, 2, 8, kFamily | kNotMainFlash), 7); }),
            "has 1 of 2 blocks"));
  CHECK(loads("both.uf2", flash + comment + other, 8));
}

TEST_CASE("a uImage is where U-Boot would have loaded it") {
  const Directory dir;
  const Bytes data{1, 2, 3, 4};
  const fs::path file = dir.write("uImage", uimage(data, 0x2000'0000, 0x2000'0001));
  CHECK(image_format(file) == ImageFormat::Uimage);
  const ElfImage image = load({{.file = file}}).image;
  REQUIRE(image.segments.size() == 1);
  CHECK(image.segments[0].address == 0x2000'0000);
  CHECK(image.segments[0].bytes == data);
  CHECK(image.entry == 0x2000'0001);
  const auto error = [&](const Bytes& bytes) {
    const fs::path other = dir.write("other", bytes);
    return error_of([&] { load({{.file = other}}); });
  };
  CHECK(has(error(uimage(data, 0x2000'0000, 0, 2, 5, 1)), "is compressed with gzip"));
  CHECK(has(error(uimage(data, 0x2000'0000, 0, 2, 4)), "several files"));
  CHECK(has(error(uimage(data, 0x2000'0000, 0, 22)), "neither 32-bit Arm nor RISC-V"));
  CHECK(has(error(uimage(data, 0x2000'0000, 0, 26)), "is for RISC-V, and board small has a cortex-m4"));
  Bytes damaged = uimage(data, 0x2000'0000, 0);
  damaged.back() ^= 1;
  CHECK(has(error(damaged), "wrong checksum"));
  damaged[20] ^= 1;
  CHECK(has(error(damaged), "damaged uImage header"));
  // For U-Boot itself to load, it is where the user puts it.
  const ElfImage raw = load({{.file = file, .format = ImageFormat::Binary, .address = 0x0800'0000}}).image;
  CHECK(raw.segments.front().bytes.size() == 68);
}

TEST_CASE("a raw binary needs an address, and only a raw binary has one") {
  const Directory dir;
  const fs::path file = dir.write("a.bin", Bytes{0, 1, 2});
  CHECK(!image_format(file));
  CHECK(load({{.file = file, .address = 0x0800'0010}}).image.segments.front().address == 0x0800'0010);
  CHECK(has(error_of([&] { load({{.file = file}}); }), "A raw binary needs its address"));
  CHECK(has(error_of([&] { load({{.file = file, .format = ImageFormat::Binary}}); }), "needs an address"));
  const fs::path uf2 = dir.write("a.uf2", uf2_block(0x0800'0000, {1}, 0, 1, 7));
  CHECK(has(error_of([&] { load({{.file = uf2, .address = 0}}); }), "says itself where it goes"));
  CHECK(has(error_of([&] { load({{.file = file, .address = 0x0800'fffe}}); }),
            "3 bytes at 0x0800fffe are outside small's memory (flash 0x08000000..0x0800ffff, ram 0x20000000..0x20000fff)"));
}

TEST_CASE("files of one machine may not overlap") {
  const Directory dir;
  const fs::path a = dir.write("a.bin", Bytes(16, 1)), b = dir.write("b.bin", Bytes(16, 2));
  const Firmware both = load({{.file = b, .address = 0x0800'0010}, {.file = a, .address = 0x0800'0000}});
  REQUIRE(both.image.segments.size() == 2);
  CHECK(both.image.segments[0].bytes == Bytes(16, 1));
  CHECK(both.elfs.empty());
  const std::string error = error_of([&] { load({{.file = a, .address = 0x0800'0000}, {.file = b, .address = 0x0800'000c}}); });
  CHECK(has(error, "b.bin: overlaps"));
  CHECK(has(error, "a.bin at 0x0800000c..0x0800000f"));
}

namespace {

toy::Program marking(uint32_t mark) {
  toy::Program program;
  program.label("start").li(1, toy::kSystem).label("mark").li(2, mark).store(2, 1).variable("counter", toy::kRam);
  return program.label("end").wfi().jump("end");
}

Bytes code_of(const fs::path& elf) { return load_elf(elf).segments.front().bytes; }

}  // namespace

TEST_CASE("symbols come from separate files, which must be of the same build") {
  const Directory dir;
  const fs::path elf = marking(7).write("marking"), other = marking(8).write("marking8");
  const fs::path raw = dir.write("marking.bin", code_of(elf));
  const TargetSpec board = toy::spec();
  const auto firmware = [&](std::vector<ImageFile> images, std::vector<SymbolFile> symbols) {
    return load_firmware(images, symbols, board.board);
  };
  const Firmware with_symbols = firmware({{.file = raw, .address = 0}}, {{.file = elf}});
  REQUIRE(with_symbols.image.find("mark") != nullptr);
  CHECK(with_symbols.elfs == std::vector<fs::path>{elf});
  CHECK(with_symbols.image.segments.size() == 1);
  CHECK(has(error_of([&] { firmware({{.file = raw, .address = 0}}, {{.file = other}}); }),
            "is of another build than " + raw.string() + ": mark, at 0x00000008, differs"));
  CHECK(firmware({{.file = raw, .address = 0}}, {{.file = other, .check = false}}).image.find("mark") != nullptr);
  CHECK(has(error_of([&] { firmware({{.file = raw, .address = 0x800}}, {{.file = elf}}); }), "has symbols for code that no image has"));

  // An image without the last function's end.
  Bytes most = code_of(elf);
  most.resize(most.size() - 8);
  const ImageFile cut{.file = dir.write("cut.bin", most), .address = 0};
  CHECK(has(error_of([&] { firmware({cut}, {{.file = elf}}); }), "has end at 0x"));
  CHECK(has(error_of([&] { firmware({cut}, {{.file = elf}}); }), "which no image has in full"));
  CHECK(firmware({cut}, {{.file = elf, .check = false}}).image.find("end") != nullptr);
  // The rest may be in another.
  const Bytes whole = code_of(elf);
  const fs::path rest = dir.write("rest.bin", {whole.end() - 8, whole.end()});
  CHECK(firmware({cut, {.file = rest, .address = static_cast<uint32_t>(most.size())}}, {{.file = elf}}).image.find("end") != nullptr);

  // Two files with the same names: one says which.
  const Firmware two = firmware({{.file = elf, .module = "boot"}}, {{.file = other, .check = false}});
  CHECK(two.image.modules == std::vector<std::string>{"boot", "marking8"});
  CHECK(two.image.qualified("boot:mark").module == 0);
  CHECK(two.image.qualified("marking8:mark").name == "mark");
  CHECK(!two.image.qualified("main.c:mark").module);
  CHECK(has(error_of([&] { firmware({{.file = elf}}, {{.file = elf}}); }), "two ELF files of a machine are named marking"));
}

TEST_CASE("a stripped image takes the symbols that its debug link names") {
  const Directory dir;
  const fs::path original = marking(7).write("linked");
  std::ifstream in(original, std::ios::binary);
  const Bytes whole{std::istreambuf_iterator<char>(in), {}};
  // An ELF without symbols but with a section that names the file with them.
  Bytes stripped = whole;
  const auto end = static_cast<uint32_t>(stripped.size());
  const std::string_view names("\0.gnu_debuglink\0", 16);
  stripped.resize(end + 16 + 16 + 80);
  std::ranges::copy(names, stripped.begin() + end);
  std::ranges::copy(std::string_view("full.dbg"), stripped.begin() + end + 16);
  put(stripped, end + 28, crc32(whole));
  put(stripped, 32, end + 32);
  stripped[46] = 40;
  stripped[48] = 2, stripped[50] = 0;  // two sections, and the first has their names
  put(stripped, end + 32 + 4, 3), put(stripped, end + 32 + 16, end), put(stripped, end + 32 + 20, 16);
  put(stripped, end + 72, 1), put(stripped, end + 72 + 4, 1), put(stripped, end + 72 + 16, end + 16);
  put(stripped, end + 72 + 20, 16);
  const fs::path file = dir.write("app.elf", stripped);
  const auto load_it = [&] { return load_firmware({{.file = file}}, {}, toy::board()); };

  CHECK(load_it().image.symbols.empty());
  const fs::path beside = dir.write("full.dbg", whole);
  CHECK(load_it().image.find("mark") != nullptr);
  CHECK(load_it().elfs == std::vector<fs::path>{beside});
  CHECK(load_it().image.modules == std::vector<std::string>{"app"});
  Bytes another = whole;
  another.push_back(0);
  dir.write("full.dbg", another);
  CHECK(has(error_of(load_it), "does not go with"));
}

TEST_CASE("a world runs a machine from several files") {
  const Directory dir;
  // The program marks what the other file has.
  toy::Program program;
  program.label("start").li(1, toy::kSystem).li(3, 0x800).load(2, 3).store(2, 1).label("end").wfi().jump("end");
  const fs::path elf = program.write("reads");
  TargetSpec spec = toy::spec();
  spec.images = {{.file = elf}, {.file = dir.write("data.bin", Bytes{9, 0, 0, 0}), .address = 0x800}};
  costar::World world;
  world.add_machine(elf, spec);
  world.run_until(1000);
  REQUIRE(world.trace().records().size() == 1);
  CHECK((*world.trace().records().begin()).value == 9);
}
