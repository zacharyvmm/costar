#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/elf.hpp"

namespace costar::target {

enum class ImageFormat { Elf, Hex, Srec, Uf2, Uimage, Binary };

// "elf", "hex", "srec", "uf2", "uimage" or "binary"
std::optional<ImageFormat> parse_image_format(std::string_view name);
// What the contents of `file` say it is.  nullopt: none of them, so it is a raw
// binary, or not for a microcontroller (an image built for the host, say).
std::optional<ImageFormat> image_format(const std::filesystem::path& file);

// A file that is in a machine's memories before the power comes on.
struct ImageFile {
  std::filesystem::path file;
  std::optional<ImageFormat> format = {};  // none: image_format()
  std::optional<uint32_t> address = {};    // Binary: where it goes.  The others say so themselves
  std::optional<uint32_t> family = {};     // Uf2: whose blocks, if the file is for several chips
  std::string module = {};                 // for its symbols (ElfImage::modules); "": the file's name without ".elf"
};

// An ELF file for its symbols and debug information only.
struct SymbolFile {
  std::filesystem::path file;
  std::string module = {};  // as in ImageFile
  bool check = true;        // that its code is what the images put there
};

struct Firmware {
  // What the images hold together: `segments` by address if they are of several
  // files, `entry` of the first image that has one, and the symbols of all.
  ElfImage image;
  // Those that have symbols or debug information, by `Symbol::module`: images
  // that are ELFs, the separate files of those that are stripped, symbol files.
  std::vector<std::filesystem::path> elfs;
};

// Throws std::runtime_error naming the file if one can't be read, two have the
// same addresses, one is outside the board's memories, or is for another core.
Firmware load_firmware(const std::vector<ImageFile>& images, const std::vector<SymbolFile>& symbols,
                       const BoardSpec& board);

}  // namespace costar::target
