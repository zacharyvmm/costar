#include <windows.h>

#include <stdexcept>

#include "costar/image_symbols.hpp"
#include "costar/object_file.hpp"

namespace costar {

// GCC and Clang (MinGW-w64) leave a COFF symbol table in the file unless told
// to strip it.  It isn't loaded.
ImageSymbols::ImageSymbols(const std::filesystem::path& path, const void* inside) : file_(path.string()) {
  HMODULE loaded = nullptr;
  constexpr DWORD kByAddress = GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT;
  if (!GetModuleHandleExW(kByAddress, static_cast<LPCWSTR>(inside), &loaded)) {
    throw std::runtime_error(file_ + ": can't find where it is loaded");
  }
  const uint64_t base = reinterpret_cast<uintptr_t>(loaded);
  const ObjectFile file(path);
  const uint64_t at = static_cast<uint64_t>(file.at<IMAGE_DOS_HEADER>(0).e_lfanew) + sizeof(DWORD);  // after "PE\0\0"
  const auto header = file.at<IMAGE_FILE_HEADER>(at);

  std::vector<uint64_t> sections;  // where each begins
  for (size_t i = 0; i < header.NumberOfSections; ++i) {
    const uint64_t first = at + sizeof header + header.SizeOfOptionalHeader;
    const auto section = file.at<IMAGE_SECTION_HEADER>(first + i * sizeof(IMAGE_SECTION_HEADER));
    const uint64_t begin = base + section.VirtualAddress;
    sections.push_back(begin);
    if ((section.Characteristics & IMAGE_SCN_MEM_DISCARDABLE) != 0) continue;  // debugging information, relocations
    if ((section.Characteristics & IMAGE_SCN_MEM_READ) == 0) continue;
    loaded_.push_back({begin, begin + section.Misc.VirtualSize, (section.Characteristics & IMAGE_SCN_MEM_WRITE) != 0});
  }

  if (header.PointerToSymbolTable == 0) return;
  const uint64_t end = header.PointerToSymbolTable + uint64_t{header.NumberOfSymbols} * sizeof(IMAGE_SYMBOL);
  const std::string_view names = file.part(end, file.at<DWORD>(end));  // the size counts itself
  for (uint64_t i = 0; i < header.NumberOfSymbols; ++i) {
    const auto symbol = file.at<IMAGE_SYMBOL>(header.PointerToSymbolTable + i * sizeof(IMAGE_SYMBOL));
    i += symbol.NumberOfAuxSymbols;
    const bool kept = symbol.StorageClass == IMAGE_SYM_CLASS_EXTERNAL || symbol.StorageClass == IMAGE_SYM_CLASS_STATIC;
    const int section = symbol.SectionNumber;  // from 1; others are special
    if (!kept || section < 1 || static_cast<size_t>(section) > sections.size()) continue;
    // A name of up to 8 characters is there itself.
    const std::string_view short_name(reinterpret_cast<const char*>(symbol.N.ShortName), sizeof symbol.N.ShortName);
    const bool is_short = symbol.N.Name.Short != 0;
    const std::string_view name = is_short ? short_name.substr(0, short_name.find('\0')) : text_in(names, symbol.N.Name.Long);
    if (name.starts_with('.')) continue;  // a section
    add(name, {sections[static_cast<size_t>(section) - 1] + symbol.Value, 0});
  }
}

}  // namespace costar
