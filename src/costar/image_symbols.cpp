#include "costar/image_symbols.hpp"

#ifdef __linux__
#include <dlfcn.h>
#include <elf.h>
#include <link.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <type_traits>

namespace costar {

namespace {

#ifdef __linux__
template <class T>
T read_at(const std::vector<char>& file, uint64_t offset, const std::string& name) {
  static_assert(std::is_trivially_copyable_v<T>);
  if (offset > file.size() || sizeof(T) > file.size() - offset) throw std::runtime_error(name + ": malformed ELF file");
  T value;
  std::memcpy(&value, file.data() + offset, sizeof value);
  return value;
}
#endif

// The image's memory as the firmware left it.  AddressSanitizer may have
// poisoned what lies between its variables.
[[gnu::no_sanitize("address")]] void copy_bytes(volatile uint8_t* to, const volatile uint8_t* from, size_t size) {
  for (size_t i = 0; i < size; ++i) to[i] = from[i];
}

}  // namespace

#ifdef __linux__
ImageSymbols::ImageSymbols(const std::filesystem::path& path, const void* inside) : file_(path.string()) {
  Dl_info info{};
  link_map* loaded = nullptr;
  if (dladdr1(inside, &info, reinterpret_cast<void**>(&loaded), RTLD_DL_LINKMAP) == 0 || loaded == nullptr) {
    throw std::runtime_error(file_ + ": can't find where it is loaded");
  }
  const uint64_t base = loaded->l_addr;

  std::ifstream in(path, std::ios::binary);
  const std::vector<char> file{std::istreambuf_iterator<char>(in), {}};
  const auto header = read_at<ElfW(Ehdr)>(file, 0, file_);

  const uint64_t page = static_cast<uint64_t>(sysconf(_SC_PAGESIZE));
  std::vector<Range> read_only;  // once relocated
  for (size_t i = 0; i < header.e_phnum; ++i) {
    const auto segment = read_at<ElfW(Phdr)>(file, header.e_phoff + i * sizeof(ElfW(Phdr)), file_);
    const uint64_t begin = base + segment.p_vaddr;
    const uint64_t end = begin + segment.p_memsz;
    if (segment.p_type == PT_LOAD && (segment.p_flags & PF_R) != 0) {
      loaded_.push_back({begin, end, (segment.p_flags & PF_W) != 0});
    }
    if (segment.p_type == PT_GNU_RELRO) read_only.push_back({begin, end / page * page, false});
  }
  // The first range that holds an address decides.
  loaded_.insert(loaded_.begin(), read_only.begin(), read_only.end());

  for (size_t i = 0; i < header.e_shnum; ++i) {
    const auto table = read_at<ElfW(Shdr)>(file, header.e_shoff + i * sizeof(ElfW(Shdr)), file_);
    if (table.sh_type != SHT_SYMTAB) continue;
    const auto strings = read_at<ElfW(Shdr)>(file, header.e_shoff + table.sh_link * sizeof(ElfW(Shdr)), file_);
    if (strings.sh_offset > file.size() || strings.sh_size > file.size() - strings.sh_offset) {
      throw std::runtime_error(file_ + ": malformed ELF file");
    }
    const char* names = file.data() + strings.sh_offset;
    for (uint64_t at = 0; at + sizeof(ElfW(Sym)) <= table.sh_size; at += sizeof(ElfW(Sym))) {
      const auto symbol = read_at<ElfW(Sym)>(file, table.sh_offset + at, file_);
      const int type = symbol.st_info & 0xf;
      const bool named = (type == STT_OBJECT || type == STT_FUNC) && symbol.st_shndx != SHN_UNDEF;
      if (!named || symbol.st_name >= strings.sh_size) continue;
      const char* name = names + symbol.st_name;
      const size_t length = strnlen(name, strings.sh_size - symbol.st_name);
      std::vector<Symbol>& same = symbols_[std::string(name, length)];
      const Symbol found{base + symbol.st_value, symbol.st_size};
      if (std::ranges::find(same, found.address, &Symbol::address) == same.end()) same.push_back(found);
    }
  }
}
#else  // Mach-O and PE files have other tables
ImageSymbols::ImageSymbols(const std::filesystem::path& path, const void*) : file_(path.string()) {
  throw std::invalid_argument(file_ + ": variables of firmware built for the host can be named on Linux only");
}
#endif

Symbol ImageSymbols::symbol(std::string_view name) const {
  const auto found = symbols_.find(std::string(name));
  if (found == symbols_.end()) {
    throw std::invalid_argument(file_ + (symbols_.empty() ? " is stripped: it has no symbols"
                                                          : " has no variable or function " + std::string(name) +
                                                                " (the compiler drops unused ones)"));
  }
  if (found->second.size() > 1) {
    throw std::invalid_argument(file_ + " has several symbols named " + std::string(name));
  }
  return found->second.front();
}

const ImageSymbols::Range* ImageSymbols::find(uint64_t address, size_t size) const {
  const auto range = std::ranges::find_if(loaded_, [&](const Range& r) { return address >= r.begin && address < r.end; });
  return range == loaded_.end() || size > range->end - address ? nullptr : &*range;
}

bool ImageSymbols::read(uint64_t address, std::span<uint8_t> to) const {
  if (find(address, to.size()) == nullptr) return false;
  copy_bytes(to.data(), reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(address)), to.size());
  return true;
}

bool ImageSymbols::can_write(uint64_t address, size_t size) const {
  const Range* range = find(address, size);
  return range != nullptr && range->writable;
}

bool ImageSymbols::write(uint64_t address, std::span<const uint8_t> from) {
  if (!can_write(address, from.size())) return false;
  copy_bytes(reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(address)), from.data(), from.size());
  return true;
}

}  // namespace costar
