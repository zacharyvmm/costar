#include <dlfcn.h>
#include <elf.h>
#include <link.h>
#include <unistd.h>

#include "costar/image_symbols.hpp"
#include "costar/object_file.hpp"

namespace costar {

ImageSymbols::ImageSymbols(const std::filesystem::path& path, const void* inside) : file_(path.string()) {
  Dl_info info{};
  link_map* loaded = nullptr;
  if (dladdr1(inside, &info, reinterpret_cast<void**>(&loaded), RTLD_DL_LINKMAP) == 0 || loaded == nullptr) {
    throw std::runtime_error(file_ + ": can't find where it is loaded");
  }
  const uint64_t base = loaded->l_addr;
  const ObjectFile file(path);
  const auto header = file.at<ElfW(Ehdr)>(0);

  const uint64_t page = static_cast<uint64_t>(sysconf(_SC_PAGESIZE));
  std::vector<Range> read_only;  // once relocated
  for (size_t i = 0; i < header.e_phnum; ++i) {
    const auto segment = file.at<ElfW(Phdr)>(header.e_phoff + i * sizeof(ElfW(Phdr)));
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
    const auto table = file.at<ElfW(Shdr)>(header.e_shoff + i * sizeof(ElfW(Shdr)));
    if (table.sh_type != SHT_SYMTAB) continue;
    const auto strings = file.at<ElfW(Shdr)>(header.e_shoff + table.sh_link * sizeof(ElfW(Shdr)));
    const std::string_view names = file.part(strings.sh_offset, strings.sh_size);
    for (uint64_t at = 0; at + sizeof(ElfW(Sym)) <= table.sh_size; at += sizeof(ElfW(Sym))) {
      const auto symbol = file.at<ElfW(Sym)>(table.sh_offset + at);
      const int type = symbol.st_info & 0xf;
      const bool named = (type == STT_OBJECT || type == STT_FUNC) && symbol.st_shndx != SHN_UNDEF;
      if (named) add(text_in(names, symbol.st_name), {base + symbol.st_value, symbol.st_size});
    }
  }
}

}  // namespace costar
