#include <dlfcn.h>
#include <mach-o/loader.h>
#include <mach-o/nlist.h>

#include <cstring>
#include <optional>
#include <stdexcept>

#include "costar/image_symbols.hpp"
#include "costar/object_file.hpp"

namespace costar {

// Everything is read from the loaded copy, whose symbol table is in memory
// too: the file can hold several processors' code.
ImageSymbols::ImageSymbols(const std::filesystem::path& path, const void* inside) : file_(path.string()) {
  Dl_info info{};
  if (dladdr(inside, &info) == 0 || info.dli_fbase == nullptr) {
    throw std::runtime_error(file_ + ": can't find where it is loaded");
  }
  const char* const header = static_cast<const char*>(info.dli_fbase);
  const auto commands = reinterpret_cast<const mach_header_64*>(header)->ncmds;

  const char* const first = header + sizeof(mach_header_64);
  const auto for_each_command = [&](uint32_t kind, const auto& use) {
    const char* at = first;
    for (uint32_t i = 0; i < commands; ++i) {
      const auto* command = reinterpret_cast<const load_command*>(at);
      if (command->cmd == kind) use(at);
      at += command->cmdsize;
    }
  };

  // What to add to an address in the file.
  std::optional<uint64_t> slide;
  for_each_command(LC_SEGMENT_64, [&](const char* at) {
    const auto& segment = *reinterpret_cast<const segment_command_64*>(at);
    const bool has_header = segment.fileoff == 0 && segment.filesize != 0;
    if (has_header) slide = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(header)) - segment.vmaddr;
  });
  if (!slide) throw std::runtime_error(file_ + ": malformed Mach-O file");

  const char* linkedit = nullptr;  // where the file's offset 0 would be in it
  for_each_command(LC_SEGMENT_64, [&](const char* at) {
    const auto& segment = *reinterpret_cast<const segment_command_64*>(at);
    const uint64_t begin = *slide + segment.vmaddr;
    const bool writable = (segment.initprot & 2) != 0 && (segment.flags & SG_READ_ONLY) == 0;  // 2: VM_PROT_WRITE
    if ((segment.initprot & 1) != 0) loaded_.push_back({begin, begin + segment.vmsize, writable});
    if (std::strncmp(segment.segname, SEG_LINKEDIT, sizeof segment.segname) == 0) {
      linkedit = reinterpret_cast<const char*>(static_cast<uintptr_t>(begin - segment.fileoff));
    }
  });

  for_each_command(LC_SYMTAB, [&](const char* at) {
    const auto& table = *reinterpret_cast<const symtab_command*>(at);
    if (linkedit == nullptr) return;
    const std::string_view names(linkedit + table.stroff, table.strsize);
    const auto* symbols = reinterpret_cast<const nlist_64*>(linkedit + table.symoff);
    for (uint32_t i = 0; i < table.nsyms; ++i) {
      const nlist_64& symbol = symbols[i];
      if ((symbol.n_type & N_STAB) != 0 || (symbol.n_type & N_TYPE) != N_SECT) continue;
      std::string_view name = text_in(names, symbol.n_un.n_strx);
      if (!name.starts_with('_')) continue;  // the compiler's own label: C's names all have one more underscore
      name.remove_prefix(1);
      add(name, {*slide + symbol.n_value, 0});
    }
  });
}

}  // namespace costar
