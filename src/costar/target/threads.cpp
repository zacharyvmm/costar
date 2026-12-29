#include "costar/target/threads.hpp"

#include <algorithm>
#include <cstring>
#include <string_view>

#include "costar/debug_types.hpp"

namespace costar::target {

namespace {

uint32_t word_at(const System& system, uint32_t address, size_t core) {
  uint8_t bytes[4] = {};
  const_cast<System&>(system).bus(core).read_block(address, bytes);
  uint32_t value = 0;
  std::memcpy(&value, bytes, 4);
  return value;
}

// The thread structure that `pointer` points to: where its name is.
void find_name(const DataType* pointer, std::string_view field, uint32_t& offset, uint32_t& size) {
  if (pointer == nullptr || pointer->real().kind != DataType::Kind::Pointer || pointer->real().element == nullptr) return;
  const std::optional<DataType::Field> name = find_field(pointer->real().element->real(), field);
  if (!name || name->type->real().kind != DataType::Kind::Array) return;
  offset = static_cast<uint32_t>(name->offset);
  size = static_cast<uint32_t>(name->type->real().size);
}

}  // namespace

Threads::Threads(const Firmware& firmware) : firmware_(firmware) {
  for (uint16_t module = 0; module < firmware.elfs.size(); ++module) {
    const auto symbol = [&](std::string_view name) -> const ElfImage::Symbol* {
      const auto found = std::ranges::find_if(firmware.image.symbols, [&](const ElfImage::Symbol& s) {
        return s.module == module && s.name == name;
      });
      return found == firmware.image.symbols.end() ? nullptr : &*found;
    };
    const ElfImage::Symbol* kernel = symbol("_kernel");
    const ElfImage::Symbol* one_tcb = symbol("pxCurrentTCB");
    const ElfImage::Symbol* tcb = one_tcb != nullptr ? one_tcb : symbol("pxCurrentTCBs");  // on several cores
    if (kernel == nullptr && tcb == nullptr) continue;
    const DebugTypes types(firmware.elfs[module]);
    if (kernel != nullptr) {  // _kernel.cpus[core].current
      const auto variable = types.variable("_kernel");
      if (!variable || variable->type == nullptr) continue;
      const auto cpus = find_field(variable->type->real(), "cpus");
      if (!cpus || cpus->type->real().element == nullptr) continue;
      const auto current = find_field(cpus->type->real().element->real(), "current");
      if (!current) continue;
      Rtos zephyr{.module = module, .current = static_cast<uint32_t>(kernel->address + cpus->offset + current->offset), .running = {}};
      zephyr.stride = static_cast<uint32_t>(cpus->type->real().element->real().size);
      zephyr.cores = zephyr.stride == 0 ? 1 : static_cast<uint32_t>(cpus->type->real().size / zephyr.stride);
      find_name(current->type, "name", zephyr.name_offset, zephyr.name_size);
      if (const ElfImage::Symbol* entry = symbol("z_thread_entry")) zephyr.entry = entry->address;
      found_.push_back(zephyr);
      continue;
    }
    Rtos freertos{.module = module, .current = tcb->address, .running = {}};
    if (const ElfImage::Symbol* running = symbol("xSchedulerRunning")) freertos.running = running->address;
    if (const auto variable = types.variable(tcb->name); variable && variable->type != nullptr) {
      const DataType* pointer = variable->type;
      if (tcb != one_tcb) {
        pointer = pointer->real().element;
        freertos.stride = 4;
        freertos.cores = static_cast<uint32_t>(variable->type->real().size / 4);
      }
      find_name(pointer, "pcTaskName", freertos.name_offset, freertos.name_size);
    }
    found_.push_back(freertos);
  }
}

const Threads::Rtos* Threads::of(uint16_t module) const {
  const auto found = std::ranges::find(found_, module, &Rtos::module);
  return found == found_.end() ? nullptr : &*found;
}

uint32_t Threads::current(const System& system, uint16_t module, size_t core) const {
  const Rtos* rtos = of(module);
  if (rtos == nullptr || (rtos->running && word_at(system, *rtos->running, core) == 0)) return 0;
  if (rtos->cores > 1) return core < rtos->cores ? word_at(system, rtos->current + static_cast<uint32_t>(core) * rtos->stride, core) : 0;
  // A kernel for one core: the first runs it, unless the firmware is several
  // programs, and then whichever runs code of this one.
  return core == 0 || firmware_.elfs.size() > 1 ? word_at(system, rtos->current, core) : 0;
}

bool Threads::starts_thread(uint32_t address) const {
  return std::ranges::any_of(found_, [&](const Rtos& rtos) { return rtos.entry != 0 && rtos.entry == address; });
}

std::string Threads::name(const System& system, uint16_t module, uint32_t thread, size_t core) const {
  const Rtos* rtos = of(module);
  if (rtos == nullptr) return "";
  std::vector<uint8_t> bytes(rtos->name_size);
  const_cast<System&>(system).bus(core).read_block(thread + rtos->name_offset, bytes);
  const std::string text(bytes.begin(), std::ranges::find(bytes, 0));
  const bool printable = std::ranges::all_of(text, [](unsigned char c) { return c >= 0x20 && c < 0x7F; });
  if (!text.empty() && printable) return text;

  const ElfImage::Symbol* variable = firmware_.image.at(thread);
  if (variable == nullptr) return "";
  std::string_view name = variable->name;
  for (const std::string_view prefix : {"_k_thread_obj_", "z_"}) {
    if (name.starts_with(prefix)) name.remove_prefix(prefix.size());
  }
  for (const std::string_view suffix : {"_threads", "_thread"}) {
    if (name.size() > suffix.size() && name.ends_with(suffix)) name.remove_suffix(suffix.size());
  }
  return std::string(name);
}

}  // namespace costar::target
