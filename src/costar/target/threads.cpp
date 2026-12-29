#include "costar/target/threads.hpp"

#include <algorithm>
#include <cstring>
#include <string_view>

#include "costar/debug_types.hpp"

namespace costar::target {

namespace {

uint32_t word_at(const System& system, uint32_t address) {
  uint8_t bytes[4] = {};
  const_cast<System&>(system).bus().read_block(address, bytes);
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
    const ElfImage::Symbol* tcb = symbol("pxCurrentTCB");
    if (kernel == nullptr && tcb == nullptr) continue;
    const DebugTypes types(firmware.elfs[module]);
    if (kernel != nullptr) {  // _kernel.cpus[0].current
      const auto variable = types.variable("_kernel");
      if (!variable || variable->type == nullptr) continue;
      const auto cpus = find_field(variable->type->real(), "cpus");
      if (!cpus || cpus->type->real().element == nullptr) continue;
      const auto current = find_field(cpus->type->real().element->real(), "current");
      if (!current) continue;
      Rtos zephyr{.module = module, .current = static_cast<uint32_t>(kernel->address + cpus->offset + current->offset), .running = {}};
      find_name(current->type, "name", zephyr.name_offset, zephyr.name_size);
      if (const ElfImage::Symbol* entry = symbol("z_thread_entry")) zephyr.entry = entry->address;
      found_.push_back(zephyr);
      continue;
    }
    Rtos freertos{.module = module, .current = tcb->address, .running = {}};
    if (const ElfImage::Symbol* running = symbol("xSchedulerRunning")) freertos.running = running->address;
    if (const auto variable = types.variable("pxCurrentTCB")) {
      find_name(variable->type, "pcTaskName", freertos.name_offset, freertos.name_size);
    }
    found_.push_back(freertos);
  }
}

const Threads::Rtos* Threads::of(uint16_t module) const {
  const auto found = std::ranges::find(found_, module, &Rtos::module);
  return found == found_.end() ? nullptr : &*found;
}

uint32_t Threads::current(const System& system, uint16_t module) const {
  const Rtos* rtos = of(module);
  if (rtos == nullptr || (rtos->running && word_at(system, *rtos->running) == 0)) return 0;
  return word_at(system, rtos->current);
}

bool Threads::starts_thread(uint32_t address) const {
  return std::ranges::any_of(found_, [&](const Rtos& rtos) { return rtos.entry != 0 && rtos.entry == address; });
}

std::string Threads::name(const System& system, uint16_t module, uint32_t thread) const {
  const Rtos* rtos = of(module);
  if (rtos == nullptr) return "";
  std::vector<uint8_t> bytes(rtos->name_size);
  const_cast<System&>(system).bus().read_block(thread + rtos->name_offset, bytes);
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
