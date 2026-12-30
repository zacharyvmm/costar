#include "costar/target/target_cpu.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>

namespace costar::target {

std::vector<DeviceSpec> devices_of(const TargetSpec& spec) {
  std::vector<DeviceSpec> devices = board_devices(spec.board, *spec.types);
  for (const auto& [board_name, name] : spec.device_names) {
    const auto device = std::ranges::find(devices, board_name, &DeviceSpec::name);
    if (device == devices.end()) {
      throw std::invalid_argument(std::format("board {} has no device \"{}\"", spec.board.name, board_name));
    }
    device->name = name;
  }
  return devices;
}

Firmware load_firmware(const std::filesystem::path& firmware, const TargetSpec& spec) {
  std::vector<ImageFile> single;
  if (spec.images.empty()) single.push_back({.file = firmware});
  Firmware loaded = load_firmware(spec.images.empty() ? single : spec.images, spec.symbols, spec.board);
  if (spec.entry) {
    const auto riscv = [](const CoreSpec& core) { return core.type.starts_with("rv"); };
    if (!riscv(spec.board.core) || !std::ranges::all_of(spec.board.other_cores, riscv)) {
      throw std::invalid_argument("board " + spec.board.name + ": entry requires a RISC-V board");
    }
    if (*spec.entry & 1) throw std::invalid_argument("board " + spec.board.name + ": entry must be an even address");
    loaded.image.entry = *spec.entry;
  }
  return loaded;
}

TargetCpu::TargetCpu(const std::filesystem::path& firmware, TargetSpec spec, Outside& machine)
    : Cpu(/*runs_ahead=*/true),
      spec_(std::move(spec)),
      firmware_(load_firmware(firmware, spec_)),
      machine_(machine) {
  for (const Hook& hook : spec_.hooks) add_hook(hook);
}

// ── Hooks ─────────────────────────────────────────────────────────────

std::unique_ptr<Hooks> TargetCpu::make_hooks() const {
  auto* self = const_cast<TargetCpu*>(this);
  return std::make_unique<Hooks>(firmware_, spec_.board, [self](Time at, std::string_view label, uint32_t value, std::string text) {
    self->trace(at, label, value, std::move(text));
  });
}

void TargetCpu::check_hook(const Hook& hook) const {
  hooks_ ? hooks_->check(hook) : make_hooks()->check(hook);
  if (system_) Hooks::check_registers(hook, *system_);
}

void TargetCpu::add_hook(const Hook& hook) {
  check_hook(hook);
  with_hooks([&](Hooks& hooks) { hooks.add(hook); });
}

void TargetCpu::add_first_hook(const Hook& hook) {
  check_hook(hook);
  with_hooks([&](Hooks& hooks) { hooks.add_first(hook); });
}

void TargetCpu::with_hooks(const std::function<void(Hooks&)>& add) {
  if (hooks_) return add(*hooks_);
  hooks_ = make_hooks();
  add(*hooks_);
  if (system_) hooks_->attach(*system_);
}

void TargetCpu::check_return() const {
  if (!system_) throw std::invalid_argument("the machine is off");
  const Calls calls(firmware_);
  const size_t core = system_->present_core();
  const uint32_t pc = system_->core(core).pc();
  const ElfImage::Symbol* function = calls.at(pc);
  if (function == nullptr || function->address != pc) {
    throw std::invalid_argument(std::format("no function is about to start at 0x{:x}: run to one first", pc));
  }
  const std::string problem = calls.why_stay(*system_, *function, core);
  if (!problem.empty()) throw std::invalid_argument("can't return from " + problem);
}

void TargetCpu::return_from_call(int64_t value) {
  check_return();
  const Calls calls(firmware_);
  const size_t core = system_->present_core();
  calls.leave(*system_, *calls.at(system_->core(core).pc()), value, core);
}

std::optional<TargetCpu::Call> TargetCpu::call() const {
  if (!system_) return std::nullopt;
  const Calls calls(firmware_);
  const size_t core = system_->present_core();
  const uint32_t pc = system_->core(core).pc();
  const ElfImage::Symbol* function = calls.at(pc);
  if (function == nullptr || function->address != pc) return std::nullopt;
  Call call{.function = function->name, .arguments = {}};
  for (const Calls::Value& value : calls.arguments(*system_, *function, core)) {
    call.arguments.emplace_back(value.name, calls.text(*system_, value, core));
  }
  return call;
}

// ── Power ─────────────────────────────────────────────────────────────

void TargetCpu::power_on(Time now) {
  if (system_) return;
  executed_to_ = 0;
  stop_reported_ = false;
  at_breakpoint_ = false;
  system_ = std::make_unique<System>(spec_.board, firmware_.image, static_cast<Outside&>(*this), now, *spec_.types, persistent_);
  persistent_.clear();
  start_system();
  for (const auto& [target, value] : inputs_) system_->input(target.first, target.second, value);
}

void TargetCpu::translate() {
  if (translation_ == nullptr) {
    translation_ = translate::Translation::of(firmware_.image, firmware_name_, system_->core().translator(), spec_.translate);
  }
  system_->use(translation_);
}

void TargetCpu::power_off() {
  if (!system_) return;
  for (const MemorySpec& memory : spec_.board.memories) {
    if (memory.persistent) persistent_[memory.name] = system_->memory(memory.name)->bytes;
  }
  end_system();
}

void TargetCpu::start_system() {
  translate();
  for (const uint32_t address : breakpoints_) system_->set_breakpoint(address, true);
  if (hooks_) hooks_->attach(*system_);
  if (watcher_ != nullptr) watcher_->started(*system_);
}

void TargetCpu::end_system() {
  if (hooks_) hooks_->detach();
  if (system_ != nullptr && watcher_ != nullptr) watcher_->ended(std::move(system_));
  system_.reset();
}

void TargetCpu::watch(SystemWatcher* watcher) {
  watcher_ = watcher;
  if (system_ != nullptr && watcher_ != nullptr) watcher_->started(*system_);
}

bool TargetCpu::joins_medium(std::string_view device) const {
  return system_ && system_->joins_medium(board_name(device));
}

void TargetCpu::hold_in_reset(bool held) {
  if (system_) system_->hold_in_reset(held);
}

// ── Running ───────────────────────────────────────────────────────────

Cpu::State TargetCpu::run(Time horizon) {
  if (!system_) return State::Exited;
  const System::Stop stop = system_->run_awake(horizon);
  at_breakpoint_ = stop == System::Stop::Breakpoint || stop == System::Stop::Paused;
  executed_to_ = stop == System::Stop::Horizon ? horizon : 0;
  report_stop();
  return state();
}

void TargetCpu::advance_to(Time now) {
  if (!system_) return;
  // The world's horizons rule this out, unless something reached into this
  // machine that the world doesn't know can.
  if (executed_to_ > now && executed_to_ - now > 1) {
    throw std::logic_error(std::format("something acts on a machine at {} ns, which has already run to {} ns: a model or "
                                       "plant must reach it over a wire, or in an event of its own",
                                       now, executed_to_));
  }
  while (system_->now() < now && system_->run(now) == System::Stop::Sent) {
  }
  report_stop();
}

void TargetCpu::log(Time at, std::string_view text) {
  if (!restoring_) machine_.log(at, text);
}

void TargetCpu::report_stop() {
  if (stop_reported_ || !system_->stopped()) return;
  stop_reported_ = true;
  machine_.trace(system_->stopped_at(), "stop", static_cast<uint32_t>(system_->status().value_or(0)), {});
}

Cpu::State TargetCpu::state() const {
  if (!system_ || system_->stopped()) return State::Exited;
  return system_->awake() || system_->next_event() <= system_->now() ? State::Awake : State::Halted;
}

std::optional<std::string> TargetCpu::failure() const {
  if (!system_ || system_->failure().empty()) return std::nullopt;
  return system_->failure();
}

std::vector<CpuRegister> TargetCpu::registers() {
  std::vector<CpuRegister> all;
  if (!system_) return all;
  for (size_t number = 0; number < system_->cores(); ++number) {
    const Core& core = system_->core(number);
    const std::string prefix = number == 0 ? "" : system_->core_name(number) + ".";
    for (size_t i = 0; i < core.registers().size(); ++i) {
      const Core::Register& reg = core.registers()[i];
      all.push_back({prefix + reg.name, reg.bits, core.read_register(i)});
    }
  }
  return all;
}

void TargetCpu::write_register(std::string_view name, uint64_t value) {
  std::string_view own_name = name;
  size_t number = 0;
  for (size_t other = 1; other < system_->cores(); ++other) {
    const std::string prefix = system_->core_name(other) + ".";
    if (name.starts_with(prefix)) number = other, own_name = name.substr(prefix.size());
  }
  const std::vector<Core::Register>& names = system_->core(number).registers();
  const auto found = std::ranges::find(names, own_name, &Core::Register::name);
  if (found == names.end()) throw std::invalid_argument("this CPU has no register " + std::string(name));
  system_->core(number).write_register(static_cast<size_t>(found - names.begin()), value);
}

void TargetCpu::set_breakpoint(uint64_t address, bool on) {
  const auto target = static_cast<uint32_t>(address);
  if (target != address) throw std::invalid_argument(std::format("no instruction at {:#x}", address));
  if (on) {
    breakpoints_.insert(target);
  } else {
    breakpoints_.erase(target);
  }
  if (system_) system_->set_breakpoint(target, on);
}

// ── Devices ───────────────────────────────────────────────────────────

std::string_view TargetCpu::machine_name(std::string_view board_device) const {
  const auto renamed = spec_.device_names.find(board_device);
  return renamed == spec_.device_names.end() ? board_device : std::string_view(renamed->second);
}

std::string_view TargetCpu::board_name(std::string_view machine_device) const {
  const auto renamed = std::ranges::find_if(spec_.device_names, [&](const auto& n) { return n.second == machine_device; });
  return renamed == spec_.device_names.end() ? machine_device : std::string_view(renamed->first);
}

void TargetCpu::receive_flagged(std::string_view device, Frame frame, uint32_t flags) {
  if (system_) system_->receive(board_name(device), std::move(frame), flags);
}

void TargetCpu::input(std::string_view device, uint32_t reg, uint32_t value) {
  const std::string_view name = board_name(device);
  inputs_[{std::string(name), reg}] = value;
  if (system_) system_->input(name, reg, value);
}

void TargetCpu::send_flagged(Time at, std::string_view device, Frame frame, uint32_t flags) {
  if (restoring_) return;
  machine_.send_flagged(at, machine_name(device), std::move(frame), flags);
}

void TargetCpu::set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) {
  if (restoring_) return;
  machine_.set_output(at, machine_name(device), reg, value);
}

void TargetCpu::drive_pins(Time at, std::string_view device, const PinDrive& drive) {
  if (restoring_) return;
  machine_.drive_pins(at, machine_name(device), drive);
}

void TargetCpu::trace(Time at, std::string_view label, uint32_t value, std::string text) {
  if (restoring_) return;
  machine_.trace(at, label, value, std::move(text));
}

// ── Memory ────────────────────────────────────────────────────────────

Symbol TargetCpu::symbol(std::string_view name) const {
  const ElfImage& firmware = firmware_.image;
  const ElfImage::Qualified wanted = firmware.qualified(name);
  const ElfImage::Symbol* found = nullptr;
  for (const ElfImage::Symbol& symbol : firmware.symbols) {
    if (symbol.name != wanted.name || (wanted.module && symbol.module != *wanted.module)) continue;
    if (found != nullptr && found->address != symbol.address) {
      const std::string instead =
          found->module == symbol.module
              ? "an address"
              : std::format("{0}:{2} or {1}:{2}", firmware.modules[found->module], firmware.modules[symbol.module], name);
      throw std::invalid_argument(std::format("several symbols are named {} (at {:#x} and {:#x}): use {}", name,
                                              found->address, symbol.address, instead));
    }
    if (found == nullptr || symbol.size > found->size) found = &symbol;
  }
  if (found == nullptr) {
    const char* why = !firmware.symbols.empty() ? ""
                      : firmware_.elfs.empty()  ? " (its files have none: name its ELF in symbols = [...])"
                                                : " (it is stripped)";
    throw std::invalid_argument(std::format("the firmware has no symbol {}{}", name, why));
  }
  return {found->address, found->size};
}

// Memory of any size, or one register of a peripheral that can show it
// without side effects.
bool TargetCpu::read(uint64_t address, std::span<uint8_t> to) const {
  if (address + to.size() > uint64_t{1} << 32) return false;
  const auto from = static_cast<uint32_t>(address);
  if (system_->read_memory(from, to)) return true;
  if (to.size() != 1 && to.size() != 2 && to.size() != 4) return false;
  System& system = const_cast<System&>(*system_);
  const System::AsCore as_first(system, 0);
  const std::optional<uint32_t> value = system.bus().peek(from, static_cast<unsigned>(to.size()));
  if (!value) return false;
  for (size_t i = 0; i < to.size(); ++i) to[i] = static_cast<uint8_t>(*value >> (8 * i));
  return true;
}

bool TargetCpu::write(uint64_t address, std::span<const uint8_t> from) {
  return can_write(address, from.size()) && system_->write_memory(static_cast<uint32_t>(address), from);
}

// Memory, flash included: not peripherals, whose registers do things.
bool TargetCpu::can_write(uint64_t address, size_t size) const {
  if (address + size > uint64_t{1} << 32) return false;
  std::vector<uint8_t> now(size);
  return const_cast<System&>(*system_).bus().read_block(static_cast<uint32_t>(address), now);
}

// ── Snapshots ─────────────────────────────────────────────────────────

std::vector<uint8_t> TargetCpu::save() {
  StateIo io;
  bool on = system_ != nullptr;
  std::vector<uint8_t> system = on ? system_->save() : std::vector<uint8_t>{};
  io(on, system, executed_to_, stop_reported_, at_breakpoint_);
  for (const MemorySpec& memory : spec_.board.memories) {
    if (!on && memory.persistent) io(persistent_[memory.name]);
  }
  io.count(inputs_.size());
  for (const auto& [target, value] : inputs_) {
    std::string device = target.first;
    uint32_t reg = target.second, level = value;
    io(device, reg, level);
  }
  bool has_hooks = hooks_ != nullptr;
  io(has_hooks);
  if (has_hooks) hooks_->state(io);
  return io.take();
}

void TargetCpu::restore(std::span<const uint8_t> snapshot) {
  StateIo io(snapshot);
  bool on = false;
  std::vector<uint8_t> system;
  io(on, system, executed_to_, stop_reported_, at_breakpoint_);
  end_system();
  persistent_.clear();
  if (on) {
    restoring_ = true;  // what a reset does outside is not part of the run
    system_ = std::make_unique<System>(spec_.board, firmware_.image, static_cast<Outside&>(*this), 0, *spec_.types);
    system_->restore(system);
    restoring_ = false;
  }
  for (const MemorySpec& memory : spec_.board.memories) {
    if (!on && memory.persistent) io(persistent_[memory.name]);
  }
  const size_t inputs = io.count(0);
  inputs_.clear();
  for (size_t i = 0; i < inputs; ++i) {
    std::string device;
    uint32_t reg = 0, level = 0;
    io(device, reg, level);
    inputs_[{device, reg}] = level;
  }
  bool has_hooks = false;
  io(has_hooks);
  hooks_ = has_hooks ? make_hooks() : nullptr;
  if (has_hooks) hooks_->state(io);
  if (on) start_system();
}

}  // namespace costar::target
