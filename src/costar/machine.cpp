#include "costar/machine.hpp"

#include <algorithm>
#include <charconv>
#include <format>
#include <stdexcept>

#include "costar.h"
#include "costar/can_bus.hpp"
#include "costar_can.h"
#include "costar/usb_packets.hpp"
#include "costar_gpio.h"
#include "costar_uart.h"

namespace costar {

namespace {

std::string frame_text(std::string_view device, const Frame& frame) {
  static constexpr char kDigits[] = "0123456789abcdef";
  std::string text(device);
  text += ' ';
  text.reserve(text.size() + 2 * frame.size());
  for (uint8_t byte : frame) {
    text += kDigits[byte >> 4];
    text += kDigits[byte & 0xf];
  }
  return text;
}

// "uart0 framing noise", "uart0 break 13"
std::string line_text(std::string_view device, uint32_t flags) {
  static constexpr std::pair<uint32_t, std::string_view> kNames[] = {
      {COSTAR_UART_PARITY, " parity"},   {COSTAR_UART_FRAMING, " framing"}, {COSTAR_UART_NOISE, " noise"},
      {COSTAR_UART_OVERRUN, " overrun"}, {COSTAR_UART_BREAK, " break"},
  };
  std::string text(device);
  for (const auto& [flag, name] : kNames) {
    if (flags & flag) text += name;
  }
  if (const uint32_t bits = COSTAR_UART_BREAK_LENGTH(flags)) text += std::format(" {}", bits);
  return text;
}

}  // namespace

Machine::Machine(uint32_t id, const std::optional<std::filesystem::path>& image,
                 const std::vector<DeviceSpec>& devices, std::optional<target::TargetSpec> target, const Time& now,
                 Trace& trace, Touched& touched)
    : id_(id), now_(now), trace_(trace), touched_(touched), image_file_(image) {
  const bool target_binary = image && (target::image_format(*image) || (target && !target->images.empty()));
  if (target_binary) {
    if (!target) throw std::invalid_argument(image->string() + " is a target binary: it needs a board");
    if (!devices.empty()) throw std::invalid_argument(image->string() + " gets its devices from its board");
    cpu_ = std::make_unique<target::TargetCpu>(*image, std::move(*target), effects_);
    devices_ = Devices(cpu_->devices());
  } else {
    if (target) {
      throw std::invalid_argument("a board needs a target binary (an ELF for Arm or RISC-V)" +
                                  (image ? ", which " + image->string() + " is not" : std::string()));
    }
    auto fibers = std::make_unique<FiberCpu>(image, this, now);
    fibers_ = fibers.get();
    cpu_ = std::move(fibers);
    devices_ = Devices(devices);
  }
  boot();
}

Machine::Machine(uint32_t id, const MakeCpu& make_cpu, const Time& now, Trace& trace, Touched& touched)
    : id_(id), now_(now), trace_(trace), touched_(touched), cpu_(make_cpu(effects_)) {
  if (!cpu_->runs_ahead()) throw std::invalid_argument("a CPU made elsewhere must run ahead of the world");
  devices_ = Devices(cpu_->devices());
  boot();
}

// The image's destructors may still call costar.h: unload it while the
// machine and its CPU exist.
Machine::~Machine() { cpu_->power_off(); }

void Machine::boot() {
  cpu_->power_on(now_);
  if (in_reset_ && cpu_->has_reset_pin()) cpu_->hold_in_reset(true);
  powered_ = has_supply_ = true;
  failure_noted_ = false;
  leave_media(/*plain=*/true);
  // A passive machine's registers drive its pins again.
  for (const auto& [dev, wired] : wired_) {
    if (wired.pins != 0 && pins_by_registers(dev)) note_pins(now_, dev, drive_by_registers(dev));
    const std::map<uint32_t, uint32_t>& values = devices_.get<Registers>(dev)->values;
    for (const uint32_t reg : wired.registers) {
      if (values.contains(reg)) note_register(now_, dev, reg, values.at(reg));
    }
  }
  touched_.add(id_);
}

// ── Power ─────────────────────────────────────────────────────────────

void Machine::power_off() {
  if (!has_supply_) return;
  has_supply_ = false;
  if (!powered_) return trace_.record({now_, id_, "power", 0});  // held in reset
  catch_up();
  shut_down({now_, id_, "power", 0});
}

void Machine::set_reset_pin(bool low) {
  if (low == in_reset_) return;
  in_reset_ = low;
  if (!has_supply_) return;
  if (cpu_->has_reset_pin()) {
    catch_up();
    trace_.record({now_, id_, "reset", low ? 0u : 1u});
    cpu_->hold_in_reset(low);
    touched_.add(id_);
  } else if (low) {
    catch_up();
    shut_down({now_, id_, "reset", 0});
  } else {
    boot();
    trace_.record({now_, id_, "reset", 1});
  }
}

void Machine::shut_down(TraceRecord why) {
  check_stacks();
  cpu_->power_off();
  touched_.add(id_);
  powered_ = false;
  work_ps_ = 0;
  for (const auto& [dev, deadline] : watchdogs_) devices_.get<Registers>(dev)->values[COSTAR_WDT_CTRL] = 0;
  watchdogs_.clear();
  trace_.record(std::move(why));
  const auto drop = [this](int dev, const Frame& frame) {
    trace_.record({now_, id_, "drop", static_cast<uint32_t>(frame.size()), devices_.at(dev)->name});
  };
  for (const Waiting& sent : outbox_) drop(sent.dev, sent.frame);  // never left
  outbox_.clear();
  leave_media(/*plain=*/false);
  // Nothing drives its pins any more, and firmware finds what drives them as new.
  for (const auto& [dev, wired] : wired_) {
    if (wired.pins != 0 && pins_by_registers(dev) && has_firmware()) {
      std::map<uint32_t, uint32_t>& values = devices_.get<Registers>(dev)->values;
      for (uint32_t reg = COSTAR_GPIO_OUTPUTS; reg <= COSTAR_GPIO_PULL_DOWN; ++reg) values.erase(reg);
    }
    if (wired.pins != 0) note_pins(now_, dev, {});
    for (const uint32_t reg : wired.registers) {
      if (has_firmware()) devices_.get<Registers>(dev)->values.erase(reg);
      add_pin_change({now_, devices_.at(dev)->name, reg, 2});
    }
  }
  for (int dev = 0; dev < static_cast<int>(devices_.size()); ++dev) {
    Channel* channel = devices_.get<Channel>(dev);
    if (channel == nullptr) continue;
    for (const Arrived& arrived : channel->received) drop(dev, arrived.frame);  // never read
    channel->received.clear();
  }
}

void Machine::power_on() {
  if (has_supply_) return;
  has_supply_ = true;
  if (!in_reset_ || cpu_->has_reset_pin()) boot();
  trace_.record({now_, id_, "power", 1});
}

// ── Running ───────────────────────────────────────────────────────────

Time Machine::next_event() const {
  Time next = fibers_ != nullptr ? fibers_->next_event() : cpu_->next_event();
  for (const auto& [dev, deadline] : watchdogs_) next = std::min(next, deadline);
  return next;
}

void Machine::advance_to(Time now) {
  if (!watchdogs_.empty()) expire_watchdogs();
  fibers_ != nullptr ? fibers_->advance_to(now) : cpu_->advance_to(now);
}

void Machine::expire_watchdogs() {
  const auto due = std::ranges::find_if(watchdogs_, [this](const auto& w) { return w.second <= now_; });
  if (due == watchdogs_.end()) return;
  const int dev = due->first;
  const uint32_t resets = ++devices_.get<Registers>(dev)->values[COSTAR_WDT_RESETS];
  shut_down({now_, id_, "watchdog", resets, devices_.at(dev)->name});  // stops every watchdog
  boot();
}

Cpu::State Machine::run(Time horizon) {
  if (fibers_ != nullptr) {
    const Cpu::State state = fibers_->run(horizon);
    if (fibers_->has_overrun()) record_overrun(*fibers_->take_overrun());
    return state;
  }
  const Cpu::State state = cpu_->run(horizon);
  if (state == Cpu::State::Exited) note_failure();
  return state;
}

void Machine::note_failure() {
  if (failure_noted_) return;
  const std::optional<std::string> why = cpu_->failure();
  if (!why) return;
  failure_noted_ = true;
  failures_.push_back({cpu_->clock(), id_, *why});
}

void Machine::catch_up() {
  if (!cpu_->runs_ahead()) return;
  cpu_->advance_to(now_);
  note_failure();
  touched_.add(id_);
}

void Machine::set_stack_check(const StackCheck& check) {
  if (fibers_ == nullptr) throw std::invalid_argument("a stack check needs an image built for the host");
  fibers_->set_stack_check(check);
}

void Machine::check_stacks() {
  if (fibers_ == nullptr) return;
  for (const ThreadStack& thread : fibers_->scan_overruns()) record_overrun(thread);
}

void Machine::record_overrun(const ThreadStack& thread) {
  overruns_.push_back({now_, id_, thread});
  trace_.record({now_, id_, "stack", static_cast<uint32_t>(std::min<size_t>(thread.used, UINT32_MAX)),
                 std::format("{} used {} bytes, {} allowed", thread.name, thread.used, thread.limit)});
}

// ── Host side ─────────────────────────────────────────────────────────

void Machine::deliver(std::string_view device, Frame frame, uint32_t flags) {
  if (!powered_) {
    devices_.get<Channel>(device);  // throws if `device` is not a channel
    trace_.record({now_, id_, "drop", static_cast<uint32_t>(frame.size()), std::string(device)});
    return;
  }
  Channel& channel = devices_.get<Channel>(device);
  catch_up();
  record_frame(now_, "rx", devices_.find(device), frame, flags);
  if (fibers_ == nullptr) {
    cpu_->receive_flagged(device, std::move(frame), flags);
    note_failure();
  } else {
    channel.received.push_back({std::move(frame), flags});
    raise_irq_of(devices_.find(device));
  }
  touched_.add(id_);
}

void Machine::record_frame(Time at, const char* label, int dev, const Frame& frame, uint32_t flags) {
  const std::string& device = devices_.at(dev)->name;
  const uint32_t medium = chan_medium(dev);
  // The host records whole transfers, which take many packets.
  if (medium == COSTAR_MEDIUM_USB && !media_.at(dev).shows_packets) return;
  if (medium == COSTAR_MEDIUM_CAN && flags != 0) {
    const uint32_t kind = COSTAR_CAN_KIND(flags);
    if (kind == COSTAR_CAN_RESET) return;
    if (kind != COSTAR_CAN_OFFER) {
      return trace_.record({at, id_, "can", kind, device + " " + describe_can_message(flags, frame)});
    }
  } else if (flags != 0) {
    trace_.record({at, id_, "line", flags, line_text(device, flags)});
  }
  trace_.record({at, id_, label, static_cast<uint32_t>(frame.size()), frame_text(device, frame)});
}

uint32_t Machine::chan_medium(int dev) const {
  const auto medium = media_.find(dev);
  return medium == media_.end() ? COSTAR_MEDIUM_NONE : medium->second.kind;
}

bool Machine::put_on(std::string_view device, uint32_t medium, bool shows_packets) {
  devices_.get<Channel>(device);  // throws if `device` is not a channel
  const bool joins = cpu_->joins_medium(device);
  media_[devices_.find(device)] = {medium, joins, shows_packets};
  return joins;
}

void Machine::leave_media(bool plain) {
  for (const auto& [dev, medium] : media_) {
    if (medium.kind == COSTAR_MEDIUM_USB && !plain) outbox_.push_back({now_, dev, usb::packet(usb::Bus::Detached), 0});
    if (medium.kind != COSTAR_MEDIUM_CAN) continue;
    const uint32_t flags = COSTAR_CAN_FLAGS(COSTAR_CAN_RESET, 0) | (plain && !medium.joins_by_itself ? COSTAR_CAN_PLAIN : 0);
    outbox_.push_back({now_, dev, {}, flags});
  }
}

std::optional<Frame> Machine::receive(std::string_view device) {
  std::optional<Arrived> arrived = receive_flagged(device);
  return arrived ? std::optional(std::move(arrived->frame)) : std::nullopt;
}

std::optional<Arrived> Machine::receive_flagged(std::string_view device) {
  std::deque<Arrived>& received = devices_.get<Channel>(device).received;
  if (received.empty()) return std::nullopt;
  touched_.add(id_);
  Arrived arrived = std::move(received.front());
  received.pop_front();
  return arrived;
}

void Machine::note(std::string label, uint32_t value, std::string text) {
  trace_.record({now_, id_, std::move(label), value, std::move(text)});
}

bool Machine::has_received(std::string_view device) const {
  const Channel* channel = devices_.get<Channel>(devices_.find(device));
  return channel != nullptr && !channel->received.empty();
}

void Machine::send(std::string_view device, Frame frame, uint32_t flags) {
  const int dev = devices_.find(device);
  devices_.get<Channel>(device);  // throws if `device` is not a channel
  if (!powered_) {  // an unpowered transmitter sends nothing
    trace_.record({now_, id_, "drop", static_cast<uint32_t>(frame.size()), std::string(device)});
    return;
  }
  catch_up();
  // A CPU that runs ahead may have sent a frame a moment later already.
  const auto later = std::ranges::upper_bound(outbox_, now_, {}, &Waiting::at);
  outbox_.insert(later, {now_, dev, std::move(frame), flags});
  touched_.add(id_);
}

void Machine::write_memory(std::string_view device, uint32_t offset, std::span<const uint8_t> data) {
  if (mem_write(devices_.find(device), offset, data) != 0) {
    throw std::out_of_range("write outside memory device " + std::string(device));
  }
  const Frame bytes(data.begin(), data.end());
  trace_.record({now_, id_, "mem", static_cast<uint32_t>(data.size()),
                 frame_text(std::format("{}+{}", device, offset), bytes)});
}

void Machine::erase_memory(std::string_view device, uint32_t offset, size_t length) {
  if (mem_erase(devices_.find(device), offset, length) != 0) {
    throw std::out_of_range("erase outside memory device " + std::string(device));
  }
  trace_.record({now_, id_, "erase", static_cast<uint32_t>(length), std::format("{}+{}", device, offset)});
}

void Machine::set_register(std::string_view device, uint32_t reg, uint32_t value) {
  catch_up();
  const auto [current, first] = devices_.get<Registers>(device).values.try_emplace(reg, 0);
  // Where nothing drives isn't at 0: driving it low is a change, of a board's pin
  // and on a wire.
  const bool undriven = first && (fibers_ == nullptr || drives_wires(devices_.find(device), reg));
  if (current->second == value && !undriven) return;
  current->second = value;
  trace_.record_write(now_, id_, "set", device, reg, value);
  if (fibers_ == nullptr) {
    cpu_->input(device, reg, value);
    note_failure();
  } else {
    raise_irq_of(devices_.find(device));
    if (!wired_.empty()) note_register(now_, devices_.find(device), reg, value);
  }
  touched_.add(id_);
}

// ── Pins on GPIO wires ────────────────────────────────────────────────

void Machine::wire_pins(std::string_view device, uint32_t pins, uint32_t outputs) {
  Registers& registers = devices_.get<Registers>(device);
  const int dev = devices_.find(device);
  Wired& wired = wired_[dev];
  wired.pins |= pins;
  wired.outputs |= outputs;
  if (!pins_by_registers(dev)) return;
  registers.values[COSTAR_GPIO_WIRED] = wired.pins;
  pin_drives_[dev] = drive_by_registers(dev);
}

void Machine::wire_register(std::string_view device, uint32_t reg) {
  devices_.get<Registers>(device);  // throws if `device` is not a registers device
  wired_[devices_.find(device)].registers.insert(reg);
}

// The pins of a port without a model, as its registers say (costar_gpio.h).
// Until something is written there, it drives none.
PinDrive Machine::drive_by_registers(int dev) const {
  const std::map<uint32_t, uint32_t>& values = devices_.get<Registers>(dev)->values;
  const auto value = [&](uint32_t reg) {
    const auto found = values.find(reg);
    return found == values.end() ? 0 : found->second;
  };
  const auto wired = wired_.find(dev);
  const uint32_t outputs = wired != wired_.end() && values.contains(COSTAR_GPIO_OUTPUTS) ? wired->second.outputs : 0;
  return {.driven = values.contains(COSTAR_GPIO_DRIVEN) ? value(COSTAR_GPIO_DRIVEN) : outputs,
          .high = value(COSTAR_GPIO_OUTPUTS),
          .pull_up = value(COSTAR_GPIO_PULL_UP),
          .pull_down = value(COSTAR_GPIO_PULL_DOWN)};
}

PinDrive Machine::pin_drive(std::string_view device) const {
  const int dev = devices_.find(device);
  if (pins_by_registers(dev)) return drive_by_registers(dev);
  const auto found = pin_drives_.find(dev);
  return found == pin_drives_.end() ? PinDrive{} : found->second;
}

bool Machine::drives_pins(int dev, uint32_t reg) const {
  const auto wired = wired_.find(dev);
  const bool of_pins = reg >= COSTAR_GPIO_OUTPUTS && reg <= COSTAR_GPIO_PULL_DOWN;
  return wired != wired_.end() && wired->second.pins != 0 && of_pins && pins_by_registers(dev);
}

bool Machine::drives_wires(int dev, uint32_t reg) const {
  const auto wired = wired_.find(dev);
  return drives_pins(dev, reg) || (wired != wired_.end() && wired->second.registers.contains(reg));
}

void Machine::note_register(Time at, int dev, uint32_t reg, uint32_t value) {
  if (!powered_ || !drives_wires(dev, reg)) return;
  if (wired_.at(dev).registers.contains(reg)) add_pin_change({at, devices_.at(dev)->name, reg, value});
  if (drives_pins(dev, reg)) note_pins(at, dev, drive_by_registers(dev));
}

void Machine::note_pins(Time at, int dev, const PinDrive& drive) {
  PinDrive& known = pin_drives_[dev];
  if (known == drive) return;
  known = drive;
  if (wired_.contains(dev)) add_pin_change({.at = at, .device = devices_.at(dev)->name, .drive = drive});
}

void Machine::add_pin_change(PinChange change) {
  const auto later = std::ranges::upper_bound(pin_changes_, change.at, {}, &PinChange::at);
  pin_changes_.insert(later, std::move(change));
  touched_.add(id_);
}

std::vector<PinChange> Machine::take_pin_changes() {
  const auto later = std::ranges::upper_bound(pin_changes_, now_, {}, &PinChange::at);
  std::vector<PinChange> out(std::make_move_iterator(pin_changes_.begin()), std::make_move_iterator(later));
  pin_changes_.erase(pin_changes_.begin(), later);
  return out;
}

std::vector<Outgoing> Machine::take_outbox() {
  std::vector<Outgoing> out;
  const auto later = std::ranges::upper_bound(outbox_, now_, {}, &Waiting::at);
  for (auto sent = outbox_.begin(); sent != later; ++sent) {
    const std::string& name = devices_.at(sent->dev)->name;
    record_frame(sent->at, "tx", sent->dev, sent->frame, sent->flags);
    out.push_back({sent->at, name, std::move(sent->frame), sent->flags});
  }
  outbox_.erase(outbox_.begin(), later);
  return out;
}

// ── The firmware's variables ──────────────────────────────────────────

CpuMemory& Machine::cpu_memory() {
  catch_up();
  CpuMemory* memory = cpu_->memory();
  if (memory != nullptr) return *memory;
  throw std::invalid_argument(powered_ && has_firmware() ? "this firmware's memory can't be reached"
                                                      : "the machine is off or has no firmware");
}

Symbol Machine::find_variable(const std::string& name) {
  const CpuMemory& memory = cpu_memory();
  if (!name.starts_with("0x")) return memory.symbol(name);
  uint64_t address = 0;
  const auto [end, error] = std::from_chars(name.data() + 2, name.data() + name.size(), address, 16);
  if (error != std::errc() || end != name.data() + name.size()) throw std::invalid_argument("bad address " + name);
  if (!memory.fixed_addresses()) {
    throw std::invalid_argument("addresses in an image built for the host differ from run to run: name a symbol, not " + name);
  }
  return {address, 0};
}

Frame Machine::read_variable(const std::string& name, uint64_t offset, size_t size) {
  constexpr size_t kPiece = 64 * 1024;  // so that a nonsense size fails before its buffer does
  const uint64_t start = find_variable(name).address, from = start + offset;
  const CpuMemory& memory = cpu_memory();
  if (from < start) throw std::out_of_range(std::format("{}+{} is not an address", name, offset));
  Frame data;
  while (data.size() < size) {
    const size_t done = data.size();
    data.resize(std::min(size, done + kPiece));
    if (!memory.read(from + done, std::span(data).subspan(done))) {
      throw std::out_of_range(std::format("{} bytes at {}+{} are not all in memory", size, name, offset));
    }
  }
  return data;
}

std::vector<CpuRegister> Machine::registers() {
  if (!powered_ || !has_firmware()) throw std::invalid_argument("the machine is off or has no firmware");
  catch_up();
  return cpu_->registers();
}

void Machine::check_register(const std::string& name) {
  const std::vector<CpuRegister> all = registers();
  if (std::ranges::find(all, name, &CpuRegister::name) == all.end()) {
    throw std::invalid_argument("this CPU has no register " + name);
  }
}

void Machine::write_register(const std::string& name, uint64_t value) {
  Frame bytes;
  for (unsigned i = 0; i < 4 || value >> 8 * i != 0; ++i) {
    bytes.push_back(static_cast<uint8_t>(value >> 8 * i));
    if (i == 7) break;
  }
  if (!powered_) {
    trace_.record({now_, id_, "drop", static_cast<uint32_t>(bytes.size()), "cpu." + name});
    return;
  }
  catch_up();
  cpu_->write_register(name, value);
  trace_.record({now_, id_, "mem", static_cast<uint32_t>(bytes.size()), frame_text("cpu." + name + "+0", bytes)});
  touched_.add(id_);
}

target::TargetCpu& Machine::target_cpu() {
  auto* cpu = dynamic_cast<target::TargetCpu*>(cpu_.get());
  if (cpu == nullptr) throw std::invalid_argument("this machine doesn't run a target binary");
  return *cpu;
}

void Machine::return_from_call(int64_t value) {
  if (!powered_) {
    trace_.record({now_, id_, "drop", 0, "return"});
    return;
  }
  catch_up();
  const std::optional<target::TargetCpu::Call> call = target_cpu().call();
  target_cpu().return_from_call(value);  // throws if there is no call
  trace_.record({now_, id_, "hook", static_cast<uint32_t>(value), std::format("{} returns {} at once", call->function, value)});
  touched_.add(id_);
}

void Machine::check_variable(const std::string& name, uint64_t offset, size_t size) {
  const Symbol symbol = find_variable(name);
  if (symbol.address + offset < offset || !cpu_memory().can_write(symbol.address + offset, size)) {
    throw std::out_of_range(std::format("{} bytes at {}+{} are not all in writable memory", size, name, offset));
  }
}

void Machine::write_variable(const std::string& name, uint64_t offset, std::span<const uint8_t> data) {
  if (!powered_) {
    trace_.record({now_, id_, "drop", static_cast<uint32_t>(data.size()), name});
    return;
  }
  check_variable(name, offset, data.size());
  cpu_memory().write(find_variable(name).address + offset, data);
  const Frame bytes(data.begin(), data.end());
  trace_.record({now_, id_, "mem", static_cast<uint32_t>(data.size()),
                 frame_text(std::format("{}+{}", name, offset), bytes)});
  touched_.add(id_);
}

// ── Snapshots ─────────────────────────────────────────────────────────

// The CPU's part comes first: its memories are most of a snapshot, and stay
// at the same place in it.
std::vector<uint8_t> Machine::save() {
  std::vector<uint8_t> cpu = cpu_->save();
  target::StateIo io;
  io(cpu);
  state(io);
  return io.take();
}

void Machine::restore(std::span<const uint8_t> saved) {
  std::vector<uint8_t> cpu;
  target::StateIo io(saved);
  io(cpu);
  cpu_->restore(cpu);
  state(io);
  touched_.add(id_);
}

// Everything but the CPU.  Only machines without fibers are saved, so the
// stack check's findings and the firmware's calls are not part of it.
void Machine::state(target::StateIo& io) {
  io(powered_, has_supply_, in_reset_, stalls_, failure_noted_, watchdogs_, pin_drives_);
  const size_t changes = io.count(pin_changes_.size());
  if (io.restoring()) pin_changes_.resize(changes);
  for (PinChange& change : pin_changes_) io(change.at, change.device, change.reg, change.value, change.drive);
  for (int dev = 0; dev < static_cast<int>(devices_.size()); ++dev) {
    Device& device = *devices_.at(dev);
    if (auto* channel = std::get_if<Channel>(&device.state)) {
      const size_t received = io.count(channel->received.size());
      if (io.restoring()) channel->received.resize(received);
      for (Arrived& arrived : channel->received) io(arrived.frame, arrived.flags);
    }
    if (auto* registers = std::get_if<Registers>(&device.state)) io(registers->values);
    if (auto* memory = std::get_if<Memory>(&device.state)) io(memory->bytes);
  }
  const size_t waiting = io.count(outbox_.size());
  if (io.restoring()) outbox_.resize(waiting);
  for (Waiting& sent : outbox_) io(sent.at, sent.dev, sent.frame, sent.flags);
  const size_t failures = io.count(failures_.size());
  if (io.restoring()) failures_.resize(failures);
  for (CpuFailure& failure : failures_) io(failure.at, failure.machine, failure.why);
}

// ── A CPU that runs ahead ─────────────────────────────────────────────

void Machine::Effects::send_flagged(Time at, std::string_view device, Frame frame, uint32_t flags) {
  const int dev = machine.devices_.find(device);
  machine.devices_.get<Channel>(device);  // throws if `device` is not a channel
  machine.outbox_.push_back({at, dev, std::move(frame), flags});
}

void Machine::Effects::set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) {
  machine.devices_.get<Registers>(device).values[reg] = value;
  machine.trace_.record_write(at, machine.id_, "reg", device, reg, value);
  if (!machine.wired_.empty()) machine.note_register(at, machine.devices_.find(device), reg, value);
}

void Machine::Effects::drive_pins(Time at, std::string_view device, const PinDrive& drive) {
  machine.note_pins(at, machine.devices_.find(device), drive);
}

void Machine::Effects::trace(Time at, std::string_view label, uint32_t value, std::string text) {
  machine.trace_.record({at, machine.id_, std::string(label), value,
                         text.empty() ? TraceText() : TraceText(std::move(text))});
}

void Machine::Effects::log(Time at, std::string_view text) {
  if (text.ends_with('\n')) text.remove_suffix(1);
  machine.trace_.record({at, machine.id_, "log", 0, std::string(text)});
}

void Machine::raise_irq_of(int dev) {
  const unsigned irq = devices_.at(dev)->irq;
  if (irq != kNoIrq && powered_) fibers_->raise_irq(irq);
}

// ── Firmware side ─────────────────────────────────────────────────────

void Machine::count_call() {
  if (!fibers_->running()) return;  // the host thread: a constructor or destructor
  if (now_ != calls_at_) {
    calls_at_ = now_;
    calls_ = 0;
  }
  if (++calls_ <= stall_limit_ || stall_limit_ == 0) return;
  stalls_.push_back(now_);
  fibers_->on_host_stack([&] { trace_.record({now_, id_, "stall", 0}); });
  fibers_->stop();
}

void Machine::trace(const char* label, uint32_t value) {
  fibers_->on_host_stack([&] { trace_.record({now_, id_, label, value}); });
}

void Machine::log(std::string_view text) {
  if (text.ends_with('\n')) text.remove_suffix(1);
  fibers_->on_host_stack([&] { trace_.record({now_, id_, "log", 0, std::string(text)}); });
}

void Machine::stop(int status) {
  fibers_->on_host_stack([&] { trace_.record({now_, id_, "stop", static_cast<uint32_t>(status)}); });
  fibers_->stop();
}

void Machine::set_block_ps(uint64_t picoseconds) {
  if (fibers_ == nullptr) throw std::invalid_argument("a basic block's cost needs an image built for the host");
  if (picoseconds == 0) throw std::invalid_argument("a basic block must take some time");
  block_ps_ = picoseconds;
}

void Machine::cpu_work(uint32_t blocks) {
  work_ps_ += blocks * block_ps_;
  const Time cost = work_ps_ / 1000;
  work_ps_ %= 1000;
  fibers_->poll(cost);
}

int Machine::dev_irq(int dev) {
  const Device* device = devices_.at(dev);
  return device == nullptr || device->irq == kNoIrq ? -1 : static_cast<int>(device->irq);
}

int Machine::chan_send(int dev, std::span<const uint8_t> frame, uint32_t flags) {
  if (devices_.get<Channel>(dev) == nullptr) return -1;
  fibers_->on_host_stack([&] { outbox_.push_back({now_, dev, Frame(frame.begin(), frame.end()), flags}); });
  return 0;
}

int Machine::chan_recv(int dev, std::span<uint8_t> buffer, uint32_t& flags) {
  Channel* channel = devices_.get<Channel>(dev);
  if (channel == nullptr || channel->received.empty()) return -1;
  int length = 0;
  fibers_->on_host_stack([&] {
    const auto [frame, said] = std::move(channel->received.front());
    channel->received.pop_front();
    std::copy_n(frame.begin(), std::min(frame.size(), buffer.size()), buffer.begin());
    length = static_cast<int>(frame.size());
    flags = said;
  });
  return length;
}

uint32_t Machine::reg_read(int dev, uint32_t reg) {
  const Registers* registers = devices_.get<Registers>(dev);
  if (registers == nullptr) return 0;
  const auto it = registers->values.find(reg);
  return it == registers->values.end() ? 0 : it->second;
}

void Machine::reg_write(int dev, uint32_t reg, uint32_t value) {
  Registers* registers = devices_.get<Registers>(dev);
  if (registers == nullptr) return;
  const Device& device = *devices_.at(dev);
  fibers_->on_host_stack([&] {
    registers->values[reg] = value;
    trace_.record_write(now_, id_, "reg", device.name, reg, value);
    if (device.watchdog) watchdog_write(dev, reg, value);
    if (!wired_.empty()) note_register(now_, dev, reg, value);
  });
}

// Firmware starts, stops or feeds a watchdog.  The host's writes
// (set_register) only change its registers.
void Machine::watchdog_write(int dev, uint32_t reg, uint32_t value) {
  const std::map<uint32_t, uint32_t>& values = devices_.get<Registers>(dev)->values;
  const auto timeout = values.find(COSTAR_WDT_TIMEOUT);
  const Time deadline = time_add(now_, microseconds(timeout == values.end() ? 0 : timeout->second));
  if (reg == COSTAR_WDT_CTRL && value == 0) {
    watchdogs_.erase(dev);
  } else if (reg == COSTAR_WDT_CTRL || (reg == COSTAR_WDT_FEED && watchdogs_.contains(dev))) {
    watchdogs_[dev] = deadline;
  }
}

size_t Machine::mem_size(int dev) {
  const Memory* memory = devices_.get<Memory>(dev);
  return memory == nullptr ? 0 : memory->bytes.size();
}

std::optional<std::span<uint8_t>> Machine::memory_range(int dev, uint32_t offset, size_t length) {
  Memory* memory = devices_.get<Memory>(dev);
  if (memory == nullptr || offset > memory->bytes.size() || length > memory->bytes.size() - offset) {
    return std::nullopt;
  }
  return std::span(memory->bytes).subspan(offset, length);
}

int Machine::mem_read(int dev, uint32_t offset, std::span<uint8_t> buffer) {
  const auto range = memory_range(dev, offset, buffer.size());
  if (!range) return -1;
  std::ranges::copy(*range, buffer.begin());
  return 0;
}

int Machine::mem_write(int dev, uint32_t offset, std::span<const uint8_t> data) {
  const auto range = memory_range(dev, offset, data.size());
  if (!range) return -1;
  std::ranges::copy(data, range->begin());
  return 0;
}

int Machine::mem_erase(int dev, uint32_t offset, size_t length) {
  const auto range = memory_range(dev, offset, length);
  if (!range) return -1;
  std::ranges::fill(*range, 0xFF);
  return 0;
}

}  // namespace costar
