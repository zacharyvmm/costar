#include "costar/machine.hpp"

#include <algorithm>
#include <charconv>
#include <format>
#include <stdexcept>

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
  powered_ = true;
  failure_noted_ = false;
  touched_.add(id_);
}

// ── Power ─────────────────────────────────────────────────────────────

void Machine::power_off() {
  if (!powered_) return;
  catch_up();
  shut_down({now_, id_, "power", 0});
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
  for (int dev = 0; dev < static_cast<int>(devices_.size()); ++dev) {
    Channel* channel = devices_.get<Channel>(dev);
    if (channel == nullptr) continue;
    for (const Frame& frame : channel->received) drop(dev, frame);  // never read
    channel->received.clear();
  }
}

void Machine::power_on() {
  if (powered_) return;
  boot();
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

void Machine::deliver(std::string_view device, Frame frame) {
  if (!powered_) {
    devices_.get<Channel>(device);  // throws if `device` is not a channel
    trace_.record({now_, id_, "drop", static_cast<uint32_t>(frame.size()), std::string(device)});
    return;
  }
  Channel& channel = devices_.get<Channel>(device);
  catch_up();
  trace_.record({now_, id_, "rx", static_cast<uint32_t>(frame.size()), frame_text(device, frame)});
  if (fibers_ == nullptr) {
    cpu_->receive(device, std::move(frame));
    note_failure();
  } else {
    channel.received.push_back(std::move(frame));
    raise_irq_of(devices_.find(device));
  }
  touched_.add(id_);
}

std::optional<Frame> Machine::receive(std::string_view device) {
  std::deque<Frame>& received = devices_.get<Channel>(device).received;
  if (received.empty()) return std::nullopt;
  touched_.add(id_);
  Frame frame = std::move(received.front());
  received.pop_front();
  return frame;
}

bool Machine::has_received(std::string_view device) const {
  const Channel* channel = devices_.get<Channel>(devices_.find(device));
  return channel != nullptr && !channel->received.empty();
}

void Machine::send(std::string_view device, Frame frame) {
  const int dev = devices_.find(device);
  devices_.get<Channel>(device);  // throws if `device` is not a channel
  if (!powered_) {  // an unpowered transmitter sends nothing
    trace_.record({now_, id_, "drop", static_cast<uint32_t>(frame.size()), std::string(device)});
    return;
  }
  catch_up();
  // A CPU that runs ahead may have sent a frame a moment later already.
  const auto later = std::ranges::upper_bound(outbox_, now_, {}, &Waiting::at);
  outbox_.insert(later, {now_, dev, std::move(frame)});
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
  // A board's pin that nothing drives isn't at 0: driving it low is a change.
  const bool undriven = first && fibers_ == nullptr;
  if (current->second == value && !undriven) return;
  current->second = value;
  trace_.record_write(now_, id_, "set", device, reg, value);
  if (fibers_ == nullptr) {
    cpu_->input(device, reg, value);
    note_failure();
  } else {
    raise_irq_of(devices_.find(device));
  }
  touched_.add(id_);
}

std::vector<Outgoing> Machine::take_outbox() {
  std::vector<Outgoing> out;
  const auto later = std::ranges::upper_bound(outbox_, now_, {}, &Waiting::at);
  for (auto sent = outbox_.begin(); sent != later; ++sent) {
    const std::string& name = devices_.at(sent->dev)->name;
    trace_.record({sent->at, id_, "tx", static_cast<uint32_t>(sent->frame.size()), frame_text(name, sent->frame)});
    out.push_back({sent->at, name, std::move(sent->frame)});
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
  io(powered_, stalls_, failure_noted_, watchdogs_);
  for (int dev = 0; dev < static_cast<int>(devices_.size()); ++dev) {
    Device& device = *devices_.at(dev);
    if (auto* channel = std::get_if<Channel>(&device.state)) io(channel->received);
    if (auto* registers = std::get_if<Registers>(&device.state)) io(registers->values);
    if (auto* memory = std::get_if<Memory>(&device.state)) io(memory->bytes);
  }
  const size_t waiting = io.count(outbox_.size());
  if (io.restoring()) outbox_.resize(waiting);
  for (Waiting& sent : outbox_) io(sent.at, sent.dev, sent.frame);
  const size_t failures = io.count(failures_.size());
  if (io.restoring()) failures_.resize(failures);
  for (CpuFailure& failure : failures_) io(failure.at, failure.machine, failure.why);
}

// ── A CPU that runs ahead ─────────────────────────────────────────────

void Machine::Effects::send(Time at, std::string_view device, Frame frame) {
  const int dev = machine.devices_.find(device);
  machine.devices_.get<Channel>(device);  // throws if `device` is not a channel
  machine.outbox_.push_back({at, dev, std::move(frame)});
}

void Machine::Effects::set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) {
  machine.devices_.get<Registers>(device).values[reg] = value;
  machine.trace_.record_write(at, machine.id_, "reg", device, reg, value);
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

int Machine::chan_send(int dev, std::span<const uint8_t> frame) {
  if (devices_.get<Channel>(dev) == nullptr) return -1;
  fibers_->on_host_stack([&] { outbox_.push_back({now_, dev, Frame(frame.begin(), frame.end())}); });
  return 0;
}

int Machine::chan_recv(int dev, std::span<uint8_t> buffer) {
  Channel* channel = devices_.get<Channel>(dev);
  if (channel == nullptr || channel->received.empty()) return -1;
  int length = 0;
  fibers_->on_host_stack([&] {
    const Frame frame = std::move(channel->received.front());
    channel->received.pop_front();
    std::copy_n(frame.begin(), std::min(frame.size(), buffer.size()), buffer.begin());
    length = static_cast<int>(frame.size());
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
