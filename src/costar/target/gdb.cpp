#include "costar/target/gdb.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <format>
#include <system_error>

#include "costar/os.hpp"

namespace costar::target {

namespace {

constexpr char kInterrupt = '\x03';
constexpr size_t kPacketSize = 0x4000;

// ── Text of the protocol ──────────────────────────────────────────────

std::string to_hex(std::span<const uint8_t> bytes) {
  std::string text;
  text.reserve(2 * bytes.size());
  for (const uint8_t byte : bytes) text += std::format("{:02x}", byte);
  return text;
}
std::string to_hex(std::string_view text) {
  return to_hex({reinterpret_cast<const uint8_t*>(text.data()), text.size()});
}

std::optional<uint64_t> hex_number(std::string_view text) {
  uint64_t value = 0;
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value, 16);
  if (text.empty() || error != std::errc{} || end != text.data() + text.size()) return std::nullopt;
  return value;
}

std::optional<std::vector<uint8_t>> from_hex(std::string_view text) {
  if (text.size() % 2 != 0) return std::nullopt;
  std::vector<uint8_t> bytes;
  for (size_t at = 0; at < text.size(); at += 2) {
    const std::optional<uint64_t> byte = hex_number(text.substr(at, 2));
    if (!byte) return std::nullopt;
    bytes.push_back(static_cast<uint8_t>(*byte));
  }
  return bytes;
}

// The part before `separator`, which is removed from `text` with it.
std::string_view take(std::string_view& text, char separator) {
  const size_t end = std::min(text.find(separator), text.size());
  const std::string_view part = text.substr(0, end);
  text.remove_prefix(std::min(end + 1, text.size()));
  return part;
}

bool take_prefix(std::string_view& text, std::string_view prefix) {
  if (!text.starts_with(prefix)) return false;
  text.remove_prefix(prefix.size());
  return true;
}

struct Range {
  uint32_t begin, size;
};
// "address,length" in hexadecimal.
std::optional<Range> parse_range(std::string_view text) {
  const std::string_view first = take(text, ',');
  const std::optional<uint64_t> begin = hex_number(first), size = hex_number(text);
  if (!begin || !size || *begin > UINT32_MAX || *size > UINT32_MAX) return std::nullopt;
  return Range{static_cast<uint32_t>(*begin), static_cast<uint32_t>(*size)};
}

const std::string kMalformed = "E01", kNoAccess = "E0e";

// ── Memory, peripherals included ──────────────────────────────────────

unsigned access_width(uint32_t address, size_t left) {
  if (address % 4 == 0 && left >= 4) return 4;
  return address % 2 == 0 && left >= 2 ? 2 : 1;
}

// As much as can be read of it.
std::vector<uint8_t> read_bytes(const Bus& bus, uint32_t address, size_t size) {
  std::vector<uint8_t> bytes;
  while (bytes.size() < size) {
    const uint32_t at = address + static_cast<uint32_t>(bytes.size());
    const size_t left = size - bytes.size();
    const size_t in_page = std::min<size_t>(left, Bus::kPageSize - at % Bus::kPageSize);
    if (const uint8_t* direct = bus.fetch(at, static_cast<uint32_t>(in_page))) {
      bytes.insert(bytes.end(), direct, direct + in_page);
      continue;
    }
    const unsigned width = access_width(at, left);
    std::optional<uint32_t> value = bus.peek(at, width);
    if (!value && width < 4) {  // registers that are only read whole
      value = bus.peek(at & ~3u, 4);
      if (value) *value >>= 8 * (at % 4);
    }
    if (!value) break;
    for (unsigned i = 0; i < width; ++i) bytes.push_back(static_cast<uint8_t>(*value >> (8 * i)));
  }
  return bytes;
}

bool write_bytes(Bus& bus, uint32_t address, std::span<const uint8_t> bytes) {
  if (bus.load(address, bytes)) return true;
  while (!bytes.empty()) {
    const unsigned width = access_width(address, bytes.size());
    uint32_t value = 0;
    for (unsigned i = 0; i < width; ++i) value |= uint32_t{bytes[i]} << (8 * i);
    if (!bus.write(address, width, value)) return false;
    address += width;
    bytes = bytes.subspan(width);
  }
  return true;
}

// ── Registers ─────────────────────────────────────────────────────────

// The standard feature that GDB looks for a register in; its own, for others.
std::string_view feature_of(uint16_t machine, const std::string& name, size_t index) {
  const auto is_one_of = [&](std::initializer_list<std::string_view> names) { return std::ranges::find(names, name) != names.end(); };
  if (machine == ElfImage::kArm) {
    if (index <= 16) return "org.gnu.gdb.arm.m-profile";
    if (name == "fpscr" || (name.starts_with('d') && name.size() <= 3)) return "org.gnu.gdb.arm.vfp";
    if (is_one_of({"msp", "psp", "primask", "basepri", "faultmask", "control"})) return "org.gnu.gdb.arm.m-system";
    if (is_one_of({"msp_s", "msp_ns", "psp_s", "psp_ns"})) return "org.gnu.gdb.arm.secext";
    return "org.costar.system";
  }
  if (index <= 32) return "org.gnu.gdb.riscv.cpu";
  if (name.starts_with('f')) return "org.gnu.gdb.riscv.fpu";
  return name == "priv" ? "org.gnu.gdb.riscv.virtual" : "org.gnu.gdb.riscv.csr";
}

std::string_view type_of(const Core::Register& reg, std::string_view feature) {
  if (reg.name == "pc") return "code_ptr";
  if (reg.name == "sp") return "data_ptr";
  const bool is_float = reg.name != "fpscr" && reg.name != "fflags" && reg.name != "frm" && reg.name != "fcsr";
  if (is_float && (feature.ends_with(".fpu") || feature.ends_with(".vfp"))) return reg.bits == 64 ? "ieee_double" : "ieee_single";
  return "int";
}

size_t bytes_of(const Core::Register& reg) { return (reg.bits + 7) / 8; }

std::string little_endian(uint64_t value, size_t size) {
  std::array<uint8_t, 8> bytes;
  for (size_t i = 0; i < size; ++i) bytes[i] = static_cast<uint8_t>(value >> (8 * i));
  return to_hex(std::span(bytes).first(size));
}

uint64_t from_little_endian(std::span<const uint8_t> bytes) {
  uint64_t value = 0;
  for (size_t i = 0; i < bytes.size() && i < 8; ++i) value |= uint64_t{bytes[i]} << (8 * i);
  return value;
}

// What GDB is told the registers are: the first core's, and those that only
// others have.
std::vector<Core::Register> all_registers(const System& system) {
  std::vector<Core::Register> all = system.core(0).registers();
  for (size_t number = 1; number < system.cores(); ++number) {
    for (const Core::Register& reg : system.core(number).registers()) {
      if (std::ranges::find(all, reg.name, &Core::Register::name) == all.end()) all.push_back(reg);
    }
  }
  return all;
}

// The core's own number for a register; nullopt: it hasn't got it.
std::optional<size_t> index_in(const Core& core, const Core::Register& reg) {
  const auto found = std::ranges::find(core.registers(), reg.name, &Core::Register::name);
  if (found == core.registers().end() || found->bits != reg.bits) return std::nullopt;
  return static_cast<size_t>(found - core.registers().begin());
}

std::string value_of(const Core& core, const Core::Register& reg) {
  const std::optional<size_t> index = index_in(core, reg);
  return index ? little_endian(core.read_register(*index), bytes_of(reg)) : std::string(2 * bytes_of(reg), 'x');
}

// ── Virtual time in monitor commands ──────────────────────────────────

// "250", "10us", "1.5s"; without a unit, nanoseconds.
std::optional<Time> parse_time(std::string_view text) {
  double number = 0;
  const auto [end, error] = os::read_number(text.data(), text.data() + text.size(), number);
  if (error != std::errc{} || number < 0) return std::nullopt;
  const std::string_view unit(end, text.data() + text.size());
  const double scale = unit.empty() || unit == "ns" ? 1 : unit == "us" ? 1e3 : unit == "ms" ? 1e6 : unit == "s" ? 1e9 : 0;
  constexpr double kLongest = 1.8e19;
  if (scale == 0 || number * scale > kLongest) return std::nullopt;
  return static_cast<Time>(number * scale + 0.5);
}

std::string show_time(const DebugTarget& target) {
  const System& system = target.system();
  if (system.cores() == 1) return std::format("{} ns, cycle {}\n", target.now(), system.core(0).cycles());
  std::string text = std::format("{} ns", target.now());
  for (size_t core = 0; core < system.cores(); ++core) {
    text += std::format(", cycle {} of {}", system.core(core).cycles(), system.core_name(core));
  }
  return text + "\n";
}

const char* state_of(const System& system, size_t core) {
  return system.in_reset(core) ? "held in reset" : system.core(core).idle_cycles() != 0 ? "asleep" : "awake";
}

constexpr std::string_view kHelp =
    "Virtual time, which stands still while the system is stopped:\n"
    "  time               now, in nanoseconds and core cycles\n"
    "  next               when something happens by itself\n"
    "  run-for TIME       go on for so long: 500, 10us, 2.5ms, 1s\n"
    "  run-until TIME     go on until then\n"
    "The system:\n"
    "  cores              the chip's cores, which are GDB's threads\n"
    "  reset              reset the chip; memory keeps its contents\n"
    "After these, `maintenance flush register-cache` shows GDB the new registers.\n";

}  // namespace

// ── Packets ───────────────────────────────────────────────────────────

bool GdbSession::receive(bool wait) {
  const std::optional<std::string> bytes = line_.read(wait);
  if (!bytes) hung_up_ = true;
  if (bytes) input_ += *bytes;
  return bytes.has_value();
}

// The next packet's contents; nullopt: the debugger hung up.
std::optional<std::string> GdbSession::next_packet() {
  for (;;) {
    const size_t start = input_.find_first_of(std::string{'$', kInterrupt});
    const size_t hash = start == std::string::npos ? start : input_.find('#', start);
    if (start != std::string::npos && input_[start] == kInterrupt) {
      input_.erase(0, start + 1);  // it crossed a stop
      continue;
    }
    if (hash == std::string::npos || input_.size() < hash + 3) {
      if (!receive(true)) return std::nullopt;
      continue;
    }
    const std::string raw = input_.substr(start + 1, hash - start - 1);
    const std::optional<uint64_t> checksum = hex_number(std::string_view(input_).substr(hash + 1, 2));
    input_.erase(0, hash + 3);
    uint8_t sum = 0;
    for (const char c : raw) sum = static_cast<uint8_t>(sum + static_cast<uint8_t>(c));
    const bool intact = checksum == sum;
    if (acknowledges_) line_.write(intact ? "+" : "-");
    if (!intact) continue;

    std::string packet;
    for (size_t i = 0; i < raw.size(); ++i) {
      constexpr char kEscape = '}', kFlip = 0x20;
      const bool escaped = raw[i] == kEscape && i + 1 < raw.size();
      packet += escaped ? static_cast<char>(raw[++i] ^ kFlip) : raw[i];
    }
    return packet;
  }
}

void GdbSession::send(std::string_view packet) {
  uint8_t sum = 0;
  for (const char c : packet) sum = static_cast<uint8_t>(sum + static_cast<uint8_t>(c));
  line_.write(std::format("${}#{:02x}", packet, sum));
}

GdbSession::End GdbSession::serve() {
  while (!end_) {
    const std::optional<std::string> packet = next_packet();
    if (!packet) break;
    const std::string reply = answer(*packet);
    if (hung_up_) break;
    if (end_ == End::Killed) break;  // nobody waits for the answer
    send(reply);
    if (*packet == "QStartNoAckMode") acknowledges_ = false;
  }
  remove_breakpoints();
  return end_.value_or(End::HungUp);
}

std::string GdbSession::answer(std::string_view packet) {
  if (packet.empty()) return "";
  const char kind = packet[0];
  const std::string_view rest = packet.substr(1);
  switch (kind) {
    case '?': return stop_reply();
    case 'g': return read_registers();
    case 'G': return write_registers(rest);
    case 'p': return read_register(rest);
    case 'P': return write_register(rest);
    case 'm': return read_memory(rest);
    case 'M': return write_memory(rest, false);
    case 'X': return write_memory(rest, true);
    case 'Z':
    case 'z': return rest.size() < 2 ? kMalformed : change_breakpoint(rest[0], rest.substr(2), kind == 'Z');
    case 'c': return rest.empty() ? resume("c") : "";
    case 's':
      if (!rest.empty()) return "";
      if (steps_) thread_ = *steps_;
      return resume("s");
    case 'b': return packet == "bs" || packet == "bc" ? resume(packet) : "";
    case 'H': return rest.empty() ? kMalformed : select(rest[0], rest.substr(1));
    case 'T': {
      const std::optional<uint64_t> thread = hex_number(rest);
      return thread && *thread >= 1 && *thread <= target_.system().cores() ? "OK" : kMalformed;
    }
    case 'D': end_ = End::Detached; return "OK";
    case 'k': end_ = End::Killed; return "";
    case 'q':
    case 'Q': return query(packet);
    case 'v':
      if (packet == "vCont?") return "vCont;c;C;s;S;r";
      if (packet.starts_with("vCont;")) return resume(packet.substr(6));
      if (packet.starts_with("vKill")) {
        end_ = End::Detached;  // as after `D`, GDB waits for the answer
        return "OK";
      }
      return "";
    default: return "";
  }
}

std::string GdbSession::query(std::string_view packet) {
  if (take_prefix(packet, "qSupported")) {
    names_breakpoints_ = packet.find("swbreak+") != std::string_view::npos;
    std::string features = std::format("PacketSize={:x};QStartNoAckMode+;qXfer:features:read+;vContSupported+;swbreak+;hwbreak+",
                                       kPacketSize);
    if (target_.system().cores() > 1) features += ";qXfer:threads:read+";
    if (target_.reversible()) features += ";ReverseStep+;ReverseContinue+";
    return features;
  }
  if (packet == "QStartNoAckMode") return "OK";
  if (packet == "qAttached") return "1";
  if (packet == "qC") return std::format("QC{:x}", thread_ + 1);
  if (packet == "qfThreadInfo") {
    std::string all = "m1";
    for (size_t core = 1; core < target_.system().cores(); ++core) all += std::format(",{:x}", core + 1);
    return all;
  }
  if (packet == "qsThreadInfo") return "l";
  if (packet.starts_with("qSymbol")) return "OK";
  const bool wants_registers = take_prefix(packet, "qXfer:features:read:target.xml:");
  if (wants_registers || take_prefix(packet, "qXfer:threads:read::")) {
    const std::optional<Range> part = parse_range(packet);
    if (!part) return kMalformed;
    const std::string xml = wants_registers ? description() : threads();
    const std::string chunk = part->begin < xml.size() ? xml.substr(part->begin, part->size) : "";
    const bool more = part->begin + chunk.size() < xml.size();
    return (more ? "m" : "l") + chunk;
  }
  if (take_prefix(packet, "qRcmd,")) {
    const std::optional<std::vector<uint8_t>> command = from_hex(packet);
    if (!command) return kMalformed;
    return to_hex(monitor({command->begin(), command->end()}));
  }
  return "";
}

// ── Threads: the cores ────────────────────────────────────────────────

std::optional<size_t> GdbSession::thread_named(std::string_view thread) const {
  const std::optional<uint64_t> number = hex_number(thread);
  if (!number || *number < 1 || *number > target_.system().cores()) return std::nullopt;
  return static_cast<size_t>(*number) - 1;
}

// Hg: the thread whose registers and memory come next.  Hc: the one that a
// packet `s` steps.  0 and -1 leave that to us.
std::string GdbSession::select(char what, std::string_view thread) {
  if (what != 'g' && what != 'c') return kMalformed;
  const std::optional<size_t> chosen = thread_named(thread);
  if (!chosen && thread != "0" && thread != "-1") return kMalformed;
  if (what == 'c') steps_ = chosen;
  if (what == 'g' && chosen) thread_ = *chosen;
  return "OK";
}

std::string GdbSession::threads() const {
  const System& system = target_.system();
  std::string xml = "<?xml version=\"1.0\"?><threads>";
  for (size_t core = 0; core < system.cores(); ++core) {
    xml += std::format("<thread id=\"{:x}\" core=\"{}\" name=\"{}\">{}</thread>", core + 1, core, system.core_name(core),
                       state_of(system, core));
  }
  return xml + "</threads>";
}

// ── Registers and memory ──────────────────────────────────────────────

std::string GdbSession::read_registers() {
  std::string all;
  for (const Core::Register& reg : all_registers(target_.system())) all += value_of(core(), reg);
  return all;
}

std::string GdbSession::write_registers(std::string_view hex) {
  for (const Core::Register& reg : all_registers(target_.system())) {
    if (hex.empty()) break;
    const size_t digits = 2 * bytes_of(reg);
    if (hex.size() < digits) return kMalformed;
    const std::optional<std::vector<uint8_t>> bytes = from_hex(hex.substr(0, digits));
    hex.remove_prefix(digits);
    const std::optional<size_t> index = index_in(core(), reg);
    if (!index) continue;
    if (!bytes) return kMalformed;
    const uint64_t value = from_little_endian(*bytes);
    // Writing a status register can do more than change its value.
    if (value != core().read_register(*index)) core().write_register(*index, value);
  }
  target_.changed();
  return "OK";
}

std::string GdbSession::read_register(std::string_view arguments) {
  const std::vector<Core::Register> all = all_registers(target_.system());
  const std::optional<uint64_t> number = hex_number(arguments);
  return number && *number < all.size() ? value_of(core(), all[*number]) : kMalformed;
}

std::string GdbSession::write_register(std::string_view arguments) {
  const std::vector<Core::Register> all = all_registers(target_.system());
  const std::optional<uint64_t> number = hex_number(take(arguments, '='));
  const std::optional<std::vector<uint8_t>> bytes = from_hex(arguments);
  if (!number || *number >= all.size() || !bytes) return kMalformed;
  const std::optional<size_t> index = index_in(core(), all[*number]);
  if (!index) return kMalformed;
  core().write_register(*index, from_little_endian(*bytes));
  target_.changed();
  return "OK";
}

std::string GdbSession::read_memory(std::string_view arguments) {
  const std::optional<Range> range = parse_range(arguments);
  if (!range) return kMalformed;
  const size_t size = std::min<size_t>(range->size, kPacketSize / 2);
  const System::AsCore as_selected(target_.system(), thread_);
  const std::vector<uint8_t> bytes = read_bytes(target_.system().bus(thread_), range->begin, size);
  return bytes.empty() && size > 0 ? kNoAccess : to_hex(bytes);
}

std::string GdbSession::write_memory(std::string_view arguments, bool binary) {
  const std::optional<Range> range = parse_range(take(arguments, ':'));
  if (!range) return kMalformed;
  const std::optional<std::vector<uint8_t>> bytes =
      binary ? std::vector<uint8_t>(arguments.begin(), arguments.end()) : from_hex(arguments);
  if (!bytes || bytes->size() != range->size) return kMalformed;
  if (bytes->empty()) return "OK";
  {
    const System::AsCore as_selected(target_.system(), thread_);
    if (!write_bytes(target_.system().bus(thread_), range->begin, *bytes)) return kNoAccess;
  }
  target_.changed();
  return "OK";
}

std::string GdbSession::description() const {
  const System& system = target_.system();
  const uint16_t machine = system.firmware().machine;
  std::string xml = "<?xml version=\"1.0\"?><!DOCTYPE target SYSTEM \"gdb-target.dtd\"><target version=\"1.0\">";
  xml += std::format("<architecture>{}</architecture>", machine == ElfImage::kArm ? "arm" : "riscv:rv32");
  std::string_view open;
  const std::vector<Core::Register> registers = all_registers(system);
  for (size_t i = 0; i < registers.size(); ++i) {
    const Core::Register& reg = registers[i];
    const std::string_view feature = feature_of(machine, reg.name, i);
    if (feature != open) {
      if (!open.empty()) xml += "</feature>";
      xml += std::format("<feature name=\"{}\">", feature);
      open = feature;
    }
    xml += std::format("<reg name=\"{}\" bitsize=\"{}\" type=\"{}\" regnum=\"{}\"/>", reg.name, 8 * bytes_of(reg),
                       type_of(reg, feature), i);
  }
  return xml + "</feature></target>";
}

// ── Breakpoints ───────────────────────────────────────────────────────

std::string GdbSession::change_breakpoint(char type, std::string_view arguments, bool on) {
  const std::optional<Range> range = parse_range(arguments);
  if (!range) return kMalformed;
  if (type == '0' || type == '1') {
    std::set<uint32_t>& mine = type == '0' ? software_ : hardware_;
    const std::set<uint32_t>& others = type == '0' ? hardware_ : software_;
    if (on) mine.insert(range->begin);
    if (!on) mine.erase(range->begin);
    if (!others.contains(range->begin)) target_.set_breakpoint(range->begin, on);
    return "OK";
  }
  if (type < '2' || type > '4') return "";
  const Core::Watch kind = type == '2' ? Core::Watch::Write : type == '3' ? Core::Watch::Read : Core::Watch::Access;
  const Watchpoint watchpoint{range->begin, range->size, kind};
  const bool repeated = watchpoints_.contains(watchpoint) == on;
  if (repeated) return "OK";
  if (!target_.set_watchpoint(range->begin, range->size, kind, on)) return "";
  if (on) watchpoints_.insert(watchpoint);
  if (!on) watchpoints_.erase(watchpoint);
  return "OK";
}

void GdbSession::remove_breakpoints() {
  for (const std::set<uint32_t>* addresses : {&software_, &hardware_}) {
    for (const uint32_t address : *addresses) target_.set_breakpoint(address, false);
  }
  for (const Watchpoint& w : watchpoints_) target_.set_watchpoint(w.address, w.size, w.kind, false);
  software_.clear();
  hardware_.clear();
  watchpoints_.clear();
}

// ── Running ───────────────────────────────────────────────────────────

std::string GdbSession::resume(std::string_view actions) {
  if (stopped_ == Why::Failed) {
    const bool backwards = actions == "bs" || actions == "bc";
    if (!backwards) {
      stopped_ = Why::Ended;
      return stop_reply();
    }
    failure_shown_ = false;
  }
  if (actions == "bs") {
    stopped_ = step_back();
  } else if (actions == "bc") {
    const bool found = target_.run_back() == System::Stop::Breakpoint;
    stopped_ = found ? after(System::Stop::Breakpoint) : Why::PastBegins;
  } else if (target_.system().stopped()) {
    stopped_ = after(System::Stop::Stopped);
  } else {
    // One core steps, and the others go on meanwhile: which is what GDB asks for with several.
    std::string_view action = take(actions, ';');
    while (!actions.empty() && (action.starts_with('c') || action.starts_with('C'))) {
      const std::string_view next = take(actions, ';');
      if (next.starts_with('s') || next.starts_with('S') || next.starts_with('r')) action = next;
    }
    if (const size_t colon = action.find(':'); colon != std::string_view::npos) {
      const bool steps = !action.starts_with('c') && !action.starts_with('C');
      const std::string_view thread = action.substr(colon + 1);
      if (const std::optional<size_t> chosen = thread_named(thread)) {
        if (steps) thread_ = *chosen;
      } else if (thread != "0" && thread != "-1") {
        return kMalformed;
      }
      action = action.substr(0, colon);
    }
    const char kind = action.empty() ? '\0' : action[0];
    if (kind == 'c' || kind == 'C') {
      stopped_ = run_on();
    } else if (kind == 's' || kind == 'S') {
      stopped_ = step();
    } else if (kind == 'r') {
      action.remove_prefix(1);
      const std::optional<uint64_t> begin = hex_number(take(action, ',')), end = hex_number(action);
      if (!begin || !end) return kMalformed;
      stopped_ = step_range(static_cast<uint32_t>(*begin), static_cast<uint32_t>(*end));
    } else {
      return kMalformed;
    }
  }
  return stop_reply();
}

// Whether the user pressed Ctrl-C, or GDB is gone.  What else arrives waits.
bool GdbSession::interrupted() {
  if (!receive(false)) return true;
  const size_t at = input_.find(kInterrupt);
  if (at == std::string::npos) return false;
  input_.erase(at, 1);
  return true;
}

GdbSession::Why GdbSession::after(System::Stop stop) {
  if (stop == System::Stop::Breakpoint) {
    thread_ = target_.system().present_core();
    return Why::Breakpoint;
  }
  if (stop != System::Stop::Stopped) return Why::Stepped;
  thread_ = target_.system().present_core();
  const bool failed = target_.system().status().value_or(0) != 0;
  if (!failed || failure_shown_) return Why::Ended;
  failure_shown_ = true;
  return Why::Failed;
}

GdbSession::Why GdbSession::run_on() {
  constexpr Time kSlice = milliseconds(1);  // between looks at the connection
  for (;;) {
    if (interrupted()) return Why::Interrupted;
    const Time next = target_.next_event();
    if (next == kNever) {  // only the user can end this
      if (!receive(true)) return Why::Interrupted;
      continue;
    }
    const Time from = std::max(next, target_.now());
    const System::Stop stop = target_.run(time_add(from, kSlice));
    if (stop == System::Stop::Breakpoint || stop == System::Stop::Stopped) return after(stop);
  }
}

// One instruction of the selected core, waiting for what wakes it if it sleeps.
GdbSession::Why GdbSession::step() {
  while (core().idle_cycles() != 0 || target_.system().in_reset(thread_)) {
    if (interrupted()) return Why::Interrupted;
    const Time next = target_.next_event();
    if (next == kNever) {
      if (!receive(true)) return Why::Interrupted;
      continue;
    }
    const bool this_nanosecond = next <= target_.now();
    const System::Stop stop = this_nanosecond ? target_.step() : target_.run(next);
    const bool other_core = target_.system().cores() > 1 && stop == System::Stop::Breakpoint;
    if (stop == System::Stop::Stopped || other_core) return after(stop);
  }
  System* const system = &target_.system();
  const uint64_t before = core().cycles();
  const uint32_t from = core().pc();
  for (;;) {
    // With several cores, the next instruction may start later than now, or be another's.
    const Time next = system->cores() > 1 ? target_.next_event() : 0;
    const System::Stop stop = next > target_.now() ? target_.run(next) : target_.step();
    const bool was_reset = &target_.system() != system;
    const bool other_core = !was_reset && stop == System::Stop::Breakpoint && system->present_core() != thread_;
    const bool executed = was_reset || core().cycles() != before;
    const bool elsewhere = executed || other_core || core().pc() != from;  // else it only met its own breakpoint
    if (stop == System::Stop::Stopped || (stop == System::Stop::Breakpoint && elsewhere)) return after(stop);
    if (executed) return Why::Stepped;
    if (interrupted()) return Why::Interrupted;  // its power is off, it seems
  }
}

// To before the selected core's last instruction, if that isn't too long ago:
// else to before that of any core.
GdbSession::Why GdbSession::step_back() {
  constexpr unsigned kMost = 100;
  const uint64_t before = target_.system().cores() > 1 ? core().cycles() : 0;
  for (unsigned steps = 0; steps < kMost; ++steps) {
    if (!target_.step_back()) return Why::PastBegins;
    if (target_.system().cores() == 1 || core().cycles() != before) return Why::Stepped;
  }
  thread_ = target_.system().present_core();
  return Why::Stepped;
}

GdbSession::Why GdbSession::step_range(uint32_t begin, uint32_t end) {
  constexpr unsigned kLookEvery = 1000;
  for (unsigned steps = 1;; ++steps) {
    const Why why = step();
    const uint32_t pc = core().pc();
    const bool inside = pc >= begin && pc < end;
    const bool at_breakpoint = software_.contains(pc) || hardware_.contains(pc);
    if (why != Why::Stepped || !inside || at_breakpoint) return why;
    if (steps % kLookEvery == 0 && interrupted()) return Why::Interrupted;
  }
}

std::string GdbSession::stop_reply() {
  constexpr int kInterruptSignal = 2, kTrap = 5, kAbort = 6;
  const System& system = target_.system();
  const auto signal = [&](int number, const std::string& reason) {
    return std::format("T{:02x}{}thread:{:x};", number, reason, thread_ + 1);
  };
  switch (stopped_) {
    case Why::Attached:
    case Why::Stepped: return signal(kTrap, "");
    case Why::Interrupted: return signal(kInterruptSignal, "");
    case Why::PastBegins: return signal(kTrap, "replaylog:begin;");
    case Why::Failed: return signal(kAbort, "");
    case Why::Ended: return std::format("W{:02x}", system.status().value_or(0) & 0xFF);
    case Why::Breakpoint: break;
  }
  for (const Core::Touch& access : core().watched()) {
    for (const Watchpoint& w : watchpoints_) {
      if (!access.touches(w.address, w.size, w.kind)) continue;
      const char* reason = w.kind == Core::Watch::Write ? "watch" : w.kind == Core::Watch::Read ? "rwatch" : "awatch";
      return signal(kTrap, std::format("{}:{:x};", reason, std::max(access.address, w.address)));
    }
  }
  if (!names_breakpoints_) return signal(kTrap, "");
  return signal(kTrap, hardware_.contains(core().pc()) ? "hwbreak:;" : "swbreak:;");
}

// ── Monitor commands ──────────────────────────────────────────────────

std::string GdbSession::monitor(const std::string& command) {
  std::string_view arguments = command;
  const std::string_view name = take(arguments, ' ');
  if (name == "time") return show_time(target_);
  if (name == "next") {
    const Time next = target_.next_event();
    return next == kNever ? "nothing will happen by itself\n" : std::format("{} ns\n", next);
  }
  if (name == "cores") {
    const System& system = target_.system();
    std::string text;
    for (size_t core = 0; core < system.cores(); ++core) {
      text += std::format("thread {}: {}, {}, pc 0x{:08x}\n", core + 1, system.core_name(core), state_of(system, core),
                          system.core(core).pc());
    }
    return text;
  }
  if (name == "reset") {
    target_.system().reset();
    target_.changed();
    return show_time(target_);
  }
  if (name != "run-for" && name != "run-until") return std::string(kHelp);

  const std::optional<Time> time = parse_time(arguments);
  if (!time) return "a time, please: 500, 10us, 2.5ms, 1s\n";
  const Time end = name == "run-until" ? *time : time_add(target_.now(), *time);
  while (target_.now() < end) {
    if (interrupted()) return "interrupted at " + show_time(target_);
    const Time slice = time_add(std::max(target_.now(), std::min(target_.next_event(), end)), milliseconds(1));
    const System::Stop stop = target_.run(std::min(end, slice));
    if (stop == System::Stop::Breakpoint) return "breakpoint at " + show_time(target_);
    if (stop == System::Stop::Stopped) return "the firmware ended at " + show_time(target_);
  }
  return show_time(target_);
}

}  // namespace costar::target
