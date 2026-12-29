// Runs a target ELF on one of costar's boards: for the test suites that are
// too large to keep here, for QEMU comparisons and for debuggers.
//
//   costar_run_elf [options] FILE
//
//   --board NAME       qemu-virt (default), hifive1, or bare: 4 MiB of RAM at
//                      0x80000000 with a CLINT and a PLIC, for test suites;
//                      qemu-virt-clic: with a CLIC in place of the PLIC;
//                      cortex-m0 to cortex-m33: such a core and the memory of
//                      arm/boards.hpp; lm3s6965evb; or the path of a board
//                      file, as in boards/
//   --isa ISA          the core's, on qemu-virt and bare
//   --hz N             its clock, there too and on cortex-m*
//   --param KEY=N      a core parameter
//   --memory NAME=N    the size of one of the board's memories
//   --poke NAME=N      write N to the variable NAME before it runs, for
//                      firmware that finds its work there
//   --start-ns N       virtual time at power-on
//   --for-ms N         stop after so much virtual time (10000)
//   --instructions N   stop after so many instructions
//   --until TEXT       stop with status 0 once a line of output contains TEXT
//   --slice N          run N ns at a time: must change nothing
//   --signature FILE   write the memory from begin_signature to end_signature
//   --dump A:N:FILE    write the N bytes of memory from address A
//   --registers        print the registers at the end
//   --gdb PORT         wait for a debugger on this port (0: any; it is printed),
//                      which can go backwards; once it detaches, run on
//   --coverage FILE    write which lines, functions and branches were executed,
//                      for lcov and genhtml
//   --trace FILE       write every run of instructions executed
//   --translate MODE   off (default), auto or wait: run code translated to the
//                      host's
//   --no-skip          go round loops that only wait one turn at a time
//   --hash             print a hash of the machine's whole state at the end
//   --speed            print instructions per second on stderr
//
// Console and UART output go to stdout.  It ends when firmware exits (its
// status), writes `tohost` (0 for a pass), or sleeps for good.  Status 124: it
// ran out of time; 125: it asked for something unsupported.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "arm/boards.hpp"
#include "costar/target/arm/stellaris.hpp"
#include "costar/os.hpp"
#include "costar/target/board_file.hpp"
#include "costar/target/coverage.hpp"
#include "costar/target/gdb.hpp"
#include "costar/target/history.hpp"
#include "costar/target/riscv/boards.hpp"
#include "costar/target/system.hpp"
#include "costar/target/translate/digest.hpp"

using namespace costar;
using namespace costar::target;

namespace {

struct Options {
  struct Dump {
    uint32_t address, size;
    std::string file;
  };
  std::string file, board = "qemu-virt", isa, signature, until;
  std::vector<Dump> dumps;
  uint64_t hz = 0;
  Params params;
  std::map<std::string, uint32_t> memory_sizes, pokes;
  Time start = 0, end = milliseconds(10'000), slice = 0;
  std::optional<uint16_t> gdb_port;
  std::string coverage, trace;
  uint64_t instructions = UINT64_MAX;
  bool registers = false, speed = false, hash = false, skip = true;
  translate::Mode translate = translate::Mode::Off;
};

Options parse(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    const auto value = [&]() -> std::string {
      if (i + 1 >= argc) throw std::invalid_argument(argument + " needs a value");
      return argv[++i];
    };
    const auto number = [&] { return std::stoull(value(), nullptr, 0); };
    if (argument == "--board") options.board = value();
    else if (argument == "--isa") options.isa = value();
    else if (argument == "--hz") options.hz = number();
    else if (argument == "--param") {
      const std::string text = value();
      const size_t equals = text.find('=');
      const std::string key = text.substr(0, equals), setting = text.substr(equals + 1);
      if (setting == "true" || setting == "false") options.params[key] = setting == "true";
      else options.params[key] = static_cast<int64_t>(std::stoll(setting, nullptr, 0));
    }
    else if (argument == "--memory") {
      const std::string text = value();
      const size_t equals = text.find('=');
      if (equals == std::string::npos) throw std::invalid_argument("--memory NAME=SIZE");
      options.memory_sizes[text.substr(0, equals)] = static_cast<uint32_t>(std::stoul(text.substr(equals + 1), nullptr, 0));
    }
    else if (argument == "--start-ns") options.start = number();
    else if (argument == "--for-ms") options.end = milliseconds(number());
    else if (argument == "--instructions") options.instructions = number();
    else if (argument == "--until") options.until = value();
    else if (argument == "--gdb") options.gdb_port = static_cast<uint16_t>(number());
    else if (argument == "--coverage") options.coverage = value();
    else if (argument == "--trace") options.trace = value();
    else if (argument == "--slice") options.slice = number();
    else if (argument == "--signature") options.signature = value();
    else if (argument == "--dump") {
      const std::string text = value();
      const size_t first = text.find(':'), second = text.find(':', first + 1);
      if (second == std::string::npos) throw std::invalid_argument("--dump ADDRESS:SIZE:FILE");
      const auto part = [&](size_t from, size_t to) {
        return static_cast<uint32_t>(std::stoul(text.substr(from, to - from), nullptr, 0));
      };
      options.dumps.push_back({part(0, first), part(first + 1, second), text.substr(second + 1)});
    }
    else if (argument == "--registers") options.registers = true;
    else if (argument == "--speed") options.speed = true;
    else if (argument == "--hash") options.hash = true;
    else if (argument == "--poke") {
      const std::string text = value();
      const size_t equals = text.find('=');
      if (equals == std::string::npos) throw std::invalid_argument("--poke NAME=N");
      options.pokes[text.substr(0, equals)] = static_cast<uint32_t>(std::stoul(text.substr(equals + 1), nullptr, 0));
    }
    else if (argument == "--no-skip") options.skip = false;
    else if (argument == "--translate") {
      const std::string mode = value();
      const auto known = translate::parse_mode(mode);
      if (!known) throw std::invalid_argument("--translate is off, auto or wait, not " + mode);
      options.translate = *known;
    }
    else if (argument.starts_with("--")) throw std::invalid_argument("no option " + argument);
    else options.file = argument;
  }
  if (options.gdb_port && !(options.coverage + options.trace).empty()) {
    throw std::invalid_argument("--gdb can go back and execute instructions again: not with --coverage or --trace");
  }
  if (options.file.empty()) throw std::invalid_argument("which ELF file?");
  options.end += options.start;
  return options;
}

BoardSpec board(const Options& options) {
  riscv::VirtOptions virt;
  if (!options.isa.empty()) virt.isa = options.isa;
  if (options.hz != 0) virt.hz = options.hz;
  if (options.board == "bare") virt.ram_size = 4 << 20;
  BoardSpec spec = riscv::qemu_virt(virt);
  if (options.board == "lm3s6965evb") spec = arm::lm3s6965evb();
  if (options.board == "hifive1") spec = load_board(COSTAR_BOARDS_DIR "/hifive1.toml");
  if (options.board.ends_with(".toml")) spec = load_board(options.board);
  if (options.board.starts_with("cortex-")) {
    spec = plain_board(options.board.substr(7));
    if (options.hz != 0) spec.core.hz = options.hz;
  }
  if (options.board == "qemu-virt-clic") {
    std::erase_if(spec.peripherals, [](const auto& p) { return p.type == "riscv-plic"; });
    spec.peripherals.push_back({.type = "riscv-clic", .name = "clic", .base = 0x0D00'0000, .size = 0x5000});
  }
  if (options.board == "bare") std::erase_if(spec.peripherals, [](const auto& p) { return p.type == "ns16550"; });
  for (const auto& [name, size] : options.memory_sizes) {
    const auto memory = std::ranges::find(spec.memories, name, &MemorySpec::name);
    if (memory == spec.memories.end()) throw std::invalid_argument("the board has no memory " + name);
    memory->size = size;
  }
  for (const auto& [key, value] : options.params) spec.core.params[key] = value;
  return spec;
}

struct Terminal : Outside {
  explicit Terminal(std::string until) : until(std::move(until)) {}
  const std::string until;
  std::string line;
  bool unsupported = false, found = false;

  void show(std::string_view text) {
    std::fwrite(text.data(), 1, text.size(), stdout);
    for (const char c : text) {
      if (c == '\n') {
        found = found || (!until.empty() && line.find(until) != std::string::npos);
        line.clear();
      } else {
        line += c;
      }
    }
  }
  void send(Time, std::string_view, Frame frame) override {
    show({reinterpret_cast<const char*>(frame.data()), frame.size()});
  }
  void set_output(Time, std::string_view, uint32_t, uint32_t) override {}
  void trace(Time at, std::string_view label, uint32_t, std::string text) override {
    unsupported = unsupported || label == "unsupported";
    std::fprintf(stderr, "[%llu ns] %.*s: %s\n", static_cast<unsigned long long>(at), static_cast<int>(label.size()),
                 label.data(), text.c_str());
  }
  void log(Time, std::string_view text) override { show(text); }
};

// What --coverage and --trace write.
struct Records {
  Records(const Options& options, System& system) : options(options), system(system) {
    if (options.coverage.empty() && options.trace.empty()) return;
    lines = load_line_table(options.file);
    if (!options.trace.empty()) {
      trace_file.open(options.trace, std::ios::binary);
    }
    system.keep_together(true);
    for (size_t number = 0; number < system.cores(); ++number) {
      OfCore& core = *cores.emplace_back(std::make_unique<OfCore>(*this));
      if (!options.trace.empty()) core.trace.emplace(trace_file, system, lines, number);
      if (!system.core(number).observe(&core)) throw std::runtime_error("this core can't be observed");
    }
  }
  struct OfCore final : InstructionObserver {
    explicit OfCore(Records& all) : all(all) {}
    void executed(uint32_t pc, uint32_t next) override {
      if (!all.options.coverage.empty()) all.coverage.executed(pc, next);
      if (trace) trace->executed(pc, next);
    }
    Records& all;
    std::optional<ExecutionTrace> trace;
  };
  void write() {
    for (const auto& core : cores) {
      if (core->trace) core->trace->finish();
    }
    if (options.coverage.empty()) return;
    std::ofstream out(options.coverage, std::ios::binary);
    coverage.write_lcov(out, system.firmware(), lines);
  }

  const Options& options;
  System& system;
  LineTable lines;
  Coverage coverage;
  std::ofstream trace_file;
  std::vector<std::unique_ptr<OfCore>> cores;
};

uint32_t word(const System& system, Bus& bus, const char* symbol) {
  const ElfImage::Symbol* found = system.firmware().find(symbol);
  return found == nullptr ? 0 : bus.peek(found->address, 4).value_or(0);
}

void write_signature(System& system, const std::string& file) {
  const ElfImage::Symbol* begin = system.firmware().find("begin_signature");
  const ElfImage::Symbol* end = system.firmware().find("end_signature");
  if (begin == nullptr || end == nullptr) throw std::runtime_error("the ELF has no begin_signature and end_signature");
  std::ofstream out(file, std::ios::binary);
  for (uint32_t at = begin->address; at < end->address; at += 4) {
    out << std::format("{:08x}\n", system.bus().peek(at, 4).value_or(0));
  }
}

int run(const Options& options) {
  Terminal terminal(options.until);
  History history(terminal);
  Outside& outside = options.gdb_port ? static_cast<Outside&>(history) : terminal;
  System system(board(options), load_elf(options.file), outside, options.start);
  system.use(translate::Translation::of(system.firmware(), options.file, system.core().translator(), options.translate));
  for (size_t core = 0; core < system.cores(); ++core) system.core(core).skip_loops(options.skip);
  for (const auto& [name, number] : options.pokes) {
    const ElfImage::Symbol* const variable = system.firmware().find(name);
    if (variable == nullptr || !system.bus().write(variable->address, 4, number)) {
      throw std::runtime_error("no variable " + name + " to write");
    }
  }
  if (options.gdb_port) {
    history.start(system);
    GdbServer server(*options.gdb_port);
    std::fprintf(stderr, "waiting for GDB: target remote :%u\n", server.port());
    if (server.serve(history) == GdbSession::End::Killed) return 0;
  }
  Records records(options, system);
  const auto began = std::chrono::steady_clock::now();
  // HTIF firmware spins after writing tohost.
  const bool has_tohost = system.firmware().find("tohost") != nullptr;
  constexpr Time kLook = 100'000;
  int status = 124;
  while (system.now() < options.end) {
    if (system.core().cycles() >= options.instructions) {
      status = 0;
      break;
    }
    Time slice = options.slice != 0 ? options.slice : has_tohost ? kLook : options.end;
    if (options.instructions != UINT64_MAX) slice = 1;
    system.run(std::min(options.end, time_add(system.now(), slice)));
    if (system.stopped()) {
      status = terminal.unsupported ? 125 : *system.status();
      break;
    }
    if (const uint32_t result = has_tohost ? word(system, system.bus(), "tohost") : 0; result != 0) {
      status = static_cast<int>(result >> 1);
      break;
    }
    if (terminal.found) {
      status = 0;
      break;
    }
    if (system.next_event() == kNever) break;
  }
  const std::chrono::duration<double> took = std::chrono::steady_clock::now() - began;
  std::fflush(stdout);
  records.write();
  if (options.speed) {
    const double millions = static_cast<double>(system.cycles()) / 1e6;
    uint64_t skipped = 0;
    for (size_t core = 0; core < system.cores(); ++core) skipped += system.core(core).skipped();
    std::fprintf(stderr, "%.1f M cycles (%.1f M skipped), %.6f s virtual, %.4f s real, %.1f MIPS\n", millions,
                 static_cast<double>(skipped) / 1e6, static_cast<double>(system.now()) / 1e9, took.count(),
                 millions / took.count());
  }
  if (options.registers) {
    const auto& names = system.core().registers();
    for (size_t i = 0; i < names.size(); ++i) {
      std::printf("%s %llx\n", names[i].name.c_str(), static_cast<unsigned long long>(system.core().read_register(i)));
    }
  }
  if (options.hash) std::printf("state %s\n", translate::Digest().add(std::span<const uint8_t>(system.save())).hex().c_str());
  for (const Options::Dump& dump : options.dumps) {
    std::vector<uint8_t> bytes(dump.size);
    if (!system.bus().read_block(dump.address, bytes)) throw std::runtime_error("--dump: no memory there");
    std::ofstream(dump.file, std::ios::binary).write(reinterpret_cast<const char*>(bytes.data()), dump.size);
  }
  if (!options.signature.empty()) write_signature(system, options.signature);
  return status;
}

}  // namespace

int main(int argc, char** argv) {
  costar::os::keep_newlines();
  try {
    return run(parse(argc, argv));
  } catch (const std::exception& error) {
    std::fprintf(stderr, "costar_run_elf: %s\n", error.what());
    return 2;
  }
}
