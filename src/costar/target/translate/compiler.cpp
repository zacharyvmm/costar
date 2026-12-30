#include "costar/target/translate/compiler.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <format>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

#include "costar/target/translate/digest.hpp"
#include "costar/target/translate/host.hpp"

namespace costar::target::translate {

namespace fs = std::filesystem;

namespace {

// No -march: the cache may be used on another machine.  Warnings are for
// people who can do something about them.
constexpr const char* kOptions[] = {
    "-std=c++20", "-O2", "-w", "-fPIC", "-fvisibility=hidden", "-fno-exceptions", "-fno-rtti", "-fno-stack-protector",
    "-fno-asynchronous-unwind-tables", "-fomit-frame-pointer", "-fno-math-errno",
#ifdef __x86_64__
    "-fcf-protection=none",
#endif
#ifdef __i386__
    "-m32",  // a 32-bit costar loads no other code, and the compiler's default may be 64-bit
#endif
    "-ffp-contract=off",  // a fused multiply-add rounds differently
    "-fno-tree-slp-vectorize",  // it packs registers into vectors only to spill them
};
constexpr const char* kLinkOptions[] = {
    "-shared",
#ifdef __linux__
    "-Wl,-s",
#endif
#ifdef __i386__
    "-m32",
#endif
};

void write_file(const fs::path& file, std::string_view text) {
  std::error_code ignored;
  if (file.has_parent_path()) fs::create_directories(file.parent_path(), ignored);
  std::ofstream out(file, std::ios::binary);
  out << text;
  out.close();
  if (!out) throw std::runtime_error("cannot write to " + file.string());
}

// The first lines of what a program wrote.
std::string beginning(const fs::path& file) {
  constexpr size_t kEnough = 2'000;
  std::ifstream in(file, std::ios::binary);
  std::string text(kEnough, '\0');
  in.read(text.data(), kEnough);
  text.resize(static_cast<size_t>(in.gcount()));
  return text;
}

struct Job {
  host::Process process;
  std::string name;
};

// Runs commands side by side until they have all succeeded.  False: stopped.
class Jobs {
 public:
  Jobs(fs::path directory, unsigned most, const std::atomic<bool>& stop)
      : directory_(std::move(directory)), most_(most), stop_(stop) {}

  // `name`.new becomes `name` once the command that writes it has succeeded.
  bool start(std::vector<std::string> command, const std::string& name) {
    command.push_back("-o");
    command.push_back((directory_ / (name + ".new")).string());
    if (!wait_until_fewer_than(most_)) return false;
    running_.push_back({host::Process(command, directory_ / (name + ".log")), name});
    return true;
  }
  bool finish() { return wait_until_fewer_than(1); }

 private:
  bool wait_until_fewer_than(size_t count) {
    while (running_.size() >= count) {
      if (stop_) return false;
      if (std::erase_if(running_, [&](Job& job) { return ended(job); }) == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    }
    return true;
  }

  bool ended(Job& job) {
    const std::optional<bool> succeeded = job.process.poll();
    if (!succeeded) return false;
    if (!*succeeded) throw std::runtime_error("the C++ compiler failed: " + beginning(directory_ / (job.name + ".log")));
    fs::rename(directory_ / (job.name + ".new"), directory_ / job.name);
    return true;
  }

  fs::path directory_;
  size_t most_;
  const std::atomic<bool>& stop_;
  std::vector<Job> running_;
};

}  // namespace

std::optional<Compiler> Compiler::find() {
  if (const char* chosen = std::getenv("COSTAR_CXX"); chosen != nullptr && *chosen != 0) {
    std::istringstream words(chosen);
    std::vector<std::string> command{std::istream_iterator<std::string>(words), {}};
    const auto program = command.empty() ? std::nullopt : host::find_program(command[0]);
    if (!program) return std::nullopt;
    command[0] = program->string();
    return Compiler(std::move(command));
  }
  for (const char* name : {"c++", "g++", "clang++"}) {
    if (const auto program = host::find_program(name)) return Compiler({program->string()});
  }
  return std::nullopt;
}

// Asking it for its version would take longer than loading a translation.
std::string Compiler::digest() const {
  Digest digest;
  std::error_code error;
  const fs::path program = fs::canonical(command_[0], error);
  digest.add(program.string());
  digest.add(std::to_string(fs::file_size(program, error)));
  digest.add(std::to_string(static_cast<long long>(fs::last_write_time(program, error).time_since_epoch().count())));
  for (const std::string& argument : std::span(command_).subspan(1)) digest.add(argument);
  for (const char* option : kOptions) digest.add(option);
  for (const char* option : kLinkOptions) digest.add(option);
  return digest.hex();
}

std::optional<fs::path> Compiler::compile(const std::vector<std::string>& files, const fs::path& directory, unsigned jobs,
                                          const std::atomic<bool>& stop) const {
  for (const Header& header : embedded_headers()) write_file(directory / "include" / header.path, header.text);
  Jobs running(directory, jobs, stop);
  std::vector<std::string> link = command_;
  for (size_t index = 0; index < files.size(); ++index) {
    const fs::path source = directory / std::format("{}.cpp", index);
    // Two runs of the same firmware can sample different hot functions.
    // Resume a partial build only where the generated code still agrees.
    const std::string object = std::format("{}-{}.o", index, Digest().add(files[index]).hex());
    link.push_back((directory / object).string());
    if (fs::exists(directory / object)) continue;
    write_file(source, files[index]);
    std::vector<std::string> command = command_;
    command.insert(command.end(), std::begin(kOptions), std::end(kOptions));
    command.insert(command.end(), {"-I", (directory / "include").string(), "-c", source.string()});
    if (!running.start(std::move(command), object)) return std::nullopt;
  }
  if (!running.finish()) return std::nullopt;
  link.insert(link.end(), std::begin(kLinkOptions), std::end(kLinkOptions));
  if (!running.start(std::move(link), "library.so") || !running.finish()) return std::nullopt;
  return directory / "library.so";
}

}  // namespace costar::target::translate
