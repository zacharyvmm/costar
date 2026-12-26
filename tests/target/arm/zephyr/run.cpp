// costar_arm_zephyr_run BOARD ELF [LIMIT_MS [SLICE_NS]]: run a Zephyr test
// image on one of boards.hpp until it says how it went.  Exit status: 0 it
// succeeded, 1 it failed, 2 it said nothing before the limit.  See suites.py.

#include <algorithm>
#include <cstdio>
#include <exception>
#include <string>

#include "costar/os.hpp"
#include "costar/target/system.hpp"
#include "boards.hpp"

using namespace costar;
using namespace costar::target;

namespace {

struct Terminal : Outside {
  std::string line;
  int verdict = 2;

  void send(Time, std::string_view, Frame frame) override {
    for (const uint8_t character : frame) {
      std::fputc(character, stdout);
      line += static_cast<char>(character);
      if (character != '\n') continue;
      if (line.find("PROJECT EXECUTION SUCCESSFUL") != std::string::npos) verdict = 0;
      if (line.find("PROJECT EXECUTION FAILED") != std::string::npos) verdict = 1;
      line.clear();
    }
  }
  void set_output(Time, std::string_view, uint32_t, uint32_t) override {}
  void trace(Time, std::string_view label, uint32_t, std::string text) override {
    std::fprintf(stderr, "%s: %s\n", std::string(label).c_str(), text.c_str());
  }
  void log(Time, std::string_view text) override { std::fwrite(text.data(), 1, text.size(), stdout); }
};

uint64_t hash_of(const std::vector<uint8_t>& bytes) {
  uint64_t hash = 0xCBF2'9CE4'8422'2325;
  for (const uint8_t byte : bytes) hash = (hash ^ byte) * 0x100'0000'01B3;
  return hash;
}

int run(const std::string& board, const std::string& elf, Time limit, Time slice) {
  Terminal terminal;
  System system(test_board(board), load_elf(elf), terminal, 0, test_catalog());
  while (!system.stopped() && terminal.verdict == 2 && system.now() < limit) {
    if (system.next_event() == kNever) break;  // asleep for ever
    system.run(slice == 0 ? limit : std::min(limit, system.now() + slice));
  }
  std::fflush(stdout);
  if (terminal.verdict == 2) {
    const uint32_t pc = system.core().pc();
    const ElfImage::Symbol* function = system.firmware().at(pc);
    std::fprintf(stderr, "at 0x%08x %s\n", static_cast<unsigned>(pc), function != nullptr ? function->name.c_str() : "");
  }
  std::fprintf(stderr, "%s after %.6f s and %llu cycles, state %016llx\n",
               terminal.verdict == 0 ? "succeeded" : terminal.verdict == 1 ? "failed" : "said nothing",
               static_cast<double>(system.now()) / 1e9, static_cast<unsigned long long>(system.core().cycles()),
               static_cast<unsigned long long>(hash_of(system.save())));
  return terminal.verdict;
}

}  // namespace

int main(int count, char** arguments) {
  costar::os::keep_newlines();
  if (count < 3) {
    std::fprintf(stderr, "usage: %s BOARD ELF [LIMIT_MS [SLICE_NS]]\n", arguments[0]);
    return 2;
  }
  try {
    const Time limit = (count > 3 ? std::stoll(arguments[3]) : 600'000) * 1'000'000;
    return run(arguments[1], arguments[2], limit, count > 4 ? std::stoll(arguments[4]) : 0);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 2;
  }
}
