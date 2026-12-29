// Prints the registers of a board's peripheral models, for tools/boards/svd.py
// to compare with a vendor's SVD: "<part> <base> <offset> <name> <reset value>".
#include <cstdio>
#include <memory>

#include "costar/os.hpp"
#include "costar/target/board_file.hpp"
#include "costar/target/nrf/model.hpp"
#include "costar/target/rp2040/model.hpp"
#include "costar/target/stm32/model.hpp"
#include "costar/target/system.hpp"

using namespace costar;
using namespace costar::target;

namespace {

// Never runs: only the parts are wanted.
struct NoCore : Core {
  void reset(uint32_t) override {}
  void run(uint64_t) override {}
  void request_stop() override {}
  uint64_t cycles() const override { return 0; }
  uint64_t idle_cycles() const override { return UINT64_MAX; }
  void skip(uint64_t) override {}
  void set_irq(unsigned, bool) override {}
  const std::vector<Register>& registers() const override {
    static const std::vector<Register> none;
    return none;
  }
  uint64_t read_register(size_t) const override { return 0; }
  void write_register(size_t, uint64_t) override {}
  uint32_t pc() const override { return 0; }
  void set_breakpoint(uint32_t, bool) override {}
  bool at_breakpoint() const override { return false; }
  void state(StateIo&) override {}
};

struct Nowhere : Outside {
  void send(Time, std::string_view, Frame) override {}
  void set_output(Time, std::string_view, uint32_t, uint32_t) override {}
  void trace(Time, std::string_view, uint32_t, std::string) override {}
  void log(Time, std::string_view) override {}
};

}  // namespace

int main(int argc, char** argv) {
  costar::os::keep_newlines();
  if (argc != 2) return std::fprintf(stderr, "usage: %s BOARD.toml\n", argv[0]), 2;
  const BoardSpec board = load_board(argv[1]);
  Catalog types = catalog();
  types.cores[board.core.type] = [](Chip&, Bus&, const CoreSpec&) { return std::make_unique<NoCore>(); };
  Nowhere nowhere;
  System system(board, ElfImage{}, nowhere, 0, types);
  const auto print = [](const std::string& part, uint32_t base, const auto& registers) {
    for (const auto& r : registers) std::printf("%s 0x%08x 0x%x %s 0x%08x\n", part.c_str(), base, r.offset, r.name.c_str(), r.reset);
  };
  for (const PeripheralSpec& part : board.peripherals) {
    Peripheral* model = system.find(part.name);
    if (const auto* st = dynamic_cast<const stm32::Model*>(model)) print(part.name, part.base, st->registers());
    if (const auto* nordic = dynamic_cast<const nrf::Model*>(model)) print(part.name, nordic->base(), nordic->registers());
    if (const auto* pico = dynamic_cast<const rp2040::Model*>(model)) print(part.name, part.base, pico->registers());
  }
}
