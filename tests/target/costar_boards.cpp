// The `costar` command with two RISC-V boards by name ("hifive1", "qemu-virt"),
// wherever it runs: for tests of what it does with target binaries.
#include <stdexcept>

#include "costar/cli.hpp"
#include "costar/target/board_file.hpp"
#include "costar/target/riscv/boards.hpp"

int main(int argc, char** argv) {
  const costar::BoardSource boards{
      .load =
          [](const std::string& name, const auto&) {
            if (name == "hifive1") return costar::target::load_board(COSTAR_BOARDS_DIR "/hifive1.toml");
            if (name == "qemu-virt") return costar::target::riscv::qemu_virt();
            throw std::runtime_error("no board '" + name + "'");
          },
      .types = &costar::target::catalog()};
  return costar::cli::main(argc, argv, {}, boards);
}
