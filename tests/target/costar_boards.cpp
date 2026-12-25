// The `costar` command with RISC-V boards built in
// ("hifive1", "qemu-virt"): for tests of what it does with target binaries,
// without board files.
#include <stdexcept>

#include "costar/cli.hpp"
#include "costar/target/riscv/boards.hpp"

int main(int argc, char** argv) {
  const costar::BoardSource boards{
      .load =
          [](const std::string& name, const auto&) {
            if (name == "hifive1") return costar::target::riscv::hifive1();
            if (name == "qemu-virt") return costar::target::riscv::qemu_virt();
            throw std::runtime_error("no board '" + name + "'");
          },
      .types = &costar::target::catalog()};
  return costar::cli::main(argc, argv, {}, boards);
}
