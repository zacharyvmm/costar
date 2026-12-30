#include "costar/target/riscv/isa.hpp"

#include <format>
#include <stdexcept>
#include <string>

namespace costar::target::riscv {

namespace {

// False if there is no such extension here.
bool enable(Isa& isa, std::string_view name) {
  const auto on = [](auto&... extensions) {
    ((extensions = true), ...);
    return true;
  };
  if (name == "i") return true;
  if (name == "e") return on(isa.embedded);
  if (name == "g") return on(isa.mul, isa.div, isa.amo, isa.lrsc, isa.f, isa.d);
  if (name == "m") return on(isa.mul, isa.div);
  if (name == "a") return on(isa.amo, isa.lrsc);
  if (name == "f") return on(isa.f);
  if (name == "d") return on(isa.f, isa.d);
  if (name == "c" || name == "zca") return on(isa.zca);
  if (name == "b") return on(isa.zba, isa.zbb, isa.zbs);
  if (name == "zmmul") return on(isa.mul);
  if (name == "zaamo") return on(isa.amo);
  if (name == "zalrsc") return on(isa.lrsc);
  if (name == "zicond") return on(isa.zicond);
  if (name == "zcf") return on(isa.zca, isa.zcf);
  if (name == "zcd") return on(isa.zca, isa.zcd);
  if (name == "zcb") return on(isa.zca, isa.zcb);
  if (name == "zcmp") return on(isa.zca, isa.zcmp);
  if (name == "zba") return on(isa.zba);
  if (name == "zbb") return on(isa.zbb);
  if (name == "zbc") return on(isa.zbc);
  if (name == "zbs") return on(isa.zbs);
  if (name == "zbkb") return on(isa.zbkb);
  if (name == "xvexriscv") return on(isa.xvexriscv);
  if (name == "xandes") return on(isa.xandes);
  // Always there, or hints that need nothing done.
  return name == "zicsr" || name == "zifencei" || name == "zicntr" || name == "zihpm" || name == "zihintpause" || name == "zihintntl";
}

}  // namespace

uint32_t Isa::misa() const {
  constexpr uint32_t kRv32 = 1u << 30;
  const auto letter = [](char name, bool present) { return present ? 1u << (name - 'A') : 0u; };
  return kRv32 | letter('E', embedded) | letter('I', !embedded) | letter('M', mul && div) |
         letter('A', amo && lrsc) | letter('F', f) | letter('D', d) | letter('C', zca) |
         letter('B', zba && zbb && zbs) | letter('U', user);
}

Isa parse_isa(std::string_view text) {
  constexpr std::string_view kPrefix = "rv32";
  if (!text.starts_with(kPrefix) || text.size() == kPrefix.size()) {
    throw std::invalid_argument(std::format("RISC-V ISA \"{}\": expected rv32i... or rv32e...", text));
  }
  Isa isa;
  const auto need = [&](std::string_view name) {
    if (enable(isa, name)) return;
    throw std::invalid_argument(std::format("RISC-V ISA \"{}\": costar doesn't implement extension {}", text, name));
  };
  std::string_view rest = text.substr(kPrefix.size());
  if (rest[0] != 'i' && rest[0] != 'e' && rest[0] != 'g') {
    throw std::invalid_argument(std::format("RISC-V ISA \"{}\": the base must be i, e or g", text));
  }
  const bool letter_c = rest.substr(0, rest.find_first_of("_zx")).find('c') != std::string_view::npos;
  while (!rest.empty()) {
    if (rest[0] == '_') {
      rest.remove_prefix(1);
      continue;
    }
    const bool long_name = rest[0] == 'z' || rest[0] == 'x' || rest[0] == 's';
    const std::string_view name = long_name ? rest.substr(0, rest.find('_')) : rest.substr(0, 1);
    need(name);
    rest.remove_prefix(name.size());
  }
  // C means every compressed instruction that goes with the other letters.
  if (letter_c && isa.f) isa.zcf = true;
  if (letter_c && isa.d) isa.zcd = true;
  if (isa.embedded && isa.f) {
    throw std::invalid_argument(std::format("RISC-V ISA \"{}\": costar has no floating point with rv32e", text));
  }
  if (isa.zcmp && isa.zcd) {
    throw std::invalid_argument(std::format("RISC-V ISA \"{}\": zcmp and zcd share encodings", text));
  }
  if (isa.xvexriscv && isa.xandes) {
    throw std::invalid_argument(std::format("RISC-V ISA \"{}\": xvexriscv and xandes share CSR numbers", text));
  }
  return isa;
}

}  // namespace costar::target::riscv
