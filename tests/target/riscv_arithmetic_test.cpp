// The parts of the RV32 core that compute, by themselves: floating point
// against the host's, whose rounding and flags are IEEE 754's too, and the
// decoder.  riscv_replay_test.cpp and riscv-arch-test run whole programs.
#include <doctest/doctest.h>

#include <bit>
#include <cfenv>
#include <cfloat>
#include <cmath>
#include <format>
#include <random>
#include <string>

#include "costar/target/riscv/decode.hpp"
#include "costar/target/riscv/softfloat.hpp"
#include "costar/uint128.hpp"

using costar::TwoHalves;
using namespace costar::target::riscv;
namespace sf = costar::target::riscv::softfloat;

namespace {

// Numbers whose sums, products and quotients are likely to be special: near
// each other, near the ends of the range, or with few bits set.
template <class Bits>
class Operands {
 public:
  Bits next() {
    constexpr int kFraction = sf::kFractionBits<Bits>;
    constexpr auto kMaxField = static_cast<Bits>(sf::Format<Bits>::kMaxField);
    const Bits sign = random_() % 2 != 0 ? sf::kSign<Bits> : 0;
    const Bits field = pick({Bits(random_() % (kMaxField + 1)), Bits(sf::Format<Bits>::kBias - 3 + random_() % 7), Bits(random_() % 3),
                             Bits(kMaxField - random_() % 3)});
    const Bits fraction = pick({Bits(random_()), Bits{0}, Bits{1}, Bits(~Bits{0}), Bits(Bits{1} << random_() % kFraction)});
    return sign | field << kFraction | (fraction & ((Bits{1} << kFraction) - 1));
  }

 private:
  Bits pick(std::initializer_list<Bits> choices) { return choices.begin()[random_() % choices.size()]; }
  std::mt19937_64 random_{7};
};

struct Rounding {
  sf::Round ours;
  int host;
};
constexpr Rounding kRoundings[] = {{sf::Round::NearestEven, FE_TONEAREST}, {sf::Round::ToZero, FE_TOWARDZERO},
                                   {sf::Round::Down, FE_DOWNWARD}, {sf::Round::Up, FE_UPWARD}};

uint8_t host_flags() {
  const int raised = std::fetestexcept(FE_ALL_EXCEPT);
  return static_cast<uint8_t>(((raised & FE_INEXACT) != 0 ? sf::kInexact : 0) | ((raised & FE_UNDERFLOW) != 0 ? sf::kUnderflow : 0) |
                              ((raised & FE_OVERFLOW) != 0 ? sf::kOverflow : 0) | ((raised & FE_DIVBYZERO) != 0 ? sf::kDivideByZero : 0) |
                              ((raised & FE_INVALID) != 0 ? sf::kInvalid : 0));
}

template <class Bits>
void check_against_host() {
  using Host = typename sf::Format<Bits>::Host;
  Operands<Bits> operands;
  uint64_t wrong = 0;
  for (int round = 0; round < 40'000; ++round) {
    const Rounding rounding = kRoundings[round % 4];
    const Bits a = operands.next(), b = operands.next(), c = operands.next();
    // Also with the inexact flag up, which lets the host's own arithmetic in.
    const uint8_t before = round % 8 < 4 ? 0 : sf::kInexact;
    const auto compare = [&](const std::string& what, auto ours, auto host) {
      volatile Host x = std::bit_cast<Host>(a), y = std::bit_cast<Host>(b), z = std::bit_cast<Host>(c);
      std::fesetround(rounding.host);
      std::feclearexcept(FE_ALL_EXCEPT);
      volatile Host result = host(x, y, z);
      const uint8_t flags = host_flags();
      std::fesetround(FE_TONEAREST);
      const Host expected = result;
      const Bits expected_bits = std::isnan(expected) ? sf::kNaN<Bits> : std::bit_cast<Bits>(expected);
#ifdef __aarch64__
      // Arm looks for underflow before rounding, RISC-V and x86 after it: they
      // may differ where rounding makes the smallest normal number.
      const bool any_underflow = (expected_bits & ~sf::kSign<Bits>) == Bits{1} << sf::kFractionBits<Bits>;
#else
      constexpr bool any_underflow = false;
#endif
      const uint8_t compared = any_underflow ? static_cast<uint8_t>(~sf::kUnderflow) : uint8_t{0xFF};
      uint8_t our_flags = before;
      sf::Context context{rounding.ours, our_flags};
      const Bits bits = ours(context);
      if (bits == expected_bits && ((our_flags ^ (flags | before)) & compared) == 0) return;
      ++wrong;
      if (wrong <= 5) MESSAGE(what, " ", a, " ", b, " ", c, " rounding ", round % 4, ": ", bits, " not ", expected_bits, ", flags ", our_flags, " not ", flags);
    };
    compare("add", [&](auto& context) { return sf::add(context, a, b); }, [](Host x, Host y, Host) { return x + y; });
    compare("subtract", [&](auto& context) { return sf::subtract(context, a, b); }, [](Host x, Host y, Host) { return x - y; });
    compare("multiply", [&](auto& context) { return sf::multiply(context, a, b); }, [](Host x, Host y, Host) { return x * y; });
    compare("divide", [&](auto& context) { return sf::divide(context, a, b); }, [](Host x, Host y, Host) { return x / y; });
#ifdef _WIN32
    const bool quiet_root = sf::is_signaling(a);  // the C library's sqrt() doesn't raise invalid for these
#else
    constexpr bool quiet_root = false;
#endif
    if (!quiet_root) {
      compare("square root", [&](auto& context) { return sf::square_root(context, a); }, [](Host x, Host, Host) { return std::sqrt(x); });
    }
    // An infinity times zero plus a NaN: RISC-V says invalid, x86 leaves it open.
    const bool open = sf::is_nan(c) && ((sf::is_infinite(a) && sf::is_zero(b)) || (sf::is_zero(a) && sf::is_infinite(b)));
    if (!open && costar::target::kHostFma) {
      compare("multiply-add", [&](auto& context) { return sf::multiply_add(context, a, b, c); },
              [](Host x, Host y, Host z) { return std::fma(x, y, z); });
    }
  }
  CHECK(wrong == 0);
}

}  // namespace

TEST_CASE("floating point has the host's results and flags in every rounding mode that it has") {
  if (FLT_EVAL_METHOD != 0) {
    MESSAGE("not compared: this host computes with more precision than the operands have, as 32-bit x86's x87 does");
    return;
  }
  SUBCASE("single") { check_against_host<uint32_t>(); }
  SUBCASE("double") { check_against_host<uint64_t>(); }
}

TEST_CASE("conversions round, saturate and tell") {
  uint8_t flags = 0;
  const auto to_int = [&](double value, sf::Round round) {
    flags = 0;
    sf::Context context{round, flags};
    return sf::to_integer<int32_t>(context, std::bit_cast<uint64_t>(value));
  };
  CHECK(to_int(2.5, sf::Round::NearestEven) == 2);
  CHECK(to_int(2.5, sf::Round::NearestMax) == 3);
  CHECK(to_int(-2.5, sf::Round::Down) == -3);
  CHECK(to_int(-2.5, sf::Round::ToZero) == -2);
  CHECK(flags == sf::kInexact);
  CHECK(to_int(-2147483648.0, sf::Round::ToZero) == INT32_MIN);
  CHECK(flags == 0);
  CHECK(to_int(2147483648.0, sf::Round::ToZero) == INT32_MAX);
  CHECK(flags == sf::kInvalid);
  CHECK(to_int(std::nan(""), sf::Round::ToZero) == INT32_MAX);
  CHECK(to_int(-INFINITY, sf::Round::ToZero) == INT32_MIN);

  flags = 0;
  sf::Context up{sf::Round::Up, flags};
  CHECK(std::bit_cast<float>(sf::from_integer<uint32_t>(up, int32_t{16'777'217})) == 16'777'218.0f);
  CHECK(sf::convert<uint32_t>(up, std::bit_cast<uint64_t>(1e300)) == sf::kInfinity<uint32_t>);
  CHECK(flags == (sf::kInexact | sf::kOverflow));
}

TEST_CASE("the decoder knows what the ISA has, and expands compressed instructions") {
  const Isa full = parse_isa("rv32imafdc_zba_zbb_zbc_zbs_zcb_zicond"), small = parse_isa("rv32i"), embedded = parse_isa("rv32emc");
  const auto shown = [](uint32_t bits, const Isa& isa) {
    const Insn insn = decode(bits, isa);
    return std::format("{} rd {} rs1 {} rs2 {} imm {} length {}", name(insn.op), insn.rd, insn.rs1, insn.rs2, insn.imm, insn.length);
  };
  CHECK(shown(0xFFF1'0113, small) == "Addi rd 2 rs1 2 rs2 0 imm -1 length 4");
  CHECK(shown(0x0000'1141, full) == "Addi rd 2 rs1 2 rs2 0 imm -16 length 2");  // c.addi sp, -16
  CHECK(decode(0x0000'1141, small).op == Op::Illegal);
  CHECK(decode(0x0000'0000, full).op == Op::Illegal);
  CHECK(decode(0x02B5'0533, full).op == Op::Mul);
  CHECK(decode(0x02B5'0533, small).op == Op::Illegal);
  CHECK(decode(0x0105'0513, embedded).op == Op::Addi);   // addi a0, a0, 16
  CHECK(decode(0x0008'0513, embedded).op == Op::Illegal);  // addi a0, a6, 0: x16 isn't there
}

#ifdef __SIZEOF_INT128__
TEST_CASE("128-bit integers from two halves count as the compiler's do") {
  std::mt19937_64 random(3);
  using Native = unsigned __int128;
  const auto same = [](TwoHalves ours, Native theirs) {
    return ours.high == static_cast<uint64_t>(theirs >> 64) && ours.low == static_cast<uint64_t>(theirs);
  };
  const auto number = [&] { return random() >> random() % 64; };
  uint64_t wrong = 0;
  for (int round = 0; round < 20'000; ++round) {
    const uint64_t high = random() % 3 == 0 ? 0 : number(), low = number(), other_high = random() % 2 * number(), other_low = number() | 1;
    const TwoHalves a(high, low), b(other_high, other_low);
    const Native x = Native{high} << 64 | low, y = Native{other_high} << 64 | other_low;
    const auto count = static_cast<unsigned>(random() % 128);
    wrong += !same(a + b, x + y) + !same(a - b, x - y) + !same(a * b, x * y) + !same(a / b, x / y) + !same(a % b, x % y) +
             !same(a << count, x << count) + !same(a >> count, x >> count) + !same(a | b, x | y) + ((a < b) != (x < y)) +
             ((a == b) != (x == y));
  }
  CHECK(wrong == 0);
}
#endif
