// Every part of the STM32 families in every stop mode, and with its enable bit off: what reaches
// it from outside, and what it was about to finish, does something only if its clock runs.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "costar.h"
#include "costar_i2c.h"
#include "costar_spi.h"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

enum class Source { Bus, System, Hsi, Lse, Lsi, Outside, Hse };
const char* name_of(Source source) {
  static constexpr std::array<const char*, 7> kNames{"the bus's clock", "SYSCLK", "the HSI", "the LSE", "the LSI", "its input", "the HSE"};
  return kNames[static_cast<size_t>(source)];
}

// What a manual says goes on in stop mode: RM0351, table 23, RM0394, table 21, RM0434, table 23,
// RM0440, table 41, RM0444, table 27 (USARTs: those with "full" features, by table 185), and for
// the others the chapters on low power (RM0008, RM0091, RM0316, RM0367) and on the parts.  The
// stop modes of the F4, F7 and H7 aren't modelled: they only sleep, and everything goes on.
struct Manual {
  std::string board;
  std::vector<uint32_t> modes;  // PWR's bits for each stop mode
  std::vector<std::string> in_stop = {};
  std::vector<std::string> in_stop2 = {};
  bool only_sleeps = false;
};
const Manual kManuals[] = {
    {"nucleo_f103rb", {0, 1}, {}},
    {"nucleo_f072rb", {0, 1}, {"usart1", "usart2", "i2c1"}},
    {"nucleo_f091rc", {0, 1}, {"usart1", "usart2", "usart3", "i2c1"}},
    {"nucleo_f303re", {0, 1}, {"usart1", "usart2", "usart3", "uart4", "uart5", "i2c1", "i2c2", "i2c3"}},
    {"nucleo_l073rz", {0, 1}, {"usart1", "usart2", "lpuart1", "i2c1", "i2c3", "lptim1"}},
    {"nucleo_l476rg", {0, 1, 2},
     {"usart1", "usart2", "usart3", "uart4", "uart5", "lpuart1", "i2c1", "i2c2", "i2c3", "lptim1", "lptim2"},
     {"lpuart1", "i2c3", "lptim1"}},
    {"nucleo_l432kc", {0, 1, 2}, {"usart1", "usart2", "lpuart1", "i2c1", "i2c3", "lptim1", "lptim2"}, {"lpuart1", "i2c3", "lptim1"}},
    {"nucleo_wb55rg", {0, 1, 2}, {"usart1", "lpuart1", "i2c1", "i2c3", "lptim1", "lptim2"}, {"lpuart1", "i2c3", "lptim1"}},
    {"nucleo_g071rb", {0, 1}, {"usart1", "usart2", "lpuart1", "i2c1", "lptim1", "lptim2"}},
    {"nucleo_g0b1re", {0, 1}, {"usart1", "usart2", "usart3", "lpuart1", "lpuart2", "i2c1", "i2c2", "lptim1", "lptim2"}},
    {"nucleo_g474re", {0, 1}, {"usart1", "usart2", "usart3", "uart4", "uart5", "lpuart1", "i2c1", "i2c2", "i2c3", "i2c4", "lptim1"}},
    {.board = "nucleo_f446re", .modes = {0, 1}, .only_sleeps = true},
    {.board = "nucleo_f767zi", .modes = {0, 1}, .only_sleeps = true},
    {.board = "nucleo_h743zi", .modes = {0, 1}, .only_sleeps = true},
};

bool is_a(const std::string& part, std::initializer_list<const char*> kinds) {
  return std::ranges::any_of(kinds, [&](const char* kind) { return part.starts_with(kind); });
}

// "HSI16 only feeds the peripheral which requested it", and those are USARTs and I2Cs; an LPTIM
// works in stop mode "only when the clock is LSI or LSE, or in external clock mode".
bool works_in_stop(const Manual& manual, uint32_t mode, const std::string& part, Source source) {
  if (manual.only_sleeps) return true;
  const std::vector<std::string>& parts = mode == 2 ? manual.in_stop2 : manual.in_stop;
  if (std::ranges::find(parts, part) == parts.end()) return false;
  if (part.starts_with("lptim")) return source == Source::Lsi || source == Source::Lse || source == Source::Outside;
  if (part.starts_with("i2c")) return source == Source::Hsi;
  return source == Source::Hsi || source == Source::Lse;
}

// Where RCC lets firmware choose a part's clock.
struct Choice {
  std::string reg;
  unsigned shift;
  std::vector<std::pair<Source, uint32_t>> values;
};
// RM0385 and RM0410, DCKCFGR2.
std::optional<Choice> choice_f7(const std::string& part) {
  using enum Source;
  static const std::vector<std::string> kInOrder{"usart1", "usart2", "usart3", "uart4", "uart5", "usart6", "uart7", "uart8", "i2c1", "i2c2", "i2c3", "i2c4", "lptim1"};
  const auto found = std::ranges::find(kInOrder, part);
  if (found == kInOrder.end()) return std::nullopt;
  const auto shift = static_cast<unsigned>(2 * (found - kInOrder.begin()));
  if (part == "lptim1") return Choice{"rcc.DCKCFGR2", shift, {{Bus, 0}, {Lsi, 1}, {Hsi, 2}, {Lse, 3}, {Outside, 0}}};
  if (part.starts_with("i2c")) return Choice{"rcc.DCKCFGR2", shift, {{Bus, 0}, {System, 1}, {Hsi, 2}}};
  return Choice{"rcc.DCKCFGR2", shift, {{Bus, 0}, {System, 1}, {Hsi, 2}, {Lse, 3}}};
}
// RM0433, D2CCIP1R, D2CCIP2R and D3CCIPR, without the PLLs; the HSI also as per_ck.
std::optional<Choice> choice_h7(const std::string& part) {
  using enum Source;
  const auto is = [&](std::initializer_list<const char*> parts) { return std::ranges::find(parts, part) != parts.end(); };
  const std::vector<std::pair<Source, uint32_t>> serial{{Bus, 0}, {Hsi, 3}, {Lse, 5}}, i2c{{Bus, 0}, {Hsi, 2}},
      timer{{Bus, 0}, {Lse, 3}, {Lsi, 4}, {Hsi, 5}, {Outside, 0}}, spi{{Bus, 0}, {Hsi, 3}, {Hse, 5}};
  if (is({"usart1", "usart6"})) return Choice{"rcc.D2CCIP2R", 3, serial};
  if (is({"usart2", "usart3", "uart4", "uart5", "uart7", "uart8"})) return Choice{"rcc.D2CCIP2R", 0, serial};
  if (part == "lpuart1") return Choice{"rcc.D3CCIPR", 0, serial};
  if (is({"i2c1", "i2c2", "i2c3"})) return Choice{"rcc.D2CCIP2R", 12, i2c};
  if (part == "i2c4") return Choice{"rcc.D3CCIPR", 8, i2c};
  if (is({"spi1", "spi2", "spi3"})) return Choice{"rcc.D2CCIP1R", 12, {{Hsi, 4}}};
  if (is({"spi4", "spi5"})) return Choice{"rcc.D2CCIP1R", 16, spi};
  if (part == "spi6") return Choice{"rcc.D3CCIPR", 28, spi};
  if (part == "lptim1") return Choice{"rcc.D2CCIP2R", 28, timer};
  if (part == "lptim2") return Choice{"rcc.D3CCIPR", 10, timer};
  if (is({"lptim3", "lptim4", "lptim5"})) return Choice{"rcc.D3CCIPR", 13, timer};
  if (is({"adc1", "adc2", "adc3"})) return Choice{"rcc.D3CCIPR", 16, {{Bus, 0}, {Hsi, 2}}};  // CKMODE = 3, or 0
  if (part.starts_with("fdcan")) return Choice{"rcc.D2CCIP1R", 28, {{Hse, 0}}};
  return std::nullopt;
}
std::optional<Choice> choice(const Manual& manual, const std::string& part) {
  using enum Source;
  if (manual.board == "nucleo_f446re") return std::nullopt;
  if (manual.board == "nucleo_f767zi") return choice_f7(part);
  if (manual.board == "nucleo_h743zi") return choice_h7(part);
  const auto field = [&](const std::vector<std::pair<std::string, unsigned>>& fields) -> std::optional<unsigned> {
    for (const auto& [name, shift] : fields) {
      if (name == part) return shift;
    }
    return std::nullopt;
  };
  if (manual.board.starts_with("nucleo_f")) {
    if (manual.board == "nucleo_f103rb") return std::nullopt;
    const auto shift = field({{"usart1", 0}, {"usart2", 16}, {"usart3", 18}, {"uart4", 20}, {"uart5", 22}, {"i2c1", 4}, {"i2c2", 5}, {"i2c3", 6}});
    const bool exists = std::ranges::find(manual.in_stop, part) != manual.in_stop.end();
    if (!shift || !exists) return std::nullopt;
    if (part.starts_with("i2c")) return Choice{"rcc.CFGR3", *shift, {{Hsi, 0}, {System, 1}}};
    return Choice{"rcc.CFGR3", *shift, {{Bus, 0}, {System, 1}, {Lse, 2}, {Hsi, 3}}};
  }
  if (part == "i2c4") return Choice{"rcc.CCIPR2", 0, {{Bus, 0}, {System, 1}, {Hsi, 2}}};
  const auto shift = field({{"usart1", 0}, {"usart2", 2}, {"usart3", 4}, {"uart4", 6}, {"uart5", 8}, {"lpuart2", 8}, {"lpuart1", 10},
                            {"i2c1", 12}, {"i2c2", 14}, {"i2c3", 16}, {"lptim1", 18}, {"lptim2", 20}});
  const bool exists = std::ranges::find(manual.in_stop, part) != manual.in_stop.end();
  if (!shift || !exists) return std::nullopt;
  if (part.starts_with("lptim")) return Choice{"rcc.CCIPR", *shift, {{Bus, 0}, {Lsi, 1}, {Hsi, 2}, {Lse, 3}, {Outside, 0}}};
  if (part.starts_with("i2c")) return Choice{"rcc.CCIPR", *shift, {{Bus, 0}, {System, 1}, {Hsi, 2}}};
  return Choice{"rcc.CCIPR", *shift, {{Bus, 0}, {System, 1}, {Hsi, 2}, {Lse, 3}}};
}

// ── What a part does, up to its interrupt ─────────────────────────────

struct Probe {
  std::string what;
  std::function<void(TestBoard&)> start;
  std::function<void(TestBoard&)> outside = {};  // none: it finishes on its own, within a millisecond
};

void start_oscillators(TestBoard& board) {
  if (board.has("rcc.D1CFGR")) {
    board.set("rcc.CR", 1 | 1u << 16);  // and the HSE
    return void(board.wait("rcc.CR", 1u << 2 | 1u << 17, 1u << 2 | 1u << 17));
  }
  const bool old = board.has("rcc.CFGR3") || board.has("rcc.CIR");  // F0, F1, F3: HSION is the first bit
  const bool l0 = !old && board.has("pwr.CR");
  const uint32_t hsi = old || l0 ? 1 : 1u << 8;
  board.set("rcc.CR", hsi);
  board.wait("rcc.CR", hsi << (old ? 1 : 2), hsi << (old ? 1 : 2));
}

void start_slow_clocks(TestBoard& board) {
  constexpr Time kPatienceUs = 1'000'000, kStep = 10'000;
  board.clock({"pwr"});
  board.set(board.has("pwr.CR") ? "pwr.CR" : "pwr.CR1", 1u << 8);  // DBP
  board.set("rcc.CSR", 1);
  board.wait("rcc.CSR", 2, 2, kPatienceUs, kStep);
  const bool in_bdcr = board.has("rcc.BDCR");
  const uint32_t lse = in_bdcr ? 1 : 1u << 8;
  board.set(in_bdcr ? "rcc.BDCR" : "rcc.CSR", lse);
  board.wait(in_bdcr ? "rcc.BDCR" : "rcc.CSR", 2 * lse, 2 * lse, kPatienceUs, kStep);
}

void pulse(TestBoard& board, const std::string& part, uint32_t input, unsigned times) {
  for (unsigned i = 0; i < 2 * times; ++i) {
    board.run_us(20);
    board.input(part, input, 1 - i % 2);
  }
}

std::vector<Probe> timer_probes(TestBoard& known, const std::string& part) {
  const std::string t = part + ".";
  const auto set_up = [t](TestBoard& board, uint32_t slave_mode, uint32_t prescaler, uint32_t reload) {
    board.write(t + "PSC", prescaler);
    board.write(t + "ARR", reload);
    board.write(t + "EGR", 1);
    if (slave_mode != 0) board.write(t + "SMCR", slave_mode);
    board.write(t + "SR", 0);
    board.write(t + "DIER", 1);
    board.write(t + "CR1", 1);
  };
  std::vector<Probe> all = {{"counts to its end", [=](TestBoard& board) { set_up(board, 0, 15, 100); }}};
  if (!known.has(t + "CCMR1")) return all;
  all.push_back({"captures its input",
                 [=](TestBoard& board) {
                   board.write(t + "CCMR1", 1);
                   board.write(t + "CCER", 1);
                   board.write(t + "DIER", 2);
                 },
                 [=](TestBoard& board) { pulse(board, part, 16, 1); }});
  all.push_back({"compares",
                 [=](TestBoard& board) {
                   board.write(t + "CCR1", 50);
                   set_up(board, 0, 15, 100);
                   board.write(t + "DIER", 2);
                 }});
  if (!known.has(t + "SMCR")) return all;
  all.push_back({"counts its input",
                 [=](TestBoard& board) {
                   board.write(t + "CCMR1", 1);
                   set_up(board, 7 | 5u << 4, 0, 1);
                 },
                 [=](TestBoard& board) { pulse(board, part, 16, 4); }});
  all.push_back({"is triggered by its input",
                 [=](TestBoard& board) {
                   board.write(t + "CCMR1", 1);
                   set_up(board, 4 | 5u << 4, 0, 1000);
                   board.write(t + "CR1", 0);
                   board.write(t + "DIER", 1u << 6);  // TIE
                 },
                 [=](TestBoard& board) { pulse(board, part, 16, 1); }});
  if (!known.has(t + "CCR4")) return all;
  all.push_back({"counts ETR", [=](TestBoard& board) { set_up(board, 1u << 14, 0, 1); },
                 [=](TestBoard& board) { pulse(board, part, 20, 4); }});
  return all;
}

Probe low_power_timer_probe(const std::string& part, Source source) {
  const std::string t = part + ".";
  const bool outside = source == Source::Outside;
  Probe probe{outside ? "counts its clock" : "counts to its end", [=](TestBoard& board) {
                board.write(t + "CFGR", outside ? 1 : 0);
                board.write(t + "IER", 2);
                board.write(t + "CR", 1);
                board.write(t + "ARR", outside ? 3 : source == Source::Lse || source == Source::Lsi ? 32 : 2000);
                board.wait(t + "ISR", 1u << 4, 1u << 4);
                board.write(t + "ICR", 0x7F);
                board.write(t + "CR", 1 | 1u << 2);
              }};
  if (outside) probe.outside = [=](TestBoard& board) { pulse(board, part, 16, 4); };
  return probe;
}

Probe serial_probe(TestBoard& known, const std::string& part) {
  const std::string u = part + ".";
  return {"receives a byte",
          [u, f1 = known.has(u + "DR"), low = part.starts_with("lpuart")](TestBoard& board) {
            board.write(u + "BRR", low ? 0x300 : 16);
            board.write(u + "CR1", f1 ? 1u << 13 | 1u << 5 | 1u << 2 : 1u << 5 | 1u << 2 | 1u << 1 | 1);  // UESM
            board.run_ms(2);
          },
          [part](TestBoard& board) { board.receive(part, {'!'}); }};
}

Probe i2c_probe(TestBoard& known, const std::string& part) {
  const std::string i = part + ".";
  return {"is addressed",
          [i, f1 = known.has(i + "DR")](TestBoard& board) {
            board.write(i + "OAR1", (f1 ? 1u << 14 : 1u << 15) | 0x30 << 1);
            if (f1) {
              board.write(i + "CR2", 8 | 1u << 9);
              board.write(i + "CR1", 1);
              board.write(i + "CR1", 1 | 1u << 10);
            } else {
              board.write(i + "TIMINGR", 3u << 28 | 0x0F << 8 | 0x13);
              board.write(i + "CR1", 1 | 1u << 3 | 1u << 18);  // ADDRIE, WUPEN
            }
          },
          [part](TestBoard& board) { board.receive(part, {0x00, 0x30, 7, COSTAR_I2C_MSG_RESTART, 0, 2, 0x11, 0x22}); }};
}

Probe spi_probe(TestBoard& known, const std::string& part) {
  const std::string s = part + ".";
  if (known.has(s + "CFG1")) {
    return {"sends a byte", [s](TestBoard& board) {
              board.write(s + "CFG1", 7 | 7u << 16 | 2u << 28);
              board.write(s + "CFG2", 1u << 22 | 1u << 26);  // MASTER, SSM
              board.write(s + "CR2", 1);
              board.write(s + "IER", 1u << 3);
              board.write(s + "CR1", 1u << 12 | 1);
              board.write(s + "TXDR", 0x5A, 1);
              board.set(s + "CR1", 1u << 9);
            }};
  }
  const bool v1 = known.has("exti.IMR") && !known.has("rcc.CFGR3") && !known.has("lptim1.CR");
  return {"sends a byte", [s, v1](TestBoard& board) {
            board.write(s + "CR2", v1 ? 1u << 6 : 0x1700 | 1u << 6);
            board.write(s + "CR1", 1u << 2 | 7u << 3 | 1u << 8 | 1u << 9);
            board.set(s + "CR1", 1u << 6);
            board.write(s + "DR", 0x5A, 1);
          }};
}

Probe adc_probe(TestBoard& known, const std::string& part, Source source) {
  const std::string a = part + ".";
  if (known.has(a + "CR2") && known.has("rcc.AHB1ENR")) {
    return {"converts", [a](TestBoard& board) {
              board.write(a + "CR2", 1);
              board.write(a + "SMPR2", 7);
              board.write(a + "CR1", 1u << 5);
              board.write(a + "CR2", 1 | 1u << 30);
            }};
  }
  if (known.has(a + "CR2")) {
    return {"converts", [a](TestBoard& board) {
              board.set("rcc.CFGR", 3u << 14);
              board.write(a + "CR2", 1);
              board.run_us(10);
              board.write(a + "SMPR2", 7);
              board.write(a + "CR1", 1u << 5);
              board.write(a + "CR2", 1 | 7u << 17 | 1u << 20);
              board.write(a + "CR2", 1 | 7u << 17 | 1u << 20 | 1u << 22);
            }};
  }
  return {"converts", [a, part, source, small = known.has(a + "CHSELR")](TestBoard& board) {
            const int number = part.back() - '0';
            const auto common = [&](const char* name) { return board.has(std::string(name) + ".CCR"); };
            const std::string its_common = number == 3 && common("adc3_common") ? "adc3_common"
                                           : common("adc_common")           ? "adc_common"
                                           : number <= 2                    ? "adc12_common"
                                           : common("adc34_common") ? "adc34_common"
                                                                            : "adc345_common";
            board.clock({its_common});
            board.write(a + "CR", 1u << 28);
            if (small) board.write(a + "CFGR2", 2u << 30); else board.write(its_common + ".CCR", source == Source::Bus ? 3u << 16 : 0);
            if (board.has(a + "PCSEL")) board.write(a + "PCSEL", 1u << 1);
            board.run_us(20);
            board.set(a + "CR", 1);
            board.wait(a + "ISR", 1, 1);
            if (small) {
              board.write(a + "CHSELR", 1);
              board.write(a + "SMPR", 7);
            } else {
              board.write(a + "SQR1", 1u << 6);
              board.write(a + "SMPR1", 7u << 3);
            }
            board.run_us(10);
            board.write(a + "IER", 4);
            board.set(a + "CR", 1u << 2);
          }};
}

std::vector<Probe> dma_probe(TestBoard& known, const std::string& part) {
  const std::string d = part + ".";
  if (part == "mdma") {
    return {{"copies memory", [d](TestBoard& board) {
               board.write(d + "C3SAR", 0x0800'0000);
               board.write(d + "C3DAR", 0x2400'0400);
               board.write(d + "C3BNDTR", 0x1'0000);
               // Both addresses go up by words, 128 bytes a buffer; one request is for the whole block.
               board.write(d + "C3TCR", 2 | 2u << 2 | 2u << 4 | 2u << 6 | 2u << 8 | 2u << 10 | 127u << 18 | 1u << 28 | 1u << 30);
               board.write(d + "C3CR", 1u << 2 | 1);
               board.write(d + "C3CR", 1u << 2 | 1 | 1u << 16);
             }}};
  }
  if (known.has(d + "S1CR")) {
    if (part == "dma1" && !known.has("mdma.GISR0")) return {};  // no copies from memory to memory
    return {{"copies memory", [d, h7 = known.has("mdma.GISR0")](TestBoard& board) {
               board.write(d + "S1PAR", 0x0800'0000);
               board.write(d + "S1M0AR", h7 ? 0x2400'0400 : 0x2000'0400);
               board.write(d + "S1NDTR", 500);
               board.write(d + "S1CR", 2u << 6 | 1u << 10 | 1u << 4);
               board.set(d + "S1CR", 1);
             }}};
  }
  return {{"copies memory", [d, h7 = part == "bdma1"](TestBoard& board) {
             board.write(d + "CPAR1", h7 ? 0x3800'0000 : 0x0800'0000);
             board.write(d + "CMAR1", h7 ? 0x3800'0400 : 0x2000'0400);
             board.write(d + "CNDTR1", 500);
             board.write(d + "CCR1", 1u << 14 | 1u << 7 | 1u << 6 | 1u << 1 | 1);
           }}};
}

Probe can_probe(TestBoard& known, const std::string& part) {
  const std::string c = part + ".";
  if (known.has(c + "MCR")) {
    return {"receives a frame",
            [c](TestBoard& board) {
              board.write(c + "MCR", 1);
              board.wait(c + "MSR", 1, 1);
              board.write(c + "BTR", 1 | 12u << 16 | 1u << 20);
              board.write(c + "FMR", 0x2A1C'0E01);
              board.write(c + "FS1R", 1);
              board.write(c + "FA1R", 1);
              board.write(c + "FMR", 0x2A1C'0E00);
              board.write(c + "IER", 1u << 1);
              board.write(c + "MCR", 0);
              board.wait(c + "MSR", 1, 0);
              board.run_ms(1);
            },
            [part](TestBoard& board) { board.receive(part, {0, 0, 1, 0x23, 0}); }};
  }
  if (known.has("rcc.D1CFGR")) {
    return {"receives a frame",
            [c](TestBoard& board) {
              board.write(c + "CCCR", 1);
              board.write(c + "CCCR", 3);
              board.write(c + "NBTP", 3u << 25 | 12u << 8 | 1);  // 500 kbit/s
              board.write(c + "RXF0C", 0x100 | 3u << 16);        // for all, as GFC says
              board.write(c + "IE", 1);
              board.write(c + "ILE", 1);
              board.write(c + "CCCR", 0);
              board.run_ms(1);
            },
            [part](TestBoard& board) { board.receive(part, {0, 0, 1, 0x23, 0}); }};
  }
  return {"receives a frame",
          [c](TestBoard& board) {
            if (board.has("rcc.CCIPR2") && board.has("rcc.APBENR1")) board.write("rcc.CCIPR2", 0); else board.set("rcc.CCIPR", 2u << 24);
            board.write(c + "CCCR", 1);
            board.write(c + "CCCR", 3);
            board.write(c + "NBTP", 1u << 16 | 11u << 8 | 2);
            board.write(c + "RXGFC", 0);
            board.write(c + "IE", 1);
            board.write(c + "ILE", 1);
            board.write(c + "CCCR", 0);
            board.run_ms(1);
          },
          [part](TestBoard& board) { board.receive(part, {0, 0, 1, 0x23, 0}); }};
}

std::vector<Probe> probes_of(TestBoard& known, const std::string& part, Source source) {
  if (part.starts_with("tim")) return timer_probes(known, part);
  if (part.starts_with("lptim")) return {low_power_timer_probe(part, source)};
  if (is_a(part, {"usart", "uart", "lpuart"})) return {serial_probe(known, part)};
  if (part.starts_with("i2c")) return {i2c_probe(known, part)};
  if (part.starts_with("spi")) return {spi_probe(known, part)};
  if (part.starts_with("adc") && part.size() == 4) return {adc_probe(known, part, source)};
  if (part.starts_with("dmamux") || part == "dma2d") return {};
  if (is_a(part, {"dma", "bdma", "mdma"})) return dma_probe(known, part);
  if (is_a(part, {"can", "fdcan"})) return part == "can2" || part == "fdcan_ccu" ? std::vector<Probe>{} : std::vector{can_probe(known, part)};  // its filters are CAN1's
  return {};
}

// ── The table ─────────────────────────────────────────────────────────

bool interrupts(TestBoard& board) { return !board.core().lines.empty(); }

// The part at work on this clock, up to `probe.start`.
void prepare(TestBoard& board, const std::string& part, const std::optional<Choice>& chosen, uint32_t value, const Probe& probe) {
  start_oscillators(board);
  start_slow_clocks(board);
  if (chosen) board.write(chosen->reg, value << chosen->shift);
  board.clock({part});
  for (const char* mask : {"exti.IMR", "exti.IMR1", "exti.IMR2"}) {
    if (board.has(mask)) board.write(mask, ~0u);
  }
  probe.start(board);
  REQUIRE_FALSE(interrupts(board));
}

void let_happen(TestBoard& board, const Probe& probe) {
  if (probe.outside) probe.outside(board);
  board.run_ms(6);  // a byte at 2048 baud, of the LSE, takes 5
}

}  // namespace

TEST_CASE("stm32 clocks: a part does something in stop mode if the manual's table says so, for its clock") {
  unsigned working = 0, standing = 0;
  for (const Manual& manual : kManuals) {
    TestBoard known(manual.board);
    for (const PeripheralSpec& spec : shipped_board(manual.board).peripherals) {
      const std::optional<Choice> chosen = choice(manual, spec.name);
      std::vector<std::pair<Source, uint32_t>> sources = {{Source::Bus, 0}};
      if (chosen) sources = chosen->values;
      for (const auto& [source, value] : sources) {
        for (const Probe& probe : probes_of(known, spec.name, source)) {
          for (const uint32_t mode : manual.modes) {
            INFO(manual.board, ": ", spec.name, " ", probe.what, " on ", name_of(source), " in stop mode ", mode);
            TestBoard board(manual.board);
            prepare(board, spec.name, chosen, value, probe);
            board.write(board.has("pwr.CR") ? "pwr.CR" : "pwr.CR1", 1u << 8 | mode);
            board.sleep_deeply();
            let_happen(board, probe);
            const bool works = works_in_stop(manual, mode, spec.name, source);
            CHECK(interrupts(board) == works);
            CHECK_FALSE(board.system().stopped());
            ++(works ? working : standing);
            if (works) continue;
            // What came from outside is lost, and what it was at goes on.
            board.sleep_deeply(false);
            start_oscillators(board);
            board.run_ms(6);
            CHECK(interrupts(board) == !probe.outside);
          }
        }
      }
    }
  }
  CHECK(working > 100);
  CHECK(standing > 1000);
}

TEST_CASE("stm32 clocks: a part does something while its enable bit is on, on each clock, and nothing while it is off") {
  for (const Manual& manual : kManuals) {
    TestBoard known(manual.board);
    for (const PeripheralSpec& spec : shipped_board(manual.board).peripherals) {
      const std::optional<Choice> chosen = choice(manual, spec.name);
      std::vector<std::pair<Source, uint32_t>> sources = {{Source::Bus, 0}};
      if (chosen) sources = chosen->values;
      for (const auto& [source, value] : sources) {
        for (const Probe& probe : probes_of(known, spec.name, source)) {
          INFO(manual.board, ": ", spec.name, " ", probe.what, " on ", name_of(source));
          TestBoard on(manual.board);
          prepare(on, spec.name, chosen, value, probe);
          let_happen(on, probe);
          CHECK(interrupts(on));

          TestBoard off(manual.board);
          prepare(off, spec.name, chosen, value, probe);
          off.stop_clock(spec.name);
          let_happen(off, probe);
          CHECK_FALSE(interrupts(off));
          off.clock({spec.name});
          off.run_ms(6);
          CHECK(interrupts(off) == !probe.outside);
        }
      }
    }
  }
}

// ── From one part to another ──────────────────────────────────────────

namespace {

// TIM2's updates are its TRGO, one every 100 us of a 16 MHz clock.
void start_leader(TestBoard& board) {
  board.write("tim2.PSC", 15);
  board.write("tim2.ARR", 99);
  board.write("tim2.EGR", 1);
  board.write("tim2.SR", 0);
  board.write("tim2.CR2", 2u << 4);
  board.write("tim2.CR1", 1);
}

}  // namespace

TEST_CASE("stm32 clocks: a timer counts another's triggers only while its own clock is on") {
  for (const char* name : {"stm32f4_disco", "nucleo_f103rb", "nucleo_f072rb", "nucleo_f303re", "nucleo_l476rg", "nucleo_g474re", "nucleo_g0b1re"}) {
    CAPTURE(name);
    TestBoard board(name);
    board.clock({"tim2", "tim3"});
    board.write("tim3.SMCR", 7 | 1u << 4);  // ITR1: TIM2
    board.write("tim3.CR1", 1);
    start_leader(board);
    const Time period = board.wait("tim3.CNT", 0xFFFF, 1);
    board.wait("tim3.CNT", 0xFFFF, 5);
    board.run_us(1);
    board.stop_clock("tim3");
    board.run_ns(10 * period);
    board.clock({"tim3"});
    CHECK(board.read("tim3.CNT") == 5);
    board.wait("tim3.CNT", 0xFFFF, 6);
    CHECK_FALSE(board.system().stopped());
  }
}

TEST_CASE("stm32 clocks: a trigger converts nothing while the converter's clock is off") {
  for (const bool f4 : {true, false}) {
    CAPTURE(f4);
    TestBoard board(f4 ? "stm32f4_disco" : "nucleo_l476rg");
    board.clock({"tim2", "adc1"});
    if (f4) {
      board.write("adc1.CR2", 1 | 6u << 24 | 1u << 28);  // TIM2_TRGO
      board.write("adc1.CR1", 1u << 5);
    } else {
      board.clock({"adc_common"});
      board.write("adc1.CR", 1u << 28);
      board.write("adc_common.CCR", 1u << 16);
      board.run_us(20);
      board.set("adc1.CR", 1);
      board.wait("adc1.ISR", 1, 1);
      board.write("adc1.CFGR", 11u << 6 | 1u << 10);  // TIM2_TRGO
      board.write("adc1.IER", 4);
      board.set("adc1.CR", 1u << 2);
    }
    const unsigned irq = 18;
    const char* data = "adc1.DR";
    start_leader(board);
    while (!board.irq(irq)) board.run_us(1);
    board.read(data);
    REQUIRE_FALSE(board.irq(irq));
    board.stop_clock("adc1");
    board.run_ms(5);
    board.write("tim2.CR1", 0);
    board.clock({"adc1"});
    board.run_ms(5);
    CHECK_FALSE(board.irq(irq));
    board.write("tim2.CR1", 1);
    board.run_ms(5);
    CHECK(board.irq(irq));
  }
}

TEST_CASE("stm32 clocks: a controller without its clock doesn't take a timer's requests, nor keep them") {
  for (const bool f4 : {true, false}) {
    CAPTURE(f4);
    TestBoard board(f4 ? "stm32f4_disco" : "nucleo_l476rg");
    board.clock({"tim2", "dma1"});
    const std::string left = f4 ? "dma1.S1NDTR" : "dma1.CNDTR2";
    if (f4) {
      board.write("dma1.S1PAR", 0x2000'0000);
      board.write("dma1.S1M0AR", 0x2000'0100);
      board.write(left, 100);
      board.write("dma1.S1CR", 3u << 25 | 1u << 10 | 1);  // TIM2_UP
    } else {
      board.write("dma1.CSELR", 4u << 4);
      board.write("dma1.CPAR2", 0x2000'0000);
      board.write("dma1.CMAR2", 0x2000'0100);
      board.write(left, 100);
      board.write("dma1.CCR2", 1u << 7 | 1);
    }
    board.write("tim2.DIER", 1u << 8);  // UDE
    start_leader(board);
    board.wait(left, 0xFFFF, 98);
    board.stop_clock("dma1");
    board.run_ms(5);
    board.write("tim2.CR1", 0);
    board.clock({"dma1"});
    board.run_ms(5);
    CHECK(board.read(left) == 98);
    board.write("tim2.CR1", 1);
    board.wait(left, 0xFFFF, 97);
  }
}

// RM0351, 30.3.16: a break "clears [MOE] asynchronously", and its flag is a register's.
TEST_CASE("stm32 clocks: a break takes the outputs away without a clock, and its flag comes with one") {
  for (const auto& [name, irq] : {std::pair{"stm32f4_disco", 24u}, {"nucleo_l476rg", 24u}, {"nucleo_f103rb", 24u}}) {
    CAPTURE(name);
    for (const bool goes : {false, true}) {
      CAPTURE(goes);
      TestBoard board(name);
      board.clock({"tim1"});
      board.write("tim1.BDTR", 1u << 15 | 1u << 12 | 1u << 13);  // BKE, active high
      board.write("tim1.DIER", 1u << 7);
      board.stop_clock("tim1");
      board.input("tim1", 21, 1);
      if (goes) board.input("tim1", 21, 0);
      CHECK((board.peek("tim1.BDTR") >> 15 & 1) == 0);
      board.run_ms(1);
      CHECK_FALSE(board.irq(irq));
      board.clock({"tim1"});
      CHECK((board.read("tim1.BDTR") >> 15 & 1) == 0);
      CHECK(board.irq(irq) == !goes);
    }
  }
}

// A pin that is at another level when the timer samples it again makes an edge then.
TEST_CASE("stm32 clocks: a capture without a clock is lost if the pin goes back, and else comes with the clock") {
  for (const char* name : {"stm32f4_disco", "nucleo_l476rg", "nucleo_g071rb"}) {
    for (const bool goes : {true, false}) {
      CAPTURE(name);
      CAPTURE(goes);
      TestBoard board(name);
      board.clock({"tim2"});
      board.write("tim2.PSC", 15);
      board.write("tim2.EGR", 1);
      board.write("tim2.SR", 0);
      board.write("tim2.CCMR1", 1);
      board.write("tim2.CCER", 1);
      board.write("tim2.CR1", 1);
      board.run_ms(1);
      const uint32_t count = board.read("tim2.CNT");
      REQUIRE(count > 100);
      board.stop_clock("tim2");
      board.run_ms(1);
      board.input("tim2", 16, 1);
      board.run_ms(1);
      if (goes) board.input("tim2", 16, 0);
      board.run_ms(1);
      board.clock({"tim2"});
      CHECK((board.read("tim2.SR") & 2) == (goes ? 0 : 2));
      CHECK(board.read("tim2.CCR1") == (goes ? 0 : count));
    }
  }
}

TEST_CASE("stm32 clocks: an encoder that turns while its timer has no clock isn't counted") {
  for (const char* name : {"stm32f4_disco", "nucleo_l476rg"}) {
    CAPTURE(name);
    TestBoard board(name);
    board.clock({"tim3"});
    board.write("tim3.ARR", 0xFFFF);
    board.write("tim3.SMCR", 3);
    board.write("tim3.CR1", 1);
    board.input("tim3", 22, 10);
    CHECK(board.read("tim3.CNT") == 10);
    board.stop_clock("tim3");
    board.input("tim3", 22, 25);
    board.clock({"tim3"});
    CHECK(board.read("tim3.CNT") == 10);
    board.input("tim3", 22, 27);
    CHECK(board.read("tim3.CNT") == 12);
  }
}

// ── What takes time ───────────────────────────────────────────────────

namespace {

struct Work {
  std::string board, part;
  std::function<void(TestBoard&)> prepare, begin;
  std::string status;
  uint32_t mask, busy;  // of the status, while it isn't over
  bool from_outside = false;  // and is lost without a clock
  bool starts_over = false;   // after a pause, instead of taking the rest of its time
  // Where RCC chooses its clock, with a source that runs and one that doesn't.
  std::string choice = {};
  uint32_t runs = 0, stands = 0;
};

// Another machine that goes on from a snapshot.
std::unique_ptr<TestBoard> another(const std::string& name, TestBoard& board) {
  auto other = std::make_unique<TestBoard>(name);
  other->run_us(3);
  other->system().restore(board.system().save());
  return other;
}

// Each takes between 5 us and 3 ms.
std::vector<Work> works() {
  const auto store = [](const std::string& reg, uint32_t value, unsigned width = 4) {
    return [=](TestBoard& board) { board.write(reg, value, width); };
  };
  const auto usart_v2 = [](TestBoard& board) {
    board.write("usart2.BRR", 1667);
    board.write("usart2.CR1", 1u << 3 | 1u << 2 | 1);
    board.run_ms(2);
  };
  const auto usart = [](TestBoard& board) {
    board.write("usart2.BRR", 1667);
    board.write("usart2.CR1", 1u << 13 | 1u << 3 | 1u << 2);
    board.run_ms(2);
  };
  const auto spi = [](TestBoard& board) {
    board.write("spi1.CR1", 1u << 2 | 7u << 3 | 1u << 8 | 1u << 9);
    board.set("spi1.CR1", 1u << 6);
  };
  const auto i2c = [](TestBoard& board) {
    board.write("i2c1.CR2", 16);
    board.write("i2c1.CCR", 80);
    board.write("i2c1.TRISE", 17);
    board.write("i2c1.CR1", 1);
  };
  const auto i2c_v2 = [](TestBoard& board) {
    board.answer("i2c1", [](const Frame& asked) { return std::vector<Frame>{{asked[0], asked[1], asked[2], COSTAR_I2C_ACK}}; });
    board.write("i2c1.TIMINGR", 3u << 28 | 0x0F << 8 | 0x13);
    board.write("i2c1.CR1", 1);
  };
  const auto can = [](TestBoard& board) {
    can_probe(board, "can1").start(board);
    board.write("can1.TDT0R", 8);
  };
  const auto fdcan = [](TestBoard& board) {
    can_probe(board, "fdcan1").start(board);
    board.write(0x4000'A400 + 0x278, 0x123u << 18);
    board.write(0x4000'A400 + 0x27C, 0);
  };
  const auto adc = [](TestBoard& board) {
    board.write("adc1.CR2", 1);
    board.write("adc1.SMPR2", 7);
    board.run_us(100);
  };
  const auto adc_v3 = [](TestBoard& board) {
    board.clock({"adc_common"});
    board.write("adc1.CR", 1u << 28);
    board.write("adc_common.CCR", 3u << 16);
    board.run_us(20);
    board.set("adc1.CR", 1);
    board.wait("adc1.ISR", 1, 1);
    board.write("adc1.SQR1", 1u << 6);
    board.write("adc1.SMPR1", 7u << 3);
  };
  const auto calibrates = [](TestBoard& board) {
    board.clock({"adc_common"});
    board.write("adc1.CR", 1u << 28);
    board.write("adc_common.CCR", 3u << 16);
    board.run_us(20);
  };
  const auto h7_on_hsi = [](TestBoard& board) {
    start_oscillators(board);
    board.write("rcc.D3CCIPR", 2u << 16);
    board.write("rcc.D2CCIP1R", 4u << 12);
  };
  const auto h7_adc = [h7_on_hsi](TestBoard& board) {
    h7_on_hsi(board);
    board.write("adc1.CR", 1u << 28);
    board.run_us(20);
    board.set("adc1.CR", 1);
    board.wait("adc1.ISR", 1, 1);
    board.write("adc1.PCSEL", 1u << 1);
    board.write("adc1.SQR1", 1u << 6);
    board.write("adc1.SMPR1", 7u << 3);
  };
  const auto h7_calibrates = [h7_on_hsi](TestBoard& board) {
    h7_on_hsi(board);
    board.write("adc1.CR", 1u << 28);
    board.run_us(20);
  };
  const auto h7_spi = [h7_on_hsi](TestBoard& board) {
    h7_on_hsi(board);
    board.write("spi1.CFG1", 7 | 7u << 16 | 7u << 28);
    board.write("spi1.CFG2", 1u << 22 | 1u << 26);
    board.write("spi1.CR2", 1);
    board.write("spi1.CR1", 1u << 12 | 1);
    board.write("spi1.TXDR", 0x5A, 1);
  };
  const auto h7_can = [](TestBoard& board) {
    start_oscillators(board);
    can_probe(board, "fdcan1").start(board);
    board.write("fdcan1.CCCR", 1);
    board.write("fdcan1.CCCR", 3);
    board.write("fdcan1.TXBC", 0x200 | 2u << 24);
    board.write("fdcan1.CCCR", 0);
    board.run_ms(1);
    board.write(0x4000'AC00 + 0x200, 0x123u << 18);
    board.write(0x4000'AC00 + 0x204, 0);
  };
  const auto copies = [](const std::string& part) {
    return [part](TestBoard& board) {
      dma_probe(board, part).front().start(board);
    };
  };
  const auto none = [](TestBoard&) {};
  const auto two_bytes = [](TestBoard& board) {
    board.write("usart2.TDR", 1);
    board.write("usart2.TDR", 2);
  };
  return {
      {"nucleo_g071rb", "usart2", usart_v2, store("usart2.TDR", 1), "usart2.ISR", 1u << 6, 0},
      {"nucleo_g071rb", "usart2", usart_v2, two_bytes, "usart2.ISR", 1u << 7, 0},
      {"nucleo_g071rb", "usart2", usart_v2, [](TestBoard& board) { board.receive("usart2", {1, 2}); }, "usart2.ISR", 1u << 3, 0, true},
      {"stm32f4_disco", "usart2", usart, store("usart2.DR", 1), "usart2.SR", 1u << 6, 0},
      {"stm32f4_disco", "usart2", usart, [](TestBoard& board) { board.receive("usart2", {1, 2}); }, "usart2.SR", 1u << 3, 0, true},
      {"stm32f4_disco", "spi1", spi, store("spi1.DR", 1), "spi1.SR", 1u << 7, 1u << 7},
      {"nucleo_l476rg", "spi1", spi, store("spi1.DR", 1, 1), "spi1.SR", 1u << 7, 1u << 7},
      {"stm32f4_disco", "i2c1", i2c, [](TestBoard& board) { board.set("i2c1.CR1", 1u << 8); }, "i2c1.SR1", 1, 0},
      {"nucleo_l476rg", "i2c1", i2c_v2, store("i2c1.CR2", 0x50 << 1 | 1u << 16 | 1u << 13), "i2c1.ISR", 1u << 1 | 1u << 4 | 1u << 5, 0},
      {"stm32f4_disco", "can1", can, store("can1.TI0R", 0x123u << 21 | 1), "can1.TSR", 1, 0},
      {"nucleo_g474re", "fdcan1", fdcan, store("fdcan1.TXBAR", 1), "fdcan1.TXBTO", 1, 0},
      {"stm32f4_disco", "adc1", adc, [](TestBoard& board) { board.set("adc1.CR2", 1u << 30); }, "adc1.SR", 2, 0},
      {"nucleo_l476rg", "adc1", adc_v3, [](TestBoard& board) { board.set("adc1.CR", 1u << 2); }, "adc1.ISR", 4, 0, false, true},
      {"nucleo_l476rg", "adc1", calibrates, [](TestBoard& board) { board.set("adc1.CR", 1u << 31); }, "adc1.CR", 1u << 31, 1u << 31},
      {"nucleo_f767zi", "usart2", usart_v2, store("usart2.TDR", 1), "usart2.ISR", 1u << 6, 0, false, false, "rcc.DCKCFGR2", 0, 3u << 2},
      {"nucleo_f767zi", "adc1", adc, [](TestBoard& board) { board.set("adc1.CR2", 1u << 30); }, "adc1.SR", 2, 0},
      {"nucleo_h743zi", "usart2", [usart_v2](TestBoard& board) { start_oscillators(board); usart_v2(board); }, store("usart2.TDR", 1), "usart2.ISR", 1u << 6, 0,
       false, false, "rcc.D2CCIP2R", 0, 5},
      {"nucleo_h743zi", "spi1", h7_spi, [](TestBoard& board) { board.set("spi1.CR1", 1u << 9); }, "spi1.SR", 1u << 3, 0, false, false, "rcc.D2CCIP1R", 4u << 12, 3u << 12},
      {"nucleo_h743zi", "adc1", h7_adc, [](TestBoard& board) { board.set("adc1.CR", 1u << 2); }, "adc1.ISR", 4, 0, false, true, "rcc.D3CCIPR", 2u << 16, 3u << 16},
      {"nucleo_h743zi", "adc1", h7_calibrates, [](TestBoard& board) { board.set("adc1.CR", 1u << 31); }, "adc1.CR", 1u << 31, 1u << 31, false, false, "rcc.D3CCIPR",
       2u << 16, 3u << 16},
      {"nucleo_h743zi", "fdcan1", h7_can, store("fdcan1.TXBAR", 1), "fdcan1.TXBTO", 1, 0, false, false, "rcc.D2CCIP1R", 0, 3u << 28},
      {"stm32f4_disco", "dma2", none, copies("dma2"), "dma2.LISR", 1u << 11, 0},
      {"nucleo_l476rg", "dma1", none, copies("dma1"), "dma1.ISR", 1u << 1, 0},
      {"nucleo_h743zi", "dma1", none, copies("dma1"), "dma1.LISR", 1u << 11, 0},
      {"nucleo_h743zi", "bdma1", none, copies("bdma1"), "bdma1.ISR", 1u << 1, 0},
      {"nucleo_h743zi", "mdma", none, copies("mdma"), "mdma.C3ISR", 1u << 1, 0},
  };
}

}  // namespace

TEST_CASE("stm32 clocks: what a part is at stands still without its clock, and is over later by the pause") {
  for (const Work& work : works()) {
    INFO(work.board, ": ", work.part, " by ", work.status);
    const auto is_busy = [&](TestBoard& board) { return (board.peek(work.status) & work.mask) == work.busy; };
    TestBoard board(work.board);
    board.clock({work.part});
    work.prepare(board);
    const std::vector<uint8_t> before = board.system().save();
    work.begin(board);
    CHECK(is_busy(board));
    board.run_ms(3);
    CHECK_FALSE(is_busy(board));
    if (work.from_outside) continue;

    board.system().restore(before);
    work.begin(board);
    board.run_us(2);
    board.stop_clock(work.part);
    board.run_ms(100);
    CHECK(is_busy(board));
    board.clock({work.part});
    CHECK(is_busy(board));
    board.run_ms(3);
    CHECK_FALSE(is_busy(board));
  }
}

// Whenever the clock stops, the rest of the time is the same; and so it is on another machine that
// goes on from a snapshot of the pause.
TEST_CASE("stm32 clocks: a pause at any time makes what a part is at later by the pause, and no more") {
  constexpr Time kPause = 77'777;
  for (const Work& work : works()) {
    if (work.from_outside) continue;
    INFO(work.board, ": ", work.part, " by ", work.status);
    const auto make = [&] {
      auto board = std::make_unique<TestBoard>(work.board);
      board->clock({work.part});
      work.prepare(*board);
      return board;
    };
    const auto is_busy = [&](TestBoard& board) { return (board.peek(work.status) & work.mask) == work.busy; };
    const auto end = [&](TestBoard& board, Time step) {
      const Time limit = board.now() + 10'000'000;
      while (is_busy(board) && !board.system().stopped() && board.now() < limit) board.run_ns(step);
      return board.now();
    };
    const auto alone = make();
    const std::vector<uint8_t> before = alone->system().save();
    const Time start = alone->now();
    work.begin(*alone);
    const Time all = end(*alone, 50) - start;
    REQUIRE(all > 5'000);
    const Time step = std::max<Time>(all / 200, 50);
    for (const bool kernel : {false, true}) {
      if (kernel && work.choice.empty()) continue;
      for (const Time off_at : {Time{0}, Time{100}, all / 7, all / 3, all / 2, all * 3 / 4, all - 2'000, all - 1'000}) {
        CAPTURE(kernel);
        CAPTURE(all);
        CAPTURE(off_at);
        auto board = make();
        board->system().restore(before);
        work.begin(*board);
        board->run_ns(off_at);
        const Time off = board->now();
        if (kernel) board->write(work.choice, work.stands); else board->stop_clock(work.part);
        board->run_ns(kPause / 2);
        const auto other = another(work.board, *board);
        other->run_ns(kPause - kPause / 2);
        CHECK(is_busy(*other));
        if (kernel) other->write(work.choice, work.runs); else other->clock({work.part});
        // Each access to a register takes a cycle of the core, of 250 ns at most.
        const Time tolerance = 3 * step + 1'000;
        const Time expected = all + (other->now() - off) + (work.starts_over ? off - start : 0);
        const Time took = end(*other, step) - start;
        CHECK(took + tolerance >= expected);
        CHECK(took <= expected + tolerance);
        CHECK_FALSE(other->system().stopped());
      }
    }
  }
}

// What takes longer than there is time left isn't over at once: a sum of times that wrapped was.
TEST_CASE("stm32 clocks: what begins just before the end of time doesn't end at once") {
  for (const Work& work : works()) {
    INFO(work.board, ": ", work.part, " by ", work.status);
    TestBoard board(work.board);
    board.clock({work.part});
    work.prepare(board);
    board.system().run(kNever - 5'000);
    REQUIRE(board.now() < kNever - 2'000);
    work.begin(board);
    board.system().run(kNever - 1'000);
    CHECK((board.peek(work.status) & work.mask) == work.busy);
  }
}

TEST_CASE("stm32 clocks: a slave on SPI takes no data without its clock, and its master reads 1s") {
  for (const char* name : {"stm32f4_disco", "nucleo_l476rg"}) {
    CAPTURE(name);
    TestBoard board(name);
    board.clock({"spi1"});
    if (board.has("exti.IMR1")) board.write("spi1.CR2", 0x1700);  // FRXTH: RXNE from a byte on
    board.write("spi1.CR1", 1u << 6);
    board.write("spi1.DR", 0xA5, 1);
    board.stop_clock("spi1");
    board.receive("spi1", {0, 7, COSTAR_SPI_SELECT, 0, 1, 0, 1, 0x55});
    board.run_ms(1);
    REQUIRE(board.sent("spi1").size() == 1);
    CHECK(board.sent("spi1")[0].frame == Frame{0, 7, COSTAR_SPI_OK, 0xFF});
    CHECK(board.warnings("SPI is off or has no clock") == 1);
    board.clock({"spi1"});
    CHECK((board.read("spi1.SR") & 1) == 0);  // RXNE
    board.receive("spi1", {0, 8, COSTAR_SPI_SELECT, 0, 1, 0, 1, 0x55});
    board.run_ms(1);
    REQUIRE(board.sent("spi1").size() == 2);
    CHECK(board.sent("spi1")[1].frame == Frame{0, 8, COSTAR_SPI_OK, 0xA5});
    CHECK((board.read("spi1.SR") & 1) == 1);

    // The clock stops in the second byte of three, of 8 us each.
    CHECK(board.read("spi1.DR", 1) == 0x55);
    board.write("spi1.DR", 0xC3, 1);
    board.receive("spi1", {0, 9, COSTAR_SPI_SELECT, 0, 3, 0, 3, 1, 2, 3});
    board.run_us(12);
    board.stop_clock("spi1");
    board.run_ms(1);
    REQUIRE(board.sent("spi1").size() == 3);
    // The second began with the clock, and with nothing to send.
    CHECK(board.sent("spi1")[2].frame == Frame{0, 9, COSTAR_SPI_OK, 0xC3, 0, 0xFF});
    board.clock({"spi1"});
    CHECK(board.read("spi1.DR", 1) == 1);
    CHECK((board.read("spi1.SR") & 1) == 0);
  }
}

// RM0433, 50.4.1: "the SPI slave is able to receive and send data even when the spi_pclk and spi_ker_ck
// clock signals are inactive", and 50.6: its interrupt waits for spi_pclk.
TEST_CASE("stm32h7 clocks: a slave on SPI needs none of the chip's clocks, but for its interrupt") {
  for (const bool kernel_only : {true, false}) {
    CAPTURE(kernel_only);
    TestBoard board("nucleo_h743zi");
    board.clock({"spi1"});
    board.write("rcc.D2CCIP1R", 4u << 12);
    board.write("spi1.CFG1", 7);
    board.write("spi1.CFG2", 0);
    board.write("spi1.IER", 1);  // RXP
    board.write("spi1.CR1", 1);
    board.write("spi1.TXDR", 0xA5, 1);
    if (kernel_only) board.write("rcc.D2CCIP1R", 3u << 12); else board.stop_clock("spi1");
    board.receive("spi1", {0, 7, COSTAR_SPI_SELECT, 0, 1, 0, 1, 0x55});
    board.run_ms(1);
    REQUIRE(board.sent("spi1").size() == 1);
    CHECK(board.sent("spi1")[0].frame == Frame{0, 7, COSTAR_SPI_OK, 0xA5});
    CHECK(board.irq(35) == kernel_only);
    board.clock({"spi1"});
    CHECK(board.irq(35));
    CHECK(board.read("spi1.RXDR", 1) == 0x55);
    CHECK(board.warnings() == 0);
  }
}

TEST_CASE("stm32 clocks: a request that ends while MDMA has no clock is lost, and one that stays is served after it") {
  for (const bool stays : {false, true}) {
    CAPTURE(stays);
    TestBoard board("nucleo_h743zi");
    board.clock({"mdma", "dma1"});
    // MDMA's channel 0 copies a word for each end of DMA1's stream 0 (request 0).
    board.write(0x2400'0000, 0x1234'5678);
    board.write("mdma.C0SAR", 0x2400'0000);
    board.write("mdma.C0DAR", 0x2400'0100);
    board.write("mdma.C0BNDTR", 4);
    board.write("mdma.C0TBR", 0);
    board.write("mdma.C0TCR", 2u << 4 | 2u << 6 | 3u << 18);
    board.write("mdma.C0CR", 1);
    board.stop_clock("mdma");
    board.write("dma1.S0PAR", 0x2400'0000);
    board.write("dma1.S0M0AR", 0x2400'0200);
    board.write("dma1.S0NDTR", 4);
    board.write("dma1.S0CR", 2u << 6 | 1u << 4 | 1);
    board.wait("dma1.LISR", 1u << 5, 1u << 5);
    if (!stays) board.write("dma1.LIFCR", 1u << 5);
    board.run_us(10);
    board.clock({"mdma"});
    board.run_us(10);
    CHECK(board.read(0x2400'0100) == (stays ? 0x1234'5678 : 0));
    CHECK_FALSE(board.system().stopped());
  }
}

TEST_CASE("stm32h7 clocks: MDMA moves nothing while its clock is off, and then after the rest of the buffer's time") {
  TestBoard board("nucleo_h743zi");
  board.clock({"mdma"});
  board.write(0x2400'0000, 0x1234'5678);
  board.write("mdma.C0SAR", 0x2400'0000);
  board.write("mdma.C0DAR", 0x2400'0400);
  board.write("mdma.C0BNDTR", 128);
  board.write("mdma.C0TCR", 2 | 2u << 2 | 127u << 18 | 1u << 28 | 1u << 30);  // bytes, 128 for one request
  board.write("mdma.C0CR", 1);
  const auto copied = [&] { return board.read(0x2400'0400) == 0x1234'5678; };
  board.write("mdma.C0CR", 1 | 1u << 16);
  const Time start = board.now();
  while (!copied()) board.run_ns(10);
  const Time all = board.now() - start;
  REQUIRE(all > 300);

  board.write(0x2400'0400, 0);
  board.write("mdma.C0IFCR", 0x1F);
  board.write("mdma.C0BNDTR", 128);
  board.write("mdma.C0SAR", 0x2400'0000);
  board.write("mdma.C0DAR", 0x2400'0400);
  board.write("mdma.C0CR", 1);
  board.write("mdma.C0CR", 1 | 1u << 16);
  board.run_ns(all / 2);
  board.stop_clock("mdma");
  board.run_ms(1);
  CHECK_FALSE(copied());
  board.clock({"mdma"});
  CHECK_FALSE(copied());
  board.run_ns(all * 3 / 4);
  CHECK(copied());
}

// CFG2.MSSI: 15 clocks of 4 us from NSS to the first data frame.  The data comes late, and part of
// the pause is over before the clock stops.
TEST_CASE("stm32h7 clocks: the pause after NSS stands still without a clock, also before there is data") {
  for (const bool kernel : {true, false}) {
    CAPTURE(kernel);
    TestBoard board("nucleo_h743zi");
    board.clock({"spi1"});
    board.write("rcc.D2CCIP1R", 4u << 12);  // the HSI, 64 MHz
    board.write("spi1.CFG1", 7u << 28 | 7);
    board.write("spi1.CFG2", 1u << 29 | 1u << 22 | 15);  // SSOE, master
    board.write("spi1.CR2", 1);                          // one data frame
    board.write("spi1.CR1", 1);
    board.set("spi1.CR1", 1u << 9);
    board.run_us(20);
    if (kernel) board.write("rcc.D2CCIP1R", 3u << 12); else board.stop_clock("spi1");
    board.run_ms(1);
    if (kernel) board.write("rcc.D2CCIP1R", 4u << 12); else board.clock({"spi1"});
    board.write("spi1.TXDR", 0x5A, 1);
    const Time rest = board.wait("spi1.SR", 1u << 3, 1u << 3, 1000, 100);  // EOT
    CHECK(static_cast<double>(rest) == doctest::Approx(60'000 - 20'000 + 32'000).epsilon(0.02));
  }
}

TEST_CASE("stm32h7 clocks: a transfer on SPI begins with whichever of its two clocks comes last") {
  for (const bool kernel_last : {true, false}) {
    CAPTURE(kernel_last);
    TestBoard board("nucleo_h743zi");
    board.clock({"spi1"});
    board.write("rcc.D2CCIP1R", 3u << 12);  // no clock
    board.write("spi1.CFG1", 7);
    board.write("spi1.CFG2", 1u << 26 | 1u << 22);
    board.write("spi1.CR2", 1);
    board.write("spi1.CR1", 1u << 12);  // SSI
    board.write("spi1.CR1", 1u << 12 | 1);
    board.write("spi1.TXDR", 0x5A, 1);
    board.set("spi1.CR1", 1u << 9);
    board.stop_clock("spi1");
    if (!kernel_last) board.write("rcc.D2CCIP1R", 4u << 12);
    board.run_us(100);
    board.clock({"spi1"});
    if (kernel_last) board.write("rcc.D2CCIP1R", 4u << 12);
    board.wait("spi1.SR", 1u << 3, 1u << 3, 10);  // EOT
  }
}

// RM0090, 22.4: 0x7F - T[6:0] counts of 4096 * 2^WDGTB clocks each.
TEST_CASE("stm32 clocks: the window watchdog doesn't lose what is over of a count when its clock changes") {
  struct Case {
    const char* board;
    unsigned irq;
    uint32_t config;       // the longest count, EWI
    Time count_us;         // with the clock after a reset
    const char* divider;   // of its bus
    uint32_t half;         // the clock
  };
  for (const Case& c : {Case{"stm32f4_disco", 0, 0x7F | 3u << 7 | 1u << 9, 2048, "rcc.CFGR", 4u << 10},
                        Case{"nucleo_h743zi", 0, 0x7F | 7u << 11 | 1u << 9, 8192, "rcc.D1CFGR", 4u << 4}}) {
    CAPTURE(c.board);
    TestBoard first(c.board);
    first.clock({"wwdg"});
    first.write("wwdg.CFR", c.config);
    first.write("wwdg.CR", 0x80 | 0x42);
    // Halfway through each count of two, the clock is halved, and later as fast again.
    first.run_us(c.count_us / 2);
    first.write(c.divider, c.half);
    const auto second = another(c.board, first);
    TestBoard& board = *second;
    const unsigned resets = board.core().resets;
    board.run_us(c.count_us);
    CHECK(board.read("wwdg.CR") == (0x80 | 0x41));
    board.run_us(c.count_us);
    board.write(c.divider, 0);
    CHECK(board.read("wwdg.CR") == (0x80 | 0x41));
    CHECK_FALSE(board.irq(c.irq));
    board.run_us(c.count_us / 2 - 20);
    CHECK_FALSE(board.irq(c.irq));
    board.run_us(40);
    CHECK(board.irq(c.irq));
    // Without a clock it stands still, and with one it resets the chip.
    board.stop_clock("wwdg");
    board.run_ms(100);
    CHECK(board.core().resets == resets);
    board.clock({"wwdg"});
    CHECK(board.read("wwdg.CR") == (0x80 | 0x40));
    board.run_us(c.count_us - 60);
    CHECK(board.core().resets == resets);
    board.run_us(80);
    CHECK(board.core().resets == resets + 1);
  }
}

TEST_CASE("stm32h7 clocks: FDCAN's timestamps stand still without its clock, and go on from there") {
  TestBoard first("nucleo_h743zi");
  start_oscillators(first);
  first.clock({"fdcan1"});
  first.write("fdcan1.CCCR", 1);
  first.write("fdcan1.CCCR", 3);
  first.write("fdcan1.NBTP", 3u << 25 | 12u << 8 | 1);  // 2 us a bit
  first.write("fdcan1.TSCC", 1);
  first.write("fdcan1.IE", 1u << 16);  // TSW
  first.write("fdcan1.ILE", 1);
  first.write("fdcan1.CCCR", 0);
  first.write("fdcan1.TSCV", 0);
  first.run_us(2'001);
  CHECK(first.read("fdcan1.TSCV") == 1000);
  first.write("rcc.D2CCIP1R", 3u << 28);
  first.run_ms(5);
  const auto second = another("nucleo_h743zi", first);
  TestBoard& board = *second;
  const auto stamp = [&] { return board.read("fdcan1.TSCV"); };
  CHECK(stamp() == 1000);
  board.stop_clock("fdcan1");
  board.run_ms(5);
  board.clock({"fdcan1"});
  CHECK(stamp() == 1000);
  board.write("rcc.D2CCIP1R", 0);
  board.run_us(2'000);
  CHECK(stamp() == 2000);
  // To the wrap, 65536 bits after the start; the interrupt comes with it.
  board.run_us(2 * (65'536 - 2'000) - 10);
  CHECK_FALSE(board.irq(19));
  board.run_us(20);
  CHECK(board.irq(19));
  CHECK(stamp() < 10);
}

// The mode tables' entry for these: every mode is sleep.
TEST_CASE("stm32 clocks: an F4, F7 or H7 only sleeps in every mode, and warns of standby") {
  for (const auto& [name, reg, standby] : {std::tuple{"stm32f4_disco", "pwr.CR", 2u}, {"nucleo_f767zi", "pwr.CR1", 2u}, {"nucleo_h743zi", "pwr.CPUCR", 7u}}) {
    CAPTURE(name);
    TestBoard board(name);
    board.clock({"pwr", "tim2"});
    board.write("tim2.CR1", 1);
    board.write(reg, 0);
    CHECK(board.warnings() == 0);
    board.write(reg, standby);
    CHECK(board.warnings("the chip will only sleep") == 1);
    board.sleep_deeply();
    const uint32_t count = board.read("tim2.CNT");
    board.run_ms(1);
    CHECK(board.read("tim2.CNT") > count + 1'000);
  }
  TestBoard board("nucleo_l476rg");
  board.clock({"pwr"});
  board.write("pwr.CR1", 3);
  CHECK(board.warnings() == 0);
}

// A message without data only says that chip select moved, or asks for nothing.  Both come
// after the master's last data frame, so that one is over.
TEST_CASE("stm32 clocks: a slave on SPI acknowledges a request without data at once, on or off") {
  for (const char* name : {"stm32f4_disco", "nucleo_l476rg", "nucleo_g071rb", "nucleo_g474re", "nucleo_f103rb"}) {
    for (const uint8_t flags : {uint8_t{COSTAR_SPI_DESELECT}, uint8_t{COSTAR_SPI_SELECT}, uint8_t{0}}) {
      CAPTURE(name);
      CAPTURE(flags);
      TestBoard board(name);
      const Frame nothing{0, 6, flags, 0, 0, 0, 0}, answer{0, 6, COSTAR_SPI_OK};
      board.receive("spi1", nothing);  // while it is off
      board.clock({"spi1"});
      if (board.has("exti.IMR1")) board.write("spi1.CR2", 0x1700);
      board.write("spi1.CR1", 1u << 6);
      board.receive("spi1", nothing);
      board.write("spi1.DR", 0xA5, 1);
      board.receive("spi1", {0, 7, COSTAR_SPI_SELECT, 0, 1, 0, 1, 0x55});
      board.run_us(2);
      CHECK((board.read("spi1.SR") & 1) == 0);
      const Time at = board.now();
      board.receive("spi1", nothing);
      REQUIRE(board.sent("spi1").size() == 4);
      CHECK(board.sent("spi1")[0].frame == answer);
      CHECK(board.sent("spi1")[1].frame == answer);
      CHECK(board.sent("spi1")[2].frame == Frame{0, 7, COSTAR_SPI_OK, 0xA5});
      CHECK(board.sent("spi1")[3].frame == answer);
      CHECK(board.sent("spi1")[3].at == at);
      CHECK(board.read("spi1.DR", 1) == 0x55);
      board.run_us(20);  // and it comes once
      CHECK((board.read("spi1.SR") & 1) == 0);
      CHECK(board.warnings() == 0);
    }
  }
}

// ── What firmware switches off meanwhile ──────────────────────────────

namespace {

// A part whose bus goes on while the clock that it works with stands still, and what firmware
// ends in that time.
struct Cancelled {
  std::string what, board, part;
  std::function<void(TestBoard&)> prepare, begin, pause, cancel, resume;
  std::string status;
  uint32_t over;    // the bits that say that it ended on its own
  uint32_t active;  // those that say that it goes on, and that this ends; or 0
};

std::vector<Cancelled> cancelled() {
  using Step = std::function<void(TestBoard&)>;
  const auto store = [](const std::string& reg, uint32_t value, unsigned width = 4) -> Step {
    return [=](TestBoard& board) { board.write(reg, value, width); };
  };
  const auto both = [](const Step& first, const Step& second) -> Step {
    return [=](TestBoard& board) { first(board), second(board); };
  };
  const auto choose = [](const std::string& reg, unsigned shift, uint32_t clock) -> Step {
    return [=](TestBoard& board) { board.write(reg, (board.read(reg) & ~(3u << shift)) | clock << shift); };
  };
  // With a time-out 100 bits after a byte.
  const auto serial = [](const std::string& part, uint32_t divider) -> Step {
    return [=](TestBoard& board) {
      board.write(part + ".BRR", divider);
      if (board.has(part + ".RTOR")) board.write(part + ".RTOR", 100), board.write(part + ".CR2", 1u << 23);
      board.write(part + ".CR1", 1u << 3 | 1u << 2 | 1);
      board.write(part + ".ICR", ~0u);
    };
  };
  const auto byte_to = [](const std::string& part) -> Step { return [=](TestBoard& board) { board.receive(part, {'!'}); }; };
  const auto off_and_on = [](const std::string& reg) -> Step {
    return [=](TestBoard& board) { board.clear(reg, 1), board.set(reg, 1); };
  };
  const auto i2c = [](TestBoard& board) {
    board.answer("i2c1", [](const Frame& asked) { return std::vector<Frame>{{asked[0], asked[1], asked[2], COSTAR_I2C_ACK}}; });
    board.write("i2c1.TIMINGR", 3u << 28 | 0x0F << 8 | 0x13);
    board.write("i2c1.CR1", 1);
  };
  const auto fdcan = [](TestBoard& board) {
    can_probe(board, "fdcan1").start(board);
    board.write(0x4000'A400 + 0x278, 0x123u << 18);
    board.write(0x4000'A400 + 0x27C, 0);
  };
  const auto flash = [](TestBoard& board) {
    board.write("quadspi.DCR", 23u << 16);
    board.write("quadspi.CR", 255u << 24 | 1);
    board.write("quadspi.DLR", 2);
  };
  const Step pll_on = [](TestBoard& board) { board.set("rcc.CR", 1u << 24), board.wait("rcc.CR", 1u << 25, 1u << 25); };
  const Step pll_off = [](TestBoard& board) { board.clear("rcc.CR", 1u << 24); };
  const auto card = [](const std::string& part) -> Step {
    return [=](TestBoard& board) {
      board.write(part + ".POWER", 3);
      board.write(part + ".CLKCR", 1u << 8);
      board.write(part + ".DTIMER", 2000);
      board.write(part + ".DLEN", 512);
    };
  };
  const auto h7_spi = [](TestBoard& board) {
    board.write("rcc.D2CCIP1R", 4u << 12);
    board.write("spi1.CFG1", 7u << 28 | 7);
    board.write("spi1.CFG2", 1u << 26 | 1u << 22);
    board.write("spi1.CR2", 1);
    board.write("spi1.CR1", 1u << 12 | 1);
    board.write("spi1.TXDR", 0x5A, 1);
  };
  const auto h7_adc = [](TestBoard& board) {
    start_oscillators(board);
    board.write("rcc.D3CCIPR", 2u << 16);
    board.write("adc1.CR", 1u << 28);
    board.run_us(20);
    board.set("adc1.CR", 1);
    board.wait("adc1.ISR", 1, 1);
    board.write("adc1.SMPR1", 7);
  };
  const auto set = [](const std::string& reg, uint32_t bits) -> Step { return [=](TestBoard& board) { board.set(reg, bits); }; };
  const uint32_t kRead = 1u << 26 | 1u << 24 | 1u << 8 | 0x9F;
  return {
      {"SPE", "nucleo_h743zi", "spi1", h7_spi, set("spi1.CR1", 1u << 9), store("rcc.D2CCIP1R", 3u << 12), off_and_on("spi1.CR1"),
       store("rcc.D2CCIP1R", 4u << 12), "spi1.SR", 1u << 3, 0},
      {"ADSTP", "nucleo_h743zi", "adc1", h7_adc, set("adc1.CR", 1u << 2), store("rcc.D3CCIPR", 3u << 16), set("adc1.CR", 1u << 4),
       store("rcc.D3CCIPR", 2u << 16), "adc1.ISR", 1u << 2, 0},
      {"RTOEN", "nucleo_g071rb", "usart2", serial("usart2", 139), byte_to("usart2"), choose("rcc.CCIPR", 2, 3), store("usart2.CR2", 0),
       choose("rcc.CCIPR", 2, 0), "usart2.ISR", 1u << 11, 0},
      {"UE", "nucleo_g071rb", "usart2", serial("usart2", 139), byte_to("usart2"), choose("rcc.CCIPR", 2, 3), off_and_on("usart2.CR1"),
       choose("rcc.CCIPR", 2, 0), "usart2.ISR", 1u << 11 | 1u << 4, 1u << 16},
      {"UE", "nucleo_l476rg", "lpuart1", serial("lpuart1", 0x2000), byte_to("lpuart1"), choose("rcc.CCIPR", 10, 3), off_and_on("lpuart1.CR1"),
       choose("rcc.CCIPR", 10, 0), "lpuart1.ISR", 1u << 4, 1u << 16},
      {"PE", "nucleo_l476rg", "i2c1", i2c, store("i2c1.CR2", 0x50 << 1 | 1u << 16 | 1u << 13), choose("rcc.CCIPR", 12, 2),
       off_and_on("i2c1.CR1"), choose("rcc.CCIPR", 12, 0), "i2c1.ISR", 1u << 1, 1u << 15},
      {"INIT", "nucleo_g474re", "fdcan1", fdcan, store("fdcan1.TXBAR", 1), choose("rcc.CCIPR", 24, 3),
       both(both(store("fdcan1.CCCR", 1), store("fdcan1.CCCR", 3)), store("fdcan1.CCCR", 0)), choose("rcc.CCIPR", 24, 2), "fdcan1.TXBTO", 1, 0},
      {"DTEN", "stm32f4_disco", "sdio", both(pll_on, card("sdio")), store("sdio.DCTRL", 9u << 4 | 3), pll_off, store("sdio.DCTRL", 0), pll_on,
       "sdio.STA", 1u << 3, 1u << 13},
      {"DTEN", "nucleo_l476rg", "sdmmc1", both(choose("rcc.CCIPR", 26, 3), card("sdmmc1")), store("sdmmc1.DCTRL", 9u << 4 | 3),
       choose("rcc.CCIPR", 26, 0), store("sdmmc1.DCTRL", 0), choose("rcc.CCIPR", 26, 3), "sdmmc1.STA", 1u << 3, 1u << 13},
      {"ABORT", "nucleo_g474re", "quadspi", flash, store("quadspi.CCR", kRead), choose("rcc.CCIPR2", 20, 3),
       both(store("quadspi.CR", 255u << 24 | 3), store("quadspi.FCR", 2)), choose("rcc.CCIPR2", 20, 0), "quadspi.SR", 2, 1u << 5},
      {"EN", "nucleo_g474re", "quadspi", flash, store("quadspi.CCR", kRead), choose("rcc.CCIPR2", 20, 3), off_and_on("quadspi.CR"),
       choose("rcc.CCIPR2", 20, 0), "quadspi.SR", 2, 1u << 5},
      {"ENABLE", "nucleo_l476rg", "lptim1", store("lptim1.CR", 1), store("lptim1.ARR", 100), choose("rcc.CCIPR", 18, 3), off_and_on("lptim1.CR"),
       choose("rcc.CCIPR", 18, 0), "lptim1.ISR", 1u << 4, 0},
  };
}

}  // namespace

TEST_CASE("stm32 clocks: what firmware ends while a part's own clock is off doesn't come back with it") {
  for (const Cancelled& one : cancelled()) {
    INFO(one.board, ": ", one.part, ", ", one.what);
    TestBoard board(one.board);
    board.clock({one.part});
    one.prepare(board);
    one.begin(board);
    CHECK((board.peek(one.status) & one.over) == 0);
    const std::vector<uint8_t> begun = board.system().save();
    board.run_ms(50);
    CHECK((board.peek(one.status) & one.over) == one.over);

    for (const bool ends : {false, true}) {
      CAPTURE(ends);
      board.system().restore(begun);
      one.pause(board);
      board.run_ms(50);
      CHECK((board.peek(one.status) & (one.over | one.active)) == one.active);
      CHECK((board.read(one.status) & (one.over | one.active)) == one.active);
      if (ends) one.cancel(board);
      board.system().restore(board.system().save());
      if (ends) CHECK((board.peek(one.status) & one.active) == 0);
      board.run_ms(1);
      one.resume(board);
      CHECK((board.peek(one.status) & one.over) == 0);
      board.run_ms(50);
      CHECK((board.peek(one.status) & one.over) == (ends ? 0 : one.over));
    }
  }
}

TEST_CASE("stm32 sdio: a command that stands still is still active, and another one isn't taken") {
  TestBoard board("nucleo_l476rg");
  board.clock({"sdmmc1"});
  board.write("rcc.CCIPR", 3u << 26);
  board.write("sdmmc1.POWER", 3);
  board.write("sdmmc1.CLKCR", 1u << 8);
  board.write("sdmmc1.CMD", 1u << 10);
  board.write("rcc.CCIPR", 0);
  board.run_ms(10);
  CHECK((board.read("sdmmc1.STA") & (1u << 11 | 1u << 7)) == 1u << 11);
  board.write("rcc.CCIPR", 3u << 26);
  CHECK((board.read("sdmmc1.STA") & (1u << 11 | 1u << 7)) == 1u << 11);
  board.write("sdmmc1.CMD", 1 | 1u << 10);
  CHECK(board.warnings("another one is running") == 1);
  board.run_ms(10);
  CHECK((board.read("sdmmc1.STA") & (1u << 11 | 1u << 7)) == 1u << 7);
}

// ── The order at a change of clocks ───────────────────────────────────

namespace {

void set_up_receive_dma(TestBoard& board, uint32_t items) {  // of the L476's LPUART1: DMA2's channel 7, request 4
  board.clock({"dma2", "lpuart1", "pwr"});
  start_oscillators(board);
  board.set("rcc.CFGR", 1u << 15);  // STOPWUCK: the HSI is on after stop mode, too
  board.write("rcc.CCIPR", 2u << 10);
  board.write("dma2.CSELR", 4u << 24);
  board.write("dma2.CPAR7", board.address("lpuart1.RDR"));
  board.write("dma2.CMAR7", 0x2000'0000);
  board.write("dma2.CNDTR7", items);
  board.write("dma2.CCR7", 1u << 7 | 1);
  board.write("lpuart1.BRR", 0x8AE4);  // 115200 of 16 MHz
}

}  // namespace

// RCC told the DMA controller its clock before the part whose data it was to move, on the bus after its.
TEST_CASE("stm32 clocks: after stop mode DMA moves a byte once the UART has its clock, and only that") {
  for (const uint32_t mode : {0u, 1u, 2u}) {
    for (const uint32_t wakes_by : {0u, 2u, 3u}) {
      CAPTURE(mode);
      CAPTURE(wakes_by);
      TestBoard board("nucleo_l476rg");
      set_up_receive_dma(board, 4);
      board.write("lpuart1.CR2", 0xA7u << 24 | 1u << 4);  // its address, of 7 bits
      board.write("lpuart1.CR3", 1u << 6 | wakes_by << 20 | 1u << 22);
      board.write("lpuart1.CR1", 1u << 2 | 1u << 1 | 1);
      board.write("exti.IMR1", ~0u);
      board.write("exti.IMR2", ~0u);
      board.write("pwr.CR1", mode);
      board.sleep_deeply();
      board.receive("lpuart1", {0xA7});
      board.run_us(200);
      board.sleep_deeply(false);
      board.run_us(10);
      CHECK(board.read("dma2.CNDTR7") == 3);
      CHECK(board.read(0x2000'0000) == 0xA7);
      CHECK((board.read("lpuart1.ISR") & 1u << 5) == 0);
      board.receive("lpuart1", {0x5C, 0x3B});
      board.run_ms(1);
      CHECK(board.read("dma2.CNDTR7") == 1);
      CHECK(board.read(0x2000'0000) == 0x003B'5CA7);
      CHECK(board.warnings() == 0);
    }
  }
}

// TIM2 and TIM3, each with the other's trigger as its own.
TEST_CASE("stm32 clocks: an input that changed in stop mode has a timer trigger another, whichever of them is the first") {
  for (const char* name : {"nucleo_g071rb", "nucleo_l476rg", "nucleo_f103rb"}) {
    for (const auto& [leader, follower, input] : {std::tuple{"tim2", "tim3", 1u}, std::tuple{"tim3", "tim2", 2u}}) {
      CAPTURE(name);
      CAPTURE(leader);
      TestBoard board(name);
      const std::string from = std::string(leader) + ".", to = std::string(follower) + ".";
      board.clock({leader, follower, "pwr"});
      board.write(from + "CCMR1", 1);
      board.write(from + "CR2", 1u << 4);  // TRGO: it starts, which TI1 makes it do
      board.write(from + "SMCR", 5u << 4 | 6);
      board.write(to + "SMCR", input << 4 | 6);  // starts by it
      board.sleep_deeply();
      board.input(leader, 16, 1);
      board.run_ms(1);
      CHECK((board.peek(to + "CR1") & 1) == 0);
      board.sleep_deeply(false);
      board.run_us(1);
      CHECK((board.read(from + "CR1") & 1) == 1);
      CHECK((board.read(to + "CR1") & 1) == 1);
    }
  }
}

// ── A start bit ───────────────────────────────────────────────────────

TEST_CASE("stm32 clocks: WUF comes with the start bit or the whole byte, as CR3.WUS says, and RXNE with the byte") {
  constexpr Time kByte = 86'806;  // at 115200
  const std::pair<std::string, std::string> parts[] = {{"nucleo_l476rg", "usart2"}, {"nucleo_l476rg", "lpuart1"},
                                                       {"nucleo_g071rb", "usart2"}, {"nucleo_g071rb", "lpuart1"}};
  constexpr uint32_t kWakeup = 1u << 20, kReceived = 1u << 5;
  for (const auto& [name, part] : parts) {
    for (const uint32_t wakes_by : {0u, 2u, 3u}) {
      for (const bool stops : {false, true}) {
        INFO(name, ": ", part, ", WUS ", std::to_string(wakes_by), stops ? ", in stop mode" : ", awake");
        TestBoard board(name);
        board.clock({part, "pwr"});
        start_oscillators(board);
        if (name == "nucleo_l476rg") board.set("rcc.CFGR", 1u << 15);  // STOPWUCK: the HSI is on after stop mode, too
        board.write("rcc.CCIPR", 2u << (part == "usart2" ? 2 : 10));
        board.write(part + ".BRR", part == "usart2" ? 139 : 0x8AE4);
        board.write(part + ".CR2", 0xA7u << 24 | 1u << 4);
        board.write(part + ".CR3", wakes_by << 20 | 1u << 22);
        board.write(part + ".CR1", 1u << 5 | 1u << 2 | 1u << 1 | 1);
        board.run_ms(1);
        REQUIRE_FALSE(interrupts(board));
        for (const char* mask : {"exti.IMR1", "exti.IMR2"}) {
          if (board.has(mask)) board.write(mask, ~0u);
        }
        if (stops) board.sleep_deeply();
        const Time before = board.now();
        const auto flags = [&] { return board.peek(part + ".ISR") & (kWakeup | kReceived); };
        board.receive(part, {0xA7, 0x11});
        board.run_ns(1);
        CHECK(flags() == (wakes_by == 2 ? kWakeup : 0));
        CHECK(interrupts(board) == (wakes_by == 2 && stops));  // WUF's is one of stop mode
        if (stops && wakes_by == 2) board.sleep_deeply(false);
        if (wakes_by == 2) board.write(part + ".ICR", kWakeup);
        CHECK(flags() == 0);
        CHECK((board.peek(part + ".ISR") & 1u << 16) != 0);  // BUSY
        board.run_until(before + kByte * 98 / 100);
        CHECK(flags() == 0);
        board.run_until(before + kByte * 102 / 100);
        if (stops && wakes_by != 2) board.sleep_deeply(false);
        // And the start bit of the byte that follows.
        CHECK(flags() == (kWakeup | kReceived));
        CHECK(board.read(part + ".RDR") == 0xA7);
        board.write(part + ".ICR", kWakeup);
        board.run_until(before + kByte * 198 / 100);
        CHECK(flags() == 0);
        board.run_until(before + kByte * 202 / 100);
        CHECK(flags() == (wakes_by == 3 ? kWakeup | kReceived : kReceived));
        CHECK(board.read(part + ".RDR") == 0x11);
        CHECK(board.warnings() == 0);
      }
    }
  }
}

TEST_CASE("stm32 clocks: WUF is set awake and without its interrupt too, and goes with UESM") {
  constexpr uint32_t kWakeup = 1u << 20, kWakes = 1u << 1;
  for (const std::string part : {"usart2", "lpuart1"}) {
    for (const uint32_t enabled : {0u, 1u << 22}) {
      CAPTURE(part);
      CAPTURE(enabled);
      TestBoard board("nucleo_l476rg");
      board.clock({part});
      board.write(part + ".BRR", part == "usart2" ? 35 : 0x22B9);  // 115200 of 4 MHz
      board.write(part + ".CR3", 2u << 20 | enabled);
      board.write(part + ".CR1", 1u << 2 | kWakes | 1);
      board.receive(part, {0xA7});
      board.run_us(5);
      CHECK((board.peek(part + ".ISR") & kWakeup) != 0);
      board.run_us(200);
      CHECK_FALSE(interrupts(board));
      board.clear(part + ".CR1", kWakes);
      CHECK((board.peek(part + ".ISR") & kWakeup) == 0);
    }
  }
}

TEST_CASE("stm32 clocks: a copy by DMA takes the rest of its interval after a pause") {
  for (const char* name : {"stm32f4_disco", "nucleo_l476rg", "nucleo_g071rb"}) {
    CAPTURE(name);
    TestBoard board(name);
    const bool old = board.has("dma2.S0CR");
    const std::string part = old ? "dma2" : "dma1", left = old ? "dma2.S0NDTR" : "dma1.CNDTR1", status = old ? "dma2.LISR" : "dma1.ISR";
    const uint32_t complete = old ? 1u << 5 : 1u << 1;
    board.clock({part});
    const auto begin = [&] {
      board.write(old ? "dma2.S0PAR" : "dma1.CPAR1", 0x2000'0000);
      board.write(old ? "dma2.S0M0AR" : "dma1.CMAR1", 0x2000'1000);
      board.write(left, 1000);
      if (old) board.write("dma2.S0CR", 2u << 6 | 1); else board.write("dma1.CCR1", 1u << 14 | 1);
    };
    const auto runs_on = [&] { return (board.peek(status) & complete) == 0; };
    begin();
    const Time start = board.now();
    while (runs_on()) board.run_ns(100);
    const Time whole = board.now() - start;
    board.write(old ? "dma2.LIFCR" : "dma1.IFCR", ~0u);
    if (!old) board.write("dma1.CCR1", 0);

    // Its clock is off again and again, for as long as it was on.
    begin();
    Time worked = 0;
    while (runs_on() && worked < 3 * whole) {
      const Time from = board.now();
      board.run_ns(700);
      worked += board.now() - from;
      if (!runs_on()) break;
      board.stop_clock(part);
      board.run_ns(700);
      CHECK(runs_on());
      board.clock({part});
    }
    CHECK(worked >= whole - 1'000);
    CHECK(worked <= whole + 1'000);
  }
}

TEST_CASE("stm32 clocks: a converter has no clock any more once a reset takes the choice of it away") {
  TestBoard board("nucleo_l476rg");
  board.clock({"adc1", "adc_common"});
  const auto start = [&board] {
    board.write("adc1.CR", 0);
    board.write("adc1.CR", 1u << 28);
    board.run_us(20);
    board.set("adc1.CR", 1);
    board.run_us(20);
    board.set("adc1.CR", 1u << 2);
    board.run_ms(1);
    return (board.read("adc1.ISR") & 1u << 2) != 0;  // EOC
  };
  board.write("adc_common.CCR", 1u << 16);  // CKMODE: the bus's clock
  CHECK(start());
  board.write("rcc.AHB2RSTR", 1u << 13);
  board.write("rcc.AHB2RSTR", 0);
  CHECK_FALSE(start());
  board.write("adc_common.CCR", 1u << 16);
  CHECK(start());
  CHECK_FALSE(board.system().stopped());
}
