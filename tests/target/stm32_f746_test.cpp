// The external memory and the graphics of the STM32F746G-DISCO.  Setups are those that ST's
// drivers for the board write.
#include <doctest/doctest.h>

#include <vector>

#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kSdram = 0xC000'0000, kSram = 0x2001'0000;
constexpr uint32_t kSdramSetup = 0x1954;  // CAS 2, SDCLK = HCLK / 2, 16 bits, 4 banks, 12 rows, 8 columns

struct Discovery : TestBoard {
  Discovery() : TestBoard("stm32f746g_disco") { clock({"fmc", "ltdc", "dma2d", "dcmi", "spdifrx"}); }

  void command(uint32_t mode, uint32_t refreshes = 1, uint32_t mode_register = 0) {
    write("fmc.SDCMR", mode | 1u << 4 | (refreshes - 1) << 5 | mode_register << 9);
    wait("fmc.SDSR", 1u << 5, 0);
  }
  void start_sdram(uint32_t setup = kSdramSetup, uint32_t mode_register = 0x220) {
    write("fmc.SDCR1", setup);
    write("fmc.SDTR1", 0x0111'6361);
    command(1);
    run_ms(1);
    command(2);
    command(3, 8);
    command(4, 1, mode_register);
    write("fmc.SDRTR", 100 << 1);
  }

  void put(uint32_t address, const std::vector<uint32_t>& values, unsigned width) {
    for (const uint32_t value : values) write(address, value, width), address += width;
  }
  std::vector<uint32_t> get(uint32_t address, size_t count, unsigned width) {
    std::vector<uint32_t> values;
    for (size_t i = 0; i < count; ++i) values.push_back(read(address + static_cast<uint32_t>(i) * width, width));
    return values;
  }
  // Start DMA2D in this mode; the flags at its end.
  uint32_t transfer(uint32_t mode) {
    write("dma2d.IFCR", 0x3F);
    write("dma2d.CR", mode << 16 | 1);
    wait("dma2d.CR", 1, 0);
    return read("dma2d.ISR");
  }
  // One line of foreground pixels, to ARGB8888.
  std::vector<uint32_t> converted(uint32_t control, uint32_t bytes, uint32_t pixels) {
    write(kSram, bytes);
    write("dma2d.FGMAR", kSram);
    write("dma2d.FGPFCCR", control);
    write("dma2d.OPFCCR", 0);
    write("dma2d.OMAR", kSram + 0x100);
    write("dma2d.NLR", pixels << 16 | 1);
    CHECK(transfer(1) == 2);
    return get(kSram + 0x100, pixels, 4);
  }

  // The panel's timings, at 9.6 MHz: 531 clocks for each of 288 lines.
  void start_pixel_clock() {
    set("rcc.CR", 1u << 16);
    wait("rcc.CR", 1u << 17, 1u << 17);
    write("rcc.PLLCFGR", 25 | 400u << 6 | 1u << 22 | 9u << 24);
    write("rcc.PLLSAICFGR", 192u << 6 | 5u << 28);
    write(address("rcc.PLLSAICFGR") + 4, 1u << 16);  // DCKCFGR1: a quarter of it
    set("rcc.CR", 1u << 28);
    wait("rcc.CR", 1u << 29, 1u << 29);
  }
  void start_display() {
    write("ltdc.SSCR", 40u << 16 | 9);
    write("ltdc.BPCR", 53u << 16 | 11);
    write("ltdc.AWCR", 533u << 16 | 283);
    write("ltdc.TWCR", 565u << 16 | 285);
    set("ltdc.GCR", 1);
  }
  static constexpr Time kLineNs = 566'000 / 96 * 10 + 8;  // 566 clocks: 58.96 us
  void show_layer(uint32_t buffer) {
    write("ltdc.L1CFBAR", buffer);
    write("ltdc.L1CFBLR", 1920u << 16 | 1923);
    write("ltdc.L1CFBLNR", 272);
    write("ltdc.L1CR", 1);
  }
};

}  // namespace

// ── SDRAM ─────────────────────────────────────────────────────────────

TEST_CASE("stm32 f746 sdram: it answers after the start-up sequence, and again after another") {
  Discovery board;
  board.start_sdram();
  board.write(kSdram, 0x1234'5678);
  board.write(kSdram + 0x7F'FFFE, 0xABCD, 2);
  CHECK(board.read(kSdram) == 0x1234'5678);
  CHECK(board.read(kSdram + 0x7F'FFFC) == 0xABCD'0000);
  uint32_t value = 0;
  CHECK_FALSE(board.system().bus().read(kSdram + 0x80'0000, 4, value));
  board.run_ms(100);
  CHECK(board.warnings() == 0);

  board.write("rcc.AHB3RSTR", 1);
  board.write("rcc.AHB3RSTR", 0);
  board.read(kSdram);
  CHECK(board.unsupported("clock was never enabled"));
}

TEST_CASE("stm32 f746 sdram: each missing step stops the machine at the first access, with its name") {
  struct Case { int commands; const char* text; };
  for (const auto& [commands, text] : {Case{0, "MODE = 1"}, Case{1, "MODE = 2"}, Case{2, "MODE = 3"}, Case{3, "MODE = 4"}}) {
    CAPTURE(commands);
    Discovery board;
    board.write("fmc.SDCR1", kSdramSetup);
    for (int mode = 1; mode <= commands; ++mode) board.command(static_cast<uint32_t>(mode)), board.run_ms(1);
    board.write(kSdram, 1);
    CHECK(board.unsupported(text));
  }
  Discovery geometry;
  geometry.start_sdram(kSdramSetup | 1);
  geometry.read(kSdram);
  CHECK(geometry.unsupported("geometry"));
  Discovery latency;
  latency.start_sdram(kSdramSetup, 0x230);
  latency.read(kSdram);
  CHECK(latency.unsupported("CAS latency"));
}

TEST_CASE("stm32 f746 sdram: commands out of order, for bank 2 or without refresh are warnings") {
  Discovery board;
  board.write("fmc.SDCR1", kSdramSetup);
  board.write("fmc.SDCMR", 1 | 1u << 3);
  CHECK(board.warnings("bank 2") == 1);
  board.command(4);
  CHECK(board.warnings("too early") == 1);
  board.start_sdram();
  board.write("fmc.SDRTR", 0);
  board.run_ms(65);
  CHECK(board.warnings("no refresh") == 1);
  board.write("fmc.SDCMR", 5 | 1u << 4);
  CHECK(board.unsupported("self-refresh"));
}

TEST_CASE("stm32 f746 sdram: a snapshot keeps it, on a board where it wasn't started") {
  Discovery board, other;
  board.start_sdram();
  board.write(kSdram + 0x1000, 77);
  const std::vector<uint8_t> saved = board.system().save(), unstarted = other.system().save();
  other.system().restore(saved);
  CHECK(other.read(kSdram + 0x1000) == 77);
  other.system().restore(unstarted);
  other.read(kSdram);
  CHECK(other.unsupported("before the SDRAM works"));
}

// ── DMA2D ─────────────────────────────────────────────────────────────

TEST_CASE("stm32 f746 dma2d: fills a rectangle of the SDRAM and leaves what is around it") {
  Discovery board;
  board.start_sdram();
  board.write("dma2d.OCOLR", 0xF81F);
  board.write("dma2d.OPFCCR", 2);
  board.write("dma2d.OMAR", kSdram + 2);
  board.write("dma2d.OOR", 2);
  board.write("dma2d.NLR", 2u << 16 | 2);
  board.write("dma2d.CR", 3u << 16 | 1u << 9 | 1);
  CHECK(board.read("dma2d.CR") == (3u << 16 | 1u << 9 | 1));
  CHECK(board.get(kSdram, 8, 2) == std::vector<uint32_t>(8, 0));
  CHECK_FALSE(board.irq(90));
  board.run_us(10);
  CHECK(board.read("dma2d.ISR") == 2);
  CHECK(board.irq(90));
  CHECK(board.get(kSdram, 8, 2) == std::vector<uint32_t>{0, 0xF81F, 0xF81F, 0, 0, 0xF81F, 0xF81F, 0});
  board.write("dma2d.IFCR", 2);
  CHECK_FALSE(board.irq(90));
}

TEST_CASE("stm32 f746 dma2d: copies pixels as they are, with offsets on both sides") {
  Discovery board;
  board.put(kSram, {1, 2, 3, 4, 5, 6}, 2);
  board.write("dma2d.FGPFCCR", 2);
  board.write("dma2d.FGMAR", kSram);
  board.write("dma2d.FGOR", 1);
  board.write("dma2d.OMAR", kSram + 0x100);
  board.write("dma2d.OOR", 0);
  board.write("dma2d.NLR", 2u << 16 | 2);
  CHECK(board.transfer(0) == 2);
  CHECK(board.get(kSram + 0x100, 5, 2) == std::vector<uint32_t>{1, 2, 4, 5, 0});
}

TEST_CASE("stm32 f746 dma2d: converts every input format") {
  Discovery board;
  using Words = std::vector<uint32_t>;
  CHECK(board.converted(0, 0x1234'5678, 1) == Words{0x1234'5678});
  CHECK(board.converted(1, 0x0012'3456, 1) == Words{0xFF12'3456});
  CHECK(board.converted(2, 0xF800'07E0, 2) == Words{0xFF00'FF00, 0xFFFF'0000});
  CHECK(board.converted(3, 0x001F'FC00, 2) == Words{0xFFFF'0000, 0x0000'00FF});
  CHECK(board.converted(4, 0x8421, 1) == Words{0x8844'2211});
  board.write("dma2d.FGCOLR", 0x0A'0B0C);
  CHECK(board.converted(9, 0x80, 1) == Words{0x800A'0B0C});
  CHECK(board.converted(10, 0xF1, 2) == Words{0x110A'0B0C, 0xFF0A'0B0C});
  board.put(board.address("dma2d.CR") + 0x400, {0x1111'1111, 0x2222'2222, 0x3333'3333}, 4);
  CHECK(board.converted(5, 0x0201, 2) == Words{0x2222'2222, 0x3333'3333});
  CHECK(board.converted(6, 0xF1, 1) == Words{0xFF22'2222});
  CHECK(board.converted(7, 0x4402, 1) == Words{0x4433'3333});
  CHECK(board.converted(8, 0x21, 2) == Words{0x2222'2222, 0x3333'3333});
  // Alpha: replaced, and multiplied
  CHECK(board.converted(0x4001'0000, 0x8011'2233, 1) == Words{0x4011'2233});
  CHECK(board.converted(0x8002'0000, 0x8011'2233, 1) == Words{0x4011'2233});
}

TEST_CASE("stm32 f746 dma2d: writes every output format") {
  Discovery board;
  struct Case { uint32_t format, expected; };
  for (const auto& [format, expected] : {Case{0, 0x80FF'8844}, Case{1, 0x00FF'8844}, Case{2, 0xFC48}, Case{3, 0xFE28}, Case{4, 0x8F84}}) {
    CAPTURE(format);
    board.write(kSram, 0x80FF'8844);
    board.write(kSram + 0x100, 0);
    board.write("dma2d.FGMAR", kSram);
    board.write("dma2d.OMAR", kSram + 0x100);
    board.write("dma2d.OPFCCR", format);
    board.write("dma2d.NLR", 1u << 16 | 1);
    CHECK(board.transfer(1) == 2);
    CHECK(board.read(kSram + 0x100) == expected);
  }
}

TEST_CASE("stm32 f746 dma2d: blends the foreground over the background") {
  Discovery board;
  board.put(kSram, {0x80FF'0000, 0x0012'3456, 0xFF12'3456, 0}, 4);
  board.put(kSram + 0x40, {0xFF00'00FF, 0xFF65'4321, 0xFF65'4321, 0}, 4);
  board.write("dma2d.FGMAR", kSram);
  board.write("dma2d.BGMAR", kSram + 0x40);
  board.write("dma2d.OMAR", kSram + 0x80);
  board.write("dma2d.NLR", 4u << 16 | 1);
  CHECK(board.transfer(2) == 2);
  CHECK(board.get(kSram + 0x80, 4, 4) == std::vector<uint32_t>{0xFF80'007F, 0xFF65'4321, 0xFF12'3456, 0});
}

TEST_CASE("stm32 f746 dma2d: loads a colour table, which firmware can't reach meanwhile") {
  Discovery board;
  board.put(kSram, {0x11, 0x22, 0x33, 0x44, 0x55, 0x66}, 1);
  board.write("dma2d.BGCMAR", kSram);
  board.write("dma2d.BGPFCCR", 1u << 8 | 1u << 4 | 1u << 5);
  const uint32_t table = board.address("dma2d.CR") + 0x800;
  CHECK(board.read(table) == 0);
  CHECK(board.read("dma2d.ISR") == 8);
  board.wait("dma2d.BGPFCCR", 1u << 5, 0);
  CHECK(board.read("dma2d.ISR") == 0x18);
  CHECK(board.get(table, 2, 4) == std::vector<uint32_t>{0x33'2211, 0x66'5544});
}

TEST_CASE("stm32 f746 dma2d: the watermark, a suspension, an abort and a protected setup") {
  Discovery board;
  const auto start = [&] {
    board.write("dma2d.IFCR", 0x3F);
    board.write("dma2d.OCOLR", 7);
    board.write("dma2d.OMAR", kSram);
    board.write("dma2d.NLR", 4u << 16 | 100);
    board.write("dma2d.LWR", 50);
    board.write("dma2d.CR", 3u << 16 | 1);
  };
  start();
  board.wait("dma2d.ISR", 4, 4);
  CHECK(board.read(kSram + 49 * 16) == 7);
  CHECK(board.read(kSram + 50 * 16) == 0);
  board.write("dma2d.CR", 3u << 16 | 2);
  board.write("dma2d.NLR", 0);
  CHECK(board.warnings("ignored") == 1);
  board.run_ms(1);
  CHECK(board.read("dma2d.CR") == (3u << 16 | 3));
  board.write("dma2d.CR", 3u << 16);
  board.wait("dma2d.CR", 1, 0);
  CHECK(board.read("dma2d.ISR") == 6);
  CHECK(board.read(kSram + 99 * 16) == 7);

  board.write(kSram, 0);
  start();
  board.write("dma2d.CR", 3u << 16 | 4);
  board.run_ms(1);
  CHECK(board.read("dma2d.CR") == 3u << 16);
  CHECK(board.read("dma2d.ISR") == 0);
  CHECK(board.read(kSram) == 0);
}

TEST_CASE("stm32 f746 dma2d: errors") {
  Discovery board;
  CHECK(board.transfer(3) == 0x20);  // no lines
  board.write("dma2d.NLR", 1u << 16 | 1);
  board.write("dma2d.OMAR", kSram + 2);
  CHECK(board.transfer(3) == 0x20);  // not aligned to ARGB8888
  for (const uint32_t nowhere : {0x3000'0000u, 0x4000'0000u, 0x0000'0000u}) {
    CAPTURE(nowhere);
    board.write("dma2d.OMAR", nowhere);
    CHECK(board.transfer(3) == 1);
  }
}

TEST_CASE("stm32 f746 dma2d: a snapshot in the middle of a transfer") {
  Discovery board, other;
  board.write("dma2d.OCOLR", 9);
  board.write("dma2d.OMAR", kSram);
  board.write("dma2d.NLR", 10u << 16 | 10);
  board.write("dma2d.CR", 3u << 16 | 1);
  other.system().restore(board.system().save());
  other.wait("dma2d.ISR", 2, 2);
  CHECK(other.read(kSram + 99 * 4) == 9);
}

// ── LTDC ──────────────────────────────────────────────────────────────

TEST_CASE("stm32 f746 ltdc: counts lines at PLLSAI's rate and interrupts at the one asked for") {
  Discovery board;
  board.start_pixel_clock();
  board.write("ltdc.LIPCR", 100);
  board.write("ltdc.IER", 1);
  CHECK(board.read("ltdc.CDSR") == 0xF);
  board.start_display();
  CHECK(board.read("ltdc.CPSR") == 0);
  CHECK(board.read("ltdc.CDSR") == 0xC);
  board.run_ns(99 * Discovery::kLineNs);
  CHECK_FALSE(board.irq(88));
  board.run_ns(Discovery::kLineNs + 1000);
  CHECK(board.irq(88));
  CHECK((board.read("ltdc.CPSR") & 0xFFFF) == 100);
  CHECK((board.read("ltdc.CDSR") & 5) == 1);
  board.write("ltdc.ICR", 1);
  CHECK_FALSE(board.irq(88));
  board.run_ms(100);  // at 59.3 Hz
  board.write("ltdc.ICR", 1);
  board.run_ms(17);
  CHECK(board.irq_edges(88) == 3);
}

TEST_CASE("stm32 f746 ltdc: a layer's registers change at a reload") {
  Discovery board;
  board.write("ltdc.L1CACR", 0x80);
  board.write("ltdc.L2CKCR", 5);
  CHECK(board.read("ltdc.L1CACR") == 0xFF);
  board.write("ltdc.SRCR", 1);
  CHECK(board.read("ltdc.SRCR") == 0);
  CHECK(board.read("ltdc.L1CACR") == 0x80);
  CHECK(board.read("ltdc.L2CKCR") == 5);

  board.start_pixel_clock();
  board.start_display();
  board.write("ltdc.IER", 8);
  board.write("ltdc.L1CACR", 0x40);
  board.write("ltdc.SRCR", 2);
  board.run_ns(280 * Discovery::kLineNs);
  CHECK(board.read("ltdc.L1CACR") == 0x80);
  CHECK(board.read("ltdc.SRCR") == 2);
  board.run_ns(5 * Discovery::kLineNs);
  CHECK(board.read("ltdc.L1CACR") == 0x40);
  CHECK(board.read("ltdc.SRCR") == 0);
  CHECK(board.irq(88));
}

TEST_CASE("stm32 f746 ltdc: says that it shows nothing, and finds a frame buffer it can't read") {
  Discovery board;
  board.start_sdram();
  board.start_pixel_clock();
  board.show_layer(kSdram);
  board.write("ltdc.SRCR", 1);
  board.write("ltdc.IER", 4);
  board.start_display();
  board.run_ms(50);
  const std::vector<std::string> traces = board.take_traces();
  CHECK(std::ranges::count_if(traces, [](const std::string& t) { return t.starts_with("display: ltdc: 480x272 at 9600000 Hz"); }) == 1);
  CHECK(board.read("ltdc.ISR") == 1);
  CHECK_FALSE(board.irq(89));
  board.write("ltdc.L1CFBAR", 0x2004'0000);  // the last lines are beyond the SRAM
  board.write("ltdc.SRCR", 1);
  board.run_ms(17);
  CHECK(board.irq(89));
  CHECK(board.warnings("can't read its frame buffer") == 1);
}

TEST_CASE("stm32 f746 ltdc: does nothing without a pixel clock, and starts when that comes") {
  Discovery board;
  board.start_display();
  CHECK(board.warnings("without a pixel clock") == 1);
  board.run_ms(20);
  CHECK(board.read("ltdc.ISR") == 0);
  board.start_pixel_clock();
  board.run_ms(20);
  CHECK(board.read("ltdc.ISR") == 1);
}

TEST_CASE("stm32 f746 ltdc: goes on after a driver sets the timings again while it is on") {
  Discovery board;
  board.start_pixel_clock();
  board.start_display();
  board.run_ms(20);
  for (const char* const reg : {"ltdc.SSCR", "ltdc.BPCR", "ltdc.AWCR", "ltdc.TWCR"}) board.write(reg, 0);  // as HAL_LTDC_Init does
  board.run_ms(20);
  board.write("ltdc.ICR", 0xF);
  board.start_display();
  CHECK(board.read("ltdc.CPSR") == 0);
  board.run_ms(20);
  CHECK(board.read("ltdc.ISR") == 1);
  CHECK(board.warnings() == 0);
}

// ── Registers only ────────────────────────────────────────────────────

TEST_CASE("stm32 f746 receivers: keep their setup, and stop the machine when they are to receive") {
  struct Case { const char* control; uint32_t setup, start; const char* text; };
  for (const auto& [control, setup, start, text] :
       {Case{"dcmi.CR", 0x4020, 0x4021, "from a camera"}, Case{"spdifrx.CR", 0x3018, 0x301B, "S/PDIF"}}) {
    Discovery board;
    board.write(control, setup);
    CHECK(board.read(control) == setup);
    CHECK_FALSE(board.system().stopped());
    board.write(control, start);
    CHECK(board.unsupported(text));
  }
}
