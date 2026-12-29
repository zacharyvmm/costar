// The F746's display controller (RM0385 ch. 18), without a display.
//
// It counts lines and pixels at the clock that PLLSAI gives it: so its position, the line
// interrupt and the reload of the layers' registers in the vertical blanking come at their times.
// A layer's registers read as they work, not as they were written, until a reload.
//
// Once a frame, when its visible lines are over, it reads the first and the last byte of each
// layer's frame buffer: a bus error there is a transfer error (TERRIF).
//
// NOT modelled: pixels.  Nothing is composed or shown, so formats, windows, colour keys, blending
// and colour tables are kept and have no effect; the FIFO never underruns (FUIF stays 0).  A
// trace labelled `display` says so at the end of the first frame with each size and rate.
//
// Board: `irqs` = the global and the error interrupt.  Parameter `hse_hz`: as RCC's.
#include <algorithm>
#include <array>
#include <format>
#include <string>

#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  SSCR = 0x08, BPCR = 0x0C, AWCR = 0x10, TWCR = 0x14, GCR = 0x18, SRCR = 0x24, BCCR = 0x2C, IER = 0x34, ISR = 0x38, ICR = 0x3C,
  LIPCR = 0x40, CPSR = 0x44, CDSR = 0x48,
};
constexpr uint32_t LAYER1 = 0x84, LAYER2 = 0x104;
// Of each layer
enum : uint32_t { CR = 0x00, WHPCR = 0x04, WVPCR = 0x08, CKCR = 0x0C, PFCR = 0x10, CACR = 0x14, DCCR = 0x18, BFCR = 0x1C,
                  CFBAR = 0x28, CFBLR = 0x2C, CFBLNR = 0x30, CLUTWR = 0x40 };
constexpr uint32_t kOn = bit(0), kGcrBits = 0xF001'0001, kGcrFixed = 0x2220;
constexpr uint32_t kReloadNow = bit(0), kReloadInBlanking = bit(1);
constexpr uint32_t kLine = bit(0), kUnderrun = bit(1), kTransferError = bit(2), kReloaded = bit(3);

class F746Ltdc final : public Model {
 public:
  F746Ltdc(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table()), hse_hz_(static_cast<uint64_t>(int_param(spec, "hse_hz", 25'000'000))) {}

 private:
  static Registers table() {
    Registers all = {{SSCR, "SSCR"}, {BPCR, "BPCR"}, {AWCR, "AWCR"}, {TWCR, "TWCR"}, {GCR, "GCR", kGcrFixed}, {SRCR, "SRCR"}, {BCCR, "BCCR"},
                     {IER, "IER"}, {ISR, "ISR"}, {ICR, "ICR"}, {LIPCR, "LIPCR"}, {CPSR, "CPSR"}, {CDSR, "CDSR", 0xF}};
    for (uint32_t n = 0; n < 2; ++n) {
      const auto add = [&](uint32_t reg, const char* text, uint32_t reset = 0) {
        all.push_back({LAYER1 + (LAYER2 - LAYER1) * n + reg, std::format("L{}{}", n + 1, text), reset});
      };
      add(CR, "CR"), add(WHPCR, "WHPCR"), add(WVPCR, "WVPCR"), add(CKCR, "CKCR"), add(PFCR, "PFCR"), add(CACR, "CACR", 0xFF);
      add(DCCR, "DCCR"), add(BFCR, "BFCR", 0x607), add(CFBAR, "CFBAR"), add(CFBLR, "CFBLR"), add(CFBLNR, "CFBLNR"), add(CLUTWR, "CLUTWR");
    }
    return all;
  }
  static bool shadowed(uint32_t reg) { return reg >= LAYER1 && reg != LAYER1 + CLUTWR && reg != LAYER2 + CLUTWR; }

  // ── Time ────────────────────────────────────────────────────────────

  bool runs() const { return pixels_.hz != 0; }
  uint32_t line_clocks() const { return bits(reg_(TWCR), 16, 12) + 1; }
  uint32_t lines() const { return bits(reg_(TWCR), 0, 11) + 1; }
  uint32_t blanking_line() const { return bits(reg_(AWCR), 0, 11) + 1; }

  // PLLSAI's R output, divided by DCKCFGR1.PLLSAIDIVR.
  uint64_t pixel_rate() const {
    if (!works() || rcc() == nullptr) return 0;
    const auto of_rcc = [this](uint32_t offset) { return rcc()->peek(offset, 4).value_or(0); };
    const uint32_t control = of_rcc(0x00), pll = of_rcc(0x04), sai = of_rcc(0x88), choices = of_rcc(0x8C);
    const uint32_t m = bits(pll, 0, 6), r = bits(sai, 28, 3);
    if ((control & bit(29)) == 0 || m == 0 || r == 0) return 0;
    const uint64_t source = (pll & bit(22)) != 0 ? hse_hz_ : 16'000'000;
    return source * bits(sai, 6, 9) / m / r / (2u << bits(choices, 16, 2));
  }

  bool timings_fit() const {
    const auto grow = [this](unsigned low, unsigned count) {
      return bits(reg_(SSCR), low, count) < bits(reg_(BPCR), low, count) && bits(reg_(BPCR), low, count) < bits(reg_(AWCR), low, count) &&
             bits(reg_(AWCR), low, count) < bits(reg_(TWCR), low, count);
    };
    return grow(0, 11) && grow(16, 12);
  }

  // Begin with the first line, if it is on and all it needs is there.  Drivers change the clock and
  // the timings one after another while it is on, so what doesn't fit then is no mistake yet.
  void restart() {
    const bool on = (reg_(GCR) & kOn) != 0 && works();
    pixels_ = {.start = chip_.now(), .hz = on && timings_fit() ? pixel_rate() : 0};
    plan();
  }
  void switched_on() {
    if (pixel_rate() == 0) warn_once(GCR | 1, "it is switched on without a pixel clock: PLLSAI isn't ready, or PLLSAIR is 0");
    if (!timings_fit()) warn_once(GCR | 2, "it is switched on, but SSCR, BPCR, AWCR and TWCR don't grow from one to the next: it does nothing");
  }

  void report_mode() {
    const uint32_t width = bits(reg_(AWCR), 16, 12) - bits(reg_(BPCR), 16, 12), height = bits(reg_(AWCR), 0, 11) - bits(reg_(BPCR), 0, 11);
    const uint32_t size = width << 16 | height;
    if (size == reported_size_ && pixels_.hz == reported_hz_) return;
    reported_size_ = size, reported_hz_ = pixels_.hz;
    chip_.trace("display", size, std::format("{}: {}x{} at {} Hz a pixel; costar shows no picture", name(), width, height, pixels_.hz));
  }

  // When the next `line` begins, after now.
  Time next(uint32_t line) const {
    if (!runs() || line >= lines()) return kNever;
    const uint64_t frame = uint64_t{line_clocks()} * lines(), offset = uint64_t{line_clocks()} * line, now = pixels_.ticks(chip_.now());
    return pixels_.at(offset + (now < offset ? 0 : ((now - offset) / frame + 1) * frame));
  }

  void plan() {
    line_at_ = next(bits(reg_(LIPCR), 0, 11));
    blanking_at_ = next(blanking_line());
    chip_.schedule(*this, std::min(line_at_, blanking_at_));
  }

  void on_time() override {
    const Time now = chip_.now();
    if (line_at_ <= now) reg_(ISR) |= kLine;
    if (blanking_at_ <= now) {
      report_mode();
      check_buffers();
      if ((reg_(SRCR) & kReloadInBlanking) != 0) {
        reload();
        reg_(ISR) |= kReloaded;
      }
    }
    update_interrupts();
    plan();
  }

  void follow_clock_change() {
    if ((reg_(GCR) & kOn) != 0 && (works() ? pixel_rate() : 0) != pixels_.hz && timings_fit()) restart();
  }
  void on_clock() override { follow_clock_change(); }
  void clocks_changed() override { follow_clock_change(); }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    if (reg == ICR || reg == LAYER1 + CLUTWR || reg == LAYER2 + CLUTWR) return 0;  // write-only
    if ((reg != CPSR && reg != CDSR) || !runs()) return reg_(reg);
    const uint64_t clocks = pixels_.ticks(chip_.now()) % (uint64_t{line_clocks()} * lines());
    const auto x = static_cast<uint32_t>(clocks % line_clocks()), y = static_cast<uint32_t>(clocks / line_clocks());
    if (reg == CPSR) return x << 16 | y;
    const auto visible = [this](uint32_t at, unsigned low, unsigned count) {
      return at > bits(reg_(BPCR), low, count) && at <= bits(reg_(AWCR), low, count);
    };
    return (visible(y, 0, 11) ? bit(0) : 0) | (visible(x, 16, 12) ? bit(1) : 0) | (y <= bits(reg_(SSCR), 0, 11) ? bit(2) : 0) |
           (x <= bits(reg_(SSCR), 16, 12) ? bit(3) : 0);
  }
  std::optional<Time> steady_until(uint32_t reg) const override {
    if (reg == CPSR || reg == CDSR) return std::nullopt;
    return kNever;  // on_time() changes the others
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (shadowed(reg)) {
      written_[reg / 4] = value;
      return;
    }
    switch (reg) {
      case ISR: case CPSR: case CDSR: return;
      case ICR:
        reg_(ISR) &= ~value;
        return update_interrupts();
      case IER:
        reg_(IER) = value & 0xF;
        return update_interrupts();
      case GCR: {
        const uint32_t before = reg_(GCR);
        reg_(GCR) = (value & kGcrBits) | kGcrFixed;
        if (((before ^ value) & kOn) != 0) restart();
        if ((value & ~before & kOn) != 0) switched_on();
        return;
      }
      case SSCR: case BPCR: case AWCR: case TWCR: {
        const bool changes = reg_(reg) != value;
        reg_(reg) = value;
        if (changes) restart();
        return;
      }
      case SRCR:
        if ((value & kReloadNow) != 0) reload();
        reg_(SRCR) = value & kReloadInBlanking;
        return;
      case LIPCR:
        reg_(LIPCR) = value & 0x7FF;
        return plan();
      default: reg_(reg) = value;
    }
  }

  void reload() {
    for (const Register& r : registers()) {
      if (shadowed(r.offset)) reg_(r.offset) = written_[r.offset / 4];
    }
    reg_(SRCR) = 0;
  }

  void check_buffers() {
    for (const uint32_t layer : {LAYER1, LAYER2}) {
      if ((reg_(layer + CR) & kOn) == 0) continue;
      const uint32_t length = bits(reg_(layer + CFBLR), 0, 13), pitch = bits(reg_(layer + CFBLR), 16, 13), count = bits(reg_(layer + CFBLNR), 0, 11);
      if (length <= 3 || count == 0) {
        warn_once(layer | 1, register_name(layer) + ".LEN is set, but the frame buffer has no size (CFBLR, CFBLNR)");
        continue;
      }
      const uint32_t first = reg_(layer + CFBAR), last = first + (count - 1) * pitch + length - 4;  // CFBLL is 3 more than the bytes
      std::array<uint8_t, 1> byte{};
      for (const uint32_t address : {first, last}) {
        if (bus_read(address, byte)) continue;
        warn_once(layer | 2, std::format("layer {} can't read its frame buffer at 0x{:08x}", layer == LAYER1 ? 1 : 2, address));
        reg_(ISR) |= kTransferError;
      }
    }
  }

  void update_interrupts() {
    const uint32_t pending = reg_(ISR) & reg_(IER);
    set_irq(0, (pending & (kLine | kReloaded)) != 0);
    set_irq(1, (pending & (kUnderrun | kTransferError)) != 0);
  }

  void on_reset() override {
    for (const Register& r : registers()) written_[r.offset / 4] = r.reset;
    pixels_ = {};
    reported_size_ = 0, reported_hz_ = 0;
    line_at_ = blanking_at_ = kNever;
  }

  void on_state(StateIo& io) override { io(written_, pixels_, line_at_, blanking_at_, reported_size_, reported_hz_); }

  const uint64_t hse_hz_;
  std::array<uint32_t, 0x148 / 4> written_{};  // the layers' registers before the reload
  TickClock pixels_;                           // since the first line; at 0 Hz: it stands still
  Time line_at_ = kNever, blanking_at_ = kNever;
  uint32_t reported_size_ = 0;  // width and height, in the last `display` trace
  uint64_t reported_hz_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_f746_ltdc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<F746Ltdc>(chip, spec); }

}  // namespace costar::target::stm32
