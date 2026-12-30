// The F746's Chrom-ART accelerator (RM0385 ch. 9): it fills rectangles, copies them, converts their
// pixels and blends two of them, in every pixel format it has, and loads its colour tables.
//
//   idle -> running    CR.START, if the setup is one that it can work with (else CEIF)
//   running -> idle    the last line is written (TCIF), CR.ABORT (no flag), or a bus error (TEIF)
//
// While it runs, CR.SUSP makes it stand still, and its setup can't be written.  The lines up to
// the watermark (LWR) are written when TWIF is set, and the rest at the end: what firmware reads
// between is a rectangle that is not begun, or is finished to there.  A table is loaded in the
// same way, next to a transfer (CTCIF).
//
// Timing is a guess: a clock for each 4 bytes that are read or written, and 8 for each line.
// External memory makes a real one slower.  AMTCR, which spares bandwidth, has no effect.
//
// Board: `irqs` = the interrupt.
#include <algorithm>
#include <array>
#include <format>
#include <string>
#include <vector>

#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CR = 0x00, ISR = 0x04, IFCR = 0x08, FGMAR = 0x0C, FGOR = 0x10, BGMAR = 0x14, BGOR = 0x18, FGPFCCR = 0x1C, FGCOLR = 0x20, BGPFCCR = 0x24,
  BGCOLR = 0x28, FGCMAR = 0x2C, BGCMAR = 0x30, OPFCCR = 0x34, OCOLR = 0x38, OMAR = 0x3C, OOR = 0x40, NLR = 0x44, LWR = 0x48, AMTCR = 0x4C,
  FGCLUT = 0x400, BGCLUT = 0x800, kEnd = 0xC00,
};
// CR
constexpr uint32_t kStart = bit(0), kSuspend = bit(1), kAbort = bit(2), kEnables = 0x3F00, kModeBits = 3u << 16;
enum Mode : uint32_t { kCopy, kConvert, kBlend, kFill };
// ISR
constexpr uint32_t kTransferError = bit(0), kDone = bit(1), kWatermark = bit(2), kTableAccess = bit(3), kTableDone = bit(4), kBadSetup = bit(5);
// FGPFCCR and BGPFCCR
constexpr uint32_t kTableIsRgb888 = bit(4), kLoadTable = bit(5);

enum Format : uint32_t { kArgb8888, kRgb888, kRgb565, kArgb1555, kArgb4444, kL8, kAl44, kAl88, kL4, kA8, kA4, kFormats };
constexpr uint32_t kOutputFormats = kArgb4444 + 1;
constexpr std::array<uint32_t, kFormats> kBits = {32, 24, 16, 16, 16, 8, 8, 16, 4, 8, 4};

constexpr uint32_t line_bytes(uint32_t format, uint32_t pixels) { return (pixels * kBits[format] + 7) / 8; }
constexpr uint32_t alignment(uint32_t format) { return kBits[format] == 32 ? 4 : kBits[format] == 16 ? 2 : 1; }

struct Pixel {
  uint32_t a, r, g, b;
};
constexpr Pixel unpack(uint32_t argb) { return {argb >> 24, bits(argb, 16, 8), bits(argb, 8, 8), bits(argb, 0, 8)}; }
constexpr uint32_t wider(uint32_t value, unsigned from) { return value << (8 - from) | value >> (2 * from - 8); }  // to 8 bits, from 4 to 7

constexpr uint32_t encode(uint32_t format, const Pixel& p) {
  switch (format) {
    case kArgb8888: return p.a << 24 | p.r << 16 | p.g << 8 | p.b;
    case kRgb888: return p.r << 16 | p.g << 8 | p.b;
    case kRgb565: return p.r >> 3 << 11 | p.g >> 2 << 5 | p.b >> 3;
    case kArgb1555: return p.a >> 7 << 15 | p.r >> 3 << 10 | p.g >> 3 << 5 | p.b >> 3;
    default: return p.a >> 4 << 12 | p.r >> 4 << 8 | p.g >> 4 << 4 | p.b >> 4;
  }
}

class F746Dma2d final : public Model {
 public:
  F746Dma2d(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table()) {}

 private:
  using Table = std::array<uint32_t, 256>;
  // One of the two inputs.
  struct Layer {
    uint32_t address, offset, control, colour, table_address;  // registers
  };
  static constexpr std::array<Layer, 2> kLayers = {{{FGMAR, FGOR, FGPFCCR, FGCOLR, FGCMAR}, {BGMAR, BGOR, BGPFCCR, BGCOLR, BGCMAR}}};

  static Registers table() {
    return {{CR, "CR"}, {ISR, "ISR"}, {IFCR, "IFCR"}, {FGMAR, "FGMAR"}, {FGOR, "FGOR"}, {BGMAR, "BGMAR"}, {BGOR, "BGOR"},
            {FGPFCCR, "FGPFCCR"}, {FGCOLR, "FGCOLR"}, {BGPFCCR, "BGPFCCR"}, {BGCOLR, "BGCOLR"}, {FGCMAR, "FGCMAR"}, {BGCMAR, "BGCMAR"},
            {OPFCCR, "OPFCCR"}, {OCOLR, "OCOLR"}, {OMAR, "OMAR"}, {OOR, "OOR"}, {NLR, "NLR"}, {LWR, "LWR"}, {AMTCR, "AMTCR"}};
  }
  // The bits that a register has.
  static uint32_t writable(uint32_t reg) {
    switch (reg) {
      case FGOR: case BGOR: case OOR: return 0x3FFF;
      case FGPFCCR: case BGPFCCR: return 0xFF03'FF1F;
      case FGCOLR: case BGCOLR: return 0xFF'FFFF;
      case OPFCCR: return 7;
      case NLR: return 0x3FFF'FFFF;
      case LWR: return 0xFFFF;
      case AMTCR: return 0xFF01;
      default: return ~0u;
    }
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case CR: return reg_(CR) | (running_ ? kStart : 0);
      case IFCR: return 0;
      case FGPFCCR: return reg_(reg) | (tables_at_[0] != kNever ? kLoadTable : 0);
      case BGPFCCR: return reg_(reg) | (tables_at_[1] != kNever ? kLoadTable : 0);
      default: return reg_(reg);
    }
  }
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }  // on_time() changes them

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CR: return write_control(value);
      case ISR: return;
      case IFCR:
        reg_(ISR) &= ~value;
        return update_interrupt();
      case AMTCR: break;
      default: {
        const bool loads = std::ranges::any_of(std::array{0, 1}, [&](int n) {
          return tables_at_[n] != kNever && (reg == kLayers[n].control || reg == kLayers[n].table_address);
        });
        if (running_ || loads) return warn_once(reg | 2, register_name(reg) + " is written during a transfer: ignored");
      }
    }
    reg_(reg) = value & writable(reg);
    for (unsigned n = 0; n < 2; ++n) {
      if (reg == kLayers[n].control && (value & kLoadTable) != 0) start_table(n);
    }
  }

  void write_control(uint32_t value) {
    const bool was_suspended = suspended();
    if (running_ && ((reg_(CR) ^ value) & kModeBits) != 0) {
      warn_once(CR | 2, "CR.MODE is written during a transfer: ignored");
      value = (value & ~kModeBits) | (reg_(CR) & kModeBits);
    }
    reg_(CR) = value & (kEnables | kModeBits | kSuspend);
    if ((value & kAbort) != 0) {
      ends_at_ = tables_at_[0] = tables_at_[1] = kNever;
      stop(0);
    } else if ((value & kStart) != 0 && !running_) {
      start();
    }
    if (suspended() && !was_suspended) suspended_at_ = chip_.now();
    if (!suspended() && was_suspended) {
      for (Time* at : deadlines()) {
        if (*at != kNever) *at = time_add(*at, chip_.now() - suspended_at_);
      }
    }
    update_interrupt();
    plan();
  }

  bool in_window(uint32_t offset) const override { return offset >= FGCLUT && offset < kEnd; }
  // Firmware can't reach a table that is being loaded.
  uint32_t* entry(uint32_t offset) {
    const unsigned n = offset >= BGCLUT ? 1 : 0;
    if (tables_at_[n] == kNever) return &tables_[n][offset % 0x400 / 4];
    warn_once(kLayers[n].control | 1, "a colour table is accessed while it is loaded");
    raise(kTableAccess);
    return nullptr;
  }
  uint32_t read_window(uint32_t offset, unsigned width) override {
    const uint32_t* const word = entry(offset);
    return word == nullptr ? 0 : bits(*word, 8 * (offset % 4), 8 * width);
  }
  void write_window(uint32_t offset, uint32_t value, unsigned width) override {
    uint32_t* const word = entry(offset);
    if (word == nullptr) return;
    const uint32_t mask = (width == 4 ? ~0u : (1u << 8 * width) - 1) << 8 * (offset % 4);
    *word = (*word & ~mask) | (value << 8 * (offset % 4) & mask);
  }

  void raise(uint32_t flags) {
    reg_(ISR) |= flags;
    update_interrupt();
  }
  void update_interrupt() { set_irq(0, (reg_(ISR) & bits(reg_(CR), 8, 6)) != 0); }

  // ── A transfer ──────────────────────────────────────────────────────

  Mode mode() const { return static_cast<Mode>(bits(reg_(CR), 16, 2)); }
  bool suspended() const { return (reg_(CR) & kSuspend) != 0; }
  uint32_t width() const { return bits(reg_(NLR), 16, 14); }
  uint32_t height() const { return bits(reg_(NLR), 0, 16); }
  uint32_t input_format(unsigned n) const { return bits(reg_(kLayers[n].control), 0, 4); }
  unsigned inputs() const { return mode() == kFill ? 0 : mode() == kBlend ? 2 : 1; }
  // A plain copy has one format, the foreground's.
  uint32_t output_format() const { return mode() == kCopy ? input_format(0) : reg_(OPFCCR); }

  // What it can't work with (9.3.13): "" if it can.
  std::string wrong() const {
    if (width() == 0 || height() == 0) return "NLR has no pixels or no lines";
    for (unsigned n = 0; n < inputs(); ++n) {
      const uint32_t format = input_format(n);
      if (format >= kFormats) return register_name(kLayers[n].control) + ".CM is no format";
      if (reg_(kLayers[n].address) % alignment(format) != 0) return register_name(kLayers[n].address) + " doesn't fit the format's size";
      if (kBits[format] == 4 && (width() | reg_(kLayers[n].offset)) % 2 != 0) return "a format of 4 bits needs an even NLR.PL and " + register_name(kLayers[n].offset);
    }
    if (mode() != kCopy && output_format() >= kOutputFormats) return "OPFCCR.CM is no format";
    if (reg_(OMAR) % alignment(output_format()) != 0) return "OMAR doesn't fit the format's size";
    if (kBits[output_format()] == 4 && reg_(OOR) % 2 != 0) return "a format of 4 bits needs an even OOR";
    return "";
  }

  void start() {
    if (const std::string why = wrong(); !why.empty()) {
      warn_once(CR | 1, "a transfer can't start: " + why);
      return raise(kBadSetup);
    }
    running_ = true;
    line_ = 0;
    plan_lines();
  }

  // Up to the watermark, or to the end.
  uint32_t next_stop() const { return line_ < reg_(LWR) && reg_(LWR) < height() ? reg_(LWR) : height(); }

  void plan_lines() {
    uint32_t bytes = line_bytes(output_format(), width());
    for (unsigned n = 0; n < inputs(); ++n) bytes += line_bytes(input_format(n), width());
    ends_at_ = time_add(chip_.now(), ticks_to_ns(uint64_t{next_stop() - line_} * (8 + (bytes + 3) / 4), clock_hz()));
  }

  void plan() { chip_.schedule(*this, suspended() ? kNever : std::min({ends_at_, tables_at_[0], tables_at_[1]})); }

  void on_time() override {
    if (suspended()) return;
    for (unsigned n = 0; n < 2; ++n) {
      if (tables_at_[n] <= chip_.now()) finish_table(n);
    }
    if (ends_at_ <= chip_.now()) {
      const uint32_t stop_at = next_stop();
      ends_at_ = kNever;
      while (line_ < stop_at && move_line()) ++line_;
      if (line_ < stop_at) {
        stop(kTransferError);
      } else {
        if (line_ == reg_(LWR)) raise(kWatermark);
        if (line_ == height()) stop(kDone); else plan_lines();
      }
    }
    plan();
  }

  void stop(uint32_t flags) {
    running_ = false;
    reg_(CR) &= ~kSuspend;
    raise(flags);
  }

  std::vector<Time*> deadlines() override { return {&ends_at_, &tables_at_[0], &tables_at_[1]}; }
  void deadlines_moved() override { plan(); }

  bool fetch(uint32_t address, std::span<uint8_t> to) {
    if (bus_read(address, to)) return true;
    warn_once(FGMAR | 1, std::format("bus error while reading {} bytes at 0x{:08x}", to.size(), address));
    return false;
  }

  static uint32_t line_address(uint32_t base, uint32_t format, uint32_t pixels, uint32_t line) {
    return base + static_cast<uint32_t>(uint64_t{line} * pixels * kBits[format] / 8);
  }

  bool move_line() {
    std::array<std::vector<uint8_t>, 2> in;
    for (unsigned n = 0; n < inputs(); ++n) {
      in[n].resize(line_bytes(input_format(n), width()));
      if (!fetch(line_address(reg_(kLayers[n].address), input_format(n), width() + reg_(kLayers[n].offset), line_), in[n])) return false;
    }
    const uint32_t format = output_format();
    std::vector<uint8_t> out;
    if (mode() == kCopy) {
      out = std::move(in[0]);
    } else {
      out.reserve(line_bytes(format, width()));
      for (uint32_t x = 0; x < width(); ++x) {
        const uint32_t word = mode() == kFill    ? reg_(OCOLR)
                              : mode() == kBlend ? encode(format, blend(decode(0, in[0], x), decode(1, in[1], x)))
                                                 : encode(format, decode(0, in[0], x));
        for (uint32_t shift = 0; shift < kBits[format]; shift += 8) out.push_back(static_cast<uint8_t>(word >> shift));
      }
    }
    const uint32_t address = line_address(reg_(OMAR), format, width() + reg_(OOR), line_);
    if (bus_write(address, out)) return true;
    warn_once(OMAR | 1, std::format("bus error while writing {} bytes at 0x{:08x}", out.size(), address));
    return false;
  }

  // Pixel `x` of a line of input `n`.
  Pixel decode(unsigned n, std::span<const uint8_t> line, uint32_t x) const {
    const uint32_t control = reg_(kLayers[n].control), format = bits(control, 0, 4);
    uint32_t raw = 0;
    if (kBits[format] == 4) {
      raw = bits(line[x / 2], x % 2 * 4, 4);  // the first one is in the low bits
    } else {
      const uint32_t bytes = kBits[format] / 8;
      for (uint32_t i = 0; i < bytes; ++i) raw |= uint32_t{line[x * bytes + i]} << 8 * i;
    }
    // Of a table whose entries have no alpha, all are opaque.
    const auto colour = [&](uint32_t index) { return unpack(tables_[n][index] | ((control & kTableIsRgb888) != 0 ? 0xFF00'0000 : 0)); };
    Pixel p{};
    switch (format) {
      case kArgb8888: p = unpack(raw); break;
      case kRgb888: p = unpack(raw | 0xFF00'0000); break;
      case kRgb565: p = {0xFF, wider(bits(raw, 11, 5), 5), wider(bits(raw, 5, 6), 6), wider(bits(raw, 0, 5), 5)}; break;
      case kArgb1555: p = {bits(raw, 15, 1) * 0xFF, wider(bits(raw, 10, 5), 5), wider(bits(raw, 5, 5), 5), wider(bits(raw, 0, 5), 5)}; break;
      case kArgb4444: p = {bits(raw, 12, 4) * 17, bits(raw, 8, 4) * 17, bits(raw, 4, 4) * 17, bits(raw, 0, 4) * 17}; break;
      case kL8: case kL4: p = colour(raw); break;
      case kAl44: p = colour(raw & 0xF), p.a = (raw >> 4) * 17; break;
      case kAl88: p = colour(raw & 0xFF), p.a = raw >> 8; break;
      default: p = unpack(reg_(kLayers[n].colour)), p.a = format == kA8 ? raw : raw * 17;
    }
    const uint32_t alpha = control >> 24;
    switch (bits(control, 16, 2)) {
      case 1: p.a = alpha; break;
      case 2: p.a = p.a * alpha / 255; break;
      default: break;
    }
    return p;
  }

  // 9.3.7
  static Pixel blend(const Pixel& front, const Pixel& back) {
    const uint32_t both = front.a * back.a / 255, alpha = front.a + back.a - both;
    if (alpha == 0) return {};
    const auto mix = [&](uint32_t f, uint32_t b) { return (f * front.a + b * back.a - b * both) / alpha; };
    return {alpha, mix(front.r, back.r), mix(front.g, back.g), mix(front.b, back.b)};
  }

  // ── Colour tables ───────────────────────────────────────────────────

  uint32_t table_bytes(unsigned n) const {
    const uint32_t control = reg_(kLayers[n].control);
    return (bits(control, 8, 8) + 1) * ((control & kTableIsRgb888) != 0 ? 3 : 4);
  }

  void start_table(unsigned n) {
    if ((reg_(kLayers[n].control) & kTableIsRgb888) == 0 && reg_(kLayers[n].table_address) % 4 != 0) {
      warn_once(kLayers[n].table_address | 1, register_name(kLayers[n].table_address) + " doesn't fit ARGB8888: the table isn't loaded");
      return raise(kBadSetup);
    }
    tables_at_[n] = time_add(suspended() ? suspended_at_ : chip_.now(), ticks_to_ns(8 + table_bytes(n) / 4, clock_hz()));
    plan();
  }

  void finish_table(unsigned n) {
    tables_at_[n] = kNever;
    std::vector<uint8_t> bytes(table_bytes(n));
    if (!fetch(reg_(kLayers[n].table_address), bytes)) return raise(kTransferError);
    const size_t size = (reg_(kLayers[n].control) & kTableIsRgb888) != 0 ? 3 : 4;
    for (size_t i = 0; i < bytes.size() / size; ++i) {
      uint32_t& colour = tables_[n][i] = 0;
      for (size_t b = 0; b < size; ++b) colour |= uint32_t{bytes[size * i + b]} << 8 * b;
    }
    raise(kTableDone);
  }

  void on_reset() override {
    running_ = false;
    line_ = 0;
    suspended_at_ = 0;
    ends_at_ = tables_at_[0] = tables_at_[1] = kNever;
  }

  void on_state(StateIo& io) override { io(tables_, running_, line_, suspended_at_, ends_at_, tables_at_); }

  std::array<Table, 2> tables_{};
  bool running_ = false;
  uint32_t line_ = 0;  // the lines before it are written
  Time suspended_at_ = 0;
  Time ends_at_ = kNever;                             // the lines up to next_stop()
  std::array<Time, 2> tables_at_ = {kNever, kNever};  // when each table is loaded
};

}  // namespace

std::unique_ptr<Peripheral> make_f746_dma2d(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<F746Dma2d>(chip, spec); }

}  // namespace costar::target::stm32
