// The F746's external memory controller (RM0385 ch. 13) with the SDRAM of the STM32F746G-DISCO
// on its bank 1, and `stm32-f746-sdram-window`, the addresses where that memory appears.
//
// The memory starts as JEDEC and the manual (13.7.3) ask for, one command (SDCMR) after another:
//
//   Off -> Clocked -> Precharged -> Refreshed -> Ready
//       MODE 1     2             3            4 (load the mode register)
//
// It answers when it is Ready and SDCR1 describes it: until then, and again after a reset, the
// window stops the machine and says what is missing.  After that it is plain memory, as fast as
// any other: no wait states, no banks, and contents that don't fade without refresh (which is a
// warning) or while firmware stops the FMC's clock.  It holds zeros at first, where a real one holds anything.
//
// Unsupported: write protection, self-refresh and power-down, and switching on a NOR, PSRAM or
// NAND bank, as the board has nothing there.  Bank 2 isn't connected: commands to it do nothing.
//
// Board, `stm32-f746-fmc`: `irqs` = the interrupt (of refresh errors, which don't happen).
// Parameter `sdram_array`: the base of the memory's own 8 MB.
#include <algorithm>
#include <format>
#include <string>

#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  BCR1 = 0x00, PCR = 0x80, SR = 0x84, PMEM = 0x88, PATT = 0x8C, ECCR = 0x94, BWTR1 = 0x104,
  SDCR1 = 0x140, SDCR2 = 0x144, SDTR1 = 0x148, SDCMR = 0x150, SDRTR = 0x154, SDSR = 0x158,
};
constexpr uint32_t kBank1 = 0xC000'0000, kNothing = 0xD000'0000 /* bank 2 */, kSize = 0x80'0000;
// 8 column and 12 row bits, 16 data lines, 4 banks: SDCR's NC, NR, MWID and NB
constexpr uint32_t kGeometry = 0u | 1u << 2 | 1u << 4 | 1u << 6, kGeometryBits = 0x7F;
constexpr uint32_t kWriteProtect = bit(9);
constexpr uint64_t kRows = 4096;
constexpr Time kRetention = 64'000'000, kPowerUp = 100'000;  // of the memory, in ns

class F746Fmc final : public Model {
 public:
  F746Fmc(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table()), array_(static_cast<uint32_t>(int_param(spec, "sdram_array", 0xF000'0000))) {}

  // Why the memory doesn't answer; "": it does.
  std::string missing() const {
    switch (stage_) {
      case Stage::Off: return "its clock was never enabled (SDCMR.MODE = 1)";
      case Stage::Clocked: return "its banks were not precharged (SDCMR.MODE = 2)";
      case Stage::Precharged: return "it was not refreshed (SDCMR.MODE = 3)";
      case Stage::Refreshed: return "its mode register was not loaded (SDCMR.MODE = 4)";
      case Stage::Ready: break;
    }
    const uint32_t control = reg_(SDCR1), latency = bits(control, 7, 2), loaded = bits(mode_register_, 4, 3);
    if ((control & kGeometryBits) != kGeometry) return "SDCR1 has another geometry than 8 columns, 12 rows, 16 bits and 4 banks";
    if (bits(control, 10, 2) < 2) return "SDCR1.SDCLK gives it no clock";
    if (latency != loaded) return std::format("SDCR1 has a CAS latency of {} and its mode register {}", latency, loaded);
    return "";
  }

 private:
  enum class Stage : uint8_t { Off, Clocked, Precharged, Refreshed, Ready };

  static Registers table() {
    Registers all = {{PCR, "PCR", 0x18}, {SR, "SR", 0x40}, {PMEM, "PMEM", 0xFCFC'FCFC}, {PATT, "PATT", 0xFCFC'FCFC},
                     {ECCR, "ECCR"}, {SDCMR, "SDCMR"}, {SDRTR, "SDRTR"}, {SDSR, "SDSR"}};
    for (uint32_t n = 0; n < 4; ++n) {
      all.push_back({BCR1 + 8 * n, std::format("BCR{}", n + 1), n == 0 ? 0x30DBu : 0x30D2u});
      all.push_back({BCR1 + 8 * n + 4, std::format("BTR{}", n + 1), 0x0FFF'FFFF});
      all.push_back({BWTR1 + 8 * n, std::format("BWTR{}", n + 1), 0x0FFF'FFFF});
    }
    for (uint32_t n = 0; n < 2; ++n) {
      all.push_back({SDCR1 + 4 * n, std::format("SDCR{}", n + 1), 0x2D0});
      all.push_back({SDTR1 + 4 * n, std::format("SDTR{}", n + 1), 0x0FFF'FFFF});
    }
    return all;
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == SDSR) return chip_.now() < busy_until_ ? bit(5) : 0;
    return reg_(reg);
  }
  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == SDSR && chip_.now() < busy_until_ ? busy_until_ : kNever;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case SR: case ECCR: case SDSR: return;
      case SDCMR: return command(value);  // which reads as 0: its fields are write-only
      case SDRTR:
        reg_(SDRTR) = value & 0x7FFE;  // CRE clears an error that doesn't happen
        return check_refresh();
      case PCR:
        if ((value & bit(2)) != 0) return unsupported("a NAND bank (PCR.PBKEN)");
        break;
      case SDCR1:
        if ((value & kWriteProtect) != 0) return unsupported("write protection of the SDRAM (SDCR1.WP)");
        break;
      default:
        // Bank 1 is on after a reset, and stays so until firmware changes it.
        if (reg < PCR && reg % 8 == 0 && (value & ~reg_(reg) & bit(0)) != 0) return unsupported("a NOR or PSRAM bank (" + register_name(reg) + ".MBKEN)");
    }
    reg_(reg) = value;
    if (reg == SDCR1) show();
  }

  // SDCLK, or 0 while SDCR1 has it off.
  uint64_t memory_clock() const {
    const uint32_t divider = bits(reg_(SDCR1), 10, 2);
    return divider < 2 ? 0 : clock_hz() / divider;
  }

  void command(uint32_t value) {
    const uint32_t mode = bits(value, 0, 3);
    if (mode == 0) return;
    if (mode > 4) return unsupported(mode == 7 ? "the reserved command SDCMR.MODE = 7" : "self-refresh and power-down (SDCMR.MODE)");
    if ((value & bit(4)) == 0) return warn_once(SDCMR | 1, "a command goes to SDRAM bank 2 or to none (SDCMR.CTB1 is 0): only bank 1 is connected");
    const uint64_t hz = memory_clock();
    if (hz == 0) return warn_once(SDCMR | 2, "a command goes to the SDRAM without a clock (SDCR1.SDCLK): ignored");
    // A row cycle for each refresh, and for the others a few clocks.
    const uint32_t clocks = mode == 3 ? (bits(value, 5, 4) + 1) * (bits(reg_(SDTR1), 12, 4) + 1) : 4;
    busy_until_ = time_add(std::max(busy_until_, chip_.now()), ticks_to_ns(clocks, hz));

    const auto wanted = static_cast<Stage>(mode - 1);
    if (mode == 1) {
      if (stage_ == Stage::Off) stage_ = Stage::Clocked, clocked_at_ = chip_.now();
    } else if (stage_ < wanted) {
      warn_once(SDCMR | 3, std::format("SDCMR.MODE = {} comes too early: {}", mode, missing()));
    } else {
      if (mode == 2 && stage_ == Stage::Clocked && chip_.now() - clocked_at_ < kPowerUp) {
        warn_once(SDTR1 | 1, "the SDRAM is precharged less than 100 us after its clock started");
      }
      if (mode == 4) mode_register_ = bits(value, 9, 13);
      if (stage_ == wanted) stage_ = static_cast<Stage>(mode);
    }
    show();
  }

  // Let the memory appear at its addresses, or disappear.
  void show() {
    const bool answers = missing().empty();
    if (answers == shown_) return;
    shown_ = answers;
    chip_.map_alias(kBank1, answers ? array_ : kNothing, kSize);
    chip_.schedule(*this, answers ? time_add(chip_.now(), kRetention) : kNever);
  }

  void on_time() override {
    if (bits(reg_(SDRTR), 1, 13) == 0) warn_once(SDRTR | 1, "the SDRAM has no refresh (SDRTR.COUNT is 0): a real one forgets");
  }

  void check_refresh() {
    const uint64_t hz = memory_clock(), count = bits(reg_(SDRTR), 1, 13);
    if (count == 0 || hz == 0) return;
    // The controller refreshes a row each COUNT + 1 clocks.
    if (ticks_to_ns((count + 1) * kRows, hz) > kRetention) {
      warn_once(SDRTR | 2, std::format("SDRTR.COUNT = {} at {} Hz refreshes the SDRAM's {} rows in more than 64 ms", count, hz, kRows));
    }
  }

  void on_reset() override {
    stage_ = Stage::Off;
    mode_register_ = 0;
    busy_until_ = clocked_at_ = 0;
    shown_ = false;
    chip_.map_alias(kBank1, kNothing, kSize);
  }

  void on_state(StateIo& io) override { io(stage_, mode_register_, busy_until_, clocked_at_, shown_); }

  const uint32_t array_;
  Stage stage_ = Stage::Off;
  uint32_t mode_register_ = 0;  // of the memory
  Time busy_until_ = 0;
  Time clocked_at_ = 0;
  bool shown_ = false;
};

// Bus::map_alias() covers it with the memory once that answers.
class SdramWindow final : public Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t offset, unsigned) override { return refuse("reads", offset), 0; }
  void write(uint32_t offset, uint32_t, unsigned) override { refuse("writes", offset); }
  void reset() override {}
  void state(StateIo&) override {}

 private:
  void refuse(const char* does, uint32_t offset) {
    const auto* fmc = dynamic_cast<const F746Fmc*>(chip_.find("fmc"));
    chip_.unsupported(std::format("{}: 0x{:08x} is {} before the SDRAM works: {}", name(), kBank1 + offset, does[0] == 'r' ? "read" : "written",
                                  fmc == nullptr ? "the board has no fmc" : fmc->missing()));
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_f746_fmc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<F746Fmc>(chip, spec); }
std::unique_ptr<Peripheral> make_f746_sdram_window(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SdramWindow>(chip, spec.name);
}

}  // namespace costar::target::stm32
