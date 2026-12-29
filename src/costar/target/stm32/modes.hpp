#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace costar::target::stm32 {

// The chip's modes.  Standby and shutdown end in a reset; the others go on where the core slept.
enum class Mode : uint8_t { Run, Sleep, Stop0, Stop1, Stop2, Standby, Shutdown };

// What goes on in a mode, of all that was on before.
struct InMode {
  enum Clocks : uint8_t {
    kHsi = 1 << 0,
    kHse = 1 << 1,
    kMsi = 1 << 2,
    kPlls = 1 << 3,      // and the HSI48 and HSI14
    kLsi = 1 << 4,
    kLse = 1 << 5,
    kBuses = 1 << 6,     // of the memories and of the registers
    kHsiAsked = 1 << 7,  // the HSI runs while a part that has chosen it, and can ask for it, does
  };
  // The parts that may go on with a clock of their own, without their bus's: of the kinds
  // in kWorkInStop those that RCC gives a choice of clocks.
  enum class Parts : uint8_t { None, Some /* the board's `stop2` */, All };
  enum class Memory : uint8_t { Lost, IfAsked /* by PWR's RRS */, Kept };
  enum Wakes : uint8_t {
    kExti = 1 << 0,      // an interrupt or event
    kPins = 1 << 1,      // PWR's wake-up pins, by a reset
    kRtc = 1 << 2,       // the RTC's events, by a reset
    kWatchdog = 1 << 3,  // the IWDG, which goes on for that
  };

  uint8_t clocks = 0;
  Parts parts = Parts::None;
  Memory sram = Memory::Lost, sram2 = Memory::Lost;
  bool backup = false;  // the backup domain: RTC, backup registers and RCC's register of it
  uint8_t wakes = 0;

  bool exists() const { return backup; }
  bool has(Clocks clock) const { return (clocks & clock) != 0; }
  bool wakes_by(Wakes source) const { return (wakes & source) != 0; }
  bool has_power() const { return parts != Parts::None; }  // the core's domain: without it a mode ends in a reset
};

using ModeTable = std::array<InMode, 7>;  // by Mode
constexpr const InMode& in(const ModeTable& table, Mode mode) { return table[static_cast<size_t>(mode)]; }

// The kinds of parts that can work while the buses stand still, by the beginning of their
// names, and with which clocks: the footnotes of the tables below, and the chapters on RCC and
// on the parts.  The HSI only feeds those that ask for it to receive (HSIKERON names them): an
// LPTIM stands still with it.  All others (timers, converters, DMA, CAN, SPI, USB, ...) do
// nothing in stop mode.
struct WorksInStop {
  std::string_view kind;
  uint8_t clocks;
  bool outside;  // also with one that comes from outside the chip (CFGR.CKSEL)
};
inline constexpr std::array<WorksInStop, 6> kWorkInStop = {{
    {"usart", InMode::kLse | InMode::kHsiAsked, false},
    {"uart", InMode::kLse | InMode::kHsiAsked, false},
    {"lpuart", InMode::kLse | InMode::kHsiAsked, false},
    {"i2c", InMode::kHsiAsked, false},
    {"cec", InMode::kLse | InMode::kHsiAsked, false},
    {"lptim", InMode::kLsi | InMode::kLse, true},
}};

// One table for each family, from its manual's "Functionalities depending on the working
// mode" or low-power chapter.  RCC (clocks), PWR (memories, what wakes the chip), the RTC
// (its clock) and the IWDG go by them, and nothing else in the models says what a mode does
// (Rcc::modes()).
//
// NRST ends every mode.  In sleep mode only the core's clock is off: the bits that switch
// clocks off just there (RCC's SMENR and LPENR) have no effect.  A `kMissing` mode is one
// that the family doesn't have; the low-power regulator (LPDS) makes no difference, so that
// the F0, F1, F3 and L0 have one stop mode.
namespace mode_tables {

inline constexpr uint8_t kSlow = InMode::kLsi | InMode::kLse;
inline constexpr uint8_t kAll = InMode::kHsi | InMode::kHse | InMode::kMsi | InMode::kPlls | kSlow | InMode::kBuses;
inline constexpr uint8_t kSlowAndHsi = kSlow | InMode::kHsiAsked;
inline constexpr uint8_t kInterrupts = InMode::kExti | InMode::kWatchdog;
inline constexpr uint8_t kEvents = InMode::kPins | InMode::kRtc | InMode::kWatchdog;

using enum InMode::Parts;
using enum InMode::Memory;

inline constexpr InMode kRunning = {kAll, All, Kept, Kept, true, kInterrupts};
inline constexpr InMode kMissing = {};

// The F4, F7 and H7 have stop modes (RM0090, 5.3; RM0385, 4.3; RM0433, 6.7), but costar
// has them only sleep whatever PWR asks for: every clock and every part goes on.  Time and
// wake-ups are right with that, though not what a stopped part would have missed.  Nor do
// they lose anything in standby, of which PWR warns.
inline constexpr ModeTable kOnlySleeps = {{
    /* run      */ kRunning,
    /* sleep    */ kRunning,
    /* stop     */ kRunning,
    /* -        */ kMissing,
    /* -        */ kMissing,
    /* standby  */ kRunning,
    /* -        */ kMissing,
}};

// RM0008, table 11.  No part of an F1 has a clock that goes on in stop mode.
inline constexpr ModeTable kF1 = {{
    /* run      */ kRunning,
    /* sleep    */ kRunning,
    /* stop     */ {kSlow, All, Kept, Kept, true, kInterrupts},
    /* -        */ kMissing,
    /* -        */ kMissing,
    /* standby  */ {kSlow, None, Lost, Lost, true, kEvents},
    /* -        */ kMissing,
}};

// RM0091, table 13, and RM0316, table 17: USARTs, I2Cs and CEC ask for the HSI.  RM0367,
// ch. 6.3.9 and 6.3.10: the same.
inline constexpr ModeTable kF0F3L0 = {{
    /* run      */ kRunning,
    /* sleep    */ kRunning,
    /* stop     */ {kSlowAndHsi, All, Kept, Kept, true, kInterrupts},
    /* -        */ kMissing,
    /* -        */ kMissing,
    /* standby  */ {kSlow, None, Lost, Lost, true, kEvents},
    /* -        */ kMissing,
}};

// RM0351, table 23; RM0394, table 21; RM0434, table 23.
inline constexpr ModeTable kL4Wb = {{
    /* run      */ kRunning,
    /* sleep    */ kRunning,
    /* stop 0   */ {kSlowAndHsi, All, Kept, Kept, true, kInterrupts},
    /* stop 1   */ {kSlowAndHsi, All, Kept, Kept, true, kInterrupts},
    /* stop 2   */ {kSlowAndHsi, Some, Kept, Kept, true, kInterrupts},
    /* standby  */ {kSlow, None, Lost, IfAsked, true, kEvents},
    /* shutdown */ {InMode::kLse, None, Lost, Lost, true, InMode::kPins | InMode::kRtc},
}};

// RM0440, table 41.
inline constexpr ModeTable kG4 = {{
    /* run      */ kRunning,
    /* sleep    */ kRunning,
    /* stop 0   */ {kSlowAndHsi, All, Kept, Kept, true, kInterrupts},
    /* stop 1   */ {kSlowAndHsi, All, Kept, Kept, true, kInterrupts},
    /* -        */ kMissing,
    /* standby  */ {kSlow, None, Lost, IfAsked, true, kEvents},
    /* shutdown */ {InMode::kLse, None, Lost, Lost, true, InMode::kPins | InMode::kRtc},
}};

// RM0444, table 27.  RRS keeps the whole of its SRAM.
inline constexpr ModeTable kG0 = {{
    /* run      */ kRunning,
    /* sleep    */ kRunning,
    /* stop 0   */ {kSlowAndHsi, All, Kept, Kept, true, kInterrupts},
    /* stop 1   */ {kSlowAndHsi, All, Kept, Kept, true, kInterrupts},
    /* -        */ kMissing,
    /* standby  */ {kSlow, None, IfAsked, IfAsked, true, kEvents},
    /* shutdown */ {InMode::kLse, None, Lost, Lost, true, InMode::kPins | InMode::kRtc},
}};

}  // namespace mode_tables

}  // namespace costar::target::stm32
