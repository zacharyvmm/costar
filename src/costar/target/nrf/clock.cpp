#include "costar/target/nrf/clock.hpp"

#include <algorithm>
#include <utility>

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  HFCLKSTART = 0x000, HFCLKSTOP = 0x004, LFCLKSTART = 0x008, LFCLKSTOP = 0x00C, CAL = 0x010, CTSTART = 0x014, CTSTOP = 0x018,
  CONSTLAT = 0x078, LOWPWR = 0x07C,
  HFCLKSTARTED = 0x100, LFCLKSTARTED = 0x104, POFWARN = 0x108, DONE = 0x10C, CTTO = 0x110, SLEEPENTER = 0x114, SLEEPEXIT = 0x118,
  USBDETECTED = 0x11C, USBREMOVED = 0x120, USBPWRRDY = 0x124, CTSTARTED = 0x128, CTSTOPPED = 0x12C,
  RESETREAS = 0x400, HFCLKRUN = 0x408, HFCLKSTAT = 0x40C, LFCLKRUN = 0x414, LFCLKSTAT = 0x418, LFCLKSRCCOPY = 0x41C,
  RAMSTATUS = 0x428, USBREGSTATUS = 0x438, SYSTEMOFF = 0x500, POFCON = 0x510, LFCLKSRC = 0x518, GPREGRET = 0x51C, GPREGRET2 = 0x520,
  HFXODEBOUNCE = 0x528, CTIV = 0x538, TRACECONFIG = 0x55C, DCDCEN = 0x578, DCDCEN0 = 0x580, LFRCMODE = 0x5B4, MAINREGSTATUS = 0x640,
  RAM_POWER = 0x900,
};
constexpr uint32_t kRamPowerSet = 0x4, kRamPowerClear = 0x8;
constexpr uint32_t kSoftReset = bit(2);
constexpr uint32_t kRunning = bit(16);
constexpr uint32_t kRc = 0;

constexpr Time kLfrcStartup = microseconds(600);
constexpr Time kSynthStartup = microseconds(100);
constexpr Time kCalibration = milliseconds(16);
constexpr uint64_t kLfclkHz = 32'768;

}  // namespace

Clock::Clock(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec,
            {{HFCLKSTART, "TASKS_HFCLKSTART"}, {HFCLKSTOP, "TASKS_HFCLKSTOP"}, {LFCLKSTART, "TASKS_LFCLKSTART"},
             {LFCLKSTOP, "TASKS_LFCLKSTOP"}, {CAL, "TASKS_CAL"}, {CTSTART, "TASKS_CTSTART"}, {CTSTOP, "TASKS_CTSTOP"},
             {CONSTLAT, "TASKS_CONSTLAT"}, {LOWPWR, "TASKS_LOWPWR"},
             {HFCLKSTARTED, "EVENTS_HFCLKSTARTED"}, {LFCLKSTARTED, "EVENTS_LFCLKSTARTED"}, {POFWARN, "EVENTS_POFWARN"},
             {DONE, "EVENTS_DONE"}, {CTTO, "EVENTS_CTTO"}, {SLEEPENTER, "EVENTS_SLEEPENTER"}, {SLEEPEXIT, "EVENTS_SLEEPEXIT"},
             {USBDETECTED, "EVENTS_USBDETECTED"}, {USBREMOVED, "EVENTS_USBREMOVED"}, {USBPWRRDY, "EVENTS_USBPWRRDY"},
             {CTSTARTED, "EVENTS_CTSTARTED"}, {CTSTOPPED, "EVENTS_CTSTOPPED"},
             {RESETREAS, "RESETREAS"}, {HFCLKRUN, "HFCLKRUN"}, {HFCLKSTAT, "HFCLKSTAT"}, {LFCLKRUN, "LFCLKRUN"},
             {LFCLKSTAT, "LFCLKSTAT"}, {LFCLKSRCCOPY, "LFCLKSRCCOPY"}, {RAMSTATUS, "RAMSTATUS"}, {USBREGSTATUS, "USBREGSTATUS"},
             {SYSTEMOFF, "SYSTEMOFF"}, {POFCON, "POFCON"}, {LFCLKSRC, "LFCLKSRC"}, {GPREGRET, "GPREGRET"}, {GPREGRET2, "GPREGRET2"},
             {HFXODEBOUNCE, "HFXODEBOUNCE", 0x10}, {CTIV, "CTIV"}, {TRACECONFIG, "TRACECONFIG"}, {DCDCEN, "DCDCEN"},
             {DCDCEN0, "DCDCEN0"}, {LFRCMODE, "LFRCMODE"}, {MAINREGSTATUS, "MAINREGSTATUS"},
             {RAM_POWER, "RAM.POWER", 0xFFFF, 9, 16}, {RAM_POWER + kRamPowerSet, "RAM.POWERSET", 0, 9, 16},
             {RAM_POWER + kRamPowerClear, "RAM.POWERCLR", 0, 9, 16}}),
      hfxo_startup_(microseconds(static_cast<uint64_t>(param<int64_t>("hfxo_startup_us", 360)))),
      lfxo_startup_(microseconds(static_cast<uint64_t>(param<int64_t>("lfxo_startup_us", 250'000)))) {
  // Errata 31, 87 and 178's calibration values (system_nrf52.c), and the priorities
  // of the RAM's bus masters, which Zephyr's Bluetooth controller sets.
  accept({0x53C, 0xACC, 0xEE4, 0xE00, 0xE04, 0xE08, 0xE0C, 0xE10, 0xE14, 0xE18, 0xE1C, 0xE20, 0xE24, 0xE28, 0xE2C, 0xE30, 0xE34});
}

bool Clock::hfxo_runs() const { return hfxo_on_ && hfxo_ready_ == kNever; }

// ── Registers ─────────────────────────────────────────────────────────

// Soft resets and watchdogs leave these.
bool Clock::is_retained(uint32_t reg) const { return reg == RESETREAS || reg == GPREGRET || reg == GPREGRET2; }

uint32_t Clock::value(uint32_t reg) const {
  switch (reg) {
    case HFCLKRUN: return hfxo_on_ ? 1 : 0;
    case HFCLKSTAT: return kRunning | (hfxo_runs() ? 1 : 0);  // the RC oscillator runs while the CPU does
    case LFCLKRUN: return lfclk_ready_ != kNever || lfclk_.hz != 0 ? 1 : 0;
    case LFCLKSTAT: return (lfclk_.hz != 0 ? kRunning : 0) | lfclk_source_;
    case RAMSTATUS: return 0xF;
    case USBREGSTATUS: return vbus_ ? 3 : 0;
    case SYSTEMOFF: return 0;
    case MAINREGSTATUS: return 0;  // supplied by VDD
    default: break;
  }
  if (reg >= RAM_POWER) return reg_(RAM_POWER + (reg - RAM_POWER) / 16 * 16);
  return reg_(reg);
}

void Clock::on_write(uint32_t reg, uint32_t value) {
  switch (reg) {
    case RESETREAS: reg_(RESETREAS) &= ~value; return;
    case HFCLKRUN: case HFCLKSTAT: case LFCLKRUN: case LFCLKSTAT: case LFCLKSRCCOPY: case RAMSTATUS: case USBREGSTATUS:
    case MAINREGSTATUS: return;
    case SYSTEMOFF:
      if ((value & 1) != 0) system_off_ = true;
      return;
    default: break;
  }
  if (reg >= RAM_POWER) {
    uint32_t& power = reg_(RAM_POWER + (reg - RAM_POWER) / 16 * 16);
    const uint32_t which = reg % 16;
    power = which == kRamPowerSet ? power | value : which == kRamPowerClear ? power & ~value : value;
    return;
  }
  reg_(reg) = value;
}

// ── Oscillators ───────────────────────────────────────────────────────

void Clock::on_task(uint32_t task) {
  const Time now = chip_.now();
  switch (task) {
    case HFCLKSTART:
      if (hfxo_runs()) return event(HFCLKSTARTED);
      if (!hfxo_on_) hfxo_ready_ = now + hfxo_startup_;
      hfxo_on_ = true;
      break;
    case HFCLKSTOP:
      hfxo_on_ = false;
      hfxo_ready_ = kNever;
      break;
    case LFCLKSTART: start_lfclk(); break;
    case LFCLKSTOP: stop_lfclk(); break;
    case CAL:
      if (!hfxo_runs()) warn_once(CAL | 1, "calibrates the RC oscillator without the 32 MHz crystal running");
      calibrated_ = now + kCalibration;
      break;
    case CTSTART:
      timer_out_ = now + bits(reg_(CTIV), 0, 7) * milliseconds(250);
      event(CTSTARTED);
      break;
    case CTSTOP:
      timer_out_ = kNever;
      event(CTSTOPPED);
      break;
    default: return;  // CONSTLAT and LOWPWR: wake-up latency isn't modelled
  }
  schedule_next();
}

void Clock::start_lfclk() {
  if (lfclk_ready_ != kNever) return;
  const bool runs = lfclk_.hz != 0;
  const uint32_t source = bits(reg_(LFCLKSRC), 0, 2);
  if (runs && source == lfclk_source_) return event(LFCLKSTARTED);
  reg_(LFCLKSRCCOPY) = source;
  // Another source can be started while the RC oscillator runs: nrfx starts the
  // crystal like that, so as to have the clock early.
  static constexpr uint32_t kXtal = 1;
  const Time rc_ready = chip_.now() + (runs ? 0 : kLfrcStartup);
  if (!runs) lfrc_ready_ = rc_ready;
  lfclk_ready_ = source == kRc ? rc_ready : rc_ready + (source == kXtal ? lfxo_startup_ : kSynthStartup);
}

void Clock::run_lfclk(uint32_t source) {
  lfclk_source_ = source;
  if (lfclk_.hz != 0) return;  // the source changes, not the ticks
  lfclk_ = {chip_.now(), kLfclkHz};
  for (LfclkUser* user : users_) user->lfclk_started();
}

void Clock::stop_lfclk() {
  lfrc_ready_ = lfclk_ready_ = kNever;
  if (lfclk_.hz == 0) return;
  for (LfclkUser* user : users_) user->lfclk_stops();
  lfclk_ = {};
}

void Clock::schedule_next() {
  chip_.schedule(*this, std::min({hfxo_ready_, lfrc_ready_, lfclk_ready_, calibrated_, timer_out_}));
}

void Clock::on_time() {
  const Time now = chip_.now();
  const auto due = [now](Time& at) { return at <= now && std::exchange(at, kNever) != kNever; };
  if (due(hfxo_ready_)) event(HFCLKSTARTED);
  if (due(lfrc_ready_)) run_lfclk(kRc);
  if (due(lfclk_ready_)) {
    run_lfclk(reg_(LFCLKSRCCOPY));
    event(LFCLKSTARTED);
  }
  if (due(calibrated_)) event(DONE);
  if (due(timer_out_)) event(CTTO);
  schedule_next();
}

// ── Power ─────────────────────────────────────────────────────────────

void Clock::reset_by(Cause cause) {
  cause_ |= static_cast<uint32_t>(cause);
  chip_.request_reset();
}

// It clears what other resets retain, but not the reasons.
void Clock::reset_pin_low() {
  cause_ = static_cast<uint32_t>(Cause::Pin);
  reg_(GPREGRET) = reg_(GPREGRET2) = 0;
}

void Clock::pin_detected() {
  if (system_off_) reset_by(Cause::SystemOff);
}

void Clock::input(std::string_view, uint32_t reg, uint32_t value) {
  if (reg != 0 || vbus_ == (value != 0)) return;
  vbus_ = value != 0;
  event(vbus_ ? USBDETECTED : USBREMOVED);
  if (vbus_) event(USBPWRRDY);
}

void Clock::on_reset() {
  // Power-on sets no reason; what isn't another part's doing is the core's
  // SYSRESETREQ.
  if (!power_on()) reg_(RESETREAS) |= cause_ != 0 ? cause_ : kSoftReset;
  cause_ = 0;
  hfxo_ready_ = lfrc_ready_ = lfclk_ready_ = calibrated_ = timer_out_ = kNever;
  hfxo_on_ = false;
  lfclk_ = {};
  lfclk_source_ = 0;
  system_off_ = false;
  // The regulator finds the cable's voltage anew: firmware that starts with a
  // reset, as Nordic's does to set the reset pin up, still gets told of it.
  if (vbus_) {
    event(USBDETECTED);
    event(USBPWRRDY);
  }
}

void Clock::on_state(StateIo& io) {
  io(hfxo_ready_, lfrc_ready_, lfclk_ready_, calibrated_, timer_out_, hfxo_on_, lfclk_, lfclk_source_, system_off_, vbus_, cause_);
}

}  // namespace costar::target::nrf
