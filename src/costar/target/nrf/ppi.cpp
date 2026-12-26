#include "costar/target/nrf/ppi.hpp"

#include <array>
#include <format>

namespace costar::target::nrf {

namespace {

enum : uint32_t { CHEN = 0x500, CHENSET = 0x504, CHENCLR = 0x508, EEP = 0x510, TEP = 0x514, CHG = 0x800, FORK_TEP = 0x910 };

struct Wired {
  uint32_t event, task;
};
constexpr uint32_t kRadio = 0x4000'1000, kTimer0 = 0x4000'8000, kRtc0 = 0x4000'B000, kCcmAar = 0x4000'F000;
// Channels 20 to 31.
constexpr std::array<Wired, 12> kWired{{
    {kTimer0 + 0x140, kRadio + 0x000},   // COMPARE[0] → TXEN
    {kTimer0 + 0x140, kRadio + 0x004},   // COMPARE[0] → RXEN
    {kTimer0 + 0x144, kRadio + 0x010},   // COMPARE[1] → DISABLE
    {kRadio + 0x128, kCcmAar + 0x000},   // BCMATCH → AAR START
    {kRadio + 0x100, kCcmAar + 0x000},   // READY → CCM KSGEN
    {kRadio + 0x104, kCcmAar + 0x004},   // ADDRESS → CCM CRYPT
    {kRadio + 0x104, kTimer0 + 0x044},   // ADDRESS → CAPTURE[1]
    {kRadio + 0x10C, kTimer0 + 0x048},   // END → CAPTURE[2]
    {kRtc0 + 0x140, kRadio + 0x000},     // COMPARE[0] → TXEN
    {kRtc0 + 0x140, kRadio + 0x004},     // COMPARE[0] → RXEN
    {kRtc0 + 0x140, kTimer0 + 0x00C},    // COMPARE[0] → CLEAR
    {kRtc0 + 0x140, kTimer0 + 0x000},    // COMPARE[0] → START
}};

}  // namespace

Ppi::Ppi(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec,
            {{0x000, "TASKS_CHG.EN", 0, kGroups, 8}, {0x004, "TASKS_CHG.DIS", 0, kGroups, 8},
             {CHEN, "CHEN"}, {CHENSET, "CHENSET"}, {CHENCLR, "CHENCLR"},
             {EEP, "CH.EEP", 0, kOwn, 8}, {TEP, "CH.TEP", 0, kOwn, 8},
             {CHG, "CHG", 0, kGroups}, {FORK_TEP, "FORK.TEP", 0, kChannels}}) {}

uint32_t Ppi::value(uint32_t reg) const { return reg == CHENSET || reg == CHENCLR ? reg_(CHEN) : reg_(reg); }

void Ppi::on_write(uint32_t reg, uint32_t value) {
  switch (reg) {
    case CHENSET: reg_(CHEN) |= value; break;
    case CHENCLR: reg_(CHEN) &= ~value; break;
    default: reg_(reg) = value;
  }
}

void Ppi::on_task(uint32_t task) {
  const uint32_t channels = reg_(CHG + 4 * (task / 8));
  if (task % 8 == 0) {
    reg_(CHEN) |= channels;
  } else {
    reg_(CHEN) &= ~channels;
  }
}

uint32_t Ppi::event_of(unsigned channel) const {
  return channel < kOwn ? reg_(EEP + 8 * channel) : kWired[channel - kOwn].event;
}

bool Ppi::is_connected(uint32_t address) const {
  for (uint32_t enabled = reg_(CHEN); enabled != 0; enabled &= enabled - 1) {
    if (event_of(static_cast<unsigned>(__builtin_ctz(enabled))) == address) return true;
  }
  return false;
}

void Ppi::event(uint32_t address) {
  // A channel that one of these tasks switches doesn't matter to this event.
  for (uint32_t enabled = reg_(CHEN); enabled != 0; enabled &= enabled - 1) {
    const auto channel = static_cast<unsigned>(__builtin_ctz(enabled));
    if (event_of(channel) != address) continue;
    start(channel < kOwn ? reg_(TEP + 8 * channel) : kWired[channel - kOwn].task);
    start(reg_(FORK_TEP + 4 * channel));
  }
}

void Ppi::start(uint32_t task_address) {
  if (task_address == 0) return;
  constexpr std::array<uint8_t, 4> kTrigger{1, 0, 0, 0};
  if (!chip_.dma_write(task_address, kTrigger)) {
    unsupported(std::format("a channel's task is at 0x{:08x}, where there is no peripheral", task_address));
  }
}

}  // namespace costar::target::nrf
