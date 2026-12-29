#include "costar/target/rp2040/pio.hpp"

#include <algorithm>
#include <format>
#include <memory>
#include <stdexcept>
#include <utility>

#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

namespace {

enum : uint32_t {
  CTRL = 0x000, FSTAT = 0x004, FDEBUG = 0x008, FLEVEL = 0x00C, TXF0 = 0x010, RXF0 = 0x020, IRQ = 0x030, IRQ_FORCE = 0x034,
  INPUT_SYNC_BYPASS = 0x038, DBG_PADOUT = 0x03C, DBG_PADOE = 0x040, DBG_CFGINFO = 0x044, INSTR_MEM0 = 0x048,
  SM0 = 0x0C8, INTR = 0x128, IRQ0_INTE = 0x12C, IRQ0_INTF = 0x130, IRQ0_INTS = 0x134, IRQ1_INTE = 0x138,
  IRQ1_INTF = 0x13C, IRQ1_INTS = 0x140,
};
// Within a state machine's registers:
enum : uint32_t { CLKDIV = 0x00, EXECCTRL = 0x04, SHIFTCTRL = 0x08, ADDR = 0x0C, INSTR = 0x10, PINCTRL = 0x14,
                 MACHINE_SIZE = 0x18 };

// Beside the instruction in Machine::latched: whether it came from SMn_INSTR, or from the program's EXEC.
constexpr uint32_t kFromRegister = bit(16), kFromProgram = bit(17);
constexpr unsigned kLookahead = 4096;
constexpr uint64_t kForever = uint64_t{1} << 62;

enum Operation : uint32_t { kJmp, kWait, kIn, kOut, kPushPull, kMov, kIrq, kSet };
enum Wait : uint32_t { kNothing, kStalls, kFlagCleared };  // kFlagCleared: IRQ WAIT has set its flag
// FDEBUG, for state machine 0
constexpr uint32_t kRxStall = bit(0), kRxUnder = bit(8), kTxOver = bit(16), kTxStall = bit(24);

Registers pio_table() {
  Registers all = {{CTRL, "CTRL", 0, 0xFFF}, {FSTAT, "FSTAT", 0x0F000F00, 0}, {FDEBUG, "FDEBUG", 0, 0, 0x0F0F0F0F},
                   {FLEVEL, "FLEVEL", 0, 0}, {IRQ, "IRQ", 0, 0, 0xFF}, {IRQ_FORCE, "IRQ_FORCE", 0, 0xFF},
                   {INPUT_SYNC_BYPASS, "INPUT_SYNC_BYPASS"}, {DBG_PADOUT, "DBG_PADOUT", 0, 0},
                   {DBG_PADOE, "DBG_PADOE", 0, 0}, {DBG_CFGINFO, "DBG_CFGINFO", 0x200404, 0}, {INTR, "INTR", 0, 0},
                   {IRQ0_INTE, "IRQ0_INTE", 0, 0xFFF}, {IRQ0_INTF, "IRQ0_INTF", 0, 0xFFF},
                   {IRQ0_INTS, "IRQ0_INTS", 0, 0}, {IRQ1_INTE, "IRQ1_INTE", 0, 0xFFF},
                   {IRQ1_INTF, "IRQ1_INTF", 0, 0xFFF}, {IRQ1_INTS, "IRQ1_INTS", 0, 0}};
  add_registers(all, 4, 4, {{TXF0, "TXF"}, {RXF0, "RXF", 0, 0}});
  add_registers(all, 32, 4, {{INSTR_MEM0, "INSTR_MEM", 0, 0xFFFF}});
  add_registers(all, 4, MACHINE_SIZE,
                {{SM0 + uint32_t{CLKDIV}, "SM#_CLKDIV", 0x10000, 0xFFFFFF00}, {SM0 + uint32_t{EXECCTRL}, "SM#_EXECCTRL", 0x1F000, 0x7FFFFF9F},
                 {SM0 + uint32_t{SHIFTCTRL}, "SM#_SHIFTCTRL", 0xC0000, 0xFFFF0000},
                 {SM0 + uint32_t{ADDR}, "SM#_ADDR", 0, 0},
                 {SM0 + uint32_t{INSTR}, "SM#_INSTR", 0, 0xFFFF}, {SM0 + uint32_t{PINCTRL}, "SM#_PINCTRL", 0x14000000}});
  return all;
}

uint32_t rotated_left(uint32_t value, unsigned by) {
  return by % 32 == 0 ? value : value << by % 32 | value >> (32 - by % 32);
}
uint32_t rotated_right(uint32_t value, unsigned by) { return rotated_left(value, 32 - by % 32); }
uint32_t low_bits(unsigned count) { return count >= 32 ? ~0u : (1u << count) - 1; }
uint32_t reversed(uint32_t value) {
  uint32_t result = 0;
  for (unsigned i = 0; i < 32; ++i) result = result << 1 | (value >> i & 1);
  return result;
}
// The pins that an instruction writes: `count` of them from `base` on.
void write_pins(uint32_t& pins, uint32_t base, uint32_t count, uint32_t data) {
  const uint32_t mask = rotated_left(low_bits(count), base);
  if (count > 0) pins = (pins & ~mask) | (rotated_left(data, base) & mask);
}
// Flag numbers with bit 4 are relative to the state machine's.
uint32_t flag_mask(uint32_t index, unsigned n) {
  return bit((index & 0x10) != 0 ? (index & 4) | ((index + n) & 3) : index & 7);
}
uint32_t operation(uint32_t instruction) { return instruction >> 13 & 7; }

}  // namespace

Pio::Pio(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec, pio_table()), index_(static_cast<unsigned>(param<int64_t>("index", 0))) {
  if (index_ > 1) throw std::invalid_argument(name() + ": index must be 0 or 1");
}

void Pio::connect() {
  gpio_ = &part<IoBank>("gpio");
  gpio_->add_listener(*this);
}

void Pio::on_reset() {
  program_ = {};
  block_ = {};
  for (Machine& machine : block_.machines) machine.osr_count = 32;
  has_future_ = false;
  first_cycle_ = 0;
  clock_ = {.start = chip_.now(), .hz = clocks().sys_hz()};
  inputs_ = {};
  inputs_[0].levels = gpio_->inputs();
  taken_in_ = 0;
  for (unsigned n = 0; n < kMachines; ++n) configure(n);
  shown_requests_ = ~visible(block_).requests;  // so that all are shown
  settle();
}

void Pio::block_state(StateIo& io, Block& block) {
  io(block.done, block.flags, block.levels, block.enabled, block.pad_levels, block.pad_enabled, block.debug);
  for (Machine& m : block.machines) {
    io(m.pc, m.x, m.y, m.isr, m.osr, m.isr_count, m.osr_count, m.latched, m.waits, m.parked, m.next, m.fraction, m.delayed);
    for (Fifo* const fifo : {&m.tx, &m.rx}) io(fifo->words, fifo->first, fifo->count);
  }
}

void Pio::on_state(StateIo& io) {
  io(program_, has_future_, shown_requests_, clock_.start, clock_.hz, first_cycle_, watches_, taken_in_);
  for (Input& input : inputs_) io(input.cycle, input.levels);
  block_state(io, block_);
  if (has_future_) block_state(io, future_);
  if (!io.restoring()) return;
  program_changed();
  for (unsigned n = 0; n < kMachines; ++n) configure(n);
}

void Pio::configure(unsigned n) {
  const uint32_t base = SM0 + n * MACHINE_SIZE;
  const uint32_t divider = reg_(base + CLKDIV) >> 8, exec = reg_(base + EXECCTRL), shift = reg_(base + SHIFTCTRL),
                 pins = reg_(base + PINCTRL);
  const auto threshold = [shift](unsigned low) { return bits(shift, low, 5) == 0 ? 32 : bits(shift, low, 5); };
  const bool joins_rx = (shift & bit(31)) != 0, joins_tx = (shift & bit(30)) != 0;
  config_[n] = {.divider = divider >> 8 == 0 ? (1u << 24) + divider : divider,
                .wrap_bottom = bits(exec, 7, 5), .wrap_top = bits(exec, 12, 5),
                .side_count = bits(pins, 29, 3), .side_base = bits(pins, 10, 5),
                .side_optional = (exec & bit(30)) != 0, .side_directions = (exec & bit(29)) != 0,
                .jump_pin = bits(exec, 24, 5), .status_select = bits(exec, 4, 1), .status_level = bits(exec, 0, 4),
                .inline_enable = (exec & bit(18)) != 0, .enable_bit = bits(exec, 19, 5),
                .in_base = bits(pins, 15, 5), .out_base = bits(pins, 0, 5), .out_count = std::min(bits(pins, 20, 6), 32u),
                .set_base = bits(pins, 5, 5), .set_count = std::min(bits(pins, 26, 3), 5u),
                .in_right = (shift & bit(18)) != 0, .out_right = (shift & bit(19)) != 0,
                .autopush = (shift & bit(16)) != 0, .autopull = (shift & bit(17)) != 0,
                .push_at = threshold(20), .pull_at = threshold(25),
                .tx_depth = joins_rx ? 0u : joins_tx ? 8u : 4u, .rx_depth = joins_tx ? 0u : joins_rx ? 8u : 4u,
                .on = (reg_(CTRL) >> n & 1) != 0};
}

// ── Time ──────────────────────────────────────────────────────────────

// The pins at the end of a cycle, of the last few.
uint32_t Pio::pins_in(uint64_t cycle) const {
  const auto then = std::ranges::find_if(inputs_, [cycle](const Input& input) { return input.cycle <= cycle; });
  return then == inputs_.end() ? inputs_.back().levels : then->levels;
}

// What an instruction in that cycle sees of them.
uint32_t Pio::inputs_at(uint64_t cycle) const {
  const uint32_t bypass = reg_(INPUT_SYNC_BYPASS);
  const auto before = [&](uint64_t cycles) { return pins_in(cycle - std::min(cycles, cycle)); };
  return (before(kBypassed) & bypass) | (before(kSynchronised) & ~bypass);
}

Pio::Visible Pio::visible(const Block& block) const {
  Visible all{.flags = block.flags & 0xF, .levels = block.pad_levels, .enabled = block.pad_enabled, .requests = 0};
  for (unsigned n = 0; n < kMachines; ++n) {
    const Machine& machine = block.machines[n];
    if (machine.tx.count < config_[n].tx_depth) all.requests |= bit(n);
    if (machine.rx.count > 0) all.requests |= bit(4 + n);
  }
  return all;
}

void Pio::advance(Machine& machine, const Config& config, uint64_t ticks) const {
  const uint64_t passed = machine.fraction + ticks * config.divider;
  machine.next += passed >> 8;
  machine.fraction = passed & 0xFF;
}

// Bring the machine's next cycle to its divider's first one after `cycle`: the
// divider goes on whatever the machine does.  How much later it was, in its cycles.
uint64_t Pio::to_first_tick(Machine& machine, const Config& config, uint64_t cycle) const {
  const uint64_t at = machine.next * 256 + machine.fraction, from = (cycle + 1) * 256;
  const uint64_t ticks = at >= from ? (at - from) / config.divider : 0;
  const uint64_t first = at >= from ? at - ticks * config.divider
                                    : at + (from - at + config.divider - 1) / config.divider * config.divider;
  machine.next = first / 256;
  machine.fraction = first % 256;
  return ticks;
}

void Pio::unpark(Block& block, uint64_t cycle) const {
  for (unsigned n = 0; n < kMachines; ++n) {
    Machine& machine = block.machines[n];
    if (machine.parked == 0) continue;
    machine.parked = 0;
    if (machine.next <= cycle) to_first_tick(machine, config_[n], cycle);
  }
}

// Take back what loops have counted in cycles after block.done: something may
// look at them before those come.
void Pio::uncount(Block& block) const {
  for (unsigned n = 0; n < kMachines; ++n) {
    Machine& machine = block.machines[n];
    const uint64_t times = std::exchange(machine.counted, 0);
    if (times == 0) continue;
    const uint32_t instruction = program_[machine.pc];
    const uint64_t each = (uint64_t{delay(n, instruction)} + 1) * config_[n].divider;
    const uint64_t at = machine.next * 256 + machine.fraction, from = (block.done + 1) * 256;
    if (at < from) continue;
    const uint64_t early = std::min(times, (at - from) / each);
    (bits(instruction, 5, 3) == 2 ? machine.x : machine.y) += static_cast<uint32_t>(early);
    machine.next = (at - early * each) / 256;
    machine.fraction = (at - early * each) % 256;
  }
}

// The machine's own instructions wait while it is off; what firmware writes to
// SMn_INSTR doesn't (CTRL.SM_ENABLE).
bool Pio::goes(unsigned n, const Machine& machine) const {
  return machine.parked == 0 && (config_[n].on || (machine.latched & kFromRegister) != 0);
}

// To the beginning of a later cycle: the pins get what was written before it.
void Pio::go_to(Block& block, uint64_t cycle) {
  if (cycle <= block.done) return;
  block.pad_levels = block.levels;
  block.pad_enabled = block.enabled;
  block.done = cycle;
}

bool Pio::run(Block& block, uint64_t until, bool ahead) const {
  const bool there_is_more = run_cycles(block, until, ahead);
  uncount(block);
  return there_is_more;
}

bool Pio::run_cycles(Block& block, uint64_t until, bool ahead) const {
  const Visible before = visible(block);
  for (unsigned steps = 0;; ++steps) {
    const bool pins_follow = block.pad_levels != block.levels || block.pad_enabled != block.enabled;
    uint64_t cycle = pins_follow ? block.done + 1 : kForever;
    for (unsigned n = 0; n < kMachines; ++n) {
      if (goes(n, block.machines[n])) cycle = std::min(cycle, block.machines[n].next);
    }
    if (ahead && cycle == kForever) return false;
    if (cycle > until) {
      go_to(block, until);
      return true;
    }
    if (ahead && steps >= kLookahead) return true;
    go_to(block, cycle);
    const uint32_t flags = block.flags;
    bool flags_changed = false;  // on the way: what one machine sets another may clear in the same cycle
    for (unsigned n = 0; n < kMachines; ++n) {
      const Machine& machine = block.machines[n];
      if (!goes(n, machine) || machine.next != cycle) continue;
      const uint32_t before_step = block.flags;
      step(block, n, cycle, until, flags);
      flags_changed |= block.flags != before_step;
    }
    if (flags_changed) unpark(block, cycle);
    if (ahead && visible(block) != before) return true;
  }
}

void Pio::catch_up() {
  const uint64_t now = cycle_now();
  if (now <= block_.done) return;
  if (has_future_ && now >= future_.done) {
    block_ = future_;
    has_future_ = false;
  }
  run(block_, now, /*ahead=*/false);
}

void Pio::plan() {
  future_ = block_;
  has_future_ = clock_.hz != 0 && run(future_, kForever, /*ahead=*/true);
  chip_.schedule(*this, has_future_ ? clock_.at(future_.done - first_cycle_) : kNever);
}

void Pio::publish() {
  const Visible now = visible(block_);
  gpio_->drive(index_ == 0 ? IoBank::kPio0 : IoBank::kPio1, now.levels, now.enabled);
  const uint32_t changed = now.requests ^ shown_requests_;
  shown_requests_ = now.requests;
  for (unsigned line = 0; line < 8; ++line) {
    if ((changed & bit(line)) != 0) set_dreq(line, (now.requests & bit(line)) != 0);
  }
  const uint32_t raw = value(INTR);
  set_irq(0, ((raw & reg_(IRQ0_INTE)) | reg_(IRQ0_INTF)) != 0);
  set_irq(1, ((raw & reg_(IRQ1_INTE)) | reg_(IRQ1_INTF)) != 0);
}

// Showing a pin or a request can come back as an input, or as DMA that reads
// or writes a FIFO: they change block_, and the outer call goes on from there.
void Pio::settle() {
  if (settling_) return;
  settling_ = true;
  Visible shown{};
  do {
    shown = visible(block_);
    publish();
  } while (shown != visible(block_));
  settling_ = false;
  watch_pins();
  plan();
}

void Pio::on_time() {
  catch_up();
  settle();
}

void Pio::clocks_changed() {
  if (held_in_reset() || clock_.hz == clocks().sys_hz()) return;
  take_in_pins();
  catch_up();
  first_cycle_ = cycle_now();
  clock_ = {.start = chip_.now(), .hz = clocks().sys_hz()};
  settle();
}

void Pio::pins_changed(uint32_t) {
  const uint32_t levels = gpio_->inputs();
  if (levels == inputs_[0].levels) return;
  if (held_in_reset()) {
    inputs_[0].levels = levels;
    return;
  }
  catch_up();
  const uint64_t cycle = cycle_now();
  if (inputs_[0].cycle != cycle) std::shift_right(inputs_.begin(), inputs_.end(), 1);
  inputs_[0] = {cycle, levels};
  unpark(block_, cycle);
  settle();
}

// While no machine can read pins, a PWM's edges don't come as changes.  This puts
// into inputs_ what those pins were in the last cycles, as far back as their wiring
// and the clock are what they were.
void Pio::take_in_pins() {
  if (clock_.hz == 0 || held_in_reset()) return;
  const uint64_t now = cycle_now(), since = std::exchange(taken_in_, now);
  const uint32_t pins = gpio_->untold_pins();
  catch_up();
  std::array<Input, kSynchronised + 1> all{};
  for (uint64_t back = 0; back < all.size(); ++back) {
    const uint64_t cycle = now - std::min(back, now);
    all[back] = {cycle, pins_in(cycle)};
    if (cycle < since) continue;
    const Time at = cycle == now ? chip_.now() : clock_.at(cycle + 1 - first_cycle_) - 1;
    all[back].levels = (all[back].levels & ~pins) | (gpio_->inputs(at) & pins);
  }
  inputs_ = all;
}

namespace {

bool reads_pins(uint32_t instruction) {
  const uint32_t field = bits(instruction, 5, 3);
  switch (operation(instruction)) {
    case kJmp: return field == 6;
    case kWait: return (field & 3) < 2;
    case kIn: return field == 0;
    case kMov: return bits(instruction, 0, 3) == 0;
    default: return false;
  }
}

// EXEC: another one, which can be any.
bool starts_another(uint32_t instruction) {
  const uint32_t field = bits(instruction, 5, 3);
  return (operation(instruction) == kMov && field == 4) || (operation(instruction) == kOut && field == 7);
}

}  // namespace

void Pio::program_changed() {
  program_may_read_ = std::ranges::any_of(program_, [](uint32_t i) { return reads_pins(i) || starts_another(i); });
}

// Before the next register is written.
bool Pio::may_read_pins() const {
  bool any_on = false;
  for (unsigned n = 0; n < kMachines; ++n) {
    const uint32_t latched = block_.machines[n].latched;
    if (latched != 0 && (config_[n].on || (latched & kFromRegister) != 0) &&
        (reads_pins(latched) || starts_another(latched))) {
      return true;
    }
    any_on |= config_[n].on;
  }
  return any_on && program_may_read_;
}

void Pio::watch_pins() {
  const bool may = may_read_pins();
  if (may == watches_) return;
  watches_ = may;
  gpio_->watch(index_ == 0 ? IoBank::kPio0 : IoBank::kPio1, may ? ~0u : 0);
}

// ── Instructions (datasheet 3.4) ──────────────────────────────────────

uint32_t Pio::delay(unsigned n, uint32_t instruction) const {
  return bits(instruction, 8, 5) & low_bits(5 - std::min(config_[n].side_count, 5u));
}

void Pio::side_set(Block& block, unsigned n, uint32_t instruction) const {
  const Config& config = config_[n];
  uint32_t count = std::min(config.side_count, 5u);
  if (count == 0) return;
  uint32_t data = bits(instruction, 8, 5) >> (5 - count);
  if (config.side_optional) {
    --count;
    if ((data >> count & 1) == 0) return;
    data &= low_bits(count);
  }
  write_pins(config.side_directions ? block.enabled : block.levels, config.side_base, count, data);
}

// Autopull fills an empty OSR as soon as there is data.
void Pio::refill(Machine& machine, const Config& config) const {
  if (!config.autopull || machine.osr_count < config.pull_at || machine.tx.count == 0) return;
  machine.osr = machine.tx.pop();
  machine.osr_count = 0;
}

bool Pio::step(Block& block, unsigned n, uint64_t cycle, uint64_t until, uint32_t flags_before) const {
  Machine& machine = block.machines[n];
  const Config& config = config_[n];
  const uint32_t latched = machine.latched;
  const uint32_t instruction = latched != 0 ? latched & 0xFFFF : program_[machine.pc];
  const uint32_t wait = (latched & kFromRegister) != 0 ? 0 : delay(n, instruction);
  machine.counted = 0;

  // A loop of one instruction that counts down goes in one piece.
  const uint32_t condition = bits(instruction, 5, 3);
  const bool counts = operation(instruction) == kJmp && (condition == 2 || condition == 4);
  if (counts && latched == 0 && bits(instruction, 0, 5) == machine.pc && config.side_count == 0) {
    uint32_t& counter = condition == 2 ? machine.x : machine.y;
    const uint64_t each = uint64_t{wait} + 1;
    const uint64_t fit = until >= kForever ? ~0u : (until - cycle) * 256 / config.divider / each;
    if (const uint64_t times = std::min<uint64_t>(counter, fit); times > 1) {
      counter -= static_cast<uint32_t>(times);
      machine.counted = times;
      refill(machine, config);
      advance(machine, config, times * each);
      return true;
    }
  }

  machine.latched = 0;
  const uint32_t waiting = machine.tx.count;
  const bool is_first_try = machine.waits == kNothing;
  bool jumped = false;
  const bool done = execute(block, n, cycle, instruction, flags_before, jumped);
  if (is_first_try) side_set(block, n, instruction);  // stalls don't repeat it (3.2.4)
  if (!done) {
    if (machine.waits == kNothing) machine.waits = kStalls;
    machine.latched = latched;
    if (operation(instruction) != kOut) refill(machine, config);  // which goes on while it waits
    advance(machine, config, 1);
    const bool pulled = machine.tx.count != waiting;  // it goes on in the next cycle
    machine.parked = !pulled && inputs_are_settled(cycle) ? 1 : 0;
    return false;
  }
  machine.waits = kNothing;
  if (operation(instruction) != kOut) refill(machine, config);
  if (latched == 0 && !jumped) machine.pc = machine.pc == config.wrap_top ? config.wrap_bottom : (machine.pc + 1) & 31;
  const bool goes_on_with_it = machine.latched != 0;  // EXEC: the delay is the other instruction's
  advance(machine, config, goes_on_with_it ? 1 : uint64_t{wait} + 1);
  return jumped;
}

bool Pio::execute(Block& block, unsigned n, uint64_t cycle, uint32_t instruction, uint32_t flags_before, bool& jumped) const {
  Machine& machine = block.machines[n];
  const Config& config = config_[n];
  const uint32_t field = bits(instruction, 5, 3), low = bits(instruction, 0, 5);
  const auto in_pins = [&] { return rotated_right(inputs_at(cycle), config.in_base); };
  switch (operation(instruction)) {
    case kJmp: {
      bool taken = true;
      switch (field) {
        case 1: taken = machine.x == 0; break;
        case 2: taken = machine.x-- != 0; break;
        case 3: taken = machine.y == 0; break;
        case 4: taken = machine.y-- != 0; break;
        case 5: taken = machine.x != machine.y; break;
        case 6: taken = (inputs_at(cycle) >> config.jump_pin & 1) != 0; break;
        case 7: taken = machine.osr_count < config.pull_at; break;
        default: break;
      }
      if (taken) machine.pc = low;
      jumped = taken;
      return true;
    }
    case kWait: {
      const bool wanted = (instruction & bit(7)) != 0;
      const uint32_t source = bits(instruction, 5, 2);
      if (source == 0) return ((inputs_at(cycle) >> low & 1) != 0) == wanted;
      if (source == 1) return ((in_pins() >> low & 1) != 0) == wanted;
      if (source == 3) return true;  // reserved
      const uint32_t flag = flag_mask(low, n);
      if (((flags_before & flag) != 0) != wanted) return false;
      if (wanted) block.flags &= ~flag;
      return true;
    }
    case kIn: {
      const uint32_t count = low == 0 ? 32 : low, shifted = std::min(machine.isr_count + count, 32u);
      const bool pushes = config.autopush && shifted >= config.push_at;
      if (pushes && machine.rx.count >= config.rx_depth) {
        block.debug |= kRxStall << n;
        return false;
      }
      uint32_t data = 0;
      switch (field) {
        case 0: data = in_pins(); break;
        case 1: data = machine.x; break;
        case 2: data = machine.y; break;
        case 6: data = machine.isr; break;
        case 7: data = machine.osr; break;
        default: break;
      }
      data &= low_bits(count);
      if (count == 32) {
        machine.isr = data;
      } else {
        machine.isr = config.in_right ? machine.isr >> count | data << (32 - count) : machine.isr << count | data;
      }
      machine.isr_count = shifted;
      if (pushes) {
        machine.rx.push(machine.isr);
        machine.isr = machine.isr_count = 0;
      }
      return true;
    }
    case kOut: return out(block, n, instruction, jumped);
    case kPushPull: {
      const bool conditional = (instruction & bit(6)) != 0, blocks = (instruction & bit(5)) != 0;
      if ((instruction & bit(7)) == 0) {
        if (conditional && machine.isr_count < config.push_at) return true;
        const bool full = machine.rx.count >= config.rx_depth;
        if (full) block.debug |= kRxStall << n;
        if (full && blocks) return false;
        if (!full) machine.rx.push(machine.isr);
        machine.isr = machine.isr_count = 0;
        return true;
      }
      if ((conditional || config.autopull) && machine.osr_count < config.pull_at) return true;
      if (machine.tx.count == 0) {
        if (blocks) {
          block.debug |= kTxStall << n;
          return false;
        }
        machine.osr = machine.x;
      } else {
        machine.osr = machine.tx.pop();
      }
      machine.osr_count = 0;
      return true;
    }
    case kMov: {
      uint32_t data = 0;
      switch (bits(instruction, 0, 3)) {
        case 0: data = in_pins(); break;
        case 1: data = machine.x; break;
        case 2: data = machine.y; break;
        case 5: {
          const uint32_t level = config.status_select == 0 ? machine.tx.count : machine.rx.count;
          data = level < config.status_level ? ~0u : 0;
          break;
        }
        case 6: data = machine.isr; break;
        case 7: data = machine.osr; break;
        default: break;
      }
      const uint32_t how = bits(instruction, 3, 2);
      if (how == 1) data = ~data;
      if (how == 2) data = reversed(data);
      switch (field) {
        case 0: write_pins(block.levels, config.out_base, config.out_count, data); break;
        case 1: machine.x = data; break;
        case 2: machine.y = data; break;
        case 4: machine.latched = (data & 0xFFFF) | kFromProgram; break;
        case 5:
          machine.pc = data & 31;
          jumped = true;
          break;
        case 6:
          machine.isr = data;
          machine.isr_count = 0;
          break;
        case 7:
          machine.osr = data;
          machine.osr_count = 0;
          break;
        default: break;
      }
      return true;
    }
    case kIrq: {
      const uint32_t flag = flag_mask(low, n);
      if (machine.waits == kFlagCleared) return (flags_before & flag) == 0;
      if ((instruction & bit(6)) != 0) {
        block.flags &= ~flag;
        return true;
      }
      block.flags |= flag;
      if ((instruction & bit(5)) == 0) return true;
      machine.waits = kFlagCleared;
      return false;
    }
    default:  // SET
      switch (field) {
        case 0: write_pins(block.levels, config.set_base, config.set_count, low); break;
        case 1: machine.x = low; break;
        case 2: machine.y = low; break;
        case 4: write_pins(block.enabled, config.set_base, config.set_count, low); break;
        default: break;
      }
      return true;
  }
}

bool Pio::out(Block& block, unsigned n, uint32_t instruction, bool& jumped) const {
  Machine& machine = block.machines[n];
  const Config& config = config_[n];
  if (config.autopull && machine.osr_count >= config.pull_at) {
    if (machine.tx.count == 0) {
      block.debug |= kTxStall << n;
    } else {
      refill(machine, config);  // which takes this cycle
    }
    return false;
  }
  const uint32_t low = bits(instruction, 0, 5), count = low == 0 ? 32 : low;
  uint32_t data = machine.osr;
  if (count < 32) {
    data = config.out_right ? machine.osr & low_bits(count) : machine.osr >> (32 - count);
    machine.osr = config.out_right ? machine.osr >> count : machine.osr << count;
  } else {
    machine.osr = 0;
  }
  machine.osr_count = std::min(machine.osr_count + count, 32u);
  const bool writes = !config.inline_enable || (data >> config.enable_bit & 1) != 0;
  switch (bits(instruction, 5, 3)) {
    case 0:
      if (writes) write_pins(block.levels, config.out_base, config.out_count, data);
      break;
    case 1: machine.x = data; break;
    case 2: machine.y = data; break;
    case 4:
      if (writes) write_pins(block.enabled, config.out_base, config.out_count, data);
      break;
    case 5:
      machine.pc = data & 31;
      jumped = true;
      break;
    case 6:
      machine.isr = data;
      machine.isr_count = count;
      break;
    case 7: machine.latched = (data & 0xFFFF) | kFromProgram; break;
    default: break;
  }
  refill(machine, config);
  return true;
}

// ── Registers ─────────────────────────────────────────────────────────

uint32_t Pio::on_read(uint32_t reg) {
  catch_up();
  const uint32_t result = value(reg);
  if (reg < RXF0 || reg >= IRQ) return result;
  const unsigned n = (reg - RXF0) / 4;
  Fifo& fifo = block_.machines[n].rx;
  if (fifo.count == 0) {
    block_.debug |= kRxUnder << n;
  } else {
    fifo.pop();
  }
  unpark(block_, block_.done);
  settle();
  return result;
}

uint32_t Pio::value(uint32_t reg) const {
  Block now = block_;
  if (cycle_now() > now.done && !held_in_reset()) run(now, cycle_now(), /*ahead=*/false);
  if (reg >= SM0 && reg < INTR) {
    const unsigned n = (reg - SM0) / MACHINE_SIZE;
    const Machine& machine = now.machines[n];
    switch ((reg - SM0) % MACHINE_SIZE) {
      case EXECCTRL: return reg_(reg) | ((machine.latched & kFromRegister) != 0 ? bit(31) : 0);
      case ADDR: return machine.pc;
      case INSTR: return program_[machine.pc];
      default: return reg_(reg);
    }
  }
  if (reg >= INSTR_MEM0 && reg < SM0) return program_[(reg - INSTR_MEM0) / 4];
  if (reg >= TXF0 && reg < RXF0) return 0;
  if (reg >= RXF0 && reg < IRQ) {
    const Fifo& fifo = now.machines[(reg - RXF0) / 4].rx;
    return fifo.count > 0 ? fifo.words[fifo.first] : 0;
  }
  const auto pending = [&] {
    const Visible seen = visible(now);
    return seen.requests >> 4 | (seen.requests & 0xF) << 4 | seen.flags << 8;
  };
  switch (reg) {
    case CTRL: return reg_(CTRL) & 0xF;
    case FSTAT:
    case FLEVEL: {
      uint32_t status = 0, levels = 0;
      for (unsigned n = 0; n < kMachines; ++n) {
        const uint32_t tx = now.machines[n].tx.count, rx = now.machines[n].rx.count;
        status |= ((rx >= config_[n].rx_depth ? bit(0) : 0) | (rx == 0 ? bit(8) : 0) | (tx >= config_[n].tx_depth ? bit(16) : 0) |
                   (tx == 0 ? bit(24) : 0))
                  << n;
        levels |= (tx | rx << 4) << 8 * n;
      }
      return reg == FSTAT ? status : levels;
    }
    case FDEBUG: return now.debug;
    case IRQ: return now.flags;
    case IRQ_FORCE: return 0;
    case DBG_PADOUT: return now.pad_levels;
    case DBG_PADOE: return now.pad_enabled;
    case INTR: return pending();
    case IRQ0_INTS: return (pending() & reg_(IRQ0_INTE)) | reg_(IRQ0_INTF);
    case IRQ1_INTS: return (pending() & reg_(IRQ1_INTE)) | reg_(IRQ1_INTF);
    default: return reg_(reg);
  }
}

void Pio::write_control(uint32_t value) {
  const uint64_t now = block_.done;
  const uint32_t started = value & ~reg_(CTRL) & 0xF;
  reg_(CTRL) = value & 0xF;
  for (unsigned n = 0; n < kMachines; ++n) {
    Machine& machine = block_.machines[n];
    const bool stopped = config_[n].on && (value & bit(n)) == 0;
    configure(n);
    if (stopped) machine.delayed = to_first_tick(machine, config_[n], now);
    if ((value & bit(4 + n)) != 0) {
      machine.isr = machine.isr_count = 0;
      machine.osr_count = 32;
      machine.latched = 0;
      machine.waits = kNothing;
      machine.parked = 0;
      machine.delayed = 0;
      to_first_tick(machine, config_[n], now);
    }
    if ((value & bit(8 + n)) != 0) {
      const uint64_t left = to_first_tick(machine, config_[n], now);
      machine.parked = 0;
      machine.next = now + 1;
      machine.fraction = 0;
      advance(machine, config_[n], left);
    }
    if ((started & bit(n)) != 0) {
      machine.parked = 0;
      to_first_tick(machine, config_[n], now);
      advance(machine, config_[n], std::exchange(machine.delayed, 0));
    }
    const bool sticky = (reg_(SM0 + n * MACHINE_SIZE + EXECCTRL) & bit(17)) != 0;
    if ((started & bit(n)) != 0 && sticky) unsupported("EXECCTRL.OUT_STICKY");
  }
}

// SMn_INSTR: at once, also while the machine is off, and without its delay; what
// stalls is tried again in the machine's own cycles.  Only that takes the latch from
// an instruction that EXEC has put there (3.5.7).
void Pio::force(unsigned n, uint32_t instruction) {
  if (reads_pins(instruction) && !watches_) take_in_pins();
  Machine& machine = block_.machines[n];
  const uint32_t of_program = (machine.latched & kFromProgram) != 0 ? machine.latched : 0;
  const uint64_t next = machine.next, now = block_.done;
  const uint32_t fraction = machine.fraction;
  const uint32_t waits = std::exchange(machine.waits, kNothing);
  machine.latched = instruction | kFromRegister;
  machine.parked = 0;
  const uint32_t flags = block_.flags;
  const bool jumped = step(block_, n, now, now, flags);
  if (machine.latched == 0) {  // it goes on with what it had, as far as that was, unless it has been sent away
    machine.latched = of_program;
    if (of_program != 0 || !jumped) machine.waits = waits;
  }
  machine.next = next;  // the machine's cycles go on as if nothing had been
  machine.fraction = fraction;
  if (next <= now) to_first_tick(machine, config_[n], now);
  if (block_.flags != flags) unpark(block_, now);
}

void Pio::write_machine(unsigned n, uint32_t reg, uint32_t value) {
  const uint32_t which = (reg - SM0) % MACHINE_SIZE;
  if (which == INSTR) return force(n, value & 0xFFFF);
  if (which == ADDR) return;
  Machine& machine = block_.machines[n];
  // A new divider counts from the present one's next cycle on.
  const uint64_t left = which == CLKDIV ? to_first_tick(machine, config_[n], block_.done) : 0;
  const uint32_t before = std::exchange(reg_(reg), value);
  if (which == SHIFTCTRL && ((before ^ value) >> 30) != 0) {  // joining the FIFOs empties them
    machine.tx.count = machine.rx.count = 0;
  }
  configure(n);
  if (which == CLKDIV) advance(machine, config_[n], left);
}

void Pio::on_write(uint32_t reg, uint32_t value) {
  catch_up();
  if (reg >= SM0 && reg < INTR) {
    write_machine((reg - SM0) / MACHINE_SIZE, reg, value);
  } else if (reg >= INSTR_MEM0 && reg < SM0) {
    program_[(reg - INSTR_MEM0) / 4] = value & 0xFFFF;
    program_changed();
  } else if (reg >= TXF0 && reg < RXF0) {
    const unsigned n = (reg - TXF0) / 4;
    Machine& machine = block_.machines[n];
    if (machine.tx.count >= config_[n].tx_depth) {
      block_.debug |= kTxOver << n;
    } else {
      machine.tx.push(value);
      if (config_[n].on && machine.waits == kNothing) refill(machine, config_[n]);
    }
  } else {
    switch (reg) {
      case CTRL: write_control(value); break;
      case FDEBUG: block_.debug &= ~value; break;
      case IRQ: block_.flags &= ~value; break;
      case IRQ_FORCE: block_.flags |= value & 0xFF; break;
      default: reg_(reg) = value;
    }
  }
  unpark(block_, block_.done);
  settle();
}

std::unique_ptr<Model> make_pio(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Pio>(chip, spec); }

}  // namespace costar::target::rp2040
