#include "costar/target/riscv/hart.hpp"
#include "costar/target/semihosting_memory.hpp"

#include <algorithm>
#include <bit>
#include <cstring>
#include <format>
#include <stdexcept>
#include <utility>

#include "costar/target/params.hpp"
#include "costar/target/riscv/follower.hpp"
#include "costar/target/translate/riscv_frontend.hpp"

namespace costar::target::riscv {

static_assert(std::endian::native == std::endian::little, "guest memory is read with the host's loads");

namespace {

constexpr uint32_t page_of(uint32_t address) { return address & ~(Bus::kPageSize - 1); }
constexpr uint32_t offset_of(uint32_t address) { return address & (Bus::kPageSize - 1); }

uint16_t halfword_at(const uint8_t* memory) {
  uint16_t value;
  std::memcpy(&value, memory, sizeof value);
  return value;
}

// The branch that a slot with kWaitingHere is, whose `rm` says which.
Insn plain_branch(const Insn& slot) {
  Insn branch = slot;
  branch.op = static_cast<Op>(slot.rm);
  return branch;
}

// "exception 2 (illegal instruction 0x30305073, CSR 0x303)"
std::string describe(uint32_t cause, uint32_t value) {
  switch (static_cast<Cause>(cause)) {
    case Cause::FetchMisaligned: return std::format("exception {} (jump to misaligned 0x{:08x})", cause, value);
    case Cause::FetchFault: return std::format("exception {} (no code at 0x{:08x})", cause, value);
    case Cause::IllegalInstruction: {
      constexpr uint32_t kSystem = 0x73;
      const bool csr = (value & 0x7F) == kSystem && (value >> 12 & 3) != 0;
      return std::format("exception {} (illegal instruction 0x{:08x}{})", cause, value,
                         csr ? std::format(", CSR 0x{:03x}", value >> 20) : "");
    }
    case Cause::Breakpoint: return std::format("exception {} (EBREAK)", cause);
    case Cause::LoadMisaligned: return std::format("exception {} (misaligned load from 0x{:08x})", cause, value);
    case Cause::LoadFault: return std::format("exception {} (load from 0x{:08x})", cause, value);
    case Cause::StoreMisaligned: return std::format("exception {} (misaligned store to 0x{:08x})", cause, value);
    case Cause::StoreFault: return std::format("exception {} (store to 0x{:08x})", cause, value);
    case Cause::EcallFromUser:
    case Cause::EcallFromMachine: return std::format("exception {} (ECALL)", cause);
  }
  return std::format("exception {}", cause);
}

}  // namespace

// ── Construction and reset ────────────────────────────────────────────

Hart::Hart(Chip& chip, Bus& bus, const CoreSpec& spec, std::string_view default_isa)
    : chip_(chip),
      bus_(bus),
      isa_([&] {
        ParamReader params(spec.params, "core " + spec.type);
        Isa isa = parse_isa(params.get<std::string>("isa", std::string(default_isa)));
        isa.user = params.get<bool>("user_mode", true);
        return isa;
      }()),
      pmp_([&] {
        ParamReader params(spec.params, "core " + spec.type);
        return Pmp(params.number("pmp_regions", 16), params.number("pmp_granule", 4));
      }()),
      semihosting_(chip, bus) {
  ParamReader params(spec.params, "core " + spec.type);
  for (const char* read_above : {"isa", "user_mode", "pmp_regions", "pmp_granule"}) params.known(read_above);
  misaligned_allowed_ = params.get<bool>("misaligned", false);
  legacy_delegation_ = params.get<bool>("legacy_delegation", false);
  time_csr_ = params.get<bool>("time_csr", true);
  semihosting_enabled_ = params.get<bool>("semihosting", true);
  mvendorid_ = params.number("mvendorid", 0);
  marchid_ = params.number("marchid", 0);
  mimpid_ = params.number("mimpid", 0);
  mhartid_ = params.number("mhartid", 0);
  const uint32_t own_interrupts = params.number("xh3irq", 0), priority_bits = params.number("xh3irq_priority_bits", 4);
  if (own_interrupts != 0 && isa_.xvexriscv) {
    throw std::invalid_argument("core " + spec.type + ": xh3irq and xvexriscv belong to different cores");
  }
  if (own_interrupts != 0) hazard3_irqs_.emplace(own_interrupts, priority_bits);
  params.finish();

  name_registers();
  alone_[1].op = alone_[2].op = kEndOfPage;
  bus_.on_change([this](uint32_t address, uint32_t size) { memory_changed(address, size); });
}

// The other parts are reset first and drive their lines then, so this has to
// have happened by the time the first line changes.
void Hart::find_controllers() {
  controllers_found_ = true;
  timer_ = nullptr;
  controller_ = nullptr;
  clic_ = nullptr;
  for (const char* name : {"clint", "plic", "clic"}) {
    Peripheral* part = chip_.find(name);
    if (clic_ == nullptr) clic_ = dynamic_cast<Clic*>(part);
    if (timer_ == nullptr) timer_ = dynamic_cast<Timer*>(part);
    if (controller_ == nullptr) controller_ = dynamic_cast<InterruptController*>(part);
  }
}

void Hart::reset(uint32_t entry) {
  find_controllers();
  state_ = {};
  state_.pc = entry;
  state_.mstatus = isa_.user ? 0 : mstatus::kMpp;
  asleep_ = false;
  forget_loops();
  not_retired_ = cycles_ = 0;
  // The lines themselves are the other parts' business.
  mie_ = mtvec_ = mscratch_ = mepc_ = mcause_ = mtval_ = mcounteren_ = menvcfg_ = 0;
  clic_state_ = {};
  if (hazard3_irqs_) hazard3_irqs_->reset();
  vex_interrupts_.mask = 0;
  andes_ = {};
  mcycle_ = minstret_ = {};
  interrupted_ = {};
  repeated_ = {};
  pmp_.reset();
  semihosting_.reset();
  set_privilege(Privilege::Machine);
  flush_tlbs();
  interrupts_changed();
  request_stop();
}

// ── Running ───────────────────────────────────────────────────────────

void Hart::run(uint64_t budget) {
  limit_ = budget > UINT64_MAX - cycles_ ? UINT64_MAX : cycles_ + budget;
  stop_requested_ = false;
  // Only if it is still set: a debugger may have taken it away to step over it.
  if (at_breakpoint_ && !watch_hit_ && breakpoints_.contains(state_.pc)) passed_breakpoint_ = state_.pc;
  at_breakpoint_ = false;
  watch_hit_.reset();
  watched_.clear();
  while (cycles_ < limit_ && !asleep_ && !stop_requested_ && !at_breakpoint_) {
    leave_ = false;
    if (interrupt_ready()) {
      stop_recording();
      waiting_ = nullptr;
      take_interrupt();
      if (exceptions_ != nullptr) report_entry();
      if (stop_requested_) break;  // before the handler's first instruction
    }
    if (waiting_ != nullptr) go_round();
    if (recording_ != nullptr) {
      follow();
      continue;
    }
    if (observer_ == nullptr) {
      interpret<false>();
    } else {
      interpret<true>();
    }
  }
  stop_recording();
}

void Hart::skip(uint64_t count) {
  cycles_ += count;
  not_retired_ += count;
  if (exceptions_ != nullptr) exceptions_->slept(count);
}

// What ops.hpp needs from its surroundings.  It is a local variable of
// interpret(): `left` and `pc` stay in registers, and are written to the hart
// only for what can't be done here.
struct Hart::Env {
  Hart& hart;
  uint64_t left;  // instructions until limit_, this one included
  uint32_t pc;    // of this instruction

  Hart& slowly() {
    hart.cycles_ = hart.limit_ - left;
    hart.state_.pc = pc;
    return hart;
  }

  // One comparison finds that the address is in the entry's page and aligned.
  template <class T>
  static uint32_t tag(uint32_t address) {
    return address & (Tlb::kPageMask | (sizeof(T) - 1));
  }

  template <class T>
  COSTAR_RISCV_INLINE Next load(uint32_t address, uint32_t& value, int more = 0) {
    const Tlb::Entry& entry = hart.data_tlb_->at(address);
    if (entry.read == tag<T>(address)) [[likely]] {
      T direct;
      std::memcpy(&direct, entry.memory + offset_of(address), sizeof direct);
      value = direct;
      return Next::Sequential;
    }
    uint32_t slow = 0;
    const Next next = slowly().load_slowly(address, sizeof(T), slow, more);
    value = slow;
    return next;
  }

  template <class T>
  COSTAR_RISCV_INLINE Next store(uint32_t address, uint32_t value, int more = 0) {
    const Tlb::Entry& entry = hart.data_tlb_->at(address);
    if (entry.write == tag<T>(address)) [[likely]] {
      const T direct = static_cast<T>(value);
      std::memcpy(entry.memory + offset_of(address), &direct, sizeof direct);
      return Next::Sequential;
    }
    return slowly().store_slowly(address, sizeof(T), value, more);
  }

  template <class F>
  COSTAR_RISCV_INLINE Next atomic(uint32_t address, uint32_t& old, F update) {
    const Tlb::Entry& entry = hart.data_tlb_->at(address);
    if (entry.write == tag<uint32_t>(address) && entry.read == entry.write) [[likely]] {
      uint8_t* word = entry.memory + offset_of(address);
      uint32_t before;
      std::memcpy(&before, word, sizeof before);
      const uint32_t after = update(before);
      std::memcpy(word, &after, sizeof after);
      old = before;
      return Next::Sequential;
    }
    uint32_t before = 0;
    const Next loaded = slowly().load_for_atomic(address, before);
    if (loaded == Next::Trap) return loaded;
    old = before;
    return slowly().store_slowly(address, sizeof(uint32_t), update(before));
  }

  Next raise(Cause cause, uint32_t value) { return hart.raise(cause, value); }
  Next illegal(const Insn& insn) { return hart.raise(Cause::IllegalInstruction, insn.bits); }
  bool misaligned_target(uint32_t address) const { return (address & 2) != 0 && !hart.isa_.zca; }
  Next csr(const Insn& insn, uint32_t operand, CsrOp op, bool writes) {
    return slowly().access_csr(insn, operand, op, writes);
  }
  void reserved(uint32_t address) { hart.bus_.reserve(address, 4); }
  bool claim_reservation() { return slowly().bus_.claim_reservation(); }
  bool reservation_lost() const { return hart.bus_.reservation_lost(); }
  bool held() const { return hart.bus_.held() != Bus::Held::No; }
  Next mret() { return slowly().return_from_trap(); }
  Next wfi() { return slowly().wait_for_interrupt(); }
  Next ecall() {
    const bool user = hart.privilege_ == Privilege::User;
    return hart.raise(user ? Cause::EcallFromUser : Cause::EcallFromMachine, 0);
  }
  Next ebreak(uint32_t pc) { return slowly().environment_break(pc); }
  Next fence_i() { return Next::Sequential; }  // the code cache follows every store
};

// Executes until leave_, limit_ or a breakpoint.  Each operation jumps straight
// to the next one, which lets the host predict them apart.
template <bool kObserved>
void Hart::interpret() {
  static const void* const kLabels[kInterpreterOps] = {
#define COSTAR_RISCV_OP(name) &&execute_##name,
      COSTAR_RISCV_OPS(COSTAR_RISCV_OP)
#undef COSTAR_RISCV_OP
          &&decode_first,
      &&next_page, &&breakpoint, &&translated, &&waiting};

  Env env{*this, limit_ - cycles_, state_.pc};
  uint32_t& pc = env.pc;
  uint32_t length;
  const Insn* insn;
  Next next;

  const auto is_taken = [this](const Insn& i) {
    const uint32_t a = state_.x[i.rs1], b = state_.x[i.rs2];
    switch (i.op) {
      case Op::Beq: return a == b;
      case Op::Bne: return a != b;
      case Op::Blt: return static_cast<int32_t>(a) < static_cast<int32_t>(b);
      case Op::Bge: return static_cast<int32_t>(a) >= static_cast<int32_t>(b);
      case Op::Bltu: return a < b;
      default: return a >= b;
    }
  };
  const auto observe = [&](uint32_t continues_at) {
    if constexpr (kObserved) {
      cycles_ = limit_ - env.left;
      observer_->executed(pc, continues_at);
    }
  };

#define COSTAR_RISCV_DISPATCH()                         \
  do {                                                  \
    if (env.left == 0) goto finish;                     \
    goto* kLabels[static_cast<uint8_t>(insn->op)];      \
  } while (false)
#define COSTAR_RISCV_GO_TO_PC()                                                      \
  do {                                                                               \
    const Tlb::Entry& entry = fetch_tlb_->at(pc);                                    \
    if (entry.execute != page_of(pc)) goto look_up;                                  \
    insn = entry.code + offset_of(pc) / 2;                                           \
    COSTAR_RISCV_DISPATCH();                                                         \
  } while (false)

  COSTAR_RISCV_GO_TO_PC();

look_up:
  insn = find_code(pc);
  if (insn == nullptr) goto fetch_failed;
  COSTAR_RISCV_DISPATCH();
decode_first:
  insn = decode_here(pc);
  if (insn == nullptr) goto fetch_failed;
  COSTAR_RISCV_DISPATCH();
next_page:
  COSTAR_RISCV_GO_TO_PC();
breakpoint:
  if (passed_breakpoint_ == pc) {
    insn = decode_alone(pc);
    if (insn == nullptr) goto fetch_failed;
    COSTAR_RISCV_DISPATCH();
  }
  at_breakpoint_ = true;
  goto finish;
translated:
  if (!tier_stale_ || prepare_tier()) {
    env.slowly();
    const translate::Exit out = tier_->run(pc, env.left);
    const bool executed = out.left != env.left;
    env.left = out.left;
    pc = static_cast<uint32_t>(out.where);
    if ((out.where & translate::kTrapped) != 0) {
      next = Next::Trap;
      length = 0;
      goto leave;
    }
    if ((out.where & translate::kLeave) != 0) goto finish;
    if ((out.where & translate::kWaits) != 0) {
      env.slowly();
      met_long_loop(tier_->context());
      if (waiting_ != nullptr) goto finish;
    }
    if (executed) COSTAR_RISCV_GO_TO_PC();
  }
  // It doesn't run now, or needs more cycles than are left.
  alone_[0] = decode(insn->bits, isa_);
  if (!tier_->enters(pc)) code_.forget(pc);
  insn = &alone_[0];
  COSTAR_RISCV_DISPATCH();

waiting: {
  const Insn branch = plain_branch(*insn);
  if (!is_taken(branch)) {
    --env.left;
    pc += branch.length;
    insn += branch.length / 2;
    COSTAR_RISCV_DISPATCH();
  }
  const uint32_t at = pc;
  --env.left;
  pc += static_cast<uint32_t>(branch.imm);
  env.slowly();
  if (env.left != 0 && met_loop(at)) return;
  if (met_loops_.is_hopeless(at)) const_cast<Insn*>(insn)->op = branch.op;
  COSTAR_RISCV_GO_TO_PC();
}

#define COSTAR_RISCV_OP(name)                                    \
  execute_##name : {                                             \
    length = insn->length;                                       \
    next = ops::name(state_, *insn, pc, env);                    \
    if (next == Next::Sequential) [[likely]] {                   \
      --env.left;                                                \
      observe(pc + length);                                      \
      pc += length;                                              \
      insn += length / 2;                                        \
      COSTAR_RISCV_DISPATCH();                                   \
    }                                                            \
    if (next == Next::Jump) {                                    \
      --env.left;                                                \
      observe(state_.pc);                                        \
      pc = state_.pc;                                            \
      COSTAR_RISCV_GO_TO_PC();                                   \
    }                                                            \
    goto leave;                                                  \
  }
  COSTAR_RISCV_OPS(COSTAR_RISCV_OP)
#undef COSTAR_RISCV_OP

leave:
  --env.left;
  cycles_ = limit_ - env.left;
  if (next == Next::Trap) {
    take_exception(pc);
  } else if (next == Next::Leave) {
    state_.pc = pc + length;
  }
  if (bus_.held() == Bus::Held::No) observe(state_.pc);
  return;

fetch_failed:
  --env.left;
  cycles_ = limit_ - env.left;
  take_exception(pc);
  return;

finish:
  env.slowly();
#undef COSTAR_RISCV_DISPATCH
#undef COSTAR_RISCV_GO_TO_PC
}

template void Hart::interpret<false>();

// ── Instructions ──────────────────────────────────────────────────────

bool Hart::executable(uint32_t address) {
  constexpr uint32_t kParcel = 2;
  const bool there = bus_.fetch(address, kParcel) != nullptr;
  if (there && pmp_.allows(address, kParcel, kExecute, privilege_)) return true;
  raise(Cause::FetchFault, address);
  return false;
}

// The slot of the instruction at `pc`, decoded or not; nullptr if it can't be
// executed, with the exception raised.
const Insn* Hart::find_code(uint32_t pc) {
  const uint32_t page = page_of(pc);
  const uint8_t* memory = bus_.fetch(page, Bus::kPageSize);
  const std::optional<uint8_t> permissions = pmp_.uniform_permissions(page, Bus::kPageSize, privilege_);
  const bool whole_page = memory != nullptr && permissions && (*permissions & kExecute) != 0;
  if (!whole_page) return decode_alone(pc);
  CodePage& code = code_page(page, memory);
  Tlb::Entry& entry = fetch_tlb_->claim(page, const_cast<uint8_t*>(memory));
  entry.execute = page;
  entry.code = code.slots.data();
  return &code.slots[offset_of(pc) / 2];
}

CodePage& Hart::code_page(uint32_t page, const uint8_t* memory) {
  if (!code_.holds(memory)) {  // stores to it must be noticed from now on
    bus_.holds_code(page);
    for (Tlb& tlb : tlbs_) {
      for (Tlb::Entry& entry : tlb.entries) {
        if (entry.memory == memory) entry.write = Tlb::kNothing;
      }
    }
    if (tier_) {
      tier_->hold(memory);
      allow_nothing_yet();
    }
  }
  return code_.page(page, memory);
}

const Insn* Hart::decode_here(uint32_t pc) {
  const uint8_t* memory = bus_.fetch(page_of(pc), Bus::kPageSize);
  if (memory == nullptr) return decode_alone(pc);
  const uint32_t offset = offset_of(pc);
  uint32_t bits = halfword_at(memory + offset);
  if (instruction_length(bits) == 4) {
    if (offset + 4 > Bus::kPageSize) return decode_alone(pc);
    bits |= uint32_t{halfword_at(memory + offset + 2)} << 16;
  }
  Insn& slot = code_page(page_of(pc), memory).slots[offset / 2];
  slot = decode(bits, isa_);
  if (skips_loops_ && observer_ == nullptr && closes_waiting_loop(slot, pc, memory)) {
    slot.rm = static_cast<uint8_t>(slot.op);
    slot.op = kWaitingHere;
  }
  if (tier_ && observer_ == nullptr && tier_->enters(pc)) slot.op = kTranslatedHere;
  if (breakpoints_.contains(pc)) slot.op = kBreakpointHere;
  return &slot;
}

// Whether `insn` branches back a little, over instructions that only count or
// wait.  `memory` is what is on its page.
bool Hart::closes_waiting_loop(const Insn& insn, uint32_t pc, const uint8_t* memory) const {
  constexpr int32_t kLongest = 64;  // bytes
  const bool goes_back = insn.op >= Op::Beq && insn.op <= Op::Bgeu && insn.imm < 0 && insn.imm >= -kLongest;
  const uint32_t start = pc + static_cast<uint32_t>(insn.imm);
  if (!goes_back || page_of(start) != page_of(pc) || start % (isa_.zca ? 2 : 4) != 0) return false;
  return may_wait(isa_, start, pc, memory + offset_of(start));
}

// For an instruction in two pages, or one in a page that is executable only in
// part, if at all.  It is decoded again each time.
const Insn* Hart::decode_alone(uint32_t pc) {
  if (!executable(pc)) return nullptr;
  uint32_t bits = halfword_at(bus_.fetch(pc, 2));
  if (instruction_length(bits) == 4) {
    if (!executable(pc + 2)) return nullptr;
    bits |= uint32_t{halfword_at(bus_.fetch(pc + 2, 2))} << 16;
  }
  alone_[0] = decode(bits, isa_);
  if (breakpoints_.contains(pc)) {
    if (passed_breakpoint_ != pc) alone_[0].op = kBreakpointHere;
    passed_breakpoint_.reset();
  }
  return &alone_[0];
}

// ── Memory ────────────────────────────────────────────────────────────

Hart::Tlb::Entry& Hart::Tlb::claim(uint32_t page, uint8_t* memory) {
  Entry& entry = at(page);
  if (entry.page != page || entry.memory != memory) entry = {.page = page, .memory = memory};
  return entry;
}

void Hart::flush_tlbs() {
  ++protection_version_;
  for (Tlb& tlb : tlbs_) tlb.entries.fill({});
  allow_nothing_yet();
}

// Let further accesses to the page go straight to memory, if nothing there
// needs looking at, or to its peripherals without asking the PMP.
void Hart::cache_data_page(uint32_t address, Access access) {
  const uint32_t page = page_of(address);
  uint8_t* memory = access == kWrite ? bus_.direct_write(page, Bus::kPageSize)
                                     : const_cast<uint8_t*>(bus_.direct_read(page, Bus::kPageSize));
  if (access == kWrite && memory != nullptr && (code_.holds(memory) || (tier_ && tier_->holds(memory)))) return;
  const std::optional<uint8_t> permissions = pmp_.uniform_permissions(page, Bus::kPageSize, data_privilege_);
  if (!permissions || (*permissions & access) == 0) return;
  // Read-only memory has no `memory` for stores, but those fault on the bus.
  if (memory == nullptr) {
    if (bus_.direct_read(page, Bus::kPageSize) != nullptr) return;
    Tlb::Entry& device = data_tlb_->claim(page, nullptr);
    (access == kWrite ? device.device_write : device.device_read) = page;
    return;
  }
  for (const Watched& watched : watchpoints_) {
    if (watched.address < uint64_t{page} + Bus::kPageSize && page < uint64_t{watched.address} + watched.size) return;
  }
  Tlb::Entry& entry = data_tlb_->claim(page, memory);
  (access == kWrite ? entry.write : entry.read) = page;
}

// Where the PMP forbids part of a load or store.  A misaligned one that
// crosses a 4 KiB boundary is two accesses to it, as in QEMU and Sail.
std::optional<uint32_t> Hart::forbidden_part(uint32_t address, unsigned width, Access access) const {
  constexpr uint32_t kBoundary = 4096;
  const unsigned first = std::min<unsigned>(width, kBoundary - address % kBoundary);
  if (!pmp_.allows(address, first, access, data_privilege_)) return address;
  const uint32_t second = address + first;
  if (first < width && !pmp_.allows(second, width - first, access, data_privilege_)) return second;
  return std::nullopt;
}

// Whether an instruction may make all of its accesses, or has to be held: this
// one, and `more` words after it, or before it if that is negative.
bool Hart::claim(uint32_t address, unsigned width, int more, bool write) {
  const auto words = static_cast<uint32_t>(more < 0 ? -more : more);
  return bus_.claim(more < 0 ? address - 4 * words : address, width + 4 * words, write);
}

Next Hart::load_slowly(uint32_t address, unsigned width, uint32_t& value, int more) {
  if (address % width != 0 && !misaligned_allowed()) return raise(Cause::LoadMisaligned, address);
  const uint32_t aligned_page = address & (Tlb::kPageMask | (width - 1));
  const bool at_device = data_tlb_->at(address).device_read == aligned_page;
  if (!at_device) {
    const std::optional<uint32_t> forbidden = forbidden_part(address, width, kRead);
    if (forbidden) return raise(Cause::LoadFault, *forbidden);
  }
  if (more != 0 && !claim(address, width, more, false)) return Next::Trap;
  if (!bus_.read(address, width, value)) return raise(Cause::LoadFault, address);
  check_watchpoints(address, width, Watch::Read);
  if (!at_device) cache_data_page(address, kRead);
  if (skips_loops_ && bus_.direct_read(address, 1) == nullptr) met_loop(state_.pc);
  return leave_ ? Next::Leave : Next::Sequential;
}

Next Hart::load_for_atomic(uint32_t address, uint32_t& value) {
  constexpr unsigned kWidth = 4;
  const bool allowed = pmp_.allows(address, kWidth, kRead, data_privilege_) &&
                       pmp_.allows(address, kWidth, kWrite, data_privilege_);
  if (allowed && !bus_.claim(address, kWidth, true)) return Next::Trap;  // before the read
  if (!allowed || !bus_.read(address, kWidth, value)) return raise(Cause::StoreFault, address);
  check_watchpoints(address, kWidth, Watch::Read);
  cache_data_page(address, kRead);
  return Next::Sequential;
}

Next Hart::store_slowly(uint32_t address, unsigned width, uint32_t value, int more) {
  if (address % width != 0 && !misaligned_allowed()) return raise(Cause::StoreMisaligned, address);
  const uint32_t aligned_page = address & (Tlb::kPageMask | (width - 1));
  const bool at_device = data_tlb_->at(address).device_write == aligned_page;
  if (!at_device) {
    const std::optional<uint32_t> forbidden = forbidden_part(address, width, kWrite);
    if (forbidden) return raise(Cause::StoreFault, *forbidden);
  }
  if (more != 0 && !claim(address, width, more, true)) return Next::Trap;
  storing_ = true;
  const bool stored = bus_.write(address, width, value);
  storing_ = false;
  if (!stored) return raise(Cause::StoreFault, address);
  check_watchpoints(address, width, Watch::Write);
  if (!at_device) cache_data_page(address, kWrite);
  return leave_ ? Next::Leave : Next::Sequential;
}

// By the bus: its write() (ours included), load(), or a new alias.
void Hart::memory_changed(uint32_t address, uint32_t size) {
  const uint64_t end = uint64_t{address} + size;
  for (uint64_t at = address; at < end;) {
    const uint32_t page = page_of(static_cast<uint32_t>(at));
    const auto part = static_cast<uint32_t>(std::min(end, uint64_t{page} + Bus::kPageSize) - at);
    const uint8_t* memory = bus_.fetch(page, Bus::kPageSize);
    if (!bus_.only_shown() && (code_.holds(memory) || code_.is_other_at(page, memory))) ++code_version_;
    code_.remapped(page, memory);
    for (Tlb& tlb : tlbs_) {
      Tlb::Entry& entry = tlb.at(page);
      if (entry.page == page && (entry.memory != memory || bus_.only_shown())) entry = {};
    }
    if (memory != nullptr) code_.written(memory, offset_of(static_cast<uint32_t>(at)), part);
    if (tier_ && tier_->remapped(page, memory)) {
      allow_nothing_yet();
      leave_ = true;
    }
    if (tier_ && memory != nullptr && tier_->written(memory + offset_of(static_cast<uint32_t>(at)), part)) leave_ = true;
    at += part;
  }
  // Whether our own stores come through here depends on the caches, so they
  // must leave the reservation alone.  Those of a core that is ahead come too
  // early: with several, SC.W asks the bus.
  const bool breaks_reservation = !storing_ && !bus_.shared() && state_.reservation < end && address < uint64_t{state_.reservation} + 4;
  if (breaks_reservation) state_.reservation = State::kNoReservation;
}

// ── Translated code ───────────────────────────────────────────────────

std::shared_ptr<const translate::Frontend> Hart::translator() const {
  return std::make_shared<translate::RiscvFrontend>(isa_);
}

void Hart::use(std::shared_ptr<const translate::Library> library) {
  tier_ = std::make_unique<translate::Tier>(bus_, std::move(library));
  translate::Context& context = tier_->context();
  context.state = &state_;
  context.core = this;
  context.load = &Hart::load_for_tier;
  context.store = &Hart::store_for_tier;
  context.execute = &Hart::execute_for_tier;
  context.raise = [](translate::Context& c, uint32_t cause, uint32_t value) {
    hart_of(c).raise(static_cast<Cause>(cause), value);
  };
  for (const uint32_t address : breakpoints_) tier_->set_breakpoint(address, true);
  code_.forget_all();
  flush_tlbs();
}

void Hart::allow_nothing_yet() {
  tier_stale_ = true;
  for (DirectMemory& memory : direct_memory_) memory.known = false;
  code_allowed_ = {};
}

// Finds out what translated code may do in this privilege mode.  False: not
// even run.
bool Hart::prepare_tier() {
  const auto allows = [&](uint8_t access, Privilege privilege) {
    return [this, access, privilege](uint32_t address) -> translate::Tier::Answer {
      // By naturally aligned blocks, the largest that the PMP treats alike.
      uint32_t size = 0x8000'0000;
      while (size > Bus::kPageSize && (address % size != 0 || !pmp_.uniform_permissions(address, size, privilege))) size /= 2;
      const std::optional<uint8_t> permissions = pmp_.uniform_permissions(address, size, privilege);
      return {permissions && (*permissions & access) == access, address + (size - 1)};
    };
  };
  std::optional<bool>& code_allowed = code_allowed_[privilege_ == Privilege::Machine];
  if (!code_allowed) code_allowed = tier_->may_run(allows(kExecute, privilege_));
  DirectMemory& memory = direct_memory_[data_privilege_ == Privilege::Machine];
  if (!memory.known) {
    memory = {};
    memory.known = true;
    if (watchpoints_.empty()) {
      memory.ram = tier_->window_for_stores(allows(kRead | kWrite, data_privilege_));
      memory.rom = tier_->window_for_loads(allows(kRead, data_privilege_));
    }
  }
  tier_->context().ram = memory.ram;
  tier_->context().rom = memory.rom;
  tier_stale_ = !*code_allowed;
  return *code_allowed;
}

// How translated code goes on after the hart has done something for it.
translate::Outcome Hart::outcome(Next next) {
  if (next == Next::Trap) return translate::Outcome::Trapped;
  const bool may_go_on = !tier_stale_ || prepare_tier();
  return next == Next::Sequential && may_go_on ? translate::Outcome::Done : translate::Outcome::Leave;
}

translate::Loaded Hart::load_for_tier(translate::Context& context, uint32_t address, uint32_t how, uint32_t pc, uint64_t left) {
  Hart& hart = hart_of(context);
  Env env{hart, left, pc};
  uint32_t value = 0;
  Next next;
  switch (how & 0xFFFF) {
    case 1: next = env.load<uint8_t>(address, value); break;
    case 2: next = env.load<uint16_t>(address, value); break;
    case 4: next = env.load<uint32_t>(address, value, static_cast<int16_t>(how >> 16)); break;
    default: next = env.slowly().load_for_atomic(address, value);
  }
  return {value, hart.outcome(next)};
}

translate::Outcome Hart::store_for_tier(translate::Context& context, uint32_t address, uint32_t how, uint32_t value,
                                        uint32_t pc, uint64_t left) {
  Hart& hart = hart_of(context);
  Env env{hart, left, pc};
  switch (how & 0xFFFF) {
    case 1: return hart.outcome(env.store<uint8_t>(address, value));
    case 2: return hart.outcome(env.store<uint16_t>(address, value));
    default: return hart.outcome(env.store<uint32_t>(address, value, static_cast<int16_t>(how >> 16)));
  }
}

// One of the instructions that need the hart's own state.
translate::Exit Hart::execute_for_tier(translate::Context& context, uint32_t pc, uint64_t left) {
  Hart& hart = hart_of(context);
  const Tlb::Entry& entry = hart.fetch_tlb_->at(pc);
  const Insn* insn = entry.execute == page_of(pc) ? entry.code + offset_of(pc) / 2 : hart.find_code(pc);
  if (insn->op == kNotDecoded) insn = hart.decode_here(pc);
  const Insn executed = insn->op == kTranslatedHere ? decode(insn->bits, hart.isa_) : *insn;
  Env env{hart, left, pc};
  Next next;
  switch (executed.op) {
#define COSTAR_RISCV_EXECUTE(name) \
  case Op::name: next = ops::name(hart.state_, executed, pc, env); break;
    COSTAR_RISCV_EXECUTE(Csrrw)
    COSTAR_RISCV_EXECUTE(Csrrs)
    COSTAR_RISCV_EXECUTE(Csrrc)
    COSTAR_RISCV_EXECUTE(Csrrwi)
    COSTAR_RISCV_EXECUTE(Csrrsi)
    COSTAR_RISCV_EXECUTE(Csrrci)
    COSTAR_RISCV_EXECUTE(LrW)
    COSTAR_RISCV_EXECUTE(ScW)
#undef COSTAR_RISCV_EXECUTE
    default: return {pc, left};  // the interpreter does it
  }
  switch (hart.outcome(next)) {
    case translate::Outcome::Trapped: return {pc | translate::kTrapped, left};
    case translate::Outcome::Leave: return {(pc + executed.length) | translate::kLeave, left - 1};
    default: return {uint64_t{pc} + executed.length, left - 1};
  }
}

// ── Traps ─────────────────────────────────────────────────────────────

Next Hart::raise(Cause cause, uint32_t value) {
  exception_ = {cause, value};
  return Next::Trap;
}

// So many exceptions in a row at one instruction may be a loop.
constexpr uint32_t kTrapLoop = 256;

void Hart::take_exception(uint32_t pc) {
  if (bus_.held() != Bus::Held::No) {  // none: the instruction has to wait for another core
    --cycles_;
    state_.pc = pc;
    if (breakpoints_.contains(pc)) passed_breakpoint_ = pc;
    return request_stop();
  }
  ++not_retired_;
  state_.pc = pc;
  const auto cause = static_cast<uint32_t>(exception_.cause);
  note_exception(pc);
  const bool in_handler_entry = pc == (mtvec_ & ~3u) && privilege_ == Privilege::Machine;
  if (in_handler_entry && mepc_ == pc && mcause_ == cause) {
    // The same trap from the same state, for ever.
    chip_.unsupported(trap_loop(pc));
  } else if (repeated_.count >= kTrapLoop && repeated_.count % kTrapLoop == 0 &&
             (repeated_.falls >= kTrapLoop - 1 || handler_always_reaches(pc))) {
    chip_.unsupported(trap_loop(pc));
  }
  enter_trap(cause, exception_.value, pc);
  if (hazard3_irqs_) hazard3_irqs_->enter(false);
  if (exceptions_ != nullptr) report_entry();
}

// Counts exceptions that may be the trap handler's own.  A handler that retries
// or skips an instruction ends with MRET, which starts again.
void Hart::note_exception(uint32_t pc) {
  const auto cause = static_cast<uint32_t>(exception_.cause);
  const uint32_t stack = state_.x[2];
  Repeated& r = repeated_;
  if (r.count == 0 || r.pc != pc || r.cause != cause) {
    const bool nested = r.count != 0;
    r = {.pc = pc, .cause = cause, .stack = stack, .count = 1,
         .first_pc = r.pc, .first_cause = r.cause, .first_value = r.value, .nested = nested, .value = exception_.value};
    return;
  }
  const uint32_t step = r.stack - stack;
  const bool fell = static_cast<int32_t>(step) > 0;
  r.falls = !fell ? 0 : step == r.step ? r.falls + 1 : 1;
  r.step = step;
  r.stack = stack;
  r.value = exception_.value;
  ++r.count;
}

// Whether nothing between the handler's first instruction and `pc` decides where
// to go.  Without that, repeated exceptions may belong to a program whose handler
// leaves with a jump, like longjmp(), and which goes on to do the same again.
bool Hart::handler_always_reaches(uint32_t pc) const {
  constexpr unsigned kFarthest = 256;  // instructions
  uint32_t at = mtvec_ & ~3u;
  for (unsigned i = 0; i < kFarthest; ++i) {
    if (at == pc) return true;
    const std::optional<uint32_t> low = bus_.peek(at, 2), high = bus_.peek(at + 2, 2);
    if (!low) return false;
    const Insn insn = decode(*low | high.value_or(0) << 16, isa_);
    switch (insn.op) {
      case Op::Jal: at += static_cast<uint32_t>(insn.imm); break;
      case Op::Jalr:
      case Op::Beq:
      case Op::Bne:
      case Op::Blt:
      case Op::Bge:
      case Op::Bltu:
      case Op::Bgeu:
      case Op::Mret:
      case Op::Ecall:
      case Op::Ebreak:
      case Op::Illegal:
      case Op::CmPopret:
      case Op::CmPopretz: return false;
      default: at += insn.length;
    }
  }
  return false;
}

std::string Hart::trap_loop(uint32_t pc) const {
  const uint32_t handler = mtvec_ & ~3u;
  std::string text = pc == handler ? std::format("trap loop: the first instruction of the trap handler at 0x{:08x}", handler)
                                   : std::format("trap loop: the trap handler at 0x{:08x}, at 0x{:08x},", handler, pc);
  text += " raises " + describe(repeated_.cause, exception_.value) + " again and again";
  if (repeated_.nested) {
    text += std::format("; before that, 0x{:08x} raised {}", repeated_.first_pc,
                        describe(repeated_.first_cause, repeated_.first_value));
  }
  return text;
}

// Without what a CLIC adds to the cause.
void Hart::report_entry() { exceptions_->entered(mcause_ & (ExceptionObserver::kRiscvInterrupt | 0xFFF), state_.pc); }

void Hart::take_interrupt() {
  constexpr uint32_t kInterrupt = 1u << 31;
  passed_breakpoint_.reset();
  repeated_ = {};
  if (clic_mode()) {
    const Clic::Choice chosen = clic_->choice();
    enter_trap(kInterrupt | chosen.interrupt, 0, state_.pc);
    clic_state_.level = chosen.level;
    if (!chosen.vectored) return;
    clic_->claim(chosen.interrupt);
    return vector_through(clic_state_.mtvt + 4 * chosen.interrupt);
  }
  const uint32_t wanted = lines_ & mie_;
  unsigned number = 31 - static_cast<unsigned>(std::countl_zero(wanted));  // local ones: the highest first
  if (number < kFirstLocalInterrupt) {
    for (const unsigned next : {kExternalInterrupt, kSoftwareInterrupt, kTimerInterrupt}) {
      number = next;
      if ((wanted >> next & 1) != 0) break;
    }
  }
  enter_trap(kInterrupt | number, 0, state_.pc);
  if (hazard3_irqs_) {
    hazard3_irqs_->enter(number == kExternalInterrupt);
    interrupts_changed();
  }
  const bool vectored = (mtvec_ & 3) == 1;
  if (vectored) state_.pc += 4 * number;
}

void Hart::enter_trap(uint32_t cause, uint32_t value, uint32_t return_to) {
  mcause_ = cause;
  mtval_ = value;
  mepc_ = return_to;
  if (clic_mode()) {
    clic_state_.previous_level = clic_state_.level;
    clic_state_.table_fault = false;
    if (privilege_ == Privilege::User) clic_state_.level = 0;
  }
  const bool was_enabled = (state_.mstatus & mstatus::kMie) != 0;
  state_.mstatus &= ~(mstatus::kMie | mstatus::kMpie | mstatus::kMpp);
  if (was_enabled) state_.mstatus |= mstatus::kMpie;
  if (privilege_ == Privilege::Machine) state_.mstatus |= mstatus::kMpp;
  state_.reservation = State::kNoReservation;
  state_.pc = mtvec_ & ~3u;
  interrupted_ = {.link = state_.x[1], .stack = state_.x[2], .now = true};
  set_privilege(Privilege::Machine);
}

// A trap leaves ra as it was, which belongs to the code that it interrupted.
std::optional<uint32_t> Hart::returns_to() const {
  if (interrupted_.now && state_.x[1] == interrupted_.link && state_.x[2] == interrupted_.stack) return std::nullopt;
  return state_.x[1] & ~1u;
}

// The CLIC's hardware vectoring: jumps to the address at `address`, which is
// fetched like an instruction.
void Hart::vector_through(uint32_t address) {
  const uint8_t* vector = bus_.fetch(address, 4);
  if (vector != nullptr && pmp_.allows(address, 4, kExecute, privilege_)) {
    std::memcpy(&state_.pc, vector, 4);
    state_.pc &= ~1u;
    return;
  }
  enter_trap(static_cast<uint32_t>(Cause::FetchFault), address, address);
  clic_state_.table_fault = true;
}

Next Hart::return_from_trap() {
  if (privilege_ == Privilege::User) return raise(Cause::IllegalInstruction, 0x3020'0073);
  uint32_t& status = state_.mstatus;
  const bool to_machine = (status & mstatus::kMpp) != 0;
  const bool enable = (status & mstatus::kMpie) != 0;
  status = (status & ~(mstatus::kMie | mstatus::kMpp)) | mstatus::kMpie;
  if (enable) status |= mstatus::kMie;
  if (!isa_.user) status |= mstatus::kMpp;
  if (!to_machine) status &= ~mstatus::kMprv;
  state_.pc = mepc_ & (isa_.zca ? ~1u : ~3u);
  interrupted_ = {};
  repeated_ = {};
  set_privilege(to_machine ? Privilege::Machine : Privilege::User);
  if (clic_mode()) {
    clic_state_.level = clic_state_.previous_level;
    if (!to_machine) clic_state_.threshold = 0;
    if (clic_state_.table_fault) vector_through(mepc_ & ~3u);
  }
  if (hazard3_irqs_) {
    hazard3_irqs_->leave();
    interrupts_changed();
  }
  if (exceptions_ != nullptr) exceptions_->returned();
  return interrupt_ready() ? Next::JumpLeave : Next::Jump;
}

Next Hart::wait_for_interrupt() {
  const bool forbidden = privilege_ == Privilege::User && (state_.mstatus & mstatus::kTw) != 0;
  if (forbidden) return raise(Cause::IllegalInstruction, 0x1050'0073);
  asleep_ = !interrupt_wanted();
  return Next::Leave;
}

Next Hart::environment_break(uint32_t pc) {
  if (semihosting_enabled_ && is_semihosting_call(pc)) {
    constexpr uint8_t kA0 = 10, kA1 = 11;
    if (!claim_for_semihosting(bus_, state_.x[kA0], state_.x[kA1])) return Next::Trap;
    state_.x[kA0] = semihosting_.call(state_.x[kA0], state_.x[kA1]);
    return Next::Leave;
  }
  return raise(Cause::Breakpoint, pc);
}

// EBREAK is one between two particular instructions that do nothing.
bool Hart::is_semihosting_call(uint32_t pc) const {
  constexpr uint32_t kEntry = 0x01F0'1013, kEbreak = 0x0010'0073, kExit = 0x4070'5013;
  return bus_.peek(pc - 4, 4) == kEntry && bus_.peek(pc, 4) == kEbreak && bus_.peek(pc + 4, 4) == kExit;
}

void Hart::set_privilege(Privilege privilege) {
  privilege_ = privilege;
  select_tlbs();
}

void Hart::select_tlbs() {
  const bool as_previous = privilege_ == Privilege::Machine && (state_.mstatus & mstatus::kMprv) != 0;
  const bool previous_was_user = (state_.mstatus & mstatus::kMpp) == 0;
  data_privilege_ = as_previous && previous_was_user ? Privilege::User : privilege_;
  const Tlb* const before[] = {fetch_tlb_, data_tlb_};
  fetch_tlb_ = &tlbs_[privilege_ == Privilege::Machine];
  data_tlb_ = &tlbs_[data_privilege_ == Privilege::Machine];
  if (before[0] != fetch_tlb_ || before[1] != data_tlb_) tier_stale_ = true;
}

void Hart::set_irq(unsigned line, bool level) {
  if (!controllers_found_) find_controllers();
  if (line == kHartLines + kClicChanged) return interrupts_changed();
  if (line < kHartLines && controller_ != nullptr) return controller_->set_source(line, level);
  if (line < kHartLines && hazard3_irqs_ && line < hazard3_irqs_->size()) {
    hazard3_irqs_->set_line(line, level);
    return interrupts_changed();
  }
  if (line < 32 && vex_interrupts_used()) {
    vex_interrupts_.lines = (vex_interrupts_.lines & ~(1u << line)) | uint32_t{level} << line;
    return interrupts_changed();
  }
  const unsigned bit = line < kHartLines ? kFirstLocalInterrupt + line : line - kHartLines;
  if (bit >= 32) return chip_.unsupported(std::format("interrupt line {}: this hart has no interrupt controller for it", line));
  const bool newly = level && (lines_ >> bit & 1) == 0;
  if (newly && exceptions_ != nullptr) exceptions_->pended(ExceptionObserver::kRiscvInterrupt | bit);
  lines_ = (lines_ & ~(1u << bit)) | uint32_t{level} << bit;
  if (clic_ != nullptr) clic_->set_source(bit, level);
  interrupts_changed();
}

void Hart::interrupts_changed() {
  if (hazard3_irqs_) set_external_pending(hazard3_irqs_->pending());
  if (vex_interrupts_used()) set_external_pending(vex_interrupts_.pending() != 0);
  if (interrupt_wanted()) asleep_ = false;
  if (interrupt_ready()) leave_ = true;
}

// mip.MEIP, from a controller inside the core.
void Hart::set_external_pending(bool pending) {
  constexpr uint32_t kExternalPending = 1u << kExternalInterrupt;
  const uint32_t external = pending ? kExternalPending : 0;
  const bool newly = (external & ~lines_) != 0;
  lines_ = (lines_ & ~kExternalPending) | external;
  if (newly && exceptions_ != nullptr) exceptions_->pended(ExceptionObserver::kRiscvInterrupt | kExternalInterrupt);
}

// ── Debugging ─────────────────────────────────────────────────────────

void Hart::set_breakpoint(uint32_t address, bool on) {
  forget_loops();
  if (on) {
    if (breakpoints_.insert(address).second && tier_) tier_->set_breakpoint(address, true);
  } else {
    if (breakpoints_.erase(address) != 0 && tier_) {
      tier_->set_breakpoint(address, false);
      code_.forget_all();  // to enter the function again
    }
    breakpoints_.erase(address);
    if (passed_breakpoint_ == address) passed_breakpoint_.reset();
  }
  code_.forget(address);
}

bool Hart::set_watchpoint(uint32_t address, uint32_t size, Watch kind, bool on) {
  const Watched watched{address, size, kind};
  if (on) {
    watchpoints_.push_back(watched);
  } else {
    const auto it = std::ranges::find(watchpoints_, watched);
    if (it != watchpoints_.end()) watchpoints_.erase(it);
  }
  flush_tlbs();
  return true;
}

void Hart::check_watchpoints(uint32_t address, unsigned width, Watch kind) {
  for (const Watched& watched : watchpoints_) {
    const bool overlaps = address < uint64_t{watched.address} + watched.size && watched.address < uint64_t{address} + width;
    const bool of_kind = (static_cast<uint8_t>(watched.kind) & static_cast<uint8_t>(kind)) != 0;
    if (!overlaps || !of_kind) continue;
    watch_hit_ = std::max(address, watched.address);
    watched_.push_back({address, width, kind == Watch::Write});
    at_breakpoint_ = leave_ = true;
    return;
  }
}

bool Hart::observe(InstructionObserver* observer) {
  observer_ = observer;
  code_.forget_all();  // it holds where to enter translated code or skip loops, which nobody can observe
  return true;
}

// ── Snapshots ─────────────────────────────────────────────────────────

void Hart::state(StateIo& io) {
  state_.x[kNoRegister] = 0;  // what was last written to x0 depends on who executed it
  io(state_.x, state_.pc, state_.mstatus, state_.reservation, state_.f, state_.fflags, state_.frm);
  io(privilege_, asleep_, cycles_, not_retired_, lines_, interrupted_.link, interrupted_.stack, interrupted_.now);
  io(mie_, mtvec_, mscratch_, mepc_, mcause_, mtval_, mcounteren_, menvcfg_);
  io(repeated_.pc, repeated_.cause, repeated_.stack, repeated_.count, repeated_.step, repeated_.falls, repeated_.first_pc,
     repeated_.first_cause, repeated_.first_value, repeated_.nested, repeated_.value);
  io(mcycle_.value, mcycle_.stopped, minstret_.value, minstret_.stopped);
  io(clic_state_.mtvt, clic_state_.miselect, clic_state_.level, clic_state_.previous_level, clic_state_.threshold,
     clic_state_.table_fault);
  if (hazard3_irqs_) hazard3_irqs_->state(io);
  if (isa_.xvexriscv) io(vex_interrupts_.lines, vex_interrupts_.mask);
  if (isa_.xandes) io(andes_.cache, andes_.miscellaneous);
  pmp_.state(io);
  semihosting_.state(io);
  if (!io.restoring()) return;
  select_tlbs();
  flush_tlbs();
  forget_loops();
  at_breakpoint_ = false;
  watch_hit_.reset();
  watched_.clear();
  passed_breakpoint_.reset();
}

}  // namespace costar::target::riscv
