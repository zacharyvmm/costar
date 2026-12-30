// Exceptions: priorities, entry, return, and the faults either can meet; and
// the instructions that raise them or change security state.  Functions name
// the pseudocode of the Armv8-M ARM they follow; what Armv7-M does otherwise is
// under !isa_.v8.

#include <algorithm>
#include <bit>
#include <cstring>
#include <format>
#include <utility>

#include "costar/target/arm/cortex_m.hpp"
#include "costar/target/semihosting_memory.hpp"

namespace costar::target::arm {

namespace {

// FPCCR.
constexpr uint32_t kLspact = 1 << 0, kUser = 1 << 1, kThread = 1 << 3, kHfReady = 1 << 4, kMmReady = 1 << 5,
                   kBfReady = 1 << 6, kSfReady = 1 << 7, kMonReady = 1 << 8, kLimitViolated = 1 << 9,
                   kUfReady = 1 << 10, kTreatAsSecure = 1 << 26, kClearOnReturn = 1 << 28, kLazy = 1 << 30;
constexpr uint32_t kAutomatic = 1u << 31;
// AIRCR.
constexpr uint32_t kPrioritizeSecure = 1 << 14, kFaultsNonSecure = 1 << 13;
// EXC_RETURN.
constexpr uint32_t kReturnSecureException = 1 << 0, kReturnProcessStack = 1 << 2, kReturnThread = 1 << 3,
                   kReturnNoFp = 1 << 4, kReturnDefaultStacking = 1 << 5, kReturnSecure = 1 << 6;

constexpr uint32_t kIntegritySignature = 0xFEFA'125A;  // bit 0: there is no FP frame
constexpr uint32_t kFunctionReturn = 0xFEFF'FFFF;
constexpr uint32_t kFpFrame = 0x88;  // the size of the floating-point registers in a frame
constexpr int kLowestPriority = 256;  // of Thread mode

}  // namespace

// ── Which exceptions there are ────────────────────────────────────────

// Has its own pending and active state for each security state.
bool CortexM::is_banked(unsigned number) const {
  switch (number) {
    case kHardFault:
    case kMemManage:
    case kUsageFault:
    case kSvCall:
    case kPendSv:
    case kSysTick: return true;
    default: return false;
  }
}

// ExceptionTargetsSecure()
bool CortexM::targets_secure(unsigned number, bool secure) const {
  if (!isa_.security) return false;
  const bool faults_secure = (aircr_ & kFaultsNonSecure) == 0;
  switch (number) {
    case kNmi:
    case kBusFault: return faults_secure;
    case kHardFault: return faults_secure || secure;
    case kSecureFault: return true;
    case kDebugMonitor: return (demcr_ >> 20 & 1) != 0;  // SDME
    default: break;
  }
  if (number < kFirstIrq) return secure;
  const unsigned line = number - kFirstIrq;
  return (irq_non_secure_[line / 32] >> (line % 32) & 1) == 0;
}

bool CortexM::is_active(unsigned number, bool secure) const {
  if (number >= kFirstIrq) {
    const unsigned line = number - kFirstIrq;
    return line < kMaxLines && (irq_active_[line / 32] >> (line % 32) & 1) != 0 &&
           targets_secure(number, secure) == secure;
  }
  if (is_banked(number)) return (bank_[secure].active >> number & 1) != 0;
  return (bank_[0].active >> number & 1) != 0 && targets_secure(number, secure) == secure;
}

void CortexM::set_active(unsigned number, bool secure, bool on) {
  uint32_t& word = number >= kFirstIrq ? irq_active_[(number - kFirstIrq) / 32]
                                       : bank_[is_banked(number) && secure].active;
  const uint32_t bit = 1u << (number >= kFirstIrq ? (number - kFirstIrq) % 32 : number);
  const bool was = (word & bit) != 0;
  word = on ? word | bit : word & ~bit;
  if (was != on) active_count_ += on ? 1 : ~0u;
  active_priority_ = active_priority();
}

void CortexM::set_pending(unsigned number, bool secure, bool on) {
  uint32_t& word = number >= kFirstIrq ? irq_pending_[(number - kFirstIrq) / 32]
                                       : bank_[is_banked(number) && secure].pending;
  const uint32_t bit = 1u << (number >= kFirstIrq ? (number - kFirstIrq) % 32 : number);
  const bool newly = on && (word & bit) == 0;
  word = on ? word | bit : word & ~bit;
  if (newly && exceptions_ != nullptr) exceptions_->pended(number);
  if (newly && (bank_[targets_secure(number, secure)].scr & 0x10) != 0) event_ = true;  // SEVONPEND
  if (number == kSysTick) ticks_changed();
  pending_changed();
}

bool CortexM::enabled(unsigned number, bool secure) const {
  switch (number) {
    case kHardFault: return !isa_.security || secure || (aircr_ & kFaultsNonSecure) != 0;
    case kMemManage: return bank_[secure].mem_fault_enabled != 0;
    case kUsageFault: return bank_[secure].usage_fault_enabled != 0;
    case kBusFault: return bus_fault_enabled_ != 0;
    case kSecureFault: return secure_fault_enabled_ != 0;
    case kDebugMonitor: return (demcr_ >> 16 & 1) != 0;
    default: break;
  }
  if (number < kFirstIrq) return true;
  const unsigned line = number - kFirstIrq;
  return (irq_enabled_[line / 32] >> (line % 32) & 1) != 0;
}

// ── Priorities ────────────────────────────────────────────────────────

int CortexM::group_priority(int priority, bool secure) const {
  const int group = 2 << bank_[secure].prigroup;
  return priority - priority % group;
}

// ExceptionPriority()
int CortexM::priority_of(unsigned number, bool secure, bool group) const {
  if (number == kReset) return -4;
  if (number == kNmi) return -2;
  if (number == kHardFault) return secure && (aircr_ & kFaultsNonSecure) != 0 ? -3 : -1;
  int priority;
  if (number >= kFirstIrq) {
    priority = irq_priority_[number - kFirstIrq];
  } else {
    const bool shared = number == kBusFault || number == kSecureFault || number == kDebugMonitor;
    priority = static_cast<int>(bank_[shared ? isa_.security : secure].priority[number]);
  }
  if (group && isa_.mainline) priority = group_priority(priority, secure);
  if ((aircr_ & kPrioritizeSecure) != 0 && !secure) priority = (priority >> 1) + 0x80;
  return priority;
}

// RawExecutionPriority()
int CortexM::active_priority() const {
  int lowest = kLowestPriority;
  if (active_count_ == 0) return lowest;
  for (unsigned secure = 0; secure <= isa_.security; ++secure) {
    for (uint32_t rest = bank_[secure].active; rest != 0; rest &= rest - 1) {
      const auto number = static_cast<unsigned>(std::countr_zero(rest));
      const bool target = is_banked(number) ? secure != 0 : targets_secure(number, false);
      lowest = std::min(lowest, priority_of(number, target, true));
    }
  }
  for (unsigned word = 0; word < words_; ++word) {
    for (uint32_t rest = irq_active_[word]; rest != 0; rest &= rest - 1) {
      const unsigned number = kFirstIrq + 32 * word + static_cast<unsigned>(std::countr_zero(rest));
      lowest = std::min(lowest, priority_of(number, targets_secure(number, false), true));
    }
  }
  return lowest;
}

// ExecutionPriority()
int CortexM::masked_priority(bool with_primask) const {
  const bool prioritize_secure = (aircr_ & kPrioritizeSecure) != 0;
  const Bank& non_secure = bank_[0];
  const Bank& secure = bank_[1];
  int boosted = kLowestPriority;
  if (non_secure.basepri != 0) {
    boosted = group_priority(static_cast<int>(non_secure.basepri), false);
    if (prioritize_secure) boosted = (boosted >> 1) + 0x80;
  }
  if (secure.basepri != 0) boosted = std::min(boosted, group_priority(static_cast<int>(secure.basepri), true));
  if (with_primask) {
    if (non_secure.primask != 0) boosted = std::min(boosted, prioritize_secure ? 0x80 : 0);
    if (secure.primask != 0) boosted = 0;
  }
  const bool faults_secure = isa_.security && (aircr_ & kFaultsNonSecure) == 0;
  if (non_secure.faultmask != 0) {
    boosted = faults_secure ? std::min(boosted, prioritize_secure ? 0x80 : 0) : -1;
  }
  if (secure.faultmask != 0) boosted = faults_secure ? -1 : -3;
  return std::min(boosted, active_priority_);
}

// IsReqExcPriNeg()
bool CortexM::negative_priority_requested(bool secure) const {
  return bank_[secure].faultmask != 0 || (active_count_ != 0 && (is_active(kNmi, secure) || is_active(kHardFault, secure)));
}

// Find the pending exception to take first: by priority, then by number,
// then the Secure one.
void CortexM::pending_changed() {
  next_ = kNone;
  int best = kLowestPriority;
  const auto consider = [&](unsigned number, bool secure) {
    const int priority = priority_of(number, secure, false);
    const bool first = priority < best || (priority == best && next_ != kNone &&
                                           (number < next_ || (number == next_ && secure)));
    if (!first) return;
    best = priority;
    next_ = number;
    next_secure_ = secure;
  };
  for (unsigned secure = 0; secure <= isa_.security; ++secure) {
    for (uint32_t rest = bank_[secure].pending; rest != 0; rest &= rest - 1) {
      const auto number = static_cast<unsigned>(std::countr_zero(rest));
      const bool target = is_banked(number) ? secure != 0 : targets_secure(number, false);
      if (enabled(number, target)) consider(number, target);
    }
  }
  for (unsigned word = 0; word < words_; ++word) {
    for (uint32_t rest = irq_pending_[word] & irq_enabled_[word]; rest != 0; rest &= rest - 1) {
      const unsigned number = kFirstIrq + 32 * word + static_cast<unsigned>(std::countr_zero(rest));
      consider(number, targets_secure(number, false));
    }
  }
  next_priority_ = next_ == kNone ? kLowestPriority : priority_of(next_, next_secure_, true);
  priority_changed();
}

void CortexM::priority_changed() {
  can_take_ = next_ != kNone && next_priority_ < execution_priority();
  if (sleeping_ && (can_take_ || (sleeping_for_event_ ? event_ : wakes()))) {
    if (sleeping_for_event_) event_ = false;
    sleeping_ = false;
  }
  if (can_take_) cut();
}

// WFI ends when an interrupt could be taken but for PRIMASK.
bool CortexM::wakes() const { return next_ != kNone && next_priority_ < masked_priority(false); }

void CortexM::set_irq(unsigned line, bool level) {
  if (line >= config_.irq_lines) {
    chip_.unsupported(std::format("interrupt line {}: the {} has {}", line, config_.name, config_.irq_lines));
    return;
  }
  const uint32_t bit = 1u << (line % 32);
  uint32_t& levels = irq_level_[line / 32];
  const bool rose = level && (levels & bit) == 0;
  levels = level ? levels | bit : levels & ~bit;
  if (rose) set_pending(kFirstIrq + line, false, true);
}

// ── Raising exceptions ────────────────────────────────────────────────

// CreateException(), with ExceptionDetails().  `secure`: the state a banked
// exception is for; `status`: what the fault just added to its status register.
CortexM::Raised CortexM::create(unsigned number, bool secure, uint32_t status) const {
  Raised raised;
  raised.status = status;
  if (!is_banked(number)) secure = targets_secure(number, secure);
  raised.number = raised.original = number;
  raised.secure = raised.original_secure = secure;
  const int current = execution_priority();
  if (!enabled(number, secure) || priority_of(number, secure, true) >= current) {
    raised.number = kHardFault;
    raised.secure = targets_secure(kHardFault, secure);
  }
  if (raised.number == kHardFault) raised.lockup = priority_of(kHardFault, raised.secure, true) >= current;
  return raised;
}

// The one of two exceptions to go on with (MergeExcInfo()).
CortexM::Raised CortexM::more_urgent(const Raised& a, const Raised& b) const {
  if (!b || (a.terminal && !b.terminal)) return a;
  if (!a || (b.terminal && !a.terminal)) return b;
  if (a.number == b.number && a.secure == b.secure) return a;
  const int a_priority = priority_of(a.number, a.secure, false), b_priority = priority_of(b.number, b.secure, false);
  if (a_priority != b_priority) return a_priority < b_priority ? a : b;
  if (a.number != b.number) return a.number < b.number ? a : b;
  return a.secure ? a : b;
}

void CortexM::pend(const Raised& raised) {
  report_fault(raised);
  if (raised.number == kHardFault && raised.original != kHardFault) hard_fault_status_ |= hfsr::kForced;
  set_pending(raised.number, raised.secure, true);
}

// What a fault was, in words.  Its address registers are as it left them.
std::string CortexM::describe_fault(const Raised& raised) const {
  if (raised.terminal) return "an exception's vector can't be read";
  const uint32_t status = raised.status;
  const auto has = [&](uint32_t bit) { return (status & bit) != 0; };
  const auto access = [&](uint32_t address) {
    return has(mmfsr::kFetch)       ? std::string("no instruction can be fetched there")
           : has(mmfsr::kStacking)  ? std::format("an exception's frame can't be stacked, sp 0x{:08x}", s.r[13])
           : has(mmfsr::kUnstacking) ? std::string("an exception's frame can't be unstacked")
           : has(mmfsr::kLazyFp)    ? std::string("the floating-point registers can't be stacked")
                                    : std::format("data access to 0x{:08x}", address);
  };
  static_assert(mmfsr::kFetch == bfsr::kFetch && mmfsr::kStacking == bfsr::kStacking &&
                mmfsr::kUnstacking == bfsr::kUnstacking && mmfsr::kLazyFp == bfsr::kLazyFp);
  switch (raised.original) {
    case kMemManage: return access(bank_[raised.original_secure].mem_fault_address) + " (MPU or memory map)";
    case kBusFault: return access(bus_fault_address_);
    case kUsageFault:
      return has(ufsr::kUndefined)       ? "undefined instruction"
             : has(ufsr::kInvalidState)  ? "not in Thumb state: a branch target or vector had bit 0 clear"
             : has(ufsr::kInvalidPc)     ? "invalid exception return"
             : has(ufsr::kNoCoprocessor) ? "the coprocessor or FPU is off or missing"
             : has(ufsr::kStackOverflow) ? "the stack pointer went below its limit"
             : has(ufsr::kUnaligned)     ? "unaligned access"
                                         : "division by zero";
    case kSecureFault:
      return has(sfsr::kAddressValid) ? std::format("access to Secure memory at 0x{:08x}", secure_fault_address_)
                                      : std::format("SFSR 0x{:02x}", status);
    case kSvCall: return "SVC where its priority doesn't allow it";
    default: return std::format("exception {}", raised.original);
  }
}

// Firmware may mean to recover from a fault, or spin in its handler for ever
// without a word, and entering the handler looks the same: so say it as a fact,
// once for each place.  Resets don't start that again, or firmware that resets
// itself after a fault would fill the trace.
void CortexM::report_fault(const Raised& raised) {
  if (raised.number < kHardFault || raised.number > kSecureFault) return;
  if (raised.original == kHardFault && !raised.terminal) return;  // BKPT: meant for a debugger, or the end
  const uint64_t place = uint64_t{raised.original} << 32 | s.r[15];
  const auto end = faults_told_.begin() + told_count_;
  if (told_count_ == faults_told_.size() || std::find(faults_told_.begin(), end, place) != end) return;
  faults_told_[told_count_++] = place;

  const auto name = [](unsigned number) {
    constexpr const char* kNames[] = {"HardFault", "MemManage fault", "BusFault", "UsageFault", "SecureFault"};
    return number == kSvCall ? "SVCall" : number <= kSecureFault ? kNames[number - kHardFault] : "exception";
  };
  std::string text = std::format("fault: {} at pc 0x{:08x}, lr 0x{:08x}, in {}: {}", name(raised.original), s.r[15],
                                 s.r[14], mode_name(), describe_fault(raised));
  if (raised.number != raised.original) text += "; taken as HardFault";
  if (told_count_ == faults_told_.size()) text += "; faults at further places are not reported";
  chip_.trace("fault", s.r[15], std::move(text));
}

bool CortexM::raise(const Raised& raised) {
  if (raised.number == kHeld) return hold();
  raised_ = raised;
  if (!raised.lockup) {
    pend(raised);
    return false;
  }
  if (raised.original != kHardFault) hard_fault_status_ |= hfsr::kForced;
  lockup(std::format("exception {} at priority {}", raised.original, execution_priority()));
  return false;
}

bool CortexM::raise_usage_fault(uint32_t status) {
  bank_[secure_].usage_fault_status |= status;
  return raise(create(kUsageFault, secure_, status));
}

CortexM::Raised CortexM::secure_fault(uint32_t status) {
  secure_fault_status_ |= status;
  return create(kSecureFault, true, status);
}

Flow CortexM::undefined() {
  raise_usage_fault(ufsr::kUndefined);
  return Flow::Fault;
}

Flow CortexM::unpredictable(const Insn& insn) {
  chip_.unsupported(std::format("the instruction at 0x{:08x} is unpredictable: {}", s.r[15], describe(insn)));
  request_stop();
  return Flow::Fault;
}

// An encoding that the coprocessor doesn't have is undefined, but only once
// access to it is allowed.
Flow CortexM::coprocessor(uint32_t number) {
  const bool floating_point = number == 10 || number == 11;
  if (floating_point && isa_.fp != Isa::None) {
    const Raised raised = check_fp_enabled(privileged(), secure_);
    if (!raised) return undefined();
    raise(raised);
    return Flow::Fault;
  }
  raise_usage_fault(ufsr::kNoCoprocessor);
  return Flow::Fault;
}

Flow CortexM::stack_overflow() {
  raise_usage_fault(ufsr::kStackOverflow);
  return Flow::Fault;
}

bool CortexM::divide_by_zero_traps() {
  if (!isa_.mainline || (bank_[secure_].ccr & 0x10) == 0) return false;
  raise_usage_fault(ufsr::kDivideByZero);
  return true;
}

// If the priority is too high this is a HardFault, but still one that returns
// after the SVC.
Flow CortexM::supervisor_call() {
  raise(create(kSvCall, secure_));
  return Flow::Next;
}

Flow CortexM::breakpoint_instruction(uint32_t number) {
  if (number == 0xAB) {
    if (!claim_for_semihosting(bus_, s.r[0], s.r[1])) return hold(), Flow::Fault;
    semihosting_call();
    return Flow::Next;
  }
  debug_fault_status_ |= 2;  // BKPT
  const bool monitor_secure = targets_secure(kDebugMonitor, secure_);
  if (isa_.mainline && enabled(kDebugMonitor, monitor_secure) &&
      priority_of(kDebugMonitor, monitor_secure, true) < execution_priority()) {
    raise({.number = kDebugMonitor, .secure = monitor_secure});
    return Flow::Fault;
  }
  hard_fault_status_ |= hfsr::kDebugEvent;
  raise(create(kHardFault, targets_secure(kHardFault, secure_)));
  return Flow::Fault;
}

// ── Sleeping ──────────────────────────────────────────────────────────

Flow CortexM::wait_for_interrupt() {
  if (wakes()) return Flow::Next;
  sleeping_ = true;
  sleeping_for_event_ = false;
  return Flow::Sync;
}

Flow CortexM::wait_for_event() {
  if (std::exchange(event_, false)) return Flow::Next;
  sleeping_ = sleeping_for_event_ = true;
  return Flow::Sync;
}

void CortexM::receive_event() {
  event_ = true;
  priority_changed();
}

Flow CortexM::send_event() {
  event_ = true;
  chip_.signal_event();
  return Flow::Next;
}

// ── Other cores ───────────────────────────────────────────────────────

// Leave the current instruction for the next run(), as if it hadn't begun.
bool CortexM::hold() {
  request_stop();
  ++left_;  // a fault takes a cycle, this takes none
  raised_ = {};
  return false;
}

// Exceptions can't be held halfway: ask for all the memory that entering one
// at `sp`, or returning from it, can reach.
bool CortexM::claim_frame(uint32_t sp, bool returning) {
  const uint32_t registers = 0x20 + (isa_.v8 ? 0x28 : 0) + (isa_.fp == Isa::None ? 0 : kFpFrame);
  const uint32_t vectors = 4 * (kFirstIrq + config_.irq_lines);
  return bus_.claim(returning ? sp : sp - registers - 4, registers + 4, true) &&
         bus_.claim(bank_[0].vtor, vectors, false) && (!isa_.security || bus_.claim(bank_[1].vtor, vectors, false));
}

// ── Stacks ────────────────────────────────────────────────────────────

// LookUpSPLim()
CortexM::Limit CortexM::stack_limit(bool secure, bool process) const {
  if (!isa_.v8) return {0, false};
  const Bank& bank = bank_[secure];
  const bool ignored = isa_.mainline && (bank.ccr & 0x400) != 0 && negative_priority_requested(secure);  // STKOFHFNMIGN
  return {process ? bank.process_limit : bank.main_limit, !ignored};
}

// Move a stack pointer down for an exception's frame: no lower than its limit.
CortexM::Raised CortexM::set_entry_sp(bool secure, bool process, uint32_t value) {
  const Limit limit = stack_limit(secure, process);
  if (!limit.applies || value >= limit.value) {
    write_sp(secure, process, value);
    return {};
  }
  write_sp(secure, process, limit.value);
  bank_[secure_].usage_fault_status |= ufsr::kStackOverflow;
  return create(kUsageFault, secure_, ufsr::kStackOverflow);
}

// Stack(): a word of an exception's frame.
CortexM::Raised CortexM::stack_access(bool write, uint32_t frame, uint32_t offset, const StackName& stack,
                                      uint32_t& value) {
  const Limit limit = stack_limit(stack.secure, stack.process);
  if (write && limit.applies && frame < limit.value) return {};  // set_entry_sp() reports it
  const bool is_privileged = stack.handler || bank_[stack.secure].unprivileged == 0;
  return access(Access::Stack, write, frame + offset, 4, is_privileged, stack.secure, value);
}

// The host's address of the 8 words of a frame, if they may be accessed as the
// stack is, and directly: that is known if code has used it like that.
uint8_t* CortexM::direct_frame(const StackName& stack, uint32_t frame, bool write) {
  constexpr uint32_t kSize = 0x20;
  const Limit limit = stack_limit(stack.secure, stack.process);
  if (views_stale_ || rules_stale_ || frame % 4 != 0 || (write && limit.applies && frame < limit.value)) return nullptr;
  const bool is_privileged = stack.handler || bank_[stack.secure].unprivileged == 0;
  const View* const view = find_view(mode_of(stack.secure, is_privileged));
  if (view == nullptr) return nullptr;
  const DirectAccess& known = (write ? view->write : view->read)[(frame >> Bus::kPageBits) % kDirectEntries];
  const uint32_t offset = frame - known.start;
  if (offset > known.limit || known.limit - offset < kSize - 4) return nullptr;
  return reinterpret_cast<uint8_t*>(known.offset + frame);
}

// ── Entry ─────────────────────────────────────────────────────────────

// Vector[]
CortexM::Raised CortexM::read_vector(unsigned number, bool secure, uint32_t& vector) {
  const uint32_t address = bank_[secure].vtor + 4 * number;
  if (const uint8_t* const memory = isa_.security || in_disabled_tcm(address) ? nullptr : bus_.direct_read(address, 4)) {
    std::memcpy(&vector, memory, 4);
    return {};
  }
  Raised raised = access(Access::Vector, false, address, 4, true, secure, vector);
  if (!raised) return raised;
  hard_fault_status_ |= hfsr::kVectorTable;
  raised.terminal = true;
  raised.number = kHardFault;
  if (!isa_.v8) raised.original = kHardFault;  // not reported as escalated
  raised.secure = raised.secure || targets_secure(kHardFault, false);
  return raised;
}

// ExceptionEntry()
void CortexM::take_exception() {
  if (!claim_frame(s.r[13], false)) return request_stop();
  const unsigned number = next_;
  const bool secure = next_secure_;
  Raised raised = push_frame(s.r[15]);
  if (!raised) raised = enter(number, false, secure, false);
  if (raised) arrive_derived(raised, number, secure);
}

// PushStack(); sets LR to EXC_RETURN.
CortexM::Raised CortexM::push_frame(uint32_t return_address) {
  const uint32_t shared_fpccr = bank_[isa_.security].fpccr;
  const bool fp_allowed = !isa_.security || secure_ || (nsacr_ >> 10 & 1) != 0;
  const bool all_registers = secure_ && (shared_fpccr & kTreatAsSecure) != 0;
  const uint32_t size = !fp_active_ || !fp_allowed ? 0x20 : all_registers ? 0xA8 : 0x68;
  const StackName stack{secure_, process_stack_active(), handler_mode()};
  const bool aligned = isa_.v8 || fp_active_ || (bank_[0].ccr & 0x200) != 0;  // STKALIGN
  const uint32_t realigned = aligned ? s.r[13] >> 2 & 1 : 0;
  const uint32_t frame = (s.r[13] - size) & ~(aligned ? 4u : 0u);

  uint32_t psr_value = psr() | realigned << 9;
  if (secure_ && secure_fp_active_) psr_value |= 1u << 20;  // SFPA
  const uint32_t words[8] = {s.r[0], s.r[1], s.r[2], s.r[3], s.r[12], s.r[14], return_address, psr_value};
  Raised raised;
  const auto push = [&](uint32_t offset, uint32_t value) {
    if (!raised) raised = stack_access(true, frame, offset, stack, value);
  };
  if (uint8_t* const memory = direct_frame(stack, frame, true)) {
    std::memcpy(memory, words, sizeof words);
  } else {
    for (uint32_t n = 0; n < 8; ++n) push(4 * n, words[n]);
  }

  if (fp_active_) {
    Raised fp_raised;
    if (isa_.security && lazy_fp_active()) {
      fp_raised = secure_fault(sfsr::kLazyState);
    } else if (!fp_allowed) {
      bank_[1].usage_fault_status |= ufsr::kNoCoprocessor;
      fp_raised = create(kUsageFault, true, ufsr::kNoCoprocessor);
    } else if ((shared_fpccr & kLazy) == 0) {
      if (!raised) raised = check_fp_enabled(privileged(), secure_);
      for (uint32_t n = 0; n < 16; ++n) push(0x20 + 4 * n, s.s[n]);
      push(0x60, s.fpscr);
      if (all_registers) {
        for (uint32_t n = 0; n < 16; ++n) push(0x68 + 4 * n, s.s[16 + n]);
        bool fault_secure;
        if (coprocessor_enabled(10, privileged(), secure_, fault_secure)) {
          std::ranges::fill(s.s, 0);
          s.fpscr = 0;
        }
      }
    } else {
      prepare_lazy_fp(frame + 0x20, true);
    }
    raised = more_urgent(raised, fp_raised);
  }
  raised = more_urgent(raised, set_entry_sp(stack.secure, stack.process, frame));

  const bool thread = !handler_mode();
  if (isa_.v8) {
    s.r[14] = 0xFFFF'FF80 | uint32_t{secure_} << 6 | kReturnDefaultStacking | uint32_t{!fp_active_} << 4 |
              uint32_t{thread} << 3;
  } else {
    s.r[14] = 0xFFFF'FFE1 | uint32_t{!fp_active_} << 4 | uint32_t{thread} << 3 | uint32_t{stack.process} << 2;
  }
  return raised;
}

// PushCalleeStack(): r4 to r11 of Secure code, before a Non-secure exception.
CortexM::Raised CortexM::push_callee_registers(bool tail_chained) {
  StackName stack{true, process_stack_active(), handler_mode()};
  if (tail_chained) {
    stack.handler = (s.r[14] & kReturnThread) == 0;
    stack.process = !stack.handler && (s.r[14] & kReturnProcessStack) != 0;
  }
  const uint32_t frame = read_sp(true, stack.process) - 0x28;
  uint32_t signature = kIntegritySignature | (isa_.fp == Isa::None ? 1 : s.r[14] >> 4 & 1);
  Raised raised = stack_access(true, frame, 0, stack, signature);
  for (unsigned n = 4; n <= 11 && !raised; ++n) {
    raised = stack_access(true, frame, 8 + 4 * (n - 4), stack, s.r[n]);
  }
  return more_urgent(raised, set_entry_sp(true, stack.process, frame));
}

// ExceptionTaken(): go to the handler, the frame being on the stack.
CortexM::Raised CortexM::enter(unsigned number, bool tail_chained, bool secure, bool ignore_stack_faults) {
  uint32_t& lr = s.r[14];
  Raised raised;
  if (isa_.v8) {
    const bool from_secure = isa_.security && (lr & kReturnSecure) != 0;
    const bool after_non_secure = tail_chained && (lr & kReturnSecureException) == 0;
    if (from_secure && secure) {
      if (after_non_secure) lr &= ~kReturnDefaultStacking;  // r4 to r11 are on the stack already
    } else if (from_secure) {
      if ((lr & kReturnDefaultStacking) != 0 && !after_non_secure) raised = push_callee_registers(tail_chained);
      lr |= kReturnDefaultStacking;
    }
    const bool process = bank_[secure].process_stack != 0;
    lr = (lr & ~(kReturnProcessStack | kReturnSecureException)) | uint32_t{process} << 2 | uint32_t{secure};
    if (isa_.security && !secure) {
      for (const unsigned n : {0, 1, 2, 3, 12}) s.r[n] = 0;
      write_nzcv(s, 0);
      s.q = s.ge = 0;
      if (from_secure) std::fill_n(&s.r[4], 8, 0);
    }
  }
  if (raised && !ignore_stack_faults) return raised;

  uint32_t vector = 0;
  raised = read_vector(number, secure, vector);
  if (raised) {
    raised.while_entering = true;
    return raised;
  }
  activate(number, secure);
  thumb_ = vector & 1;
  s.r[15] = vector & ~1u;
  if (exceptions_ != nullptr) exceptions_->entered(number, s.r[15]);
  return {};
}

// ActivateException()
void CortexM::activate(unsigned number, bool secure) {
  park_sp();
  secure_ = secure;
  ipsr_ = number;
  bank_[secure].process_stack = 0;
  unpark_sp();
  s.it = 0;
  fp_active_ = secure_fp_active_ = false;
  exclusive_ = 0;
  event_ = true;
  set_active(number, secure, true);
  set_pending(number, secure, false);
  context_changed();
}

// DerivedLateArrival(): entering `original` raised `derived`.
void CortexM::arrive_derived(Raised derived, unsigned original, bool original_secure) {
  while (derived) {
    const int original_priority = priority_of(original, original_secure, false);
    const int derived_priority = priority_of(derived.number, derived.secure, false);
    const bool derived_first =
        derived_priority != original_priority ? derived_priority < original_priority
        : derived.number != original          ? derived.number < original
                                              : derived.secure && !original_secure;
    if (!derived_first && (derived.terminal || derived.lockup)) {
      activate(original, original_secure);
      lockup(derived.terminal ? std::format("the vector of exception {} can't be read", original)
                              : std::format("entering exception {} raised exception {}", original, derived.original));
      return;
    }
    pend(derived);
    if (derived_first) {
      original = derived.number;
      original_secure = derived.secure;
    }
    derived = enter(original, derived.while_entering, original_secure, true);
  }
}

// ── Return ────────────────────────────────────────────────────────────

// DeActivate()
void CortexM::deactivate(unsigned number, bool secure) {
  const int priority = active_priority_;
  if (priority == -1) {
    set_active(kHardFault, targets_secure(kHardFault, false), false);
  } else if (priority == -2) {
    set_active(kNmi, targets_secure(kNmi, false), false);
  } else if (priority == -3) {
    set_active(kHardFault, true, false);
  } else {
    set_active(number, secure, false);
  }
  // FAULTMASK ends with any handler but NMI's (and, in Armv8-M, HardFault's).
  if (isa_.v8 ? priority >= 0 : number != kNmi) bank_[secure].faultmask = 0;
  if (number == kSysTick) ticks_changed();
  pending_changed();
  if (!is_active(number, secure)) pend_again(number);
}

// An interrupt whose line is still high when its handler returns is pending
// again, but one of the same priority that was already waiting goes first,
// whatever their numbers.
//
// Of interrupts that are pending, the lowest number goes first.  Whether this
// one is pending in time to take part is left open: its line is sampled during
// the exception return (Armv7-M ARM, DDI 0403E.e, B3.4.1), and the architecture
// "does not specify the point" of the return at which such an arrival is
// recognized (B1.5.12, and I_MBNG in B3.25 of the Armv8-M ARM, DDI 0553A.m).
// Once another is being tail-chained, only a higher priority can replace it.
// So here the choice comes first and the sample second.  QEMU 10.2 samples
// first, and with two such lines runs the lower number's handler for ever.
// ST's and Zephyr's I2C slave drivers don't get on with that when both ends of
// the bus are on one chip: they leave the slave's line high until the master's
// interrupt has run.
void CortexM::pend_again(unsigned number) {
  if (number < kFirstIrq) return;
  const unsigned line = number - kFirstIrq;
  const uint32_t high = irq_level_[line / 32] & 1u << (line % 32);
  if (high == 0) return;
  const bool one_waits = can_take_;
  const unsigned waiting = next_;
  const bool waiting_secure = next_secure_;
  irq_pending_[line / 32] |= high;
  if (exceptions_ != nullptr) exceptions_->pended(number);
  pending_changed();
  const bool same_priority = one_waits && next_ == number &&
                             priority_of(waiting, waiting_secure, false) == priority_of(number, next_secure_, false);
  if (same_priority) {
    next_ = waiting;
    next_secure_ = waiting_secure;
  }
}

// ValidateExceptionReturn(): deactivates the exception, and says if returning
// from it so is an error.
CortexM::Raised CortexM::end_exception(uint32_t& exc_return) {
  const unsigned number = ipsr_;
  bool secure = isa_.security && (exc_return & kReturnSecureException) != 0;
  uint32_t fault = 0, secure_status = 0;
  if (isa_.security) {
    if (!secure_ && secure) {
      secure_status = sfsr::kInvalidReturn;
      exc_return &= ~kReturnSecureException;
      secure = false;
    }
    if (!secure && (exc_return & kReturnDefaultStacking) == 0) secure_status = sfsr::kInvalidReturn;
  }
  if (secure_status == 0) {
    bool valid = is_active(number, secure);
    if (!isa_.v8) {
      const uint32_t kind = exc_return & 15;
      const bool to_base = active_count_ == 1 || (bank_[0].ccr & 1) != 0;  // NONBASETHRDENA
      valid = valid && (kind == 1 || ((kind == 9 || kind == 13) && to_base));
    }
    if (!valid) fault = ufsr::kInvalidPc;
  }

  park_sp();
  deactivate(number, secure);
  if (exceptions_ != nullptr) exceptions_->returned();
  bank_[secure].process_stack = exc_return >> 2 & 1;
  if (!isa_.v8 && (exc_return & kReturnThread) == 0) bank_[0].process_stack = 0;
  if (secure_status != 0) return secure_fault(secure_status);
  if (fault == 0) return {};
  bank_[secure_].usage_fault_status |= fault;
  return create(kUsageFault, secure_, fault);
}

// ExceptionReturn(), and what InstructionAdvance() does with its faults.
void CortexM::exception_return(uint32_t exc_return) {
  const uint32_t ones = isa_.v8 ? 0x00FF'FF80 : isa_.fp != Isa::None ? 0x0FFF'FFE0 : 0x0FFF'FFF0;
  const bool impossible = isa_.v8 && ((exc_return & 2) != 0 || (isa_.fp == Isa::None && (exc_return & kReturnNoFp) == 0) ||
                                      (!isa_.security && (exc_return & 0x61) != kReturnDefaultStacking));
  if ((exc_return & ones) != ones || impossible) {
    chip_.unsupported(std::format("returning from exception {} with EXC_RETURN 0x{:08x} is unpredictable", ipsr_,
                                  exc_return));
    request_stop();
    return;
  }

  Raised raised = end_exception(exc_return);
  if (!raised && fp_active_ && (bank_[isa_.security].fpccr & kClearOnReturn) != 0) {
    if ((bank_[isa_.security].fpccr & kLspact) != 0) {
      raised = secure_fault(sfsr::kLazyState);
    } else {
      std::fill_n(s.s, 16, 0);
      s.fpscr = 0;
    }
  }
  if (!raised && !can_take_) {
    raised = pop_frame(exc_return);
    if (!raised) return;
  }
  if (raised.lockup) {
    lockup(std::format("returning from exception {} raised exception {}", ipsr_, raised.original));
    return;
  }
  // The frame is still on the stack: the next exception returns to it.
  if (raised) pend(raised);
  if (!can_take_) return lockup("an exception return fault can't be taken");
  if (isa_.v8) exc_return |= 0xFF00'0000 | (isa_.fp == Isa::None ? kReturnNoFp : 0);
  s.r[14] = exc_return;
  const unsigned number = next_;
  const bool secure = next_secure_;
  raised = enter(number, true, secure, false);
  if (raised) arrive_derived(raised, number, secure);
}

// PopStack(), and the end of ExceptionReturn().  Registers change only if all
// went well.
CortexM::Raised CortexM::pop_frame(uint32_t exc_return) {
  const bool to_secure = isa_.security && (exc_return & kReturnSecure) != 0;
  const bool to_thread = (exc_return & kReturnThread) != 0;
  const StackName stack{to_secure, to_thread && bank_[to_secure].process_stack != 0, !to_thread};
  const bool to_process = stack.process;
  uint32_t frame = to_process ? bank_[to_secure].process_sp : bank_[to_secure].main_sp;
  Raised raised;
  const auto pop = [&](uint32_t offset) {
    uint32_t value = 0;
    if (!raised) raised = stack_access(false, frame, offset, stack, value);
    return value;
  };

  uint32_t callee[8];
  const bool callee_saved = to_secure && ((exc_return & kReturnSecureException) == 0 ||
                                          (exc_return & kReturnDefaultStacking) == 0);
  if (callee_saved) {
    const uint32_t expected = kIntegritySignature | (isa_.fp == Isa::None ? 1 : exc_return >> 4 & 1);
    const uint32_t signature = pop(0);
    if (!raised && signature != expected) return secure_fault(sfsr::kInvalidSignature);
    for (uint32_t n = 0; n < 8; ++n) callee[n] = pop(8 + 4 * n);
    frame += 0x28;
  }
  uint32_t words[8];
  if (const uint8_t* const memory = raised ? nullptr : direct_frame(stack, frame, false)) {
    std::memcpy(words, memory, sizeof words);
  } else {
    for (uint32_t n = 0; n < 8; ++n) words[n] = pop(4 * n);
  }
  if (raised) return raised;
  const uint32_t new_psr = words[7];
  if (to_thread != ((new_psr & 0x1FF) == 0)) {
    s.r[15] = words[6] & ~1u;
    bank_[secure_].usage_fault_status |= ufsr::kInvalidPc;
    return create(kUsageFault, secure_, ufsr::kInvalidPc);
  }

  const bool has_fp = isa_.fp != Isa::None && (exc_return & kReturnNoFp) == 0;
  const bool all_registers = to_secure && (bank_[1].fpccr & kTreatAsSecure) != 0;
  if (has_fp) {
    uint32_t& lazy = bank_[to_secure].fpccr;
    if (isa_.security && !to_secure && (bank_[1].fpccr & kLspact) != 0) return secure_fault(sfsr::kLazyState);
    if ((lazy & kLspact) != 0) {
      lazy &= ~kLspact;  // nothing used the registers meanwhile
    } else {
      const bool is_privileged = !to_thread || bank_[to_secure].unprivileged == 0;
      raised = check_fp_enabled(is_privileged, to_secure);
      uint32_t values[33];
      for (uint32_t n = 0; n < 17; ++n) values[n] = pop(0x20 + 4 * n);
      for (uint32_t n = 0; n < 16 && all_registers; ++n) values[17 + n] = pop(0x68 + 4 * n);
      if (raised) {
        if (isa_.security) {
          std::fill_n(s.s, all_registers ? 32 : 16, 0);
          s.fpscr = 0;
        }
        return raised;
      }
      std::copy_n(values, 16, s.s);
      s.fpscr = values[16] & kFpscrWritable;
      if (all_registers) std::copy_n(values + 17, 16, s.s + 16);
    }
  }

  const bool realigned = (new_psr >> 9 & 1) != 0 && (isa_.v8 || has_fp || (bank_[0].ccr & 0x200) != 0);
  uint32_t sp = frame + (!has_fp ? 0x20 : all_registers ? 0xA8 : 0x68);
  if (realigned) sp |= 4;
  (to_process ? bank_[to_secure].process_sp : bank_[to_secure].main_sp) = sp;
  secure_ = to_secure;
  write_psr(new_psr);  // and with IPSR the mode
  if (isa_.fp != Isa::None) {
    fp_active_ = has_fp;
    if (to_secure) secure_fp_active_ = (new_psr >> 20 & 1) != 0;
  }
  unpark_sp();
  std::copy_n(words, 4, s.r);
  if (callee_saved) std::copy_n(callee, 8, &s.r[4]);
  s.r[12] = words[4];
  s.r[14] = words[5];
  s.r[15] = words[6] & ~1u;
  exclusive_ = 0;
  event_ = true;
  context_changed();
  pending_changed();
  const bool sleep_on_exit = to_thread && active_count_ == 0 && (bank_[secure_].scr & 2) != 0;
  if (sleep_on_exit && !wakes()) {
    sleeping_ = true;
    sleeping_for_event_ = false;
  }
  return {};
}

// ── Branches that are more ────────────────────────────────────────────

// BXWritePC() for a target that isn't plainly Thumb code.
Flow CortexM::branch_exchange(uint32_t target) {
  if (isa_.security && (target | 1) == kFunctionReturn) return function_return();
  const uint32_t prefix = isa_.v8 ? 0xFF00'0000 : 0xF000'0000;
  if (handler_mode() && target >= prefix) {
    const bool process = (target & kReturnThread) != 0 && (target & kReturnProcessStack) != 0;
    const bool secure = isa_.security && (target & kReturnSecure) != 0;
    if (!claim_frame(read_sp(secure, process), true)) return hold(), Flow::Fault;
    exception_return(target);
    return Flow::SyncBranch;
  }
  if ((target & 1) == 0) return leave_thumb(target);
  s.r[15] = target & ~1u;
  return Flow::Branch;
}

// There is no other instruction set: fetching the next instruction faults.
Flow CortexM::leave_thumb(uint32_t target) {
  thumb_ = 0;
  s.r[15] = target & ~1u;
  return Flow::SyncBranch;
}

// BXNS and BLXNS
Flow CortexM::branch_non_secure(uint32_t target, bool link, uint32_t next) {
  if (!secure_) return undefined();
  const bool to_secure = (target & 1) != 0;
  if (!link && ((target | 1) == kFunctionReturn || (handler_mode() && target >= 0xFF00'0000))) {
    return branch_exchange(target);
  }
  if (link && to_secure) s.r[14] = next | 1;
  if (link && !to_secure) {
    if (!bus_.claim(s.r[13] - 8, 8, true)) return hold(), Flow::Fault;
    const StackName stack{true, process_stack_active(), handler_mode()};
    const uint32_t frame = s.r[13] - 8;
    const Limit limit = stack_limit(true, stack.process);
    if (limit.applies && frame < limit.value) return stack_overflow();
    uint32_t return_address = next | 1;
    uint32_t saved = ipsr_ | uint32_t{secure_fp_active_} << 20;
    Raised raised = stack_access(true, frame, 0, stack, return_address);
    if (!raised) raised = stack_access(true, frame, 4, stack, saved);
    if (raised) {
      raise(raised);
      return Flow::Fault;
    }
    s.r[13] = frame;
    s.r[14] = kFunctionReturn;
  }
  s.r[15] = target & ~1u;
  if (to_secure) return Flow::Branch;

  park_sp();
  if (link && handler_mode()) ipsr_ = 1;  // don't tell which handler this is
  secure_ = false;
  secure_fp_active_ = false;
  unpark_sp();
  context_changed();
  return Flow::SyncBranch;
}

// FunctionReturn(): Non-secure code returns to its Secure caller.
Flow CortexM::function_return() {
  if (!bus_.claim(read_sp(true, !handler_mode() && bank_[1].process_stack != 0), 8, true)) return hold(), Flow::Fault;
  park_sp();
  const bool process = !handler_mode() && bank_[1].process_stack != 0;
  const StackName stack{true, process, handler_mode()};
  uint32_t& sp = process ? bank_[1].process_sp : bank_[1].main_sp;
  uint32_t target = 0, saved = 0;
  Raised raised = stack_access(false, sp, 4, stack, saved);
  if (!raised) raised = stack_access(false, sp, 0, stack, target);
  const uint32_t number = saved & 0x1FF;
  const bool consistent = (ipsr_ == 0 && number == 0) || (ipsr_ == 1 && number != 0);
  if (!raised && !consistent) {
    bank_[1].usage_fault_status |= ufsr::kInvalidPc;
    raised = create(kUsageFault, true, ufsr::kInvalidPc);
  }
  if (raised) {
    raise(raised);
    return Flow::Fault;
  }
  sp += 8;
  secure_ = true;
  ipsr_ = number;
  secure_fp_active_ = (saved >> 20 & 1) != 0;
  s.it = 0;
  unpark_sp();
  thumb_ = target & 1;
  s.r[15] = target & ~1u;
  context_changed();
  return Flow::SyncBranch;
}

// Non-secure code reached Secure memory it may call: if there is an SG, run
// it; else that is a fault.
bool CortexM::enter_secure_gateway(uint32_t pc) {
  uint32_t opcode = 0;
  const bool readable = bus_.read_block(pc, {reinterpret_cast<uint8_t*>(&opcode), 4});
  if (!readable || opcode != 0xE97F'E97F) return raise(secure_fault(sfsr::kInvalidEntry));
  park_sp();
  secure_ = true;
  secure_fp_active_ = false;
  s.r[14] &= ~1u;
  s.r[15] = pc + 4;
  s.it = 0;
  unpark_sp();
  context_changed();
  ++slice_end_;  // it is an instruction
  if (observer_ != nullptr) observer_->executed(pc, s.r[15]);
  return true;
}

// ── Floating-point state ──────────────────────────────────────────────

// IsCPEnabled(); `fault_secure`: whose UsageFault it is if not.
bool CortexM::coprocessor_enabled(unsigned number, bool is_privileged, bool secure, bool& fault_secure) const {
  const uint32_t allowed = bank_[secure].cpacr >> (2 * number) & 3;
  fault_secure = secure;
  if (allowed != 3 && !(allowed == 1 && is_privileged)) return false;
  if (!isa_.security || secure || (nsacr_ >> number & 1) != 0) return true;
  fault_secure = true;
  return false;
}

CortexM::Raised CortexM::check_fp_enabled(bool is_privileged, bool secure) {
  bool fault_secure;
  if (coprocessor_enabled(10, is_privileged, secure, fault_secure)) return {};
  bank_[fault_secure].usage_fault_status |= ufsr::kNoCoprocessor;
  return create(kUsageFault, fault_secure, ufsr::kNoCoprocessor);
}

// ExecuteFPCheck(), before the first floating-point instruction of a context.
bool CortexM::prepare_fp() {
  const Raised raised = check_fp_enabled(privileged(), secure_);
  if (raised) return raise(raised);
  if (lazy_fp_active() && !save_lazy_fp()) return false;
  fp_secure_ = secure_;
  const bool new_context = !fp_active_ || (secure_ && !secure_fp_active_);
  if ((bank_[secure_].fpccr & kAutomatic) != 0 && new_context) {
    s.fpscr = bank_[secure_].fpdscr;
    fp_active_ = true;
    if (secure_) secure_fp_active_ = true;
  }
  s.fp_ready = 1;
  return true;
}

// UpdateFPCCR(): leave room for the registers in the frame, and note what
// saving them later may raise.
void CortexM::prepare_lazy_fp(uint32_t address, bool apply_limit) {
  Bank& bank = bank_[secure_];
  bank.fpcar = address & ~7u;
  const Limit limit = stack_limit(secure_, process_stack_active());
  const int priority = execution_priority();
  const auto ready = [&](unsigned number, bool secure, bool on) {
    return on && priority > priority_of(number, secure, false);
  };
  bank.fpccr &= ~(kLimitViolated | kUser | kThread | kMmReady);
  if (apply_limit && limit.applies && address < limit.value) bank.fpccr |= kLimitViolated;
  if (!privileged()) bank.fpccr |= kUser;
  if (!handler_mode()) bank.fpccr |= kThread;
  if (ready(kMemManage, secure_, bank.mem_fault_enabled != 0)) bank.fpccr |= kMmReady;
  bank.fpccr |= kLspact;
  fp_secure_ = secure_;

  uint32_t& shared = bank_[isa_.security].fpccr;
  shared &= ~(kHfReady | kBfReady | kSfReady | kMonReady);
  if (priority > -1) shared |= kHfReady;
  if (ready(kBusFault, targets_secure(kBusFault, secure_), bus_fault_enabled_ != 0)) shared |= kBfReady;
  if (ready(kSecureFault, true, secure_fault_enabled_ != 0)) shared |= kSfReady;
  if (ready(kDebugMonitor, targets_secure(kDebugMonitor, false), (demcr_ >> 16 & 1) != 0)) shared |= kMonReady;
  if (!isa_.v8) return;
  for (unsigned secure = 0; secure <= isa_.security; ++secure) {
    bank_[secure].fpccr &= ~kUfReady;
    if (ready(kUsageFault, secure != 0, bank_[secure].usage_fault_enabled != 0)) bank_[secure].fpccr |= kUfReady;
  }
}

// PreserveFPState() and TakePreserveFPException().  False: an exception comes
// before the instruction that needs the registers.
bool CortexM::save_lazy_fp() {
  const bool secure = fp_secure_;
  Bank& bank = bank_[secure];
  if (!claim(bank.fpcar, kFpFrame, true)) return hold();
  const uint32_t shared = bank_[isa_.security].fpccr;
  const bool is_privileged = (bank.fpccr & kUser) == 0;
  const bool all_registers = secure && (shared & kTreatAsSecure) != 0;
  Raised raised = check_fp_enabled(is_privileged, secure);
  const auto save = [&](uint32_t offset, uint32_t value) {
    if (!raised) raised = access(Access::LazyFp, true, bank.fpcar + offset, 4, is_privileged, secure, value);
  };
  if ((bank.fpccr & kLimitViolated) == 0) {
    for (uint32_t n = 0; n < 16; ++n) save(4 * n, s.s[n]);
    save(0x40, s.fpscr);
    for (uint32_t n = 0; n < 16 && all_registers; ++n) save(0x48 + 4 * n, s.s[16 + n]);
  }

  if (raised) {
    // Whether it escalates depends on the priority the frame was made at.
    unsigned number = raised.original;
    bool target = raised.original_secure;
    const bool ready = number == kMemManage     ? (bank_[target].fpccr & kMmReady) != 0
                       : number == kUsageFault  ? (bank_[target].fpccr & kUfReady) != 0
                       : number == kBusFault    ? (shared & kBfReady) != 0
                       : number == kSecureFault ? (shared & kSfReady) != 0
                                                : true;
    if (!ready) {
      number = kHardFault;
      target = target || targets_secure(kHardFault, target);
    }
    const bool now = priority_of(number, target, true) < execution_priority() && enabled(number, target);
    if (!now && (shared & kHfReady) == 0) {
      lockup("saving the floating-point registers of an exception's frame failed");
      return false;
    }
    if (!ready) hard_fault_status_ |= hfsr::kForced;
    raised.number = number;
    report_fault(raised);
    set_pending(number, target, true);
    if (now) return false;
  }
  bank.fpccr &= ~kLspact;
  if (all_registers) {
    std::ranges::fill(s.s, 0);
    s.fpscr = 0;
  }
  return true;
}

// VLSTM: protect Secure floating-point state before calling Non-secure code.
Flow CortexM::lazy_store_fp(uint32_t address) {
  if (!secure_) return undefined();
  if (isa_.fp == Isa::None || !secure_fp_active_) return Flow::Next;
  Raised raised = check_fp_enabled(privileged(), true);
  if (!raised && lazy_fp_active()) raised = secure_fault(sfsr::kLazyState);
  if (!raised && (address & 7) != 0) {
    bank_[1].usage_fault_status |= ufsr::kUnaligned;
    raised = create(kUsageFault, true, ufsr::kUnaligned);
  }
  if (!raised && (bank_[1].fpccr & kLazy) == 0) {
    if (!claim(address, kFpFrame, true)) return hold(), Flow::Fault;
    const bool all_registers = (bank_[1].fpccr & kTreatAsSecure) != 0;
    const auto save = [&](uint32_t offset, uint32_t value) {
      if (!raised) raised = access(Access::Normal, true, address + offset, 4, privileged(), true, value);
    };
    for (uint32_t n = 0; n < 16; ++n) save(4 * n, s.s[n]);
    save(0x40, s.fpscr);
    for (uint32_t n = 0; n < 16 && all_registers; ++n) save(0x48 + 4 * n, s.s[16 + n]);
    if (!raised && all_registers) {
      std::ranges::fill(s.s, 0);
      s.fpscr = 0;
    }
  } else if (!raised) {
    prepare_lazy_fp(address, false);
  }
  if (raised) {
    raise(raised);
    return Flow::Fault;
  }
  fp_active_ = false;
  s.fp_ready = 0;
  return Flow::Next;
}

// VLLDM: and take it back.
Flow CortexM::lazy_load_fp(uint32_t address) {
  if (!secure_) return undefined();
  if (isa_.fp == Isa::None || !secure_fp_active_) return Flow::Next;
  Raised raised = check_fp_enabled(privileged(), true);
  if (!raised && (bank_[1].fpccr & kLspact) != 0) {
    bank_[1].fpccr &= ~kLspact;
  } else {
    if (!raised && (address & 7) != 0) {
      bank_[1].usage_fault_status |= ufsr::kUnaligned;
      raised = create(kUsageFault, true, ufsr::kUnaligned);
    }
    if (!raised && !claim(address, kFpFrame, false)) return hold(), Flow::Fault;
    const bool all_registers = (bank_[1].fpccr & kTreatAsSecure) != 0;
    uint32_t values[33];
    const auto load = [&](unsigned to, uint32_t offset) {
      if (!raised) raised = access(Access::Normal, false, address + offset, 4, privileged(), true, values[to]);
    };
    for (uint32_t n = 0; n < 17; ++n) load(n, 4 * n);
    for (uint32_t n = 0; n < 16 && all_registers; ++n) load(17 + n, 0x48 + 4 * n);
    if (raised) {
      raise(raised);
      return Flow::Fault;
    }
    std::copy_n(values, 16, s.s);
    s.fpscr = values[16] & kFpscrWritable;
    if (all_registers) std::copy_n(values + 17, 16, s.s + 16);
  }
  fp_active_ = true;
  s.fp_ready = 0;
  return Flow::Next;
}

}  // namespace costar::target::arm
