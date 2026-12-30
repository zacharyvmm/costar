// Execution: finding and decoding code, and the loop that runs it.
//
// Instructions are decoded once, into a CodePage per kilobyte of memory, where
// each one's `handler` says which piece of code below executes it: an operation
// of ops.hpp, a version of it for a common case, or something the loop itself
// has to do.  Every handler ends by jumping to the next instruction's.

#include <algorithm>
#include <bit>
#include <cstring>

#include "costar/target/arm/cortex_m.hpp"
#include "costar/target/arm/follower.hpp"
#include "costar/target/translate/arm_frontend.hpp"

namespace costar::target::arm {

static_assert(std::endian::native == std::endian::little);
static_assert(sizeof(Insn) == 20);

namespace {

// Common cases that are worth their own copy of an operation: where the
// condition holds, tests on what it names disappear.
#define COSTAR_ARM_COMMON(X)                                                                          \
  X(MovImmPlain, MovImm, i.flags == 0)                                                                \
  X(MovImmFlags, MovImm, i.flags == Insn::kSetFlags && i.amount == kCarryKept)                        \
  X(MovRegPlain, MovReg, i.flags == 0 && whole(i) && i.rd != 13)                                      \
  X(LslPlain, MovReg, i.flags == 0 && i.shift == Shift::Lsl && i.amount != 0 && i.rd != 13)           \
  X(LsrPlain, MovReg, i.flags == 0 && i.shift == Shift::Lsr && i.amount < 32 && i.rd != 13)           \
  X(LslFlags, MovReg, i.flags == Insn::kSetFlags && i.shift == Shift::Lsl && i.amount != 0 && i.rd != 13) \
  X(LsrFlags, MovReg, i.flags == Insn::kSetFlags && i.shift == Shift::Lsr && i.amount < 32 && i.rd != 13) \
  X(AsrFlags, MovReg, i.flags == Insn::kSetFlags && i.shift == Shift::Asr && i.amount < 32 && i.rd != 13) \
  X(AddImmPlain, AddImm, i.flags == 0 && i.rd != 13)                                                  \
  X(AddImmFlags, AddImm, i.flags == Insn::kSetFlags && i.rd != 13)                                    \
  X(SubImmPlain, SubImm, i.flags == 0 && i.rd != 13)                                                  \
  X(SubImmFlags, SubImm, i.flags == Insn::kSetFlags && i.rd != 13)                                    \
  X(AddRegPlain, AddReg, i.flags == 0 && whole(i) && i.rd != 13)                                      \
  X(AddRegShifted, AddReg, i.flags == 0 && i.shift == Shift::Lsl && i.amount != 0 && i.rd != 13)      \
  X(AddRegFlags, AddReg, i.flags == Insn::kSetFlags && whole(i) && i.rd != 13)                        \
  X(SubRegPlain, SubReg, i.flags == 0 && whole(i) && i.rd != 13)                                      \
  X(SubRegFlags, SubReg, i.flags == Insn::kSetFlags && whole(i) && i.rd != 13)                        \
  X(AndImmPlain, AndImm, i.flags == 0)                                                                \
  X(OrrImmPlain, OrrImm, i.flags == 0)                                                                \
  X(BicImmPlain, BicImm, i.flags == 0)                                                                \
  X(AndRegPlain, AndReg, i.flags == 0 && whole(i))                                                    \
  X(OrrRegPlain, OrrReg, i.flags == 0 && whole(i))                                                    \
  X(OrrRegShifted, OrrReg, i.flags == 0 && i.shift == Shift::Lsl && i.amount != 0)                    \
  X(EorRegPlain, EorReg, i.flags == 0 && whole(i))                                                    \
  X(EorRegLsr, EorReg, i.flags == 0 && i.shift == Shift::Lsr && i.amount < 32)                        \
  X(AndRegFlags, AndReg, i.flags == Insn::kSetFlags && whole(i))                                      \
  X(OrrRegFlags, OrrReg, i.flags == Insn::kSetFlags && whole(i))                                      \
  X(EorRegFlags, EorReg, i.flags == Insn::kSetFlags && whole(i))                                      \
  X(CmpRegWhole, CmpReg, whole(i))                                                                    \
  X(TstRegWhole, TstReg, whole(i))                                                                    \
  X(TstImmKept, TstImm, i.amount == kCarryKept)                                                       \
  X(MlaPlain, Mla, i.flags == 0)                                                                      \
  X(LdrOffset, LdrImm, i.flags == Insn::kPreIndex && ordinary(i.rd))                                  \
  X(LdrbOffset, LdrbImm, i.flags == Insn::kPreIndex && ordinary(i.rd))                                \
  X(LdrhOffset, LdrhImm, i.flags == Insn::kPreIndex && ordinary(i.rd))                                \
  X(LdrPost, LdrImm, i.flags == Insn::kWriteback && ordinary(i.rd) && i.rn != 13)                     \
  X(LdrbPost, LdrbImm, i.flags == Insn::kWriteback && ordinary(i.rd) && i.rn != 13)                   \
  X(LdrbPre, LdrbImm, i.flags == (Insn::kPreIndex | Insn::kWriteback) && ordinary(i.rd) && i.rn != 13) \
  X(LdrIndexed, LdrReg, i.flags == 0 && ordinary(i.rd))                                               \
  X(LdrbIndexed, LdrbReg, i.flags == 0 && ordinary(i.rd))                                             \
  X(LdrhIndexed, LdrhReg, i.flags == 0 && ordinary(i.rd))                                             \
  X(StrOffset, StrImm, i.flags == Insn::kPreIndex)                                                    \
  X(StrbOffset, StrbImm, i.flags == Insn::kPreIndex)                                                  \
  X(StrhOffset, StrhImm, i.flags == Insn::kPreIndex)                                                  \
  X(StrPost, StrImm, i.flags == Insn::kWriteback && i.rn != 13)                                       \
  X(StrbPost, StrbImm, i.flags == Insn::kWriteback && i.rn != 13)                                     \
  X(LdrdOffset, Ldrd, i.flags == Insn::kPreIndex)                                                     \
  X(StrdOffset, Strd, i.flags == Insn::kPreIndex)                                                     \
  X(Push, Stm, i.flags == (Insn::kPreIndex | Insn::kWriteback) && i.rn == 13)                         \
  X(Pop, Ldm, i.flags == Insn::kWriteback && i.rn == 13 && (i.imm & 0x8000) == 0)                     \
  X(PopPc, Ldm, i.flags == Insn::kWriteback && i.rn == 13 && (i.imm & 0x8000) != 0)                   \
  X(VldrSingle, Vldr, i.flags == Insn::kPreIndex)                                                     \
  X(VstrSingle, Vstr, i.flags == Insn::kPreIndex)                                                     \
  X(VaddSingle, Vadd, i.flags == 0)                                                                   \
  X(VsubSingle, Vsub, i.flags == 0)                                                                   \
  X(VmulSingle, Vmul, i.flags == 0)                                                                   \
  X(VfmaSingle, Vfma, i.flags == 0)

// B, by condition.
#define COSTAR_ARM_CONDITIONS(X) X(0) X(1) X(2) X(3) X(4) X(5) X(6) X(7) X(8) X(9) X(10) X(11) X(12) X(13) X(14)

constexpr bool whole(const Insn& i) { return i.shift == Shift::Lsl && i.amount == 0; }
constexpr bool ordinary(unsigned rd) { return rd != 13 && rd != 15; }

enum Handler : uint16_t {
  kDecode,      // not decoded yet; must be 0
  kPageEnd,     // past the last instruction of a page
  kBreakpoint,  // stop before this instruction
  kInBlock,     // in an IT block: `inner` executes it if its condition holds
  kSelfBranch,  // to itself: only an interrupt gets out
  kStartBlock,  // IT
  kWaiting,     // a branch back in a loop that may only wait; `inner` is the plain one
  kTranslated,  // enter translated code; `inner` executes the instruction if that can't run
  kFirstOp,     // one for each Op
  kLastOp = kFirstOp + kOpCount - 1,
#define X(name, op, condition) k##name,
  COSTAR_ARM_COMMON(X)
#undef X
#define X(condition) kBranch##condition,
  COSTAR_ARM_CONDITIONS(X)
#undef X
};

uint16_t handler_of(const Insn& i) {
#define X(name, operation, condition) \
  if (i.op == Op::operation && (condition)) return k##name;
  COSTAR_ARM_COMMON(X)
#undef X
  return static_cast<uint16_t>(kFirstOp + static_cast<unsigned>(i.op));
}

void choose_handler(Insn& insn, uint32_t address) {
  if (insn.it != 0) {
    insn.handler = kInBlock;
    insn.inner = handler_of(insn);
  } else if (insn.op == Op::B) {
    insn.handler = static_cast<uint16_t>(kBranch0 + insn.cond);
    if (insn.cond == kAlways && insn.imm == address) insn.handler = kSelfBranch;
  } else {
    insn.handler = insn.op == Op::It ? uint16_t{kStartBlock} : handler_of(insn);
  }
}

uint16_t read_halfword(const uint8_t* host) {
  uint16_t value;
  std::memcpy(&value, host, 2);
  return value;
}

constexpr uint32_t page_of(uint32_t address) { return address & ~(Bus::kPageSize - 1); }

}  // namespace

// ── Finding code ──────────────────────────────────────────────────────

// Whether an instruction may be fetched at `address`; the same holds for all
// of [first, last].
CortexM::Raised CortexM::check_fetch(uint32_t address, uint32_t& first, uint32_t& last) {
  bool mpu_secure = false;
  first = 0;
  last = 0xFFFF'FFFF;
  if (isa_.security) {
    const Attributes attributes = attribute(address, true, secure_);
    first = attributes.first;
    last = attributes.last;
    if (attributes.secure != secure_) return secure_fault(secure_ ? sfsr::kInvalidExit : sfsr::kInvalidEntry);
    mpu_secure = attributes.secure;
  }
  const Permission permission =
      protect(address, false, true, privileged(mpu_secure), mpu_secure, mpu_bypassed(mpu_secure));
  first = std::max(first, permission.first);
  last = std::min(last, permission.last);
  if (!permission.allowed) {
    bank_[mpu_secure].mem_fault_status |= mmfsr::kFetch;
    return create(kMemManage, mpu_secure, mmfsr::kFetch);
  }
  if (in_disabled_tcm(address) || bus_.fetch(address, 2) == nullptr) {
    bus_fault_status_ |= bfsr::kFetch;
    return create(kBusFault, secure_, bfsr::kFetch);
  }
  return {};
}

// The decoded code at `pc`.
CortexM::Location CortexM::locate(uint32_t pc, bool alone) {
  if (views_stale_ || rules_stale_) context_changed();
  DirectCode& known = view_->code[(pc >> Bus::kPageBits) % kCodeEntries];
  alone |= alone_at_ == pc;
  alone_at_ = 1;
  if (thumb_ != 0 && !alone && known.address == page_of(pc)) return {known.page, false};

  if (isa_.security && !secure_) {
    const Attributes attributes = attribute(pc, true, false);
    if (attributes.secure && attributes.callable && thumb_ != 0) {
      enter_secure_gateway(pc);
      return {nullptr, false};
    }
    if (attributes.secure) return raise(secure_fault(sfsr::kInvalidEntry)), Location{nullptr, false};
  }
  if (thumb_ == 0) return raise_usage_fault(ufsr::kInvalidState), Location{nullptr, false};
  uint32_t first, last;
  Raised raised = check_fetch(pc, first, last);
  if (raised) return raise(raised), Location{nullptr, false};

  const uint32_t page_address = page_of(pc);
  const uint8_t* host = bus_.fetch(page_address, 1);
  const bool uniform = first <= page_address && last >= page_address + (Bus::kPageSize - 1);
  if (uniform && !alone) {
    known = {page_address, &code_page(page_address, host)};
    return {known.page, false};
  }

  // Look at the rules again after each instruction.
  const uint16_t halfword = read_halfword(host + (pc - page_address));
  uint16_t second = 0;
  if (is_wide(halfword)) {
    raised = check_fetch(pc + 2, first, last);
    if (raised) return raise(raised), Location{nullptr, false};
    second = read_halfword(bus_.fetch(pc + 2, 2));
  }
  alone_->address = page_address;
  alone_->host = host;
  Insn& insn = alone_->insns[(pc - page_address) / 2];
  insn = decode(isa_, pc, halfword, second, static_cast<uint8_t>(s.it));
  choose_handler(insn, pc);
  return {alone_.get(), true};
}

// Decode the instruction s.r[15] is at, in its page.  False: it has to be
// executed on its own.
bool CortexM::decode_at(CodePage& page) {
  const uint32_t pc = s.r[15], index = (pc - page.address) / 2;
  const uint16_t halfword = read_halfword(page.host + 2 * index);
  uint16_t second = 0;
  if (is_wide(halfword) && index == CodePage::kEntries - 1) {
    // Its other half is on the next page: keep it only if everyone who may
    // execute this page may execute that one.
    const uint32_t next = page.address + CodePage::kSize;
    const bool secure = isa_.security && attribute(next, true, secure_).secure;
    const bool mpu_off = (bank_[secure].mpu_control & 1) == 0;
    const uint8_t* next_host = bus_.fetch(next, 2);
    const bool allowed = next_host != nullptr && secure == secure_ &&
                         protect(next, false, true, true, secure, mpu_off).allowed &&
                         protect(next, false, true, false, secure, mpu_off).allowed;
    if (!allowed) {
      alone_at_ = pc;
      return false;
    }
    code_page(next, next_host);  // so that stores there are noticed
    straddling_.push_back(&page);
    second = read_halfword(next_host);
  } else if (is_wide(halfword)) {
    second = read_halfword(page.host + 2 * index + 2);
  }
  Insn& insn = page.insns[index];
  insn = decode(isa_, pc, halfword, second, static_cast<uint8_t>(s.it));
  choose_handler(insn, pc);
  const bool translated = tier_ && insn.it == 0 && tier_->enters(pc);
  if (translated || (skips_loops_ && closes_waiting_loop(page, insn, pc))) {
    insn.inner = insn.handler;
    insn.handler = translated ? kTranslated : kWaiting;
  }
  if (!breakpoints_.empty() && breakpoints_.contains(pc)) insn.handler = kBreakpoint;
  return true;
}

// Whether `insn` branches back a little, over instructions that only count or wait.
bool CortexM::closes_waiting_loop(const CodePage& page, const Insn& insn, uint32_t pc) const {
  constexpr uint32_t kLongest = 64;  // bytes
  const bool goes_back = insn.op == Op::B && insn.it == 0 && insn.imm < pc && pc - insn.imm <= kLongest;
  if (!goes_back || insn.imm < page.address) return false;
  return may_wait(isa_, insn.imm, pc, page.host + (insn.imm - page.address));
}

// ── Pages of decoded code ─────────────────────────────────────────────

void CortexM::reset_page(CodePage& page) {
  for (uint32_t n = 0; n < CodePage::kEntries; ++n) page.insns[n].handler = kDecode;
  for (uint32_t n = 0; n < 2; ++n) page.insns[CodePage::kEntries + n].handler = kPageEnd;
}

CortexM::CodePage& CortexM::code_page(uint32_t address, const uint8_t* host) {
  std::unique_ptr<CodePage>& page = pages_[address];
  if (page != nullptr && page->host == host) return *page;
  if (page == nullptr) {
    page = std::make_unique<CodePage>();
    page->address = address;
    page->host = nullptr;
  }
  reset_page(*page);
  attach(*page, host);
  bus_.holds_code(address);
  if (bus_.direct_write(address, 1) == nullptr) return *page;
  if (tier_) {
    tier_->hold(host);
    for (const auto& view : views_) view->windows_known = false;
    tier_stale_ = true;
  }
  // From now on stores to it have to be noticed.
  for (const auto& view : views_) {
    for (unsigned n = 0; n < kDirectEntries && view->valid; ++n) {
      DirectAccess& entry = view->write[n];
      if (page_of(entry.start) + entry.offset == reinterpret_cast<uintptr_t>(host)) entry = no_access(n);
    }
  }
  return *page;
}

// Make `page` show the memory at `host` (nullptr: none).
void CortexM::attach(CodePage& page, const uint8_t* host) {
  ++code_version_;
  if (page.host != nullptr) {
    std::vector<CodePage*>& others = pages_by_host_[page.host];
    std::erase(others, &page);
    if (others.empty()) pages_by_host_.erase(page.host);
  }
  page.host = host;
  if (host != nullptr) pages_by_host_[host].push_back(&page);
}

// Memory changed: forget what was decoded from it.
void CortexM::memory_changed(uint32_t address, uint32_t size) {
  if (size == 0) return;
  const uint32_t last_page = page_of(address + size - 1);
  for (uint32_t base = page_of(address);; base += Bus::kPageSize) {
    const uint32_t from = std::max(address, base) - base;
    const uint32_t to = std::min(address + size - 1, base + Bus::kPageSize - 1) - base;
    const uint8_t* host = bus_.fetch(base, 1);
    if (from == 0 && to == Bus::kPageSize - 1) {  // perhaps other memory is there now
      views_stale_ = true;
      const auto page = pages_.find(base);
      if (page != pages_.end() && page->second->host != host) {
        forget_code(*page->second, from, to);
        attach(*page->second, host);
      }
    }
    const bool new_bytes = host != nullptr && !bus_.only_shown();
    const auto pages = pages_by_host_.find(host);
    if (new_bytes && pages != pages_by_host_.end()) {
      for (CodePage* page : pages->second) forget_code(*page, from, to);
    }
    if (tier_) {
      const bool changed = tier_->remapped(base, host) || (new_bytes && tier_->written(host + from, to - from + 1));
      if (changed) {  // perhaps the function that is running
        tier_stale_ = true;
        cut();
      }
    }
    if (base == last_page) break;
  }
  if (views_stale_) cut();
}

// The bytes [from, to] of a page changed.
void CortexM::forget_code(CodePage& page, uint32_t from, uint32_t to) {
  ++code_version_;
  const uint32_t first = from / 2, last = to / 2;
  for (uint32_t n = first == 0 ? 0 : first - 1; n <= last; ++n) page.insns[n].handler = kDecode;
  if (first != 0) return;
  const auto before = pages_.find(page.address - CodePage::kSize);
  if (before != pages_.end()) before->second->insns[CodePage::kEntries - 1].handler = kDecode;
}

// ── The loop ──────────────────────────────────────────────────────────

// The Cpu of ops.hpp.  Its fields are the loop's variables, so it must never
// be passed to a function that isn't inlined: slow() writes them back first.
struct Interpreter {
  CortexM& core;
  State& s;
  const Insn* insn;
  CortexM::CodePage* page;
  uint64_t left;
  CortexM::View* view;

  COSTAR_ALWAYS_INLINE uint32_t pc() const {
    return page->address + static_cast<uint32_t>(insn - page->insns.data()) * 2;
  }
  COSTAR_ALWAYS_INLINE uint32_t next(const Insn& i) const { return pc() + i.length; }

  template <class Function>
  COSTAR_ALWAYS_INLINE auto slow(Function function) {
    CortexM& to = core;
    to.left_ = left;
    s.r[15] = pc();
    const auto result = function(to);
    left = to.left_;
    return result;
  }

  template <unsigned size>
  COSTAR_ALWAYS_INLINE bool direct(const CortexM::DirectAccess& known, uint32_t address, unsigned flags) const {
    const uint32_t must_be_0 = (size - 1) & ((flags & Insn::kAligned) != 0 ? ~0u : core.trapped_offsets_);
    const bool ordinary = (flags & Insn::kUnprivileged) == 0;
    return address - known.start <= known.limit + (4 - size) && (address & must_be_0) == 0 && ordinary;
  }
  template <unsigned size>
  COSTAR_ALWAYS_INLINE bool load(uint32_t address, uint32_t& value, unsigned flags) {
    const CortexM::DirectAccess& known = view->read[(address >> Bus::kPageBits) % CortexM::kDirectEntries];
    if (direct<size>(known, address, flags)) [[likely]] {
      uint32_t loaded = 0;  // not memcpy() to `value`: see Ldm in ops.hpp
      std::memcpy(&loaded, reinterpret_cast<const void*>(known.offset + address), size);
      value = loaded;
      return true;
    }
    const uint64_t result = slow([=](CortexM& to) { return load_elsewhere(to, address, size, flags); });
    value = static_cast<uint32_t>(result);
    return result >> 32 == 0;
  }
  // Returns the value, with bit 32 set after a fault.
  [[gnu::noinline]] static uint64_t load_elsewhere(CortexM& core, uint32_t address, unsigned size, unsigned flags) {
    uint32_t value = 0;
    return core.load_slow(address, size, flags, value) ? value : uint64_t{1} << 32;
  }
  template <unsigned size>
  COSTAR_ALWAYS_INLINE bool store(uint32_t address, uint32_t value, unsigned flags) {
    const CortexM::DirectAccess& known = view->write[(address >> Bus::kPageBits) % CortexM::kDirectEntries];
    if (direct<size>(known, address, flags)) [[likely]] {
      std::memcpy(reinterpret_cast<void*>(known.offset + address), &value, size);
      return true;
    }
    return slow([=](CortexM& to) { return to.store_slow(address, size, flags, value); });
  }

  // The host's address of `words` words, if they are all in one page that may
  // be accessed directly.
  COSTAR_ALWAYS_INLINE static uint8_t* block(const auto& pages, uint32_t address, uint32_t words) {
    const CortexM::DirectAccess& known = pages[(address >> Bus::kPageBits) % CortexM::kDirectEntries];
    const uint32_t offset = address - known.start, last = 4 * (words - 1);  // too large for no words
    const bool is_direct = last <= known.limit && offset <= known.limit - last && address % 4 == 0;
    return is_direct ? reinterpret_cast<uint8_t*>(known.offset + address) : nullptr;
  }
  COSTAR_ALWAYS_INLINE const uint8_t* block_to_load(uint32_t address, uint32_t words) const {
    return block(view->read, address, words);
  }
  COSTAR_ALWAYS_INLINE uint8_t* block_to_store(uint32_t address, uint32_t words) const {
    return block(view->write, address, words);
  }

  bool load_exclusive(uint32_t address, unsigned size, uint32_t& value) {
    uint32_t loaded = 0;
    const bool done = slow([&](CortexM& to) { return to.load_exclusive(address, size, loaded); });
    value = loaded;
    return done;
  }
  bool store_exclusive(uint32_t address, unsigned size, uint32_t value, uint32_t& failed) {
    uint32_t status = 0;
    const bool done = slow([&](CortexM& to) { return to.store_exclusive(address, size, value, status); });
    failed = status;
    return done;
  }
  void clear_exclusive() { core.clear_exclusive(); }

  Flow branch_exchange(uint32_t target) {
    return slow([=](CortexM& to) { return to.branch_exchange(target); });
  }
  Flow leave_thumb(uint32_t target) { return core.leave_thumb(target); }
  Flow branch_non_secure(uint32_t target, bool link, uint32_t next) {
    return slow([=](CortexM& to) { return to.branch_non_secure(target, link, next); });
  }
  Flow supervisor_call() {
    return slow([](CortexM& to) { return to.supervisor_call(); });
  }
  Flow breakpoint_instruction(uint32_t number) {
    return slow([=](CortexM& to) { return to.breakpoint_instruction(number); });
  }
  Flow undefined() {
    return slow([](CortexM& to) { return to.undefined(); });
  }
  Flow unpredictable(const Insn&) {
    const Insn& i = *insn;
    return slow([&i](CortexM& to) { return to.unpredictable(i); });
  }
  Flow coprocessor(uint32_t number) {
    return slow([=](CortexM& to) { return to.coprocessor(number); });
  }
  Flow stack_overflow() {
    return slow([](CortexM& to) { return to.stack_overflow(); });
  }
  bool divide_by_zero_traps() {
    return slow([](CortexM& to) { return to.divide_by_zero_traps(); });
  }
  Flow wait_for_interrupt() {
    return slow([](CortexM& to) { return to.wait_for_interrupt(); });
  }
  Flow wait_for_event() {
    return slow([](CortexM& to) { return to.wait_for_event(); });
  }
  Flow send_event() {
    return slow([](CortexM& to) { return to.send_event(); });
  }
  Flow read_special(uint32_t number, uint32_t& value) {
    uint32_t read = 0;
    const Flow flow = slow([&](CortexM& to) { return to.read_special(number, read); });
    if (flow == Flow::Next) value = read;
    return flow;
  }
  Flow write_special(uint32_t number, unsigned mask, uint32_t value) {
    return slow([=](CortexM& to) { return to.write_special(number, mask, value); });
  }
  Flow change_masks(bool primask, bool faultmask, bool set) {
    return slow([=](CortexM& to) { return to.change_masks(primask, faultmask, set); });
  }
  Flow test_target(uint32_t address, bool other_state, bool unprivileged, uint32_t& result) {
    uint32_t response = 0;
    const Flow flow =
        slow([&](CortexM& to) { return to.test_target(address, other_state, unprivileged, response); });
    if (flow == Flow::Next) result = response;
    return flow;
  }
  bool prepare_fp() {
    return slow([](CortexM& to) { return to.prepare_fp(); });
  }
  Flow lazy_store_fp(uint32_t address) {
    return slow([=](CortexM& to) { return to.lazy_store_fp(address); });
  }
  Flow lazy_load_fp(uint32_t address) {
    return slow([=](CortexM& to) { return to.lazy_load_fp(address); });
  }
};

// Run from s.r[15], which is in `first_page`, until left_ is used up or
// something needs the run loop.
void CortexM::interpret(CodePage& first_page) {
  static const void* const kLabels[] = {
      &&decode, &&page_end, &&breakpoint, &&in_block, &&self_branch, &&start_block, &&waiting, &&translated,
#define X(name) &&op_##name,
      COSTAR_ARM_OPS(X)
#undef X
#define X(name, op, condition) &&common_##name,
      COSTAR_ARM_COMMON(X)
#undef X
#define X(condition) &&branch_##condition,
      COSTAR_ARM_CONDITIONS(X)
#undef X
  };

#define COSTAR_DISPATCH() goto* kLabels[c.insn->handler]
#define COSTAR_ADVANCE(length)            \
  do {                                    \
    if (--c.left == 0) goto time_is_up;   \
    c.insn += (length) >> 1;              \
    COSTAR_DISPATCH();                    \
  } while (0)
// To s.r[15].
#define COSTAR_BRANCH()                                                 \
  do {                                                                  \
    if (--c.left == 0) goto time_is_up_at_branch;                       \
    const uint32_t offset_ = c.s.r[15] - c.page->address;               \
    if (offset_ >= CodePage::kSize) goto other_page;                    \
    c.insn = &c.page->insns[offset_ >> 1];                              \
    COSTAR_DISPATCH();                                                  \
  } while (0)
#define COSTAR_FINISH(flow, length)                  \
  do {                                               \
    const Flow flow_ = (flow);                       \
    if (flow_ == Flow::Next) COSTAR_ADVANCE(length); \
    if (flow_ == Flow::Branch) COSTAR_BRANCH();      \
    if (flow_ == Flow::Sync) goto synchronize;       \
    if (flow_ == Flow::SyncBranch) goto leave;       \
    goto fault;                                      \
  } while (0)

  Interpreter c{*this, s, &first_page.insns[(s.r[15] - first_page.address) / 2], &first_page, left_, view_};
  if (c.insn->it != c.s.it) const_cast<Insn*>(c.insn)->handler = kDecode;
  COSTAR_DISPATCH();

decode:
  if (c.slow([&](CortexM& to) { return to.decode_at(*c.page); })) COSTAR_DISPATCH();
  left_ = c.left;
  return;

page_end: {
  c.s.r[15] = c.pc();
  goto other_page;
}
other_page: {
  const uint32_t target = c.s.r[15];
  const DirectCode& known = c.view->code[(target >> Bus::kPageBits) % kCodeEntries];
  if (known.address != page_of(target)) {
    left_ = c.left;
    return;
  }
  c.page = known.page;
  c.insn = &c.page->insns[(target - known.address) >> 1];
  if (c.insn->it != c.s.it) const_cast<Insn*>(c.insn)->handler = kDecode;
  COSTAR_DISPATCH();
}

breakpoint:
  c.s.r[15] = c.pc();
  left_ = c.left;
  return;

in_block: {
  Insn* const insn = const_cast<Insn*>(c.insn);
  if (insn->it != c.s.it) {
    insn->handler = kDecode;
    goto decode;
  }
  c.s.it = advance_it(insn->it);
  Insn* const next = insn + (insn->length >> 1);
  if (c.s.it != 0 && next->it != c.s.it && next->handler != kPageEnd) next->handler = kDecode;
  if (!passed(c.s, insn->cond)) COSTAR_ADVANCE(insn->length);
  goto* kLabels[insn->inner];
}

self_branch:
  c.left = 1;
  c.s.r[15] = c.insn->imm;
  COSTAR_BRANCH();

start_block: {  // IT: what follows has to have been decoded as part of it
  c.s.it = c.insn->imm;
  Insn* const next = const_cast<Insn*>(c.insn) + 1;
  if (next->it != c.s.it && next->handler != kPageEnd) next->handler = kDecode;
  COSTAR_ADVANCE(2);
}

waiting: {
  if (!passed(c.s, c.insn->cond)) COSTAR_ADVANCE(c.insn->length);
  const uint32_t at = c.pc();
  c.s.r[15] = c.insn->imm;
  if (--c.left == 0) goto time_is_up_at_branch;
  left_ = c.left;
  if (met_loop(at)) return;
  if (met_loops_.is_hopeless(at)) const_cast<Insn*>(c.insn)->handler = c.insn->inner;
  c.insn = &c.page->insns[(c.s.r[15] - c.page->address) >> 1];
  COSTAR_DISPATCH();
}

translated: {
  const Ran ran = c.slow([](CortexM& to) { return to.run_translated(); });
  if (ran == Ran::Stopped) return;
  if (ran == Ran::Nothing) goto* kLabels[c.insn->inner];
  if (c.left == 0) goto time_is_up_at_branch;
  goto other_page;
}

#define COSTAR_OP_HANDLER(name)                            \
  op_##name: {                                             \
    const Insn i = *c.insn;                                \
    COSTAR_FINISH(op(Is<Op::name>{}, c, i), i.length);     \
  }
  COSTAR_ARM_OPS(COSTAR_OP_HANDLER)

#define X(name, operation, condition)                      \
  common_##name: {                                         \
    const Insn i = *c.insn;                                \
    if (!(condition)) __builtin_unreachable();             \
    COSTAR_FINISH(op(Is<Op::operation>{}, c, i), i.length); \
  }
  COSTAR_ARM_COMMON(X)
#undef X

#define X(condition)                                       \
  branch_##condition: {                                    \
    if (!passed(c.s, condition)) COSTAR_ADVANCE(c.insn->length); \
    c.s.r[15] = c.insn->imm;                               \
    COSTAR_BRANCH();                                       \
  }
  COSTAR_ARM_CONDITIONS(X)
#undef X

time_is_up:
  c.s.r[15] = c.pc() + c.insn->length;
time_is_up_at_branch:
  left_ = 0;
  return;

synchronize:
  c.s.r[15] = c.pc() + c.insn->length;
leave:
  left_ = c.left - 1;
  return;

fault:  // as if it hadn't been executed, but it took its cycle
  c.s.r[15] = c.pc();
  c.s.it = c.insn->it;
  left_ = c.left - 1;
}

// ── Translated code ───────────────────────────────────────────────────

std::shared_ptr<const translate::Frontend> CortexM::translator() const {
  return std::make_shared<translate::ArmFrontend>(isa_, cache_check_.has_value());
}

void CortexM::use(std::shared_ptr<const translate::Library> library) {
  tier_ = std::make_unique<translate::Tier>(bus_, std::move(library));
  translate::Context& context = tier_->context();
  context.state = &s;
  context.core = this;
  context.load = &CortexM::load_for_tier;
  context.store = &CortexM::store_for_tier;
  context.load_block = &CortexM::load_block_for_tier;
  context.store_block = &CortexM::store_block_for_tier;
  context.read_special = &CortexM::read_special_for_tier;
  context.write_mask = &CortexM::write_mask_for_tier;
  context.exclusive = &exclusive_;
  context.other_cores = bus_.shared();
  context.execute = &CortexM::execute_for_tier;
  for (const uint32_t address : breakpoints_) tier_->set_breakpoint(address, true);
  for (const auto& [address, page] : pages_) {
    reset_page(*page);
    if (page->host != nullptr) tier_->hold(page->host);
  }
  forget_direct_accesses();
}

// Whether the present mode may access memory, for Tier.
translate::Tier::Answer CortexM::allows(uint32_t address, bool write, bool fetch) {
  if (in_disabled_tcm(address)) return {false, (config_.itcm_kb << 10) - 1};
  Attributes attributes;
  if (isa_.security) attributes = attribute(address, fetch, secure_);
  // A Secure access to Non-secure memory is checked by the Secure MPU, but
  // instructions have to be in memory of the state they run in.
  const bool attributed = !isa_.security || (fetch ? attributes.secure == secure_ : secure_ || !attributes.secure);
  const Permission permission = protect(address, write, fetch, privileged(), secure_, mpu_bypassed(secure_));
  return {attributed && permission.allowed, std::min(attributes.last, permission.last)};
}
translate::Tier::Answer CortexM::allows_stores(uint32_t address) {
  const translate::Tier::Answer read = allows(address, false, false), write = allows(address, true, false);
  return {read.allowed && write.allowed, std::min(read.last, write.last)};
}

// Finds out what translated code may do in the present mode.  False: not even run.
bool CortexM::prepare_tier() {
  View& view = *view_;
  if (!view.windows_known) {
    // Protection is changed a register at a time, and for a short while: what
    // follows takes as long as hundreds of instructions.
    constexpr unsigned kPatience = 8;
    if (++view.entries < kPatience) return false;
    view.windows_known = true;
    // Functions don't load the constants among their code, they contain them.
    const auto in_code = [&](const Watched& watched) { return tier_->in_code(watched.address, watched.size); };
    view.may_run = tier_->may_run([this](uint32_t address) { return allows(address, false, true); }) &&
                   std::ranges::none_of(watchpoints_, in_code);
    view.ram = view.rom = view.stack = {};
    view.stack_top = 1;  // no stack's
    if (view.may_run && watchpoints_.empty() && !cache_check_) {
      view.ram = tier_->window_for_stores([this](uint32_t address) { return allows_stores(address); });
      view.rom = tier_->window_for_loads([this](uint32_t address) { return allows(address, false, false); });
    }
  }
  tier_->context().ram = view.ram;
  tier_->context().rom = view.rom;
  if (view.may_run) prepare_stack();
  tier_stale_ = !view.may_run;
  return view.may_run;
}

// Memory protection may leave a gap between the stack and the rest, or make
// the stack the only memory that a thread may use.
void CortexM::prepare_stack() {
  View& view = *view_;
  const uint32_t top = s.r[13] - 4;  // it grows downwards from its end
  if (is_in(view.ram, top)) {
    tier_->context().stack = view.ram;
    return;
  }
  if (!is_in(view.stack, top) && view.stack_top != s.r[13] && watchpoints_.empty() && !cache_check_) {
    view.stack = tier_->window_around(top, [this](uint32_t address) { return allows_stores(address); });
    view.stack_top = s.r[13];
  }
  tier_->context().stack = view.stack;
}

CortexM::Ran CortexM::run_translated() {
  if (tier_stale_ && !prepare_tier()) return Ran::Nothing;
  if (!is_in(tier_->context().stack, s.r[13] - 4)) prepare_stack();
  const uint32_t pc = s.r[15];
  const uint64_t left = left_;
  const translate::Exit out = tier_->run(pc, left);
  s.r[15] = static_cast<uint32_t>(out.where);
  if ((out.where & (translate::kTrapped | translate::kLeave)) != 0) {
    // One of the calls below set left_, which counts the instruction too, and
    // may have been cut short since.
    left_ -= 1;
    return Ran::Stopped;
  }
  left_ = out.left;
  if ((out.where & translate::kWaits) != 0) {
    met_long_loop(tier_->context());
    if (waiting_ == nullptr) return Ran::Some;
    slice_end_ -= std::exchange(left_, 0);
    return Ran::Stopped;
  }
  if (out.left != left) return Ran::Some;
  if (!tier_->enters(pc)) {
    Insn& insn = view_->code[(pc >> Bus::kPageBits) % kCodeEntries].page->insns[pc % CodePage::kSize / 2];
    insn.handler = insn.inner;
  }
  return Ran::Nothing;
}

// How translated code goes on after the core has done something for it, which
// had `left` cycles before.
translate::Outcome CortexM::outcome(bool done, uint64_t left) const {
  if (!done) return translate::Outcome::Trapped;
  return left_ != left || tier_stale_ ? translate::Outcome::Leave : translate::Outcome::Done;
}

// Memory outside of the windows: as the interpreter finds it, by page.
uint8_t* CortexM::direct_for_tier(uint32_t address, unsigned size, unsigned flags, bool write) const {
  const DirectAccess& known = (write ? view_->write : view_->read)[(address >> Bus::kPageBits) % kDirectEntries];
  const uint32_t must_be_0 = (size - 1) & ((flags & Insn::kAligned) != 0 ? ~0u : trapped_offsets_);
  const bool ordinary = (flags & Insn::kUnprivileged) == 0;
  const bool is_direct = address - known.start <= known.limit + (4 - size) && (address & must_be_0) == 0 && ordinary;
  return is_direct ? reinterpret_cast<uint8_t*>(known.offset + address) : nullptr;
}

translate::Loaded CortexM::load_for_tier(translate::Context& context, uint32_t address, uint32_t how, uint32_t pc,
                                         uint64_t left) {
  CortexM& core = core_of(context);
  const unsigned size = how & 0xFF, flags = how >> 8;
  uint32_t value = 0;
  if (const uint8_t* const direct = core.direct_for_tier(address, size, flags, false)) {
    std::memcpy(&value, direct, size);
    return {value, translate::Outcome::Done};
  }
  core.left_ = left;
  core.s.r[15] = pc;
  const bool done = core.load_slow(address, size, flags, value);
  return {value, core.outcome(done, left)};
}

translate::Outcome CortexM::store_for_tier(translate::Context& context, uint32_t address, uint32_t how, uint32_t value,
                                           uint32_t pc, uint64_t left) {
  CortexM& core = core_of(context);
  const unsigned size = how & 0xFF, flags = how >> 8;
  if (uint8_t* const direct = core.direct_for_tier(address, size, flags, true)) {
    std::memcpy(direct, &value, size);
    return translate::Outcome::Done;
  }
  core.left_ = left;
  core.s.r[15] = pc;
  return core.outcome(core.store_slow(address, size, flags, value), left);
}

translate::Outcome CortexM::load_block_for_tier(translate::Context& context, uint32_t address, uint32_t* values,
                                                uint32_t count, uint32_t pc, uint64_t left) {
  CortexM& core = core_of(context);
  core.left_ = left;
  core.s.r[15] = pc;
  bool done = true;
  for (uint32_t n = 0; n < count && done; ++n) {
    if (const uint8_t* const direct = core.direct_for_tier(address + 4 * n, 4, Insn::kAligned, false)) {
      std::memcpy(&values[n], direct, 4);
    } else {
      done = core.load_slow(address + 4 * n, 4, Insn::kAligned | followed_by(count - 1 - n), values[n]);
    }
  }
  return core.outcome(done, left);
}

translate::Outcome CortexM::store_block_for_tier(translate::Context& context, uint32_t address, const uint32_t* values,
                                                 uint32_t count, uint32_t pc, uint64_t left) {
  CortexM& core = core_of(context);
  core.left_ = left;
  core.s.r[15] = pc;
  bool done = true;
  for (uint32_t n = 0; n < count && done; ++n) {
    if (uint8_t* const direct = core.direct_for_tier(address + 4 * n, 4, Insn::kAligned, true)) {
      std::memcpy(direct, &values[n], 4);
    } else {
      done = core.store_slow(address + 4 * n, 4, Insn::kAligned | followed_by(count - 1 - n), values[n]);
    }
  }
  return core.outcome(done, left);
}

uint32_t CortexM::read_special_for_tier(translate::Context& context, uint32_t number) {
  uint32_t value = 0;
  core_of(context).read_special(number, value);
  return value;
}

translate::Outcome CortexM::write_mask_for_tier(translate::Context& context, uint32_t number, uint32_t value,
                                                uint32_t pc, uint64_t left) {
  CortexM& core = core_of(context);
  core.left_ = left;
  core.s.r[15] = pc;
  core.write_special(number, 0, value);
  return core.outcome(true, left);
}

// One of the instructions that need the core's own state.
translate::Exit CortexM::execute_for_tier(translate::Context& context, uint32_t pc, uint64_t left) {
  CortexM& core = core_of(context);
  const DirectCode& known = core.view_->code[(pc >> Bus::kPageBits) % kCodeEntries];
  if (known.address != page_of(pc)) return {pc, left};  // the interpreter does it
  const Insn* const insn = &known.page->insns[pc % CodePage::kSize / 2];
  core.left_ = left;
  core.s.r[15] = pc;
  if (insn->handler == kDecode && !core.decode_at(*known.page)) return {pc, left};
  if (insn->it != 0) return {pc, left};

  const Insn i = *insn;
  Interpreter c{core, core.s, insn, known.page, left, core.view_};
  Flow flow;
  switch (i.op) {
#define COSTAR_ARM_EXECUTE(name) \
  case Op::name: flow = op(Is<Op::name>{}, c, i); break;
    COSTAR_ARM_EXECUTE(Mrs)
    COSTAR_ARM_EXECUTE(Msr)
    COSTAR_ARM_EXECUTE(Cps)
#undef COSTAR_ARM_EXECUTE
    default: return {pc, left};
  }
  if (flow == Flow::Fault) return {pc | translate::kTrapped, left};
  const uint32_t next = pc + i.length;
  const bool leaves = flow != Flow::Next || core.outcome(true, left) == translate::Outcome::Leave;
  return {next | (leaves ? translate::kLeave : 0), left - 1};
}

}  // namespace costar::target::arm
