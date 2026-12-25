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
    return create(kMemManage, mpu_secure);
  }
  if (bus_.direct_read(address, 2) == nullptr) {
    bus_fault_status_ |= bfsr::kFetch;
    return create(kBusFault, secure_);
  }
  return {};
}

// The decoded code at `pc`.
CortexM::Location CortexM::locate(uint32_t pc, bool alone) {
  if (views_stale_) context_changed();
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
  const uint8_t* host = bus_.direct_read(page_address, 1);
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
    second = read_halfword(bus_.direct_read(pc + 2, 2));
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
    const uint8_t* next_host = bus_.direct_read(next, 2);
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
  if (!breakpoints_.empty() && breakpoints_.contains(pc)) insn.handler = kBreakpoint;
  return true;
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
  if (bus_.direct_write(address, 1) == nullptr) return *page;
  // From now on stores to it have to be noticed.
  for (View& view : views_) {
    for (unsigned n = 0; n < kDirectEntries && view.valid; ++n) {
      DirectAccess& entry = view.write[n];
      if (page_of(entry.start) + entry.offset == reinterpret_cast<uintptr_t>(host)) entry = no_access(n);
    }
  }
  return *page;
}

// Make `page` show the memory at `host` (nullptr: none).
void CortexM::attach(CodePage& page, const uint8_t* host) {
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
    const uint8_t* host = bus_.direct_read(base, 1);
    if (from == 0 && to == Bus::kPageSize - 1) {  // perhaps other memory is there now
      views_stale_ = true;
      const auto page = pages_.find(base);
      if (page != pages_.end() && page->second->host != host) {
        forget_code(*page->second, from, to);
        attach(*page->second, host);
      }
    }
    const auto pages = pages_by_host_.find(host);
    if (pages != pages_by_host_.end()) {
      for (CodePage* page : pages->second) forget_code(*page, from, to);
    }
    if (base == last_page) break;
  }
  if (views_stale_) cut();
}

// The bytes [from, to] of a page changed.
void CortexM::forget_code(CodePage& page, uint32_t from, uint32_t to) {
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
      value = 0;
      std::memcpy(&value, reinterpret_cast<const void*>(known.offset + address), size);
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
  Flow send_event() { return core.send_event(); }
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
      &&decode, &&page_end, &&breakpoint, &&in_block, &&self_branch, &&start_block,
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

}  // namespace costar::target::arm
