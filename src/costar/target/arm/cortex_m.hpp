#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include "costar/target/arm/cache_check.hpp"
#include "costar/target/arm/decode.hpp"
#include "costar/target/arm/ops.hpp"
#include "costar/target/arm/state.hpp"
#include "costar/target/board.hpp"
#include "costar/target/core.hpp"
#include "costar/target/loops.hpp"
#include "costar/target/translate/tier.hpp"

namespace costar::target::arm {

// Exception numbers.  External interrupt n is exception 16 + n.
enum Exception : unsigned {
  kNone = 0,
  kReset = 1,
  kNmi = 2,
  kHardFault = 3,
  kMemManage = 4,
  kBusFault = 5,
  kUsageFault = 6,
  kSecureFault = 7,
  kSvCall = 11,
  kDebugMonitor = 12,
  kPendSv = 14,
  kSysTick = 15,
  kFirstIrq = 16,
  kHeld = ~0u,  // none: the instruction has to wait for another core (Bus::held())
};

// Bits of the fault status registers: MMFSR, BFSR, UFSR, HFSR and SFSR.
namespace mmfsr {
inline constexpr uint32_t kFetch = 1 << 0, kData = 1 << 1, kUnstacking = 1 << 3, kStacking = 1 << 4, kLazyFp = 1 << 5,
                          kAddressValid = 1 << 7;
}
namespace bfsr {
inline constexpr uint32_t kFetch = 1 << 0, kData = 1 << 1, kUnstacking = 1 << 3, kStacking = 1 << 4, kLazyFp = 1 << 5,
                          kAddressValid = 1 << 7;
}
namespace ufsr {
inline constexpr uint32_t kUndefined = 1 << 0, kInvalidState = 1 << 1, kInvalidPc = 1 << 2, kNoCoprocessor = 1 << 3,
                          kStackOverflow = 1 << 4, kUnaligned = 1 << 8, kDivideByZero = 1 << 9;
}
namespace hfsr {
inline constexpr uint32_t kVectorTable = 1 << 1, kForced = 1u << 30, kDebugEvent = 1u << 31;
}
namespace sfsr {
inline constexpr uint32_t kInvalidEntry = 1 << 0, kInvalidSignature = 1 << 1, kInvalidReturn = 1 << 2,
                          kAttribution = 1 << 3, kInvalidExit = 1 << 4, kLazyFp = 1 << 5, kAddressValid = 1 << 6,
                          kLazyState = 1 << 7;
}

// Which core this is, and the options its chip maker chose.  Read from a
// CoreSpec: `params` may set
//   fpu            "none", "sp" or "dp" (or a bool)
//   mpu_regions    0 to 16
//   sau_regions    0 to 8 (Cortex-M23 and M33; security = false: no TrustZone)
//   security       bool
//   priority_bits  2 to 8
//   vtor, vtor_ns  the vector table's address at reset
//   bitband        bool (Cortex-M3 and M4)
//   systick_ref_divider  SysTick's reference clock is the core's / this; 0: there is none
//   cpuid          CPUID, for another revision of the same core
//   icache_kb, dcache_kb  0, or 4 to 64 (Cortex-M7; 16)
//   itcm_kb, dtcm_kb      tightly coupled memory at 0 and at 0x20000000, enabled at reset (Cortex-M7; 0)
//   cache_check    bool: warn when DMA uses memory that the data cache may differ from (see cache_check.hpp)
//   idau           "first-last:ns|nsc|s, ..." what the chip says about addresses (else Non-secure)
struct Config {
  std::string name = {};
  Isa isa = {};
  uint32_t cpuid = 0;
  bool has_vtor = true;
  bool has_bitband = false;
  bool has_caches = false;  // cache registers, as firmware sets them up; the caches themselves have no effect
  uint32_t icache_kb = 16, dcache_kb = 16;
  uint32_t itcm_kb = 0, dtcm_kb = 0;
  bool cache_check = false;
  unsigned irq_lines = 240;
  unsigned priority_bits = 4;
  unsigned mpu_regions = 8;
  unsigned sau_regions = 0;
  uint32_t vtor = 0, vtor_ns = 0;
  uint32_t systick_ref_divider = 0;
  struct Attribution {
    uint32_t first, last;
    bool secure, callable;
  };
  std::vector<Attribution> idau = {};
};
Config read_config(const CoreSpec& spec);

// The Cortex-M types of the catalog.
void add_core_types(CoreTypes& types);

// Registers that exist once per security state; [1] is the Secure one.  Without
// the Security Extension only [0] is used.  All fields are 32 bits wide so
// that a snapshot has no undefined bytes.
struct Bank {
  uint32_t main_sp, process_sp;  // but the active one is in State::r[13]
  uint32_t main_limit, process_limit;
  uint32_t unprivileged, process_stack;  // CONTROL.nPRIV, SPSEL
  uint32_t primask, faultmask, basepri;
  uint32_t vtor, ccr, scr, prigroup, cpacr;
  uint32_t mem_fault_enabled, usage_fault_enabled;
  uint32_t mem_fault_status, usage_fault_status, mem_fault_address;
  uint32_t priority[16];  // of the system exceptions
  uint32_t pending, active;  // of the system exceptions, by number
  uint32_t fpccr, fpcar, fpdscr;
  uint32_t mpu_control, mpu_region, mpu_base[16], mpu_attributes[16], mair[2];
  // SysTick, counted in its own ticks (see systick.cpp).
  uint32_t tick_control, tick_reload, tick_counted, tick_value;
  uint64_t tick_anchor;
};
static_assert(std::has_unique_object_representations_v<Bank>);

// One Cortex-M processor.
//
// run() alternates between taking exceptions, one at a time, and interpret(),
// which executes instructions until something needs attention: its slice of
// cycles is used up, or an instruction cut it short.
class CortexM final : public Core {
 public:
  CortexM(Chip& chip, Bus& bus, Config config);

  void reset(uint32_t entry) override;
  void run(uint64_t budget) override;
  void request_stop() override;
  uint64_t cycles() const override { return slice_end_ - left_; }
  uint64_t idle_cycles() const override;
  void skip(uint64_t count) override;
  bool sleeps_deeply() const override { return sleeping_ && (bank_[secure_].scr & 4) != 0; }
  void stop_timers(bool stopped) override;
  void receive_event() override;
  void set_irq(unsigned line, bool level) override;
  void dma_accessed(uint32_t address, uint32_t size, bool write) override;

  const std::vector<Register>& registers() const override { return registers_; }
  uint64_t read_register(size_t index) const override;
  void write_register(size_t index, uint64_t value) override;
  uint32_t pc() const override { return s.r[15]; }
  void set_breakpoint(uint32_t address, bool on) override;
  bool at_breakpoint() const override { return at_breakpoint_; }
  void pass_breakpoint() override { at_breakpoint_ = true; }
  bool set_watchpoint(uint32_t address, uint32_t size, Watch kind, bool on) override;
  // LR has a special value for returns from exceptions, and to code of the other security state.
  std::optional<uint32_t> returns_to() const override {
    return s.r[14] >= 0xFE00'0000 ? std::nullopt : std::optional(s.r[14] & ~1u);
  }
  std::optional<uint32_t> watch_hit() const override { return watch_hit_; }
  std::span<const Touch> watched() const override { return watched_; }
  bool observe(InstructionObserver* observer) override;
  bool observe_exceptions(ExceptionObserver* observer) override { return exceptions_ = observer, true; }

  void skip_loops(bool on) override;
  uint64_t skipped() const override { return skipped_; }

  std::shared_ptr<const translate::Frontend> translator() const override;
  void use(std::shared_ptr<const translate::Library> library) override;

  void state(StateIo& io) override;

  // ── What instructions need from the core (see ops.hpp) ──────────────
  // `s.r[15]` is the instruction's address, and cycles() counts those before.
  State s{};

  bool load_slow(uint32_t address, unsigned size, unsigned flags, uint32_t& value);
  bool store_slow(uint32_t address, unsigned size, unsigned flags, uint32_t value);
  bool load_exclusive(uint32_t address, unsigned size, uint32_t& value);
  bool store_exclusive(uint32_t address, unsigned size, uint32_t value, uint32_t& failed);
  void clear_exclusive() { exclusive_ = 0; }

  Flow branch_exchange(uint32_t target);
  Flow leave_thumb(uint32_t target);
  Flow branch_non_secure(uint32_t target, bool link, uint32_t next);
  Flow supervisor_call();
  Flow breakpoint_instruction(uint32_t number);
  Flow undefined();
  Flow unpredictable(const Insn& insn);
  Flow coprocessor(uint32_t number);
  Flow stack_overflow();
  bool divide_by_zero_traps();
  Flow wait_for_interrupt();
  Flow wait_for_event();
  Flow send_event();
  Flow read_special(uint32_t number, uint32_t& value);
  Flow write_special(uint32_t number, unsigned mask, uint32_t value);
  Flow change_masks(bool primask, bool faultmask, bool set);
  Flow test_target(uint32_t address, bool other_state, bool unprivileged, uint32_t& result);
  bool prepare_fp();
  Flow lazy_store_fp(uint32_t address);
  Flow lazy_load_fp(uint32_t address);

 private:
  friend struct Interpreter;

  // ── Running (cortex_m.cpp, interpreter.cpp) ─────────────────────────
  // Decoded instructions of one page of memory, by halfword.  Those not
  // decoded yet, or changed since, have the handler that decodes them; the
  // two after the last one leave the page.
  struct CodePage {
    static constexpr uint32_t kSize = Bus::kPageSize;
    static constexpr uint32_t kEntries = kSize / 2;
    uint32_t address;
    const uint8_t* host;
    std::array<Insn, kEntries + 2> insns;
  };
  // Memory that instructions may access directly, for one mode: address and
  // address + size - 1 are in [start, start + limit + 3].
  struct DirectAccess {
    uint32_t start, limit;
    uintptr_t offset;  // from a guest address to the host's
  };
  struct DirectCode {
    uint32_t address;
    CodePage* page;
  };
  // Where accesses are allowed that may have to go through the bus: to devices, mostly.
  struct Allowed {
    uint32_t first = 1, last = 0;
    bool device = false;  // for the architecture
    bool contains(uint32_t address) const { return address >= first && address <= last; }
  };
  static constexpr unsigned kDirectEntries = 128, kCodeEntries = 64, kAllowedEntries = 32;
  // The registers of an MPU that say what is allowed.
  struct Rules {
    uint32_t control = 0;
    std::array<uint32_t, 16> base{}, attributes{};
    std::array<uint32_t, 2> mair{};
    bool operator==(const Rules&) const = default;
  };
  // What is directly accessible in one mode (security, privilege, and whether
  // the MPU is bypassed), with these rules if it isn't.  An RTOS changes them
  // with each thread switch, and comes back to the same few.
  struct View {
    bool valid = false;
    unsigned mode = 0;
    uint64_t digest = 0;  // of the rules
    Rules rules;
    std::array<DirectAccess, kDirectEntries> read, write;
    std::array<std::array<Allowed, kAllowedEntries>, 2> allowed;  // loads, stores
    std::array<DirectCode, kCodeEntries> code;
    // For translated code, by prepare_tier(): what it may use, and whether it may run.
    bool windows_known = false, may_run = false;
    unsigned entries = 0;  // by the interpreter instead, since something changed
    translate::Window ram, rom;
    translate::Window stack;  // around stack_top, the last one asked for
    uint32_t stack_top = 0;
  };

  struct Location {
    CodePage* page;  // nullptr: fetching raised an exception
    bool alone;      // only this instruction may be executed from it
  };
  Location locate(uint32_t pc, bool alone);
  void interpret(CodePage& page);
  bool decode_at(CodePage& page);
  bool closes_waiting_loop(const CodePage& page, const Insn& insn, uint32_t pc) const;

  // Loops that wait (loops.cpp).
  struct LoopView;
  struct Waiting;
  struct Recording;
  struct EndRecording {
    void operator()(Recording* recording) const;
  };
  bool met_loop(uint32_t at);  // the current instruction: run() may have to look at it afterwards
  void met_long_loop(translate::Context& context);  // the same for one that translated code was in
  void go_round(uint64_t end);  // it does: skip turns if that's possible before `end`, or record one
  bool turn_allowed(MetLoop& met);
  uint64_t loop_mode() const;
  void follow(CodePage& page);  // the instruction at s.r[15], before
  void followed();              // and after it was executed
  void recording_failed();
  void stop_recording();
  void pause_recording();
  void resume_recording();
  void forget_loops();
  std::optional<SteadyRegister> steady_system(uint32_t address, unsigned size) const;

  // Translated code: how it went from s.r[15], with left_ cycles.
  enum class Ran {
    Nothing,  // the interpreter has to execute the next instruction
    Some,
    Stopped,  // the slice is over
  };
  Ran run_translated();
  bool prepare_tier();
  void prepare_stack();
  translate::Tier::Answer allows_stores(uint32_t address);
  translate::Tier::Answer allows(uint32_t address, bool write, bool fetch);
  static CortexM& core_of(translate::Context& context) { return *static_cast<CortexM*>(context.core); }
  translate::Outcome outcome(bool done, uint64_t left) const;
  uint8_t* direct_for_tier(uint32_t address, unsigned size, unsigned flags, bool write) const;
  static translate::Loaded load_for_tier(translate::Context& context, uint32_t address, uint32_t how, uint32_t pc,
                                         uint64_t left);
  static translate::Outcome store_for_tier(translate::Context& context, uint32_t address, uint32_t how, uint32_t value,
                                           uint32_t pc, uint64_t left);
  static translate::Outcome load_block_for_tier(translate::Context& context, uint32_t address, uint32_t* values,
                                                uint32_t count, uint32_t pc, uint64_t left);
  static translate::Outcome store_block_for_tier(translate::Context& context, uint32_t address, const uint32_t* values,
                                                 uint32_t count, uint32_t pc, uint64_t left);
  static uint32_t read_special_for_tier(translate::Context& context, uint32_t number);
  static translate::Outcome write_mask_for_tier(translate::Context& context, uint32_t number, uint32_t value, uint32_t pc,
                                                uint64_t left);
  static translate::Exit execute_for_tier(translate::Context& context, uint32_t pc, uint64_t left);

  CodePage& code_page(uint32_t address, const uint8_t* host);
  void attach(CodePage& page, const uint8_t* host);
  void reset_page(CodePage& page);
  void forget_code(CodePage& page, uint32_t from, uint32_t to);
  void memory_changed(uint32_t address, uint32_t size);
  void forget_views();  // for good,
  void forget_rules();  // or until the MPU's registers are again as they were
  View* find_view(unsigned mode);  // nullptr: there is none yet
  View& make_view(unsigned mode);
  Rules rules_of(unsigned mode) const;
  static uint64_t digest_of(const Rules& rules, unsigned regions);
  unsigned mode_of(bool secure, bool is_privileged) const {
    return secure << 2 | is_privileged << 1 | mpu_bypassed(secure);
  }
  void forget_direct_accesses();  // as seen from outside run(): nothing the program can tell
  // An entry that no address maps to: it belongs to another slot.
  static DirectAccess no_access(unsigned slot) { return {(slot ^ kDirectEntries / 2) * Bus::kPageSize, 0, 0}; }

  // End the slice after the current instruction.
  void cut();
  // Mode, privilege, stack or protection changed.
  void context_changed();

  bool handler_mode() const { return ipsr_ != 0; }
  bool privileged(bool secure) const { return handler_mode() || bank_[secure].unprivileged == 0; }
  bool privileged() const { return privileged(secure_); }
  bool process_stack_active() const { return !handler_mode() && bank_[secure_].process_stack != 0; }
  uint32_t psr() const;
  void write_psr(uint32_t value);  // APSR, IPSR, EPSR
  void park_sp();                  // r13 to its bank, before the active stack changes,
  void unpark_sp();                // and back after
  uint32_t read_sp(bool secure, bool process) const;
  void write_sp(bool secure, bool process, uint32_t value);
  uint32_t control(bool secure) const;
  void write_control(bool secure, uint32_t value);

  // ── Memory (memory.cpp) ─────────────────────────────────────────────
  enum class Access { Normal, Stack, LazyFp, Fetch, Vector };
  struct Attributes {
    bool secure = false;  // of the address
    bool callable = false;
    std::optional<uint8_t> sau_region, idau_region;
    uint32_t first = 0, last = 0xFFFF'FFFF;  // the same holds from here to there
  };
  struct Permission {
    bool allowed = true;
    bool device = false;
    std::optional<uint8_t> region;
    uint32_t first = 0, last = 0xFFFF'FFFF;
  };
  // An exception an access or instruction caused, before it is made pending.
  struct Raised {
    unsigned number = kNone;
    bool secure = false;
    unsigned original = kNone;  // before escalation to HardFault
    bool original_secure = false;
    bool lockup = false;
    bool terminal = false;       // reading the vector failed: the exception can't be entered
    bool while_entering = false; // in enter(), after the frame was stacked
    uint32_t status = 0;         // the bits it set in the original fault's status register
    explicit operator bool() const { return number != kNone; }
  };
  Attributes attribute(uint32_t address, bool fetch, bool from_secure) const;
  Permission protect(uint32_t address, bool write, bool fetch, bool is_privileged, bool secure, bool bypass) const;
  bool mpu_bypassed(bool secure) const;
  Raised access(Access kind, bool write, uint32_t address, unsigned size, bool is_privileged, bool secure,
                uint32_t& value);
  Raised check_fetch(uint32_t address, uint32_t& first, uint32_t& last);
  bool data_access(bool write, uint32_t address, unsigned size, unsigned flags, uint32_t& value);
  bool bus_access(bool write, uint32_t address, unsigned size, uint32_t& value);
  // Whether firmware has turned off the instruction TCM there.  The core's accesses go to its AXI port
  // instead, where no chip has anything at these addresses.  The Bus still has the memory with its
  // contents, for debuggers, DMA and when it is turned on again.
  bool in_disabled_tcm(uint32_t address) const {
    return (itcm_control_ & 1) == 0 && address < config_.itcm_kb << 10;
  }
  // The second half of access(): it is allowed.
  Raised reach(Access kind, bool write, uint32_t address, unsigned size, bool is_privileged, bool secure,
               uint32_t& value);
  Allowed& allowed_near(uint32_t address, bool write) {
    return view_->allowed[write][(address >> Bus::kPageBits) % kAllowedEntries];
  }
  // Whether an ordinary access is allowed, by the present view: views_stale_ and rules_stale_ aren't set.
  bool is_allowed(bool write, uint32_t address);
  void remember(bool write, uint32_t address);
  CacheCheck::Policy cache_policy(uint32_t address) const;  // of a data access
  void cache_policy_changed();
  void check_cached(bool write, uint32_t address, unsigned size);

  // ── Exceptions (exceptions.cpp) ─────────────────────────────────────
  bool is_banked(unsigned number) const;
  bool targets_secure(unsigned number, bool secure) const;
  bool is_active(unsigned number, bool secure) const;
  void set_active(unsigned number, bool secure, bool on);
  void set_pending(unsigned number, bool secure, bool on);
  int priority_of(unsigned number, bool secure, bool group) const;
  int group_priority(int priority, bool secure) const;
  int active_priority() const;
  int execution_priority() const { return masked_priority(true); }
  int masked_priority(bool with_primask) const;
  bool negative_priority_requested(bool secure) const;
  bool enabled(unsigned number, bool secure) const;
  void pending_changed();   // or priorities, enables
  void priority_changed();  // the execution priority
  bool wakes() const;

  Raised create(unsigned number, bool secure, uint32_t status = 0) const;
  Raised more_urgent(const Raised& a, const Raised& b) const;
  void pend(const Raised& raised);
  void report_fault(const Raised& raised);
  std::string describe_fault(const Raised& raised) const;
  std::string mode_name() const;  // for messages
  bool raise(const Raised& raised);  // for the current instruction; always false
  bool hold();                       // the same
  bool claim(uint32_t address, uint32_t size, bool write);
  bool claim_frame(uint32_t sp, bool returning);
  uint32_t next_instruction() const;  // after the one just executed, for the observer
  bool raise_usage_fault(uint32_t status);
  Raised secure_fault(uint32_t status);

  void take_exception();
  Raised push_frame(uint32_t return_address);
  Raised push_callee_registers(bool tail_chained);
  Raised enter(unsigned number, bool tail_chained, bool secure, bool ignore_stack_faults);
  void arrive_derived(Raised derived, unsigned original, bool original_secure);
  void activate(unsigned number, bool secure);
  void deactivate(unsigned number, bool secure);
  void pend_again(unsigned number);
  void exception_return(uint32_t exc_return);
  Raised end_exception(uint32_t& exc_return);
  Raised pop_frame(uint32_t exc_return);
  Flow function_return();
  bool enter_secure_gateway(uint32_t pc);
  struct StackName {
    bool secure, process, handler;  // whose, which, and for which mode
  };
  Raised stack_access(bool write, uint32_t frame, uint32_t offset, const StackName& stack, uint32_t& value);
  uint8_t* direct_frame(const StackName& stack, uint32_t frame, bool write);
  Raised read_vector(unsigned number, bool secure, uint32_t& vector);
  struct Limit {
    uint32_t value;
    bool applies;
  };
  Limit stack_limit(bool secure, bool process) const;
  Raised set_entry_sp(bool secure, bool process, uint32_t value);
  void lockup(const std::string& why);
  void check_initial_stack();

  bool coprocessor_enabled(unsigned number, bool is_privileged, bool secure, bool& fault_secure) const;
  Raised check_fp_enabled(bool is_privileged, bool secure);
  bool save_lazy_fp();
  void prepare_lazy_fp(uint32_t address, bool apply_limit);
  bool lazy_fp_active() const { return (bank_[fp_secure_].fpccr & 1) != 0; }

  // ── SysTick (systick.cpp) ───────────────────────────────────────────
  uint64_t tick_now(const Bank& bank) const;
  uint64_t tick_divider(const Bank& bank) const;
  uint64_t next_zero(const Bank& bank) const;  // in ticks; UINT64_MAX: never
  bool sync_tick(Bank& bank) const;
  bool sync_tick(bool secure);                 // count up to now
  void write_tick_control(bool secure, uint32_t value);
  void ticks_changed();                        // recompute when run() must look again
  void run_ticks();                            // that time has come

  // ── System registers (system_registers.cpp) ─────────────────────────
  bool is_system_address(uint32_t address) const;
  bool system_access(bool write, uint32_t address, unsigned size, bool is_privileged, bool secure, uint32_t& value);
  uint32_t read_system(uint32_t offset, bool secure);
  void write_system(uint32_t offset, bool secure, uint32_t value);
  uint32_t read_nvic(uint32_t offset, bool secure) const;
  void write_nvic(uint32_t offset, bool secure, uint32_t value);
  uint32_t interrupt_mask(unsigned word, bool secure) const;  // those this state may see
  uint32_t read_mpu(uint32_t offset, bool secure) const;
  void write_mpu(uint32_t offset, bool secure, uint32_t value);
  uint32_t read_sau(uint32_t offset) const;
  void write_sau(uint32_t offset, uint32_t value);
  uint32_t read_m7_control(uint32_t offset) const;
  void write_m7_control(uint32_t offset, uint32_t value);
  void maintain_caches(uint32_t offset, uint32_t value);
  void report(uint32_t address, std::string text);  // a warning
  uint32_t read_trace_unit(uint32_t address);
  void write_trace_unit(uint32_t address, unsigned size, uint32_t value);
  bool cycle_counter_running() const { return cycle_counter_enabled_ != 0 && (demcr_ >> 24 & 1) != 0; }
  void sync_cycle_counter();
  void restart_cycle_counter();
  uint32_t implemented_priority(uint32_t value) const;

  // ── Semihosting (semihosting.cpp) ───────────────────────────────────
  void semihosting_call();
  void console(char character);
  void flush_console();

  Chip& chip_;
  Bus& bus_;
  const Config config_;
  const Isa& isa_;
  std::vector<Register> registers_;

  // Time: slice_end_ - left_ is now.  interpret() counts left_ down.
  uint64_t slice_end_ = 0;
  uint64_t left_ = 0;
  uint64_t tick_due_ = UINT64_MAX;  // the cycle at which SysTick has something to do
  bool ticks_stopped_ = false;      // the chip switched the core's clock off
  bool stopping_ = false;
  bool can_take_ = false;  // an exception is pending that may be taken now
  bool views_stale_ = false, rules_stale_ = false;  // forget_views() or forget_rules() is due

  // The processor.
  uint32_t ipsr_ = 0;
  uint32_t thumb_ = 1;
  bool secure_ = false;
  bool sleeping_ = false;
  bool sleeping_for_event_ = false;
  bool event_ = false;
  bool fp_active_ = false;         // CONTROL.FPCA
  bool secure_fp_active_ = false;  // CONTROL.SFPA
  bool fp_secure_ = false;         // FPCCR.S: whose state the registers, or the lazy frame, hold
  uint32_t exclusive_ = 0;

  std::array<Bank, 2> bank_{};
  // Shared between the security states.
  uint32_t bus_fault_enabled_ = 0, secure_fault_enabled_ = 0;
  uint32_t bus_fault_status_ = 0, bus_fault_address_ = 0;
  uint32_t hard_fault_status_ = 0, debug_fault_status_ = 0;
  uint32_t secure_fault_status_ = 0, secure_fault_address_ = 0;
  uint32_t aircr_ = 0;  // PRIS, BFHFNMINS, SYSRESETREQS
  uint32_t nsacr_ = 0, actlr_ = 0, demcr_ = 0, cache_select_ = 0;
  uint32_t peripheral_port_control_ = 0, cache_control_ = 0, bus_slave_control_ = 0;  // Cortex-M7
  uint32_t itcm_control_ = 1;  // ITCMCR without the size: EN, RMW, RETEN
  uint32_t sau_control_ = 0, sau_region_ = 0;
  std::array<uint32_t, 8> sau_base_{}, sau_limit_{};

  // External interrupts.
  static constexpr unsigned kMaxLines = 480, kWords = kMaxLines / 32;
  const unsigned words_ = (config_.irq_lines + 31) / 32;  // of these, that the chip has lines for
  std::array<uint32_t, kWords> irq_pending_{}, irq_enabled_{}, irq_active_{}, irq_level_{}, irq_non_secure_{};
  std::array<uint8_t, kMaxLines> irq_priority_{};
  // Derived from the above by pending_changed() and set_active().
  unsigned next_ = kNone;  // the pending exception to take first
  bool next_secure_ = false;
  int next_priority_ = 256;  // its group priority
  int active_priority_ = 256;
  unsigned active_count_ = 0;

  // Debug and trace units.
  uint32_t cycle_counter_enabled_ = 0;
  uint32_t cycle_counter_ = 0;  // DWT_CYCCNT less the cycles since reset, or its value when stopped
  bool trace_unlocked_ = false, said_trace_locked_ = false;  // Cortex-M7: DWT_LAR
  uint32_t itm_control_ = 0, itm_enabled_ = 0, itm_privileged_ = 0;
  std::string console_;

  std::optional<CacheCheck> cache_check_;

  // What was said since power-up: exception << 32 | pc, and an initial stack pointer (0: none).
  std::array<uint64_t, 8> faults_told_{};
  uint32_t told_count_ = 0;
  uint32_t stack_told_ = 0;

  // Debugging, none of it state.  Watchpoints cost nothing elsewhere: memory
  // with one is never accessed directly, and access() looks for them.
  struct Watched {
    uint32_t address, size;
    Watch kind;
    bool operator==(const Watched&) const = default;
  };
  const Watched* find_watchpoint(uint32_t address, uint32_t size, bool write) const;
  void check_watchpoints(uint32_t address, uint32_t size, bool write);
  std::set<uint32_t> breakpoints_;
  std::vector<Watched> watchpoints_;
  bool at_breakpoint_ = false;
  static constexpr uint32_t kNoBreakpoint = 1;  // no instruction has an odd address
  uint32_t passed_breakpoint_ = kNoBreakpoint;  // stopped here before: go on
  std::optional<uint32_t> watch_hit_;
  std::vector<Touch> watched_;
  InstructionObserver* observer_ = nullptr;
  ExceptionObserver* exceptions_ = nullptr;
  Raised raised_;  // by the current instruction

  // Decoded code and direct accesses: derived from memory, not state.
  std::unordered_map<uint32_t, std::unique_ptr<CodePage>> pages_;
  std::unordered_map<const uint8_t*, std::vector<CodePage*>> pages_by_host_;
  std::unique_ptr<CodePage> alone_;  // for instructions that can't be cached
  static constexpr size_t kMostViews = 32;
  std::vector<std::unique_ptr<View>> views_;
  size_t next_view_ = 0;                   // to be replaced, if there are too many
  std::array<View*, 8> view_of_mode_{};  // with the present rules, as far as known
  View* view_ = nullptr;
  uint32_t alone_at_ = 1;  // the address of an instruction that must be executed on its own (odd: none)
  std::vector<CodePage*> straddling_;  // whose last instruction was decoded together with the next page
  MetLoops met_loops_;
  MetLoop* waiting_ = nullptr;  // for go_round()
  std::unique_ptr<Recording, EndRecording> recording_;
  bool skips_loops_ = true;
  uint64_t skipped_ = 0;
  uint64_t code_version_ = 0, protection_version_ = 1;  // count changes
  uint32_t trapped_offsets_ = 0;       // address bits that must be 0: all if unaligned accesses fault, else none
  std::unique_ptr<translate::Tier> tier_;  // nullptr: there is no translated code
  bool tier_stale_ = true;                 // prepare_tier() has something to do
};

}  // namespace costar::target::arm
