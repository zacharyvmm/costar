#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/bus.hpp"
#include "costar/target/core.hpp"
#include "costar/target/loops.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/riscv/clic.hpp"
#include "costar/target/riscv/code_cache.hpp"
#include "costar/target/riscv/hazard3_irqs.hpp"
#include "costar/target/riscv/interrupts.hpp"
#include "costar/target/riscv/isa.hpp"
#include "costar/target/riscv/ops.hpp"
#include "costar/target/riscv/pmp.hpp"
#include "costar/target/riscv/semihosting.hpp"
#include "costar/target/translate/tier.hpp"

namespace costar::target::riscv {

// A RISC-V hardware thread: RV32 with machine and user mode.
//
// The board's interrupt lines go to the peripheral "plic" or "clic", if there
// is one, else to the core's own controller (xh3irq or xvexriscv), else to mip
// from bit 16.
// The CLIC works once firmware sets mtvec's mode to 3.
//
// Extensions of vendors, in the ISA string:
//   xvexriscv  VexRiscv as in LiteX: 32 level-sensitive interrupts behind the
//              machine external one, with a mask (CSR 0xBC0) and those pending
//              that it lets through (0xFC0); the data cache's size (0xCC0), 0
//   xandes     Andes V5: mcache_ctl (0x7CA), mmisc_ctl (0x7D0), mxstatus (0x7C4).
//              Its instructions and other CSRs are missing, and trap.
//
// Parameters (CoreSpec::params):
//   isa            "rv32imac_zicsr_...", if the core type's name doesn't say it
//   user_mode      whether the core has user mode (true)
//   pmp_regions    0 to 64 (16)
//   pmp_granule    smallest PMP region in bytes (4)
//   misaligned     whether loads and stores may be misaligned (false: they trap,
//                  unless Andes' mmisc_ctl.MSA_UNA allows them)
//   legacy_delegation  hardwire medeleg and mideleg to zero as in Priv. 1.9.1 (false)
//   time_csr       whether the time CSR exists; it reads the CLINT's mtime (true)
//   semihosting    whether EBREAK can call the host (true)
//   xh3irq         interrupts of Hazard3's controller (0: it is another core)
//   xh3irq_priority_bits  0 to 4 (4)
//   mvendorid, marchid, mimpid   identification (0)
//   mhartid        which hart of its chip this is (0)
class Hart final : public Core {
 public:
  Hart(Chip& chip, Bus& bus, const CoreSpec& spec, std::string_view default_isa);

  void reset(uint32_t entry) override;
  void run(uint64_t budget) override;
  void request_stop() override { leave_ = stop_requested_ = true; }
  uint64_t cycles() const override { return cycles_; }
  uint64_t idle_cycles() const override { return asleep_ ? UINT64_MAX : 0; }
  void skip(uint64_t count) override;
  void set_irq(unsigned line, bool level) override;

  const std::vector<Register>& registers() const override { return registers_; }
  uint64_t read_register(size_t index) const override;
  void write_register(size_t index, uint64_t value) override;
  uint32_t pc() const override { return state_.pc; }
  void set_breakpoint(uint32_t address, bool on) override;
  bool at_breakpoint() const override { return at_breakpoint_; }
  void pass_breakpoint() override { at_breakpoint_ = true; }
  bool set_watchpoint(uint32_t address, uint32_t size, Watch kind, bool on) override;
  std::optional<uint32_t> returns_to() const override;
  std::optional<uint32_t> watch_hit() const override { return watch_hit_; }
  std::span<const Touch> watched() const override { return watched_; }
  bool observe(InstructionObserver* observer) override;
  bool observe_exceptions(ExceptionObserver* observer) override { return exceptions_ = observer, true; }

  void skip_loops(bool on) override;
  uint64_t skipped() const override { return skipped_; }

  std::shared_ptr<const translate::Frontend> translator() const override;
  void use(std::shared_ptr<const translate::Library> library) override;

  void state(StateIo& io) override;

 private:
  void find_controllers();
  // Pages that instructions, loads or stores of one privilege level can use
  // without further checks.
  struct Tlb {
    static constexpr uint32_t kPageMask = ~(Bus::kPageSize - 1);
    static constexpr uint32_t kNothing = ~0u;  // equals no page address
    static constexpr unsigned kEntries = 256;
    struct Entry {
      uint32_t page = kNothing;
      uint32_t read = kNothing, write = kNothing, execute = kNothing;  // page address
      // Same, for a page of peripherals: the PMP allows it, the bus does the rest.
      uint32_t device_read = kNothing, device_write = kNothing;
      uint8_t* memory = nullptr;
      const Insn* code = nullptr;
    };
    std::array<Entry, kEntries> entries;

    Entry& at(uint32_t address) { return entries[address / Bus::kPageSize % kEntries]; }
    // The entry for `page`, emptied if it was another's.
    Entry& claim(uint32_t page, uint8_t* memory);
  };
  struct Watched {
    uint32_t address, size;
    Watch kind;
    bool operator==(const Watched&) const = default;
  };
  // A counter that can be written and stopped.  Running, it is `value` ahead
  // of what it counts; stopped, it is `value`.
  struct Counter {
    uint64_t value = 0;
    bool stopped = false;
  };
  struct Exception {
    Cause cause;
    uint32_t value;
  };
  // What CLIC mode adds.
  struct ClicState {
    uint32_t mtvt = 0, miselect = 0;
    uint8_t level = 0;           // mintstatus.mil
    uint8_t previous_level = 0;  // mcause.mpil
    uint8_t threshold = 0;       // mintthresh
    bool table_fault = false;    // mcause.minhv: mepc is the address of a vector
  };
  // VexRiscv's ExternalInterruptArrayPlugin, for machine mode.
  struct VexInterrupts {
    uint32_t lines = 0, mask = 0;
    uint32_t pending() const { return lines & mask; }
  };
  // Andes' control registers.  Only mmisc_ctl.MSA_UNA does something here.
  struct AndesControl {
    static constexpr uint32_t kBranchPrediction = 1 << 3, kMisaligned = 1 << 6;
    uint32_t cache = 0;                          // mcache_ctl
    uint32_t miscellaneous = kBranchPrediction;  // mmisc_ctl
  };
  // What translated code may use directly, in one privilege mode.
  struct DirectMemory {
    bool known = false;
    translate::Window ram, rom;
  };
  struct Env;  // for ops.hpp

  // ── Executing (hart.cpp) ────────────────────────────────────────────
  template <bool kObserved>
  void interpret();
  const Insn* find_code(uint32_t pc);
  const Insn* decode_here(uint32_t pc);
  const Insn* decode_alone(uint32_t pc);
  bool closes_waiting_loop(const Insn& insn, uint32_t pc, const uint8_t* memory) const;
  bool executable(uint32_t address);
  CodePage& code_page(uint32_t page, const uint8_t* memory);
  std::optional<uint32_t> forbidden_part(uint32_t address, unsigned width, Access access) const;
  Next load_slowly(uint32_t address, unsigned width, uint32_t& value, int more = 0);
  Next store_slowly(uint32_t address, unsigned width, uint32_t value, int more = 0);
  bool claim(uint32_t address, unsigned width, int more, bool write);
  Next load_for_atomic(uint32_t address, uint32_t& value);
  void cache_data_page(uint32_t address, Access access);
  void check_watchpoints(uint32_t address, unsigned width, Watch kind);
  void memory_changed(uint32_t address, uint32_t size);
  void flush_tlbs();

  // ── Loops that wait (loops.cpp) ─────────────────────────────────────
  struct LoopView;
  struct Recording;
  struct EndRecording {
    void operator()(Recording* recording) const;
  };
  bool met_loop(uint32_t at);
  void met_long_loop(translate::Context& context);  // that translated code was in
  void go_round();  // skip turns if that's possible, or record one
  bool turn_allowed(MetLoop& met);
  uint64_t loop_mode() const;
  void follow();
  void recording_failed();
  void stop_recording();
  void forget_loops();
  std::optional<SteadyRegister> steady_csr(uint32_t number) const;

  // ── Translated code (hart.cpp) ──────────────────────────────────────
  void allow_nothing_yet();
  bool prepare_tier();
  static Hart& hart_of(translate::Context& context) { return *static_cast<Hart*>(context.core); }
  translate::Outcome outcome(Next next);
  static translate::Loaded load_for_tier(translate::Context& context, uint32_t address, uint32_t how, uint32_t pc,
                                         uint64_t left);
  static translate::Outcome store_for_tier(translate::Context& context, uint32_t address, uint32_t how, uint32_t value,
                                           uint32_t pc, uint64_t left);
  static translate::Exit execute_for_tier(translate::Context& context, uint32_t pc, uint64_t left);

  // ── Traps (hart.cpp) ────────────────────────────────────────────────
  Next raise(Cause cause, uint32_t value);
  void take_exception(uint32_t pc);
  void note_exception(uint32_t pc);
  bool handler_always_reaches(uint32_t pc) const;
  std::string trap_loop(uint32_t pc) const;
  void report_entry();
  void take_interrupt();
  void enter_trap(uint32_t cause, uint32_t value, uint32_t return_to);
  void vector_through(uint32_t address);
  Next return_from_trap();
  Next wait_for_interrupt();
  Next environment_break(uint32_t pc);
  bool is_semihosting_call(uint32_t pc) const;
  bool clic_mode() const { return (mtvec_ & 3) == 3; }
  // Something is pending, enabled and urgent enough, whatever mstatus.MIE says.
  bool interrupt_wanted() const {
    if (!clic_mode()) return (lines_ & mie_) != 0;
    const unsigned running = privilege_ == Privilege::User ? 0 : std::max(clic_state_.level, clic_state_.threshold);
    return clic_->choice().level > running;
  }
  bool interrupt_ready() const {
    const bool enabled = privilege_ == Privilege::User || (state_.mstatus & mstatus::kMie) != 0;
    return enabled && interrupt_wanted();
  }
  void interrupts_changed();
  void set_external_pending(bool pending);
  // The board's lines go to VexRiscv's array: there is no other controller.
  bool vex_interrupts_used() const { return isa_.xvexriscv && controller_ == nullptr; }
  bool misaligned_allowed() const {
    return misaligned_allowed_ || (andes_.miscellaneous & AndesControl::kMisaligned) != 0;
  }
  void set_privilege(Privilege privilege);
  void select_tlbs();

  // ── CSRs (csrs.cpp) ─────────────────────────────────────────────────
  Next access_csr(const Insn& insn, uint32_t operand, CsrOp op, bool writes);
  Next access_next_interrupt(const Insn& insn, uint32_t operand, CsrOp op, bool writes);
  Next swap_scratch(const Insn& insn, uint32_t operand, CsrOp op, bool differs);
  std::optional<uint32_t> read_csr(uint32_t number) const;
  void write_csr(uint32_t number, uint32_t value);  // one that read_csr() knows
  std::optional<uint32_t> read_clic_csr(uint32_t number) const;
  void write_clic_csr(uint32_t number, uint32_t value);
  void write_mcause(uint32_t value);
  std::optional<uint32_t> read_vex_csr(uint32_t number) const;
  void write_vex_csr(uint32_t number, uint32_t value);
  std::optional<uint32_t> read_andes_csr(uint32_t number) const;
  void write_andes_csr(uint32_t number, uint32_t value);
  std::optional<uint32_t> read_float_csr(uint32_t number) const;
  std::optional<uint64_t> read_user_counter(uint32_t number) const;
  uint64_t read_counter(const Counter& counter, uint64_t counted) const;
  void write_counter(Counter& counter, uint64_t counted, unsigned shift, uint32_t value);
  void stop_counter(Counter& counter, uint64_t counted, bool stopped);
  uint64_t retired() const { return cycles_ - not_retired_; }
  void write_mstatus(uint32_t value);
  void name_registers();

  Chip& chip_;
  Bus& bus_;
  const Isa isa_;
  bool misaligned_allowed_, legacy_delegation_, time_csr_, semihosting_enabled_;
  uint32_t mvendorid_, marchid_, mimpid_, mhartid_;
  Timer* timer_ = nullptr;                    // the board's, if it has one
  InterruptController* controller_ = nullptr;
  bool controllers_found_ = false;
  Clic* clic_ = nullptr;

  // ── State ───────────────────────────────────────────────────────────
  State state_;
  Privilege privilege_ = Privilege::Machine;
  bool asleep_ = false;
  uint64_t cycles_ = 0;
  uint64_t not_retired_ = 0;  // cycles asleep, and instructions that trapped
  uint32_t lines_ = 0;        // mip
  uint32_t mie_ = 0, mtvec_ = 0, mscratch_ = 0, mepc_ = 0, mcause_ = 0, mtval_ = 0;
  struct Interrupted {
    uint32_t link = 0, stack = 0;  // ra and sp, as the last trap was taken
    bool now = false;              // since then no trap has returned
  };
  Interrupted interrupted_;
  // Exceptions at one instruction, one after another, since the last MRET,
  // interrupt or exception elsewhere.
  struct Repeated {
    uint32_t pc = 0, cause = 0, stack = 0;  // of the last one, and its sp
    uint32_t count = 0;
    uint32_t step = 0, falls = 0;  // sp fell by `step` each of the last `falls` times
    // The exception before them, whose handler the first one may have been in.
    uint32_t first_pc = 0, first_cause = 0, first_value = 0;
    bool nested = false;  // there was one
    uint32_t value = 0;   // mtval of the last one
  };
  Repeated repeated_;
  uint32_t mcounteren_ = 0, menvcfg_ = 0;
  ClicState clic_state_;
  std::optional<Hazard3Irqs> hazard3_irqs_;
  VexInterrupts vex_interrupts_;
  AndesControl andes_;
  Counter mcycle_, minstret_;
  Pmp pmp_;
  Semihosting semihosting_;

  // ── While running ───────────────────────────────────────────────────
  uint64_t limit_ = 0;           // run() ends at this cycle
  bool leave_ = false;           // interpret() ends after this instruction
  bool stop_requested_ = false;  // and run() too
  Exception exception_{};        // of the instruction that returned Next::Trap
  bool storing_ = false;         // the bus is being written for an instruction

  // ── Debugging ───────────────────────────────────────────────────────
  std::vector<Register> registers_;
  std::vector<uint32_t> register_csrs_;  // CSR numbers of the last ones
  std::set<uint32_t> breakpoints_;
  std::vector<Watched> watchpoints_;
  bool at_breakpoint_ = false;
  std::optional<uint32_t> watch_hit_;
  std::vector<Touch> watched_;
  std::optional<uint32_t> passed_breakpoint_;  // stopped here before: go on
  InstructionObserver* observer_ = nullptr;
  ExceptionObserver* exceptions_ = nullptr;

  // ── Caches: what they hold never shows ──────────────────────────────
  CodeCache code_;
  std::array<Insn, 3> alone_;  // an instruction that can't be in a page, and what stops after it
  std::array<Tlb, 2> tlbs_;    // of user and machine mode
  Tlb* fetch_tlb_ = &tlbs_[1];
  Tlb* data_tlb_ = &tlbs_[1];  // user mode's too in machine mode with mstatus.MPRV
  Privilege data_privilege_ = Privilege::Machine;
  std::unique_ptr<translate::Tier> tier_;  // nullptr: there is no translated code
  std::array<DirectMemory, 2> direct_memory_;        // of user and machine mode
  std::array<std::optional<bool>, 2> code_allowed_;  // likewise: they may execute all translated code
  bool tier_stale_ = true;                           // prepare_tier() has something to do
  MetLoops met_loops_;
  MetLoop* waiting_ = nullptr;  // for go_round()
  std::unique_ptr<Recording, EndRecording> recording_;
  bool skips_loops_ = true;
  uint64_t skipped_ = 0;
  uint64_t code_version_ = 0, protection_version_ = 1;  // count changes
};

// Adds the RISC-V cores and their peripherals to the catalog.
void add_types(Catalog& types);

}  // namespace costar::target::riscv
