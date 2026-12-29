// Loops that wait: noticing them, recording a turn, and skipping others (see
// loops.hpp for how, and arm/loops.cpp, which does the same).
#include <algorithm>
#include <cstring>
#include <memory>

#include "costar/target/riscv/follower.hpp"
#include "costar/target/riscv/hart.hpp"

namespace costar::target::riscv {

// What a loop may use, in the present mode.
struct Hart::LoopView final : LoopHost {
  explicit LoopView(Hart& h) : hart(h) {}
  Hart& hart;

  uint32_t read_place(unsigned place) const override {
    if (place == kPlaceReservation) return hart.state_.reservation;
    return place == kPlaceMstatus ? hart.state_.mstatus : hart.state_.x[place];
  }
  void write_place(unsigned place, uint32_t value) override { hart.state_.x[place] = value; }  // no other is counted

  const uint8_t* readable(uint32_t address, unsigned size) const override {
    return allowed(address, size, kRead) ? hart.bus_.direct_read(address, size) : nullptr;
  }
  uint8_t* writable(uint32_t address, unsigned size) const override {
    uint8_t* const memory = hart.bus_.direct_write(address, size);
    if (memory == nullptr) return nullptr;
    const uint8_t* const page = memory - address % Bus::kPageSize;
    // Stores where there is code have to be noticed.
    if (hart.code_.holds(page) || (hart.tier_ && hart.tier_->holds(page))) return nullptr;
    return allowed(address, size, kWrite) ? memory : nullptr;
  }
  std::optional<SteadyRegister> steady(uint32_t address, unsigned size) const override {
    if (size == 0) return hart.steady_csr(address);
    const std::optional<Steady> found = hart.bus_.steady(address, size);
    if (!found) return std::nullopt;
    return SteadyRegister{found->value, hart.chip_.cycles_until(found->until)};
  }
  bool allowed(uint32_t address, unsigned size, Access access) const {
    const Tlb::Entry& known = hart.data_tlb_->at(address);
    const uint32_t page = address & Tlb::kPageMask;
    return (access == kWrite ? known.write : known.read) == page ||
           hart.pmp_.allows(address, size, access, hart.data_privilege_);
  }
};

struct Hart::Recording {
  Recording(Hart& hart, MetLoop& loop)
      : met(loop), start(hart.cycles_), not_retired(hart.not_retired_), view(hart), follower(recorder, view) {
    turn.head = hart.state_.pc;
    turn.mode = hart.loop_mode();
    turn.code_version = hart.code_version_;
  }

  MetLoop& met;
  const uint64_t start;  // in cycles
  const uint64_t not_retired;
  unsigned instructions = 0;
  KnownLoop turn;
  LoopView view;
  LoopRecorder recorder;
  Follower follower;
};

void Hart::EndRecording::operator()(Recording* recording) const { delete recording; }

void Hart::skip_loops(bool on) {
  skips_loops_ = on;
  forget_loops();
  code_.forget_all();  // some slots are for this
}

void Hart::forget_loops() {
  met_loops_.forget();
  waiting_ = nullptr;
}

// Everything that instructions depend on and that isn't one of the places.
uint64_t Hart::loop_mode() const {
  return uint64_t{privilege_ == Privilege::Machine} << 1 | uint64_t{data_privilege_ == Privilege::Machine};
}

// The CSRs that loops read, by number.
std::optional<SteadyRegister> Hart::steady_csr(uint32_t number) const {
  constexpr uint32_t kMstatus = 0x300, kMie = 0x304, kMip = 0x344, kMhartid = 0xF14;
  constexpr uint32_t kMcycle = 0xB00, kCycle = 0xC00, kTime = 0xC01, kMcycleh = 0xB80, kCycleh = 0xC80;
  const std::optional<uint32_t> value = read_csr(number);
  if (!value) return std::nullopt;
  switch (number) {
    case kMstatus: case kMie: case kMip: case kMhartid: return SteadyRegister{*value, UINT64_MAX};
    case kMcycle: case kCycle: return SteadyRegister{*value, UINT64_MAX, mcycle_.stopped ? 0u : 1u};
    case kMcycleh: case kCycleh: {
      const auto low = static_cast<uint32_t>(read_counter(mcycle_, cycles_));
      return SteadyRegister{*value, mcycle_.stopped ? UINT64_MAX : (uint64_t{1} << 32) - low};
    }
    case kTime: return SteadyRegister{*value, chip_.cycles_until(timer_->next_tick())};
    default: return std::nullopt;
  }
}

// The hart is once more at `at`, where a loop may wait.  True: run() has to look at it.
bool Hart::met_loop(uint32_t at) {
  if (!skips_loops_ || recording_ != nullptr || observer_ != nullptr || !watchpoints_.empty()) return false;
  MetLoop* const met = met_loops_.visit(at, cycles_);
  if (met == nullptr) return false;
  waiting_ = met;
  leave_ = true;
  return true;
}

// Translated code has gone round the loop at the present instruction for as long
// as `context` said.  Sets waiting_ if run() has to look at it.
void Hart::met_long_loop(translate::Context& context) {
  const bool may_skip = skips_loops_ && recording_ == nullptr && observer_ == nullptr && watchpoints_.empty();
  waiting_ = may_skip ? met_loops_.visit_long(state_.pc) : nullptr;
  constexpr uint32_t kFirst = translate::Context::kFirstPatience, kNoEnd = UINT32_MAX;
  context.patience_at(state_.pc) = waiting_ != nullptr ? kFirst * waiting_->caution() : kNoEnd;
}

// ── Skipping ──────────────────────────────────────────────────────────

void Hart::go_round() {
  MetLoop& met = *std::exchange(waiting_, nullptr);
  if (recording_ != nullptr || observer_ != nullptr || !watchpoints_.empty()) return;
  const bool holds = met.known && met.known->head == state_.pc && met.known->mode == loop_mode() &&
                     met.known->code_version == code_version_ && turn_allowed(met);
  if (!holds) {
    recording_.reset(new Recording(*this, met));
    return;
  }
  // An interrupt that waits for mstatus to change would come in the first turn.
  if (met.known->changes_masks && interrupt_wanted()) return;

  LoopView view(*this);
  const Loop& loop = met.known->loop;
  const uint64_t cycles_left = limit_ - cycles_, cycles_skipped = loop.skip(view, cycles_left);
  cycles_ += cycles_skipped;
  skipped_ += cycles_skipped;
  met.tried(cycles_skipped != 0, cycles_left / loop.period);
}

// Whether the code of a turn and the devices it reads may still be accessed.
bool Hart::turn_allowed(MetLoop& met) {
  if (met.checked == protection_version_) return true;
  for (const auto& [first, last] : met.known->code) {
    if (!pmp_.allows(first, last - first + 1, kExecute, privilege_)) return false;
  }
  for (const Loop::Source& source : met.known->loop.sources) {
    const bool device = source.kind == Loop::Source::Kind::Device && source.size != 0;
    if (device && !pmp_.allows(source.where, source.size, kRead, data_privilege_)) return false;
  }
  met.checked = protection_version_;
  return true;
}

// ── Recording ─────────────────────────────────────────────────────────

// Executes the next instruction alone.
void Hart::follow() {
  constexpr unsigned kLongestTurn = 2000;  // instructions
  Recording& recording = *recording_;
  KnownLoop& turn = recording.turn;
  const uint32_t pc = state_.pc;
  uint32_t bits = 0;
  const bool there = ++recording.instructions <= kLongestTurn && bus_.read_block(pc, {reinterpret_cast<uint8_t*>(&bits), 2}) &&
                     (instruction_length(bits) == 2 || bus_.read_block(pc, {reinterpret_cast<uint8_t*>(&bits), 4}));
  if (!there) return recording_failed();
  const Insn insn = decode(bits, isa_);
  // What becomes of a reservation is for all the cores together to say.
  const bool is_exclusive = insn.op == Op::LrW || insn.op == Op::ScW;
  if (is_exclusive && bus_.shared()) return recording_failed();
  turn.add_code(pc, pc + insn.length - 1);
  recording.follower.before(insn, pc, state_, cycles_ - recording.start);
  if (recording.recorder.failed()) return recording_failed();

  const uint64_t before = cycles_, end = std::exchange(limit_, cycles_ + 1);
  interpret<false>();
  limit_ = end;
  if (cycles_ == before) return stop_recording();  // it has to wait for another core

  const bool as_usual = !asleep_ && !at_breakpoint_ && recording.not_retired == not_retired_ && loop_mode() == turn.mode &&
                        code_version_ == turn.code_version;
  if (as_usual) recording.follower.after(state_);
  if (!as_usual || recording.recorder.failed()) return recording_failed();
  if (state_.pc != turn.head) return;

  std::optional<Loop> loop = recording.recorder.finish(cycles_ - recording.start);
  if (!loop) return recording_failed();
  turn.loop = std::move(*loop);
  turn.changes_masks = recording.follower.changes_masks();
  recording.met.learn(std::move(turn), protection_version_);
  waiting_ = &recording.met;
  recording_.reset();
}

void Hart::recording_failed() {
  recording_->met.failed();
  recording_.reset();
}

void Hart::stop_recording() {
  if (recording_ == nullptr) return;
  recording_->met.interrupted();
  recording_.reset();
}

}  // namespace costar::target::riscv
