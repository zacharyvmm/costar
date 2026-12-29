// Loops that wait: noticing them, recording a turn, and skipping others (see
// loops.hpp for how).
//
// A loop is noticed at an instruction that is executed again and again: one
// that loads from a device, or a branch back to a few instructions that do no
// more than count.  Recording goes on from the next instruction until that
// comes again, one at a time, with every other thing the run loop does between
// them.  If any of these happens, or an instruction can't be followed, the
// loop is left alone for a while.

#include <algorithm>
#include <cstring>

#include "costar/target/arm/cortex_m.hpp"
#include "costar/target/arm/follower.hpp"

namespace costar::target::arm {

// What a loop may use, in the present mode.
struct CortexM::LoopView final : LoopHost {
  explicit LoopView(CortexM& c) : core(c) {}
  CortexM& core;

  uint32_t read_place(unsigned place) const override {
    const State& s = core.s;
    const Bank& bank = core.bank_[core.secure_];
    switch (place) {
      case kPlaceN: return s.n;
      case kPlaceZ: return s.z;
      case kPlaceC: return s.c;
      case kPlaceV: return s.v;
      case kPlacePrimask: return bank.primask;
      case kPlaceFaultmask: return bank.faultmask;
      case kPlaceBasepri: return bank.basepri;
      case kPlaceIpsr: return core.ipsr_;
      case kPlaceControl: return core.control(core.secure_);
      case kPlaceExclusive: return core.exclusive_;
      default: return s.r[place];
    }
  }
  // Only registers and flags are ever counted.
  void write_place(unsigned place, uint32_t value) override {
    State& s = core.s;
    switch (place) {
      case kPlaceN: s.n = value; break;
      case kPlaceZ: s.z = value; break;
      case kPlaceC: s.c = value; break;
      case kPlaceV: s.v = value; break;
      default: s.r[place] = value;
    }
  }
  const uint8_t* readable(uint32_t address, unsigned size) const override {
    if (const uint8_t* const known = core.direct_for_tier(address, size, 0, false)) return known;
    return allowed(address, size, false) ? core.bus_.direct_read(address, size) : nullptr;
  }
  uint8_t* writable(uint32_t address, unsigned size) const override {
    if (uint8_t* const known = core.direct_for_tier(address, size, 0, true)) return known;
    uint8_t* const memory = core.bus_.direct_write(address, size);
    // Stores where there is code have to be noticed.
    if (memory == nullptr || core.pages_by_host_.contains(memory - address % Bus::kPageSize)) return nullptr;
    return allowed(address, size, true) ? memory : nullptr;
  }
  std::optional<SteadyRegister> steady(uint32_t address, unsigned size) const override {
    if (core.is_system_address(address)) return core.steady_system(address, size);
    if (is_bit_band_alias(address)) return std::nullopt;
    const std::optional<Steady> found = core.bus_.steady(address, size);
    if (!found) return std::nullopt;
    return SteadyRegister{found->value, core.chip_.cycles_until(found->until)};
  }

  bool is_bit_band_alias(uint32_t address) const {
    return core.config_.has_bitband && (address >> 25 == 0x11 || address >> 25 == 0x21);
  }
  bool allowed(uint32_t address, unsigned size, bool write) const {
    if (is_bit_band_alias(address) || core.in_disabled_tcm(address)) return false;
    return core.is_allowed(write, address) && core.allowed_near(address, write).last - address >= size - 1;
  }
};

// A core in a loop that would be skipped, if only there was the time.
struct CortexM::Waiting final : Waiter {
  Waiting(const LoopView& v, const KnownLoop& known, uint64_t cycles) : view(v), waits(known), most(cycles) {}
  const LoopView& view;
  const KnownLoop& waits;
  const uint64_t most;

  uint64_t cycles() const override {
    constexpr uint64_t kEnough = uint64_t{1} << 40;
    const Loop& loop = waits.loop;
    const uint64_t turns = loop.turns(view, kEnough / loop.period);
    return turns == 0 ? 0 : std::min(most, (turns - 1) * loop.period);
  }
  bool uses(const uint8_t* memory, size_t size) const override {
    const auto is_there = [&](const uint8_t* own, uint64_t own_size) {
      return own == nullptr || (own < memory + size && memory < own + own_size);
    };
    const auto runs = [&](const KnownLoop::Code& code) {
      return is_there(view.core.bus_.fetch(code.first, code.last - code.first + 1), code.last - code.first + 1);
    };
    return std::ranges::any_of(waits.code, runs) ||
           std::ranges::any_of(waits.loop.stores, [&](const Loop::Store& s) { return is_there(view.writable(s.address, s.size), s.size); }) ||
           std::ranges::any_of(waits.loop.sources, [&](const Loop::Source& s) {
             return s.kind == Loop::Source::Kind::Memory && is_there(view.readable(s.where, s.size), s.size);
           });
  }
  std::vector<uint32_t> registers() const override {
    std::vector<uint32_t> all;
    for (const Loop::Source& source : waits.loop.sources) {
      if (source.kind == Loop::Source::Kind::Device) all.push_back(source.where);
    }
    return all;
  }
};

struct CortexM::Recording {
  Recording(CortexM& core, MetLoop& loop)
      : met(loop), start(core.cycles()), view(core), follower(recorder, view) {
    turn.head = core.s.r[15];
    turn.mode = core.loop_mode();
    turn.code_version = core.code_version_;
  }

  MetLoop& met;
  const uint64_t start;  // in cycles
  uint64_t left_at = 0;  // the same, when run() ended
  unsigned instructions = 0;
  KnownLoop turn;
  LoopView view;
  LoopRecorder recorder;
  Follower follower;
};

void CortexM::EndRecording::operator()(Recording* recording) const { delete recording; }

void CortexM::skip_loops(bool on) {
  skips_loops_ = on;
  forget_loops();
  for (const auto& [address, page] : pages_) reset_page(*page);  // some have handlers for this
}

// Everything that instructions depend on and that isn't one of the places.
uint64_t CortexM::loop_mode() const {
  return uint64_t{s.sp_limit} << 32 | (bank_[secure_].ccr & 0xFFFFF) << 4 | uint64_t{view_->mode} << 1 | uint64_t{handler_mode()};
}

// True: run() has to look at it.
bool CortexM::met_loop(uint32_t at) {
  if (!skips_loops_ || recording_ != nullptr || observer_ != nullptr || !watchpoints_.empty()) return false;
  MetLoop* const met = met_loops_.visit(at, cycles());
  if (met == nullptr) return false;
  waiting_ = met;
  cut();
  return true;
}

// Translated code has gone round the loop at the present instruction for as long
// as `context` said.  Sets waiting_ if run() has to look at it.
void CortexM::met_long_loop(translate::Context& context) {
  const bool may_skip = skips_loops_ && recording_ == nullptr && observer_ == nullptr && watchpoints_.empty();
  waiting_ = may_skip ? met_loops_.visit_long(s.r[15]) : nullptr;
  constexpr uint32_t kFirst = translate::Context::kFirstPatience, kNoEnd = UINT32_MAX;
  context.patience_at(s.r[15]) = waiting_ != nullptr ? kFirst * waiting_->caution() : kNoEnd;
}

// ── Skipping ──────────────────────────────────────────────────────────

void CortexM::go_round(uint64_t end) {
  MetLoop& met = *std::exchange(waiting_, nullptr);
  if (views_stale_ || rules_stale_) context_changed();
  if (s.it != 0 || recording_ != nullptr || observer_ != nullptr || !watchpoints_.empty()) return;
  const bool holds = met.known && met.known->head == s.r[15] && met.known->mode == loop_mode() &&
                     met.known->code_version == code_version_ && turn_allowed(met);
  if (!holds) {
    recording_.reset(new Recording(*this, met));
    return;
  }
  // An interrupt that waits for the masks to change would come in the first turn.
  if (met.known->changes_masks && next_ != kNone) return;

  LoopView view(*this);
  const Loop& loop = met.known->loop;
  const uint64_t cycles_left = end - cycles(), cycles_skipped = loop.skip(view, cycles_left);
  slice_end_ += cycles_skipped;
  skipped_ += cycles_skipped;
  met.tried(cycles_skipped != 0, cycles_left / loop.period);
  if (cycles_left / loop.period < 2) chip_.work_beside(Waiting(view, *met.known, tick_due_ - cycles()));
}

// Whether the code of a turn and the devices it reads may still be accessed.
bool CortexM::turn_allowed(MetLoop& met) {
  if (met.checked == protection_version_) return true;
  const auto all_allowed = [&](uint32_t first, uint32_t last, bool fetch) {
    const translate::Tier::Answer answer = allows(first, false, fetch);
    return answer.allowed && answer.last >= last;
  };
  for (const auto& [first, last] : met.known->code) {
    if (!all_allowed(first, last, true)) return false;
  }
  for (const Loop::Source& source : met.known->loop.sources) {
    const bool device = source.kind == Loop::Source::Kind::Device;
    if (device && !all_allowed(source.where, source.where + source.size - 1, false)) return false;
  }
  met.checked = protection_version_;
  return true;
}

// ── Recording ─────────────────────────────────────────────────────────

// Before the instruction at s.r[15], which is in `page`.
void CortexM::follow(CodePage& page) {
  constexpr unsigned kLongestTurn = 2000;  // instructions
  Recording& recording = *recording_;
  const Insn& insn = page.insns[(s.r[15] - page.address) / 2];
  const bool usual = &page != alone_.get() && !watch_hit_ && ++recording.instructions <= kLongestTurn;
  const bool decoded = usual && ((insn.handler != 0 && insn.it == s.it) || decode_at(page));
  if (!decoded) return recording_failed();
  // What becomes of a reservation is for all the cores together to say.
  const bool is_exclusive = insn.op == Op::Ldrex || insn.op == Op::Strex;
  if (is_exclusive && bus_.shared()) return recording_failed();
  const uint32_t pc = s.r[15];
  recording.turn.add_code(pc, pc + insn.length - 1);
  recording.follower.before(insn, pc, s, cycles() - recording.start);
  if (recording.recorder.failed()) recording_failed();
}

// It has been executed.
void CortexM::followed() {
  Recording& recording = *recording_;
  KnownLoop& turn = recording.turn;
  const bool as_usual =
      !raised_ && !sleeping_ && !watch_hit_ && loop_mode() == turn.mode && code_version_ == turn.code_version;
  if (as_usual) recording.follower.after(s);
  if (!as_usual || recording.recorder.failed()) return recording_failed();
  if (s.r[15] != turn.head || s.it != 0) return;

  recording.follower.finish(s);
  std::optional<Loop> loop = recording.recorder.finish(cycles() - recording.start);
  if (!loop) return recording_failed();
  turn.loop = std::move(*loop);
  turn.changes_masks = recording.follower.changes_masks();
  recording.met.learn(std::move(turn), protection_version_);
  waiting_ = &recording.met;
  recording_.reset();
}

void CortexM::recording_failed() {
  recording_->met.failed();
  recording_.reset();
}

// run() ends.  With a deadline in every cycle no turn fits between two of them.
void CortexM::pause_recording() {
  if (recording_ == nullptr) return;
  if (sleeping_ || at_breakpoint_ || watch_hit_) return stop_recording();
  recording_->left_at = cycles();
}

// It begins again: others may have written what the turn has loaded or stored, and
// what it would load now is not what was recorded.
void CortexM::resume_recording() {
  if (recording_ == nullptr) return;
  const bool goes_on = recording_->left_at == cycles() && observer_ == nullptr && watchpoints_.empty() &&
                       recording_->recorder.holds(recording_->view);
  if (!goes_on) stop_recording();
}

void CortexM::forget_loops() {
  met_loops_.forget();
  waiting_ = nullptr;
  recording_.reset();
}

void CortexM::stop_recording() {
  if (recording_ == nullptr) return;
  recording_->met.interrupted();
  recording_.reset();
}

}  // namespace costar::target::arm
