#include "costar/target/arm/cortex_m.hpp"

#include <algorithm>
#include <bit>
#include <charconv>
#include <format>
#include <stdexcept>
#include <utility>

namespace costar::target::arm {

// ── Configuration ─────────────────────────────────────────────────────

namespace {

struct Type {
  const char* name;
  Config config;
};

const Type kTypes[] = {
    {"cortex-m0", {.isa = {.mainline = false}, .cpuid = 0x410C'C200, .has_vtor = false, .irq_lines = 32,
                   .priority_bits = 2, .mpu_regions = 0}},
    {"cortex-m0plus", {.isa = {.mainline = false}, .cpuid = 0x410C'C601, .irq_lines = 32, .priority_bits = 2}},
    {"cortex-m3", {.cpuid = 0x412F'C231, .has_bitband = true}},
    {"cortex-m4", {.isa = {.dsp = true, .fp = Isa::Single}, .cpuid = 0x410F'C241, .has_bitband = true}},
    {"cortex-m7", {.isa = {.dsp = true, .fp = Isa::Double, .fp5 = true}, .cpuid = 0x411F'C272, .has_caches = true}},
    {"cortex-m23", {.isa = {.mainline = false, .v8 = true, .security = true}, .cpuid = 0x411C'D200,
                    .priority_bits = 2, .sau_regions = 8}},
    {"cortex-m33", {.isa = {.v8 = true, .dsp = true, .security = true, .fp = Isa::Single, .fp5 = true},
                    .cpuid = 0x410F'D213, .sau_regions = 8}},
};

[[noreturn]] void reject(const CoreSpec& spec, const std::string& why) {
  throw std::invalid_argument(std::format("board: core {}: {}", spec.type, why));
}

std::vector<Config::Attribution> read_idau(const CoreSpec& spec, std::string_view text) {
  std::vector<Config::Attribution> regions;
  const auto number = [&](std::string_view digits) {
    if (digits.starts_with("0x")) digits.remove_prefix(2);
    uint32_t value = 0;
    const auto [end, error] = std::from_chars(digits.data(), digits.data() + digits.size(), value, 16);
    if (error != std::errc{} || end != digits.data() + digits.size()) reject(spec, "idau: not a hexadecimal address");
    return value;
  };
  while (!text.empty()) {
    const std::string_view item = text.substr(0, text.find(','));
    text.remove_prefix(std::min(text.size(), item.size() + 1));
    const std::string_view region = item.substr(std::min(item.find_first_not_of(' '), item.size()));
    const size_t dash = region.find('-'), colon = region.find(':');
    if (dash == std::string_view::npos || colon == std::string_view::npos || colon < dash) {
      reject(spec, "idau: expected \"first-last:ns|nsc|s, ...\"");
    }
    const std::string_view kind = region.substr(colon + 1);
    if (kind != "ns" && kind != "nsc" && kind != "s") reject(spec, "idau: a region is ns, nsc or s");
    regions.push_back({number(region.substr(0, dash)), number(region.substr(dash + 1, colon - dash - 1)), kind != "ns",
                       kind == "nsc"});
    if ((regions.back().first & 31) != 0 || (regions.back().last & 31) != 31) {
      reject(spec, "idau: regions are multiples of 32 bytes");
    }
  }
  return regions;
}

}  // namespace

Config read_config(const CoreSpec& spec) {
  const auto type = std::ranges::find_if(kTypes, [&](const Type& t) { return spec.type == t.name; });
  if (type == std::end(kTypes)) reject(spec, "not a Cortex-M type");
  Config config = type->config;
  config.name = spec.type;
  const bool fp_possible = config.isa.fp != Isa::None;
  const bool security_possible = config.isa.security;
  config.irq_lines = std::min(spec.irq_lines, config.isa.mainline ? 480u : config.irq_lines);

  for (const auto& [name, value] : spec.params) {
    const auto wrong_type = [&] { reject(spec, "parameter " + name + " has the wrong type"); };
    const auto number = [&](int64_t low, int64_t high) {
      const int64_t* n = std::get_if<int64_t>(&value);
      if (n == nullptr) wrong_type();
      if (*n < low || *n > high) reject(spec, std::format("parameter {} must be {} to {}", name, low, high));
      return static_cast<uint32_t>(*n);
    };
    const auto boolean = [&] {
      const bool* b = std::get_if<bool>(&value);
      if (b == nullptr) wrong_type();
      return *b;
    };
    const auto text = [&]() -> const std::string& {
      const std::string* t = std::get_if<std::string>(&value);
      if (t == nullptr) wrong_type();
      return *t;
    };
    if (name == "fpu") {
      if (std::holds_alternative<bool>(value)) {
        if (!boolean()) config.isa.fp = Isa::None;
        else if (!fp_possible) reject(spec, "has no FPU option");
        continue;
      }
      const std::string& kind = text();
      if (kind != "none" && kind != "sp" && kind != "dp") reject(spec, "fpu is none, sp or dp");
      if (kind != "none" && !fp_possible) reject(spec, "has no FPU option");
      if (kind == "dp" && spec.type != "cortex-m7") reject(spec, "has no double-precision FPU");
      config.isa.fp = kind == "none" ? Isa::None : kind == "sp" ? Isa::Single : Isa::Double;
    } else if (name == "dsp" && spec.type == "cortex-m33") {
      config.isa.dsp = boolean();
    } else if (name == "mpu_regions") {
      config.mpu_regions = number(0, 16);
    } else if (name == "sau_regions" && security_possible) {
      config.sau_regions = number(0, 8);
    } else if (name == "security" && security_possible) {
      config.isa.security = boolean();
    } else if (name == "priority_bits") {
      config.priority_bits = number(2, config.isa.mainline ? 8 : 2);
    } else if (name == "vtor") {
      config.vtor = number(0, 0xFFFF'FF80);
    } else if (name == "vtor_ns") {
      config.vtor_ns = number(0, 0xFFFF'FF80);
    } else if (name == "bitband" && type->config.has_bitband) {
      config.has_bitband = boolean();
    } else if (name == "systick_ref_divider") {
      config.systick_ref_divider = number(0, 1 << 20);
    } else if (name == "cpuid") {
      config.cpuid = number(0, 0xFFFF'FFFF);
      const auto part = [](uint32_t id) { return id & 0xFF0F'FFF0; };
      if (part(config.cpuid) != part(type->config.cpuid)) reject(spec, "cpuid is another core's");
    } else if ((name == "icache_kb" || name == "dcache_kb") && config.has_caches) {
      const uint32_t size = number(0, 64);
      if (size != 0 && (size < 4 || !std::has_single_bit(size))) reject(spec, name + " is 0, 4, 8, 16, 32 or 64");
      (name[0] == 'i' ? config.icache_kb : config.dcache_kb) = size;
    } else if ((name == "itcm_kb" || name == "dtcm_kb") && config.has_caches) {
      const uint32_t size = number(0, 16 << 10);
      if (size != 0 && (size < 4 || !std::has_single_bit(size))) reject(spec, name + " is 0 or a power of 2 from 4");
      (name[0] == 'i' ? config.itcm_kb : config.dtcm_kb) = size;
    } else if (name == "cache_check" && config.has_caches) {
      config.cache_check = boolean();
    } else if (name == "idau" && security_possible) {
      config.idau = read_idau(spec, text());
    } else {
      reject(spec, "has no parameter " + name);
    }
  }
  if (!config.isa.security) config.sau_regions = 0;
  if ((config.vtor | config.vtor_ns) % 128 != 0) reject(spec, "vtor must be a multiple of 128");
  return config;
}

void add_core_types(CoreTypes& types) {
  for (const Type& type : kTypes) {
    types[type.name] = [](Chip& chip, Bus& bus, const CoreSpec& spec) {
      return std::make_unique<CortexM>(chip, bus, read_config(spec));
    };
  }
}

// ── Building and reset ────────────────────────────────────────────────

CortexM::CortexM(Chip& chip, Bus& bus, Config config)
    : chip_(chip), bus_(bus), config_(std::move(config)), isa_(config_.isa) {
  // GDB's features m-profile, vfp, m-system and secext, in that order.
  for (int n = 0; n <= 12; ++n) registers_.push_back({std::format("r{}", n), 32});
  for (const char* name : {"sp", "lr", "pc", "xpsr"}) registers_.push_back({name, 32});
  if (isa_.fp != Isa::None) {
    for (int n = 0; n < 16; ++n) registers_.push_back({std::format("d{}", n), 64});
    registers_.push_back({"fpscr", 32});
  }
  std::vector<std::string> system = {"msp", "psp", "primask", "control"};
  if (isa_.mainline) system.insert(system.end(), {"basepri", "faultmask"});
  if (isa_.v8 && (isa_.mainline || isa_.security)) system.insert(system.end(), {"msplim", "psplim"});
  for (const std::string& name : system) registers_.push_back({name, 32});
  if (isa_.security) {
    for (const char* state : {"_ns", "_s"}) {
      for (const std::string& name : system) registers_.push_back({name + state, 32});
    }
  }
  if (config_.cache_check && config_.dcache_kb != 0) cache_check_.emplace(config_.dcache_kb << 10);
  bus_.on_change([this](uint32_t address, uint32_t size) { memory_changed(address, size); });
  alone_ = std::make_unique<CodePage>();
  reset_page(*alone_);
  views_stale_ = true;
  s.r[13] = 0;
  context_changed();
}

void CortexM::reset(uint32_t) {
  flush_console();
  left_ = 0;  // the clock starts again
  slice_end_ = 0;
  tick_due_ = UINT64_MAX;
  forget_loops();
  ticks_stopped_ = false;
  stopping_ = at_breakpoint_ = false;
  views_stale_ = true;
  s = {};
  s.z = 1;
  s.r[14] = 0xFFFF'FFFF;
  ipsr_ = 0;
  secure_ = isa_.security;
  sleeping_ = sleeping_for_event_ = event_ = false;
  fp_active_ = secure_fp_active_ = fp_secure_ = false;
  exclusive_ = 0;

  bank_ = {};
  for (Bank& bank : bank_) {
    // STKALIGN; unaligned accesses fault on the small cores; in Armv8-M bit 0 is 1.
    bank.ccr = 0x200 | (isa_.mainline ? 0 : 0x8) | (isa_.v8 ? 0x1 : 0);
    if (config_.has_caches) bank.ccr |= 0x4'0000;  // branch prediction: always on
    bank.fpccr = 0xC000'0000;                      // ASPEN, LSPEN
    if (config_.systick_ref_divider == 0) bank.tick_control = 4;  // CLKSOURCE: only the core's clock
  }
  bank_[0].vtor = isa_.security ? config_.vtor_ns : config_.vtor;
  bank_[1].vtor = config_.vtor;
  bus_fault_enabled_ = secure_fault_enabled_ = 0;
  bus_fault_status_ = bus_fault_address_ = hard_fault_status_ = debug_fault_status_ = 0;
  secure_fault_status_ = secure_fault_address_ = 0;
  aircr_ = nsacr_ = actlr_ = demcr_ = cache_select_ = 0;
  peripheral_port_control_ = 0x9;  // enabled, 512 MB
  cache_control_ = 0;
  itcm_control_ = 1;
  bus_slave_control_ = 0x800;
  if (cache_check_) cache_check_->reset();
  sau_control_ = sau_region_ = 0;
  sau_base_ = sau_limit_ = {};
  // The lines themselves are their peripherals' business.
  irq_pending_ = irq_level_;
  irq_enabled_ = irq_active_ = irq_non_secure_ = {};
  irq_priority_ = {};
  active_priority_ = 256;
  active_count_ = 0;
  cycle_counter_enabled_ = cycle_counter_ = 0;
  trace_unlocked_ = said_trace_locked_ = false;
  itm_control_ = itm_enabled_ = itm_privileged_ = 0;

  uint32_t stack = 0, start = 0;
  const bool readable = !read_vector(0, secure_, stack) && !read_vector(kReset, secure_, start);
  hard_fault_status_ = 0;
  s.r[13] = stack & ~3u;
  s.r[15] = start & ~1u;
  thumb_ = start & 1;
  context_changed();
  pending_changed();
  if (!readable) {
    lockup(std::format("the reset vector at 0x{:08x} can't be read", bank_[secure_].vtor));
  } else if (stack == UINT32_MAX && start == UINT32_MAX) {  // it would fault, and find no handler either
    lockup(std::format("the vector table at 0x{:08x} is blank: is there an image (a bootloader's?) missing", bank_[secure_].vtor));
  } else {
    check_initial_stack();
  }
}

// The word below the initial stack pointer is the first to be used.  0 says
// that the image leaves the stack to its code, or that there is no image.
void CortexM::check_initial_stack() {
  const uint32_t stack = s.r[13];
  if (stack == 0 || stack == stack_told_ || bus_.stores_reach(stack - 4)) return;
  if (!bus_.is_memory(stack - 4, 4) && bus_.peek(stack - 4, 4)) return;  // a peripheral's memory, perhaps
  stack_told_ = stack;
  report(stack, std::format("the initial stack pointer, 0x{:08x}, isn't in or at the end of RAM (vector table at 0x{:08x}): "
                            "is this image for a chip with other memory?", stack, bank_[secure_].vtor));
}

// ── Running ───────────────────────────────────────────────────────────

void CortexM::run(uint64_t budget) {
  stopping_ = false;
  // The instruction a breakpoint stopped before is executed regardless of it.
  if (std::exchange(at_breakpoint_, false) && !watch_hit_) passed_breakpoint_ = s.r[15];
  watch_hit_.reset();
  watched_.clear();
  const uint64_t end = budget > UINT64_MAX - cycles() ? UINT64_MAX : cycles() + budget;
  resume_recording();

  while (cycles() < end && !stopping_) {
    if (cycles() >= tick_due_) run_ticks();
    if (sleeping_) break;
    if (can_take_) {
      stop_recording();
      waiting_ = nullptr;
      take_exception();
      continue;
    }
    if (waiting_ != nullptr) go_round(std::min(end, tick_due_));
    const bool resuming = s.r[15] == passed_breakpoint_;
    if (!breakpoints_.empty() && breakpoints_.contains(s.r[15]) && !resuming) {
      at_breakpoint_ = true;
      break;
    }
    const Location location = locate(s.r[15], resuming);
    if (location.page == nullptr) continue;
    passed_breakpoint_ = kNoBreakpoint;
    const uint64_t now = cycles();
    // Entering an exception may have hit a watchpoint: stop after the handler's first instruction.
    if (recording_ != nullptr) follow(*location.page);
    const bool single = location.alone || observer_ != nullptr || watch_hit_ || recording_ != nullptr;
    slice_end_ = single ? now + 1 : std::min(end, tick_due_);
    left_ = slice_end_ - now;
    const uint32_t address = s.r[15];
    raised_ = {};
    interpret(*location.page);
    if (cycles() == now) {  // it was only decoded, or has to wait for another core
      if (resuming) passed_breakpoint_ = address;
      continue;
    }
    if (recording_ != nullptr) followed();
    if (observer_ != nullptr) observer_->executed(address, next_instruction());
    if (watch_hit_) break;
  }
  pause_recording();
  if (watch_hit_) at_breakpoint_ = true;  // also if something else ended the run before the handler's first instruction
  slice_end_ = cycles();
  left_ = 0;
}

void CortexM::cut() {
  if (left_ <= 1) return;
  slice_end_ -= left_ - 1;
  left_ = 1;
}

void CortexM::request_stop() {
  stopping_ = true;
  cut();
}

uint64_t CortexM::idle_cycles() const {
  if (!sleeping_) return 0;
  return tick_due_ == UINT64_MAX ? UINT64_MAX : tick_due_ - std::min(tick_due_, cycles());
}

void CortexM::skip(uint64_t count) {
  slice_end_ += count;
  if (exceptions_ != nullptr) exceptions_->slept(count);
  if (cycles() >= tick_due_) run_ticks();
}

std::string CortexM::mode_name() const {
  return ipsr_ == 0 ? "Thread mode" : std::format("the handler of exception {}", ipsr_);
}

void CortexM::lockup(const std::string& why) {
  flush_console();
  std::string text = std::format("lockup: {} (pc 0x{:08x}, in {}, HFSR 0x{:08x}, CFSR 0x{:08x})", why, s.r[15], mode_name(),
                                 hard_fault_status_, read_system(0xD28, secure_));
  chip_.trace("lockup", s.r[15], std::move(text));
  chip_.stop(1);
  request_stop();
}

void CortexM::context_changed() {
  s.fp_ready = 0;
  tier_stale_ = true;
  const Limit limit = stack_limit(secure_, process_stack_active());
  s.sp_limit = limit.applies ? limit.value : 0;
  trapped_offsets_ = (bank_[secure_].ccr & 8) != 0 ? ~0u : 0;
  if (views_stale_) forget_views();
  if (rules_stale_) forget_rules();
  const unsigned mode = mode_of(secure_, privileged());
  View* const known = find_view(mode);
  view_ = known != nullptr ? known : &make_view(mode);
}

void CortexM::forget_views() {
  for (const auto& view : views_) view->valid = false;
  view_of_mode_ = {};
  views_stale_ = false;
  forget_rules();
}

void CortexM::forget_rules() {
  ++protection_version_;
  for (unsigned mode = 0; mode < view_of_mode_.size(); mode += 2) view_of_mode_[mode] = nullptr;  // not bypassed
  for (CodePage* page : straddling_) page->insns[CodePage::kEntries - 1].handler = 0;
  straddling_.clear();
  rules_stale_ = false;
}

CortexM::View* CortexM::find_view(unsigned mode) {
  View*& known = view_of_mode_[mode];
  if (known != nullptr) return known;
  const Rules rules = rules_of(mode);
  const uint64_t digest = digest_of(rules, config_.mpu_regions);
  for (const auto& view : views_) {
    if (!view->valid || view->mode != mode || view->digest != digest || view->rules != rules) continue;
    known = view.get();
    break;
  }
  return known;
}

CortexM::View& CortexM::make_view(unsigned mode) {
  const auto unused = std::ranges::find(views_, false, &View::valid);
  View* view = nullptr;
  if (unused != views_.end()) {
    view = unused->get();
  } else if (views_.size() < kMostViews) {
    view = views_.emplace_back(std::make_unique<View>()).get();
  } else {
    view = views_[next_view_++ % kMostViews].get();
    std::ranges::replace(view_of_mode_, view, nullptr);
  }
  view->mode = mode;
  view->rules = rules_of(mode);
  view->digest = digest_of(view->rules, config_.mpu_regions);
  for (unsigned n = 0; n < kDirectEntries; ++n) view->read[n] = view->write[n] = no_access(n);
  view->code.fill({1, nullptr});  // no page has an odd address
  view->allowed = {};
  view->valid = true;
  view->windows_known = false;
  view->entries = 0;
  return *(view_of_mode_[mode] = view);
}

// Those of protect(): none if the MPU is bypassed.
CortexM::Rules CortexM::rules_of(unsigned mode) const {
  Rules rules;
  if ((mode & 1) != 0) return rules;
  const Bank& bank = bank_[mode >> 2];
  rules.control = bank.mpu_control;
  std::ranges::copy(bank.mpu_base, rules.base.begin());
  std::ranges::copy(bank.mpu_attributes, rules.attributes.begin());
  std::ranges::copy(bank.mair, rules.mair.begin());
  return rules;
}

uint64_t CortexM::digest_of(const Rules& rules, unsigned regions) {
  uint64_t digest = rules.control;
  for (unsigned n = 0; n < regions; ++n) {
    digest = (digest ^ (uint64_t{rules.base[n]} << 32 | rules.attributes[n])) * 0x9E37'79B9'7F4A'7C15;
    digest ^= digest >> 32;
  }
  return digest;
}

void CortexM::forget_direct_accesses() {
  views_stale_ = true;
  const uint32_t fp_ready = s.fp_ready;
  context_changed();
  s.fp_ready = fp_ready;
}

// ── Registers ─────────────────────────────────────────────────────────

uint32_t CortexM::psr() const {
  uint32_t value = read_nzcv(s) | ipsr_ | thumb_ << 24;
  if (isa_.mainline) value |= s.q << 27 | (s.it & 3) << 25 | (s.it >> 2) << 10;
  if (isa_.dsp) value |= s.ge << 16;
  return value;
}

void CortexM::write_psr(uint32_t value) {
  write_nzcv(s, value);
  ipsr_ = value & (isa_.mainline || isa_.v8 ? 0x1FF : 0x3F);
  thumb_ = value >> 24 & 1;
  if (isa_.mainline) {
    s.q = value >> 27 & 1;
    s.it = (value >> 25 & 3) | (value >> 10 & 0x3F) << 2;
  }
  if (isa_.dsp) s.ge = value >> 16 & 15;
}

void CortexM::park_sp() {
  Bank& bank = bank_[secure_];
  (process_stack_active() ? bank.process_sp : bank.main_sp) = s.r[13];
}

void CortexM::unpark_sp() {
  const Bank& bank = bank_[secure_];
  s.r[13] = process_stack_active() ? bank.process_sp : bank.main_sp;
}

uint32_t CortexM::read_sp(bool secure, bool process) const {
  if (secure == secure_ && process == process_stack_active()) return s.r[13];
  return process ? bank_[secure].process_sp : bank_[secure].main_sp;
}

void CortexM::write_sp(bool secure, bool process, uint32_t value) {
  value &= ~3u;
  if (secure == secure_ && process == process_stack_active()) {
    s.r[13] = value;
  } else {
    (process ? bank_[secure].process_sp : bank_[secure].main_sp) = value;
  }
}

uint32_t CortexM::control(bool secure) const {
  const Bank& bank = bank_[secure];
  return bank.unprivileged | bank.process_stack << 1 | uint32_t{fp_active_} << 2 | uint32_t{secure && secure_fp_active_} << 3;
}

void CortexM::write_control(bool secure, uint32_t value) {
  park_sp();
  Bank& bank = bank_[secure];
  if (isa_.mainline || isa_.v8 || config_.name == "cortex-m0plus") bank.unprivileged = value & 1;
  // In Handler mode Armv7-M ignores a write to SPSEL; Armv8-M keeps it for the other state's Thread mode.
  if (!handler_mode() || isa_.v8) bank.process_stack = value >> 1 & 1;
  if (isa_.fp != Isa::None) {
    fp_active_ = (value & 4) != 0;
    if (secure) secure_fp_active_ = (value & 8) != 0;
  }
  unpark_sp();
  context_changed();
}

// ── MRS, MSR and CPS ──────────────────────────────────────────────────

using namespace special;

Flow CortexM::read_special(uint32_t number, uint32_t& value) {
  value = 0;
  if (number < 8) {
    if (number == 4) return unpredictable({.op = Op::Mrs, .imm = number});
    if ((number & 4) == 0) value |= psr() & 0xF80F'0000;  // APSR
    if ((number & 1) != 0) value |= ipsr_;                // IPSR; EPSR reads as zero
    return Flow::Next;
  }
  const bool non_secure = (number & kNonSecure) != 0;
  if (non_secure) {
    if (!isa_.security) return unpredictable({.op = Op::Mrs, .imm = number});
    if (!secure_ || !privileged()) return Flow::Next;  // reads as zero
    if (number == kSpNonSecure) {
      value = read_sp(false, !handler_mode() && bank_[0].process_stack != 0);
      return Flow::Next;
    }
  }
  const bool secure = secure_ && !non_secure;
  const Bank& bank = bank_[secure];
  const uint32_t which = number & ~kNonSecure;
  if (which != kControl && !privileged()) return Flow::Next;
  const bool limits = isa_.v8 && (isa_.mainline || secure);
  switch (which) {
    case kMsp: value = read_sp(secure, false); return Flow::Next;
    case kPsp: value = read_sp(secure, true); return Flow::Next;
    case kPrimask: value = bank.primask; return Flow::Next;
    case kControl: value = control(secure); return Flow::Next;
    case kMspLimit:
      if (!limits) break;
      value = bank.main_limit;
      return Flow::Next;
    case kPspLimit:
      if (!limits) break;
      value = bank.process_limit;
      return Flow::Next;
    case kBasepri:
    case kBasepriMax:
      if (!isa_.mainline) break;
      value = bank.basepri;
      return Flow::Next;
    case kFaultmask:
      if (!isa_.mainline) break;
      value = bank.faultmask;
      return Flow::Next;
    default: break;
  }
  return unpredictable({.op = Op::Mrs, .imm = number});
}

Flow CortexM::write_special(uint32_t number, unsigned mask, uint32_t value) {
  if (number < 8) {
    if (number == 4) return unpredictable({.op = Op::Msr, .imm = number});
    if ((number & 4) != 0) return Flow::Next;  // IPSR and EPSR ignore writes
    if ((mask & 2) != 0) {
      write_nzcv(s, value);
      if (isa_.mainline) s.q = value >> 27 & 1;
    }
    if ((mask & 1) != 0 && isa_.dsp) s.ge = value >> 16 & 15;
    return Flow::Next;
  }
  const bool non_secure = (number & kNonSecure) != 0;
  if (non_secure && !isa_.security) return unpredictable({.op = Op::Msr, .imm = number});
  if (!privileged() || (non_secure && !secure_)) return Flow::Next;  // ignored
  if (number == kSpNonSecure) {
    const bool process = !handler_mode() && bank_[0].process_stack != 0;
    const Limit limit = stack_limit(false, process);
    if (limit.applies && (value & ~3u) < limit.value) return stack_overflow();
    write_sp(false, process, value);
    return Flow::Next;
  }
  const bool secure = secure_ && !non_secure;
  Bank& bank = bank_[secure];
  const bool limits = isa_.v8 && (isa_.mainline || secure);
  switch (number & ~kNonSecure) {
    case kMsp: write_sp(secure, false, value); return Flow::Next;
    case kPsp: write_sp(secure, true, value); return Flow::Next;
    case kPrimask:
      bank.primask = value & 1;
      priority_changed();
      return Flow::Next;
    case kControl:
      write_control(secure, value);
      return Flow::Sync;
    case kMspLimit:
    case kPspLimit:
      if (!limits) break;
      ((number & 1) != 0 ? bank.process_limit : bank.main_limit) = value & ~7u;
      context_changed();
      return Flow::Sync;
    case kBasepri:
      if (!isa_.mainline) break;
      bank.basepri = implemented_priority(value & 0xFF);
      priority_changed();
      return Flow::Next;
    case kBasepriMax: {
      if (!isa_.mainline) break;
      const uint32_t raised = implemented_priority(value & 0xFF);
      if (raised != 0 && (raised < bank.basepri || bank.basepri == 0)) bank.basepri = raised;
      priority_changed();
      return Flow::Next;
    }
    case kFaultmask:
      if (!isa_.mainline) break;
      return change_masks(false, true, (value & 1) != 0);
    default: break;
  }
  return unpredictable({.op = Op::Msr, .imm = number});
}

Flow CortexM::change_masks(bool primask, bool faultmask, bool set) {
  if (!privileged()) return Flow::Next;
  Bank& bank = bank_[secure_];
  if (primask) bank.primask = set;
  if (faultmask && (!set || execution_priority() > -1)) bank.faultmask = set;
  priority_changed();
  if (!faultmask) return Flow::Next;
  context_changed();  // it can bypass the MPU and the stack limits
  return Flow::Sync;
}

// ── Debugging ─────────────────────────────────────────────────────────

uint64_t CortexM::read_register(size_t index) const {
  if (index < 13) return s.r[index];
  if (index == 13) return s.r[13];
  if (index == 14) return s.r[14];
  if (index == 15) return s.r[15];
  if (index == 16) return psr();
  const std::string& name = registers_.at(index).name;
  if (name == "fpscr") return s.fpscr;
  if (name[0] == 'd') return read_d(s, static_cast<unsigned>(index - 17));
  const size_t state = name.find('_');
  const bool secure = state == std::string::npos ? secure_ : name.ends_with("_s");
  const std::string_view base = std::string_view(name).substr(0, state);
  const Bank& bank = bank_[secure];
  if (base == "msp") return read_sp(secure, false);
  if (base == "psp") return read_sp(secure, true);
  if (base == "primask") return bank.primask;
  if (base == "control") return control(secure);
  if (base == "basepri") return bank.basepri;
  if (base == "faultmask") return bank.faultmask;
  if (base == "msplim") return bank.main_limit;
  return bank.process_limit;
}

void CortexM::write_register(size_t index, uint64_t wide_value) {
  stop_recording();
  const auto value = static_cast<uint32_t>(wide_value);
  if (index < 13 || index == 14) {
    s.r[index] = value;
    return;
  }
  if (index == 13) {
    s.r[13] = value & ~3u;
    return;
  }
  if (index == 15) {
    s.r[15] = value & ~1u;
    s.it = 0;
    return;
  }
  if (index == 16) {
    park_sp();
    write_psr(value);
    unpark_sp();
    context_changed();
    return;
  }
  const std::string& name = registers_.at(index).name;
  if (name == "fpscr") {
    s.fpscr = value & kFpscrWritable;
    return;
  }
  if (name[0] == 'd') {
    write_d(s, static_cast<unsigned>(index - 17), wide_value);
    return;
  }
  const size_t state = name.find('_');
  const bool secure = state == std::string::npos ? secure_ : name.ends_with("_s");
  const std::string_view base = std::string_view(name).substr(0, state);
  Bank& bank = bank_[secure];
  if (base == "msp") write_sp(secure, false, value);
  if (base == "psp") write_sp(secure, true, value);
  if (base == "primask") bank.primask = value & 1;
  if (base == "control") write_control(secure, value);
  if (base == "basepri") bank.basepri = implemented_priority(value & 0xFF);
  if (base == "faultmask") bank.faultmask = value & 1;
  if (base == "msplim") bank.main_limit = value & ~7u;
  if (base == "psplim") bank.process_limit = value & ~7u;
  context_changed();
  priority_changed();
}

void CortexM::set_breakpoint(uint32_t address, bool on) {
  forget_loops();
  if (on) {
    if (breakpoints_.insert(address).second && tier_) tier_->set_breakpoint(address, true);
  } else if (breakpoints_.erase(address) != 0 && tier_) {
    tier_->set_breakpoint(address, false);
    for (const auto& [start, page] : pages_) reset_page(*page);  // to enter the function again
  }
  const auto page = pages_.find(address & ~(CodePage::kSize - 1));
  if (page != pages_.end()) page->second->insns[address % CodePage::kSize / 2].handler = 0;
}

bool CortexM::set_watchpoint(uint32_t address, uint32_t size, Watch kind, bool on) {
  const Watched watched{address, size, kind};
  if (on) {
    watchpoints_.push_back(watched);
  } else if (const auto it = std::ranges::find(watchpoints_, watched); it != watchpoints_.end()) {
    watchpoints_.erase(it);
  }
  forget_direct_accesses();
  return true;
}

const CortexM::Watched* CortexM::find_watchpoint(uint32_t address, uint32_t size, bool write) const {
  const auto kind = static_cast<uint8_t>(write ? Watch::Write : Watch::Read);
  for (const Watched& watched : watchpoints_) {
    const bool overlaps =
        address < uint64_t{watched.address} + watched.size && watched.address < uint64_t{address} + size;
    if (overlaps && (static_cast<uint8_t>(watched.kind) & kind) != 0) return &watched;
  }
  return nullptr;
}

void CortexM::check_watchpoints(uint32_t address, uint32_t size, bool write) {
  const Watched* watched = find_watchpoint(address, size, write);
  if (watched == nullptr) return;
  watched_.push_back({address, size, write});
  if (!watch_hit_) watch_hit_ = std::max(address, watched->address);
  cut();
}

bool CortexM::observe(InstructionObserver* observer) {
  observer_ = observer;
  cut();
  return true;
}

uint32_t CortexM::next_instruction() const {
  if (!raised_ || raised_.lockup) return s.r[15];
  const uint32_t vector = bank_[raised_.secure].vtor + 4 * raised_.number;
  return in_disabled_tcm(vector) ? 0 : bus_.peek(vector, 4).value_or(0) & ~1u;
}

// ── Snapshots ─────────────────────────────────────────────────────────

void CortexM::state(StateIo& io) {
  io(slice_end_, s, ipsr_, thumb_, secure_, sleeping_, sleeping_for_event_, event_, ticks_stopped_);
  io(fp_active_, secure_fp_active_, fp_secure_, exclusive_, bank_);
  io(bus_fault_enabled_, secure_fault_enabled_, bus_fault_status_, bus_fault_address_, hard_fault_status_,
     debug_fault_status_, secure_fault_status_, secure_fault_address_);
  io(aircr_, nsacr_, actlr_, demcr_, cache_select_, sau_control_, sau_region_, sau_base_, sau_limit_);
  io(irq_pending_, irq_enabled_, irq_active_, irq_level_, irq_non_secure_, irq_priority_);
  io(cycle_counter_enabled_, cycle_counter_, itm_control_, itm_enabled_, itm_privileged_, console_);
  if (config_.has_caches) {
    io(peripheral_port_control_, cache_control_, bus_slave_control_, itcm_control_, trace_unlocked_, said_trace_locked_);
  }
  if (cache_check_) cache_check_->state(io);
  io(faults_told_, told_count_, stack_told_);
  if (!io.restoring()) return;
  left_ = 0;
  at_breakpoint_ = false;
  passed_breakpoint_ = kNoBreakpoint;
  watch_hit_.reset();
  watched_.clear();
  active_count_ = 0;
  for (unsigned number = 2; number < kFirstIrq + config_.irq_lines; ++number) {
    active_count_ += is_active(number, false) + (isa_.security && is_active(number, true));
  }
  active_priority_ = active_priority();
  forget_loops();
  forget_direct_accesses();
  pending_changed();
  ticks_changed();
}

}  // namespace costar::target::arm
