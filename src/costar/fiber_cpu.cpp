#include "costar/fiber_cpu.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <utility>

#include <boost/context/protected_fixedsize_stack.hpp>

#include "costar/abi.hpp"
#include "costar/debug.hpp"
#include "costar/os.hpp"

#if defined(__SANITIZE_ADDRESS__)
#define COSTAR_ASAN 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define COSTAR_ASAN 1
#endif
#endif
#ifdef COSTAR_ASAN
#include <sanitizer/asan_interface.h>
#include <sanitizer/common_interface_defs.h>
#endif

namespace ctx = boost::context;

namespace {

// AddressSanitizer must be told about every switch between stacks: start
// before jumping (saving the leaving stack's fake frames, or nullptr when the
// leaving thread is done for good), finish after arriving.  Without ASan
// these do nothing.
void start_switch([[maybe_unused]] void** fake_stack, [[maybe_unused]] const void* bottom,
                  [[maybe_unused]] size_t size) {
#ifdef COSTAR_ASAN
  __sanitizer_start_switch_fiber(fake_stack, bottom, size);
#endif
}

void finish_switch([[maybe_unused]] void* fake_stack, [[maybe_unused]] const void** from_bottom,
                   [[maybe_unused]] size_t* from_size) {
#ifdef COSTAR_ASAN
  __sanitizer_finish_switch_fiber(fake_stack, from_bottom, from_size);
#endif
}

// A discarded stack's memory may be mapped again for another: forget what
// ASan knew about it.
void forget_stack([[maybe_unused]] const ctx::stack_context& stack) {
#ifdef COSTAR_ASAN
  ASAN_UNPOISON_MEMORY_REGION(static_cast<char*>(stack.sp) - stack.size, stack.size);
#endif
}

// Thread stacks are painted with this, so that what a thread has used shows.
// The functions below read and write other threads' stacks, where ASan may
// have poisoned live frames' redzones: they are not instrumented, and use
// volatile words so that no loop becomes a (checked) memset call.
constexpr uint64_t kPaint = 0x6b617473'6b617473;  // "stakstak"

[[gnu::no_sanitize("address")]] void paint(char* from, char* to) {
  for (auto* word = reinterpret_cast<volatile uint64_t*>(from); word < reinterpret_cast<volatile uint64_t*>(to); ++word) {
    *word = kPaint;
  }
}

// The painted words just past a thread's limit that must stay painted.
constexpr size_t kCanary = 512;

// Looked at whenever firmware leaves its stack: a loop of known length,
// without an early exit, that compiles to a few vector instructions.
[[gnu::no_sanitize("address")]] bool canary_intact(const char* canary) {
  const auto* words = reinterpret_cast<const uint64_t*>(canary);
  uint64_t a = 0, b = 0, c = 0, d = 0;
  for (size_t i = 0; i < kCanary / sizeof(uint64_t); i += 8) {
    a |= (words[i] ^ kPaint) | (words[i + 4] ^ kPaint);
    b |= (words[i + 1] ^ kPaint) | (words[i + 5] ^ kPaint);
    c |= (words[i + 2] ^ kPaint) | (words[i + 6] ^ kPaint);
    d |= (words[i + 3] ^ kPaint) | (words[i + 7] ^ kPaint);
  }
  return (a | b | c | d) == 0;
}

// The lowest bytes of a thread stack belong to its RTOS, not to its frames.
// An RTOS told about the host stack (costar_thread_stack()) may keep markers
// at its base: Zephyr's CONFIG_STACK_SENTINEL writes a word there under
// CONFIG_ARCH_POSIX_UPDATE_STACK_INFO.  They are not stack use.
constexpr size_t kRtosMarkers = 64;

// Bytes in use below `top`: up to the deepest word that is no longer paint.
[[gnu::no_sanitize("address")]] size_t high_water(const char* base, const char* top) {
  auto* word = reinterpret_cast<const volatile uint64_t*>(base);
  while (word < reinterpret_cast<const volatile uint64_t*>(top) && *word == kPaint) ++word;
  return static_cast<size_t>(top - reinterpret_cast<const char*>(const_cast<const uint64_t*>(word)));
}

}  // namespace

// One RTOS thread: a guard-page-protected stack and the point it resumes at.
// Freeing a thread discards its stack without unwinding it, as deleting a
// thread does on real hardware.
struct costar_thread_s {
  costar::FiberCpu* cpu;
  void (*entry)(void*);
  void* arg;
  ctx::stack_context stack;
  ctx::detail::fcontext_t context;
  void* fake_stack = nullptr;  // ASan's, while the thread is switched out
  bool started = false;        // it has run, so ASan knows its stack
  bool finished = false;       // its entry returned: switched away for good
  unsigned index = 0;          // creation order since boot
  std::string name = {};       // the RTOS's, if it said
  size_t declared = 0;         // stack bytes its RTOS gave it (0: unknown)
  size_t limit = 0;            // bytes it may use (0: unchecked); its canary lies just past them
  bool overran = false;        // reported

  const void* bottom() const { return static_cast<char*>(stack.sp) - stack.size; }
  char* top() const { return static_cast<char*>(stack.sp); }
  // The lowest usable byte: the lowest page is the guard.
  char* base() const { return top() - stack.size + ctx::stack_traits::page_size(); }
  size_t used() const { return high_water(base() + kRtosMarkers, top()); }
  ~costar_thread_s() {
    forget_stack(stack);
    ctx::protected_fixedsize_stack{}.deallocate(stack);
  }
};

namespace costar {

namespace {
// RTOS stacks are sized for the target; host code (libc, tracing) needs more.
constexpr size_t kMinHostStack = 64 * 1024;
// Passed to a suspended thread to make it switch away for good (retire()).
int kRetire;

void run_reset_vector(void* reset) { reinterpret_cast<costar_image_reset_fn>(reset)(); }

// A port that names a line there isn't has a bug that would corrupt the CPU.
void check_irq(unsigned irq) {
  if (irq < COSTAR_IRQ_LINES) return;
  std::fprintf(stderr, "costar: firmware used IRQ line %u; there are %d\n", irq, COSTAR_IRQ_LINES);
  std::abort();
}
}  // namespace

FiberCpu::FiberCpu(const std::optional<std::filesystem::path>& image, void* machine, const Time& now)
    : Cpu(/*runs_ahead=*/false), image_file_(image), machine_(machine), now_(now) {}

// The threads run the image's code, and its destructors may still call
// costar.h.
FiberCpu::~FiberCpu() { power_off(); }

void FiberCpu::power_on(Time) {
  if (!image_file_) return;
  image_written_ = std::filesystem::last_write_time(*image_file_);
  image_.emplace(*image_file_);
  image_->attach(host_table(), machine_);
  running_ = create_thread(run_reset_vector, reinterpret_cast<void*>(image_->reset()), 0);
  state_ = State::Awake;
}

void FiberCpu::power_off() {
  if (in_run_) std::abort();
  retire_all();
  threads_.clear();
  threads_created_ = 0;
  overrun_.reset();
  pending_break_.reset();
  running_ = nullptr;
  trampoline_ = nullptr;
  request_ = {Request::Exit};
  state_ = State::Exited;
  busy_until_ = 0;
  pending_irqs_ = {};
  irqs_enabled_ = true;
  in_isr_ = false;
  timers_.cancel_all();
  isr_ = nullptr;
  switch_context_ = nullptr;
  symbols_.reset();
  image_.reset();
}

Cpu::State FiberCpu::run(Time) {
  in_run_ = true;
  while (state_ == State::Awake) {
    void* fake_stack = nullptr;
    start_switch(&fake_stack, running_->bottom(), running_->stack.size);
    running_->context = ctx::detail::jump_fcontext(running_->context, running_).fctx;
    finish_switch(fake_stack, nullptr, nullptr);
    if (request_.kind == Request::Call) {
      in_call_ = true;
      request_.call(request_.work);
      in_call_ = false;
    }
    check_canary(running_);
    if (overrun_) {
      if (pending_break_) take_break();  // the thread won't resume: break here
      state_ = State::Exited;  // as costar_cpu_stop()
      break;
    }
    switch (request_.kind) {
      case Request::Call: break;  // resume the thread
      case Request::Switch: running_ = request_.next; break;
      case Request::Halt: state_ = State::Halted; break;
      case Request::Poll:
        state_ = State::Busy;
        busy_until_ = time_add(now_, request_.cost);
        break;
      case Request::Exit: state_ = State::Exited; break;
    }
  }
  in_run_ = false;
  return state_;
}

void FiberCpu::advance_to(Time now) {
  timers_.expire(now, pending_irqs_);
  if (state_ == State::Busy && busy_until_ <= now) state_ = State::Awake;
  wake_for_interrupts();
}

void FiberCpu::raise_irq(unsigned irq) {
  check_irq(irq);
  pending_irqs_.add(irq);
  wake_for_interrupts();
}

// A pending IRQ wakes a halted CPU even if it is masked (WFI), and a busy one
// only if it can be delivered.
void FiberCpu::wake_for_interrupts() {
  if (pending_irqs_.empty()) return;
  if (state_ == State::Halted || (state_ == State::Busy && interruptible())) state_ = State::Awake;
}

Time FiberCpu::next_event() const {
  switch (state_) {
    case State::Awake: return now_;
    case State::Exited: return kNever;
    case State::Busy: return std::min(busy_until_, timers_.next());
    case State::Halted: return timers_.next();
  }
  return kNever;
}

std::vector<uint8_t> FiberCpu::save() {
  if (!can_save()) throw_unsupported("snapshots");
  return {};
}

void FiberCpu::restore(std::span<const uint8_t>) {
  if (!can_save()) throw_unsupported("snapshots");
}

CpuMemory* FiberCpu::memory() {
  if (!image_) return nullptr;
  if (!symbols_) {
    if (std::filesystem::last_write_time(*image_file_) != image_written_) {
      throw std::runtime_error(image_file_->string() + " has changed since the machine was powered on");
    }
    symbols_.emplace(*image_file_, reinterpret_cast<const void*>(image_->reset()));
  }
  return &*symbols_;
}

// ── Called by firmware ──────────────────────────────────────────────────

bool FiberCpu::break_in_call(std::string why) {
  if (!in_call_) return false;
  pending_break_ = std::move(why);
  return true;
}

void FiberCpu::take_break() { debug_break(*std::exchange(pending_break_, std::nullopt)); }

void FiberCpu::init(costar_isr_fn isr, void (*switch_context)()) {
  isr_ = isr;
  switch_context_ = switch_context;
}

void FiberCpu::halt() {
  if (pending_irqs_.empty()) yield(Request::Halt);
  deliver_interrupts();
}

void FiberCpu::poll(Time cost) {
  if (!in_run_) return;  // on the host thread (an image's constructor or destructor)
  deliver_interrupts();
  Time left = cost;
  do {
    const Time from = now_;
    yield(Request::Poll, nullptr, left);
    left -= now_ - from;
    deliver_interrupts();  // an ISR's own time, and other threads', isn't this one's work
  } while (left > 0);
}

void FiberCpu::stop() {
  yield(Request::Exit);
  std::abort();  // run() never resumes a stopped CPU.
}

unsigned FiberCpu::irq_lock() {
  const unsigned key = irqs_enabled_ ? COSTAR_IRQS_ENABLED : 0;
  irqs_enabled_ = false;
  return key;
}

void FiberCpu::irq_unlock(unsigned key) {
  irqs_enabled_ = key == COSTAR_IRQS_ENABLED;
  deliver_interrupts();
}

void FiberCpu::irq_pend(unsigned irq) {
  check_irq(irq);
  if (!in_run_) return;  // on the host thread (an image's destructor)
  pending_irqs_.add(irq);
  deliver_interrupts();
}

void FiberCpu::timer_set(unsigned irq, Time at) {
  check_irq(irq);
  timers_.set(irq, at);
}

costar_thread FiberCpu::thread_new(void (*entry)(void*), void* arg, size_t stack_hint) {
  costar_thread created = nullptr;
  on_host_stack([&] { created = create_thread(entry, arg, stack_hint); });
  return created;
}

costar_thread FiberCpu::create_thread(void (*entry)(void*), void* arg, size_t stack_hint) {
  auto thread = std::make_unique<costar_thread_s>();
  thread->cpu = this;
  thread->entry = entry;
  thread->arg = arg;
  thread->index = threads_created_++;
  // Room for the limit, its canary, and an overrun until the thread next returns to run().
  const size_t limit = limit_for(nullptr, stack_hint);
  const size_t size = std::max({stack_hint, kMinHostStack, limit == 0 ? 0 : limit + kCanary + kMinHostStack});
  thread->stack = ctx::protected_fixedsize_stack(size).allocate();
  paint(thread->base(), thread->top());
  thread->declared = stack_hint;
  thread->limit = limit;
  thread->context = ctx::detail::make_fcontext(thread->stack.sp, thread->stack.size, &FiberCpu::thread_main);
  threads_.push_back(std::move(thread));
  return threads_.back().get();
}

void FiberCpu::thread_switch(costar_thread next) {
  if (next != running_) yield(Request::Switch, next);
}

void FiberCpu::thread_free(costar_thread thread) {
  if (thread == running_) std::abort();
  auto it = std::ranges::find_if(threads_, [thread](const auto& t) { return t.get() == thread; });
  if (it == threads_.end()) std::abort();
  // A thread that jumped over its canary shows when its stack is scanned.
  const bool overran = thread->limit != 0 && !thread->overran && thread->used() > thread->limit;
  if (overran) overrun_ = stack_of(*thread);
  retire(thread);
  threads_.erase(it);
  if (overran) stop();
}

void FiberCpu::thread_describe(costar_thread thread, const char* name, size_t stack_size) {
  if (name != nullptr && *name != '\0') thread->name = name;
  if (stack_size == 0) return;
  thread->declared = stack_size;
  thread->limit = limit_for(thread, stack_size);
}

std::vector<ThreadStack> FiberCpu::stacks() const {
  std::vector<ThreadStack> out;
  for (const auto& thread : threads_) out.push_back(stack_of(*thread));
  return out;
}

std::vector<ThreadStack> FiberCpu::scan_overruns() {
  std::vector<ThreadStack> out;
  for (const auto& thread : threads_) {
    if (thread->limit == 0 || thread->overran || thread->used() <= thread->limit) continue;
    thread->overran = true;
    out.push_back(stack_of(*thread));
  }
  return out;
}

// ── Internals ───────────────────────────────────────────────────────────

ThreadStack FiberCpu::stack_of(const costar_thread_s& thread) {
  return {.name = thread.name.empty() ? "thread " + std::to_string(thread.index) : thread.name,
          .declared = thread.declared,
          .limit = thread.limit,
          .used = thread.used()};
}

// declared × allowance + extra, in whole words; 0 when unchecked, or when
// that is more than `thread`'s host stack holds with its canary (then only
// the guard page catches an overrun).  For a thread not yet created
// (nullptr), the stack will be made big enough.
size_t FiberCpu::limit_for(const costar_thread_s* thread, size_t declared) const {
  if (!stack_check_.enabled || declared == 0) return 0;
  const double bytes = std::ceil(static_cast<double>(declared) * stack_check_.allowance) +
                       static_cast<double>(stack_check_.extra);
  if (!(bytes < 0x1p40)) return 0;  // nonsense, or bigger than any stack worth checking
  const size_t limit = (static_cast<size_t>(bytes) + 7) & ~size_t{7};
  if (thread != nullptr && kRtosMarkers + limit + kCanary > static_cast<size_t>(thread->top() - thread->base())) return 0;
  return limit;
}

void FiberCpu::check_canary(costar_thread thread) {
  if (thread->limit == 0 || thread->overran || overrun_) return;
  const char* canary = thread->top() - thread->limit;
  if (canary_intact(canary - kCanary)) return;
  thread->overran = true;
  overrun_ = stack_of(*thread);
}

void FiberCpu::thread_stack(costar_thread thread, void** base, size_t* size) {
  const size_t guard = ctx::stack_traits::page_size();  // the lowest page is the guard
  *base = static_cast<char*>(thread->stack.sp) - thread->stack.size + guard;
  *size = thread->stack.size - guard;
}

// First code to run on a new thread's stack.
void FiberCpu::thread_main(ctx::detail::transfer_t from_run) {
  auto* self = static_cast<costar_thread>(from_run.data);
  FiberCpu& cpu = *self->cpu;
  finish_switch(nullptr, &cpu.host_stack_, &cpu.host_stack_size_);
  self->started = true;
  cpu.trampoline_ = from_run.fctx;
  errno = 0;
  self->entry(self->arg);
  cpu.request_ = {Request::Exit};  // RTOS threads never return; the boot thread may.
  self->finished = true;
  start_switch(nullptr, cpu.host_stack_, cpu.host_stack_size_);
  ctx::detail::jump_fcontext(cpu.trampoline_, nullptr);
  std::abort();  // run() never resumes a finished thread.
}

// Hand control from the running thread back to run(); returns when run()
// resumes this thread.  errno belongs to the host thread, so each RTOS
// thread keeps its own across switches, as it would with real TLS.
void FiberCpu::yield(Request::Kind kind, costar_thread next, Time cost) {
  const int saved_errno = errno;
  costar_thread self = running_;
  request_.kind = kind;
  request_.next = next;
  request_.cost = cost;
  start_switch(&self->fake_stack, host_stack_, host_stack_size_);
  const ctx::detail::transfer_t back = ctx::detail::jump_fcontext(trampoline_, nullptr);
  const void* from_stack = nullptr;
  size_t from_size = 0;
  finish_switch(self->fake_stack, &from_stack, &from_size);
  if (back.data == &kRetire) {
    self->finished = true;
    retired(back.fctx);
  }
  trampoline_ = back.fctx;
  host_stack_ = from_stack;
  host_stack_size_ = from_size;
  errno = saved_errno;
}

// A retiring thread, never to run again: free its fake stack and go back to
// retire().  yield()'s locals may live in that fake stack, so this frame of
// its own reads none of them.
void FiberCpu::retired(ctx::detail::fcontext_t to) {
  retirer_ = to;
  start_switch(nullptr, retirer_stack_, retirer_stack_size_);
  ctx::detail::jump_fcontext(retirer_, nullptr);
  std::abort();
}

// From the host thread (power off, destruction) or from the running thread
// (freeing another): switch into `thread` once, and it switches straight
// back as if finished.
void FiberCpu::retire([[maybe_unused]] costar_thread thread) {
#ifdef COSTAR_ASAN
  if (!thread->started || thread->finished) return;
  if (in_run_) {
    retirer_stack_ = running_->bottom();
    retirer_stack_size_ = running_->stack.size;
  } else {  // whichever host thread this is
    const std::span<const char> stack = os::thread_stack();
    retirer_stack_ = stack.data();
    retirer_stack_size_ = stack.size();
  }
  void* fake_stack = nullptr;
  start_switch(&fake_stack, thread->bottom(), thread->stack.size);
  ctx::detail::jump_fcontext(thread->context, &kRetire);
  finish_switch(fake_stack, nullptr, nullptr);
#endif
}

void FiberCpu::retire_all() {
  for (const auto& thread : threads_) retire(thread.get());
}

// An interrupt point: run the ISR for every pending IRQ, then let the port
// switch threads if any ISR asked for it.
void FiberCpu::deliver_interrupts() {
  if (pending_irqs_.empty() || !interruptible()) return;

  in_isr_ = true;
  irqs_enabled_ = false;
  bool switch_needed = false;
  while (!pending_irqs_.empty()) switch_needed |= isr_(pending_irqs_.take_lowest()) != 0;
  irqs_enabled_ = true;
  in_isr_ = false;

  if (switch_needed) switch_context_();
}

}  // namespace costar
