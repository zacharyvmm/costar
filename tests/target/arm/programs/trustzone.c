// The Security Extension, stack limits and the Armv8-M MPU on a Cortex-M33,
// on Arm's AN505 image (or a costar board with the same memory map): what is
// at 0x1xxxxxxx and 0x3xxxxxxx is also at 0x0xxxxxxx and 0x2xxxxxxx for
// Non-secure code.  It prints what happens; the expected output is QEMU's.
#include "start.h"

#pragma GCC diagnostic ignored "-Wunused-parameter"

#define NAKED __attribute__((naked, used))
#define NS_CODE __attribute__((naked, used, section(".ns_text")))
#define NS_DATA __attribute__((used, section(".ns_bss")))
#define GATEWAY __attribute__((naked, used, section(".gateway")))

#define SAU_CTRL REG(0xE000EDD0)
#define SAU_RNR REG(0xE000EDD8)
#define SAU_RBAR REG(0xE000EDDC)
#define SAU_RLAR REG(0xE000EDE0)
#define SFSR REG(0xE000EDE4)
#define MPU_RLAR REG(0xE000EDA0)
#define MPU_MAIR0 REG(0xE000EDC0)
#define ITNS(n) REG(0xE000E380 + 4 * (n))
#define NONSECURE(address) REG((address) + 0x20000)

extern uint32_t stack_top[];
volatile uint32_t resume;
uint32_t process_stack[128] __attribute__((aligned(8)));
uint32_t ram_vectors[64] __attribute__((aligned(512)));
extern const void* const vectors[];

struct frame {
  uint32_t r0, r1, r2, r3, r12, lr, pc, xpsr;
};

enum { kNsLine = 24, kSecureLine = 25 };

// What Non-secure code did, for Secure code to print.
NS_DATA volatile uint32_t ns_log[32];
NS_DATA uint32_t ns_stack[256];
NS_DATA uint32_t ns_process_stack[64];
extern const void* const ns_vectors[];

#define ENTRY(name, body)                                                                                \
  NAKED void name(void) {                                                                                \
    __asm__ volatile(                                                                                    \
        "mov r1, lr\n mov r2, r4\n mov r3, r11\n push {r4, lr}\n bl " #body "\n pop {r4, pc}");               \
  }

static struct frame* frame_of(uint32_t exc_return) {
  const int secure = exc_return >> 6 & 1, process = exc_return >> 2 & 1;
  if (secure) return (struct frame*)(process ? READ(psp) : 0);
  return (struct frame*)(process && (exc_return & 8) ? READ(psp_ns) : READ(msp_ns));
}

__attribute__((used)) void fault_body(uint32_t msp, uint32_t exc_return) {
  (void)msp;
  const uint32_t cfsr = CFSR, sfsr = SFSR, ns_cfsr = NONSECURE(0xE000ED28);
  text("  fault");
  field("ipsr", READ(ipsr)), field("ret", exc_return), field("cfsr", cfsr), field("sfsr", sfsr & ~0x40u);  // QEMU doesn't set SFARVALID
  field("ns", ns_cfsr);
  if (cfsr & 0x80) field("mmfar", MMFAR);
  field("hfsr", HFSR);
  CFSR = cfsr, SFSR = sfsr, HFSR = HFSR, NONSECURE(0xE000ED28) = ns_cfsr;
  struct frame* frame = frame_of(exc_return);
  if (frame == 0) frame = (struct frame*)(__builtin_frame_address(0));
  end();
}
// Secure faults in Thread mode, with a frame on the main or the process stack.
__attribute__((used)) uint32_t secure_fault_body(struct frame* frame, uint32_t exc_return) {
  fault_body(0, exc_return);
  if ((exc_return & 0x40) == 0) frame = frame_of(exc_return);
  field("pc", frame->pc), field("xpsr", frame->xpsr);
  end();
  // Non-secure code goes on by returning to its Secure caller.
  extern void ns_return(void);
  frame->pc = (exc_return & 0x40 ? resume : (uint32_t)ns_return) & ~1u;
  frame->xpsr = (frame->xpsr & ~0x0600FC00u) | 1u << 24;
  return exc_return;
}
NAKED void fault(void) {
  __asm__(
      "mov r0, sp\n tst lr, #4\n it ne\n mrsne r0, psp\n mov r1, lr\n push {r4, lr}\n bl secure_fault_body\n"
      "pop {r4, lr}\n bx r0");
}

// The stack is over its limit: nothing was stored.
__attribute__((used)) void overflow_body(uint32_t exc_return) {
  text("  stack overflow");
  field("ipsr", READ(ipsr)), field("ret", exc_return), field("cfsr", CFSR), field("psp", READ(psp) - READ(psplim));
  end();
  CFSR = CFSR;
  WRITE(psplim, 0);
  struct frame* good = (struct frame*)(process_stack + 64);
  good->pc = resume & ~1u;
  good->xpsr = 1u << 24;
  WRITE(psp, good);
}
NAKED void overflow(void) { __asm__("mov r0, lr\n push {r4, lr}\n bl overflow_body\n pop {r4, pc}"); }

__attribute__((used)) void svc_body(uint32_t a, uint32_t exc_return) {
  (void)a;
  text("  svc");
  field("ret", exc_return), field("control", READ(control)), field("icsr", ICSR);
  end();
}
ENTRY(svc, svc_body)

__attribute__((used)) void irq_body(uint32_t a, uint32_t exc_return) {
  (void)a;
  text("  secure irq");
  field("ret", exc_return), field("icsr", ICSR), field("ns msp", READ(msp_ns) - (uint32_t)ns_stack);
  field("active", IABR(0));
  end();
}
ENTRY(irq, irq_body)

// ── Non-secure ──────────────────────────────────────────────────────────

NS_CODE void ns_return(void) { __asm__("bx lr"); }
// add(a, b): returns a + b, and notes the state it ran in.
NS_CODE uint32_t ns_add(uint32_t a, uint32_t b) {
  __asm__(
      "ldr r2, =ns_log\n mrs r3, control\n str r3, [r2]\n str lr, [r2, #4]\n mrs r3, xpsr\n str r3, [r2, #8]\n"
      "mrs r3, msp\n str r3, [r2, #12]\n add r0, r1\n bx lr\n .ltorg");
}
// Calls the gateway.
NS_CODE uint32_t ns_calls_back(uint32_t a) {
  __asm__(
      "push {r4, lr}\n adds r0, #1\n ldr r3, =gateway_double + 1\n blx r3\n ldr r2, =ns_log\n mrs r3, control\n"
      "str r3, [r2]\n adds r0, #1\n pop {r4, pc}\n .ltorg");
}
NS_CODE void ns_reads_secure(void) { __asm__("ldr r0, =process_stack\n ldr r0, [r0]\n bx lr\n .ltorg"); }
NS_CODE void ns_writes_secure(void) { __asm__("ldr r0, =process_stack\n str r0, [r0, #4]\n bx lr\n .ltorg"); }
NS_CODE void ns_enters_wrongly(void) { __asm__("ldr r0, =secure_function + 1\n bx r0\n .ltorg"); }
NS_CODE void ns_enters_after_sg(void) { __asm__("ldr r0, =gateway_double + 5\n bx r0\n .ltorg"); }
NS_CODE void ns_calls_svc(void) {
  __asm__("push {r4, lr}\n movs r0, #5\n svc #0\n ldr r2, =ns_log\n str r0, [r2, #20]\n pop {r4, pc}\n .ltorg");
}
NS_CODE void ns_pends(void) {
  // Both lines: the Secure one can't be seen from here.
  __asm__(
      "ldr r1, =0xe000e200\n movs r0, #3\n lsls r0, #24\n str r0, [r1]\n dsb\n isb\n ldr r0, [r1]\n"
      "ldr r2, =ns_log\n str r0, [r2, #24]\n bx lr\n .ltorg");
}
// Sees the registers of what it interrupted: 0 if that was Secure.
NS_CODE void ns_irq(void) {
  __asm__(
      "ldr r2, =ns_log\n str lr, [r2, #32]\n str r0, [r2, #36]\n str r4, [r2, #40]\n str r11, [r2, #44]\n"
      "mrs r3, xpsr\n str r3, [r2, #48]\n mrs r3, basepri\n str r3, [r2, #52]\n vmov r3, s0\n str r3, [r2, #56]\n"
      "vmov r3, s31\n str r3, [r2, #60]\n vmrs r3, fpscr\n str r3, [r2, #64]\n bx lr\n .ltorg");
}
NS_CODE void ns_svc(void) {
  __asm__("ldr r2, =ns_log\n str lr, [r2, #16]\n mrs r0, msp\n movs r1, #77\n str r1, [r0]\n bx lr\n .ltorg");
}
NS_CODE void ns_fault(void) { __asm__("ldr r2, =ns_log\n str lr, [r2, #28]\n 1: b 1b\n .ltorg"); }

__attribute__((section(".ns_vectors"), used)) const void* const ns_vectors[48] = {
    ns_stack + 256, ns_fault, ns_fault, ns_fault, ns_fault, ns_fault, ns_fault, ns_fault, 0, 0, 0, ns_svc,
    [12 ... 47] = ns_irq,
};

// ── Secure functions that Non-secure code may call, or not ──────────────

GATEWAY void gateway_double(void) { __asm__("sg\n b.w double_entry"); }
NAKED void double_entry(void) {
  __asm__("adds r0, r0, r0\n movs r1, #0\n movs r2, #0\n movs r3, #0\n mov r12, r1\n bxns lr");
}
NAKED void secure_function(void) { __asm__("bx lr"); }

// Calls a Non-secure function as a compiler would: everything secret cleared.
#define CALL_NS(function, a, b)                                                                          \
  ({                                                                                                     \
    register uint32_t r0 __asm__("r0") = (a);                                                             \
    register uint32_t r1 __asm__("r1") = (b);                                                             \
    register uint32_t r2 __asm__("r2") = (uint32_t)(function) & ~1u;                                      \
    __asm__ volatile("ldr r3, =1f + 1\n ldr r12, =resume\n str r3, [r12]\n push {r4-r11}\n"              \
                     "movs r4, #4\n mov r11, #11\n blxns r2\n 1: pop {r4-r11}"                           \
                     : "+r"(r0), "+r"(r1), "+r"(r2)::"r3", "r12", "lr", "cc", "memory");              \
    r0;                                                                                                  \
  })

static void log_words(const char* name, unsigned from, unsigned to) {
  text(name);
  for (unsigned n = from; n < to; ++n) {
    put(' ');
    hex(ns_log[n]);
    ns_log[n] = 0;
  }
  end();
}

static void sau_region(unsigned number, uint32_t first, uint32_t last, unsigned callable) {
  SAU_RNR = number;
  SAU_RBAR = first;
  SAU_RLAR = (last & ~31u) | callable << 1 | 1;
}

static void setup(void) {
  // The board's own gates: a kilobyte of its SRAMs is either Secure or not.
  static const struct {
    uint32_t base, first, last;
  } gates[] = {{0x58007000, 64, 95}, {0x58009000, 0, 63}};
  for (unsigned n = 0; n < 2; ++n) {
    REG(gates[n].base) = 0x100;  // the index advances by itself
    REG(gates[n].base + 0x18) = gates[n].first;
    for (uint32_t block = gates[n].first; block <= gates[n].last; ++block) REG(gates[n].base + 0x1C) = 0xFFFFFFFF;
  }
  // The code alias may hold gateways.
  REG(0x50080014) = 3;
  SYNC();
  sau_region(0, 0x00200000, 0x002FFFFF, 0);
  sau_region(1, 0x28200000, 0x282FFFFF, 0);
  extern uint32_t gateway_start[], gateway_end[];
  sau_region(2, (uint32_t)gateway_start, (uint32_t)gateway_end - 1, 1);
  SAU_CTRL = 1;
  SYNC();
  NONSECURE(0xE000ED08) = (uint32_t)ns_vectors;
  WRITE(msp_ns, ns_stack + 256);
  WRITE(psp_ns, ns_process_stack + 64);
  WRITE(control_ns, READ(control_ns) & 4);  // keeps FPCA, which QEMU doesn't write
  REG(0xE000ED8C) = 0xC00;                 // NSACR: Non-secure code may use the FPU
  NONSECURE(0xE000ED88) = 15u << 20;
  SHCSR = 15u << 16;
  SYNC();
}

static uint32_t tt(uint32_t address, int which) {
  uint32_t result;
  if (which == 0) __asm__("tt %0, %1" : "=r"(result) : "r"(address));
  if (which == 1) __asm__("ttt %0, %1" : "=r"(result) : "r"(address));
  if (which == 2) __asm__("tta %0, %1" : "=r"(result) : "r"(address));
  if (which == 3) __asm__("ttat %0, %1" : "=r"(result) : "r"(address));
  return result;
}

static void attributes(void) {
  text("attributes\n");
  extern uint32_t gateway_start[];
  const uint32_t addresses[] = {0x10000000, 0x00000000, 0x00200000, 0x28200000, 0x28000000, (uint32_t)gateway_start,
                                0x40000000, 0x38000000};
  for (unsigned n = 0; n < 8; ++n) {
    for (int which = 0; which < 4; ++which) put(' '), hex(tt(addresses[n], which));
    end();
  }
}

static void calls(void) {
  text("calls\n");
  field("sum", CALL_NS(ns_add, 40, 2));
  end();
  log_words(" control lr xpsr msp", 0, 4);
  field("called back", CALL_NS(ns_calls_back, 5, 0));
  end();
  log_words(" control", 0, 1);
  CALL_NS(ns_calls_svc, 0, 0);
  log_words(" svc", 4, 6);
}

static void violations(void) {
  text("violations\n");
  CALL_NS(ns_reads_secure, 0, 0);
  CALL_NS(ns_writes_secure, 0, 0);
  CALL_NS(ns_enters_wrongly, 0, 0);
  CALL_NS(ns_enters_after_sg, 0, 0);
  text(" secure to non-secure without bxns\n");
  ATTEMPT("ldr r0, =ns_add + 1\n bx r0");
  ATTEMPT("ldr r0, =ns_log\n movs r1, #0\n str r1, [r0]");
  text(" bad returns\n");
  ATTEMPT("ldr r0, =0xfeffffff\n bx r0");
}

static void interrupts(void) {
  text("interrupts\n");
  extern const uint32_t integrity[];
  (void)integrity;
  ISER(0) = 3u << kNsLine;
  ITNS(0) = 1u << kNsLine;
  IPR(kNsLine) = 0x40, IPR(kSecureLine) = 0x80;
  // From Secure code: its registers are hidden from the handler.
  __asm__ volatile(
      "push {r4-r11}\n movs r4, #44\n mov r11, #55\n movs r0, #66\n vmov s0, r0\n vmov s31, r0\n ldr r1, =0xe000e200\n"
      "movs r2, #1\n lsls r2, #24\n str r2, [r1]\n dsb\n isb\n ldr r1, =saved\n str r4, [r1]\n str r11, [r1, #4]\n"
      "vmov r2, s0\n str r2, [r1, #8]\n vmov r2, s31\n str r2, [r1, #12]\n pop {r4-r11}" ::: "r0", "r1", "r2", "r3",
      "r12", "lr", "cc", "memory", "s0", "s31");
  static __attribute__((used)) volatile uint32_t saved[4] __asm__("saved");
  field("r4", saved[0]), field("r11", saved[1]), field("s0", saved[2]), field("s31", saved[3]);
  end();
  log_words(" ret r0 r4 r11 xpsr basepri s0 s31 fpscr", 8, 17);
  // The same with floating-point registers treated as Secure.
  FPCCR |= 1u << 26;
  __asm__ volatile(
      "push {r4-r11}\n movs r0, #66\n vmov s0, r0\n vmov s31, r0\n ldr r1, =0xe000e200\n movs r2, #1\n lsls r2, #24\n"
      "str r2, [r1]\n dsb\n isb\n ldr r1, =saved\n vmov r2, s0\n str r2, [r1, #8]\n vmov r2, s31\n str r2, [r1, #12]\n"
      "pop {r4-r11}" ::: "r0", "r1", "r2", "r3", "r12", "lr", "cc", "memory", "s0", "s31");
  field("s0", saved[2]), field("s31", saved[3]);
  end();
  log_words(" ret r0 r4 r11 xpsr basepri s0 s31 fpscr", 8, 17);
  FPCCR &= ~(1u << 26);
  text(" from non-secure code\n");
  CALL_NS(ns_pends, 0, 0);
  log_words(" pending", 6, 7);
  log_words(" ret r0 r4 r11", 8, 12);
  log_words(" ", 12, 17);
  ISPR(0) = 1u << kSecureLine;
  SYNC();
  text(" non-secure priorities are lower\n");
  AIRCR = 0x05FA0000 | 1 << 14;
  WRITE(basepri, 0x90);
  ISPR(0) = 1u << kNsLine;  // 0x40 counts as 0xA0
  SYNC();
  field("icsr", ICSR);
  end();
  log_words(" ret", 8, 9);
  WRITE(basepri, 0);
  log_words(" ret", 8, 9);
  AIRCR = 0x05FA0000;
  text(" masks are banked\n");
  WRITE(primask_ns, 1);
  ISPR(0) = 1u << kNsLine;
  SYNC();
  field("primask", READ(primask)), field("primask_ns", READ(primask_ns));
  end();
  log_words(" ret", 8, 9);
  WRITE(primask_ns, 0);
  log_words(" ret", 8, 9);
}

static void stack_limits(void) {
  text("stack limits\n");
  WRITE(psplim, process_stack);
  field("psplim", READ(psplim) - (uint32_t)process_stack), field("msplim", READ(msplim));
  end();
  // By an instruction,
  __asm__ volatile(
      "ldr r0, =1f + 1\n ldr r1, =resume\n str r0, [r1]\n ldr r0, =process_stack + 256\n msr psp, r0\n movs r0, #2\n"
      "msr control, r0\n isb\n sub sp, #300\n 1: movs r0, #0\n msr control, r0\n isb" ::: "r0", "r1", "r2", "r3", "r12",
      "lr", "cc", "memory");
  __asm__ volatile(
      "ldr r0, =1f + 1\n ldr r1, =resume\n str r0, [r1]\n ldr r0, =process_stack + 40\n msr psp, r0\n movs r0, #2\n"
      "msr control, r0\n isb\n push {r0-r11}\n 1: movs r0, #0\n msr control, r0\n isb" ::: "r0", "r1", "r2", "r3",
      "r12", "lr", "cc", "memory");
  // and by an exception.
  ram_vectors[6] = (uint32_t)overflow;
  WRITE(psplim, process_stack);
  CALL_ON_STACK(process_stack + 4);
  ram_vectors[6] = (uint32_t)fault;
  WRITE(psplim, 0);
}

static uint32_t guarded[64] __attribute__((aligned(256)));

static void region(unsigned number, uint32_t base, uint32_t limit, unsigned permission, unsigned never) {
  MPU_RNR = number;
  MPU_RBAR = base | permission << 1 | never;
  MPU_RLAR = (limit & ~31u) | 1;
}

static void memory_protection(void) {
  text("memory protection\n");
  MPU_MAIR0 = 0xFF;
  for (unsigned permission = 0; permission < 4; ++permission) {
    MPU_CTRL = 0;
    guarded[0] = 0x47704770;
    region(0, (uint32_t)guarded, (uint32_t)guarded + 127, permission, permission & 1);
    MPU_CTRL = 5;
    SYNC();
    field("permission", permission);
    field("tt", tt((uint32_t)guarded, 0)), field("ttt", tt((uint32_t)guarded, 1));
    end();
    ATTEMPT("ldr r0, =guarded\n ldr r1, [r0, #4]");
    ATTEMPT("ldr r0, =guarded\n str r1, [r0, #8]");
    ATTEMPT("ldr r0, =guarded\n ldrt r1, [r0, #12]");
    ATTEMPT("ldr r0, =guarded\n strt r1, [r0, #16]");
    ATTEMPT("ldr r0, =guarded + 1\n blx r0");
    ATTEMPT("ldr r0, =guarded\n ldr r1, [r0, #126]");
  }
  text(" overlap\n");
  region(1, (uint32_t)guarded + 64, (uint32_t)guarded + 191, 1, 0);
  SYNC();
  ATTEMPT("ldr r0, =guarded\n ldr r1, [r0, #60]");
  ATTEMPT("ldr r0, =guarded\n ldr r1, [r0, #64]");
  ATTEMPT("ldr r0, =guarded\n ldr r1, [r0, #128]");
  field("tt", tt((uint32_t)guarded + 64, 0));
  end();
  MPU_CTRL = 0;
  SYNC();
}

void main_program(void) {
  for (unsigned n = 0; n < 64; ++n) ram_vectors[n] = (uint32_t)vectors[n];
  VTOR = (uint32_t)ram_vectors;
  setup();
  attributes();
  calls();
  violations();
  interrupts();
  stack_limits();
  memory_protection();
  text("done\n");
  finish();
}

NAKED void reset(void) {
  __asm__("ldr r0, =data_start\n ldr r1, =data_end\n ldr r2, =data_load\n"
          "1: cmp r0, r1\n beq 2f\n ldmia r2!, {r3}\n stmia r0!, {r3}\n b 1b\n"
          "2: ldr r1, =bss_end\n movs r3, #0\n"
          "3: cmp r0, r1\n beq 4f\n stmia r0!, {r3}\n b 3b\n"
          "4:\n ldr r0, =0xe000ed88\n movs r1, #0xf00000\n str r1, [r0]\n dsb\n isb\n bl main_program");
}

__attribute__((section(".vectors"), used)) const void* const vectors[64] = {
    stack_top, reset, fault, fault, fault, fault, fault, fault, 0, 0, 0, svc, fault, 0, fault, fault, [16 ... 63] = irq,
};
