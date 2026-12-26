// Exceptions on an Armv6-M processor: what there is of exceptions.c.
#include "start.h"

#define NAKED __attribute__((naked, used))
enum { kFirstLine = 24 };

extern uint32_t stack_top[];
volatile uint32_t resume;
static volatile uint32_t irq_action[4];
uint32_t process_stack[64] __attribute__((aligned(8)));
__attribute__((used)) static uint32_t words[4] = {0x03020100, 0x07060504, 0x0B0A0908, 0x0F0E0D0C};

// ICSR without RETTOBASE, which Armv6-M hasn't got, but QEMU has.
static uint32_t icsr(void) { return ICSR & ~0x800u; }

struct frame {
  uint32_t r0, r1, r2, r3, r12, lr, pc, xpsr;
};

#define ENTRY(name, body)                                                                                \
  NAKED void name(void) {                                                                                \
    __asm__ volatile(                                                                                    \
        "mov r0, sp\n mov r1, lr\n lsrs r2, r1, #3\n bcc 1f\n mrs r0, psp\n 1: push {r4, lr}\n bl " #body    \
        "\n pop {r4, pc}");                                                                              \
  }

__attribute__((used)) void fault_body(struct frame* frame, uint32_t exc_return) {
  text("  fault");
  field("ipsr", READ(ipsr)), field("ret", exc_return), field("pc", frame->pc), field("xpsr", frame->xpsr);
  end();
  frame->pc = resume & ~1u;
  frame->xpsr = (frame->xpsr & ~0x0600FC00u) | 1u << 24;
}
ENTRY(fault, fault_body)

__attribute__((used)) void svc_body(struct frame* frame, uint32_t exc_return) {
  text("  svc");
  field("ret", exc_return), field("r0", frame->r0), field("xpsr", frame->xpsr), field("icsr", icsr());
  field("control", READ(control));
  end();
  if (frame->r0 == 2) {
    ICSR = 1u << 28;
    SYNC();
    text("  svc done\n");
  }
  frame->r0 = 0x100;
}
ENTRY(svc, svc_body)

__attribute__((used)) void pendsv_body(struct frame* frame, uint32_t exc_return) {
  (void)frame;
  text("  pendsv");
  field("ret", exc_return), field("icsr", icsr());
  end();
}
ENTRY(pendsv, pendsv_body)

static void pend(unsigned n) {
  ISPR(0) = 1u << (kFirstLine + n);
  SYNC();
}
static void set_priority(unsigned n, uint32_t priority) {
  const unsigned shift = 8 * (n % 4);
  volatile uint32_t* word = &REG(0xE000E400 + kFirstLine + n / 4 * 4);
  *word = (*word & ~(0xFFu << shift)) | priority << shift;
}

__attribute__((used)) void irq_body(struct frame* frame, uint32_t exc_return) {
  const unsigned n = READ(ipsr) - 16 - kFirstLine;
  (void)frame;
  text("  irq");
  field("n", n), field("ret", exc_return), field("icsr", icsr()), field("pending", ISPR(0));
  end();
  const uint32_t action = irq_action[n];
  irq_action[n] = 0;
  for (unsigned other = 0; other < 4; ++other)
    if (action >> other & 1) pend(other);
  text("  irq done");
  field("n", n);
  end();
}
ENTRY(irq, irq_body)

static __attribute__((noinline)) void priorities(void) {
  text("priorities\n");
  SHPR2 = 0xFFFFFFFF;
  SHPR3 = 0xFFFFFFFF;
  set_priority(0, 0xFF);
  field("shpr2", SHPR2), field("shpr3", SHPR3 & ~0xFFu), field("ipr", REG(0xE000E400 + kFirstLine));
  field("aircr", AIRCR), field("ccr", CCR), field("cpuid", REG(0xE000ED00) >> 4 & 0xFFF);
  end();
  SHPR2 = 0;
  SHPR3 = 0x00C00000;
  ISER(0) = 0xFu << kFirstLine;
  for (unsigned n = 0; n < 4; ++n) set_priority(n, 0x80);
  __asm__ volatile("cpsid i");
  pend(3), pend(1), pend(2);
  ICSR = 1u << 28;
  SYNC();
  field("icsr", icsr()), field("primask", READ(primask));
  end();
  __asm__ volatile("cpsie i\n isb");
  text("preemption\n");
  set_priority(0, 0xC0), set_priority(2, 0x40), set_priority(3, 0x40);
  irq_action[2] = 1 << 3;
  irq_action[1] = 1 << 2 | 1 << 0;
  pend(1);
  text("cleared and disabled\n");
  __asm__ volatile("cpsid i");
  pend(0);
  ICPR(0) = 1u << kFirstLine;
  ICER(0) = 2u << kFirstLine;
  pend(1);
  __asm__ volatile("cpsie i\n isb");
  field("ispr", ISPR(0)), field("iser", ISER(0));
  end();
}

static __attribute__((noinline)) void calls(void) {
  text("svc\n");
  register uint32_t r0 __asm__("r0") = 1;
  __asm__ volatile("svc #0" : "+r"(r0));
  field("returned", r0);
  end();
  __asm__ volatile("movs r0, #2\n svc #0" ::: "r0", "cc");
  __asm__ volatile("movs r0, #0\n sub sp, #4\n svc #0\n add sp, #4" ::: "r0", "cc");
  text("the process stack\n");
  CALL_ON_STACK(process_stack + 60);
}

static __attribute__((noinline)) void faults(void) {
  text("faults\n");
  ATTEMPT("udf #1");
  ATTEMPT("ldr r0, =words + 1\n ldr r1, [r0]");
  ATTEMPT("ldr r0, =words + 2\n str r1, [r0]");
  ATTEMPT("ldr r0, =words + 1\n ldrh r1, [r0]");
  ATTEMPT("ldr r0, =words + 1\n ldm r0!, {r1}");
  ATTEMPT("ldr r0, =0x60000000\n ldr r1, [r0]");
  ATTEMPT("ldr r0, =0x60000000\n strb r1, [r0]");
  ATTEMPT("ldr r0, =1f\n bx r0");
  ATTEMPT("ldr r0, =0x60000001\n bx r0");
  ATTEMPT("cpsid i\n svc #0");
  __asm__ volatile("cpsie i");
}

void main_program(void) {
  priorities();
  calls();
  faults();
  __asm__ volatile("sev\n wfe");
  text("done\n");
  finish();
}

NAKED void reset(void) {
  __asm__("ldr r0, =data_start\n ldr r1, =data_end\n ldr r2, =data_load\n"
          "1: cmp r0, r1\n beq 2f\n ldmia r2!, {r3}\n stmia r0!, {r3}\n b 1b\n"
          "2: ldr r1, =bss_end\n movs r3, #0\n"
          "3: cmp r0, r1\n beq 4f\n stmia r0!, {r3}\n b 3b\n"
          "4: bl main_program");
}

__attribute__((section(".vectors"), used)) const void* const vectors[48] = {
    stack_top, reset, fault, fault, 0, 0, 0, 0, 0, 0, 0, svc, 0, 0, pendsv, fault, [16 ... 47] = irq,
};
