// Exceptions, priorities, faults and protection, as a program sees them.  It
// prints what happens; the expected output is what QEMU printed (build.sh).
#include "start.h"

extern uint32_t stack_top[];
volatile uint32_t resume;
static volatile uint32_t svc_action, irq_action[8];
enum { kFirstLine = 24 };  // not connected to anything on the boards used

#define CALL(number) __asm__ volatile("movs r0, #0\n svc #" #number ::: "r0", "cc")
#define NAKED __attribute__((naked, used))

struct frame {
  uint32_t r0, r1, r2, r3, r12, lr, pc, xpsr;
};

static void mask(void) { __asm__ volatile("cpsid i" ::: "memory"); }
static void unmask(void) { __asm__ volatile("cpsie i; isb" ::: "memory"); }
static void pend(unsigned n) {
  ISPR(0) = 1u << (kFirstLine + n);
  SYNC();
}
static void set_priority(unsigned n, uint8_t priority) { IPR(kFirstLine + n) = priority; }

#define ENTRY(name, body)                                                                                \
  NAKED void name(void) {                                                                                \
    __asm__ volatile(                                                                                    \
        "mov r0, sp\n tst lr, #4\n it ne\n mrsne r0, psp\n mov r1, lr\n push {r4, lr}\n bl " #body           \
        "\n pop {r4, pc}");                                                                              \
  }

// Returns what to return with.
__attribute__((used)) uint32_t fault_body(struct frame* frame, uint32_t exc_return) {
  const uint32_t cfsr = CFSR, hfsr = HFSR;
  text("  fault");
  field("ipsr", READ(ipsr));
  field("ret", exc_return);
  field("cfsr", cfsr);
  field("hfsr", hfsr);
  if (cfsr & 0x80) field("mmfar", MMFAR);
  if (cfsr & 0x8000) field("bfar", BFAR);
  field("shcsr", SHCSR);
  if (!(cfsr & 0x3030)) {
    field("pc", frame->pc);
    field("xpsr", frame->xpsr);
    frame->pc = resume & ~1u;
    frame->xpsr = (frame->xpsr & ~0x0600FC00u) | 1u << 24;
  }
  end();
  CFSR = cfsr;
  HFSR = hfsr;
  const uint32_t bad_return = 1 << 18, last_active = 1 << 11;
  if ((cfsr & bad_return) == 0) return exc_return;
  return ICSR & last_active ? 0xFFFFFFF9 : 0xFFFFFFF1;
}
NAKED void fault(void) {
  __asm__(
      "mov r0, sp\n tst lr, #4\n it ne\n mrsne r0, psp\n mov r1, lr\n push {r4, lr}\n bl fault_body\n"
      "pop {r4, lr}\n bx r0");
}

// A frame couldn't be written: go on with a good stack.
extern uint32_t process_stack[];
__attribute__((used)) void stacking_fault_body(struct frame* frame, uint32_t exc_return) {
  (void)frame;
  text("  stacking fault");
  field("ipsr", READ(ipsr));
  field("ret", exc_return);
  field("cfsr", CFSR);
  field("hfsr", HFSR);
  field("psp", READ(psp));
  end();
  CFSR = CFSR;
  HFSR = HFSR;
  struct frame* good = (struct frame*)(process_stack + 64);
  good->pc = resume & ~1u;
  good->xpsr = 1u << 24;
  WRITE(psp, good);
}

__attribute__((used)) void svc_body(struct frame* frame, uint32_t exc_return) {
  if ((uint32_t)frame >> 28 == 7) {  // there was no memory for it
    text("  svc without a frame");
    field("ret", exc_return), field("icsr", ICSR), field("shcsr", SHCSR);
    end();
    return;
  }
  const uint8_t number = ((const uint8_t*)frame->pc)[-2];
  text("  svc");
  field("number", number);
  field("ret", exc_return);
  field("r0", frame->r0);
  field("xpsr", frame->xpsr);
  field("icsr", ICSR);
  field("shcsr", SHCSR);
  field("control", READ(control));
  end();
  switch (number) {
    case 1:  // privileged again
      WRITE(control, READ(control) & ~1u);
      break;
    case 2:  // a tail-chained PendSV
      ICSR = 1u << 28;
      SYNC();
      text("  svc done\n");
      break;
    case 3:  // SVC from a handler of the same priority
      ATTEMPT("svc #9");
      break;
  }
  frame->r0 = number + 0x100;
}
ENTRY(svc, svc_body)

__attribute__((used)) void pendsv_body(struct frame* frame, uint32_t exc_return) {
  (void)frame;
  text("  pendsv");
  field("ret", exc_return);
  field("icsr", ICSR);
  field("shcsr", SHCSR);
  end();
}
ENTRY(pendsv, pendsv_body)

__attribute__((used)) void nmi_body(struct frame* frame, uint32_t exc_return) {
  (void)frame;
  text("  nmi");
  field("ret", exc_return);
  field("icsr", ICSR);
  field("faultmask", READ(faultmask));
  end();
}
ENTRY(nmi, nmi_body)

__attribute__((used)) void irq_body(struct frame* frame, uint32_t exc_return) {
  const unsigned n = READ(ipsr) - 16 - kFirstLine;
  (void)frame;
  text("  irq");
  field("n", n);
  field("ret", exc_return);
  field("icsr", ICSR);
  field("active", IABR(0));
  field("pending", ISPR(0));
  end();
  const uint32_t action = irq_action[n];
  irq_action[n] = 0;
  for (unsigned other = 0; other < 8; ++other)
    if (action >> other & 1) pend(other);
  if (action & 0x100) {
    WRITE(basepri, 0);
    unmask();
    text("  unmasked\n");
  }
  if (action & 0x200) {
    ATTEMPT("svc #8");
  }
  text("  irq done");
  field("n", n);
  end();
}
ENTRY(irq, irq_body)

static void enable_lines(void) {
  ISER(0) = 0xFFu << kFirstLine;
  for (unsigned n = 0; n < 8; ++n) set_priority(n, 0x80);
}

static void priorities(void) {
  text("implemented priority bits\n");
  SHPR3 = 0xFFFF0000;
  SHPR2 = 0xFF000000;
  SHPR1 = 0x00FFFFFF;
  IPR(kFirstLine) = 0xFF;
  field("shpr1", SHPR1);
  field("shpr2", SHPR2);
  field("shpr3", SHPR3);
  field("ipr", IPR(kFirstLine));
  WRITE(basepri, 0xFF);
  field("basepri", READ(basepri));
  WRITE(basepri_max, 0x40);
  field("max", READ(basepri));
  WRITE(basepri_max, 0x80);
  field("max", READ(basepri));
  WRITE(basepri_max, 0);
  field("max", READ(basepri));
  WRITE(basepri, 0);
  end();
  SHPR1 = 0;
  SHPR2 = 0;
  SHPR3 = 0x00E00000;

  text("the lowest number first\n");
  enable_lines();
  mask();
  pend(3), pend(1), pend(2);
  ICSR = 1u << 28;
  SYNC();
  field("icsr", ICSR);
  end();
  unmask();

  text("the most urgent first, and preemption\n");
  set_priority(0, 0xC0), set_priority(1, 0x80), set_priority(2, 0x40), set_priority(3, 0x40);
  mask();
  pend(0), pend(1), pend(2);
  irq_action[2] = 1 << 3;  // the same priority: afterwards
  irq_action[1] = 1 << 2;  // preempts
  unmask();

  text("priority grouping\n");
  AIRCR = 0x05FA0000 | 6 << 8;  // two bits of group priority
  set_priority(0, 0x60), set_priority(1, 0x40), set_priority(2, 0x20);
  irq_action[0] = 1 << 1 | 1 << 2;  // 1 only comes before others of its group
  pend(0);
  AIRCR = 0x05FA0000;

  text("masks\n");
  enable_lines();
  WRITE(basepri, 0x80);
  pend(0);
  set_priority(1, 0x60);
  pend(1);
  text(" lower basepri\n");
  WRITE(basepri, 0xA0);
  WRITE(basepri, 0);
  WRITE(faultmask, 1);
  pend(1);
  field("faultmask", READ(faultmask));
  end();
  ICSR = 1u << 31;  // NMI
  SYNC();
  field("faultmask", READ(faultmask));
  end();
  WRITE(faultmask, 0);
  text(" primask\n");
  mask();
  pend(1);
  irq_action[1] = 0x100;
  ICPR(0) = 1u << (kFirstLine + 1);
  SYNC();
  unmask();
  text(" disabled\n");
  ICER(0) = 1u << (kFirstLine + 2);
  pend(2);
  field("icsr", ICSR);
  end();
  ISER(0) = 1u << (kFirstLine + 2);
  SYNC();
  text(" software trigger\n");
  REG(0xE000EF00) = kFirstLine + 4;
  SYNC();
  text(" raised while pending\n");
  WRITE(basepri, 0x80);
  pend(5);
  set_priority(5, 0x20);
  SYNC();
  WRITE(basepri, 0);
}

static void calls(void) {
  text("svc\n");
  register uint32_t r0 __asm__("r0") = 0x1234;
  __asm__ volatile("svc #0" : "+r"(r0));
  field("returned", r0);
  end();
  ICSR = 1u << 28;
  SYNC();
  CALL(2);
  text("svc from the same priority\n");
  CALL(3);
  text("svc from an interrupt that is more urgent\n");
  SHPR2 = 0xFF000000;
  irq_action[0] = 0x200;
  pend(0);
  SHPR2 = 0;
  text("svc masked\n");
  mask();
  ATTEMPT("svc #7");
  unmask();
  text("an unaligned stack\n");
  __asm__ volatile("movs r0, #0\n sub sp, #4\n svc #0\n add sp, #4" ::: "r0", "cc");
}

// Unprivileged code can't use semihosting on QEMU, so what it saw is printed later.
static void unprivileged(void) {
  text("unprivileged\n");
  WRITE(psp, process_stack + 100);
  WRITE(control, 3);
  const uint32_t control = READ(control), primask = READ(primask), ipsr = READ(ipsr), psp = READ(psp);
  WRITE(primask, 1);
  WRITE(basepri, 0x40);
  WRITE(msp, 0);
  __asm__ volatile("cpsid i");
  ATTEMPT("ldr r0, =0xe000ed00\n ldr r0, [r0]");
  ATTEMPT("ldr r0, =0xe000e100\n movs r1, #0\n str r1, [r0]");
  CALL(1);
  field("control", control), field("primask", primask), field("ipsr", ipsr), field("psp", psp);
  end();
  field("primask", READ(primask)), field("basepri", READ(basepri)), field("control", READ(control));
  end();
  WRITE(control, 0);
}

__attribute__((used)) static uint32_t words[8] = {0x03020100, 0x07060504, 0x0B0A0908, 0x0F0E0D0C};

static void faults(void) {
  for (int enabled = 1; enabled >= 0; --enabled) {
    text(enabled ? "faults\n" : "faults, escalated\n");
    SHCSR = enabled ? 7u << 16 : 0;
    ATTEMPT("udf #1");
    ATTEMPT("udf.w #1");
    ATTEMPT("ldr r0, =words + 1\n ldrd r2, r3, [r0]");
    ATTEMPT("ldr r0, =words + 2\n ldm r0, {r2, r3}");
    ATTEMPT("ldr r0, =words + 1\n ldr r2, [r0]");
    CCR |= 0x18;
    ATTEMPT("ldr r0, =words + 1\n ldr r2, [r0]");
    ATTEMPT("ldr r0, =words + 1\n ldrh r2, [r0]");
    ATTEMPT("movs r0, #0\n udiv r1, r1, r0");
    ATTEMPT("movs r0, #0\n sdiv r1, r1, r0");
    CCR &= ~0x18u;
    ATTEMPT("ldr r0, =1f\n bx r0");
    ATTEMPT("ldr r0, =0x7ff00000\n ldr r1, [r0, #4]");
    ATTEMPT("ldr r0, =0x7ff00000\n strb r1, [r0, #1]");
    ATTEMPT("ldr r0, =0x7ff00001\n mov lr, pc\n bx r0\n");
    ATTEMPT("ldr r0, =0xe0000001\n bx r0\n");
    ATTEMPT("ldr r0, =0x7ff00000\n ldm r0!, {r1, r2}");
    ATTEMPT("cdp p1, #0, c0, c0, c0, #0");
    ATTEMPT("cmp r0, r0\n itt eq\n moveq r1, #1\n udfeq #3");
    ATTEMPT("ldr r0, =0xf0f0\n svc #0");
  }
  SHCSR = 7u << 16;
}

static void stacking_faults(void) {
  text("stacking faults\n");
  SHCSR = 7u << 16;
  extern void stacking_fault(void);
  extern uint32_t ram_vectors[];
  for (unsigned n = 3; n < 7; ++n) ram_vectors[n] = (uint32_t)stacking_fault;
  CALL_ON_STACK(0x7ff00100);
  // Tail-chained: SVC is more urgent than the fault.
  SHPR1 = 0x00808080;
  CALL_ON_STACK(0x7ff00100);
  SHPR1 = 0;
  extern void fault(void);
  for (unsigned n = 3; n < 7; ++n) ram_vectors[n] = (uint32_t)fault;
}
ENTRY(stacking_fault, stacking_fault_body)

#ifndef V8M
static uint32_t guarded[64] __attribute__((aligned(256)));

static void region(unsigned number, uint32_t base, uint32_t attributes) {
  MPU_RNR = number;
  MPU_RBAR = base;
  MPU_RASR = attributes;
}
enum { kNoAccess = 0, kPrivileged = 1, kUserReads = 2, kFull = 3, kReadOnlyPrivileged = 5, kReadOnly = 6 };
#define ATTRIBUTES(permission, log2, more) ((permission) << 24 | ((log2) - 1) << 1 | 1 | (more))

static void memory_protection(void) {
  text("memory protection\n");
  SHCSR = 7u << 16;
  region(0, (uint32_t)guarded, ATTRIBUTES(kFull, 8, 1 << 28));
  field("rbar", MPU_RBAR - (uint32_t)guarded);
  field("rasr", MPU_RASR);
  end();
  MPU_CTRL = 5;
  SYNC();
  static const uint8_t permissions[] = {kNoAccess, kPrivileged, kUserReads, kFull, kReadOnlyPrivileged, kReadOnly};
  for (unsigned n = 0; n < sizeof permissions; ++n) {
    region(0, (uint32_t)guarded, ATTRIBUTES(permissions[n], 8, 0));
    SYNC();
    field("permission", permissions[n]);
    end();
    ATTEMPT("ldr r0, =guarded\n ldr r1, [r0, #4]");
    ATTEMPT("ldr r0, =guarded\n str r1, [r0, #8]");
    ATTEMPT("ldr r0, =guarded\n ldrt r1, [r0, #12]");
    ATTEMPT("ldr r0, =guarded\n strbt r1, [r0, #17]");
  }
  text(" never executed\n");
  region(0, (uint32_t)guarded, ATTRIBUTES(kFull, 8, 1 << 28));
  SYNC();
  guarded[0] = 0x47704770;  // BX LR
  ATTEMPT("ldr r0, =guarded + 1\n blx r0");
  region(0, (uint32_t)guarded, ATTRIBUTES(kFull, 8, 0));
  SYNC();
  ATTEMPT("ldr r0, =guarded + 1\n blx r0");
  text(" subregions and overlap\n");
  region(1, (uint32_t)guarded, ATTRIBUTES(kNoAccess, 8, 0xF0 << 8));  // only the first half
  SYNC();
  ATTEMPT("ldr r0, =guarded\n ldr r1, [r0, #124]");
  ATTEMPT("ldr r0, =guarded\n ldr r1, [r0, #128]");
  ATTEMPT("ldr r0, =guarded\n ldr r1, [r0, #126]");
  ATTEMPT("ldr r0, =guarded + 136\n ldmdb r0, {r1, r2, r3}");
  region(1, 0, 0);
  text(" stacking\n");
  region(0, (uint32_t)guarded, ATTRIBUTES(kReadOnly, 8, 0));
  extern void stacking_fault(void);
  extern uint32_t ram_vectors[];
  ram_vectors[4] = (uint32_t)stacking_fault;
  CALL_ON_STACK(guarded + 60);
  extern void fault(void);
  ram_vectors[4] = (uint32_t)fault;
  text(" no background, unprivileged\n");
  region(0, (uint32_t)guarded, ATTRIBUTES(kNoAccess, 8, 0));
  region(2, 0, ATTRIBUTES(kReadOnly, 22, 0));
  region(3, 0x20000000, ATTRIBUTES(kFull, 22, 1 << 28));
  WRITE(psp, process_stack + 100);
  WRITE(control, 3);
  ATTEMPT("ldr r0, =0x40000000\n ldr r1, [r0]");
  ATTEMPT("ldr r0, =guarded\n ldr r1, [r0]");
  CALL(1);
  WRITE(control, 0);
  MPU_CTRL = 0;
  SYNC();
}

static void bit_band(void) {
#if !defined(__ARM_ARCH_7EM__) || defined(BITBAND)
  text("bit-banding\n");
  static volatile uint32_t word;
  volatile uint32_t* alias = (volatile uint32_t*)(0x22000000 + ((uint32_t)&word - 0x20000000) * 32);
  word = 0x80000001;
  field("0", alias[0]);
  field("1", alias[1]);
  field("31", alias[31]);
  alias[4] = 0xFFFFFFFF;
  alias[0] = 0xFFFFFFFE;
  *(volatile uint8_t*)&alias[9] = 1;
  field("word", word);
  end();
#endif
}
#endif

static void events(void) {
  text("events\n");
  __asm__ volatile("sev; wfe; sev; wfe" ::: "memory");
  // An exception return sets the event register, too.
  pend(0);
  __asm__ volatile("wfe" ::: "memory");
  SCR = 0x10;  // SEVONPEND: even if it can't be taken
  mask();
  pend(1);
  __asm__ volatile("wfe" ::: "memory");
  __asm__ volatile("wfi" ::: "memory");  // pending already
  SCR = 0;
  unmask();
  text(" awake\n");
}

static void bad_returns(void) {
  text("bad exception returns\n");
  SHCSR = 7u << 16;
  extern uint32_t ram_vectors[];
  extern void bad_return(void), svc(void);
  ram_vectors[11] = (uint32_t)bad_return;
  static const uint32_t values[] = {0xFFFFFFF3, 0xFFFFFFF1, 0xFFFFFFF5};
  extern volatile uint32_t return_with;
#ifndef V8M
  for (unsigned n = 0; n < 3; ++n) {
    return_with = values[n];
    ATTEMPT("svc #0");
  }
  text(" to thread mode with an interrupt active\n");
  return_with = 0xFFFFFFF9;
  irq_action[0] = 0x200;
  pend(0);
#else
  (void)values, (void)return_with;
#endif
  ram_vectors[11] = (uint32_t)svc;
}
volatile uint32_t return_with;
NAKED void bad_return(void) { __asm__("ldr r0, =return_with\n ldr r0, [r0]\n bx r0"); }

#ifdef __ARM_FP
static volatile uint32_t fp_action;
// FPCCR without a bit that Armv7-M hasn't got, but QEMU has.
static uint32_t fpccr(void) { return FPCCR & ~0x400u; }
__attribute__((used)) void fp_body(uint32_t* frame, uint32_t exc_return) {
  text("  fp handler");
  field("ret", exc_return);
  field("fpccr", fpccr());
  field("control", READ(control));
  if (fp_action == 0) {
    field("fpcar", FPCAR - (uint32_t)frame);
    field("before", frame[8] == 0x3F800000);
    __asm__ volatile("vmov.f32 s0, #7.0\n vmov s15, s0" ::: "s0", "s15");
    uint32_t fpscr;
    __asm__ volatile("vmrs %0, fpscr" : "=r"(fpscr));
    field("s0", frame[8]);
    field("s15", frame[8 + 15]);
    field("saved", frame[8 + 16]);
    if ((FPCCR & ~4u) != 0) field("fpscr", fpscr);  // else it needn't have a defined value
    field("fpccr", fpccr());
    field("control", READ(control));
  }
  end();
}
ENTRY(fp_handler, fp_body)

static void floating_point(void) {
  extern uint32_t ram_vectors[];
  extern void fp_handler(void), irq(void);
  ram_vectors[16 + kFirstLine] = (uint32_t)fp_handler;
  FPDSCR = 0x03000000;
  static const uint32_t modes[] = {3u << 30, 2u << 30, 0};
  for (unsigned mode = 0; mode < 3; ++mode) {
    text("floating point");
    field("fpccr", modes[mode]);
    end();
    for (fp_action = 0; fp_action < 2; ++fp_action) {
      WRITE(control, 0);
      FPCCR = modes[mode];
      SYNC();
      field("control", READ(control));
      if (mode == 2) WRITE(control, 4);
      __asm__ volatile("vmsr fpscr, %0\n vmov.f32 s0, #1.0\n vmov.f32 s15, #2.0\n vmov.f32 s16, #3.0"
                       :: "r"(0x20000010) : "s0", "s15", "s16");
      field("control", READ(control));
      end();
      pend(0);
      uint32_t s0, s15, fpscr;
      __asm__ volatile("vmov %0, s0\n vmov %1, s15\n vmrs %2, fpscr" : "=r"(s0), "=r"(s15), "=r"(fpscr));
      field("s0", s0), field("s15", s15), field("fpscr", fpscr), field("control", READ(control));
      field("fpccr", fpccr());
      end();
    }
  }
  FPCCR = 3u << 30;
  WRITE(control, 0);
  text("floating point denied\n");
  SHCSR = 7u << 16;
  CPACR = 0;
  SYNC();
  ATTEMPT("vmov r0, s0");
  ATTEMPT("vldr s0, [sp]");
  CPACR = 5u << 20;
  SYNC();
  ATTEMPT("vmov r0, s0");
  WRITE(control, 0);
  // The registers can't be saved: the fault is at the first use.
  text("lazy saving denied\n");
  CPACR = 15u << 20;
  SYNC();
  ram_vectors[16 + kFirstLine] = (uint32_t)irq;
}
#endif

static void vector_table(void) {
  text("vector table\n");
  extern uint32_t ram_vectors[];
  field("vtor", VTOR);
  VTOR = (uint32_t)ram_vectors | 0x7F;
  field("masked", VTOR - (uint32_t)ram_vectors);
  VTOR = (uint32_t)ram_vectors;
  SYNC();
  end();
}

extern const void* const vectors[];
uint32_t process_stack[128] __attribute__((aligned(8)));
uint32_t ram_vectors[128] __attribute__((aligned(512)));

void main_program(void) {
  for (unsigned n = 0; n < 16 + kFirstLine + 8; ++n) ram_vectors[n] = (uint32_t)vectors[n];
  vector_table();
  priorities();
  calls();
  unprivileged();
  faults();
  stacking_faults();
#ifndef V8M
  memory_protection();
  bit_band();
#endif
  bad_returns();
  events();
#ifdef __ARM_FP
  floating_point();
#endif
  text("done\n");
  finish();
}

NAKED void reset(void) {
  __asm__("ldr r0, =data_start\n ldr r1, =data_end\n ldr r2, =data_load\n"
          "1: cmp r0, r1\n beq 2f\n ldmia r2!, {r3}\n stmia r0!, {r3}\n b 1b\n"
          "2: ldr r1, =bss_end\n movs r3, #0\n"
          "3: cmp r0, r1\n beq 4f\n stmia r0!, {r3}\n b 3b\n"
          "4:\n"
#ifdef __ARM_FP
          "ldr r0, =0xe000ed88\n movs r1, #0xf00000\n str r1, [r0]\n dsb\n isb\n"
#endif
          "bl main_program");
}

__attribute__((section(".vectors"), used)) const void* const vectors[16 + kFirstLine + 8] = {
    stack_top, reset, nmi, fault, fault, fault, fault, fault, 0, 0, 0, svc, fault, 0, pendsv, fault,
    [16 ... 16 + kFirstLine + 7] = irq,
};
