// What the test programs share: a console by semihosting, core registers, and
// attempts at instructions that fault.  No C library.
#pragma once

#include <stdint.h>

#define REG(address) (*(volatile uint32_t*)(address))
#define ICSR REG(0xE000ED04)
#define VTOR REG(0xE000ED08)
#define AIRCR REG(0xE000ED0C)
#define SCR REG(0xE000ED10)
#define CCR REG(0xE000ED14)
#define SHPR1 REG(0xE000ED18)
#define SHPR2 REG(0xE000ED1C)
#define SHPR3 REG(0xE000ED20)
#define SHCSR REG(0xE000ED24)
#define CFSR REG(0xE000ED28)
#define HFSR REG(0xE000ED2C)
#define MMFAR REG(0xE000ED34)
#define BFAR REG(0xE000ED38)
#define CPACR REG(0xE000ED88)
#define MPU_CTRL REG(0xE000ED94)
#define MPU_RNR REG(0xE000ED98)
#define MPU_RBAR REG(0xE000ED9C)
#define MPU_RASR REG(0xE000EDA0)
#define FPCCR REG(0xE000EF34)
#define FPCAR REG(0xE000EF38)
#define FPDSCR REG(0xE000EF3C)
#define ISER(n) REG(0xE000E100 + 4 * (n))
#define ICER(n) REG(0xE000E180 + 4 * (n))
#define ISPR(n) REG(0xE000E200 + 4 * (n))
#define ICPR(n) REG(0xE000E280 + 4 * (n))
#define IABR(n) REG(0xE000E300 + 4 * (n))
#define IPR(line) (*(volatile uint8_t*)(0xE000E400 + (line)))

#define SYNC() __asm__ volatile("dsb; isb" ::: "memory")
#define READ(name) ({ uint32_t value_; __asm__ volatile("mrs %0, " #name : "=r"(value_)); value_; })
#define WRITE(name, value) __asm__ volatile("msr " #name ", %0; isb" :: "r"((uint32_t)(value)) : "memory", "cc")

static uint32_t semihosting(uint32_t operation, const void* argument) {
  register uint32_t r0 __asm__("r0") = operation;
  register const void* r1 __asm__("r1") = argument;
  __asm__ volatile("bkpt #0xab" : "+r"(r0) : "r"(r1) : "memory");
  return r0;
}

static char line_[200];
static unsigned length_;

static void put(char c) {
  if (length_ < sizeof line_ - 1) line_[length_++] = c;
  if (c != '\n') return;
  line_[length_] = 0;
  semihosting(4, line_);
  length_ = 0;
}
static void text(const char* s) {
  while (*s) put(*s++);
}
static void hex(uint32_t value) {
  int shift = 28;
  while (shift > 0 && value >> shift == 0) shift -= 4;
  for (; shift >= 0; shift -= 4) put("0123456789abcdef"[value >> shift & 15]);
}
// " name=value"
static void field(const char* name, uint32_t value) {
  put(' ');
  text(name);
  put('=');
  hex(value);
}
static void end(void) { put('\n'); }

static __attribute__((noreturn)) void finish(void) {
  for (;;) semihosting(0x18, (const void*)0x20026);
}

// Run `code`, which may fault; a fault handler goes on after it, at `resume`.
extern volatile uint32_t resume;
#define ATTEMPT(code)                                                                                    \
  __asm__ volatile("ldr r0, =1f + 1\n ldr r1, =resume\n str r0, [r1]\n" code               \
                   "\n nop\n b 1f\n .ltorg\n .balign 4\n 1:\n"                                          \
                   ::: "r0", "r1", "r2", "r3", "r12", "lr", "cc", "memory")

// The same with an SVC, while the process stack is at `psp`.
#define CALL_ON_STACK(psp)                                                                               \
  __asm__ volatile("ldr r0, =1f + 1\n ldr r1, =resume\n str r0, [r1]\n msr psp, %0\n movs r0, #2\n"      \
                   "msr control, r0\n isb\n movs r0, #0\n svc #0\n b 1f\n .ltorg\n .balign 4\n"           \
                   "1: movs r0, #0\n msr control, r0\n isb\n"                                             \
                   :: "r"((uint32_t)(psp)) : "r0", "r1", "r2", "r3", "r12", "lr", "cc", "memory")
