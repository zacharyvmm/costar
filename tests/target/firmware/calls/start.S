#ifdef __riscv
  .section .init, "ax"
  .globl _start
_start:
  la sp, _stack_top
  li t0, 3 << 13        // floating-point registers on
  csrs mstatus, t0
  j main
#else
  .syntax unified
  .thumb
  .section .init, "a"
  .word _stack_top
  .word _start
  .text
  .globl _start
  .thumb_func
_start:
  ldr r0, =0xE000ED88   // CPACR
  ldr r1, =0xF << 20
  str r1, [r0]
  dsb
  isb
  b main
#endif
