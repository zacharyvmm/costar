  .section .init, "ax"
  .globl _start
_start:
  .option push
  .option norelax
  la gp, __global_pointer$
  .option pop
  la sp, _stack_top
  la t0, _data_start
  la t1, _data_end
  la t2, _data_load
1:
  bgeu t0, t1, 2f
  lw t3, 0(t2)
  sw t3, 0(t0)
  addi t0, t0, 4
  addi t2, t2, 4
  j 1b
2:
  li t0, 0x80        # the timer's interrupt wakes wfi, and is never taken
  csrw mie, t0
  call main
