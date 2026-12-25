// Runs the test blocks generate.py appends to this image, on any simulator
// or board with semihosting, and writes what each left behind to the console.
//
// A block starts with its registers, flags and memory set from a context, and
// ends by trapping: every block is followed by UDF.  So one handler sees every
// outcome, faults included, together with the address it happened at, and
// exception entry and return are tested along the way.
//
// Assembled with FP=1 if the core has an FPU, and MAINLINE=1 unless it is an
// Armv6-M or Armv8-M Baseline one: the rest uses only Armv6-M instructions.

  .syntax unified
  .thumb

  // The record written for each block: the buffer it could change, then the
  // registers.
  .equ BUFFER, RAM + 0x400
  .equ BUFFER_WORDS, 64
  .equ RECORD, BUFFER + 4 * BUFFER_WORDS
  .equ RECORD_BYTES, 0x200
  .equ PC_, 0x00
  .equ XPSR, 0x04
  .equ SP_, 0x08
  .equ CFSR, 0x0c
  .equ FAR, 0x10
  .equ EXC_RETURN, 0x14
  .equ R0_, 0x18
  .equ R4_, 0x28
  .equ R12_, 0x48
  .equ LR_, 0x4c
  .equ FPSCR_, 0x50
  .equ S0_, 0x54

  // Contexts, as generate.py lays them out.
  .equ CONTEXT_R0, 0x00
  .equ CONTEXT_R4, 0x10
  .equ CONTEXT_R12, 0x30
  .equ CONTEXT_LR, 0x34
  .equ CONTEXT_SP, 0x38
  .equ CONTEXT_XPSR, 0x3c
  .equ CONTEXT_CCR, 0x40
  .equ CONTEXT_FPSCR, 0x44
  .equ CONTEXT_S0, 0x48

  // Variables.
  .equ CURSOR, RAM
  .equ HANDLE, RAM + 4
  .equ ARGUMENTS, RAM + 8

  .ifdef FP
  .equ CONTEXT_BYTES, 0xc8
  .equ FRAME_BYTES, 0x68
  .equ RETURN_TO_BLOCK, 0xffffffed
  .fpu fpv4-sp-d16
  .else
  .equ CONTEXT_BYTES, 0x48
  .equ FRAME_BYTES, 0x20
  .equ RETURN_TO_BLOCK, 0xfffffffd
  .endif

  .section .text
  .global vectors
vectors:
  .word RAM + 0x400
  .word reset + 1
  .word trap + 1
  .word trap + 1
  .rept 12
  .word trap + 1
  .endr

// Where generate.py put its tables.
  .global tables
tables:
fill_at: .word 0
contexts_at: .word 0
blocks_at: .word 0

console_name: .asciz ":tt"
  .balign 4

  .thumb_func
reset:
  ldr r1, =ARGUMENTS
  ldr r0, =console_name
  str r0, [r1]
  movs r0, #4
  str r0, [r1, #4]
  movs r0, #3
  str r0, [r1, #8]
  movs r0, #1
  bkpt #0xab
  ldr r1, =HANDLE
  str r0, [r1]
  ldr r1, =CURSOR
  ldr r0, =blocks_at
  ldr r0, [r0]
  str r0, [r1]
  .ifdef FP
  ldr r0, =0xe000ed88
  ldr r1, =0x00f00000
  str r1, [r0]
  dsb
  isb
  .endif
  // Into the handler, which does the rest.
  movs r0, #0
  movs r1, #0
  movs r2, #0
  movs r3, #0
  movs r4, #0
  movs r5, #0
  movs r6, #0
  movs r7, #0
  mov r8, r0
  mov r9, r0
  mov r10, r0
  mov r11, r0
  mov r12, r0
  b start

  .balign 4
  .ltorg

  .thumb_func
trap:
  ldr r0, =RECORD
  movs r1, #R4_
  adds r1, r1, r0
  stmia r1!, {r4-r7}
  mov r4, r8
  mov r5, r9
  mov r6, r10
  mov r7, r11
  stmia r1!, {r4-r7}
  mov r1, lr
  str r1, [r0, #EXC_RETURN]

  mrs r7, psp
  .ifdef FP
  // The first of these has the core store s0-s15 in the frame.
  vmrs r1, fpscr
  movs r1, #S0_
  adds r1, r1, r0
  add r2, r7, #0x20
  vldmia r2!, {s0-s15}
  vstmia r1!, {s0-s15}
  vstmia r1!, {s16-s31}
  ldr r1, [r2]
  str r1, [r0, #FPSCR_]
  .endif
  mov r6, r0
  adds r6, #R0_
  mov r5, r7
  ldmia r5!, {r1-r4}
  stmia r6!, {r1-r4}
  ldmia r5!, {r1-r4}
  str r1, [r0, #R12_]
  str r2, [r0, #LR_]
  str r3, [r0, #PC_]
  str r4, [r0, #XPSR]
  lsrs r4, r4, #9
  movs r1, #1
  ands r4, r1
  lsls r4, r4, #2
  adds r4, r4, r7
  adds r4, #FRAME_BYTES
  str r4, [r0, #SP_]

  .ifdef MAINLINE
  ldr r1, =0xe000ed28
  ldr r2, [r1]
  str r2, [r0, #CFSR]
  movs r3, #0
  tst r2, #0x8000
  it ne
  ldrne r3, [r1, #0x10]
  str r3, [r0, #FAR]
  str r2, [r1]
  movs r2, #0
  subs r2, #1
  str r2, [r1, #4]
  .endif

  ldr r1, =ARGUMENTS
  ldr r2, =HANDLE
  ldr r2, [r2]
  str r2, [r1]
  ldr r2, =BUFFER
  str r2, [r1, #4]
  ldr r2, =RECORD_BYTES
  str r2, [r1, #8]
  movs r0, #5
  bkpt #0xab

  // The next block.
start:
  ldr r7, =CURSOR
  ldr r6, [r7]
  ldrh r5, [r6]
  ldr r0, =0xffff
  cmp r5, r0
  beq finished
  ldrh r1, [r6, #2]
  adds r6, #4
  adds r1, r1, r6
  str r1, [r7]
  // r6: its address
  ldr r0, =CONTEXT_BYTES
  muls r5, r0
  ldr r0, =contexts_at
  ldr r0, [r0]
  adds r5, r5, r0
  // r5: its context

  ldr r0, =fill_at
  ldr r0, [r0]
  ldr r1, =BUFFER
  movs r2, #4 * BUFFER_WORDS / 4
1:
  ldmia r0!, {r3}
  stmia r1!, {r3}
  subs r2, #1
  bne 1b
  // The record follows, and a stray store may have changed it.
  movs r2, #(RECORD_BYTES - 4 * BUFFER_WORDS) / 4
  movs r3, #0
1:
  stmia r1!, {r3}
  subs r2, #1
  bne 1b

  .ifdef MAINLINE
  ldr r0, =0xe000ed14
  ldr r1, [r5, #CONTEXT_CCR]
  str r1, [r0]
  .endif

  // Its stack frame.
  ldr r7, [r5, #CONTEXT_SP]
  subs r7, #FRAME_BYTES
  movs r4, #4
  ands r4, r7
  subs r7, r7, r4
  lsls r4, r4, #7
  ldr r3, [r5, #CONTEXT_XPSR]
  orrs r4, r3
  str r4, [r7, #0x1c]
  str r6, [r7, #0x18]
  ldr r3, [r5, #CONTEXT_LR]
  str r3, [r7, #0x14]
  ldr r3, [r5, #CONTEXT_R12]
  str r3, [r7, #0x10]
  mov r2, r5
  mov r6, r7
  ldmia r2!, {r0, r1, r3, r4}
  stmia r6!, {r0, r1, r3, r4}
  .ifdef FP
  add r2, r5, #CONTEXT_S0
  add r6, r7, #0x20
  vldmia r2!, {s0-s31}
  vstmia r6!, {s0-s15}
  ldr r3, [r5, #CONTEXT_FPSCR]
  str r3, [r6]
  .endif
  msr psp, r7

  movs r0, #CONTEXT_R4
  adds r0, r0, r5
  adds r0, #16
  ldmia r0!, {r4-r7}
  mov r8, r4
  mov r9, r5
  mov r10, r6
  mov r11, r7
  subs r0, #32
  ldmia r0!, {r4-r7}
  mrs r0, ipsr
  cmp r0, #0
  beq first
  ldr r0, =RETURN_TO_BLOCK
  bx r0

  // From reset there is no exception to return from: run a block that does
  // nothing, in the way the others end.
first:
  ldr r7, =CURSOR
  ldr r6, =blocks_at
  ldr r6, [r6]
  str r6, [r7]
  .ifdef FP
  movs r0, #0
  vmsr fpscr, r0
  movs r0, #6  // the process stack, and there are floating-point registers to save
  .else
  movs r0, #2  // the process stack
  .endif
  msr control, r0
  isb
  udf #0

finished:
  movs r0, #0x18
  ldr r1, =0x20026
  bkpt #0xab
  b finished
  .balign 4
  .ltorg
  .global image_end
image_end:
