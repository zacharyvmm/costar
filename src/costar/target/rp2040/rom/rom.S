// The boot ROM that costar gives its RP2040: its vectors, tables, entry code and
// short functions.  Written for costar from the datasheet (2.8); nothing here
// is Raspberry Pi's ROM.  build.py makes rom_image.inc from it.
    .syntax unified
    .cpu cortex-m0plus
    .thumb

    .equ SIO, 0xd0000000
    .equ FIFO_ST, 0x50
    .equ FIFO_WR, 0x54
    .equ FIFO_RD, 0x58
    .equ VTOR, 0xe000ed08
    .equ HOST, 0x40ff0000       // rom.cpp: arguments r0 to r3, then the function's number

    .macro function name
    .global \name
    .type \name, %function
    .thumb_func
\name:
    .endm

    // ── The start of the ROM, at addresses that firmware knows ────────
    .section .vectors, "a"
    .word 0x20041f00            // below the second stage
    .word start
    .word hang                  // NMI
    .word hang                  // HardFault
    .byte 'M', 'u', 1, 3        // the version of the RP2040 B2's ROM
    .hword function_table
    .hword data_table
    .hword table_lookup + 1
    .hword 0

    .text
// void *table_lookup(uint16_t *table, uint32_t code)
function table_lookup
    ldrh r2, [r0]
    ldrh r3, [r0, #2]
    adds r0, #4
    cmp r2, #0
    beq 1f
    cmp r2, r1
    bne table_lookup
    mov r0, r3
    bx lr
1:  movs r0, #0
    bx lr

function hang
    wfi
    b hang

function start
    ldr r0, =SIO
    ldr r0, [r0]                // CPUID
    cmp r0, #0
    bne wait_for_vector
    bl boot                     // returns if there is nothing to start
    b hang

// Core 1 waits for core 0 to send 0, 0, 1, its vector table, its stack pointer
// and its entry point, and sends each word back.  Any other order starts again.
// It has no stack yet.
function wait_for_vector
    ldr r7, =SIO
restart:
    ldr r0, [r7, #FIFO_RD]
    ldr r0, [r7, #FIFO_ST]
    lsrs r0, #1
    bcs restart
    movs r6, #0                 // how many words are right
    movs r0, #0
reply:
    ldr r1, [r7, #FIFO_ST]
    lsrs r1, #2
    bcs 1f
    wfe
    b reply
1:  str r0, [r7, #FIFO_WR]
    sev
    cmp r6, #4
    beq launch
2:  ldr r0, [r7, #FIFO_ST]
    lsrs r0, #1
    bcs 3f
    wfe
    b 2b
3:  ldr r0, [r7, #FIFO_RD]
    cmp r0, #0
    beq restart
    adds r6, #1
    cmp r6, #1
    bne 4f
    cmp r0, #1                  // first a 1
    bne restart
    b reply
4:  cmp r6, #2
    bne 5f
    mov r3, r0                  // the vector table
    b reply
5:  cmp r6, #3
    bne 6f
    mov r4, r0                  // the stack pointer
    b reply
6:  mov r5, r0                  // the entry point
    b reply
launch:
    ldr r0, =VTOR
    str r3, [r0]
    msr msp, r4
    blx r5
    b hang

function debug_trampoline
    blx r7
function debug_trampoline_end
    bkpt #0

// void enter(uint32_t stack_pointer, uint32_t entry): as after a reset
function enter
    msr msp, r0
    movs r0, #0
    mov lr, r0
    bx r1

// ── Bits ──────────────────────────────────────────────────────────────

function popcount32
    ldr r3, =0x55555555
    lsrs r1, r0, #1
    ands r1, r3
    subs r0, r1
    ldr r3, =0x33333333
    lsrs r1, r0, #2
    ands r0, r3
    ands r1, r3
    adds r0, r1
    lsrs r1, r0, #4
    adds r0, r1
    ldr r3, =0x0f0f0f0f
    ands r0, r3
    ldr r3, =0x01010101
    muls r0, r3
    lsrs r0, #24
    bx lr

function reverse32
    rev r0, r0
    ldr r3, =0x0f0f0f0f
    lsrs r1, r0, #4
    ands r1, r3
    ands r0, r3
    lsls r0, #4
    orrs r0, r1
    ldr r3, =0x33333333
    lsrs r1, r0, #2
    ands r1, r3
    ands r0, r3
    lsls r0, #2
    orrs r0, r1
    ldr r3, =0x55555555
    lsrs r1, r0, #1
    ands r1, r3
    ands r0, r3
    lsls r0, #1
    orrs r0, r1
    bx lr

function ctz32
    rsbs r1, r0, #0
    ands r0, r1                 // the lowest set bit alone
    beq 1f
    push {lr}
    bl clz32
    movs r1, #31
    subs r0, r1, r0
    pop {pc}
1:  movs r0, #32
    bx lr

function clz32
    movs r1, #0
    cmp r0, #0
    beq 5f
    lsrs r2, r0, #16
    bne 1f
    lsls r0, #16
    adds r1, #16
1:  lsrs r2, r0, #24
    bne 2f
    lsls r0, #8
    adds r1, #8
2:  lsrs r2, r0, #28
    bne 3f
    lsls r0, #4
    adds r1, #4
3:  lsrs r2, r0, #30
    bne 4f
    lsls r0, #2
    adds r1, #2
4:  lsrs r0, #31
    bne 6f
    adds r1, #1
6:  mov r0, r1
    bx lr
5:  movs r0, #32
    bx lr

// ── Memory ────────────────────────────────────────────────────────────

// uint8_t *memset(uint8_t *to, uint8_t byte, uint32_t bytes)
function rom_memset
    uxtb r1, r1
    lsls r3, r1, #8
    orrs r1, r3
    lsls r3, r1, #16
    orrs r1, r3
    push {r0, lr}
1:  cmp r2, #0
    beq 9f
    lsls r3, r0, #30
    beq 2f
    strb r1, [r0]
    adds r0, #1
    subs r2, #1
    b 1b
2:  bl set_words
9:  pop {r0, pc}

// uint32_t *memset4(uint32_t *to, uint8_t byte, uint32_t bytes)
function rom_memset4
    uxtb r1, r1
    lsls r3, r1, #8
    orrs r1, r3
    lsls r3, r1, #16
    orrs r1, r3
    push {r0, lr}
    bl set_words
    pop {r0, pc}

set_words:                      // r0: aligned, r1: the word, r2: bytes
    push {r4, r5}
    mov r3, r1
    mov r4, r1
    mov r5, r1
    subs r2, #16
    blo 2f
1:  stmia r0!, {r1, r3, r4, r5}
    subs r2, #16
    bhs 1b
2:  adds r2, #16
    b 4f
3:  stmia r0!, {r1}
4:  subs r2, #4
    bhs 3b
    adds r2, #4
    b 6f
5:  strb r1, [r0]
    adds r0, #1
6:  subs r2, #1
    bhs 5b
    pop {r4, r5}
    bx lr

// uint8_t *memcpy(uint8_t *to, uint8_t *from, uint32_t bytes)
function rom_memcpy
    push {r0, lr}
    mov r3, r0
    eors r3, r1
    lsls r3, #30
    bne 3f                      // never aligned at the same time
1:  cmp r2, #0
    beq 9f
    lsls r3, r0, #30
    beq 2f
    ldrb r3, [r1]
    strb r3, [r0]
    adds r0, #1
    adds r1, #1
    subs r2, #1
    b 1b
2:  bl copy_words
9:  pop {r0, pc}
3:  subs r2, #1
    blo 9b
    ldrb r3, [r1]
    strb r3, [r0]
    adds r0, #1
    adds r1, #1
    b 3b

// uint32_t *memcpy44(uint32_t *to, uint32_t *from, uint32_t bytes)
function rom_memcpy44
    push {r0, lr}
    bl copy_words
    pop {r0, pc}

copy_words:
    push {r4, r5, r6}
    subs r2, #16
    blo 2f
1:  ldmia r1!, {r3, r4, r5, r6}
    stmia r0!, {r3, r4, r5, r6}
    subs r2, #16
    bhs 1b
2:  adds r2, #16
    b 4f
3:  ldmia r1!, {r3}
    stmia r0!, {r3}
4:  subs r2, #4
    bhs 3b
    adds r2, #4
    b 6f
5:  ldrb r3, [r1]
    strb r3, [r0]
    adds r1, #1
    adds r0, #1
6:  subs r2, #1
    bhs 5b
    pop {r4, r5, r6}
    bx lr

// ── Functions that the host computes ──────────────────────────────────

    .global floating_point_start
floating_point_start:
// r4: the function's number.  Its registers are the core's own, but an interrupt
// handler may call another function.
host_call:
    mrs r6, primask
    cpsid i
    ldr r5, =HOST
    stmia r5!, {r0, r1, r2, r3}
    str r4, [r5]
    subs r5, #16
    ldmia r5!, {r0, r1, r2, r3}
    msr primask, r6
    pop {r4, r5, r6, pc}

    .macro host name number
function \name
    push {r4, r5, r6, lr}
    movs r4, #\number
    b host_call
    .endm

    // The results as flags, as after `cmp x, y`.
    .macro host_flags name of
function \name
    push {r0, r1, r2, r3, r4, lr}
    bl \of
    adds r0, #1
    cmp r0, #1
    pop {r0, r1, r2, r3, r4, pc}
    .endm

    // Numbered as in the tables below, from 32 on for double precision.
    .irp n, 0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
    host float_\n, \n
    host double_\n, (\n + 32)
    .endr
    host_flags float_5, float_4
    host_flags double_5, double_4
    host_flags float_21, float_4
    host_flags double_21, double_4
    .global floating_point_end
floating_point_end:

// void reset_usb_boot(uint32_t gpio_activity_pin_mask, uint32_t disable_interface_mask)
    host reset_usb_boot, 64
// void no_second_stage(void)
    host no_second_stage, 65

    // ── The tables ────────────────────────────────────────────────────
    .section .rodata, "a"
    .macro entry a b address
    .byte \a, \b
    .hword \address
    .endm

    .align 2
function_table:
    entry 'P', '3', popcount32 + 1
    entry 'R', '3', reverse32 + 1
    entry 'L', '3', clz32 + 1
    entry 'T', '3', ctz32 + 1
    entry 'M', 'S', rom_memset + 1
    entry 'S', '4', rom_memset4 + 1
    entry 'M', 'C', rom_memcpy + 1
    entry 'C', '4', rom_memcpy44 + 1
    entry 'U', 'B', reset_usb_boot + 1
    entry 'D', 'T', debug_trampoline + 1
    entry 'D', 'E', debug_trampoline_end + 1
    entry 'W', 'V', wait_for_vector + 1
    // C functions: a halfword's relocation doesn't add their Thumb bit.
    entry 'I', 'F', connect_internal_flash + 1
    entry 'E', 'X', flash_exit_xip + 1
    entry 'R', 'E', flash_range_erase + 1
    entry 'R', 'P', flash_range_program + 1
    entry 'F', 'C', flash_flush_cache + 1
    entry 'C', 'X', flash_enter_cmd_xip + 1
    .word 0

data_table:
    entry 'G', 'R', revision
    entry 'C', 'R', copyright
    entry 'S', 'F', soft_float_table
    entry 'S', 'D', soft_double_table
    entry 'F', 'Z', soft_float_table_size
    entry 'F', 'S', floating_point_start
    entry 'F', 'E', floating_point_end
    entry 'D', 'S', floating_point_start
    entry 'D', 'E', floating_point_end
    .word 0

revision:
    .word 0
copyright:
    .asciz "costar's RP2040 boot ROM"

    .align 2
    .hword 0
soft_float_table_size:          // in words, just before the table
    .hword 32
soft_float_table:
    .irp n, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
    .word float_\n
    .endr
soft_double_table:
    .irp n, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
    .word double_\n
    .endr
