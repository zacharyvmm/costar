// A bare-metal AArch64 guest for QEMU's `virt` machine, standing in for an
// operating system that costar's tests can't have.  It boots as a QNX image
// does (a raw image given with -kernel, entered at EL1 with the MMU off and
// the device tree in x0) and uses what such a system uses: PL011 UARTs, a
// GICv2 or GICv3, the generic timer, PSCI, the PL061 GPIO controller and PCI.
//
// One byte on the first UART is a command:
//   m  print the counter            t  three ticks, 1 ms apart
//   b  count down in a busy loop    n  print how far the loop has got
//   g  toggle GPIO line 0           c  send a CAN frame
//   o  power off (PSCI)             r  reset (PSCI)
//   p  panic (pvpanic)              s  start CPU 1, which loops forever
// Other bytes are ignored.  It prints CAN frames and the level of GPIO line 1
// as they come, and sends each byte from the second UART back with its case
// changed.
//
// Everything is in one section, so that its object file needs no linking:
//   clang --target=aarch64-none-elf -c standin.S -o standin.o
//   llvm-objcopy -O binary --only-section=.text standin.o standin.bin

        .equ GICD, 0x08000000
        .equ GICC, 0x08010000
        .equ GICR, 0x080a0000
        .equ UART0, 0x09000000          // interrupt 33
        .equ GPIO, 0x09030000           // interrupt 39
        .equ UART1, 0x09040000          // interrupt 40
        .equ PCI_IO, 0x3eff0000         // legacy interrupts 35 to 38
        .equ BUSY_LOOPS, 2000000

// Kept in registers, as nothing else runs here:
//   x19 UART0, x20 UART1, x21 GPIO, x22 the CAN controller (0: none),
//   x23 pvpanic (0: none), x24 the GIC's version less 2, x25 ticks left,
//   x26 the timer's counts in 1 ms, x27 a busy loop is wanted, x28 loops left
// The interrupt handler changes x0 to x18 and x30, which the code it
// interrupts doesn't use.

        .text
        .global _start
_start:
        mov     x27, x0
        ldr     x19, =UART0
        ldr     x20, =UART1
        ldr     x21, =GPIO
        mov     x25, #0
        mrs     x26, cntfrq_el0
        mov     x0, #1000
        udiv    x26, x26, x0
        adr     x0, vectors
        msr     vbar_el1, x0

        // Both UARTs: on, no FIFO, an interrupt for each byte received.
        mov     w0, #0x301
        mov     w1, #0x10
        str     w0, [x19, #0x30]
        str     w1, [x19, #0x38]
        str     w0, [x20, #0x30]
        str     w1, [x20, #0x38]
        // GPIO line 0 is an output; line 1 interrupts on both edges.
        mov     w0, #1
        mov     w1, #2
        str     w0, [x21, #0x400]
        str     w1, [x21, #0x408]
        str     w1, [x21, #0x410]

        bl      find_pci_devices
        bl      start_gic

        mov     x9, x19
        adr     x10, text_boot
        bl      puts
        add     w11, w24, #'2'
        str     w11, [x9]
        ldr     w0, [x27]               // the device tree's magic number
        ldr     w1, =0xedfe0dd0
        cmp     w0, w1
        adr     x10, text_dtb
        adr     x11, text_no_dtb
        csel    x10, x10, x11, eq
        bl      puts
        mov     x27, #0

idle:
        msr     daifset, #2
        cbnz    x27, busy
        wfi                             // a masked interrupt ends it too
        msr     daifclr, #2
        isb
        b       idle

busy:
        mov     x27, #0
        ldr     x28, =BUSY_LOOPS
        adr     x10, text_busy
        bl      puts0
        msr     daifclr, #2
1:      subs    x28, x28, #1
        b.ne    1b
        msr     daifset, #2
        adr     x10, text_done
        bl      puts0
        b       idle

// ── Printing: x9 is the UART ─────────────────────────────────────────

puts0:  mov     x9, x19
puts:   ldrb    w11, [x10], #1
        cbz     w11, 1f
        str     w11, [x9]
        b       puts
1:      ret

newline0:
        mov     w11, #'\n'
        str     w11, [x19]
        ret

// The low w13 hexadecimal digits of x12, on UART0.
puthex: sub     w13, w13, #1
        lsl     w14, w13, #2
        lsr     x11, x12, x14
        and     w11, w11, #15
        cmp     w11, #10
        add     w14, w11, #'0'
        add     w11, w11, #('a' - 10)
        csel    w11, w14, w11, lo
        str     w11, [x19]
        cbnz    w13, puthex
        ret

// ── Interrupts ───────────────────────────────────────────────────────

start_gic:
        ldr     x0, =GICD
        mov     w3, #0x1fa              // interrupts 33 and 35 to 40
        mov     w4, #(1 << 27)          // the virtual timer
        mrs     x1, id_aa64pfr0_el1
        ubfx    x24, x1, #24, #4
        cbnz    x24, 3f

        ldr     x1, =GICC
        ldr     w2, =0x01010101         // to CPU 0
        str     w2, [x0, #0x820]
        str     w2, [x0, #0x824]
        str     w2, [x0, #0x828]
        str     w4, [x0, #0x100]
        str     w3, [x0, #0x104]
        mov     w2, #0xff
        str     w2, [x1, #4]
        mov     w2, #1
        str     w2, [x0]
        str     w2, [x1]
        ret

3:      mov     x24, #1
        mov     x2, #7
        msr     S3_0_C12_C12_5, x2      // ICC_SRE_EL1: system registers
        isb
        mov     w2, #0x12               // affinity routing, group 1
        str     w2, [x0]
        ldr     x1, =GICR
        str     wzr, [x1, #0x14]        // GICR_WAKER: this CPU is awake
4:      ldr     w2, [x1, #0x14]
        tbnz    w2, #2, 4b
        add     x1, x1, #0x10000
        mov     w2, #-1
        str     w2, [x1, #0x80]         // all in group 1
        str     w2, [x0, #0x84]
        str     w4, [x1, #0x100]
        str     w3, [x0, #0x104]
        mov     x2, #0xff
        msr     S3_0_C4_C6_0, x2        // ICC_PMR_EL1
        mov     x2, #1
        msr     S3_0_C12_C12_7, x2      // ICC_IGRPEN1_EL1
        isb
        ret

on_irq:
        ldr     x17, =GICC
        cbnz    x24, 1f
        ldr     w18, [x17, #0x0c]
        b       2f
1:      mrs     x18, S3_0_C12_C12_0     // ICC_IAR1_EL1
2:      and     w0, w18, #0x3ff
        cmp     w0, #1020
        b.hs    irq_done
        cmp     w0, #27
        b.eq    on_timer
        cmp     w0, #33
        b.eq    on_uart0
        cmp     w0, #39
        b.eq    on_gpio
        cmp     w0, #40
        b.eq    on_uart1
        b       on_pci
end_irq:
        cbnz    x24, 1f
        str     w18, [x17, #0x10]
        b       irq_done
1:      msr     S3_0_C12_C12_1, x18     // ICC_EOIR1_EL1
irq_done:
        eret

on_timer:
        adr     x10, text_tick
        bl      puts0
        sub     x25, x25, #1
        cbz     x25, 1f
        mrs     x0, cntv_cval_el0
        add     x0, x0, x26
        msr     cntv_cval_el0, x0
        b       2f
1:      msr     cntv_ctl_el0, xzr
2:      isb
        b       end_irq

on_uart1:
        ldr     w0, [x20]
        eor     w0, w0, #0x20
        str     w0, [x20]
        b       end_irq

on_gpio:
        mov     w0, #2
        str     w0, [x21, #0x41c]
        adr     x10, text_pin
        bl      puts0
        ldr     w12, [x21, #(2 << 2)]
        lsr     w12, w12, #1
        mov     w13, #1
        bl      puthex
        bl      newline0
        b       end_irq

on_uart0:
        ldr     w16, [x19]
        cmp     w16, #'m'
        b.eq    print_counter
        cmp     w16, #'t'
        b.eq    start_ticks
        cmp     w16, #'b'
        b.eq    want_busy
        cmp     w16, #'n'
        b.eq    print_progress
        cmp     w16, #'g'
        b.eq    toggle_gpio
        cmp     w16, #'c'
        b.eq    send_can
        cmp     w16, #'o'
        b.eq    power_off
        cmp     w16, #'r'
        b.eq    reset
        cmp     w16, #'p'
        b.eq    panic
        cmp     w16, #'s'
        b.eq    start_cpu
        b       end_irq

print_counter:
        isb
        mrs     x12, cntvct_el0
        b       1f
print_progress:
        mov     x12, x28
1:      mov     w13, #8
        bl      puthex
        bl      newline0
        b       end_irq

start_ticks:
        mov     x25, #3
        isb
        mrs     x0, cntvct_el0
        add     x0, x0, x26
        msr     cntv_cval_el0, x0
        mov     x0, #1
        msr     cntv_ctl_el0, x0
        isb
        b       end_irq

want_busy:
        mov     x27, #1
        b       end_irq

toggle_gpio:
        ldr     w0, [x21, #(1 << 2)]
        eor     w0, w0, #1
        str     w0, [x21, #(1 << 2)]
        b       end_irq

power_off:
        ldr     w0, =0x84000008
        hvc     #0
reset:
        ldr     w0, =0x84000009
        hvc     #0
start_cpu:
        ldr     w0, =0xc4000003         // CPU_ON
        mov     x1, #1
        adr     x2, 1f
        hvc     #0
        b       end_irq
1:      b       1b
panic:
        cbz     x23, end_irq
        mov     w0, #1
        strb    w0, [x23]
        b       end_irq

// ── PCI: a Kvaser PCIcan card (an SJA1000) and pvpanic ───────────────

find_pci_devices:
        mov     x22, #0
        mov     x23, #0
        ldr     x0, =0x4010000000       // configuration space, bus 0
        mov     w1, #32
        ldr     w5, =0x840610e8         // Kvaser
        ldr     w6, =0x00111b36         // pvpanic
1:      ldr     w2, [x0]
        cmp     w2, w5
        b.eq    2f
        cmp     w2, w6
        b.eq    3f
4:      add     x0, x0, #0x8000
        subs    w1, w1, #1
        b.ne    1b
        ret

2:      mov     w2, #0x1000             // three I/O ranges
        str     w2, [x0, #0x10]
        mov     w2, #0x1080
        str     w2, [x0, #0x14]
        mov     w2, #0x1100
        str     w2, [x0, #0x18]
        mov     w2, #1
        strh    w2, [x0, #4]
        ldr     x3, =PCI_IO + 0x1000
        mov     w2, #0x2000             // let the SJA1000 interrupt
        str     w2, [x3, #0x38]
        add     x22, x3, #0x80
        mov     w2, #1
        strb    w2, [x22, #0]           // reset mode
        mov     w2, #0x80
        strb    w2, [x22, #31]          // PeliCAN
        mov     w2, #0xff               // accept every identifier
        strb    w2, [x22, #20]
        strb    w2, [x22, #21]
        strb    w2, [x22, #22]
        strb    w2, [x22, #23]
        mov     w2, #1
        strb    w2, [x22, #4]           // interrupt when a frame arrives
        strb    wzr, [x22, #0]
        b       4b

3:      ldr     w23, =0x10000000
        str     w23, [x0, #0x10]
        mov     w2, #2
        strh    w2, [x0, #4]
        b       4b

send_can:
        cbz     x22, end_irq
        mov     w0, #2                  // 2 bytes to identifier 0x123
        strb    w0, [x22, #16]
        mov     w0, #(0x123 >> 3)
        strb    w0, [x22, #17]
        mov     w0, #((0x123 << 5) & 0xff)
        strb    w0, [x22, #18]
        mov     w0, #0xca
        strb    w0, [x22, #19]
        mov     w0, #0xfe
        strb    w0, [x22, #20]
        mov     w0, #1
        strb    w0, [x22, #1]
        b       end_irq

on_pci:
        cbz     x22, end_irq
        ldrb    w0, [x22, #3]
        tbz     w0, #0, end_irq
        adr     x10, text_can
        bl      puts0
        ldrb    w0, [x22, #17]
        ldrb    w1, [x22, #18]
        lsl     w12, w0, #3
        orr     w12, w12, w1, lsr #5
        mov     w13, #3
        bl      puthex
        mov     w11, #' '
        str     w11, [x19]
        ldrb    w15, [x22, #16]
        and     w15, w15, #15
        add     x16, x22, #19
1:      cbz     w15, 2f
        ldrb    w12, [x16], #1
        mov     w13, #2
        bl      puthex
        sub     w15, w15, #1
        b       1b
2:      mov     w0, #4                  // done with this frame
        strb    w0, [x22, #1]
        bl      newline0
        b       end_irq

// ── Data ─────────────────────────────────────────────────────────────

text_boot:      .asciz "stand-in: gic v"
text_dtb:       .asciz ", device tree\n"
text_no_dtb:    .asciz ", no device tree\n"
text_busy:      .asciz "busy\n"
text_done:      .asciz "done\n"
text_tick:      .asciz "tick\n"
text_pin:       .asciz "pin "
text_can:       .asciz "can "

        .balign 4
on_other_exception:
        adr     x10, text_fault
        bl      puts0
        mrs     x12, esr_el1
        mov     w13, #8
        bl      puthex
        mrs     x12, elr_el1
        mov     w13, #8
        bl      puthex
        bl      newline0
        b       power_off
text_fault:     .asciz "fault "

        .balign 2048
vectors:
        .rept   5
        .balign 128
        b       on_other_exception
        .endr
        .balign 128                     // an interrupt, at EL1 on its own stack
        b       on_irq
        .rept   10
        .balign 128
        b       on_other_exception
        .endr
