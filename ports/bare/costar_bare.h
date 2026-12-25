/*
 * costar_bare.h — firmware without an RTOS on costar.
 *
 * Bare-metal firmware needs no port: costar.h is enough.  This header and
 * bare.c (linked into images built with costar_add_bare_image()) add what a
 * vendor's startup code has: a reset vector that calls main(), and a vector
 * table.
 *
 *     static volatile unsigned ticks;
 *
 *     static void timer_isr(void) { ticks++; ...; }
 *
 *     int main(void)
 *     {
 *         costar_bare_attach(TIMER_IRQ, timer_isr);
 *         costar_timer_set(TIMER_IRQ, ...);
 *         for (unsigned seen = 0;;) {
 *             costar_bare_wait_until(ticks != seen);
 *             seen = ticks;
 *             ...
 *         }
 *     }
 *
 * Interrupts are on from reset.  Handlers run on main()'s stack, one at a
 * time, with interrupts off.  When main() returns, the CPU stops with its
 * value.
 */
#ifndef COSTAR_BARE_H
#define COSTAR_BARE_H

#include "costar.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Install the handler for an IRQ line (NULL removes it).  An interrupt on a
 * line without one does nothing, like one the firmware never enabled. */
void costar_bare_attach(unsigned irq, void (*handler)(void));

/*
 * Sleep until `condition`, which an interrupt handler makes true.
 *
 * This is the one safe way to idle: lock, check, halt, unlock.  Checking with
 * interrupts on (`while (!ready) costar_cpu_halt();`) can lose the wake-up: a
 * handler that runs between the check and the halt makes the condition true,
 * and the CPU then sleeps until some other interrupt.  With interrupts off it
 * can't run there; the halt still returns as soon as one is pending, and the
 * handler runs at the unlock.
 *
 * `condition` is evaluated with interrupts off.
 */
#define costar_bare_wait_until(condition)               \
    do {                                                \
        const unsigned costar_key = costar_irq_lock();  \
        while (!(condition)) {                          \
            costar_cpu_halt();                          \
            costar_irq_unlock(COSTAR_IRQS_ENABLED);     \
            costar_irq_lock();                          \
        }                                               \
        costar_irq_unlock(costar_key);                  \
    } while (0)

#ifdef __cplusplus
}
#endif

#endif /* COSTAR_BARE_H */
