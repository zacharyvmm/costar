/*
 * bare.c — startup code for firmware without an RTOS (see costar_bare.h).
 */
#include "costar_bare.h"

static void (*handlers[COSTAR_IRQ_LINES])(void);

void costar_bare_attach(unsigned irq, void (*handler)(void))
{
    if (irq >= COSTAR_IRQ_LINES) {
        static const char message[] = "costar_bare_attach: no such IRQ line";
        costar_log(message, sizeof(message) - 1);
        costar_cpu_stop(1);
    }
    handlers[irq] = handler;
}

static int dispatch(unsigned irq)
{
    if (handlers[irq] != NULL) {
        handlers[irq]();
    }
    return 0; /* one thread: nothing to switch to */
}

static void switch_context(void)
{
}

int main(void);

void costar_image_reset(void)
{
    costar_cpu_init(dispatch, switch_context);
    costar_cpu_stop(main());
}
