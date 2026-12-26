/*
 * Flags — busy loops on memory that an interrupt handler changes, as polling
 * drivers and hand-written locks have them.  Nothing here waits or sleeps, so
 * on costar's infinitely fast CPU the loops end only if the image has
 * YIELD_ON_VOLATILE (or INSTRUMENT).
 *
 * One timer interrupt a millisecond ends one loop after the other.
 */
#include <stdatomic.h>

#include "costar_bare.h"

#define TIMER_IRQ 0
#define STEP_NS 1000000

struct status_register {
    unsigned ready : 1;
};

static volatile int flag;
static atomic_int counter;
static atomic_flag lock = ATOMIC_FLAG_INIT;
static volatile struct status_register status;
static int step;

static void timer_isr(void)
{
    switch (++step) {
    case 1: flag = 1; break;
    case 2: atomic_store(&counter, 3); break;
    case 3: atomic_flag_clear(&lock); break;
    case 4: status.ready = 1; break;
    default: return;
    }
    costar_timer_set(TIMER_IRQ, costar_now() + STEP_NS);
}

static void passed(const char *loop)
{
    costar_trace(loop, (uint32_t) (costar_now() / 1000));
}

int main(void)
{
    costar_bare_attach(TIMER_IRQ, timer_isr);
    atomic_flag_test_and_set(&lock);
    costar_timer_set(TIMER_IRQ, costar_now() + STEP_NS);

    while (!flag) {
    }
    passed("volatile_flag_us");
    while (atomic_load_explicit(&counter, memory_order_acquire) < 3) {
    }
    passed("atomic_load_us");
    while (atomic_flag_test_and_set_explicit(&lock, memory_order_acquire)) {
    }
    passed("spin_lock_us");
    while (!status.ready) {
    }
    passed("status_register_us");
    return 0;
}
