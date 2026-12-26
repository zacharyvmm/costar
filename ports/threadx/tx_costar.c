/*
 * ThreadX port for costar — tx_costar.c
 *
 * ThreadX makes every scheduling decision (it keeps the thread to run in
 * _tx_thread_execute_ptr); this file only maps the port contract onto
 * costar's virtual CPU (include/costar.h):
 *
 *   thread                → costar thread
 *   scheduling loop       → switch to the chosen thread, or halt the CPU
 *                           while there is none
 *   context save/restore  → around each handler: ThreadX's nesting count, and
 *                           a switch afterwards if a better thread is ready
 *   tick interrupt        → a one-shot costar timer, re-armed by the tick ISR
 */
#define TX_SOURCE_CODE
#include "tx_api.h"
#include "tx_initialize.h"
#include "tx_thread.h"
#include "tx_timer.h"

#ifndef TX_COSTAR_TICK_IRQ
#define TX_COSTAR_TICK_IRQ 0
#endif

#define TICK_NS ((costar_time) 1000000000 / TX_TIMER_TICKS_PER_SECOND)

static VOID (*handlers[COSTAR_IRQ_LINES])(VOID);
static costar_time next_tick; /* time of the next tick interrupt */

/* ── Threads ───────────────────────────────────────────────────────── */

static void thread_entry(void *arg)
{
    TX_THREAD *self = arg;

    /* Name the thread for costar's stack reports.  Its stack size was given
     * when it was created. */
    costar_thread_describe(self->tx_thread_costar, self->tx_thread_name, 0);
    costar_irq_unlock(COSTAR_IRQS_ENABLED);
    _tx_thread_shell_entry();
}

VOID _tx_thread_stack_build(TX_THREAD *thread_ptr, VOID (*function_ptr)(VOID))
{
    (VOID) function_ptr; /* always _tx_thread_shell_entry */
    thread_ptr->tx_thread_costar = costar_thread_new(thread_entry, thread_ptr, thread_ptr->tx_thread_stack_size);

    /* The thread runs on costar's stack, which costar checks.  ThreadX's own
     * TX_ENABLE_STACK_CHECKING looks at the application's: give it a stack
     * pointer just inside, as if nothing had been pushed.  The end is the stack's
     * last byte, so it is rounded down for a ULONG. */
    const uintptr_t inside = (uintptr_t) thread_ptr->tx_thread_stack_end - 4 * sizeof(ULONG);
    thread_ptr->tx_thread_stack_ptr = (VOID *) (inside & ~(uintptr_t) (sizeof(ULONG) - 1));
    *(ULONG *) thread_ptr->tx_thread_stack_ptr = 0;
}

VOID _tx_costar_thread_free(TX_THREAD *thread_ptr)
{
    costar_thread_free(thread_ptr->tx_thread_costar);
}

/* ── Scheduling ────────────────────────────────────────────────────── */

/* Run the thread ThreadX chose, waiting for an interrupt while there is none.
 * Interrupts are off, except while waiting.  It runs on the stack of the
 * thread that gave the CPU up last, and returns when that thread is chosen
 * again (never, on the boot thread's). */
VOID _tx_thread_schedule(VOID)
{
    costar_irq_lock();
    while (_tx_thread_execute_ptr == TX_NULL) {
        costar_cpu_halt();
        costar_irq_unlock(COSTAR_IRQS_ENABLED); /* the interrupt that ended the halt runs here */
        costar_irq_lock();
    }
    _tx_thread_current_ptr = _tx_thread_execute_ptr;
    _tx_thread_current_ptr->tx_thread_run_count++;
    _tx_timer_time_slice = _tx_thread_current_ptr->tx_thread_time_slice;
    costar_thread_switch(_tx_thread_current_ptr->tx_thread_costar);
}

/* The running thread gives the CPU up: it blocked, or an interrupt or its own
 * call made a better thread ready.  A preempted thread keeps what is left of
 * its time slice. */
VOID _tx_thread_system_return(VOID)
{
    const unsigned key = costar_irq_lock();

    if (_tx_thread_current_ptr != TX_NULL) {
        if (_tx_timer_time_slice != 0) {
            _tx_thread_current_ptr->tx_thread_time_slice = _tx_timer_time_slice;
            _tx_timer_time_slice = 0;
        }
        _tx_thread_current_ptr = TX_NULL;
        _tx_thread_schedule();
    }
    costar_irq_unlock(key);
}

/* ── Interrupts ────────────────────────────────────────────────────── */

VOID tx_costar_irq_connect(UINT irq, VOID (*handler)(VOID))
{
    if (irq >= COSTAR_IRQ_LINES || irq == TX_COSTAR_TICK_IRQ) {
        static const char message[] = "tx_costar_irq_connect: no such IRQ line, or the tick's";
        costar_log(message, sizeof(message) - 1);
        costar_cpu_stop(1);
    }
    handlers[irq] = handler;
}

/* costar calls this for each pending IRQ, then calls
 * _tx_thread_system_return() if any call returned non-zero. */
static int dispatch(unsigned irq)
{
    _tx_thread_system_state++; /* ThreadX's interrupt nesting: calls know they are in an ISR */
    if (handlers[irq] != TX_NULL) {
        handlers[irq]();
    }
    _tx_thread_system_state--;

    const int in_a_thread = _tx_thread_system_state == 0 && _tx_thread_current_ptr != TX_NULL;
    const int may_preempt = _tx_thread_preempt_disable == 0; /* else ThreadX checks again when it re-enables */
    return in_a_thread && may_preempt && _tx_thread_current_ptr != _tx_thread_execute_ptr;
}

UINT _tx_thread_interrupt_disable(VOID)
{
    return costar_irq_lock();
}

VOID _tx_thread_interrupt_restore(UINT previous_posture)
{
    costar_irq_unlock(previous_posture);
}

UINT _tx_thread_interrupt_control(UINT new_posture)
{
    const UINT previous_posture = costar_irq_lock();

    costar_irq_unlock(new_posture);
    return previous_posture;
}

/* ── The tick ──────────────────────────────────────────────────────── */

/* One tick: the running thread's time slice, and the timer wheel, whose
 * current entry stays where it is until its timers have been dealt with. */
VOID _tx_timer_interrupt(VOID)
{
    _tx_timer_system_clock++;

    if (_tx_timer_time_slice != 0 && --_tx_timer_time_slice == 0) {
        _tx_timer_expired_time_slice = TX_TRUE;
    }

    if (*_tx_timer_current_ptr != TX_NULL) {
        _tx_timer_expired = TX_TRUE;
    } else if (++_tx_timer_current_ptr == _tx_timer_list_end) {
        _tx_timer_current_ptr = _tx_timer_list_start;
    }

    if (_tx_timer_expired) {
        _tx_timer_expiration_process();
    }
    if (_tx_timer_expired_time_slice) {
        _tx_thread_time_slice();
    }
}

static VOID tick_interrupt(VOID)
{
    /* Count every tick boundary that has passed (several if the CPU was busy). */
    while (next_tick <= costar_now()) {
        next_tick += TICK_NS;
        _tx_timer_interrupt();
    }
    costar_timer_set(TX_COSTAR_TICK_IRQ, next_tick);
}

/* ── Start ─────────────────────────────────────────────────────────── */

VOID _tx_initialize_low_level(VOID)
{
    costar_irq_lock(); /* until the first thread starts */
    costar_cpu_init(dispatch, _tx_thread_system_return);

    handlers[TX_COSTAR_TICK_IRQ] = tick_interrupt;
    next_tick = costar_now() + TICK_NS;
    costar_timer_set(TX_COSTAR_TICK_IRQ, next_tick);
}

/* The image's reset vector: run the application, which calls tx_kernel_enter(). */
int main(void);

void costar_image_reset(void)
{
    costar_cpu_stop(main());
}
