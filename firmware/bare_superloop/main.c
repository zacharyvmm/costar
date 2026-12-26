/*
 * Superloop — firmware without an RTOS: a loop in main() that sleeps until an
 * interrupt has left it something to do.
 *
 *   timer    a 1 ms tick, re-armed by its own handler
 *   uart     frames, which the loop sends back
 *   button   a register the board changes: pressed (not 0), main() returns,
 *            which stops the CPU
 */
#include "costar_bare.h"

#define TIMER_IRQ 0
#define TICK_NS 1000000

static volatile unsigned ticks;
static volatile int uart_pending;
static volatile int stop_requested;
static costar_time next_tick;
static int button;

static void timer_isr(void)
{
    ticks++;
    next_tick += TICK_NS;
    costar_timer_set(TIMER_IRQ, next_tick);
}

static void uart_isr(void)
{
    uart_pending = 1;
}

static void button_isr(void)
{
    stop_requested = costar_reg_read(button, 0) != 0;
}

static void echo_frames(int uart)
{
    unsigned char frame[64];
    int length;

    while ((length = costar_chan_recv(uart, frame, sizeof(frame))) >= 0) {
        costar_chan_send(uart, frame, (size_t) length);
    }
}

int main(void)
{
    const int uart = costar_dev("uart");
    unsigned seen = 0;

    button = costar_dev("button");
    costar_bare_attach(TIMER_IRQ, timer_isr);
    costar_bare_attach((unsigned) costar_dev_irq(uart), uart_isr);
    costar_bare_attach((unsigned) costar_dev_irq(button), button_isr);
    next_tick = costar_now() + TICK_NS;
    costar_timer_set(TIMER_IRQ, next_tick);

    while (!stop_requested) {
        costar_bare_wait_until(ticks != seen || uart_pending || stop_requested);
        if (uart_pending) {
            uart_pending = 0; /* before reading: a frame that comes meanwhile sets it again */
            echo_frames(uart);
        }
        if (ticks != seen) {
            seen = ticks;
            costar_trace("tick", seen);
        }
    }
    return 7;
}
