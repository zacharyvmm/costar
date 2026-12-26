/*
 * Kernel probe — ThreadX behaviours the costar port must provide, each shown
 * by trace records (tests/scenarios/threadx_kernel.toml):
 *
 *   sent, received     a queue; the higher-priority receiver preempts the
 *                      sender, so "received n" comes before "sent n"
 *   low_priority       a mutex with priority inheritance: the owner has the
 *                      waiter's priority (7) meanwhile, then its own (9)
 *   blink              an application timer, from ThreadX's timer thread
 *   slice              two threads of equal priority that compute for 10 ms
 *                      (a tick) at a time, sliced every 2 ticks
 *   uart               an echo: the ISR puts a semaphore a thread waits for
 *   worker             a thread that ends, is reset and runs again, then is
 *                      deleted; and one terminated while it sleeps
 *
 * It is a plain ThreadX application.  It uses costar.h as a board support
 * package would: the UART, its interrupt, and trace points.
 */
#include "tx_api.h"

#define STACK_SIZE 1024
#define TICK_NS (1000000000 / TX_TIMER_TICKS_PER_SECOND)

static TX_THREAD consumer, producer, echo, high, low, spin_a, spin_b, manager, worker, sleeper;
static ULONG stacks[10][STACK_SIZE / sizeof(ULONG)];
static TX_QUEUE queue;
static ULONG queue_storage[4];
static TX_SEMAPHORE uart_ready;
static TX_MUTEX mutex;
static TX_TIMER blink;
static int uart;

static VOID consumer_entry(ULONG argument)
{
    (VOID) argument;
    for (;;) {
        ULONG n;

        tx_queue_receive(&queue, &n, TX_WAIT_FOREVER);
        costar_trace("received", n);
    }
}

static VOID producer_entry(ULONG argument)
{
    (VOID) argument;
    for (ULONG n = 1; n <= 3; n++) {
        tx_queue_send(&queue, &n, TX_WAIT_FOREVER);
        costar_trace("sent", n);
        tx_thread_sleep(1);
    }
}

static VOID uart_interrupt(VOID)
{
    tx_semaphore_put(&uart_ready);
}

static VOID echo_entry(ULONG argument)
{
    (VOID) argument;
    for (;;) {
        UCHAR frame[32];
        int length;

        tx_semaphore_get(&uart_ready, TX_WAIT_FOREVER);
        while ((length = costar_chan_recv(uart, frame, sizeof(frame))) >= 0) {
            costar_chan_send(uart, frame, (size_t) length);
        }
    }
}

static VOID low_entry(ULONG argument)
{
    (VOID) argument;
    tx_mutex_get(&mutex, TX_WAIT_FOREVER);
    tx_thread_sleep(3); /* `high` waits for the mutex meanwhile */
    costar_trace("low_priority", low.tx_thread_priority); /* tx_thread_info_get() gives the one it was created with */
    tx_mutex_put(&mutex);
    costar_trace("low_priority", low.tx_thread_priority);
}

static VOID high_entry(ULONG argument)
{
    (VOID) argument;
    tx_thread_sleep(1);
    costar_trace("high_got_mutex", tx_mutex_get(&mutex, TX_WAIT_FOREVER));
    tx_mutex_put(&mutex);
}

static VOID spin_entry(ULONG id)
{
    for (ULONG i = 0; i < 6; i++) {
        costar_trace("slice", id * 100 + i);
        costar_cpu_poll(TICK_NS);
    }
}

static VOID blink_expired(ULONG argument)
{
    costar_trace("blink", argument);
}

static VOID worker_entry(ULONG argument)
{
    costar_trace("worker", argument);
}

static VOID sleeper_entry(ULONG argument)
{
    (VOID) argument;
    tx_thread_sleep(TX_WAIT_FOREVER);
}

static VOID manager_entry(ULONG argument)
{
    (VOID) argument;
    tx_thread_create(&worker, "worker", worker_entry, 1, stacks[8], STACK_SIZE, 2, 2, TX_NO_TIME_SLICE, TX_AUTO_START);
    costar_trace("worker_reset", tx_thread_reset(&worker));
    tx_thread_resume(&worker);
    costar_trace("worker_deleted", tx_thread_delete(&worker));

    tx_thread_create(&sleeper, "sleeper", sleeper_entry, 0, stacks[9], STACK_SIZE, 2, 2, TX_NO_TIME_SLICE,
                     TX_AUTO_START);
    costar_trace("sleeper_terminated", tx_thread_terminate(&sleeper));
    costar_trace("sleeper_deleted", tx_thread_delete(&sleeper));
}

static VOID start(TX_THREAD *thread, CHAR *name, VOID (*entry)(ULONG), ULONG argument, UINT priority, ULONG time_slice)
{
    static UINT started;

    tx_thread_create(thread, name, entry, argument, stacks[started++], STACK_SIZE, priority, priority, time_slice,
                     TX_AUTO_START);
}

VOID tx_application_define(VOID *first_unused_memory)
{
    (VOID) first_unused_memory;
    tx_queue_create(&queue, "queue", TX_1_ULONG, queue_storage, sizeof(queue_storage));
    tx_semaphore_create(&uart_ready, "uart", 0);
    tx_mutex_create(&mutex, "mutex", TX_INHERIT);
    tx_timer_create(&blink, "blink", blink_expired, 7, 5, 10, TX_AUTO_ACTIVATE);

    uart = costar_dev("uart");
    tx_costar_irq_connect((UINT) costar_dev_irq(uart), uart_interrupt);

    start(&manager, "manager", manager_entry, 0, 3, TX_NO_TIME_SLICE);
    start(&consumer, "consumer", consumer_entry, 0, 4, TX_NO_TIME_SLICE);
    start(&producer, "producer", producer_entry, 0, 5, TX_NO_TIME_SLICE);
    start(&echo, "echo", echo_entry, 0, 6, TX_NO_TIME_SLICE);
    start(&high, "high", high_entry, 0, 7, TX_NO_TIME_SLICE);
    start(&low, "low", low_entry, 0, 9, TX_NO_TIME_SLICE);
    start(&spin_a, "spin a", spin_entry, 1, 20, 2);
    start(&spin_b, "spin b", spin_entry, 2, 20, 2);
}

int main(void)
{
    tx_kernel_enter();
    return 0;
}
