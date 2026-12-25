// ThreadX, with its own Cortex-M4 port, on ST's STM32F4 Discovery: threads, a
// queue, a mutex that is inherited, time slices and an application timer,
// checked, with the results on USART2.
#include <stdio.h>

#include "stm32f4xx.h"
#include "tx_api.h"

enum { kStack = 1024 };
static TX_THREAD producer, consumer, judge, sliced[2];
static UCHAR stacks[5][kStack] __attribute__((aligned(8)));
static ULONG slots[4];
static TX_QUEUE queue;
static TX_MUTEX console;
static TX_EVENT_FLAGS_GROUP done;
static TX_TIMER timer;
static ULONG timer_calls;
static volatile ULONG loops[2];

static void put(const char *text) {
  for (; *text != '\0'; ++text) {
    while ((USART2->SR & USART_SR_TXE) == 0) {
    }
    USART2->DR = (uint8_t)*text;
  }
}

static void say(const char *who, ULONG value) {
  char line[64];
  tx_mutex_get(&console, TX_WAIT_FOREVER);
  snprintf(line, sizeof line, "%4lu ticks %s %lu\r\n", tx_time_get(), who, value);
  put(line);
  tx_mutex_put(&console);
}

static VOID on_timer(ULONG input) {
  (void)input;
  ++timer_calls;
}

static VOID produce(ULONG input) {
  (void)input;
  for (ULONG n = 1; n <= 10; ++n) {
    tx_queue_send(&queue, &n, TX_WAIT_FOREVER);
    tx_thread_sleep(2);
  }
  tx_event_flags_set(&done, 1, TX_OR);
}

static VOID consume(ULONG input) {
  (void)input;
  ULONG sum = 0, n;
  while (tx_queue_receive(&queue, &n, 10) == TX_SUCCESS) {
    sum += n * n;
    say("consumed", n);
  }
  say("sum of squares", sum);
  tx_event_flags_set(&done, 2, TX_OR);
}

// Two of these share a priority and run only by turns.
static VOID spin(ULONG input) {
  for (;;) ++loops[input];
}

static VOID check(ULONG input) {
  (void)input;
  ULONG flags = 0;
  tx_event_flags_get(&done, 3, TX_AND, &flags, 200);
  tx_timer_deactivate(&timer);
  say("timer calls", timer_calls);
  const ULONG less = loops[0] < loops[1] ? loops[0] : loops[1], more = loops[0] + loops[1] - less;
  const int fair = less != 0 && more / less < 2;
  say("both spinning threads had their turns", (ULONG)fair);
  put(flags == 3 && fair && timer_calls >= 9 && timer_calls <= 11 ? "ThreadX PASSED\r\n" : "ThreadX FAILED\r\n");
}

VOID tx_application_define(VOID *first_unused_memory) {
  (void)first_unused_memory;
  // The port starts SysTick for a 6 MHz clock; this board runs at 16 MHz.
  SysTick->LOAD = SystemCoreClock / TX_TIMER_TICKS_PER_SECOND - 1;
  tx_mutex_create(&console, "console", TX_INHERIT);
  tx_queue_create(&queue, "queue", TX_1_ULONG, slots, sizeof slots);
  tx_event_flags_create(&done, "done");
  tx_timer_create(&timer, "timer", on_timer, 0, 3, 3, TX_AUTO_ACTIVATE);
  tx_thread_create(&producer, "producer", produce, 0, stacks[0], kStack, 10, 10, TX_NO_TIME_SLICE, TX_AUTO_START);
  tx_thread_create(&consumer, "consumer", consume, 0, stacks[1], kStack, 8, 8, TX_NO_TIME_SLICE, TX_AUTO_START);
  tx_thread_create(&judge, "judge", check, 0, stacks[2], kStack, 5, 5, TX_NO_TIME_SLICE, TX_AUTO_START);
  tx_thread_create(&sliced[0], "spin 0", spin, 0, stacks[3], kStack, 20, 20, 1, TX_AUTO_START);
  tx_thread_create(&sliced[1], "spin 1", spin, 1, stacks[4], kStack, 20, 20, 1, TX_AUTO_START);
}

int main(void) {
  SystemCoreClockUpdate();
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
  RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
  GPIOA->MODER |= GPIO_MODER_MODER2_1;
  GPIOA->AFR[0] |= 7u << GPIO_AFRL_AFSEL2_Pos;
  USART2->BRR = (SystemCoreClock + 57600) / 115200;
  USART2->CR1 = USART_CR1_UE | USART_CR1_TE;
  put("ThreadX on STM32F407\r\n");
  tx_kernel_enter();
}
