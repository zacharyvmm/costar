// CMSIS-RTX5 on Nordic's nRF52840 DK: threads, a message queue, a mutex that is
// inherited, a timer and event flags, checked, with the results on UART0.
#include <stdio.h>

#include "cmsis_os2.h"
#include "nrf.h"

static osMutexId_t console;
static osMessageQueueId_t queue;
static osEventFlagsId_t done;
static uint32_t timer_calls;

static void put(const char *text) {
  for (; *text != '\0'; ++text) {
    NRF_UART0->EVENTS_TXDRDY = 0;
    NRF_UART0->TXD = (uint8_t)*text;
    while (NRF_UART0->EVENTS_TXDRDY == 0) {
    }
  }
}

static void say(const char *who, uint32_t value) {
  char line[64];
  osMutexAcquire(console, osWaitForever);
  snprintf(line, sizeof line, "%5lu ms %s %lu\r\n", (unsigned long)osKernelGetTickCount(), who, (unsigned long)value);
  put(line);
  osMutexRelease(console);
}

static void on_timer(void *argument) {
  (void)argument;
  ++timer_calls;
}

static void producer(void *argument) {
  (void)argument;
  for (uint32_t n = 1; n <= 10; ++n) {
    osMessageQueuePut(queue, &n, 0, osWaitForever);
    osDelay(20);
  }
  osEventFlagsSet(done, 1);
}

static void consumer(void *argument) {
  (void)argument;
  uint32_t sum = 0, n;
  while (osMessageQueueGet(queue, &n, NULL, 100) == osOK) {
    sum += n * n;
    say("consumed", n);
  }
  say("sum of squares", sum);
  osEventFlagsSet(done, 2);
}

// Never waits, so the others run only because they have a higher priority.
static void busy(void *argument) {
  (void)argument;
  volatile uint32_t loops = 0;
  for (;;) ++loops;
}

static void judge(void *argument) {
  (void)argument;
  const osTimerId_t timer = osTimerNew(on_timer, osTimerPeriodic, NULL, NULL);
  osTimerStart(timer, 25);
  const uint32_t flags = osEventFlagsWait(done, 3, osFlagsWaitAll, 2000);
  osTimerStop(timer);
  say("timer calls", timer_calls);
  put(flags == 3 && timer_calls >= 11 && timer_calls <= 13 ? "RTX5 PASSED\r\n" : "RTX5 FAILED\r\n");
  osThreadExit();
}

int main(void) {
  SystemCoreClockUpdate();
  NRF_P0->OUTSET = 1u << 6;
  NRF_P0->DIRSET = 1u << 6;
  NRF_UART0->PSEL.TXD = 6;
  NRF_UART0->BAUDRATE = UART_BAUDRATE_BAUDRATE_Baud115200;
  NRF_UART0->ENABLE = UART_ENABLE_ENABLE_Enabled;
  NRF_UART0->TASKS_STARTTX = 1;

  osKernelInitialize();
  osVersion_t version;
  char kernel[32], line[64];
  osKernelGetInfo(&version, kernel, sizeof kernel);
  snprintf(line, sizeof line, "%.*s on nRF52840\r\n", (int)sizeof kernel, kernel);
  put(line);
  const osMutexAttr_t inherited = {.attr_bits = osMutexPrioInherit};
  console = osMutexNew(&inherited);
  queue = osMessageQueueNew(4, sizeof(uint32_t), NULL);
  done = osEventFlagsNew(NULL);
  osThreadNew(producer, NULL, &(osThreadAttr_t){.stack_size = 1024, .priority = osPriorityNormal});
  osThreadNew(consumer, NULL, &(osThreadAttr_t){.stack_size = 1024, .priority = osPriorityAboveNormal});
  osThreadNew(judge, NULL, &(osThreadAttr_t){.stack_size = 1024, .priority = osPriorityHigh});
  osThreadNew(busy, NULL, &(osThreadAttr_t){.stack_size = 512, .priority = osPriorityLow});
  osKernelStart();
  return 0;
}
