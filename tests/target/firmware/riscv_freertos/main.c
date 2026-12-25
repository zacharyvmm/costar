// FreeRTOS with its upstream RISC-V port: queues, delays, a software timer,
// a mutex, time slicing and WFI.  It checks itself, and its output has the
// times, which must be the same on every run.
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "timers.h"

#define UART_DATA (*(volatile uint8_t *)0x10000000)
#define UART_STATUS (*(volatile uint8_t *)0x10000005)
#define FINISHER (*(volatile uint32_t *)0x100000)
#define MTIME (*(volatile uint32_t *)0x0200BFF8)

static void put(char c) {
  while (!(UART_STATUS & 0x20)) {}
  UART_DATA = (uint8_t)c;
}
static void print(const char *text) { while (*text) put(*text++); }
static void print_number(uint32_t value) {
  char digits[10];
  int n = 0;
  do { digits[n++] = (char)('0' + value % 10); value /= 10; } while (value);
  while (n) put(digits[--n]);
}
static void finish(uint32_t status) {
  while (!(UART_STATUS & 0x40)) {}
  FINISHER = status ? status << 16 | 0x3333 : 0x5555;
  for (;;) {}
}
void failed(const char *what, int line) {
  taskDISABLE_INTERRUPTS();
  print("FAILED "); print(what); put(':'); print_number((uint32_t)line); put('\n');
  finish(1);
}
void vApplicationStackOverflowHook(TaskHandle_t task, char *name) { (void)task; failed(name, 0); }
void vApplicationMallocFailedHook(void) { failed("heap", 0); }
void vApplicationIdleHook(void) { __asm__ volatile("wfi"); }

static QueueHandle_t numbers, squares;
static SemaphoreHandle_t mutex, done;
static volatile uint32_t timer_calls, shared, spins[2];

static void producer(void *unused) {
  (void)unused;
  TickType_t wake = xTaskGetTickCount();
  for (uint32_t i = 1; i <= 20; ++i) {
    configASSERT(xQueueSend(numbers, &i, portMAX_DELAY));
    xTaskDelayUntil(&wake, 3);
  }
  vTaskSuspend(NULL);
}
static void squarer(void *unused) {
  (void)unused;
  for (uint32_t value;;) {
    configASSERT(xQueueReceive(numbers, &value, portMAX_DELAY));
    value *= value;
    configASSERT(xQueueSend(squares, &value, portMAX_DELAY));
  }
}
static void collector(void *unused) {
  (void)unused;
  for (uint32_t i = 1, value; i <= 20; ++i) {
    configASSERT(xQueueReceive(squares, &value, 50));
    configASSERT(value == i * i);
    if (i % 5 == 0) {
      print("square "); print_number(value); print(" at tick "); print_number(xTaskGetTickCount());
      print(", mtime "); print_number(MTIME); put('\n');
    }
  }
  xSemaphoreGive(done);
  vTaskSuspend(NULL);
}
static void adder(void *which) {
  for (int i = 0; i < 500; ++i) {
    configASSERT(xSemaphoreTake(mutex, portMAX_DELAY));
    const uint32_t before = shared;
    taskYIELD();
    shared = before + 1;
    xSemaphoreGive(mutex);
  }
  xSemaphoreGive(done);
  const uint32_t index = (uint32_t)which;  // two that never block share the time
  for (;;) ++spins[index];
}
static void on_timer(TimerHandle_t timer) { (void)timer; ++timer_calls; }

static void checker(void *unused) {
  (void)unused;
  const TimerHandle_t timer = xTimerCreate("timer", 10, pdTRUE, NULL, on_timer);
  configASSERT(timer && xTimerStart(timer, 0));
  for (int i = 0; i < 3; ++i) configASSERT(xSemaphoreTake(done, 500));
  configASSERT(shared == 1000);
  const uint32_t before[2] = {spins[0], spins[1]};
  const TickType_t start = xTaskGetTickCount();
  const uint32_t calls = timer_calls;
  vTaskDelay(100);
  configASSERT(xTaskGetTickCount() - start == 100);
  configASSERT(timer_calls - calls == 10);
  const uint32_t ratio = (spins[0] - before[0]) * 100 / (spins[1] - before[1]);
  configASSERT(ratio > 80 && ratio < 125);
  print("done at tick "); print_number(xTaskGetTickCount()); print(", mtime "); print_number(MTIME); put('\n');
  finish(0);
}

int main(void) {
  numbers = xQueueCreate(2, sizeof(uint32_t));
  squares = xQueueCreate(2, sizeof(uint32_t));
  mutex = xSemaphoreCreateMutex();
  done = xSemaphoreCreateCounting(3, 0);
  configASSERT(numbers && squares && mutex && done);
  xTaskCreate(producer, "produce", configMINIMAL_STACK_SIZE, NULL, 2, NULL);
  xTaskCreate(squarer, "square", configMINIMAL_STACK_SIZE, NULL, 3, NULL);
  xTaskCreate(collector, "collect", configMINIMAL_STACK_SIZE, NULL, 2, NULL);
  xTaskCreate(adder, "adder0", configMINIMAL_STACK_SIZE, (void *)0, 1, NULL);
  xTaskCreate(adder, "adder1", configMINIMAL_STACK_SIZE, (void *)1, 1, NULL);
  xTaskCreate(checker, "check", configMINIMAL_STACK_SIZE, NULL, 3, NULL);
  vTaskStartScheduler();
  failed("scheduler", 0);
}
