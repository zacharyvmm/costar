// FreeRTOS with its upstream Cortex-M4F port: switches with and without
// floating-point state, an interrupt that wakes a task, priority inheritance,
// and time.  Prints what doesn't depend on the speed of the machine, and ends
// at tick 1000: a second after the scheduler started.
#include "../programs/start.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "timers.h"

extern uint32_t data_load, data_start, data_end, bss_end;
volatile uint32_t resume;

void failed(const char* file, int line) {
  text(file);
  field("failed", (uint32_t)line);
  end();
  semihosting(0x18, 0);
  for (;;) {}
}

// ── Floating point: every task sees its own registers ───────────────────
static float series(int seed, int terms) {
  float sum = (float)seed, sign = 1;
  for (int n = 0; n < terms; ++n, sign = -sign) sum += sign * (4.0f + (float)seed) / (float)(2 * n + 1);
  return sum;
}
static volatile unsigned rounds[3];
static void float_task(void* argument) {
  const int seed = (int)(intptr_t)argument;
  const float expected = series(seed, 3000);
  for (;;) {
    if (series(seed, 3000) != expected) failed(__FILE__, __LINE__);
    ++rounds[seed];
  }
}

// ── A queue and an interrupt ────────────────────────────────────────────
static QueueHandle_t queue;
static SemaphoreHandle_t from_interrupt;
static volatile unsigned interrupts;
static float interrupt_sum;

static void interrupt(void) {
  BaseType_t woken = pdFALSE;
  ++interrupts;
  interrupt_sum += 0.5f;  // has the hardware stack the interrupted task's registers
  xSemaphoreGiveFromISR(from_interrupt, &woken);
  portYIELD_FROM_ISR(woken);
}

static void producer(void* argument) {
  (void)argument;
  for (uint32_t n = 0;; ++n) {
    xQueueSend(queue, &n, portMAX_DELAY);
    if (n % 16 == 15) ISPR(0) = 1u << 20;
    vTaskDelay(1);
  }
}
static volatile uint32_t received;
static void consumer(void* argument) {
  (void)argument;
  for (;; ++received) {
    uint32_t value;
    xQueueReceive(queue, &value, portMAX_DELAY);
    if (value != received) failed(__FILE__, __LINE__);
  }
}
static volatile unsigned taken;
static void interrupt_task(void* argument) {
  (void)argument;
  for (;; ++taken) xSemaphoreTake(from_interrupt, portMAX_DELAY);
}

static volatile unsigned timer_calls;
static void timer_call(TimerHandle_t timer) {
  (void)timer;
  ++timer_calls;
}

// ── Priority inheritance ────────────────────────────────────────────────
static SemaphoreHandle_t mutex;
static volatile UBaseType_t inherited;
static void holder(void* argument) {
  (void)argument;
  xSemaphoreTake(mutex, portMAX_DELAY);
  vTaskDelay(5);  // the main task waits for the mutex by now
  inherited = uxTaskPriorityGet(NULL);
  xSemaphoreGive(mutex);
  vTaskDelete(NULL);
}

static void main_task(void* argument) {
  (void)argument;
  TickType_t wake = 0;
  xTaskCreate(holder, "holder", 256, NULL, 2, NULL);
  vTaskDelay(2);
  xSemaphoreTake(mutex, portMAX_DELAY);
  text("mutex");
  field("tick", xTaskGetTickCount());
  field("inherited", inherited);
  end();
  for (int n = 1; n <= 4; ++n) {
    xTaskDelayUntil(&wake, 250);
    text("delayed until");
    field("tick", xTaskGetTickCount());
    end();
  }
  text("queue");
  field("in order", received >= 990);
  field("interrupts", interrupts);
  field("taken", taken);
  field("timer", timer_calls);
#if configUSE_TICKLESS_IDLE == 0
  field("float", rounds[0] > 20 && rounds[1] > 20 && rounds[2] > 20);
#endif
  field("sum", (uint32_t)(interrupt_sum * 2));
  end();
  finish();
}

void reset(void) {
  for (uint32_t *to = &data_start, *from = &data_load; to < &data_end;) *to++ = *from++;
  for (uint32_t* to = &data_end; to < &bss_end;) *to++ = 0;
  CPACR |= 0xF << 20;
  SYNC();
  IPR(20) = 0x80;
  ISER(0) = 1u << 20;
  queue = xQueueCreate(4, sizeof(uint32_t));
  from_interrupt = xSemaphoreCreateBinary();
  mutex = xSemaphoreCreateMutex();
#if configUSE_TICKLESS_IDLE == 0
  for (intptr_t seed = 0; seed < 3; ++seed) xTaskCreate(float_task, "float", 256, (void*)seed, 1, NULL);
#else
  (void)float_task;
#endif
  xTaskCreate(producer, "send", 256, NULL, 2, NULL);
  xTaskCreate(consumer, "receive", 256, NULL, 3, NULL);
  xTaskCreate(interrupt_task, "irq", 256, NULL, 5, NULL);
  xTaskCreate(main_task, "main", 256, NULL, 4, NULL);
  xTimerStart(xTimerCreate("timer", 10, pdTRUE, NULL, timer_call), 0);
  vTaskStartScheduler();
  failed(__FILE__, __LINE__);
}

static void fault(void) { failed("fault", (int)READ(ipsr)); }

void SVC_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);
extern char stack_top[];
__attribute__((section(".vectors"), used)) static const void* const vectors[16 + 32] = {
    stack_top, reset, fault, fault, fault, fault, fault, 0, 0, 0, 0, SVC_Handler, 0, 0, PendSV_Handler, SysTick_Handler,
    [16 + 20] = interrupt,
};
