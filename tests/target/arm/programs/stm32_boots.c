// Firmware for a NUCLEO-F401RE (RM0368), without a library.  Keeps a list of
// its boots in the last sector of flash, and says which one this is on USART1.
// Whatever comes back there goes to the console, USART2; the LED changes at
// each end of a line.  The button resets the chip.
#include <stdint.h>

#define REG(address) (*(volatile uint32_t*)(address))
#define RCC_AHB1ENR REG(0x40023830)
#define RCC_APB1ENR REG(0x40023840)
#define RCC_APB2ENR REG(0x40023844)
#define FLASH_KEYR REG(0x40023C04)
#define FLASH_SR REG(0x40023C0C)
#define FLASH_CR REG(0x40023C10)
#define GPIOA_MODER REG(0x40020000)
#define GPIOA_ODR REG(0x40020014)
#define GPIOA_AFRL REG(0x40020020)
#define GPIOA_AFRH REG(0x40020024)
#define SYSCFG_EXTICR4 REG(0x40013814)
#define EXTI_IMR REG(0x40013C00)
#define EXTI_FTSR REG(0x40013C0C)
#define EXTI_PR REG(0x40013C14)
#define USART1 0x40011000
#define USART2 0x40004400
#define USART_SR(usart) REG((usart) + 0x00)
#define USART_DR(usart) REG((usart) + 0x04)
#define USART_BRR(usart) REG((usart) + 0x08)
#define USART_CR1(usart) REG((usart) + 0x0C)
#define NVIC_ISER(n) REG(0xE000E100 + 4 * (n))
#define SCB_AIRCR REG(0xE000ED0C)

enum { USART1_IRQ = 37, EXTI15_10_IRQ = 40, LED = 1 << 5, BUTTON = 1 << 13, LOG_WORDS = 0x20000 / 4 };

#define BOOT_LOG ((volatile uint32_t*)0x08060000)

static void send(uint32_t usart, char c) {
  while ((USART_SR(usart) & 1 << 7) == 0) {}
  USART_DR(usart) = (uint8_t)c;
}

static void usart1_interrupt(void) {
  if ((USART_SR(USART1) & 1 << 5) == 0) return;
  const char c = (char)USART_DR(USART1);
  send(USART2, c);
  if (c == '\n') GPIOA_ODR ^= LED;
}

static void button_interrupt(void) {
  EXTI_PR = BUTTON;
  SCB_AIRCR = 0x05FA0004;  // SYSRESETREQ
}

// Which boot this is, from 1: the first erased word of the log takes it.
static uint32_t count_boot(void) {
  uint32_t boot = 0;
  while (boot < LOG_WORDS - 1 && BOOT_LOG[boot] != 0xFFFFFFFF) ++boot;
  FLASH_KEYR = 0x45670123;
  FLASH_KEYR = 0xCDEF89AB;
  FLASH_CR = 2 << 8 | 1;  // program, by words
  BOOT_LOG[boot] = boot + 1;
  while ((FLASH_SR & 1 << 16) != 0) {}
  FLASH_CR = 1u << 31;
  return BOOT_LOG[boot];
}

static void start_usart(uint32_t usart) {
  USART_BRR(usart) = 139;  // 115200 baud from the 16 MHz oscillator
  USART_CR1(usart) = 1 << 13 | 1 << 5 | 1 << 3 | 1 << 2;
}

int main(void) {
  RCC_AHB1ENR |= 1 << 0 | 1 << 2;    // GPIOA, GPIOC
  RCC_APB1ENR |= 1 << 17;            // USART2
  RCC_APB2ENR |= 1 << 4 | 1 << 14;   // USART1, SYSCFG
  GPIOA_AFRL |= 0x7700;              // PA2, PA3: USART2
  GPIOA_AFRH |= 0x0770;              // PA9, PA10: USART1
  GPIOA_MODER |= 2 << 4 | 2 << 6 | 1 << 10 | 2 << 18 | 2 << 20;
  SYSCFG_EXTICR4 = 2 << 4;           // PC13
  EXTI_FTSR = BUTTON;
  EXTI_IMR = BUTTON;
  start_usart(USART1);
  start_usart(USART2);
  NVIC_ISER(1) = 1 << (USART1_IRQ - 32) | 1 << (EXTI15_10_IRQ - 32);

  const uint32_t boot = count_boot();
  for (const char* c = "boot "; *c != 0; ++c) send(USART1, *c);
  send(USART1, (char)('0' + boot % 10));
  send(USART1, '\n');
  for (;;) __asm__ volatile("wfi");
}

extern uint32_t data_load[], data_start[], data_end[], bss_end[], stack_top[];

__attribute__((noreturn)) void reset(void) {
  const uint32_t* from = data_load;
  for (uint32_t* to = data_start; to < data_end;) *to++ = *from++;
  for (uint32_t* to = data_end; to < bss_end;) *to++ = 0;
  main();
  for (;;) {}
}

static void unexpected(void) {
  for (;;) __asm__ volatile("bkpt #0");
}

__attribute__((section(".vectors"), used)) static void (*const vectors[16 + 85])(void) = {
    [0] = (void (*)(void))stack_top,
    [1] = reset,
    [2 ... 15] = unexpected,
    [16 + USART1_IRQ] = usart1_interrupt,
    [16 + EXTI15_10_IRQ] = button_interrupt,
};
