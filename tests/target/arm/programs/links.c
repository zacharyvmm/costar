// Firmware for two boards that are joined by SPI, a UART or I2C, without a
// library: for a Raspberry Pi Pico (RP2040 datasheet), with the register accesses
// of the Pico SDK's calls, with -DSTM32 for a NUCLEO-F401RE (RM0368), with -DSTM32G
// for a NUCLEO-G071RB and a NUCLEO-G474RE (RM0444, RM0440), of which the same image
// finds out which one it is on, with -DSTM32F7 for a NUCLEO-F767ZI (RM0410), and with
// -DSTM32H7 for a NUCLEO-H743ZI (RM0433).
//
// `config` says which end of which link it is; the test puts that into the image.
// What has come over the link goes to the console, in hex (UART1, USART2 or USART3).
#include <stdint.h>

#define REG(address) (*(volatile uint32_t*)(address))

enum What { SPI_MASTER, SPI_SLAVE, UART_SENDS, UART_RECEIVES, I2C_MASTER, I2C_SLAVE };

struct Config {
  uint32_t magic, what, hz, count, dma, delay_us;
};
// In flash; volatile, as it isn't what it was compiled with.
__attribute__((section(".rodata.config"))) static const volatile struct Config config = {.magic = 0x4B4E494C};

#define MOST 64
#define ADDRESS 0x17u
#define FROM_MASTER(i) ((uint8_t)((i) * 5 + 1))
#define FROM_SLAVE(i) ((uint8_t)(0xFF - (i) * 3))

static uint8_t out[MOST];
static uint16_t in[MOST];

// Each chip's half defines these.
static void start(void);
static void console(char c);
static void wait_us(uint32_t us);
static void spi_start(int slave);
static void spi_exchange(void);          // out, and what comes into in
static void uart_start(void);
static void uart_send(uint32_t count);   // out, and waits until the line is idle
static void uart_break(void);
static void uart_receive(void);          // into in, with what was wrong in bits 8 and up
static void i2c_start_master(void);
enum { STOPS, KEEPS_BUS, GOES_ON };  // after a write; GOES_ON: and the next one has no start of its own
static int i2c_write(uint32_t address, const uint8_t* data, uint32_t count, int then);  // 0: refused
static void i2c_read(uint32_t address, uint32_t count);
static void i2c_serve(void);             // a memory, until it has been read

static void number(uint32_t value) {
  int shift = 28;
  while (shift > 0 && value >> shift == 0) shift -= 4;
  for (; shift >= 0; shift -= 4) console("0123456789abcdef"[value >> shift & 15]);
  console(' ');
}

int main(void) {
  start();
  const uint32_t what = config.what, count = config.count;
  const int leads = what == SPI_MASTER || what == UART_SENDS || what == I2C_MASTER;
  for (uint32_t i = 0; i < count; ++i) out[i] = leads ? FROM_MASTER(i) : FROM_SLAVE(i);
  if (what == SPI_MASTER || what == SPI_SLAVE) {
    spi_start(what == SPI_SLAVE);
    if (leads) wait_us(config.delay_us);
    spi_exchange();
  } else if (what == UART_SENDS) {
    uart_start();
    wait_us(config.delay_us);
    uart_send(count / 2);
    uart_break();
    uart_send(count / 2);
  } else if (what == UART_RECEIVES) {
    uart_start();
    uart_receive();
  } else if (what == I2C_MASTER) {
    i2c_start_master();
    wait_us(config.delay_us);
    number((uint32_t)i2c_write(ADDRESS + 1, out, 1, STOPS));  // nobody has it
    int taken = i2c_write(ADDRESS, out, 1, GOES_ON);  // where to, and what
    if (taken) taken = i2c_write(ADDRESS, out + 1, count - 1, STOPS);
    number((uint32_t)taken);
    number((uint32_t)i2c_write(ADDRESS, out, 1, KEEPS_BUS));  // where from
    i2c_read(ADDRESS, count - 1);
    in[count - 1] = 0;
  } else {
    i2c_serve();
  }
  for (uint32_t i = 0; i < count; ++i) number(in[i]);
  for (const char* c = "done\n"; *c != 0; ++c) console(*c);
  for (;;) __asm__ volatile("wfi");
}

extern uint32_t data_load[], data_start[], data_end[], bss_end[];

__attribute__((noreturn, used)) void reset(void) {
  const uint32_t* from = data_load;
  for (uint32_t* to = data_start; to < data_end;) *to++ = *from++;
  for (uint32_t* to = data_end; to < bss_end;) *to++ = 0;
  main();
  for (;;) {}
}

static void unexpected(void) {
  for (;;) __asm__ volatile("bkpt #0");
}

#if !defined(STM32) && !defined(STM32G) && !defined(STM32F7) && !defined(STM32H7)

// ── The Pico ──────────────────────────────────────────────────────────

#define CLOCKS 0x40008000u
#define RESETS 0x4000c000u
#define XOSC 0x40024000u
#define PLL_SYS 0x40028000u
#define UART0 0x40034000u
#define UART1 0x40038000u
#define SPI0 0x4003c000u
#define I2C0 0x40044000u
#define TIMER 0x40054000u
#define WATCHDOG 0x40058000u
#define DMA 0x50000000u
#define SET(address) REG((address) + 0x2000u)
#define CLEAR(address) REG((address) + 0x3000u)
#define CLK 125000000u

__attribute__((naked, section(".boot2"))) void second_stage(void) {
  __asm__ volatile(
      "ldr r3, =0x18000000\n"
      "movs r1, #0\n str r1, [r3, #8]\n"
      "movs r1, #4\n str r1, [r3, #0x14]\n"
      "ldr r1, =0x001f0300\n str r1, [r3]\n"
      "ldr r1, =0x03000218\n ldr r0, =0x180000f4\n str r1, [r0]\n"
      "movs r1, #0\n str r1, [r3, #4]\n"
      "movs r1, #1\n str r1, [r3, #0x10]\n str r1, [r3, #8]\n"
      "ldr r0, =0x10000100\n ldr r1, =0xe000ed08\n str r0, [r1]\n"
      "ldmia r0, {r0, r1}\n msr msp, r0\n bx r1\n"
      ".ltorg\n"
      ".org 252\n"
      ".word 0xc4c5c5c4\n");  // rp2040_checksum.py puts the checksum here
}

static void wait_us(uint32_t us) {
  const uint32_t from = REG(TIMER + 0x28);
  while (REG(TIMER + 0x28) - from < us) {}
}

// uart_init(): 8 bits, no parity, with FIFOs and DMA.
static void uart_init(uint32_t uart, uint32_t baud) {
  const uint32_t divisor = 8 * CLK / baud + 1;
  REG(uart + 0x24) = divisor >> 7;
  REG(uart + 0x28) = (divisor & 0x7F) >> 1;
  REG(uart + 0x2C) = 3 << 5 | 1 << 4;
  REG(uart + 0x30) = 1 | 1 << 8 | 1 << 9;
  REG(uart + 0x48) = 3;
}

static void start(void) {
  REG(RESETS) = 0;
  REG(XOSC) = 0xFABAA0;
  while ((REG(XOSC + 4) & 1u << 31) == 0) {}
  REG(CLOCKS + 0x30) = 2;  // clk_ref: the crystal
  REG(PLL_SYS + 8) = 125;  // 1500 MHz, by 6 and 2
  REG(PLL_SYS + 4) = 0;
  REG(PLL_SYS + 12) = 6 << 16 | 2 << 12;
  while ((REG(PLL_SYS) & 1u << 31) == 0) {}
  REG(CLOCKS + 0x3C) = 1;  // clk_sys: the PLL
  REG(CLOCKS + 0x48) = 1 << 11;  // clk_peri: clk_sys
  REG(WATCHDOG + 0x2C) = 1 << 9 | 12;  // a tick each microsecond
  uart_init(UART1, 1000000);
}

static void console(char c) {
  while ((REG(UART1 + 0x18) & 1 << 5) != 0) {}
  REG(UART1) = (uint8_t)c;
}

// ── DMA: channel 0 sends, 1 receives ──

static void dma_start(unsigned channel, uint32_t from, uint32_t to, uint32_t count, uint32_t control) {
  const uint32_t base = DMA + 0x40 * channel;
  REG(base) = from;
  REG(base + 4) = to;
  REG(base + 8) = count;
  REG(base + 12) = 1 | channel << 11 | control;
}
static void dma_wait(unsigned channel) {
  while ((REG(DMA + 0x40 * channel + 12) & 1u << 24) != 0) {}
}
enum { HALVES = 1 << 2, FROM_MEMORY = 1 << 4, TO_MEMORY = 1 << 5 };
#define DREQ(n) ((uint32_t)(n) << 15)

// ── SPI ──

static void spi_start(int slave) {
  // spi_set_baudrate(): the fastest that isn't faster.
  uint32_t prescale = 2, divisor = 256;
  while (CLK >= (prescale + 2) * 256 * config.hz) prescale += 2;
  while (divisor > 1 && CLK / (prescale * (divisor - 1)) <= config.hz) --divisor;
  REG(SPI0 + 0x10) = prescale;
  REG(SPI0) = (divisor - 1) << 8 | 7;
  REG(SPI0 + 0x24) = 3;
  SET(SPI0 + 4) = 2;
  if (slave) {  // spi_set_slave()
    CLEAR(SPI0 + 4) = 2;
    SET(SPI0 + 4) = 4;
    SET(SPI0 + 4) = 2;
  }
}

static void spi_exchange(void) {
  const uint32_t count = config.count;
  if (config.dma) {
    dma_start(1, SPI0 + 8, (uint32_t)in, count, HALVES | TO_MEMORY | DREQ(17));
    dma_start(0, (uint32_t)out, SPI0 + 8, count, FROM_MEMORY | DREQ(16));
    dma_wait(1);
    return;
  }
  uint32_t sent = 0, received = 0;  // spi_write_read_blocking()
  while (sent < count || received < count) {
    if (sent < count && (REG(SPI0 + 12) & 2) != 0 && sent < received + 8) REG(SPI0 + 8) = out[sent++];
    if (received < count && (REG(SPI0 + 12) & 4) != 0) in[received++] = (uint16_t)REG(SPI0 + 8);
  }
}

// ── UART ──

static void uart_start(void) { uart_init(UART0, config.hz); }

static void uart_send(uint32_t count) {
  if (config.dma) {
    dma_start(0, (uint32_t)out, UART0, count, FROM_MEMORY | DREQ(20));
    dma_wait(0);
  } else {
    for (uint32_t i = 0; i < count; ++i) {
      while ((REG(UART0 + 0x18) & 1 << 5) != 0) {}
      REG(UART0) = out[i];
    }
  }
  while ((REG(UART0 + 0x18) & 1 << 3) != 0) {}
}

// uart_set_break(), which turns the UART off to change UARTLCR_H and waits for two bytes' time.
static void uart_set_break(int on) {
  const uint32_t control = REG(UART0 + 0x30);
  CLEAR(UART0 + 0x30) = 1 | 1 << 8 | 1 << 9;
  wait_us(15000000 / config.hz + 1);
  const uint32_t line = REG(UART0 + 0x2C) & ~1u;
  REG(UART0 + 0x2C) = line | (on ? 1 : 0);
  REG(UART0 + 0x30) = control;
}
// As MicroPython's UART.sendbreak() does it.
static void uart_break(void) {
  uart_set_break(1);
  wait_us(13000000 / config.hz + 1);
  uart_set_break(0);
}

static void uart_receive(void) {
  if (config.dma) {
    dma_start(1, UART0, (uint32_t)in, config.count, HALVES | TO_MEMORY | DREQ(21));
    dma_wait(1);
    return;
  }
  for (uint32_t i = 0; i < config.count; ++i) {
    while ((REG(UART0 + 0x18) & 1 << 4) != 0) {}
    in[i] = (uint16_t)REG(UART0);
  }
}

// ── I2C ──

static void i2c_init(void) {
  REG(I2C0 + 0x6C) = 0;
  REG(I2C0) = 2 << 1 | 1 | 1 << 6 | 1 << 5 | 1 << 8;
  REG(I2C0 + 0x38) = REG(I2C0 + 0x3C) = 0;
  REG(I2C0 + 0x88) = 3;
  const uint32_t period = (CLK + config.hz / 2) / config.hz, low = period * 3 / 5, high = period - low;
  REG(I2C0 + 0x1C) = high;
  REG(I2C0 + 0x20) = low;
  REG(I2C0 + 0xA0) = low < 16 ? 1 : low / 16;
  REG(I2C0 + 0x7C) = CLK * 3 / 10000000 + 1;
  REG(I2C0 + 0x6C) = 1;
}
static void i2c_start_master(void) { i2c_init(); }

static int starts_again;

// Each call of the SDK begins with this, while an earlier one keeps the bus too.
static void i2c_target(uint32_t address) {
  REG(I2C0 + 0x6C) = 0;
  REG(I2C0 + 4) = address;
  REG(I2C0 + 0x6C) = 1;
}

// i2c_write_blocking() and i2c_write_burst_blocking().
static int i2c_write(uint32_t address, const uint8_t* data, uint32_t count, int then) {
  static uint16_t commands[MOST];
  const int stops = then == STOPS;
  i2c_target(address);
  for (uint32_t i = 0; i < count; ++i) {
    const uint32_t restart = i == 0 && starts_again, stop = i == count - 1 && stops;
    commands[i] = (uint16_t)(restart << 10 | stop << 9 | data[i]);
  }
  if (config.dma) {
    dma_start(0, (uint32_t)commands, I2C0 + 0x10, count, HALVES | FROM_MEMORY | DREQ(32));
    while ((REG(DMA + 12) & 1u << 24) != 0 && (REG(I2C0 + 0x34) & 1 << 6) == 0) {}
    while ((REG(I2C0 + 0x34) & (1 << 4 | 1 << 6)) == 0) {}
    if (REG(I2C0 + 0x80) != 0) REG(DMA + 0x444) = 1;
  }
  starts_again = then == KEEPS_BUS;
  int refused = REG(I2C0 + 0x80) != 0;
  for (uint32_t i = 0; i < count && !refused && !config.dma; ++i) {
    REG(I2C0 + 0x10) = commands[i];
    while ((REG(I2C0 + 0x34) & 1 << 4) == 0) {}
    refused = REG(I2C0 + 0x80) != 0;
  }
  if (refused || stops) {
    while ((REG(I2C0 + 0x34) & 1 << 9) == 0) {}
    (void)REG(I2C0 + 0x60);
  }
  if (refused) (void)REG(I2C0 + 0x54);
  return !refused;
}

// i2c_read_blocking().
static void i2c_read(uint32_t address, uint32_t count) {
  static uint16_t commands[MOST];
  i2c_target(address);
  for (uint32_t i = 0; i < count; ++i) commands[i] = 1 << 8;
  if (starts_again) commands[0] |= 1 << 10;
  commands[count - 1] |= 1 << 9;
  starts_again = 0;
  if (config.dma) {
    dma_start(1, I2C0 + 0x10, (uint32_t)in, count, HALVES | TO_MEMORY | DREQ(33));
    dma_start(0, (uint32_t)commands, I2C0 + 0x10, count, HALVES | FROM_MEMORY | DREQ(32));
    dma_wait(1);
    return;
  }
  for (uint32_t i = 0; i < count; ++i) {
    REG(I2C0 + 0x10) = commands[i];
    while (REG(I2C0 + 0x78) == 0) {}
    in[i] = (uint16_t)(REG(I2C0 + 0x10) & 0xFF);
  }
}

// i2c_set_slave_mode(), and what pico_i2c_slave does in its interrupt.
static void i2c_serve(void) {
  i2c_init();
  REG(I2C0 + 0x6C) = 0;
  REG(I2C0) = 1 << 9 | 1 << 7 | 1 << 5 | 2 << 1;
  REG(I2C0 + 8) = ADDRESS;
  REG(I2C0 + 0x6C) = 1;
  REG(I2C0 + 0x30) = 1 << 2 | 1 << 5 | 1 << 6 | 1 << 9 | 1 << 10;
  uint32_t at = 0, given = 0, addressed = 0, received = 0;
  for (;;) {
    const uint32_t status = REG(I2C0 + 0x2C);
    if ((status & 1 << 6) != 0) (void)REG(I2C0 + 0x54);
    if ((status & 1 << 10) != 0) (void)REG(I2C0 + 0x64);
    if ((status & 1 << 9) != 0) (void)REG(I2C0 + 0x60);
    if ((status & (1 << 6 | 1 << 9 | 1 << 10)) != 0) {
      addressed = 0;
      if ((status & 1 << 9) != 0 && given != 0) break;
    }
    if ((status & 1 << 2) != 0) {
      const uint32_t byte = REG(I2C0 + 0x10) & 0xFF;
      ++received;
      if (!addressed) {
        at = byte;
        addressed = 1;
      } else {
        in[at++ % MOST] = (uint16_t)byte;
      }
    }
    if ((status & 1 << 5) != 0) {
      (void)REG(I2C0 + 0x50);
      REG(I2C0 + 0x10) = in[at++ % MOST];
      ++given;
    }
  }
  number(received);
  number(given);
}

__attribute__((section(".vectors"), used)) static void (*const vectors[16 + 32])(void) = {
    [0] = (void (*)(void))0x20042000,
    [1] = reset,
    [2 ... 47] = unexpected,
};

#else

// ── The STM32s, on their internal oscillator ──────────────────────────

#define SYSTICK 0xE000E010u
#ifdef STM32H7
#define CLK 64000000u
#else
#define CLK 16000000u
#endif

static void wait_us(uint32_t us) {
  REG(SYSTICK + 4) = CLK / 1000000 - 1;
  REG(SYSTICK + 8) = 0;
  REG(SYSTICK) = 5;
  while (us > 0) {
    if ((REG(SYSTICK) & 1 << 16) != 0) --us;
  }
}

#ifdef STM32

// ── The STM32F401 ──

#define RCC 0x40023800u
#define GPIOA 0x40020000u
#define GPIOB 0x40020400u
#define SPI1 0x40013000u
#define USART1 0x40011000u
#define USART2 0x40004400u
#define I2C1 0x40005400u
#define DMA2 0x40026400u

static void start(void) {
  REG(RCC + 0x30) |= 1 << 0 | 1 << 1 | 1 << 22;   // GPIOA, GPIOB, DMA2
  REG(RCC + 0x40) |= 1 << 17 | 1 << 21;           // USART2, I2C1
  REG(RCC + 0x44) |= 1 << 4 | 1 << 12;            // USART1, SPI1
  REG(GPIOA) = (REG(GPIOA) & ~0x003CFCF0u) | 2 << 4 | 2 << 6 | 0xA800 | 2 << 18 | 2 << 20;
  REG(GPIOA + 0x20) = 0x55507700;                 // PA2, 3: USART2; PA5 to 7: SPI1
  REG(GPIOA + 0x24) = 0x00000770;                 // PA9, 10: USART1
  REG(GPIOB + 0x14) = 1 << 6;                     // PB6: SPI1's chip select
  REG(GPIOB) = (REG(GPIOB) & ~0xF3000u) | 0xA1000;
  REG(GPIOB + 4) |= 3 << 8;
  REG(GPIOB + 0x24) = 0x44;                       // PB8, 9: I2C1
  REG(USART2 + 8) = 16;                           // 1 Mbaud
  REG(USART2 + 12) = 1 << 13 | 1 << 3;
}

static void console(char c) {
  while ((REG(USART2) & 1 << 7) == 0) {}
  REG(USART2 + 4) = (uint8_t)c;
}

// ── DMA2: stream 3 sends on SPI1 and 2 receives, both on channel 3 ──

static void dma_start(unsigned stream, uint32_t part, uint32_t memory, uint32_t count, uint32_t control) {
  const uint32_t base = DMA2 + 0x10 + 0x18 * stream;
  REG(base + 8) = part;
  REG(base + 12) = memory;
  REG(base + 4) = count;
  REG(base) = 3 << 25 | 1 << 10 | control | 1;
}

// ── SPI ──

static void spi_start(int slave) {
  uint32_t divider = 0;
  while (CLK / (2u << divider) > config.hz) ++divider;
  REG(SPI1) = 1 << 9 | (slave ? 0 : 1 << 8 | 1 << 2) | divider << 3;  // software chip select
  if (config.dma) {
    REG(SPI1 + 4) = 3;
    dma_start(2, SPI1 + 12, (uint32_t)in, config.count, 1 << 13);
    dma_start(3, SPI1 + 12, (uint32_t)out, config.count, 1 << 6);
  }
  if (slave || !config.dma) REG(SPI1) |= 1 << 6;
}

static void spi_exchange(void) {
  const uint32_t count = config.count;
  REG(GPIOB + 0x14) = 0;
  if (config.dma) {
    REG(SPI1) |= 1 << 6;
    while ((REG(DMA2) & 1 << 21) == 0) {}
    const uint8_t* bytes = (const uint8_t*)in;
    for (uint32_t i = count; i-- > 0;) in[i] = bytes[i];
    return;
  }
  uint32_t sent = 0, received = 0;
  while (received < count) {
    if (sent < count && sent <= received + 1 && (REG(SPI1 + 8) & 2) != 0) REG(SPI1 + 12) = out[sent++];
    if ((REG(SPI1 + 8) & 1) != 0) in[received++] = (uint16_t)REG(SPI1 + 12);
  }
}

// ── USART ──

static void uart_start(void) {
  REG(USART1 + 8) = (CLK + config.hz / 2) / config.hz;
  REG(USART1 + 0x10) = 1 << 14 | 1 << 5;  // LIN, and a break has 11 bits
  REG(USART1 + 12) = 1 << 13 | 1 << 3 | 1 << 2;
}
static void uart_send(uint32_t count) {
  for (uint32_t i = 0; i < count; ++i) {
    while ((REG(USART1) & 1 << 7) == 0) {}
    REG(USART1 + 4) = out[i];
  }
  while ((REG(USART1) & 1 << 6) == 0) {}
}
static void uart_break(void) {
  REG(USART1 + 12) |= 1;
  while ((REG(USART1 + 12) & 1) != 0) {}
}
static void uart_receive(void) {
  for (uint32_t i = 0; i < config.count; ++i) {
    uint32_t status;
    do status = REG(USART1);
    while ((status & 1 << 5) == 0);
    in[i] = (uint16_t)(((status & 0xF) | (status >> 4 & 0x10)) << 8 | REG(USART1 + 4));  // PE to ORE, and LBD
    REG(USART1) = ~(1u << 8);
  }
}

// ── I2C ──

static void i2c_start(void) {
  REG(I2C1 + 4) = CLK / 1000000;
  const uint32_t hz = config.hz;
  REG(I2C1 + 0x1C) = hz > 100000 ? 1u << 15 | (CLK + 3 * hz - 1) / (3 * hz) : CLK / (2 * hz);
  REG(I2C1 + 0x20) = CLK / 1000000 + 1;
  REG(I2C1) = 1;
}
static void i2c_start_master(void) { i2c_start(); }

static int i2c_address(uint32_t byte) {
  REG(I2C1) |= 1 << 8;
  while ((REG(I2C1 + 0x14) & 1) == 0) {}
  REG(I2C1 + 0x10) = byte;
  uint32_t status;
  do status = REG(I2C1 + 0x14);
  while ((status & (1 << 1 | 1 << 10)) == 0);
  if ((status & 1 << 1) != 0) return 1;
  REG(I2C1 + 0x14) = ~(1u << 10);
  REG(I2C1) |= 1 << 9;
  while ((REG(I2C1) & 1 << 9) != 0) {}
  return 0;
}
static int i2c_write(uint32_t address, const uint8_t* data, uint32_t count, int then) {
  static int goes_on;
  if (!goes_on) {
    if (!i2c_address(address << 1)) return 0;
    (void)REG(I2C1 + 0x18);
  }
  goes_on = then == GOES_ON;
  for (uint32_t i = 0; i < count; ++i) {
    while ((REG(I2C1 + 0x14) & 1 << 7) == 0) {}
    REG(I2C1 + 0x10) = data[i];
  }
  while ((REG(I2C1 + 0x14) & 1 << 2) == 0) {}
  if (then == STOPS) {
    REG(I2C1) |= 1 << 9;
    while ((REG(I2C1) & 1 << 9) != 0) {}
  }
  return 1;
}
static void i2c_read(uint32_t address, uint32_t count) {  // three bytes or more
  REG(I2C1) |= 1 << 10;
  i2c_address(address << 1 | 1);
  (void)REG(I2C1 + 0x18);
  for (uint32_t i = 0; i < count; ++i) {
    if (i + 3 == count) {  // the last two are in DR and the shift register: AN2824
      while ((REG(I2C1 + 0x14) & 1 << 2) == 0) {}
      REG(I2C1) &= ~(1u << 10);
      in[i++] = (uint16_t)REG(I2C1 + 0x10);
      while ((REG(I2C1 + 0x14) & 1 << 2) == 0) {}
      REG(I2C1) |= 1 << 9;
      in[i++] = (uint16_t)REG(I2C1 + 0x10);
    }
    while ((REG(I2C1 + 0x14) & 1 << 6) == 0) {}
    in[i] = (uint16_t)REG(I2C1 + 0x10);
  }
}
static void i2c_serve(void) {
  REG(I2C1 + 8) = 1 << 14 | ADDRESS << 1;
  i2c_start();
  REG(I2C1) |= 1 << 10;
  uint32_t at = 0, given = 0, addressed = 0, received = 0;
  for (;;) {
    const uint32_t status = REG(I2C1 + 0x14);
    if ((status & 1 << 1) != 0) {
      (void)REG(I2C1 + 0x18);
      addressed = 0;
    }
    if ((status & 1 << 6) != 0) {
      const uint32_t byte = REG(I2C1 + 0x10);
      ++received;
      if (!addressed) {
        at = byte;
        addressed = 1;
      } else {
        in[at++ % MOST] = (uint16_t)byte;
      }
    }
    if ((status & 1 << 4) != 0) REG(I2C1) |= 1;  // a stop
    if ((status & 1 << 10) != 0) break;          // the master wants no more
    if ((REG(I2C1 + 0x18) & 1 << 2) != 0 && (REG(I2C1 + 0x14) & 1 << 7) != 0) {
      REG(I2C1 + 0x10) = in[at++ % MOST];
      ++given;
    }
  }
  number(received);
  number(given);
}

#else

// ── The newer parts: the STM32G071, G474, F767 and H743 ──

#define SPI1 0x40013000u
#define I2C1 0x40005400u

// MODER and AFR of a pin.
static void alternate(uint32_t port, unsigned pin, uint32_t function) {
  const uint32_t afr = port + 0x20 + pin / 8 * 4, shift = pin % 8 * 4;
  REG(afr) = (REG(afr) & ~(15u << shift)) | function << shift;
  REG(port) = (REG(port) & ~(3u << 2 * pin)) | 2u << 2 * pin;
}
static void output(uint32_t port, unsigned pin) {  // high
  REG(port + 0x14) |= 1u << pin;
  REG(port) = (REG(port) & ~(3u << 2 * pin)) | 1u << 2 * pin;
}

#ifdef STM32G

#define RCC 0x40021000u
#define GPIOA (is_g4() ? 0x48000000u : 0x50000000u)
#define GPIOB (GPIOA + 0x400)
#define USART1 0x40013800u
#define CONSOLE 0x40004400u  // USART2
#define DMA1 0x40020000u
#define DMAMUX 0x40020800u
#define SELECT_PORT GPIOB  // SPI1's chip select
#define SELECT_PIN (is_g4() ? 6 : 0)

static int is_g4(void) { return (REG(0xE000ED00) >> 4 & 0xFFF) == 0xC24; }  // a Cortex-M4

static void start(void) {
  const int g4 = is_g4();
  if (g4) {
    REG(RCC + 0x48) |= 1 << 0 | 1 << 2;    // DMA1, DMAMUX
    REG(RCC + 0x4C) |= 1 << 0 | 1 << 1;    // GPIOA, GPIOB
    REG(RCC + 0x58) |= 1 << 17 | 1 << 21;  // USART2, I2C1
    REG(RCC + 0x60) |= 1 << 12 | 1 << 14;  // SPI1, USART1
  } else {
    REG(RCC + 0x34) |= 1 << 0 | 1 << 1;
    REG(RCC + 0x38) |= 1 << 0;
    REG(RCC + 0x3C) |= 1 << 17 | 1 << 21;
    REG(RCC + 0x40) |= 1 << 12 | 1 << 14;
  }
  for (unsigned pin = 2; pin <= 3; ++pin) alternate(GPIOA, pin, g4 ? 7 : 1);
  for (unsigned pin = 5; pin <= 7; ++pin) alternate(GPIOA, pin, g4 ? 5 : 0);
  for (unsigned pin = 9; pin <= 10; ++pin) alternate(GPIOA, pin, g4 ? 7 : 1);
  REG(GPIOB + 4) |= 3 << 8;  // open drain
  for (unsigned pin = 8; pin <= 9; ++pin) alternate(GPIOB, pin, g4 ? 4 : 6);
  output(SELECT_PORT, SELECT_PIN);
  REG(CONSOLE + 12) = 16;  // 1 Mbaud
  REG(CONSOLE) = 1 << 3 | 1;
}

// ── DMA1: channel 1 receives on SPI1 and 2 sends ──

static void dma_start_channel(unsigned channel, uint32_t request, uint32_t memory, uint32_t count, uint32_t control) {
  const uint32_t base = DMA1 + 8 + 0x14 * (channel - 1);
  REG(DMAMUX + 4 * (channel - 1)) = request;
  REG(base + 4) = count;
  REG(base + 8) = SPI1 + 12;
  REG(base + 12) = memory;
  REG(base) = 1 << 7 | control | 1;
}
static void dma_start(void) {
  const uint32_t receives = is_g4() ? 10 : 16;
  dma_start_channel(1, receives, (uint32_t)in, config.count, 0);
  dma_start_channel(2, receives + 1, (uint32_t)out, config.count, 1 << 4);
}
static int dma_received(void) { return (REG(DMA1) & 1 << 1) != 0; }

#else

#define USART1 0x40011000u
#define CONSOLE 0x40004800u  // USART3
#define SELECT_PORT GPIOD
#define SELECT_PIN 14

#ifdef STM32F7
#define RCC 0x40023800u
#define GPIOA 0x40020000u
#define DMA 0x40026400u  // DMA2
#else
#define RCC 0x58024400u
#define GPIOA 0x58020000u
#define DMA 0x40020000u  // DMA1, which doesn't reach the DTCM: this program's RAM is the AXI SRAM
#define DMAMUX 0x40020800u
#endif
#define GPIOB (GPIOA + 0x400)
#define GPIOD (GPIOA + 0xC00)

static void start(void) {
#ifdef STM32F7
  REG(RCC + 0x30) |= 1 << 0 | 1 << 1 | 1 << 3 | 1 << 22;  // GPIOA, GPIOB, GPIOD, DMA2
  REG(RCC + 0x40) |= 1 << 18 | 1 << 21;                   // USART3, I2C1
  REG(RCC + 0x44) |= 1 << 4 | 1 << 12;                    // USART1, SPI1
#else
  REG(RCC + 0xD8) |= 1 << 0;                              // DMA1
  REG(RCC + 0xE0) |= 1 << 0 | 1 << 1 | 1 << 3;            // GPIOA, GPIOB, GPIOD
  REG(RCC + 0xE8) |= 1 << 18 | 1 << 21;                   // USART3, I2C1
  REG(RCC + 0xF0) |= 1 << 4 | 1 << 12;                    // USART1, SPI1
  REG(RCC + 0x50) = 4 << 12;                              // SPI1 on per_ck, which is the HSI
#endif
  for (unsigned pin = 5; pin <= 7; ++pin) alternate(GPIOA, pin, 5);   // SPI1
  for (unsigned pin = 9; pin <= 10; ++pin) alternate(GPIOA, pin, 7);  // USART1
  for (unsigned pin = 8; pin <= 9; ++pin) alternate(GPIOD, pin, 7);   // USART3
  REG(GPIOB + 4) |= 3 << 8;                                           // open drain
  for (unsigned pin = 8; pin <= 9; ++pin) alternate(GPIOB, pin, 4);   // I2C1
  output(SELECT_PORT, SELECT_PIN);
  REG(CONSOLE + 12) = CLK / 1000000;  // 1 Mbaud
  REG(CONSOLE) = 1 << 3 | 1;
}

// ── DMA: stream 2 receives on SPI1 and 3 sends ──

static void dma_start_stream(unsigned stream, uint32_t part, uint32_t memory, uint32_t count, uint32_t control) {
  const uint32_t base = DMA + 0x10 + 0x18 * stream;
  REG(base + 8) = part;
  REG(base + 12) = memory;
  REG(base + 4) = count;
  REG(base) = 1 << 10 | control | 1;
}
static void dma_start(void) {
#ifdef STM32F7
  dma_start_stream(2, SPI1 + 0x0C, (uint32_t)in, config.count, 3 << 25);
  dma_start_stream(3, SPI1 + 0x0C, (uint32_t)out, config.count, 3 << 25 | 1 << 6);
#else
  REG(DMAMUX + 4 * 2) = 37;
  REG(DMAMUX + 4 * 3) = 38;
  dma_start_stream(2, SPI1 + 0x30, (uint32_t)in, config.count, 0);
  dma_start_stream(3, SPI1 + 0x20, (uint32_t)out, config.count, 1 << 6);
#endif
}
static int dma_received(void) { return (REG(DMA) & 1 << 21) != 0; }

#endif

static void console(char c) {
  while ((REG(CONSOLE + 0x1C) & 1 << 7) == 0) {}
  REG(CONSOLE + 0x28) = (uint8_t)c;
}

// ── SPI ──

static void bytes_to_halves(uint32_t count) {
  const uint8_t* bytes = (const uint8_t*)in;
  for (uint32_t i = count; i-- > 0;) in[i] = bytes[i];
}

static uint32_t spi_divider(void) {
  uint32_t divider = 0;
  while (CLK / (2u << divider) > config.hz) ++divider;
  return divider;
}

#ifndef STM32H7

#define DATA8 (*(volatile uint8_t*)(SPI1 + 12))

static void spi_start(int slave) {
  REG(SPI1) = 1 << 9 | (slave ? 0 : 1 << 8 | 1 << 2) | spi_divider() << 3;  // software chip select
  REG(SPI1 + 4) = 7 << 8 | 1 << 12 | (config.dma ? 3 : 0);                  // 8 bits, and RXNE for each
  if (config.dma) dma_start();
  if (slave || !config.dma) REG(SPI1) |= 1 << 6;
}

static void spi_exchange(void) {
  const uint32_t count = config.count;
  REG(SELECT_PORT + 0x14) &= ~(1u << SELECT_PIN);
  if (config.dma) {
    REG(SPI1) |= 1 << 6;
    while (!dma_received()) {}
    bytes_to_halves(count);
    return;
  }
  uint32_t sent = 0, received = 0;
  while (received < count) {
    if (sent < count && sent <= received + 1 && (REG(SPI1 + 8) & 2) != 0) DATA8 = out[sent++];
    if ((REG(SPI1 + 8) & 1) != 0) in[received++] = DATA8;
  }
}

#else

#define SENDS8 (*(volatile uint8_t*)(SPI1 + 0x20))
#define RECEIVES8 (*(volatile uint8_t*)(SPI1 + 0x30))

static void spi_start(int slave) {
  REG(SPI1 + 8) = spi_divider() << 28 | 7;                // 8 bits, a packet of one
  REG(SPI1 + 12) = 1u << 26 | (slave ? 0 : 1 << 22);      // software chip select
  REG(SPI1 + 4) = config.count;
  REG(SPI1) = slave ? 0 : 1 << 12;
  if (config.dma) {
    dma_start();
    REG(SPI1 + 8) |= 3 << 14;
  }
  REG(SPI1) |= 1;
}

static void spi_exchange(void) {
  const uint32_t count = config.count;
  REG(SELECT_PORT + 0x14) &= ~(1u << SELECT_PIN);
  if ((REG(SPI1 + 12) & 1 << 22) != 0) REG(SPI1) |= 1 << 9;  // CSTART
  uint32_t sent = 0, received = 0;
  while (received < count && !config.dma) {
    if (sent < count && sent < received + 8 && (REG(SPI1 + 0x14) & 2) != 0) SENDS8 = out[sent++];
    if ((REG(SPI1 + 0x14) & 1) != 0) in[received++] = RECEIVES8;
  }
  while ((REG(SPI1 + 0x14) & 1 << 3) == 0) {}  // EOT
  if (config.dma) {
    while (!dma_received()) {}
    bytes_to_halves(count);
  }
  REG(SPI1) &= ~1u;
}

#endif

// ── USART ──

static void uart_start(void) {
  REG(USART1 + 12) = (CLK + config.hz / 2) / config.hz;
  REG(USART1 + 4) = 1 << 14 | 1 << 5;  // LIN, and a break has 11 bits
  REG(USART1) = 1 << 3 | 1 << 2 | 1;
}
static void uart_send(uint32_t count) {
  for (uint32_t i = 0; i < count; ++i) {
    while ((REG(USART1 + 0x1C) & 1 << 7) == 0) {}
    REG(USART1 + 0x28) = out[i];
  }
  while ((REG(USART1 + 0x1C) & 1 << 6) == 0) {}
}
static void uart_break(void) {
  REG(USART1 + 0x18) = 1 << 1;
  while ((REG(USART1 + 0x1C) & 1 << 18) != 0) {}
}
static void uart_receive(void) {
  for (uint32_t i = 0; i < config.count; ++i) {
    uint32_t status;
    do status = REG(USART1 + 0x1C);
    while ((status & 1 << 5) == 0);
    in[i] = (uint16_t)(((status & 0xF) | (status >> 4 & 0x10)) << 8 | REG(USART1 + 0x24));  // PE to ORE, and LBDF
    REG(USART1 + 0x20) = status & 0x10F;
  }
}

// ── I2C ──

static void i2c_start_master(void) {
  // For 16 MHz: RM0444, table 150.  A faster clock is divided down to that.
  const uint32_t prescaler = (config.hz > 100000 ? 2 : 4) * (CLK / 16000000) - 1;
  REG(I2C1 + 0x10) = prescaler << 28 | (config.hz > 100000 ? 0x320309 : 0x420F13);
  REG(I2C1) = 1;
}

// What ISR has once one of these flags is up, or the slave has refused.
static uint32_t i2c_wait(uint32_t flags) {
  uint32_t status;
  do status = REG(I2C1 + 0x18);
  while ((status & (flags | 1 << 4)) == 0);
  return status;
}
static int i2c_write(uint32_t address, const uint8_t* data, uint32_t count, int then) {
  static int goes_on;
  const uint32_t start = goes_on ? 0 : 1 << 13, end = then == STOPS ? 1 << 25 : then == GOES_ON ? 1 << 24 : 0;
  REG(I2C1 + 4) = end | count << 16 | start | address << 1;
  goes_on = 0;
  for (uint32_t i = 0; i < count; ++i) {
    if ((i2c_wait(1 << 1) & 1 << 4) != 0) {
      while ((REG(I2C1 + 0x18) & 1 << 5) == 0) {}
      REG(I2C1 + 0x1C) = 1 << 4 | 1 << 5;
      REG(I2C1 + 0x18) = 1;  // empties TXDR
      return 0;
    }
    REG(I2C1 + 0x28) = data[i];
  }
  i2c_wait(then == STOPS ? 1 << 5 : then == GOES_ON ? 1 << 7 : 1 << 6);
  REG(I2C1 + 0x1C) = 1 << 5;
  goes_on = then == GOES_ON;
  return 1;
}
static void i2c_read(uint32_t address, uint32_t count) {
  REG(I2C1 + 4) = 1u << 25 | count << 16 | 1 << 13 | 1 << 10 | address << 1;
  for (uint32_t i = 0; i < count; ++i) {
    i2c_wait(1 << 2);
    in[i] = (uint16_t)REG(I2C1 + 0x24);
  }
  i2c_wait(1 << 5);
  REG(I2C1 + 0x1C) = 1 << 5;
}
static void i2c_serve(void) {
  REG(I2C1 + 8) = 1 << 15 | ADDRESS << 1;
  i2c_start_master();
  uint32_t at = 0, given = 0, addressed = 0, received = 0;
  for (;;) {
    const uint32_t status = REG(I2C1 + 0x18);
    if ((status & 1 << 2) != 0) {
      const uint32_t byte = REG(I2C1 + 0x24);
      ++received;
      if (!addressed) {
        at = byte;
        addressed = 1;
      } else {
        in[at++ % MOST] = (uint16_t)byte;
      }
      continue;
    }
    if ((status & 1 << 5) != 0) {
      REG(I2C1 + 0x1C) = 1 << 5;
      if ((status & 1 << 4) != 0) break;  // the master wants no more
    }
    if ((status & 1 << 3) != 0) {
      addressed = 0;
      REG(I2C1 + 0x18) = 1;
      REG(I2C1 + 0x1C) = 1 << 3;
    } else if ((status & 1 << 1) != 0) {
      REG(I2C1 + 0x28) = in[at++ % MOST];
      ++given;
    }
  }
  number(received);
  number(given);
}

#endif

extern uint32_t stack_top[];
__attribute__((section(".vectors"), used)) static void (*const vectors[16 + 85])(void) = {
    [0] = (void (*)(void))stack_top,
    [1] = reset,
    [2 ... 100] = unexpected,
};

#endif
