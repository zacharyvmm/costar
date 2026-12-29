// Firmware for a Raspberry Pi Pico (RP2040 datasheet), without a library: what
// its two cores do together and what its ROM gives them, line by line on UART0.
#include <stdint.h>

#define REG(address) (*(volatile uint32_t*)(address))
#define SET_BITS 0x2000u
#define CLEAR_BITS 0x3000u

#define SSI 0x18000000u
#define CLOCKS 0x40008000u
#define RESETS 0x4000c000u
#define IO_BANK0 0x40014000u
#define PADS_BANK0 0x4001c000u
#define XOSC 0x40024000u
#define PLL_SYS 0x40028000u
#define UART0 0x40034000u
#define TIMER 0x40054000u
#define WATCHDOG 0x40058000u
#define PSM 0x40010000u
#define DMA 0x50000000u
#define PIO0 0x50200000u
#define SIO 0xd0000000u
#define ISER REG(0xe000e100)
#define ICPR REG(0xe000e280)
#define VTOR REG(0xe000ed08)

#define SPINLOCK(n) REG(SIO + 0x100 + 4 * (n))
#define SEV() __asm__ volatile("sev")
#define WFE() __asm__ volatile("wfe")
#define BARRIER() __asm__ volatile("dmb" ::: "memory")

enum { TIMER_IRQ_1 = 1, GPIO_IRQ = 13, SIO_IRQ_PROC0 = 15 };

extern uint32_t data_load, data_start, data_end, bss_end;
void reset(void);

// ── The second stage ──────────────────────────────────────────────────
// Sets the SSI up to read the flash with plain commands, and starts the program.
__attribute__((naked, section(".boot2"))) void second_stage(void) {
  __asm__ volatile(
      "ldr r3, =0x18000000\n"
      "movs r1, #0\n str r1, [r3, #8]\n"       // SSIENR
      "movs r1, #4\n str r1, [r3, #0x14]\n"    // BAUDR
      "ldr r1, =0x001f0300\n str r1, [r3]\n"   // CTRLR0: 32 bits, EEPROM read
      "ldr r1, =0x03000218\n ldr r0, =0x180000f4\n str r1, [r0]\n"
      "movs r1, #0\n str r1, [r3, #4]\n"
      "movs r1, #1\n str r1, [r3, #0x10]\n str r1, [r3, #8]\n"
      "ldr r0, =0x10000100\n ldr r1, =0xe000ed08\n str r0, [r1]\n"
      "ldmia r0, {r0, r1}\n msr msp, r0\n bx r1\n"
      ".ltorg\n"
      ".org 252\n"
      ".word 0xc4c5c5c4\n");  // rp2040_checksum.py puts the checksum here
}

// ── The console ───────────────────────────────────────────────────────

static void put(char c) {
  while ((REG(UART0 + 0x18) & 1 << 5) != 0) {}
  REG(UART0) = (uint8_t)c;
}
static void text(const char* s) {
  while (*s) put(*s++);
}
static void hex(uint32_t value) {
  int shift = 28;
  while (shift > 0 && value >> shift == 0) shift -= 4;
  for (; shift >= 0; shift -= 4) put("0123456789abcdef"[value >> shift & 15]);
}
static void line(const char* name, uint32_t value) {
  text(name);
  text(": ");
  hex(value);
  put('\n');
}

// ── The ROM ───────────────────────────────────────────────────────────

typedef void* (*Lookup)(uint16_t* table, uint32_t code);

static void* find(unsigned table, char a, char b) {
  const Lookup lookup = (Lookup)(uintptr_t) * (volatile uint16_t*)0x18;
  return lookup((uint16_t*)(uintptr_t) * (volatile uint16_t*)table, (uint32_t)(b << 8 | a));
}
#define ROM_FUNCTION(a, b) find(0x14, a, b)
#define ROM_DATA(a, b) find(0x16, a, b)

// ── Core 1 ────────────────────────────────────────────────────────────

static volatile uint32_t shared, divided, alarms_on_core_1, edges[2], unlocked;
static uint32_t stack_of_core_1[256];

static uint32_t fifo_pop(void) {
  while ((REG(SIO + 0x50) & 1) == 0) WFE();
  return REG(SIO + 0x58);
}
static void fifo_push(uint32_t value) {
  while ((REG(SIO + 0x50) & 2) == 0) {}
  REG(SIO + 0x54) = value;
  SEV();
}

static void lock(void) {
  while (SPINLOCK(3) == 0) {}
  BARRIER();
}
static void unlock(void) {
  BARRIER();
  SPINLOCK(3) = 0;
}

// Both cores do this at the same time.
static void count(void) {
  for (uint32_t i = 0; i < 500; ++i) {
    lock();
    ++shared;
    unlock();
  }
  // This loses some.  At the same pace the cores might always miss each other.
  for (uint32_t i = 0; i < 500; ++i) {
    unlocked += 1;
    if (REG(SIO) == 1) __asm__ volatile("nop");
  }
}

// The hardware divider, which each core has for itself.
static uint32_t divide(uint32_t a, uint32_t b) {
  REG(SIO + 0x60) = a;
  REG(SIO + 0x64) = b;
  while ((REG(SIO + 0x78) & 1) == 0) {}
  const uint32_t remainder = REG(SIO + 0x74);
  return REG(SIO + 0x70) + remainder;
}
static uint32_t divide_many(uint32_t from) {
  uint32_t sum = 0;
  for (uint32_t i = 1; i <= 200; ++i) sum += divide(from * i, i + 7);
  return sum;
}

static void second_core(void) {
  count();
  fifo_push(0x1234);
  divided = divide_many(1000003);
  // An alarm and a pin interrupt that only this core takes.
  ISER = 1 << TIMER_IRQ_1 | 1 << GPIO_IRQ;
  REG(IO_BANK0 + 0x130 + 4) = 1 << 15;  // PROC1_INTE1: GPIO 11 rises
  fifo_push(REG(SIO));
  while (alarms_on_core_1 == 0) WFE();
  fifo_push(0xa1);
  for (;;) {
    const uint32_t word = fifo_pop();
    fifo_push(word * 2 + 1);
  }
}

// Returns how many times it had to start again.
static uint32_t launch(void (*entry)(void)) {
  uint32_t* const top = stack_of_core_1 + 256;
  const uint32_t words[] = {0, 0, 1, VTOR, (uint32_t)top, (uint32_t)entry};
  uint32_t restarts = 0;
  for (unsigned i = 0; i < 6;) {
    if (words[i] == 0) {
      while ((REG(SIO + 0x50) & 1) != 0) (void)REG(SIO + 0x58);
      SEV();
    }
    fifo_push(words[i]);
    if (fifo_pop() == words[i]) {
      ++i;
    } else {
      i = 0;
      ++restarts;
    }
  }
  return restarts;
}

// ── Interrupts ────────────────────────────────────────────────────────

static void timer_1(void) {
  REG(TIMER + 0x34) = 1 << 1;  // INTR
  if (REG(SIO) == 1) ++alarms_on_core_1;
  SEV();
}
static void gpio(void) {
  REG(IO_BANK0 + 0xf0 + 4) = 0xc000;  // GPIO 11's edges
  ++edges[REG(SIO)];
  SEV();
}
static void hang(void) {
  text("a fault\n");
  for (;;) {}
}

__attribute__((section(".vectors"), used)) static const void* const kVectors[16 + 26] = {
    (void*)0x20042000, reset, hang, hang, [16 + TIMER_IRQ_1] = timer_1, [16 + GPIO_IRQ] = gpio,
};

// ── Core 0 ────────────────────────────────────────────────────────────

static void release(uint32_t parts) {
  REG(RESETS + CLEAR_BITS) = parts;
  while ((REG(RESETS + 8) & parts) != parts) {}
}

static void start_clocks(void) {
  REG(XOSC + 0x0c) = 47;  // 1 ms
  REG(XOSC) = 0xfabaa0;
  while (REG(XOSC + 4) >> 31 == 0) {}
  REG(CLOCKS + 0x30) = 2;  // clk_ref: the crystal
  while (REG(CLOCKS + 0x38) != 1 << 2) {}
  REG(CLOCKS + 0x3c + CLEAR_BITS) = 1;
  while (REG(CLOCKS + 0x44) != 1) {}
  release(1 << 12);
  REG(PLL_SYS + 8) = 125;  // 12 MHz * 125 / 6 / 2
  REG(PLL_SYS + 4 + CLEAR_BITS) = 1 | 1 << 5;
  while (REG(PLL_SYS) >> 31 == 0) {}
  REG(PLL_SYS + 12) = 6 << 16 | 2 << 12;
  REG(PLL_SYS + 4 + CLEAR_BITS) = 1 << 3;
  REG(CLOCKS + 0x3c) = 0;
  REG(CLOCKS + 0x3c + SET_BITS) = 1;  // clk_sys: the PLL
  while (REG(CLOCKS + 0x44) != 2) {}
  REG(CLOCKS + 0x48) = 1 << 11;  // clk_peri
  REG(WATCHDOG + 0x2c) = 1 << 9 | 12;  // a tick each microsecond
}

static void start_uart(void) {
  release(1 << 5 | 1 << 8 | 1 << 22);
  REG(IO_BANK0 + 4) = 2;
  REG(IO_BANK0 + 12) = 2;
  REG(UART0 + 0x24) = 67;  // 125 MHz / 16 / 115200
  REG(UART0 + 0x28) = 52;
  REG(UART0 + 0x2c) = 3 << 5 | 1 << 4;
  REG(UART0 + 0x30) = 1 | 3 << 8;
}

static void check_rom(void) {
  uint32_t (*const popcount)(uint32_t) = ROM_FUNCTION('P', '3');
  uint32_t (*const reverse)(uint32_t) = ROM_FUNCTION('R', '3');
  uint32_t (*const leading)(uint32_t) = ROM_FUNCTION('L', '3');
  uint32_t (*const trailing)(uint32_t) = ROM_FUNCTION('T', '3');
  uint8_t* (*const copy)(uint8_t*, const uint8_t*, uint32_t) = ROM_FUNCTION('M', 'C');
  uint8_t* (*const fill)(uint8_t*, uint8_t, uint32_t) = ROM_FUNCTION('M', 'S');
  line("bits", popcount(0xf0f00001) << 24 | leading(0x00012345) << 16 | trailing(0x00500000) << 8 | (reverse(0xa0000003) & 0xff));
  static uint8_t bytes[24];
  fill(bytes + 1, 0x5a, 21);
  copy(bytes + 3, (const uint8_t*)"costar", 6);
  uint32_t sum = 0;
  for (unsigned i = 0; i < 24; ++i) sum = sum * 31 + bytes[i];
  line("copied", sum);

  typedef uint32_t (*Binary)(uint32_t, uint32_t);
  typedef uint32_t (*Unary)(uint32_t);
  const uint32_t* const floats = ROM_DATA('S', 'F');
  line("1.5 + 2.25", ((Binary)floats[0])(0x3fc00000, 0x40100000));
  line("1 / 3", ((Binary)floats[3])(0x3f800000, 0x40400000));
  line("sqrt 2", ((Unary)floats[6])(0x40000000));
  line("-2.5 as int", ((Unary)floats[7])(0xc0200000));
  line("sin 1", ((Unary)floats[16])(0x3f800000));
  line("exp 1", ((Unary)floats[19])(0x3f800000));
  uint64_t (*const* doubles)(uint64_t, uint64_t) = ROM_DATA('S', 'D');
  const uint64_t product = doubles[2](0x3ff8000000000000, 0xc000000000000000);  // 1.5 * -2
  line("1.5 * -2", (uint32_t)(product >> 32));
}

// SM0 sends each word's bits on GPIO 10, which is wired to 11, one every 10
// cycles; SM1 reads them there.  DMA moves the words on both sides.
static void check_pio(void) {
  static const uint16_t kProgram[] = {
      0x6901,  // 0: out pins, 1 [9]
      0x0001,  // 1: jmp 1  (between the two)
      0x4801,  // 2: in pins, 1 [8]
      0x0002,  // 3: jmp 2
  };
  release(1 << 10 | 1 << 2);
  for (unsigned i = 0; i < 4; ++i) REG(PIO0 + 0x48 + 4 * i) = kProgram[i];
  REG(IO_BANK0 + 8 * 10 + 4) = 6;
  REG(PADS_BANK0 + 4 + 4 * 11) = 1 << 6;
  // SM0: wraps 0 to 0, out pin 10, shift right, autopull at 32
  REG(PIO0 + 0xc8) = 1 << 16;
  REG(PIO0 + 0xcc) = 0;
  REG(PIO0 + 0xd0) = 1 << 19 | 1 << 17;
  REG(PIO0 + 0xdc) = 1 << 26 | 10 << 5;
  REG(PIO0 + 0xd8) = 0xe081;  // set pindirs, 1
  REG(PIO0 + 0xdc) = 1 << 20 | 10;
  // SM1: reads pin 11 into the ISR from the right, autopush at 32
  REG(PIO0 + 0xe0) = 1 << 16;
  REG(PIO0 + 0xe4) = 3 << 12 | 2 << 7;
  REG(PIO0 + 0xe8) = 1 << 18 | 1 << 16;
  REG(PIO0 + 0xf4) = 11 << 15;
  REG(PIO0 + 0xf0) = 2;  // jmp 2

  static uint32_t from[4] = {0x12345678, 0xffff0000, 0xa5a5a5a5, 1}, to[4];
  // Channel 1 reads RX FIFO 1 (DREQ 5); channel 0 fills TX FIFO 0 (DREQ 0), sniffed.
  REG(DMA + 0x40) = PIO0 + 0x24;
  REG(DMA + 0x44) = (uint32_t)to;
  REG(DMA + 0x48) = 4;
  REG(DMA + 0x4c) = 5 << 15 | 1 << 11 | 1 << 5 | 2 << 2 | 1;
  REG(DMA + 0x438) = 0;
  REG(DMA + 0x434) = 15 << 5 | 0 << 1 | 1;  // sums words
  REG(PIO0) = 1 << 9;                       // SM1's clock starts now
  REG(DMA + 0x00) = (uint32_t)from;
  REG(DMA + 0x04) = PIO0 + 0x10;
  REG(DMA + 0x08) = 4;
  REG(DMA + 0x0c) = 1 << 23 | 0 << 15 | 0 << 11 | 1 << 4 | 2 << 2 | 1;
  while ((REG(PIO0 + 4) & 1 << 24) != 0) {}  // until SM0's FIFO has something
  REG(PIO0) = 3;                             // both at once
  while ((REG(DMA + 0x4c) & 1 << 24) != 0) {}
  REG(PIO0) = 0;
  // SM1 is behind by the synchroniser, so its first bit is from before.
  uint32_t wrong = 0;
  for (unsigned i = 0; i < 4; ++i) wrong |= to[i] ^ (from[i] << 1 | (i > 0 ? from[i - 1] >> 31 : 0));
  line("wrong bits by PIO", wrong);
  line("sum by the sniffer", REG(DMA + 0x438));
}

// While the flash executes a command, nothing can run from it.
__attribute__((section(".ram_code"), noinline)) static void write_flash(void (*const functions[6])(), const uint32_t* page) {
  functions[0]();  // connect_internal_flash
  functions[1]();  // flash_exit_xip
  ((void (*)(uint32_t, uint32_t, uint32_t, uint32_t))functions[2])(0x100000, 4096, 1 << 16, 0xd8);
  ((void (*)(uint32_t, const uint32_t*, uint32_t))functions[3])(0x100000, page, 256);
  functions[4]();  // flash_flush_cache
  functions[5]();  // flash_enter_cmd_xip
}

static void check_flash(void) {
  static uint32_t page[64];
  for (unsigned i = 0; i < 64; ++i) page[i] = i * 0x01010101 ^ 0x55aa1234;
  void (*const functions[6])() = {ROM_FUNCTION('I', 'F'), ROM_FUNCTION('E', 'X'), ROM_FUNCTION('R', 'E'),
                                  ROM_FUNCTION('R', 'P'), ROM_FUNCTION('F', 'C'), ROM_FUNCTION('C', 'X')};
  write_flash(functions, page);
  uint32_t wrong = 0;
  for (unsigned i = 0; i < 1024; ++i) wrong |= REG(0x13100000 + 4 * i) ^ (i < 64 ? page[i] : ~0u);
  line("wrong bits in flash", wrong);
}

static void run(void) {
  const uint32_t restarts = launch(second_core);
  count();
  line("core 1 answers after restarts", restarts);
  line("from core 1", fifo_pop());
  line("counted under a spinlock", shared);
  line("counted without", unlocked < 1000);
  const uint32_t mine = divide_many(999983);
  line("core", fifo_pop());
  line("quotients", mine ^ divided);

  REG(TIMER + 0x38) = 1 << 1;                   // INTE
  REG(TIMER + 0x14) = REG(TIMER + 0x28) + 100;  // ALARM1
  line("alarm", fifo_pop());
  line("on core 1", alarms_on_core_1);

  // GPIO 12 is wired to 11.
  REG(PADS_BANK0 + 4 + 4 * 11) = 1 << 6;
  REG(IO_BANK0 + 8 * 12 + 4) = 5;
  REG(SIO + 0x24) = 1 << 12;
  REG(SIO + 0x14) = 1 << 12;
  while (edges[1] == 0) WFE();
  line("edges", edges[0] << 8 | edges[1]);
  REG(SIO + 0x20) = 0;  // GPIO_OE

  check_rom();
  check_pio();
  fifo_push(20);
  line("twice 20, and 1", fifo_pop());
  // Core 1 mustn't run from the flash now.
  REG(PSM + 4 + SET_BITS) = 1 << 16;
  while ((REG(PSM + 4) & 1 << 16) == 0) {}
  check_flash();
}

void reset(void) {
  uint32_t* from = &data_load;
  for (uint32_t* to = &data_start; to < &data_end;) *to++ = *from++;
  for (uint32_t* to = &data_end; to < &bss_end;) *to++ = 0;
  start_clocks();
  start_uart();
  release(1 << 21);  // TIMER
  const uint32_t reason = REG(WATCHDOG + 8);
  line("started by", reason);
  if (reason == 0) {
    run();
    while ((REG(UART0 + 0x18) & 1 << 3) != 0) {}  // the reset is the UART's too
    REG(WATCHDOG + 0x0c) = 0xcafe;    // SCRATCH0
    REG(PSM + 8) = 0x1fffc;           // WDSEL: all but the oscillators
    REG(WATCHDOG + 4) = 2000;         // 1 ms, as it counts twice for each tick
    REG(WATCHDOG + SET_BITS) = 1 << 30;
    for (;;) {}
  }
  line("kept", REG(WATCHDOG + 0x0c));
  text("done\n");
  for (;;) WFE();
}
