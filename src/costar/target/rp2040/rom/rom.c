// The boot ROM that costar gives its RP2040: starting the flash's second stage
// (datasheet 2.8.1), and the flash functions (2.8.3.1.3), which send the
// commands of any SPI NOR part.
#include <stdint.h>

#define REG(address) (*(volatile uint32_t *)(address))
#define FLIP 0x1000u
#define SET 0x2000u
#define CLEAR 0x3000u

#define RESETS 0x4000c000u
#define RESETS_DONE (RESETS + 8)
#define IO_QSPI_AND_PADS (1u << 6 | 1u << 9)
#define PADS_BANK0_BIT (1u << 8)
#define PADS_BANK0 0x4001c000u
#define IO_QSPI 0x40018000u
#define PADS_QSPI 0x40020000u
#define SS_CTRL (IO_QSPI + 0x0c)
#define WATCHDOG_SCRATCH4 0x4005801cu
#define XIP_CTRL 0x14000000u
#define SSI 0x18000000u

enum { CTRLR0 = 0x00, SSIENR = 0x08, SER = 0x10, BAUDR = 0x14, TXFLR = 0x20, RXFLR = 0x24, DR0 = 0x60, SPI_CTRLR0 = 0xf4 };
enum { SELECT_NORMAL = 0, SELECT_LOW = 2 << 8, SELECT_HIGH = 3 << 8 };
enum { PAGE_PROGRAM = 0x02, READ_DATA = 0x03, READ_STATUS = 0x05, WRITE_ENABLE = 0x06, SECTOR_ERASE = 0x20 };

#define SECOND_STAGE ((uint8_t *)0x20041f00u)
#define SECOND_STAGE_SIZE 256u

void enter(uint32_t stack_pointer, uint32_t entry);
void no_second_stage(void);

static void release(uint32_t parts) {
  REG(RESETS + CLEAR) = parts;
  while ((~REG(RESETS_DONE) & parts) != 0) {
  }
}

// ── The flash ─────────────────────────────────────────────────────────

void connect_internal_flash(void) {
  REG(RESETS + SET) = IO_QSPI_AND_PADS;
  release(IO_QSPI_AND_PADS);
  for (unsigned pin = 0; pin < 6; ++pin) REG(IO_QSPI + 8 * pin + 4) = 0;
}

// Send `count` bytes (zeros without `from`) after `sent` ones that are already
// on their way, and keep what comes back.  Never more under way than the FIFOs
// hold, as interrupts can delay this.
static void exchange(const uint8_t *from, uint8_t *to, uint32_t count, uint32_t sent) {
  uint32_t to_send = count, to_get = count;
  while (to_send != 0 || to_get != 0 || sent != 0) {
    const uint32_t waiting = REG(SSI + RXFLR), under_way = REG(SSI + TXFLR) + waiting;
    if (to_send != 0 && under_way < 14) {
      REG(SSI + DR0) = from != 0 ? *from++ : 0;
      --to_send;
    }
    if (waiting != 0) {
      const uint8_t byte = (uint8_t)REG(SSI + DR0);
      if (sent != 0) {
        --sent;
      } else {
        if (to != 0) *to++ = byte;
        --to_get;
      }
    }
  }
  REG(SS_CTRL) = SELECT_HIGH;
}

static void command(uint8_t code, uint8_t *to, uint32_t count) {
  REG(SS_CTRL) = SELECT_LOW;
  REG(SSI + DR0) = code;
  exchange(0, to, count, 1);
}

static void command_at(uint8_t code, uint32_t address) {
  REG(SS_CTRL) = SELECT_LOW;
  REG(SSI + DR0) = code;
  REG(SSI + DR0) = address >> 16;
  REG(SSI + DR0) = address >> 8 & 0xff;
  REG(SSI + DR0) = address & 0xff;
}

static void wait_until_ready(void) {
  uint8_t status;
  do {
    command(READ_STATUS, &status, 1);
  } while ((status & 1) != 0);
}

// Back to plain commands, from whatever mode of reading was set up.
void flash_exit_xip(void) {
  static const uint8_t kOnes[2] = {0xff, 0xff};
  REG(SSI + SSIENR) = 0;
  REG(SSI + BAUDR) = 6;
  REG(SSI + CTRLR0) = 7u << 16;  // eight bits, in both directions
  REG(SSI + SER) = 1;
  REG(SSI + SSIENR) = 1;
  REG(SS_CTRL) = SELECT_HIGH;
  exchange(0, 0, 4, 0);
  REG(SS_CTRL) = SELECT_LOW;
  exchange(kOnes, 0, 2, 0);
  REG(SS_CTRL) = SELECT_NORMAL;
}

void flash_range_erase(uint32_t address, uint32_t count, uint32_t block_size, uint8_t block_command) {
  const uint32_t end = address + count;
  while (address < end) {
    const int whole_block = block_size != 0 && (address & (block_size - 1)) == 0 && end - address >= block_size;
    command(WRITE_ENABLE, 0, 0);
    command_at(whole_block ? block_command : SECTOR_ERASE, address);
    exchange(0, 0, 0, 4);
    wait_until_ready();
    address += whole_block ? block_size : 4096;
  }
}

void flash_range_program(uint32_t address, const uint8_t *from, uint32_t count) {
  for (uint32_t done = 0; done < count; done += 256) {
    command(WRITE_ENABLE, 0, 0);
    command_at(PAGE_PROGRAM, address + done);
    exchange(from + done, 0, 256, 4);
    wait_until_ready();
  }
}

void flash_flush_cache(void) {
  REG(XIP_CTRL + 4) = 1;
  (void)REG(XIP_CTRL + 4);
  REG(XIP_CTRL + SET) = 1;
  REG(SS_CTRL) = SELECT_NORMAL;
}

void flash_enter_cmd_xip(void) {
  REG(SSI + SSIENR) = 0;
  REG(SSI + CTRLR0) = 31u << 16 | 3u << 8;  // 32 bits: a command and an address, then data
  REG(SSI + SPI_CTRLR0) = (uint32_t)READ_DATA << 24 | 2u << 8 | 6u << 2;
  REG(SSI + SSIENR) = 1;
}

// ── Starting ──────────────────────────────────────────────────────────

static uint32_t crc32(const uint8_t *bytes, uint32_t count) {
  uint32_t crc = 0xffffffff;
  while (count-- != 0) {
    crc ^= (uint32_t)*bytes++ << 24;
    for (unsigned i = 0; i < 8; ++i) crc = (crc >> 31) != 0 ? crc << 1 ^ 0x04c11db7 : crc << 1;
  }
  return crc;
}

void boot(void) {
  // The ADC's pins must not be digital inputs.
  release(PADS_BANK0_BIT);
  for (unsigned pin = 26; pin < 30; ++pin) REG(PADS_BANK0 + CLEAR + 4 + 4 * pin) = 1u << 6;

  // What a program left for itself before a watchdog reset.
  const uint32_t magic = REG(WATCHDOG_SCRATCH4), check = REG(WATCHDOG_SCRATCH4 + 4);
  const uint32_t stack_pointer = REG(WATCHDOG_SCRATCH4 + 8), entry = REG(WATCHDOG_SCRATCH4 + 12);
  if (magic == 0xb007c0d3 && (check ^ entry) == 0u - magic) {
    REG(WATCHDOG_SCRATCH4) = 0;
    enter(stack_pointer, entry);
  }

  connect_internal_flash();
  flash_exit_xip();
  command_at(READ_DATA, 0);
  exchange(0, SECOND_STAGE, SECOND_STAGE_SIZE, 4);
  if (crc32(SECOND_STAGE, SECOND_STAGE_SIZE - 4) != *(uint32_t *)(SECOND_STAGE + SECOND_STAGE_SIZE - 4)) return no_second_stage();
  flash_flush_cache();
  enter(0x20041f00, (uint32_t)SECOND_STAGE + 1);
}
