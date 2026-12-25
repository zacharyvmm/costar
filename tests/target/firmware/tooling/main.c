/*
 * Firmware for the tests of costar's tools (debugging, coverage, the Python
 * client), on a HiFive1: a shell on uart0, a blinking LED on pin 19, a PWM
 * output, a button on pin 9, and variables of many types.
 *
 * tooling.elf is built from this by build.sh and kept in ../../tooling, for
 * hosts without a RISC-V compiler.
 */
#include <stdbool.h>
#include <stdint.h>

#define REG(address) (*(volatile uint32_t *)(address))
#define MTIME REG(0x0200BFF8)
#define MTIMECMP_LOW REG(0x02004000)
#define MTIMECMP_HIGH REG(0x02004004)
#define GPIO(offset) REG(0x10012000 + (offset))
#define UART(offset) REG(0x10013000 + (offset))
#define PWM1(offset) REG(0x10025000 + (offset))

enum { TICK = 33, LED = 1 << 19, BUTTON = 1 << 9 }; /* a tick is 33 cycles at 32768 Hz: 1.007 ms */

enum mode { MODE_IDLE, MODE_RUNNING, MODE_FAULT = 10 };

typedef struct {
	int16_t x, y, z;
} vector3;

union word {
	uint32_t whole;
	uint8_t bytes[4];
};

struct settings {
	enum mode mode;
	float gain;
	vector3 offsets[2];
	union word serial;
	unsigned ready : 1;
	int trim : 5;
	bool enabled;
	char name[8];
	const struct settings *next;
	double scale;
	int64_t total;
};

struct settings settings = {
	.mode = MODE_RUNNING,
	.gain = 1.5f,
	.offsets = {{1, -2, 3}, {-4, 5, -6}},
	.serial = {.whole = 0x01020304},
	.ready = 1,
	.trim = -3,
	.enabled = true,
	.name = "sensor",
	.scale = 0.25,
	.total = -5000000000,
};
struct settings *current = &settings;
uint32_t ticks, presses;
static uint8_t matrix[2][3] = {{1, 2, 3}, {4, 5, 6}};
static bool was_pressed;

static void put(char c)
{
	while ((int32_t)UART(0) < 0) {
	}
	UART(0) = c;
}

static void print(const char *text)
{
	while (*text != '\0') {
		put(*text++);
	}
}

static void print_number(uint32_t value)
{
	char digits[10];
	int count = 0;

	do {
		digits[count++] = '0' + value % 10;
		value /= 10;
	} while (value != 0);
	while (count > 0) {
		put(digits[--count]);
	}
}

/* Called for each word that is measured: something to count and to stop at. */
__attribute__((noinline)) uint32_t measure(uint32_t input)
{
	uint32_t sum = 0;

	for (unsigned i = 0; i < 6; i++) {
		sum += matrix[i / 3][i % 3] * input;
	}
	return sum;
}

static bool same(const char *a, const char *b)
{
	while (*a != '\0' && *a == *b) {
		a++, b++;
	}
	return *a == *b;
}

static void command(const char *line)
{
	if (same(line, "ticks")) {
		print("ticks ");
		print_number(ticks);
	} else if (same(line, "measure")) {
		print("sum ");
		print_number(measure(10));
	} else if (same(line, "halt")) {
		print("bye\n");
		REG(0x90000000) = 0; /* nothing is there: a fault */
	} else {
		print("unknown: ");
		print(line);
	}
	print("\n> ");
}

static void poll_shell(void)
{
	static char line[32];
	static unsigned length;
	int32_t received;

	while ((received = (int32_t)UART(4)) >= 0) {
		const char c = (char)received;

		if (c == '\n' || c == '\r') {
			line[length] = '\0';
			length = 0;
			command(line);
		} else if (length < sizeof(line) - 1) {
			line[length++] = c;
		}
	}
}

static void poll_button(void)
{
	const bool pressed = (GPIO(0) & BUTTON) != 0;

	if (pressed && !was_pressed) {
		presses++;
	}
	was_pressed = pressed;
}

int main(void)
{
	GPIO(0x04) = BUTTON; /* input_en */
	GPIO(0x08) = LED;    /* output_en */
	GPIO(0x3C) |= 1 << 20; /* iof_sel: PWM1 output 1 */
	GPIO(0x38) |= 1 << 20;
	PWM1(0x20) = 1000;  /* cmp0: the period */
	PWM1(0x24) = 250;
	PWM1(0x00) = 0x1200; /* zerocmp, enalways */
	UART(0x18) = 124;    /* 115200 baud at 14.4 MHz */
	UART(0x08) = 1;
	UART(0x0C) = 1;
	print("tooling\n> ");
	MTIMECMP_HIGH = 0;
	for (uint32_t next = MTIME + TICK;; next += TICK) {
		MTIMECMP_LOW = next;
		__asm__ volatile("wfi");
		ticks++;
		if (ticks % 50 == 0) {
			GPIO(0x0C) ^= LED;
		}
		settings.total++;
		poll_button();
		poll_shell();
	}
}
