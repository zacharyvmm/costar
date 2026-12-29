/*
 * Bare probe — costar.h without an RTOS: an image is a reset vector and an
 * ISR.  Register 0 of the "probe" device selects what it does:
 *
 *   1  interrupts: software pends one, masked and unmasked; an ISR pends
 *      another; the highest lines; a cancelled timer
 *   2  busy time: IRQs from a timer and a device come at their time, unless
 *      masked or during an ISR, and the busy time still adds up
 *   3  libc functions with hidden state, then a sleep of 1 ms, and again
 *   4  crashes (SIGSEGV) at 1 ms, after some console text
 *   5  aborts (SIGABRT)
 *   6  hangs: a loop that makes no costar calls
 *   7  pends an IRQ line there isn't
 *   8  uses libc functions that costar refuses
 *   9  writes to standard output and standard error, and finishes
 *  10  calendar time, 1.5 s after the reset
 *  11  draws from the host's sources of entropy, if it has them
 *  12  shows its time zone
 *
 * Used by tests/cpu_test.cpp and tests/cli.
 */
#ifdef _WIN32
    #define _CRT_RAND_S /* rand_s() */
#endif
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifndef _WIN32
    #include <fcntl.h>
    #include <poll.h>
    #include <signal.h>
    #include <sys/file.h>
    #include <sys/random.h>
    #include <unistd.h>
#endif

#include "costar.h"

#ifdef _WIN32 /* its headers have none of these; every image does (image_libc.c) */
long random(void);
long lrand48(void);
char *initstate(unsigned int seed, char *state, size_t size);
#endif

#define US(us)        ((costar_time)(us) * 1000)

#define SOFTWARE_IRQ  3
#define SECOND_IRQ    4
#define TIMER_IRQ     5
#define SLOW_IRQ      6
#define WAKE_IRQ      7
#define DEVICE_IRQ    9
#define LAST_IRQ      (COSTAR_IRQ_LINES - 1)

static uint32_t now_us(void) { return (uint32_t)(costar_now() / 1000); }

static int isr(unsigned irq)
{
    switch (irq) {
    case SOFTWARE_IRQ:
        costar_irq_pend(SECOND_IRQ); /* runs after this one: ISRs don't nest */
        costar_trace("isr_software", now_us());
        break;
    case SECOND_IRQ: costar_trace("isr_second", now_us()); break;
    case TIMER_IRQ: costar_trace("isr_timer", now_us()); break;
    case SLOW_IRQ:
        costar_timer_set(TIMER_IRQ, costar_now() + US(10));
        costar_cpu_poll(US(50));
        costar_trace("isr_slow_done", now_us());
        break;
    case DEVICE_IRQ: costar_trace("isr_device", now_us()); break;
    case LAST_IRQ: costar_trace("isr_last", now_us()); break;
    default: break;
    }
    return 0;
}

static void switch_context(void) {}

static void sleep_until(costar_time at)
{
    costar_timer_set(WAKE_IRQ, at);
    while (costar_now() < at) {
        costar_cpu_halt();
    }
}

static void interrupts(void)
{
    const unsigned key = costar_irq_lock();
    costar_irq_pend(SOFTWARE_IRQ);
    costar_trace("pended_masked", now_us());
    costar_irq_unlock(key);
    costar_trace("unmasked", now_us());

    costar_irq_pend(SECOND_IRQ);
    costar_trace("pended_unmasked", now_us());

    costar_timer_set(LAST_IRQ, US(300));
    costar_timer_set(TIMER_IRQ, US(200));
    costar_timer_set(TIMER_IRQ, US(400)); /* moved: no longer the earliest */
    costar_timer_set(SECOND_IRQ, US(100));
    costar_timer_set(SECOND_IRQ, COSTAR_NEVER);
    sleep_until(US(500));
    costar_trace("slept", now_us());
}

static void busy_time(void)
{
    costar_timer_set(TIMER_IRQ, US(1500));
    costar_cpu_poll(US(5000)); /* a device IRQ at 3000 us too */
    costar_trace("poll_done", now_us());

    unsigned key = costar_irq_lock();
    costar_timer_set(TIMER_IRQ, US(6000));
    costar_cpu_poll(US(2000));
    costar_trace("masked_poll_done", now_us());
    costar_irq_unlock(key);

    /* The ISR takes 50 us of its own, on top of this code's 1000. */
    costar_timer_set(SLOW_IRQ, US(7100));
    costar_cpu_poll(US(1000));
    costar_trace("interrupted_poll_done", now_us());
}

static void libc_state(void)
{
    char words[] = "7,8,9";
    static char *words_left;
    const time_t seconds = 86400 * 365; /* 1971 */

    for (int round = 0; round < 2; round++) {
        costar_trace("rand", (uint32_t)rand());
        costar_trace("random", (uint32_t)random());
        costar_trace("lrand48", (uint32_t)lrand48());
        words_left = strtok(round == 0 ? words : NULL, ",");
        costar_trace("strtok", (uint32_t)atoi(words_left));
        costar_trace("year", 1900 + (uint32_t)localtime(round == 0 ? &(time_t){ 0 } : &seconds)->tm_year);
        costar_trace("time_ms", (uint32_t)(clock() / (CLOCKS_PER_SEC / 1000)));
        sleep_until(costar_now() + US(1000));
    }
    srand((unsigned)time(NULL));
    costar_trace("seeded_by_time", (uint32_t)rand());
}

static void calendar_time(void)
{
    struct tm second_of_january = { .tm_year = 70, .tm_mday = 2 };
    const time_t t = mktime(&second_of_january);
    struct timespec now = { 0 };

    costar_trace("mktime", (uint32_t)t);
#ifndef _WIN32
    char text[32];
    costar_log(ctime_r(&t, text), 24); /* without its newline */
#endif
    sleep_until(US(1500000));
    costar_trace("timespec_get", (uint32_t)timespec_get(&now, TIME_UTC));
    costar_trace("ms", (uint32_t)(now.tv_sec * 1000 + now.tv_nsec / 1000000));
}

static void entropy(void)
{
    for (int i = 0; i < 2; i++) {
        unsigned int value = 0;
#ifdef _WIN32
        const int drawn = rand_s(&value) == 0;
#elif defined(__APPLE__)
        const int drawn = getentropy(&value, sizeof(value)) == 0;
#else
        const int drawn = getrandom(&value, sizeof(value), 0) == sizeof(value);
#endif
        costar_trace(drawn ? "entropy" : "no_entropy", value);
    }
}

static void time_zone(void)
{
    const time_t start_of_1971 = 86400 * 365;
    const struct tm unknown = { .tm_year = 71, .tm_mday = 1 };
    char text[64];

    tzset();
    costar_log(text, strftime(text, sizeof(text), "%Y %s %012s %%s", localtime(&start_of_1971)));
    costar_log(text, strftime(text, sizeof(text), "%Z %z", &unknown));
#ifndef _WIN32
    costar_trace("timezone", (uint32_t)timezone);
    costar_log(tzname[0], strlen(tzname[0]));
#endif
}

// Take 1.2 s of the host's time, one process after another: as if there were
// one processor for all.  Or as if there were memory for one: die at once if
// another has it.
static void one_at_a_time(bool wait) {
#ifndef _WIN32
    const int lock = open(getenv("COSTAR_TEST_LOCK"), O_CREAT | O_RDWR, 0600);
    if (flock(lock, wait ? LOCK_EX : LOCK_EX | LOCK_NB) != 0) raise(SIGKILL);
    poll(NULL, 0, 1200);
    close(lock);
    costar_trace("had_its_turn", 1);
#endif
}

// Be killed the first time, and only then: when COSTAR_TEST_TRIED isn't there.
static void killed_once(void) {
#ifndef _WIN32
    if (open(getenv("COSTAR_TEST_TRIED"), O_CREAT | O_EXCL, 0600) >= 0) raise(SIGKILL);
    costar_trace("had_its_turn", 1);
#endif
}

void costar_image_reset(void)
{
    costar_cpu_init(isr, switch_context);
    switch (costar_reg_read(costar_dev("probe"), 0)) {
    case 1: interrupts(); break;
    case 2: busy_time(); break;
    case 3: libc_state(); break;
    case 4:
        costar_log("about to crash", strlen("about to crash"));
        sleep_until(US(1000));
        costar_trace("crashing", 1);
        *(volatile int *)16 = 1;
        break;
    case 5: abort();
    case 6:
        for (volatile int i = 0;; i = !i) {
        }
    case 7: costar_irq_pend(COSTAR_IRQ_LINES); break;
    case 8: {
        static char state[128];
        initstate(1, state, sizeof(state));
        break;
    }
    case 9:
        printf("printed by firmware\n");
        fprintf(stderr, "warned by firmware\n");
        break;
    case 10: calendar_time(); break;
    case 11: entropy(); break;
    case 12: time_zone(); break;
    case 13: one_at_a_time(true); break;
    case 14: one_at_a_time(false); break;
    case 15: killed_once(); break;
    default: costar_cpu_stop(1);
    }
    costar_cpu_stop(0);
}
