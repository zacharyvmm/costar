/*
 * image_libc.c — libc functions with hidden state, one state per image.
 *
 * Images share the process's libc, and with it the state some functions keep:
 * one machine's rand() would then depend on what other machines, earlier runs
 * and earlier boots called.  The definitions here keep that state in the
 * image, so each loaded copy (each machine, each boot) starts afresh, and a
 * replayed run repeats exactly.  Wall-clock time would break that too, so
 * time comes from the virtual clock, which starts at 0 like a board's.
 *
 * They are weak: firmware that has its own rand() uses it.  rand(), random()
 * and the drand48() family give the numbers that glibc's give, on every host.
 *
 * image_stub.c includes this file, so that no image can be linked without it.
 */
#include <locale.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#define IMAGE_LIBC    __attribute__((weak))

#ifdef _WIN32
    #include "image_libc_windows.h"
#endif
#ifndef _WIN32
    #define CLOCK_GETTIME    clock_gettime
    #define TIMESPEC         struct timespec
    #define TIMEGM           timegm
#endif
#ifdef __APPLE__
    #define SETSTATE_ARGUMENT    const char *
#else
    #define SETSTATE_ARGUMENT    char *
#endif

IMAGE_LIBC void srandom(unsigned int seed); /* Windows has none to declare */

static void unsupported(const char *message)
{
    costar_log(message, strlen(message));
    costar_cpu_stop(1);
}

/* ── rand(), random() ─────────────────────────────────────────────────
 *
 * An additive feedback generator, x[i] = x[i-3] + x[i-31], over the last 31
 * values.  A linear congruential generator fills it from the seed, and the
 * first 310 results are dropped. */

#define LAG          31
#define SHORT_LAG    3

static uint32_t random_values[LAG];
static unsigned random_next = LAG;  /* LAG: not seeded */

static uint32_t next_random(void)
{
    if (random_next == LAG) {
        srandom(1);
    }
    const uint32_t value = random_values[random_next] += random_values[(random_next + LAG - SHORT_LAG) % LAG];
    random_next = (random_next + 1) % LAG;
    return value >> 1;
}

IMAGE_LIBC void srandom(unsigned int seed)
{
    int64_t value = (int32_t)(seed == 0 ? 1 : seed);
    random_values[0] = (uint32_t)value;
    for (int i = 1; i < LAG; i++) {
        value = value * 16807 % 2147483647;
        if (value < 0) {
            value += 2147483647;
        }
        random_values[i] = (uint32_t)value;
    }
    random_next = SHORT_LAG;
    for (int i = 0; i < 10 * LAG; i++) {
        next_random();
    }
}

IMAGE_LIBC long random(void) { return (long)next_random(); }
IMAGE_LIBC void srand(unsigned int seed) { srandom(seed); }
IMAGE_LIBC int rand(void) { return (int)(next_random() & RAND_MAX); }

IMAGE_LIBC char *initstate(unsigned int seed, char *state, size_t size)
{
    (void)seed; (void)state; (void)size;
    unsupported("costar: firmware called initstate(), which costar doesn't support: use srandom()");
    return NULL;
}

IMAGE_LIBC char *setstate(SETSTATE_ARGUMENT state)
{
    (void)state;
    unsupported("costar: firmware called setstate(), which costar doesn't support: use srandom()");
    return NULL;
}

/* The caller keeps the state; here for the same numbers on every host. */
IMAGE_LIBC int rand_r(unsigned int *seed)
{
    static const unsigned bits[] = { 11, 10, 10 };
    uint32_t next = *seed;
    uint32_t result = 0;

    for (int i = 0; i < 3; i++) {
        next = next * 1103515245u + 12345u;
        result = result << bits[i] | ((next >> 16) & ((1u << bits[i]) - 1));
    }
    *seed = next;
    return (int)(result & RAND_MAX);
}

/* ── drand48() and its family (POSIX) ─────────────────────────────────── */

#define MASK48    0xffffffffffffull

static uint64_t rand48_x;
static uint64_t rand48_a = 0x5deece66dull;
static uint64_t rand48_c = 0xb;

static uint64_t from_words(const unsigned short w[3])
{
    return (uint64_t)w[2] << 32 | (uint64_t)w[1] << 16 | w[0];
}

static void to_words(uint64_t x, unsigned short w[3])
{
    w[0] = (unsigned short)x;
    w[1] = (unsigned short)(x >> 16);
    w[2] = (unsigned short)(x >> 32);
}

static uint64_t next48(uint64_t x) { return (x * rand48_a + rand48_c) & MASK48; }

static uint64_t next48_words(unsigned short w[3])
{
    const uint64_t x = next48(from_words(w));
    to_words(x, w);
    return x;
}

static double real48(uint64_t x) { return (double)x / (double)(MASK48 + 1); }
static long nonnegative48(uint64_t x) { return (long)(x >> 17); }
static long signed48(uint64_t x) { return (long)(int32_t)(uint32_t)(x >> 16); }

IMAGE_LIBC double drand48(void) { return real48(rand48_x = next48(rand48_x)); }
IMAGE_LIBC long lrand48(void) { return nonnegative48(rand48_x = next48(rand48_x)); }
IMAGE_LIBC long mrand48(void) { return signed48(rand48_x = next48(rand48_x)); }
IMAGE_LIBC double erand48(unsigned short x[3]) { return real48(next48_words(x)); }
IMAGE_LIBC long nrand48(unsigned short x[3]) { return nonnegative48(next48_words(x)); }
IMAGE_LIBC long jrand48(unsigned short x[3]) { return signed48(next48_words(x)); }

IMAGE_LIBC unsigned short *seed48(unsigned short x[3])
{
    static unsigned short previous[3];

    to_words(rand48_x, previous);
    rand48_x = from_words(x);
    rand48_a = 0x5deece66dull;
    rand48_c = 0xb;
    return previous;
}

IMAGE_LIBC void srand48(long seed)
{
    unsigned short x[3] = { 0x330e, (unsigned short)seed, (unsigned short)((unsigned long)seed >> 16) };
    seed48(x);
}

IMAGE_LIBC void lcong48(unsigned short p[7])
{
    rand48_x = from_words(p);
    rand48_a = from_words(p + 3);
    rand48_c = p[6];
}

/* ── Strings and locale ───────────────────────────────────────────────── */

IMAGE_LIBC char *strtok(char *restrict string, const char *restrict separators)
{
    static char *rest;

    char *token = string != NULL ? string : rest;
    if (token == NULL) {
        return NULL;
    }
    token += strspn(token, separators);
    if (*token == '\0') {
        rest = NULL;
        return NULL;
    }
    rest = token + strcspn(token, separators);
    if (*rest == '\0') {
        rest = NULL;
    } else {
        *rest++ = '\0';
    }
    return token;
}

/* The locale is the whole process's, costar's own output included, so
 * firmware has only the one that embedded libcs have. */
IMAGE_LIBC char *setlocale(int category, const char *locale)
{
    static char c_locale[] = "C";

    (void)category;
    if (locale == NULL || *locale == '\0' || strcmp(locale, "C") == 0 || strcmp(locale, "POSIX") == 0) {
        return c_locale;
    }
    return NULL;
}

/* ── Time ─────────────────────────────────────────────────────────────── */

static costar_time virtual_time(void)
{
    return host != NULL ? costar_now() : 0;  /* constructors run before the image is attached */
}

IMAGE_LIBC int CLOCK_GETTIME(clockid_t clock, TIMESPEC *now)
{
    const costar_time ns = virtual_time();

    (void)clock;
    now->tv_sec = (time_t)(ns / 1000000000u);
    now->tv_nsec = (long)(ns % 1000000000u);
    return 0;
}

IMAGE_LIBC int gettimeofday(struct timeval *restrict now, void *restrict timezone)
{
    const costar_time us = virtual_time() / 1000;

    (void)timezone;
    now->tv_sec = (time_t)(us / 1000000u);
    now->tv_usec = (int)(us % 1000000u);
    return 0;
}

IMAGE_LIBC time_t time(time_t *out)
{
    const time_t now = (time_t)(virtual_time() / 1000000000u);

    if (out != NULL) {
        *out = now;
    }
    return now;
}

IMAGE_LIBC int timespec_get(struct timespec *now, int base)
{
    const costar_time ns = virtual_time();

    if (base != TIME_UTC) {
        return 0;
    }
    now->tv_sec = (time_t)(ns / 1000000000u);
    now->tv_nsec = (long)(ns % 1000000000u);
    return base;
}

IMAGE_LIBC clock_t clock(void) { return (clock_t)(virtual_time() / (1000000000u / CLOCKS_PER_SEC)); }

/* Local time is UTC, not the time zone of the host that happens to run this. */
static struct tm calendar_time;

IMAGE_LIBC struct tm *gmtime(const time_t *t) { return gmtime_r(t, &calendar_time); }
#ifndef _WIN32
IMAGE_LIBC struct tm *localtime_r(const time_t *restrict t, struct tm *restrict out) { return gmtime_r(t, out); }
#endif
IMAGE_LIBC struct tm *localtime(const time_t *t) { return gmtime(t); }
IMAGE_LIBC time_t mktime(struct tm *t) { return TIMEGM(t); }

IMAGE_LIBC char *asctime(const struct tm *t)
{
    static char text[64];
    return asctime_r(t, text);
}

IMAGE_LIBC char *ctime(const time_t *t) { return asctime(localtime(t)); }
#ifndef _WIN32
IMAGE_LIBC char *ctime_r(const time_t *t, char *text)
{
    struct tm calendar;
    return asctime_r(localtime_r(t, &calendar), text);
}
#endif
