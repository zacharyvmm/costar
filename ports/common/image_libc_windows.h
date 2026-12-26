/*
 * image_libc_windows.h — image_libc.c's definitions as Windows programs call
 * them (MinGW-w64's headers; 64-bit).  Included by image_libc.c only.
 *
 * Firmware compiled with those headers calls some functions through a pointer
 * that the linker makes for a DLL's function, __imp_<name>, and others by the
 * name of their 64-bit variant.  Defined here, neither reaches the DLL's.
 */

#undef rand_r /* a macro there, for rand() */

/* clock_gettime() and localtime_r() are inline functions that call these. */
#define CLOCK_GETTIME    clock_gettime64
#define TIMESPEC         struct _timespec64
#define TIMEGM           _mkgmtime

IMAGE_LIBC errno_t localtime_s(struct tm *out, const time_t *t) { return gmtime_s(out, t); }

#define CALLED_AS_IMPORTED(name, function) \
    __attribute__((weak, used)) void *const __imp_##name = (void *)(function)

CALLED_AS_IMPORTED(rand, rand);
CALLED_AS_IMPORTED(srand, srand);
CALLED_AS_IMPORTED(rand_s, rand_s);
CALLED_AS_IMPORTED(strtok, strtok);
CALLED_AS_IMPORTED(setlocale, setlocale);
CALLED_AS_IMPORTED(clock, clock);
CALLED_AS_IMPORTED(asctime, asctime);
CALLED_AS_IMPORTED(_time64, time);
CALLED_AS_IMPORTED(_gmtime64, gmtime);
CALLED_AS_IMPORTED(_localtime64, localtime);
CALLED_AS_IMPORTED(_localtime64_s, localtime_s);
CALLED_AS_IMPORTED(_ctime64, ctime);
CALLED_AS_IMPORTED(_mktime64, mktime);
CALLED_AS_IMPORTED(_timespec64_get, timespec_get);
CALLED_AS_IMPORTED(strftime, strftime);
CALLED_AS_IMPORTED(_tzset, _tzset);
CALLED_AS_IMPORTED(tzset, tzset);
