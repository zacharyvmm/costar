/*
 * busy_poll.c — lets time pass in firmware that doesn't wait for it.
 *
 * costar's CPU is infinitely fast: time only moves while firmware waits.  A
 * busy loop (`while (!ready) {}`) would therefore stop the whole world, and
 * work never takes time, so a deadline can't be missed.  Two image options
 * (cmake/CostarFirmware.cmake) make the compiler call this file from the
 * firmware's own code, which charges time at the machine's speed (its time
 * per basic block) through costar_cpu_work() and lets interrupts in:
 *
 *   INSTRUMENT, INSTRUMENT_KERNEL   every basic block costs its time
 *   (-fsanitize-coverage=trace-pc)
 *   YIELD_ON_VOLATILE               every volatile or atomic load costs as
 *   (yield_plugin/)                 much as a basic block; other code is free
 *
 * This file itself must not be compiled with either.
 */
#include "costar.h"

#ifndef COSTAR_POLL_BLOCKS
    #define COSTAR_POLL_BLOCKS    1000
#endif

/* Few enough that a loop on a flag sees it soon after it changes; enough that
 * the calls don't show in code that reads volatile data now and then. */
#ifndef COSTAR_POLL_LOADS
    #define COSTAR_POLL_LOADS    64
#endif

/* The function named here, if any, refreshes the port's own copy of the time
 * after time has passed (the Zephyr runner's). */
#ifdef COSTAR_BUSY_POLL_DONE
    void COSTAR_BUSY_POLL_DONE( void );
#else
    #define COSTAR_BUSY_POLL_DONE()
#endif

static void charge( unsigned blocks )
{
    costar_cpu_work( blocks );
    COSTAR_BUSY_POLL_DONE();
}

/* ── INSTRUMENT: called on every basic block ───────────────────────── */

static unsigned blocks;

void __sanitizer_cov_trace_pc( void )
{
    if( ++blocks < COSTAR_POLL_BLOCKS )
    {
        return;
    }

    blocks = 0;
    charge( COSTAR_POLL_BLOCKS );
}

/* ── YIELD_ON_VOLATILE: the plugin counts loads down, inline ───────── */

int costar_loads_left = COSTAR_POLL_LOADS;

/* Called when costar_loads_left has reached 0. */
void costar_loads_spent( void )
{
    costar_loads_left = COSTAR_POLL_LOADS;
    charge( COSTAR_POLL_LOADS );
}
