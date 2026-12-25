/*
 * ThreadX port for costar — tx_port.h
 *
 * Types and macros that ThreadX's portable C (common/inc, common/src) asks of
 * a port.  tx_costar.c has the functions, and says how they map to costar.
 *
 * Settings an application can make in its tx_user.h, besides ThreadX's own:
 *   - TX_COSTAR_TICK_IRQ (default 0): the IRQ line used for the tick.  Use
 *     tx_costar_irq_connect() for the other lines.
 *   - TX_TIMER_TICKS_PER_SECOND (ThreadX's, default 100): the tick's rate.
 */
#ifndef TX_PORT_H
#define TX_PORT_H

#ifdef TX_INCLUDE_USER_DEFINE_FILE
#include "tx_user.h"
#endif

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "costar.h"

/* ── Types ─────────────────────────────────────────────────────────── */

/* ThreadX's words are the target's: a ULONG has 32 bits whatever the host's
 * `long` has, so tick counts wrap and messages are sized as on the MCU. */
typedef void VOID;
typedef char CHAR;
typedef unsigned char UCHAR;
typedef int INT;
typedef unsigned int UINT;
typedef int LONG;
typedef unsigned int ULONG;
typedef short SHORT;
typedef unsigned short USHORT;
typedef uint64_t ULONG64;
#define ULONG64_DEFINED

/* In a 64-bit build a pointer doesn't fit in a ULONG.  ThreadX keeps two in
 * ULONGs of its own, and lets the port give them wider places, as its Linux
 * port does: byte pools' free marks and links (ALIGN_TYPE), and the thread
 * that a timeout belongs to.  An application that passes a pointer as a
 * thread's or timer's ULONG argument needs a 32-bit build. */
#if UINTPTR_MAX > UINT32_MAX
#define ALIGN_TYPE_DEFINED
typedef uintptr_t ALIGN_TYPE;
#define TX_BYTE_BLOCK_FREE ((ALIGN_TYPE) 0xFFFFEEEEFFFFEEEE)
#define TX_TIMER_INTERNAL_EXTENSION VOID *tx_timer_internal_extension_ptr;
#define TX_THREAD_CREATE_TIMEOUT_SETUP(t)                                        \
    (t)->tx_thread_timer.tx_timer_internal_timeout_function = _tx_thread_timeout; \
    (t)->tx_thread_timer.tx_timer_internal_timeout_param = 0;                    \
    (t)->tx_thread_timer.tx_timer_internal_extension_ptr = (t);
#define TX_THREAD_TIMEOUT_POINTER_SETUP(t) \
    (t) = (TX_THREAD *) _tx_timer_expired_timer_ptr->tx_timer_internal_extension_ptr;
#endif

/* ── Sizes ─────────────────────────────────────────────────────────── */

#ifndef TX_MAX_PRIORITIES
#define TX_MAX_PRIORITIES 32
#endif
#ifndef TX_MINIMUM_STACK
#define TX_MINIMUM_STACK 200
#endif
#ifndef TX_TIMER_THREAD_STACK_SIZE
#define TX_TIMER_THREAD_STACK_SIZE 1024
#endif
#ifndef TX_TIMER_THREAD_PRIORITY
#define TX_TIMER_THREAD_PRIORITY 0
#endif

/* ── Interrupts ────────────────────────────────────────────────────── */

/* An interrupt posture is a costar_irq_lock() key. */
#define TX_INT_DISABLE 0
#define TX_INT_ENABLE COSTAR_IRQS_ENABLED
#define TX_INTERRUPT_SAVE_AREA UINT tx_saved_posture;
#define TX_DISABLE tx_saved_posture = costar_irq_lock();
#define TX_RESTORE costar_irq_unlock(tx_saved_posture);
#define TX_BLOCK_POOL_DISABLE TX_DISABLE
#define TX_BYTE_POOL_DISABLE TX_DISABLE
#define TX_EVENT_FLAGS_GROUP_DISABLE TX_DISABLE
#define TX_MUTEX_DISABLE TX_DISABLE
#define TX_QUEUE_DISABLE TX_DISABLE
#define TX_SEMAPHORE_DISABLE TX_DISABLE

/* Install the handler for an IRQ line.  Handlers are plain functions that
 * make the calls ThreadX allows in ISRs; the port saves and restores the
 * context around them. */
VOID tx_costar_irq_connect(UINT irq, VOID (*handler)(VOID));

/* ── Threads ───────────────────────────────────────────────────────── */

/* Each ThreadX thread runs on a costar thread, kept in its control block and
 * discarded when ThreadX deletes or resets the thread. */
#define TX_THREAD_EXTENSION_0 costar_thread tx_thread_costar;
#define TX_THREAD_EXTENSION_1
#define TX_THREAD_EXTENSION_2
#define TX_THREAD_EXTENSION_3
struct TX_THREAD_STRUCT;
VOID _tx_costar_thread_free(struct TX_THREAD_STRUCT *thread_ptr);
#define TX_THREAD_DELETE_PORT_COMPLETION(t) _tx_costar_thread_free(t);
#define TX_THREAD_RESET_PORT_COMPLETION(t) _tx_costar_thread_free(t);

/* ── Event trace ───────────────────────────────────────────────────── */

/* Virtual microseconds. */
#ifndef TX_TRACE_TIME_SOURCE
#define TX_TRACE_TIME_SOURCE ((ULONG) (costar_now() / 1000))
#endif
#ifndef TX_TRACE_TIME_MASK
#define TX_TRACE_TIME_MASK 0xFFFFFFFFUL
#endif

/* ── Not needed here ───────────────────────────────────────────────── */

/* ThreadX requires a port to define these. */
#define TX_PORT_SPECIFIC_BUILD_OPTIONS 0
#define TX_INLINE_INITIALIZATION
#ifndef TX_THREAD_USER_EXTENSION
#define TX_THREAD_USER_EXTENSION
#endif
#define TX_BLOCK_POOL_EXTENSION
#define TX_BYTE_POOL_EXTENSION
#define TX_EVENT_FLAGS_GROUP_EXTENSION
#define TX_MUTEX_EXTENSION
#define TX_QUEUE_EXTENSION
#define TX_SEMAPHORE_EXTENSION
#define TX_TIMER_EXTENSION
#define TX_THREAD_CREATE_EXTENSION(p)
#define TX_THREAD_DELETE_EXTENSION(p)
#define TX_THREAD_COMPLETED_EXTENSION(p)
#define TX_THREAD_TERMINATED_EXTENSION(p)
#define TX_BLOCK_POOL_CREATE_EXTENSION(p)
#define TX_BYTE_POOL_CREATE_EXTENSION(p)
#define TX_EVENT_FLAGS_GROUP_CREATE_EXTENSION(p)
#define TX_MUTEX_CREATE_EXTENSION(p)
#define TX_QUEUE_CREATE_EXTENSION(p)
#define TX_SEMAPHORE_CREATE_EXTENSION(p)
#define TX_TIMER_CREATE_EXTENSION(p)
#define TX_BLOCK_POOL_DELETE_EXTENSION(p)
#define TX_BYTE_POOL_DELETE_EXTENSION(p)
#define TX_EVENT_FLAGS_GROUP_DELETE_EXTENSION(p)
#define TX_MUTEX_DELETE_EXTENSION(p)
#define TX_QUEUE_DELETE_EXTENSION(p)
#define TX_SEMAPHORE_DELETE_EXTENSION(p)
#define TX_TIMER_DELETE_EXTENSION(p)

#ifdef TX_THREAD_INIT
CHAR _tx_version_id[] = "ThreadX port for costar";
#else
extern CHAR _tx_version_id[];
#endif

#endif /* TX_PORT_H */
