/*
 * Stack overflow — a thread with a 1 KiB stack that copies a 32 KiB message
 * onto it, as firmware that trusts a length field does.  costar stops the
 * machine at the thread's next costar call or switch, and names the thread.
 */
#include "tx_api.h"

#define MESSAGE_SIZE (32 * 1024)

static TX_THREAD parser;
static ULONG stack[1024 / sizeof(ULONG)];

static VOID parser_entry(ULONG length)
{
    volatile UCHAR message[length]; /* on the stack even with AddressSanitizer, which moves arrays of a fixed size */
    ULONG sum = 0;

    for (ULONG i = 0; i < length; i++) {
        message[i] = (UCHAR) (i + 1);
    }
    for (ULONG i = 0; i < length; i++) {
        sum += message[i];
    }
    costar_trace("checksum", sum);
    costar_trace("parsed", length);
}

VOID tx_application_define(VOID *first_unused_memory)
{
    (VOID) first_unused_memory;
    tx_thread_create(&parser, "parser", parser_entry, MESSAGE_SIZE, stack, sizeof(stack), 1, 1, TX_NO_TIME_SLICE, TX_AUTO_START);
}

int main(void)
{
    tx_kernel_enter();
    return 0;
}
