/*
 * costar_uart.h — what a UART's receiver finds out besides the byte.
 *
 * A UART's channel carries bytes.  What is wrong with them travels beside
 * them, as the flags of costar_chan_send_flagged() and
 * costar_chan_recv_flagged(), and is there only when something is: the trace
 * then has a `line` record before the frame's own.
 */
#ifndef COSTAR_UART_H
#define COSTAR_UART_H

#define COSTAR_UART_PARITY  0x01u /* the parity bit was wrong */
#define COSTAR_UART_FRAMING 0x02u /* the stop bit was low */
#define COSTAR_UART_NOISE   0x04u /* the samples of a bit differed */
#define COSTAR_UART_OVERRUN 0x08u /* the receiver lost the byte: it had no room */
/* The line was held low for longer than a byte.  The frame is one byte, 0, and is
 * sent once for each break.  A sender that knows its length sends it as the break
 * begins, as it does a byte; another when it is over, or known to be longer than
 * any receiver asks for.  A receiver that keeps time takes the line to be low from
 * the frame's arrival on, for as long as COSTAR_UART_BREAK_LENGTH() says. */
#define COSTAR_UART_BREAK   0x10u
#define COSTAR_UART_FLAGS   0x1Fu
/* With a break: how many bits long it was (0: not said). */
#define COSTAR_UART_BREAK_BITS(bits)  (((bits) & 0xFFu) << 8)
#define COSTAR_UART_BREAK_LENGTH(flags) (((flags) >> 8) & 0xFFu)

#endif /* COSTAR_UART_H */
