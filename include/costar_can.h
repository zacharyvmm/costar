/*
 * costar_can.h — how a CAN controller and a CAN bus talk.
 *
 * A CAN controller is a channel whose frames are CAN frames: the identifier,
 * big-endian, with flags in the 3 bits above its 29 (0x80000000 extended,
 * 0x40000000 remote, 0x20000000 CAN FD), the DLC (plus 0x80 for a bit rate
 * switch), and the data.
 *
 * On a plain wire that is all there is.  A bus ([[can]] in a scenario) also
 * arbitrates, acknowledges, and counts errors, which it does for the
 * controllers that ask it to: costar_chan_medium() says whether a channel is on
 * one.  Such a controller joins the bus when it starts, offers its frames, and
 * is told what became of them.  These messages are channel frames with one of
 * the kinds below in their flags.  Frames from the bus without flags are those
 * that arrived.
 *
 * A device that never joins (a script, a sensor's model, older firmware) takes
 * part as a plain controller: it acknowledges, hears everything, and its frames
 * are sent again until they get through.
 */
#ifndef COSTAR_CAN_H
#define COSTAR_CAN_H

#define COSTAR_CAN_KIND(flags) ((flags) >> 28)
#define COSTAR_CAN_FLAGS(kind, slot) ((uint32_t)(kind) << 28 | (uint32_t)(slot))
#define COSTAR_CAN_SLOT(flags) ((flags) & 0xFFu)
#define COSTAR_CAN_NO_SLOT 0xFFu

/* ── To the bus ─────────────────────────────────────────────────────── */

/* Take part from now on, or with other settings: COSTAR_CAN_JOIN_SIZE bytes,
 * the nominal bit rate and that of the data of CAN FD (0: the controller has no
 * CAN FD), 4 bytes each, big-endian, and COSTAR_CAN_JOIN_* options.  Starts the
 * recovery from bus-off.
 */
#define COSTAR_CAN_JOIN 1u
#define COSTAR_CAN_JOIN_SIZE 9u
#define COSTAR_CAN_JOIN_SILENT 0x01u /* it listens and never drives the bus */
#define COSTAR_CAN_JOIN_FIFO 0x02u   /* its frames go out in the order it offers them, not by urgency */
/* Leave the bus.  Its offers are forgotten. */
#define COSTAR_CAN_LEAVE 2u
/* Send this CAN frame, which is in the controller's mailbox `slot` (below
 * COSTAR_CAN_NO_SLOT), until it gets through.
 */
#define COSTAR_CAN_OFFER 3u
#define COSTAR_CAN_ONE_SHOT 0x100u /* or try once */
/* Send it no more.  SENT, LOST or ERROR with COSTAR_CAN_OVER, or WITHDRAWN
 * answers.
 */
#define COSTAR_CAN_WITHDRAW 4u
/* Recover from bus-off. */
#define COSTAR_CAN_RECOVER 5u

/* The machine lost its power, or was reset: the controller is as new.  With
 * COSTAR_CAN_PLAIN, on the bus as a plain one.  costar says this by itself when a
 * machine is switched off and on; a controller that is reset, itself.
 */
#define COSTAR_CAN_RESET 6u
#define COSTAR_CAN_PLAIN 0x100u

/* ── From the bus ───────────────────────────────────────────────────── */

/* Each has COSTAR_CAN_NEWS_SIZE bytes: the controller's COSTAR_CAN_STATE_*, what
 * went wrong (COSTAR_CAN_ERROR_*), and its transmit and receive error counters
 * (255: that, or more).
 */
#define COSTAR_CAN_NEWS_SIZE 4u
#define COSTAR_CAN_SENT 8u  /* the frame in `slot` got through */
#define COSTAR_CAN_LOST 9u  /* it lost arbitration */
#define COSTAR_CAN_FAILED 10u /* an error, with the controller's own frame in `slot`, or another's (NO_SLOT) */
#define COSTAR_CAN_NEWS 11u /* the counters or the state changed */
#define COSTAR_CAN_WITHDRAWN 12u
/* With LOST and FAILED: the bus won't try this frame again. */
#define COSTAR_CAN_OVER 0x200u

#define COSTAR_CAN_STATE_ACTIVE 0u
#define COSTAR_CAN_STATE_WARNING 1u /* a counter is 96 or more */
#define COSTAR_CAN_STATE_PASSIVE 2u /* 128 or more */
#define COSTAR_CAN_STATE_BUS_OFF 3u

/* As the last error code of Bosch's controllers and those after them. */
#define COSTAR_CAN_ERROR_NONE 0u
#define COSTAR_CAN_ERROR_STUFF 1u
#define COSTAR_CAN_ERROR_FORM 2u
#define COSTAR_CAN_ERROR_ACK 3u  /* nobody acknowledged the frame */
#define COSTAR_CAN_ERROR_BIT1 4u /* sent a recessive bit and saw a dominant one */
#define COSTAR_CAN_ERROR_BIT0 5u /* sent a dominant bit and saw a recessive one */
#define COSTAR_CAN_ERROR_CRC 6u

#endif /* COSTAR_CAN_H */
