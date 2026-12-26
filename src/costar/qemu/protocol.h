/*
 * What costar and its QEMU plugin say to each other, over a socket pair.
 *
 * The plugin sends a report each time the guest stops, and costar answers
 * with a grant: how far the guest may run, and what reaches it now.  Both
 * are a header followed by `payload` bytes of records, each a
 * costar_qemu_record and its data, padded to 8 bytes.  The two processes run
 * on one host, so numbers are in its byte order.
 *
 * Copyright (c) 2026 the costar authors
 * SPDX-License-Identifier: MIT
 */
#ifndef COSTAR_QEMU_PROTOCOL_H
#define COSTAR_QEMU_PROTOCOL_H

#include <stdint.h>

#define COSTAR_QEMU_PROTOCOL 2u

/* What a stopped guest is doing. */
enum {
    COSTAR_QEMU_HELD = 0,    /* it goes on when it is granted time */
    COSTAR_QEMU_ENDED = 1,   /* it powered off, reset or panicked: `cause`; the last report */
    COSTAR_QEMU_FAILED = 2   /* the plugin can't go on: the payload is a message, without a record */
};

/* Why it ended. */
enum {
    COSTAR_QEMU_POWER_OFF = 0,
    COSTAR_QEMU_RESET = 1,
    COSTAR_QEMU_PANIC = 2,
    COSTAR_QEMU_HOST = 3 /* something on the host ended QEMU */
};

struct costar_qemu_report {
    uint32_t protocol;
    uint32_t state;
    uint32_t cause;
    uint32_t payload;
    uint64_t now;   /* the guest's virtual time, in ns since its power-on */
    uint64_t next;  /* it does nothing before this, unless something reaches it: `now`, or, asleep, its next
                       timer (UINT64_MAX: there is none) */
    uint64_t asleep_since; /* if `next` is later than `now` */
    uint64_t settling_points; /* how many so far (see the plugin) */
    uint64_t fingerprint; /* of their times: two runs that executed alike have the same */
};

struct costar_qemu_grant {
    uint64_t horizon; /* stop here at the latest; at least `now` */
    uint32_t payload;
    uint32_t reserved;
};

struct costar_qemu_record {
    uint32_t device; /* its position in the plugin's `device` arguments */
    uint32_t size;   /* bytes of data after this */
};

/* A GPIO record's data: the level of every line (bit n: line n). */
struct costar_qemu_levels {
    uint32_t levels;
};

#endif
