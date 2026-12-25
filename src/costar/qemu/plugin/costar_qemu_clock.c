/*
 * costar's clock inside QEMU: holds a guest to the virtual time costar grants
 * it, and carries frames between its devices and costar.
 *
 * Copyright (c) 2026 the costar authors
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This program is free software; you can redistribute it and/or modify it under
 * the terms of the GNU General Public License as published by the Free Software
 * Foundation; either version 2 of the License, or (at your option) any later
 * version.  It is distributed WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See
 * LICENSES/GPL-2.0-or-later.txt, which comes with it.
 *
 * To build it, from the directory that has src/ and LICENSES/:
 *   cc -O2 -shared -fPIC -o costar-qemu-clock.so src/costar/qemu/plugin/costar_qemu_clock.c
 *
 * This one file is under QEMU's licence, because it calls QEMU's internal
 * functions.  It is built as a plugin of its own that only QEMU loads
 * (-plugin); costar never links it, and talks to it over a socket pair
 * (protocol.h).
 *
 * How time is held.  QEMU runs with -icount shift=N,sleep=off, where virtual
 * time is the number of instructions executed, and jumps to the next timer
 * when every CPU waits for an interrupt.  QEMU never executes past its next
 * virtual timer, so a timer of ours stops the guest at an exact instruction:
 * its callback blocks until costar grants more time.
 *
 * How host events are held.  Disk I/O, bottom halves and anything else in
 * QEMU's main loop finish at whatever moment the host gets to them, which
 * would make interrupts arrive at a different instruction on each run.  So
 * the main loop is parked while the guest executes.  It runs only at settling
 * points, which depend on virtual time alone: when every CPU has gone idle,
 * and after each `quantum` ns of execution without that.  There the guest is
 * held until everything outstanding has finished.
 *
 * Two of QEMU's threads matter, and QEMU's big lock (the BQL) orders them.
 * The vCPU thread executes all CPUs in turn (under -icount) and runs virtual
 * timers.  The main thread moves time on while every CPU is idle.
 *
 * How CPUs keep taking the same turns.  Another thread that wants the vCPU
 * thread's attention ends the running CPU's turn early, and what executes next
 * then depends on when that was.  So the main thread touches it only while it
 * sleeps, and QEMU's memory reclaim (RCU) not at all.
 *
 * How disk requests keep finishing in the same order.  A worker thread does
 * them, and QEMU passes on whatever it finds done, the newest first.  So there
 * is one worker, and whoever gives it a request waits until it has done it.
 * The guest still learns of that at the next settling point.
 *
 * The plugin is also preloaded (LD_PRELOAD), to be in the C library's place
 * where threads wait for each other, and where QEMU sizes the guest's TLBs by
 * the time of day.
 *
 * QEMU's internal functions come from the program itself, by name.  Builds
 * with loadable modules export them (--enable-modules, as Debian, Ubuntu and
 * Fedora build it); without them the plugin reports what is missing.
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include "../protocol.h"

#define EXPORT __attribute__((visibility("default")))
#define NEVER INT64_MAX
#define CLOCK_VIRTUAL 1 /* QEMU_CLOCK_VIRTUAL */
#define SCALE_NS 1
/* An attribute of our timer only.  QEMU itself uses bit 0 and ignores others,
 * but can leave timers with one out when it looks for the next. */
#define OUR_TIMER 2
#define MAX_DEVICES 32
#define GPIO_LINES 8

EXPORT int qemu_plugin_version = 2;

/* ── QEMU's functions, looked up in the running program ──────────────── */

typedef void timer_fn(void *opaque);
typedef void irq_fn(void *opaque, int n, int level);
typedef struct { void (*notify)(void *self, void *data); void *next, **prev; } notifier;
struct chardev_info { const char *label, *filename; bool in_use; };
struct chardev_list { struct chardev_list *next; const struct chardev_info *value; };

static struct {
    void (*bql_lock_impl)(const char *file, int line);
    void (*bql_unlock)(void);
    bool (*all_cpu_threads_idle)(void);
    bool (*runstate_is_running)(void);
    int (*qemu_shutdown_requested_get)(void);
    int (*qemu_reset_requested_get)(void);
    int64_t (*qemu_clock_get_ns)(int clock);
    int64_t (*icount_to_ns)(int64_t instructions);
    void (*timer_init_full)(void *timer, void *group, int clock, int scale, int attributes, timer_fn *, void *);
    void (*timer_mod_ns)(void *timer, int64_t at);
    void (*main_loop_poll_add_notifier)(notifier *);
    void *(*qemu_get_aio_context)(void);
    void (*aio_bh_schedule_oneshot_full)(void *context, timer_fn *, void *, const char *name);
    int (*g_main_context_pending)(void *context);
    int (*g_main_context_iteration)(void *context, int may_block);
    void *(*qemu_chr_find)(const char *id);
    struct chardev_list *(*qmp_query_chardev)(void **error);
    int (*qemu_chr_be_can_write)(void *chardev);
    void (*qemu_chr_be_write)(void *chardev, const uint8_t *data, int size);
    void *(*qemu_find_netdev)(const char *id);
    ssize_t (*qemu_send_packet)(void *netdev, const uint8_t *data, int size);
    void *(*object_resolve_path)(const char *path, bool *ambiguous);
    void *(*object_resolve_path_type)(const char *path, const char *type, bool *ambiguous);
    void *(*qdev_get_gpio_in)(void *device, int n);
    void (*qdev_connect_gpio_out)(void *device, int n, void *irq);
    void *(*qemu_allocate_irq)(irq_fn *, void *opaque, int n);
    void (*qemu_set_irq)(void *irq, int level);
    int (*can_bus_insert_client)(void *bus, void *client);
    ssize_t (*can_bus_client_send)(void *client, const void *frames, size_t count);
    void *(*thread_pool_submit_aio)(int (*work)(void *), void *, void (*done)(void *, int), void *);
    int64_t (*qemu_clock_deadline_ns_all)(int clock, int attributes);
    void (*rcu_add_force_rcu_notifier)(notifier *);
    void (*rcu_remove_force_rcu_notifier)(notifier *);
} q;

/* ── State, guarded by the BQL ───────────────────────────────────────── */

struct buffer {
    uint8_t *data;
    size_t size, capacity;
};

enum kind { SERIAL, NET, CAN, GPIO };

struct device {
    enum kind kind;
    const char *id;       /* the chardev, netdev or CAN bus; a GPIO controller's type */
    int fd;               /* serial: the file the chardev writes; net: the socket's far end */
    void *object;
    struct buffer waiting; /* serial: input the guest's FIFO has no room for yet */
    void *lines[GPIO_LINES];
    uint32_t levels;      /* gpio: the outputs */
    /* can: QEMU's CanBusClientState, whose first field is the callbacks.
     * can_bus_insert_client() fills in the rest; the slack is for fields that
     * later versions may add. */
    struct { const void *info; void *rest[31]; } can_client;
};

static int costar_fd = -1;
static int64_t quantum = 100000;
static struct device devices[MAX_DEVICES];
static uint32_t device_count;

static uint64_t timer_storage[32]; /* QEMU's QEMUTimer, about 48 bytes */
static notifier main_loop_notifier;
static atomic_bool started;          /* our timer has run once */
static atomic_bool ended;            /* set under `gate`, and announced */
static bool time_moves;              /* the main loop's round moves time to the next timer */
static int64_t idle_since = -1;      /* when the guest was last settled idle */
static int64_t wakes_at;             /* the next timer but ours, as of then; 0: look again */
static int64_t horizon;              /* how far costar lets the guest run */
static int64_t settle_at;            /* the next settling point; NEVER while idle */
static struct buffer outputs;        /* records costar hasn't seen */
static uint64_t settling_points;
static int64_t settled_at;           /* the time of the last */
static uint64_t fingerprint = 0xcbf29ce484222325; /* of the times of every settling point (FNV-1a) */

/* The vCPU thread asks the main thread to settle, and waits. */
static pthread_mutex_t gate = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t gate_changed = PTHREAD_COND_INITIALIZER;
static bool settle_requested;  /* guarded by `gate` */
static bool vcpu_asleep;       /* so are these; they change with the BQL held */
static uint64_t vcpu_sleeps;   /* how often it went to sleep */
static pthread_t vcpu_thread;  /* known once `started` */
/* What the disk worker waits on for requests, once known, and how often it has
 * found none left (guarded by `gate`). */
static _Atomic(pthread_cond_t *) disk_requests;
static uint64_t disk_worker_rests;

/* ── Talking to costar ───────────────────────────────────────────────── */

/* costar has gone: so must the guest, at once. */
static void write_all(const void *data, size_t size)
{
    const uint8_t *at = data;
    while (size > 0) {
        const ssize_t n = send(costar_fd, at, size, MSG_NOSIGNAL);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) _exit(0);
        at += n;
        size -= (size_t)n;
    }
}

static void read_all(void *data, size_t size)
{
    uint8_t *at = data;
    while (size > 0) {
        const ssize_t n = recv(costar_fd, at, size, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) _exit(0);
        at += n;
        size -= (size_t)n;
    }
}

static void send_report(uint32_t state, uint32_t cause, const void *payload, size_t size)
{
    const int64_t now = started ? q.qemu_clock_get_ns(CLOCK_VIRTUAL) : 0;
    /* Nothing has executed since it slept, unless its timer has fired (at
     * `wakes_at` itself, perhaps just before ours) or there was input. */
    const bool asleep = now < wakes_at && q.all_cpu_threads_idle();
    const struct costar_qemu_report report = {
        .protocol = COSTAR_QEMU_PROTOCOL,
        .state = state,
        .cause = cause,
        .payload = (uint32_t)size,
        .now = (uint64_t)now,
        .next = !asleep ? (uint64_t)now : wakes_at == NEVER ? UINT64_MAX : (uint64_t)wakes_at,
        .asleep_since = (uint64_t)idle_since,
        .settling_points = settling_points,
        .fingerprint = fingerprint,
    };
    write_all(&report, sizeof(report));
    write_all(payload, size);
}

static void fail(const char *format, ...)
{
    char message[512];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(message, sizeof(message), format, arguments);
    va_end(arguments);
    send_report(COSTAR_QEMU_FAILED, 0, message, strlen(message));
    _exit(1);
}

static void append(struct buffer *buffer, const void *data, size_t size)
{
    if (buffer->size + size > buffer->capacity) {
        buffer->capacity = 2 * (buffer->size + size) + 4096;
        buffer->data = realloc(buffer->data, buffer->capacity);
        if (buffer->data == NULL) abort();
    }
    memcpy(buffer->data + buffer->size, data, size);
    buffer->size += size;
}

static size_t padded(size_t size) { return (size + 7) & ~(size_t)7; }

static void add_output(const struct device *device, const void *data, size_t size)
{
    static const uint8_t zeros[8];
    const struct costar_qemu_record record = {(uint32_t)(device - devices), (uint32_t)size};
    append(&outputs, &record, sizeof(record));
    append(&outputs, data, size);
    append(&outputs, zeros, padded(size) - size);
}

/* ── Devices ─────────────────────────────────────────────────────────── */

/* Give a UART the input it has room for.  The rest waits, as if the sender
 * honoured flow control, until the next settling point. */
static void pump_serial(struct device *device)
{
    size_t given = 0;
    while (given < device->waiting.size) {
        const int room = q.qemu_chr_be_can_write(device->object);
        if (room <= 0) break;
        const size_t left = device->waiting.size - given;
        const size_t size = left < (size_t)room ? left : (size_t)room;
        q.qemu_chr_be_write(device->object, device->waiting.data + given, (int)size);
        given += size;
    }
    memmove(device->waiting.data, device->waiting.data + given, device->waiting.size - given);
    device->waiting.size -= given;
}

/* What the guest wrote to its UART since the last call. */
static void collect_serial(struct device *device)
{
    uint8_t data[65536];
    off_t at = 0;
    ssize_t n;
    while ((n = pread(device->fd, data, sizeof(data), at)) > 0) {
        add_output(device, data, (size_t)n);
        at += n;
    }
    /* QEMU opened the file to append, so it starts over at the beginning. */
    if (at > 0 && ftruncate(device->fd, 0) != 0) fail("ftruncate: %s", strerror(errno));
}

static void collect_net(struct device *device)
{
    static uint8_t frame[65536 + 256];
    ssize_t n;
    while ((n = recv(device->fd, frame, sizeof(frame), MSG_DONTWAIT)) > 0) add_output(device, frame, (size_t)n);
}

static void on_gpio_output(void *opaque, int line, int level)
{
    struct device *device = opaque;
    const uint32_t before = device->levels;
    device->levels = (before & ~(1u << line)) | ((level != 0 ? 1u : 0u) << line);
    if (device->levels == before) return;
    const struct costar_qemu_levels levels = {device->levels};
    add_output(device, &levels, sizeof(levels));
}

/* QEMU's struct qemu_can_frame.  Its identifier has costar's flag bits for
 * extended (31) and remote (30) frames; bit 29 marks an error frame. */
struct can_frame {
    uint32_t id;
    uint8_t length;
    uint8_t flags;
    uint8_t reserved[2];
    uint8_t data[64] __attribute__((aligned(8)));
};
#define CAN_ID_ERROR 0x20000000u
#define CAN_ID_REMOTE 0x40000000u
#define CAN_FLAG_BRS 0x01u
#define CAN_FLAG_FD 0x10u
/* costar's frame (ports/zephyr/module/drivers/costar_can.c): the identifier,
 * big-endian, with bit 29 for CAN FD; the DLC, with 0x80 for BRS; the data. */
#define FRAME_ID_FD 0x20000000u
#define FRAME_DLC_BRS 0x80u
#define FRAME_HEADER 5

static const uint8_t can_lengths[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

static bool can_receive(void *client) { (void)client; return true; }

static ssize_t on_can_frames(void *client, const struct can_frame *frames, size_t count)
{
    struct device *device = devices;
    while ((void *)&device->can_client != client) ++device;
    for (size_t i = 0; i < count; ++i) {
        const struct can_frame *frame = &frames[i];
        if (frame->id & CAN_ID_ERROR) continue;
        const bool fd = (frame->flags & CAN_FLAG_FD) != 0;
        const uint32_t id = frame->id | (fd ? FRAME_ID_FD : 0);
        uint8_t dlc = 0;
        while (dlc < 15 && can_lengths[dlc] < frame->length) ++dlc;
        uint8_t out[FRAME_HEADER + 64] = {(uint8_t)(id >> 24), (uint8_t)(id >> 16), (uint8_t)(id >> 8), (uint8_t)id,
                                          (uint8_t)(dlc | (frame->flags & CAN_FLAG_BRS ? FRAME_DLC_BRS : 0))};
        const size_t size = id & CAN_ID_REMOTE ? 0 : can_lengths[dlc];
        memcpy(out + FRAME_HEADER, frame->data, size);
        add_output(device, out, FRAME_HEADER + size);
    }
    return (ssize_t)count;
}

static const struct {
    bool (*can_receive)(void *client);
    ssize_t (*receive)(void *client, const struct can_frame *frames, size_t count);
} can_callbacks = {can_receive, on_can_frames};

static void send_can(struct device *device, const uint8_t *data, size_t size)
{
    if (size < FRAME_HEADER) return;
    const uint32_t id = (uint32_t)data[0] << 24 | (uint32_t)data[1] << 16 | (uint32_t)data[2] << 8 | data[3];
    const bool fd = (id & FRAME_ID_FD) != 0;
    struct can_frame frame = {
        .id = id & ~FRAME_ID_FD,
        .length = can_lengths[data[4] & 0x0f],
        .flags = (uint8_t)((fd ? CAN_FLAG_FD : 0) | (data[4] & FRAME_DLC_BRS ? CAN_FLAG_BRS : 0)),
    };
    if (!fd && frame.length > 8) frame.length = 8;
    const size_t body = size - FRAME_HEADER;
    memcpy(frame.data, data + FRAME_HEADER, body < sizeof(frame.data) ? body : sizeof(frame.data));
    q.can_bus_client_send(&device->can_client, &frame, 1);
}

static void set_gpio_inputs(struct device *device, const uint8_t *data, size_t size)
{
    struct costar_qemu_levels levels;
    if (size != sizeof(levels)) return;
    memcpy(&levels, data, sizeof(levels));
    for (int line = 0; line < GPIO_LINES; ++line) q.qemu_set_irq(device->lines[line], levels.levels >> line & 1);
}

static void give_input(struct device *device, const uint8_t *data, size_t size)
{
    switch (device->kind) {
    case SERIAL:
        append(&device->waiting, data, size);
        pump_serial(device);
        break;
    case NET: q.qemu_send_packet(device->object, data, (int)size); break;
    case CAN: send_can(device, data, size); break;
    case GPIO: set_gpio_inputs(device, data, size); break;
    }
}

/* A machine with fewer UARTs than -serial options ignores the rest. */
static bool serial_port_exists(const char *chardev)
{
    for (const struct chardev_list *at = q.qmp_query_chardev(NULL); at != NULL; at = at->next) {
        if (strcmp(at->value->label, chardev) == 0) return at->value->in_use;
    }
    return false;
}

/* QEMU has built the machine: find the devices in it. */
static void find_device(struct device *device)
{
    bool ambiguous = false;
    switch (device->kind) {
    case SERIAL:
        device->object = q.qemu_chr_find(device->id);
        if (!serial_port_exists(device->id)) {
            fail("this machine has fewer UARTs than its serial devices: use pci-serial or virtserialport for more");
        }
        break;
    case NET: device->object = q.qemu_find_netdev(device->id); break;
    case CAN:
        device->object = q.object_resolve_path(device->id, NULL);
        if (device->object == NULL) break;
        device->can_client.info = &can_callbacks;
        if (q.can_bus_insert_client(device->object, &device->can_client) < 0) fail("can't join CAN bus %s", device->id);
        break;
    case GPIO:
        device->object = q.object_resolve_path_type("", device->id, &ambiguous);
        if (device->object == NULL) break;
        for (int line = 0; line < GPIO_LINES; ++line) {
            device->lines[line] = q.qdev_get_gpio_in(device->object, line);
            q.qdev_connect_gpio_out(device->object, line, q.qemu_allocate_irq(on_gpio_output, device, line));
        }
        break;
    }
    if (device->object == NULL) fail("this machine has %s %s", ambiguous ? "several devices of type" : "no", device->id);
}

/* ── In place of the C library's functions ───────────────────────────── */

typedef int wait_fn(pthread_cond_t *, pthread_mutex_t *);
typedef int timed_wait_fn(pthread_cond_t *, pthread_mutex_t *, const struct timespec *);
typedef int signal_fn(pthread_cond_t *);

static struct {
    wait_fn *wait;
    timed_wait_fn *timed_wait;
    signal_fn *signal;
} libc;

/* Before anything can call them. */
__attribute__((constructor)) static void find_replaced_functions(void)
{
    libc.wait = (wait_fn *)dlsym(RTLD_NEXT, "pthread_cond_wait");
    libc.timed_wait = (timed_wait_fn *)dlsym(RTLD_NEXT, "pthread_cond_timedwait");
    libc.signal = (signal_fn *)dlsym(RTLD_NEXT, "pthread_cond_signal");
}

static void set_vcpu_asleep(bool asleep)
{
    pthread_mutex_lock(&gate);
    vcpu_asleep = asleep;
    if (asleep) ++vcpu_sleeps;
    pthread_cond_broadcast(&gate_changed);
    pthread_mutex_unlock(&gate);
}

/* The vCPU thread waits here, with the BQL, when
 * no CPU has anything to do.  (It waits elsewhere too, but then some CPU isn't
 * idle.) */
EXPORT int pthread_cond_wait(pthread_cond_t *condition, pthread_mutex_t *mutex)
{
    const bool is_vcpu = started && mutex != &gate && pthread_equal(pthread_self(), vcpu_thread);
    if (is_vcpu) set_vcpu_asleep(true);
    const int result = libc.wait(condition, mutex);
    if (is_vcpu) set_vcpu_asleep(false);
    return result;
}

static __thread bool is_disk_worker;

/* The disk worker waits here once it has no requests left. */
EXPORT int pthread_cond_timedwait(pthread_cond_t *restrict condition, pthread_mutex_t *restrict mutex,
                                  const struct timespec *restrict until)
{
    if (is_disk_worker) {
        pthread_mutex_lock(&gate);
        disk_requests = condition;
        ++disk_worker_rests;
        pthread_cond_broadcast(&gate_changed);
        pthread_mutex_unlock(&gate);
    }
    return libc.timed_wait(condition, mutex, until);
}

/* Whoever has queued a disk request tells the worker here.  The worker rests
 * at least once more after that, with the request done.  (If it wakes up by
 * itself, does it and rests just before we signal, that may be only when its
 * wait times out: 10 s of real time lost, once in a blue moon.) */
EXPORT int pthread_cond_signal(pthread_cond_t *condition)
{
    const pthread_cond_t *const requests = disk_requests;
    if (requests == NULL || condition != requests) return libc.signal(condition);
    pthread_mutex_lock(&gate);
    const uint64_t rests = disk_worker_rests;
    pthread_mutex_unlock(&gate);
    const int result = libc.signal(condition);
    pthread_mutex_lock(&gate);
    while (disk_worker_rests == rests) pthread_cond_wait(&gate_changed, &gate);
    pthread_mutex_unlock(&gate);
    return result;
}

/* QEMU enlarges and shrinks each CPU's TLB by how
 * full it got in the last 100 ms of real time.  Guests can tell: Linux leaves
 * stale entries in the TLBs of other CPUs, and takes a fault if one is still
 * there when it's used.  So on the vCPU thread time is virtual, as of the last
 * settling point. */
EXPORT int gettimeofday(struct timeval *restrict time, void *restrict zone)
{
    (void)zone;
    struct timespec now;
    if (started && pthread_equal(pthread_self(), vcpu_thread)) {
        now = (struct timespec){settled_at / 1000000000, settled_at % 1000000000};
    } else if (clock_gettime(CLOCK_REALTIME, &now) != 0) {
        return -1;
    }
    *time = (struct timeval){now.tv_sec, now.tv_nsec / 1000};
    return 0;
}

/* ── Time ────────────────────────────────────────────────────────────── */

static void arm_timer(void)
{
    if (!ended) q.timer_mod_ns(timer_storage, settle_at < horizon ? settle_at : horizon);
}

/* Stop here until costar grants more time, and take what it sends.  Outputs
 * leave at settling points only: a stop between two shows costar nothing, or
 * their times would depend on where costar stops the guest. */
static void exchange(bool settled)
{
    send_report(COSTAR_QEMU_HELD, 0, outputs.data, settled ? outputs.size : 0);
    if (settled) outputs.size = 0;

    static struct buffer inputs;
    struct costar_qemu_grant grant;
    read_all(&grant, sizeof(grant));
    inputs.size = 0;
    if (grant.payload > inputs.capacity) {
        free(inputs.data);
        inputs.data = malloc(grant.payload);
        if (inputs.data == NULL) abort();
        inputs.capacity = grant.payload;
    }
    read_all(inputs.data, grant.payload);
    horizon = grant.horizon > (uint64_t)NEVER ? NEVER : (int64_t)grant.horizon;
    for (size_t at = 0; at < grant.payload;) {
        struct costar_qemu_record record;
        memcpy(&record, inputs.data + at, sizeof(record));
        at += sizeof(record);
        wakes_at = 0;
        if (record.device < device_count) give_input(&devices[record.device], inputs.data + at, record.size);
        at += padded(record.size);
    }
}

static void count_settling_point(void)
{
    ++settling_points;
    settled_at = q.qemu_clock_get_ns(CLOCK_VIRTUAL);
    uint64_t now = (uint64_t)settled_at;
    for (int byte = 0; byte < 8; ++byte, now >>= 8) fingerprint = (fingerprint ^ (now & 0xff)) * 0x100000001b3;
}

/* On the main thread, with the guest held: finish all outstanding work of the
 * main loop.  Disk requests are already done, but for telling the guest. */
static void finish_host_work(void)
{
    while (q.g_main_context_pending(NULL)) q.g_main_context_iteration(NULL, 0);
}

/* A settling point's effects on the devices costar carries. */
static void settle_devices(void)
{
    for (uint32_t i = 0; i < device_count; ++i) {
        struct device *device = &devices[i];
        if (device->kind == SERIAL && device->waiting.size > 0) pump_serial(device);
        if (device->kind == SERIAL) collect_serial(device);
        if (device->kind == NET) collect_net(device);
    }
}

static void ask_main_thread_to_settle(void)
{
    q.bql_unlock();
    pthread_mutex_lock(&gate);
    settle_requested = true;
    pthread_cond_broadcast(&gate_changed);
    while (settle_requested) pthread_cond_wait(&gate_changed, &gate);
    pthread_mutex_unlock(&gate);
    q.bql_lock_impl(__FILE__, __LINE__);
}

/* At a settling point: whether the guest asked to power off or reset, or
 * panicked since the last.  That stops the CPU that asked, but the others
 * execute on, so between two settling points there is no telling how far they
 * have got.  QEMU ends once the main loop goes on. */
static bool report_end(void)
{
    enum { HOST_ERROR = 1, GUEST_SHUTDOWN = 6, GUEST_RESET = 7, GUEST_PANICKED = 8, SUBSYSTEM_RESET = 9 };
    const int shutdown = q.qemu_shutdown_requested_get();
    const int reset = q.qemu_reset_requested_get();
    if (shutdown == 0 && reset == 0) return false;
    const int cause = shutdown != 0 ? shutdown : reset;
    send_report(COSTAR_QEMU_ENDED,
                cause == GUEST_SHUTDOWN                               ? COSTAR_QEMU_POWER_OFF
                : cause == GUEST_RESET || cause == SUBSYSTEM_RESET ? COSTAR_QEMU_RESET
                : cause == GUEST_PANICKED                             ? COSTAR_QEMU_PANIC
                                                                      : COSTAR_QEMU_HOST,
                outputs.data, outputs.size);
    /* The CPUs may execute on and never sleep: the main thread must not wait
     * for that. */
    pthread_mutex_lock(&gate);
    ended = true;
    pthread_cond_broadcast(&gate_changed);
    pthread_mutex_unlock(&gate);
    return true;
}

static int become_disk_worker(void *opaque) { (void)opaque; is_disk_worker = true; return 0; }
static void on_disk_worker(void *opaque, int result) { (void)opaque; (void)result; }

/* On the vCPU thread: have QEMU start its one disk worker (Board gives it
 * thread-pool-max=1), and get to know it. */
static void find_disk_worker(void)
{
    q.thread_pool_submit_aio(become_disk_worker, NULL, on_disk_worker, NULL);
    ask_main_thread_to_settle(); /* it starts the worker */
    pthread_mutex_lock(&gate);
    while (disk_requests == NULL) pthread_cond_wait(&gate_changed, &gate);
    pthread_mutex_unlock(&gate);
}

/* On the vCPU thread: QEMU's RCU thread ends the turn of the running CPU when
 * it has waited 50 ms of real time, say, for memory to fall out of use.  Remove
 * the notifier it does that with (the ones after ours in this thread's list).
 * It then waits until the CPU's turn ends by itself, at a virtual timer, of
 * which there is at least one each `quantum`. */
static void stop_forced_reclaim(void)
{
    static notifier ours;
    q.rcu_add_force_rcu_notifier(&ours);
    while (ours.next != NULL) q.rcu_remove_force_rcu_notifier(ours.next);
    q.rcu_remove_force_rcu_notifier(&ours);
}

static void on_timer(void *opaque)
{
    (void)opaque;
    if (ended) return;
    if (!started) {
        vcpu_thread = pthread_self();
        started = true;
        stop_forced_reclaim();
        find_disk_worker();
        for (uint32_t i = 0; i < device_count; ++i) find_device(&devices[i]);
    }
    const int64_t now = q.qemu_clock_get_ns(CLOCK_VIRTUAL);
    const int64_t due = settle_at < horizon ? settle_at : horizon;
    if (now - due >= q.icount_to_ns(1)) {
        fail("the guest ran %lld ns past where it had to stop: this QEMU's -icount isn't exact", (long long)(now - due));
    }
    const bool settled = now >= settle_at;
    if (settled) {
        count_settling_point();
        if (q.g_main_context_pending(NULL)) ask_main_thread_to_settle();
        settle_devices();
        if (report_end()) return;
        settle_at = now + quantum;
    }
    if (now >= horizon || (settled && outputs.size > 0)) {
        exchange(settled);
        if (settle_at == NEVER && !q.all_cpu_threads_idle()) settle_at = now + quantum; /* its input woke a CPU */
    }
    arm_timer();
}

/* ── The main loop ───────────────────────────────────────────────────── */

static void nothing(void *opaque) { (void)opaque; }

/* On the main thread: settle for the vCPU thread, if it's waiting for that. */
static bool serve_settle_request(void)
{
    pthread_mutex_lock(&gate);
    const bool requested = settle_requested;
    pthread_mutex_unlock(&gate);
    if (!requested) return false;
    finish_host_work();
    pthread_mutex_lock(&gate);
    settle_requested = false;
    pthread_cond_broadcast(&gate_changed);
    pthread_mutex_unlock(&gate);
    return true;
}

/* Every CPU is idle, and the vCPU thread asleep.  While we have the BQL it
 * can't wake up. */
static bool guest_sleeps(void)
{
    pthread_mutex_lock(&gate);
    const bool asleep = vcpu_asleep;
    pthread_mutex_unlock(&gate);
    return asleep && q.all_cpu_threads_idle();
}

/* Let the vCPU thread run until it needs us, goes to sleep (again), or has
 * reported the guest's end. */
static void wait_for_vcpu(void)
{
    pthread_mutex_lock(&gate);
    const uint64_t sleeps = vcpu_sleeps;
    pthread_mutex_unlock(&gate);
    q.bql_unlock();
    pthread_mutex_lock(&gate);
    while (!settle_requested && !ended && vcpu_sleeps == sleeps) pthread_cond_wait(&gate_changed, &gate);
    pthread_mutex_unlock(&gate);
    q.bql_lock_impl(__FILE__, __LINE__);
}

/* When a guest that sleeps, with nothing outstanding, does something next. */
static void find_next_timer(void)
{
    /* Ours says when costar wants to know, not when the guest wakes. */
    const int64_t wait = q.qemu_clock_deadline_ns_all(CLOCK_VIRTUAL, ~OUR_TIMER);
    wakes_at = wait < 0 ? NEVER : q.qemu_clock_get_ns(CLOCK_VIRTUAL) + wait;
}

/* The guest sleeps: finish what's outstanding.  Returns true once there is
 * nothing left to do at this instant.  Most of this gives the vCPU thread some
 * work, or an interrupt, to look at first. */
static bool settle_sleeping_guest(void)
{
    const int64_t now = q.qemu_clock_get_ns(CLOCK_VIRTUAL);
    if (now == idle_since && settle_at == NEVER) { /* no CPU executed anything since */
        find_next_timer();
        return true;
    }
    if (now != idle_since) {
        idle_since = now;
        count_settling_point();
        finish_host_work();
        settle_devices();
        if (report_end()) return true;
        if (outputs.size > 0) exchange(true);
    }
    settle_at = q.all_cpu_threads_idle() ? NEVER : now + quantum;
    arm_timer();
    return false;
}

/* Before each round of the main loop: wait here until the main loop may run.
 * It may once the guest sleeps and nothing on the host is outstanding: then
 * its round moves time to the next timer. */
static void park_main_loop(void *self, void *data)
{
    (void)self;
    (void)data;
    if (time_moves) { /* it did, and that timer may wake a CPU */
        time_moves = false;
        settle_at = q.qemu_clock_get_ns(CLOCK_VIRTUAL) + quantum;
        arm_timer();
    }
    while (!ended && q.runstate_is_running()) {
        if (serve_settle_request()) continue;
        if (!guest_sleeps()) {
            wait_for_vcpu();
        } else if (settle_sleeping_guest()) {
            time_moves = true;
            /* Keeps the round from sleeping until the next timer in real time. */
            q.aio_bh_schedule_oneshot_full(q.qemu_get_aio_context(), nothing, NULL, "costar");
            return;
        }
    }
}

/* ── Loading ─────────────────────────────────────────────────────────── */

static void look_up_functions(void)
{
#define FUNCTION(name) {#name, (void **)&q.name}
    static const struct { const char *name; void **function; } functions[] = {
        FUNCTION(bql_lock_impl), FUNCTION(bql_unlock),
        FUNCTION(all_cpu_threads_idle), FUNCTION(runstate_is_running), FUNCTION(qemu_shutdown_requested_get),
        FUNCTION(qemu_reset_requested_get), FUNCTION(qemu_clock_get_ns), FUNCTION(icount_to_ns), FUNCTION(timer_init_full),
        FUNCTION(timer_mod_ns), FUNCTION(main_loop_poll_add_notifier), FUNCTION(qemu_get_aio_context),
        FUNCTION(aio_bh_schedule_oneshot_full), FUNCTION(g_main_context_pending),
        FUNCTION(g_main_context_iteration), FUNCTION(qemu_chr_find), FUNCTION(qmp_query_chardev),
        FUNCTION(qemu_chr_be_can_write),
        FUNCTION(qemu_chr_be_write), FUNCTION(qemu_find_netdev), FUNCTION(qemu_send_packet),
        FUNCTION(object_resolve_path), FUNCTION(object_resolve_path_type), FUNCTION(qdev_get_gpio_in),
        FUNCTION(qdev_connect_gpio_out), FUNCTION(qemu_allocate_irq), FUNCTION(qemu_set_irq),
        FUNCTION(can_bus_insert_client), FUNCTION(can_bus_client_send),
        FUNCTION(qemu_clock_deadline_ns_all),
        FUNCTION(thread_pool_submit_aio), FUNCTION(rcu_add_force_rcu_notifier), FUNCTION(rcu_remove_force_rcu_notifier),
    };
#undef FUNCTION
    for (size_t i = 0; i < sizeof(functions) / sizeof(functions[0]); ++i) {
        *functions[i].function = dlsym(RTLD_DEFAULT, functions[i].name);
        if (*functions[i].function == NULL) {
            fail("this QEMU doesn't export %s: costar needs QEMU 9.0 or later, built with --enable-modules "
                 "(as Debian, Ubuntu and Fedora build it)", functions[i].name);
        }
    }
}

/* "serial:<chardev>:<fd>", "net:<netdev>:<fd>", "can:<bus>", "gpio:<type>" */
static void add_device(char *text)
{
    if (device_count == MAX_DEVICES) fail("more than %d devices", MAX_DEVICES);
    struct device *device = &devices[device_count++];
    const char *kind = strsep(&text, ":");
    device->id = strsep(&text, ":");
    device->fd = text != NULL ? atoi(text) : -1;
    device->kind = strcmp(kind, "serial") == 0 ? SERIAL
                   : strcmp(kind, "net") == 0  ? NET
                   : strcmp(kind, "can") == 0  ? CAN
                                               : GPIO;
}

EXPORT int qemu_plugin_install(uint64_t id, const void *info, int argc, char **argv)
{
    (void)id;
    (void)info;
    for (int i = 0; i < argc; ++i) { /* the socket first: errors go there */
        if (strncmp(argv[i], "socket=", 7) == 0) costar_fd = atoi(argv[i] + 7);
    }
    if (costar_fd < 0) {
        fprintf(stderr, "costar's QEMU plugin is loaded by costar\n");
        return -1;
    }
    look_up_functions();
    for (int i = 0; i < argc; ++i) {
        if (strncmp(argv[i], "device=", 7) == 0) add_device(strdup(argv[i] + 7));
        if (strncmp(argv[i], "quantum=", 8) == 0) quantum = atoll(argv[i] + 8);
    }
    if (dlsym(RTLD_DEFAULT, "pthread_cond_wait") != (void *)pthread_cond_wait) {
        fail("costar's QEMU plugin must also be in LD_PRELOAD");
    }
    q.timer_init_full(timer_storage, NULL, CLOCK_VIRTUAL, SCALE_NS, OUR_TIMER, on_timer, NULL);
    arm_timer(); /* at 0: before the first instruction */
    main_loop_notifier.notify = park_main_loop;
    q.main_loop_poll_add_notifier(&main_loop_notifier);
    return 0;
}
