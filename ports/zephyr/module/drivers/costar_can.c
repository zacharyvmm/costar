/*
 * A CAN controller on a costar channel device.  Each CAN frame is one
 * channel frame:
 *
 *   bytes 0-3  the identifier, big-endian, with flags in the 3 bits above a
 *              29-bit identifier: 0x80000000 extended (IDE), 0x40000000
 *              remote (RTR), 0x20000000 CAN FD (FDF)
 *   byte 4     the DLC, plus 0x80 for an FD frame's bit rate switch (BRS)
 *   bytes 5-   the data: can_dlc_to_bytes(DLC) bytes, none for a remote frame
 *
 * so a wire fault's match_hex can pick frames by identifier.  Put the
 * controllers on a wire with shared_medium and the bus's bits_per_second, or on
 * a bus ([[can]] in the scenario).
 *
 * On a wire, sending puts the frame in one of eight TX mailboxes and makes the device's
 * ISR pending.  The ISR empties the mailboxes in order: it transmits each
 * frame on the channel, in loopback mode receives it too, and runs its TX
 * callback.  A transmission always succeeds: there are no acknowledgements,
 * arbitration losses or bus errors, and the controller is always
 * error-active while started.  Frames arrive in the same ISR, which runs the
 * callbacks of matching filters.  A TX callback that sends again doesn't
 * nest another callback: it only fills a mailbox, which the ISR's loop then
 * empties.  can_stop() aborts the frames left in mailboxes and runs their TX
 * callbacks itself, with -ENETDOWN (inside the caller's callback, if it is
 * called from one).
 *
 * A bus arbitrates, acknowledges and counts errors (costar_can.h).  Each mailbox
 * is then a slot that the bus is offered, and its TX callback runs when the bus
 * says what became of the frame.  States, error counters, bus-off and recovery,
 * one-shot and listen-only mode work as on a chip.  In loopback mode the
 * controller stays off the bus.
 */
#define DT_DRV_COMPAT costar_can

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/byteorder.h>

#include "costar.h"
#include "costar_can.h"

void posix_sw_set_pending_IRQ(unsigned int irq);

LOG_MODULE_REGISTER(costar_can, CONFIG_CAN_LOG_LEVEL);

#define ID_IDE BIT(31)
#define ID_RTR BIT(30)
#define ID_FDF BIT(29)
#define DLC_BRS BIT(7)
#define HEADER 5
#define MAILBOXES 8

#ifdef CONFIG_CAN_FD_MODE
#define FRAME_FLAGS (CAN_FRAME_IDE | CAN_FRAME_RTR | CAN_FRAME_FDF | CAN_FRAME_BRS)
#define MAX_BITRATE 8000000
#else
#define FRAME_FLAGS (CAN_FRAME_IDE | CAN_FRAME_RTR)
#define MAX_BITRATE 1000000
#endif

struct costar_can_config {
	const struct can_driver_config common; /* first: Zephyr's CAN core expects it */
	const char *costar_device;
	unsigned int irq;
	void (*irq_config)(void);
};

struct costar_can_filter {
	can_rx_callback_t callback;
	void *user_data;
	struct can_filter filter;
};

struct costar_can_tx {
	struct can_frame frame;
	can_tx_callback_t callback;
	void *user_data;
};

struct costar_can_data {
	struct can_driver_data common; /* first: Zephyr's CAN core expects it */
	int channel;
	struct k_spinlock lock;
	struct costar_can_filter filters[CONFIG_COSTAR_CAN_MAX_FILTERS];
	struct costar_can_tx mailboxes[MAILBOXES]; /* a ring, under the lock */
	size_t first_full;
	size_t full;
	struct k_sem empty_mailboxes;
	uint32_t starts; /* times started, under the lock */

	bool on_bus_medium;
	/* On such a bus, under the lock: */
	uint32_t offered;   /* mailboxes that the bus has, one bit each */
	uint32_t withdrawn; /* those whose sender was told already */
	enum can_state state;
	struct can_bus_err_cnt errors;
	uint32_t bitrate;
	uint32_t data_bitrate;
	struct k_sem recovered;
};

/* Whether `frame` is one the controller can carry in mode `mode`: 0, or why not. */
static int check_frame(const struct can_frame *frame, can_mode_t mode)
{
	const bool fd = (frame->flags & CAN_FRAME_FDF) != 0;

	if ((frame->flags & ~FRAME_FLAGS) != 0) {
		return -ENOTSUP;
	}
	if (fd && (mode & CAN_MODE_FD) == 0) {
		return -ENOTSUP;
	}
	/* Bit rate switching is for FD frames, which have no remote frames. */
	if ((!fd && (frame->flags & CAN_FRAME_BRS) != 0) || (fd && (frame->flags & CAN_FRAME_RTR) != 0)) {
		return -EINVAL;
	}
	if (frame->dlc > (fd ? CANFD_MAX_DLC : CAN_MAX_DLC)) {
		return -EINVAL;
	}
	return 0;
}

static size_t encode(const struct can_frame *frame, uint8_t *out)
{
	const size_t length = (frame->flags & CAN_FRAME_RTR) != 0 ? 0 : can_dlc_to_bytes(frame->dlc);
	uint32_t id = frame->id;

	id |= (frame->flags & CAN_FRAME_IDE) != 0 ? ID_IDE : 0;
	id |= (frame->flags & CAN_FRAME_RTR) != 0 ? ID_RTR : 0;
	id |= (frame->flags & CAN_FRAME_FDF) != 0 ? ID_FDF : 0;
	sys_put_be32(id, out);
	out[4] = frame->dlc | ((frame->flags & CAN_FRAME_BRS) != 0 ? DLC_BRS : 0);
	memcpy(out + HEADER, frame->data, length);
	return HEADER + length;
}

/* False for anything that isn't a well-formed frame the controller accepts
 * in mode `mode`.
 */
static bool decode(const uint8_t *in, size_t length, can_mode_t mode, struct can_frame *frame)
{
	if (length < HEADER) {
		return false;
	}
	const uint32_t id = sys_get_be32(in);

	memset(frame, 0, sizeof(*frame));
	frame->flags |= (id & ID_IDE) != 0 ? CAN_FRAME_IDE : 0;
	frame->flags |= (id & ID_RTR) != 0 ? CAN_FRAME_RTR : 0;
	frame->flags |= (id & ID_FDF) != 0 ? CAN_FRAME_FDF : 0;
	frame->flags |= (in[4] & DLC_BRS) != 0 ? CAN_FRAME_BRS : 0;
	frame->id = id & CAN_EXT_ID_MASK;
	frame->dlc = in[4] & ~DLC_BRS;

	const size_t data = (frame->flags & CAN_FRAME_RTR) != 0 ? 0 : can_dlc_to_bytes(frame->dlc);
	const uint32_t id_mask = (id & ID_IDE) != 0 ? CAN_EXT_ID_MASK : CAN_STD_ID_MASK;

	if (check_frame(frame, mode) != 0 || length != HEADER + data ||
	    (id & ~(ID_IDE | ID_RTR | ID_FDF | id_mask)) != 0) {
		return false;
	}
	memcpy(frame->data, in + HEADER, data);
	return true;
}

/* Whether the frames go to a bus that says what becomes of them. */
static bool takes_part(const struct costar_can_data *data)
{
	return data->on_bus_medium && (data->common.mode & CAN_MODE_LOOPBACK) == 0;
}

static void tell_bus(const struct costar_can_data *data, uint32_t kind, uint32_t slot)
{
	costar_chan_send_flagged(data->channel, NULL, 0, COSTAR_CAN_FLAGS(kind, slot));
}

/* Take the oldest frame waiting to be sent, if any. */
static bool take_mailbox(struct costar_can_data *data, struct costar_can_tx *tx, bool *started,
			 bool *loopback)
{
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	const bool any = data->full > 0;

	if (any) {
		*tx = data->mailboxes[data->first_full];
		data->first_full = (data->first_full + 1) % MAILBOXES;
		data->full--;
		*started = data->common.started;
		*loopback = (data->common.mode & CAN_MODE_LOOPBACK) != 0;
		if (*started) {
			uint8_t bytes[HEADER + CAN_MAX_DLEN];

			const size_t length = encode(&tx->frame, bytes);

			if (!data->on_bus_medium) {
				costar_chan_send(data->channel, bytes, length);
			}
		}
	}
	k_spin_unlock(&data->lock, key);
	if (any) {
		k_sem_give(&data->empty_mailboxes);
	}
	return any;
}

/* Run the callbacks of the filters that match `frame`.  In the ISR, without
 * the lock: a callback may add or remove filters.
 */
static void dispatch(const struct device *dev, const struct can_frame *frame)
{
	struct costar_can_data *data = dev->data;

#ifndef CONFIG_CAN_ACCEPT_RTR
	if ((frame->flags & CAN_FRAME_RTR) != 0) {
		return;
	}
#endif
	for (size_t i = 0; i < ARRAY_SIZE(data->filters); i++) {
		struct costar_can_filter *filter = &data->filters[i];

		if (filter->callback != NULL && can_frame_matches_filter(frame, &filter->filter)) {
			struct can_frame copy = *frame;

			filter->callback(dev, &copy, filter->user_data);
		}
	}
}

/* With the lock and an empty mailbox to be had. */
static void offer(struct costar_can_data *data, const struct can_frame *frame, can_tx_callback_t callback,
		  void *user_data)
{
	const uint32_t slot = find_lsb_set(~(data->offered | data->withdrawn)) - 1;
	const uint32_t once = (data->common.mode & CAN_MODE_ONE_SHOT) != 0 ? COSTAR_CAN_ONE_SHOT : 0;
	uint8_t bytes[HEADER + CAN_MAX_DLEN];

	data->mailboxes[slot] = (struct costar_can_tx){*frame, callback, user_data};
	data->offered |= BIT(slot);
	costar_chan_send_flagged(data->channel, bytes, encode(frame, bytes),
				 COSTAR_CAN_FLAGS(COSTAR_CAN_OFFER, slot) | once);
}

/* Take the frames that the bus has back: their callbacks get `status`. */
static void give_up(const struct device *dev, int status, bool tell)
{
	struct costar_can_data *data = dev->data;
	struct costar_can_tx given_up[MAILBOXES];
	size_t count = 0;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	for (uint32_t slot = 0; slot < MAILBOXES; slot++) {
		if ((data->offered & BIT(slot)) != 0) {
			given_up[count++] = data->mailboxes[slot];
			if (tell) {
				tell_bus(data, COSTAR_CAN_WITHDRAW, slot);
				data->withdrawn |= BIT(slot);
			}
		}
	}
	data->offered = 0;
	k_spin_unlock(&data->lock, key);
	for (size_t i = 0; i < count; i++) {
		given_up[i].callback(dev, status, given_up[i].user_data);
	}
}

/* What the bus says about the controller's frames and errors.  In the ISR. */
static void hear(const struct device *dev, uint32_t flags, const uint8_t *news)
{
	struct costar_can_data *data = dev->data;
	const uint32_t kind = COSTAR_CAN_KIND(flags);
	const uint32_t slot = COSTAR_CAN_SLOT(flags);
	const bool over = kind == COSTAR_CAN_SENT || kind == COSTAR_CAN_WITHDRAWN || (flags & COSTAR_CAN_OVER) != 0;
	const enum can_state state = news[0] == COSTAR_CAN_STATE_BUS_OFF   ? CAN_STATE_BUS_OFF
				     : news[0] == COSTAR_CAN_STATE_PASSIVE ? CAN_STATE_ERROR_PASSIVE
				     : news[0] == COSTAR_CAN_STATE_WARNING ? CAN_STATE_ERROR_WARNING
									   : CAN_STATE_ERROR_ACTIVE;
	const struct can_bus_err_cnt errors = {.tx_err_cnt = news[2], .rx_err_cnt = news[3]};
	struct costar_can_tx tx = {0};
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	const enum can_state before = data->state;
	bool freed = false;

	data->state = state;
	data->errors = errors;
	if (over && slot < MAILBOXES) {
		freed = ((data->offered | data->withdrawn) & BIT(slot)) != 0;
		if ((data->offered & BIT(slot)) != 0) {
			tx = data->mailboxes[slot];
		}
		data->offered &= ~BIT(slot);
		data->withdrawn &= ~BIT(slot);
	}
	k_spin_unlock(&data->lock, key);
	if (freed) {
		k_sem_give(&data->empty_mailboxes);
	}
	if (tx.callback != NULL) {
		tx.callback(dev, kind == COSTAR_CAN_SENT ? 0 : kind == COSTAR_CAN_LOST ? -EBUSY : -EIO, tx.user_data);
	}
	if (state == before) {
		return;
	}
	if (state == CAN_STATE_BUS_OFF) {
		give_up(dev, -ENETUNREACH, true);
		if ((data->common.mode & CAN_MODE_MANUAL_RECOVERY) == 0) {
			tell_bus(data, COSTAR_CAN_RECOVER, 0);
		}
	} else if (before == CAN_STATE_BUS_OFF) {
		k_sem_give(&data->recovered);
	}
	can_fire_state_change_callbacks(dev, state, errors);
}

static int costar_can_send(const struct device *dev, const struct can_frame *frame, k_timeout_t timeout,
			   can_tx_callback_t callback, void *user_data)
{
	const struct costar_can_config *config = dev->config;
	struct costar_can_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	const int invalid = check_frame(frame, data->common.mode);
	const bool started = data->common.started;
	const uint32_t starts = data->starts;

	k_spin_unlock(&data->lock, key);
	if (invalid != 0) {
		return invalid;
	}
	if (!started) {
		return -ENETDOWN;
	}
	if (takes_part(data) && data->state == CAN_STATE_BUS_OFF) {
		return -ENETUNREACH;
	}
	if (k_sem_take(&data->empty_mailboxes, k_is_in_isr() ? K_NO_WAIT : timeout) != 0) {
		return -EAGAIN;
	}

	/* A stop while this send waited aborted it, even if the controller has
	 * started again since (perhaps in another mode).
	 */
	key = k_spin_lock(&data->lock);
	if (!data->common.started || data->starts != starts) {
		k_spin_unlock(&data->lock, key);
		k_sem_give(&data->empty_mailboxes);
		return -ENETDOWN;
	}
	if (takes_part(data)) {
		const bool bus_off = data->state == CAN_STATE_BUS_OFF;

		if (!bus_off) {
			offer(data, frame, callback, user_data);
		}
		k_spin_unlock(&data->lock, key);
		if (bus_off) {
			k_sem_give(&data->empty_mailboxes);
			return -ENETUNREACH;
		}
		return 0;
	}
	data->mailboxes[(data->first_full + data->full++) % MAILBOXES] =
		(struct costar_can_tx){*frame, callback, user_data};
	k_spin_unlock(&data->lock, key);
	posix_sw_set_pending_IRQ(config->irq);
	return 0;
}

static int costar_can_add_rx_filter(const struct device *dev, can_rx_callback_t callback, void *user_data,
				    const struct can_filter *filter)
{
	struct costar_can_data *data = dev->data;
	int id = -ENOSPC;

	if ((filter->flags & ~CAN_FILTER_IDE) != 0) {
		return -ENOTSUP;
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock);

	for (size_t i = 0; i < ARRAY_SIZE(data->filters); i++) {
		if (data->filters[i].callback == NULL) {
			data->filters[i] = (struct costar_can_filter){callback, user_data, *filter};
			id = (int)i;
			break;
		}
	}
	k_spin_unlock(&data->lock, key);
	return id;
}

static void costar_can_remove_rx_filter(const struct device *dev, int id)
{
	struct costar_can_data *data = dev->data;

	if (id < 0 || id >= (int)ARRAY_SIZE(data->filters)) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->filters[id].callback = NULL;
	k_spin_unlock(&data->lock, key);
}

static int costar_can_get_capabilities(const struct device *dev, can_mode_t *capabilities)
{
	const struct costar_can_data *data = dev->data;

	*capabilities = CAN_MODE_NORMAL | CAN_MODE_LOOPBACK;
	if (data->on_bus_medium) {
		*capabilities |= CAN_MODE_LISTENONLY | CAN_MODE_ONE_SHOT;
		IF_ENABLED(CONFIG_CAN_MANUAL_RECOVERY_MODE, (*capabilities |= CAN_MODE_MANUAL_RECOVERY;))
	}
	IF_ENABLED(CONFIG_CAN_FD_MODE, (*capabilities |= CAN_MODE_FD;))
	return 0;
}

static int costar_can_start(const struct device *dev)
{
	struct costar_can_data *data = dev->data;

	if (data->common.started) {
		return -EALREADY;
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->common.started = true;
	data->starts++;
	if (takes_part(data)) {
		const bool fd = (data->common.mode & CAN_MODE_FD) != 0;
		uint8_t join[COSTAR_CAN_JOIN_SIZE];

		sys_put_be32(data->bitrate, join);
		sys_put_be32(fd ? data->data_bitrate : 0, join + 4);
		join[8] = (data->common.mode & CAN_MODE_LISTENONLY) != 0 ? COSTAR_CAN_JOIN_SILENT : 0;
		costar_chan_send_flagged(data->channel, join, sizeof(join), COSTAR_CAN_FLAGS(COSTAR_CAN_JOIN, 0));
	}
	k_spin_unlock(&data->lock, key);
	return 0;
}

static int costar_can_stop(const struct device *dev)
{
	struct costar_can_data *data = dev->data;

	if (!data->common.started) {
		return -EALREADY;
	}

	/* Frames still in their mailboxes are aborted: all of them, taken out
	 * together, so a callback that starts the controller again (and sends)
	 * can't have them transmitted.
	 */
	struct costar_can_tx aborted[MAILBOXES];
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	const size_t count = data->full;

	data->common.started = false;
	for (size_t i = 0; i < count; i++) {
		aborted[i] = data->mailboxes[(data->first_full + i) % MAILBOXES];
	}
	data->full = 0;
	k_spin_unlock(&data->lock, key);
	if (takes_part(data)) {
		tell_bus(data, COSTAR_CAN_LEAVE, 0); /* it forgets the frames it has */
		give_up(dev, -ENETDOWN, false);
		key = k_spin_lock(&data->lock);
		data->withdrawn = 0;
		k_spin_unlock(&data->lock, key);
		k_sem_init(&data->empty_mailboxes, MAILBOXES, MAILBOXES);
	}
	for (size_t i = 0; i < count; i++) {
		k_sem_give(&data->empty_mailboxes);
	}
	for (size_t i = 0; i < count; i++) {
		aborted[i].callback(dev, -ENETDOWN, aborted[i].user_data);
	}
	return 0;
}

static int costar_can_set_mode(const struct device *dev, can_mode_t mode)
{
	struct costar_can_data *data = dev->data;
	can_mode_t supported;

	costar_can_get_capabilities(dev, &supported);
	if (data->common.started) {
		return -EBUSY;
	}
	if ((mode & ~supported) != 0) {
		return -ENOTSUP;
	}
	data->common.mode = mode;
	return 0;
}

#define CORE_CLOCK MHZ(80) /* recommended by CiA 601-3 */

static uint32_t bitrate_of(const struct can_timing *timing)
{
	return CORE_CLOCK / (timing->prescaler * (1U + timing->prop_seg + timing->phase_seg1 + timing->phase_seg2));
}

/* On a wire its bits_per_second sets the timing, whatever this is. */
static int costar_can_set_timing(const struct device *dev, const struct can_timing *timing)
{
	struct costar_can_data *data = dev->data;

	if (data->common.started) {
		return -EBUSY;
	}
	data->bitrate = bitrate_of(timing);
	return 0;
}

#ifdef CONFIG_CAN_FD_MODE
static int costar_can_set_timing_data(const struct device *dev, const struct can_timing *timing)
{
	struct costar_can_data *data = dev->data;

	if (data->common.started) {
		return -EBUSY;
	}
	data->data_bitrate = bitrate_of(timing);
	return 0;
}
#endif

#ifdef CONFIG_CAN_MANUAL_RECOVERY_MODE
static int costar_can_recover(const struct device *dev, k_timeout_t timeout)
{
	struct costar_can_data *data = dev->data;

	if (!data->common.started) {
		return -ENETDOWN;
	}
	if ((data->common.mode & CAN_MODE_MANUAL_RECOVERY) == 0) {
		return -ENOTSUP;
	}
	if (data->state != CAN_STATE_BUS_OFF) {
		return 0;
	}
	k_sem_reset(&data->recovered);
	tell_bus(data, COSTAR_CAN_RECOVER, 0);
	return k_sem_take(&data->recovered, timeout) == 0 ? 0 : -EAGAIN;
}
#endif

static int costar_can_get_state(const struct device *dev, enum can_state *state,
				struct can_bus_err_cnt *err_cnt)
{
	struct costar_can_data *data = dev->data;

	if (state != NULL) {
		*state = data->common.started ? data->state : CAN_STATE_STOPPED;
	}
	if (err_cnt != NULL) {
		*err_cnt = data->errors;
	}
	return 0;
}

static int costar_can_get_core_clock(const struct device *dev, uint32_t *rate)
{
	ARG_UNUSED(dev);
	*rate = CORE_CLOCK;
	return 0;
}

static int costar_can_get_max_filters(const struct device *dev, bool ide)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(ide);
	return CONFIG_COSTAR_CAN_MAX_FILTERS;
}

static void costar_can_isr(const void *arg)
{
	const struct device *dev = arg;
	struct costar_can_data *data = dev->data;
	uint8_t bytes[HEADER + CAN_MAX_DLEN];
	struct can_frame frame;
	uint32_t flags;
	int length;

	struct costar_can_tx tx;
	bool started;
	bool loopback;

	/* Callbacks may fill mailboxes again: this loop empties those too. */
	while (take_mailbox(data, &tx, &started, &loopback)) {
		if (started && loopback) {
			dispatch(dev, &tx.frame);
		}
		tx.callback(dev, started ? 0 : -ENETDOWN, tx.user_data);
	}
	while ((length = costar_chan_recv_flagged(data->channel, bytes, sizeof(bytes), &flags)) >= 0) {
		if (!data->common.started) {
			continue;
		}
		if (flags != 0) {
			if (length >= (int)COSTAR_CAN_NEWS_SIZE) {
				hear(dev, flags, bytes);
			}
			continue;
		}
		if (!decode(bytes, (size_t)length, data->common.mode, &frame)) {
			LOG_WRN("dropped a malformed frame of %d bytes", length);
			continue;
		}
		dispatch(dev, &frame);
	}
}

#define TIMING_LIMITS                                                                              \
	.timing_min = {.sjw = 1, .prop_seg = 0, .phase_seg1 = 2, .phase_seg2 = 2, .prescaler = 1},  \
	.timing_max = {.sjw = 128, .prop_seg = 0, .phase_seg1 = 256, .phase_seg2 = 128,             \
		       .prescaler = 32}

static DEVICE_API(can, costar_can_api) = {
	.get_capabilities = costar_can_get_capabilities,
	.start = costar_can_start,
	.stop = costar_can_stop,
	.set_mode = costar_can_set_mode,
	.set_timing = costar_can_set_timing,
	.send = costar_can_send,
	.add_rx_filter = costar_can_add_rx_filter,
	.remove_rx_filter = costar_can_remove_rx_filter,
	.get_state = costar_can_get_state,
#ifdef CONFIG_CAN_MANUAL_RECOVERY_MODE
	.recover = costar_can_recover,
#endif
	.get_core_clock = costar_can_get_core_clock,
	.get_max_filters = costar_can_get_max_filters,
	TIMING_LIMITS,
#ifdef CONFIG_CAN_FD_MODE
	.set_timing_data = costar_can_set_timing_data,
	.timing_data_min = {.sjw = 1, .prop_seg = 0, .phase_seg1 = 1, .phase_seg2 = 1, .prescaler = 1},
	.timing_data_max = {.sjw = 16, .prop_seg = 0, .phase_seg1 = 32, .phase_seg2 = 16,
			    .prescaler = 32},
#endif
};

static int costar_can_init(const struct device *dev)
{
	const struct costar_can_config *config = dev->config;
	struct costar_can_data *data = dev->data;

	sys_slist_init(&data->common.state_change_callbacks);
	k_sem_init(&data->empty_mailboxes, MAILBOXES, MAILBOXES);
	data->channel = costar_dev(config->costar_device);
	if (data->channel < 0) {
		LOG_ERR("the board has no channel named %s", config->costar_device);
		return -ENODEV;
	}
	if (costar_dev_irq(data->channel) != (int)config->irq) {
		LOG_ERR("%s raises IRQ %d on the board, not %u", config->costar_device,
			costar_dev_irq(data->channel), config->irq);
		return -EINVAL;
	}
	data->state = CAN_STATE_ERROR_ACTIVE;
	k_sem_init(&data->recovered, 0, 1);
	data->on_bus_medium = costar_chan_medium(data->channel) == COSTAR_MEDIUM_CAN;
	if (data->on_bus_medium) {
		/* Off the bus until can_start(). */
		tell_bus(data, COSTAR_CAN_LEAVE, 0);
		data->bitrate = config->common.bitrate;
#ifdef CONFIG_CAN_FD_MODE
		data->data_bitrate = config->common.bitrate_data;
#endif
	}
	config->irq_config();
	return 0;
}

#define COSTAR_CAN_INIT(n)                                                                         \
	static void costar_can_irq_config_##n(void)                                                \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_PROP(n, irq), 1, costar_can_isr, DEVICE_DT_INST_GET(n), 0);    \
		irq_enable(DT_INST_PROP(n, irq));                                                  \
	}                                                                                          \
	static const struct costar_can_config costar_can_config_##n = {                            \
		.common = CAN_DT_DRIVER_CONFIG_INST_GET(n, 0, MAX_BITRATE),                        \
		.costar_device = DT_INST_PROP(n, costar_device),                                   \
		.irq = DT_INST_PROP(n, irq),                                                       \
		.irq_config = costar_can_irq_config_##n,                                           \
	};                                                                                         \
	static struct costar_can_data costar_can_data_##n;                                         \
	CAN_DEVICE_DT_INST_DEFINE(n, costar_can_init, NULL, &costar_can_data_##n,                  \
				  &costar_can_config_##n, POST_KERNEL, CONFIG_CAN_INIT_PRIORITY,   \
				  &costar_can_api);

DT_INST_FOREACH_STATUS_OKAY(COSTAR_CAN_INIT)
