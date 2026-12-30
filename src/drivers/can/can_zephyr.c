#include <csp/interfaces/csp_if_can.h>

#include <csp/csp.h>
#include <csp/drivers/can_zephyr.h>

#include "../../interfaces/csp_if_can_pbuf.h"

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/kernel/thread.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <stdio.h>

LOG_MODULE_REGISTER(csp_can_driver);

#define CSP_CAN_RX_MSGQ_TIME_OUT K_MSEC(CSP_CAN_RX_IDLE_WAKE_MS)
#define CSP_CAN_TX_TIME_OUT      K_MSEC(100)
#define CSP_CAN_RX_THREAD_JOIN_TIME_OUT K_MSEC(1500)
#define CSP_CAN_STOP_EVENT (0x01)

/**
 * CAN interface data
*/
typedef struct {
	char name[CSP_IFLIST_NAME_MAX + 1];
	csp_iface_t iface;
	csp_can_interface_data_t ifdata;
	const struct device * device;
	struct k_msgq rx_msgq;
	uint8_t rx_msgq_buf[CONFIG_CSP_CAN_RX_MSGQ_DEPTH * sizeof(struct can_frame)];
	struct k_thread rx_thread;
	size_t rx_stack_index;
	int filter_id;
	struct k_event stop_can_event;
	struct k_mutex tx_lock;
	struct k_sem tx_done;
	/* What the controller reported for the last frame, from the callback. */
	int tx_status;
	/* A frame whose completion never arrived is still with the controller. */
	bool tx_pending;
	/* The controller refused to start. The RX thread keeps trying. */
	atomic_t start_failed;
} can_context_t;

static K_THREAD_STACK_ARRAY_DEFINE(rx_stack,
			CONFIG_CSP_CAN_RX_THREAD_NUM, CONFIG_CSP_CAN_RX_THREAD_STACK_SIZE);
/* Interface open/stop calls are serialized by the caller. Each live RX thread
   keeps its own slot, including while a stop attempt has failed. */
static bool rx_stack_used[CONFIG_CSP_CAN_RX_THREAD_NUM];
static atomic_t can_rx_passes[CONFIG_CSP_CAN_RX_THREAD_NUM];

uint32_t csp_can_rx_passes(const csp_iface_t * iface) {
	if (iface == NULL || iface->driver_data == NULL) {
		return 0;
	}
	can_context_t * ctx = iface->driver_data;
	return (uint32_t)atomic_get(&can_rx_passes[ctx->rx_stack_index]);
}

bool csp_can_is_started(const csp_iface_t * iface) {
	if (iface == NULL || iface->driver_data == NULL) {
		return false;
	}
	can_context_t * ctx = iface->driver_data;
	return atomic_get(&ctx->start_failed) == 0;
}

static void csp_can_rx_thread(void * arg1, void * arg2, void * arg3) {

	int ret;
	struct can_frame frame;
	struct k_msgq * rx_msgq = arg1;
	csp_iface_t * iface = arg2;
	struct k_event * stop_can_event = arg3;
	can_context_t * ctx = iface->driver_data;

	while (true) {
		/*
		 * Check if there is a need to stop the RX thread based
		 * on a user's request.
		*/
		if (k_event_wait(stop_can_event, CSP_CAN_STOP_EVENT, false, K_NO_WAIT) != 0) {
			break;
		}

		atomic_inc(&can_rx_passes[ctx->rx_stack_index]);

		if (atomic_get(&ctx->start_failed) != 0 && can_start(ctx->device) == 0) {
			atomic_clear(&ctx->start_failed);
			LOG_WRN("[%s] controller started late", iface->name);
		}

		/* Read CAN frame */
		ret = k_msgq_get(rx_msgq, &frame, CSP_CAN_RX_MSGQ_TIME_OUT);
		if (ret == -EAGAIN) {
			/* A quiet bus still releases partial packets that timed out */
			csp_can_pbuf_cleanup(iface->interface_data, NULL);
			continue;
		} else if (ret < 0) {
			LOG_ERR("[%s] k_msgq_get() failed, errno %d", iface->name, ret);
			break;
		}

		/* Drop frames with invalid size field */
		if(frame.dlc > CAN_MAX_DLEN){
			LOG_WRN("[%s] discarding invalid size frame", iface->name);
			continue;
		}

		/* CSP requires extended frame format, drop it. */
		if (!(frame.flags & CAN_FRAME_IDE)) {
			LOG_WRN("[%s] discarding Standard ID frame", iface->name);
			continue;
		}

		/* CSP uses data frame only, drop it. */
		if (frame.flags & CAN_FRAME_RTR) {
			LOG_WRN("[%s] discarding RTR frame", iface->name);
			continue;
		}

		/* Call the common CSP CAN RX function. */
		csp_can_rx(iface, frame.id, frame.data, frame.dlc, 0, NULL);
	}
}

static void csp_can_tx_done(const struct device * device, int error, void * user_data) {

	can_context_t * ctx = user_data;

	(void)device;

	/* can_send() returning zero means queued, not sent. This is where the
	   controller says what actually happened, so keep it. */
	ctx->tx_status = error;
	k_sem_give(&ctx->tx_done);
}

static int csp_can_tx_frame(void * driver_data, uint32_t id, const uint8_t * data, uint8_t dlc, const csp_packet_t *packet) {

	int ret = CSP_ERR_NONE;
	struct can_frame frame = {0};
	can_context_t * ctx = driver_data;
	(void)packet;

	if (dlc > CAN_MAX_DLEN) {
		ret = CSP_ERR_INVAL;
		goto end;
	}

	frame.id = id;
	frame.dlc = dlc;
	frame.flags = CAN_FRAME_IDE;
	memcpy(frame.data, data, dlc);

	/* With no callback can_send() blocks until the frame is acknowledged, and
	   its timeout only covers waiting for a mailbox. */
	k_mutex_lock(&ctx->tx_lock, K_FOREVER);

	/* A frame that timed out may still be in the controller. Wait for its
	   completion before sending another, so a late one cannot be mistaken
	   for this frame's, and do not queue behind a frame nobody is acking. */
	if (ctx->tx_pending) {
		if (k_sem_take(&ctx->tx_done, CSP_CAN_TX_TIME_OUT) < 0) {
			k_mutex_unlock(&ctx->tx_lock);
			return CSP_ERR_TIMEDOUT;
		}
		ctx->tx_pending = false;
	}

	k_sem_reset(&ctx->tx_done);
	ctx->tx_status = 0;

	ret = can_send(ctx->device, &frame, CSP_CAN_TX_TIME_OUT, csp_can_tx_done, ctx);
	if (ret < 0) {
		LOG_ERR("[%s] can_send() failed, errno %d", ctx->name, ret);
	} else if (k_sem_take(&ctx->tx_done, CSP_CAN_TX_TIME_OUT) < 0) {
		LOG_ERR("[%s] frame 0x%08x was not sent", ctx->name, id);
		ctx->tx_pending = true;
		ret = CSP_ERR_TIMEDOUT;
	} else if (ctx->tx_status != 0) {
		LOG_ERR("[%s] frame 0x%08x failed, errno %d", ctx->name, id, ctx->tx_status);
		ret = CSP_ERR_DRIVER;
	}
	k_mutex_unlock(&ctx->tx_lock);

end:
	return ret;
}

static void csp_can_remove_rx_filter(can_context_t * ctx) {

	can_remove_rx_filter(ctx->device, ctx->filter_id);
	ctx->filter_id = -1;
}

static int csp_can_finish_rx_thread(can_context_t * ctx) {

	int ret;

	k_event_set(&ctx->stop_can_event, CSP_CAN_STOP_EVENT);

	ret = k_thread_join(&ctx->rx_thread, CSP_CAN_RX_THREAD_JOIN_TIME_OUT);
	if (ret < 0) {
		LOG_WRN("[%s] Failed to finish the RX thread; resources retained. error: %d",
			 ctx->name, ret);
		return ret;
	}

	k_event_clear(&ctx->stop_can_event, CSP_CAN_STOP_EVENT);

	rx_stack_used[ctx->rx_stack_index] = false;

	k_msgq_purge(&ctx->rx_msgq);
	k_msgq_cleanup(&ctx->rx_msgq);

	return ret;
}

int csp_can_open_and_add_interface(const struct device * device, const char * ifname,
				    uint16_t address, uint32_t bitrate,
				    uint16_t filter_addr, uint16_t filter_mask,
				    csp_iface_t ** return_iface) {

	int ret;
	size_t rx_stack_index;
	k_tid_t rx_tid;
	can_context_t * ctx = NULL;
	const char * name;

	if (device == NULL) {
		ret = CSP_ERR_INVAL;
		goto end;
	}

	name = ifname ? ifname : device->name;

	for (rx_stack_index = 0; rx_stack_index < CONFIG_CSP_CAN_RX_THREAD_NUM; rx_stack_index++) {
		if (!rx_stack_used[rx_stack_index]) {
			break;
		}
	}
	if (rx_stack_index == CONFIG_CSP_CAN_RX_THREAD_NUM) {
		LOG_ERR("[%s] No more RX thread can be created. (MAX: %d) Please check CONFIG_CSP_CAN_RX_THREAD_NUM.",
			 name, CONFIG_CSP_CAN_RX_THREAD_NUM);
		ret = CSP_ERR_DRIVER;
		goto end;
	}

	/*
	 * TODO:
	 * In the current implementation, we use k_alloc() to allocate the memory
	 * for CAN context like socketcan implementation.
	 * However, we plan to remove dynamic memory allocations as described in
	 * the issue below.
	 * - https://github.com/libcsp/libcsp/issues/460
	 * And in Zephyr, the default heap memory size is 0, so we need to set a
	 * value using CONFIG_HEAP_MEM_POOL_SIZE.
	 */
	ctx = k_calloc(1, sizeof(can_context_t));
	if (ctx == NULL) {
		LOG_ERR("[%s] Failed to allocate %zu bytes from the system heap", 
			  name, sizeof(can_context_t));
		ret = CSP_ERR_NOMEM;
		goto end;
	}

	/* Set the each parameter to CAN context. */
	strncpy(ctx->name, name, sizeof(ctx->name) - 1);
	ctx->iface.name = ctx->name;
	ctx->iface.addr = address;
	ctx->iface.interface_data = &ctx->ifdata;
	ctx->iface.driver_data = ctx;
	ctx->ifdata.tx_func = csp_can_tx_frame;
	ctx->ifdata.pbufs = NULL;
	ctx->device = device;
	ctx->filter_id = -1;
	ctx->rx_stack_index = rx_stack_index;
	atomic_set(&can_rx_passes[rx_stack_index], 0);
	k_event_init(&ctx->stop_can_event);
	k_mutex_init(&ctx->tx_lock);
	k_sem_init(&ctx->tx_done, 0, 1);

	LOG_DBG("INIT %s: device: [%s], local address: %d, bitrate: %d: filter add: %d, filter mask: 0x%04x",
			  ctx->name, device->name, address, bitrate, filter_addr, filter_mask);

	/* Initialize the RX message queue */
	k_msgq_init(&ctx->rx_msgq, ctx->rx_msgq_buf,
						sizeof(struct can_frame), CONFIG_CSP_CAN_RX_MSGQ_DEPTH);

	/* Set Bit rate */
	ret = can_set_bitrate(device, bitrate);
	if (ret < 0) {
		LOG_ERR("[%s] can_set_bitrate() failed, error: %d", ctx->name, ret);
		goto cleanup_heap;
	}

	/* Set RX filter */
	ret = csp_can_set_rx_filter(&ctx->iface, filter_addr, filter_mask);
	if (ret < 0) {
		LOG_ERR("[%s] csp_can_add_rx_filter() failed, error: %d", ctx->name, ret);
		goto cleanup_heap;
	}

	/* Add interface to CSP */
	ret = csp_can_add_interface(&ctx->iface);
	if (ret != CSP_ERR_NONE) {
		LOG_ERR("[%s] csp_can_add_interface() failed, error: %d", ctx->name, ret);
		goto cleanup_filter;
	}

	/* Create receive thread */
	rx_tid = k_thread_create(&ctx->rx_thread, rx_stack[rx_stack_index],
					 K_THREAD_STACK_SIZEOF(rx_stack[rx_stack_index]),
					 (k_thread_entry_t)csp_can_rx_thread,
					 &ctx->rx_msgq, &ctx->iface, &ctx->stop_can_event,
					 CONFIG_CSP_CAN_RX_THREAD_PRIORITY, 0, K_NO_WAIT);
	if (!rx_tid) {
		LOG_ERR("[%s] k_thread_create() failed", ctx->name);
		ret = CSP_ERR_DRIVER;
		goto cleanup_iface;
	}
	rx_stack_used[rx_stack_index] = true;
	char thread_name[sizeof("csp_rx_") + CSP_IFLIST_NAME_MAX];
	snprintf(thread_name, sizeof(thread_name), "csp_rx_%s", ctx->name);
	k_thread_name_set(rx_tid, thread_name);

	/* Enable CAN */
	ret = can_start(device);
	if (ret < 0) {
		/* Some controllers cannot start while the bus is held dominant. Keep
		   the interface, so that its routes stay valid, and try again from
		   the RX thread. Sends fail until then. */
		LOG_ERR("[%s] can_start() failed, error: %d; trying again", ctx->name, ret);
		atomic_set(&ctx->start_failed, 1);
		ret = CSP_ERR_NONE;
	}

	if (return_iface) {
		*return_iface = &ctx->iface;
	}

	return ret;

	/*
	 * The following section is for restoring acquired resources when
	 * something fails. We've chosen not to restore the
	 * CAN bit rate. If this causes any issues, please open an issue
	 * on GitHub.
	 */
cleanup_iface:
	(void)csp_can_remove_interface(&ctx->iface);

cleanup_filter:
	csp_can_remove_rx_filter(ctx);

cleanup_heap:
	k_free(ctx);

end:
	return ret;
}

int csp_can_set_rx_filter(csp_iface_t * iface, uint16_t filter_addr, uint16_t filter_mask) {

	int ret;
	struct can_filter filter = {
		.flags = CAN_FILTER_IDE,
	};
	can_context_t * ctx;

	if ((iface == NULL) || (iface->driver_data == NULL)) {
		ret = CSP_ERR_INVAL;
		goto end;
	}

	ctx = iface->driver_data;

	/* If a filter is already set, delete it. */
	if (ctx->filter_id >= 0) {
		can_remove_rx_filter(ctx->device, ctx->filter_id);
	}

	if (csp_conf.version == 1) {
		filter.id = CFP_MAKE_DST(filter_addr);
		filter.mask = CFP_MAKE_DST(filter_mask);
	} else {
		filter.id = filter_addr << CFP2_DST_OFFSET;
		filter.mask = filter_mask << CFP2_DST_OFFSET;
	}

	ret = can_add_rx_filter_msgq(ctx->device, &ctx->rx_msgq, &filter);
	if (ret < 0) {
		LOG_ERR("[%s] can_add_rx_filter_msgq() failed, error: %d", iface->name, ctx->filter_id);
		goto end;
	}
	ctx->filter_id = ret;

end:
	return ret;
}

int csp_can_stop(csp_iface_t * iface) {

	int ret;
	can_context_t * ctx;
	bool may_start_late;

	if ((iface == NULL) || (iface->driver_data == NULL)) {
		ret = CSP_ERR_INVAL;
		goto end;
	}

	ctx = iface->driver_data;
	may_start_late = atomic_get(&ctx->start_failed) != 0;

	/* A sender holds the lock while it waits for its frame, and the context
	   it waits on is freed below. */
	if (k_mutex_lock(&ctx->tx_lock, K_NO_WAIT) != 0) {
		LOG_WRN("[%s] frame in flight; stop refused", iface->name);
		return CSP_ERR_BUSY;
	}

	ret = can_stop(ctx->device);
	if ((ret < 0) && (ret != -EALREADY)) {
		LOG_WRN("[%s] can_stop() failed; resources retained. error: %d", iface->name, ret);
		goto unlock;
	}

	/* A timed-out send still owns its callback context. Some controllers do
	   not deliver that callback synchronously when stopped. */
	if (ctx->tx_pending) {
		if (k_sem_take(&ctx->tx_done, CSP_CAN_TX_TIME_OUT) < 0) {
			ret = CSP_ERR_TIMEDOUT;
			goto unlock;
		}
		ctx->tx_pending = false;
	}

	ret = csp_can_finish_rx_thread(ctx);
	if (ret < 0) {
		goto unlock;
	}

	/* The RX thread may have started the controller after can_stop() above. */
	if (may_start_late) {
		(void)can_stop(ctx->device);
	}

	(void)csp_can_remove_interface(&ctx->iface);

	csp_can_remove_rx_filter(ctx);

	LOG_DBG("Stop CAN interface: %s. ret: %d", iface->name, ret);

	k_mutex_unlock(&ctx->tx_lock);
	k_free(ctx);
	return ret;

unlock:
	k_mutex_unlock(&ctx->tx_lock);
end:
	return ret;
}
