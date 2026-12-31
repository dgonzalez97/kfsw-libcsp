

/**
 * Testing:
 * Use the following linux tool to setup loopback port to test with:
 * socat -d -d pty,raw,echo=0 pty,raw,echo=0
 */

#include <csp/interfaces/csp_if_kiss.h>
#include <csp/drivers/usart.h>
#include <string.h>

#include <endian.h>
#include <csp/csp_crc32.h>
#include <csp/csp_id.h>

#include "../csp_buffer_private.h"

#define FEND     0xC0
#define FESC     0xDB
#define TFEND    0xDC
#define TFESC    0xDD
#define TNC_DATA 0x00

int csp_kiss_tx(csp_iface_t * iface, uint16_t via, csp_packet_t * packet, int from_me) {
	/* Avoid compiler warnings about unused parameter */
	(void)via;
	(void)from_me;

	csp_kiss_interface_data_t * ifdata = iface->interface_data;
	void * driver = iface->driver_data;

	if (packet->length > sizeof(packet->data)) {
		return CSP_ERR_INVAL;
	}

	/* Lock (before modifying packet) */
	csp_usart_lock(driver);

#if CSP_ENABLE_KISS_CRC
	if (csp_crc32_append(packet) != CSP_ERR_NONE) {
		goto tx_err;
	}
#endif

	/* Save the outgoing id in the buffer */
	csp_id_prepend(packet);

	/* Transmit data */
	const unsigned char start[] = {FEND, TNC_DATA};
	const unsigned char esc_end[] = {FESC, TFEND};
	const unsigned char esc_esc[] = {FESC, TFESC};
	const unsigned char * data = packet->frame_begin;

	if (ifdata->tx_func(driver, start, sizeof(start)) != CSP_ERR_NONE) {
		goto tx_err;
	}

	for (unsigned int i = 0; i < packet->frame_length; i++, ++data) {
		if (*data == FEND) {
			if (ifdata->tx_func(driver, esc_end, sizeof(esc_end)) != CSP_ERR_NONE) {
				goto tx_err;
			}
			continue;
		}
		if (*data == FESC) {
			if (ifdata->tx_func(driver, esc_esc, sizeof(esc_esc)) != CSP_ERR_NONE) {
				goto tx_err;
			}
			continue;
		}
		if (ifdata->tx_func(driver, data, 1) != CSP_ERR_NONE) {
			goto tx_err;
		}
	}
	const unsigned char stop[] = {FEND};
	if (ifdata->tx_func(driver, stop, sizeof(stop)) != CSP_ERR_NONE) {
		goto tx_err;
	}

	/* Unlock */
	csp_usart_unlock(driver);

	/* Free data */
	csp_buffer_free(packet);

	return CSP_ERR_NONE;

tx_err:
	/* Ownership of the packet depends on what we return: csp_send_direct_iface()
	 * frees it (and counts iface->tx_error) only when the interface reports a
	 * failure. Freeing here as well would leave the pool short by one buffer per
	 * failed transmit if that ever changes; not freeing on the success path above
	 * would drain it outright. */
	csp_usart_unlock(driver);
	return CSP_ERR_TX;
}

static void kiss_finish(csp_iface_t * iface, csp_kiss_interface_data_t * ifdata, void * pxTaskWoken) {
	csp_packet_t * packet = ifdata->rx_packet;

	if (ifdata->rx_mode == KISS_MODE_ESCAPED) {
		/* A raw delimiter after FESC means the escape was cut short. */
		iface->frame++;
		return;
	}
	if (ifdata->rx_mode != KISS_MODE_STARTED || ifdata->rx_length == 0 || packet == NULL) {
		return;
	}

	packet->frame_length = ifdata->rx_length;
	if (csp_id_strip(packet) < 0) {
		iface->frame++;
		return;
	}
#if CSP_ENABLE_KISS_CRC
	if (csp_crc32_verify(packet) != CSP_ERR_NONE) {
		iface->frame++;
		return;
	}
#endif

	/* Only a complete frame transfers ownership to the router. */
	ifdata->rx_packet = NULL;
	csp_qfifo_write(packet, iface, pxTaskWoken);
}

static void kiss_start(csp_iface_t * iface, csp_kiss_interface_data_t * ifdata, void * pxTaskWoken) {
	if (ifdata->rx_packet == NULL) {
		ifdata->rx_packet = pxTaskWoken ? csp_buffer_get_isr(0) : csp_buffer_get(0);
	}
	if (ifdata->rx_packet == NULL) {
		iface->drop++;
		ifdata->rx_mode = KISS_MODE_SKIP_FRAME;
		return;
	}

	csp_id_setup_rx(ifdata->rx_packet);
	ifdata->rx_mode = KISS_MODE_STARTED;
}

void csp_kiss_rx(csp_iface_t * iface, const uint8_t * buf, size_t len, void * pxTaskWoken) {
	csp_kiss_interface_data_t * ifdata = iface->interface_data;

	while (len--) {
		uint8_t byte = *buf++;

		/* A raw FEND always ends this frame and may also open the next one.
		 * Defer allocation until a data command follows the delimiter. */
		if (byte == FEND) {
			kiss_finish(iface, ifdata, pxTaskWoken);
			ifdata->rx_mode = KISS_MODE_NOT_STARTED;
			ifdata->rx_length = 0;
			ifdata->rx_first = true;
			continue;
		}
		if (ifdata->rx_mode == KISS_MODE_NOT_STARTED) {
			if (ifdata->rx_first && byte == TNC_DATA) {
				kiss_start(iface, ifdata, pxTaskWoken);
			}
			ifdata->rx_first = false;
			continue;
		}
		if (ifdata->rx_mode == KISS_MODE_SKIP_FRAME) {
			continue;
		}

		csp_packet_t * packet = ifdata->rx_packet;
		if (packet == NULL || &packet->frame_begin[ifdata->rx_length] >= &packet->data[sizeof(packet->data)]) {
			iface->rx_error++;
			ifdata->rx_mode = KISS_MODE_SKIP_FRAME;
			continue;
		}
		if (ifdata->rx_mode == KISS_MODE_ESCAPED) {
			if (byte == TFEND) {
				byte = FEND;
			} else if (byte == TFESC) {
				byte = FESC;
			} else {
				iface->frame++;
				ifdata->rx_mode = KISS_MODE_SKIP_FRAME;
				continue;
			}
			ifdata->rx_mode = KISS_MODE_STARTED;
		} else if (byte == FESC) {
			ifdata->rx_mode = KISS_MODE_ESCAPED;
			continue;
		}
		packet->frame_begin[ifdata->rx_length++] = byte;
	}
}

int csp_kiss_add_interface(csp_iface_t * iface) {

	if ((iface == NULL) || (iface->name == NULL) || (iface->interface_data == NULL)) {
		return CSP_ERR_INVAL;
	}

	csp_kiss_interface_data_t * ifdata = iface->interface_data;
	if (ifdata->tx_func == NULL) {
		return CSP_ERR_INVAL;
	}

	ifdata->rx_length = 0;
	ifdata->rx_mode = KISS_MODE_NOT_STARTED;
	ifdata->rx_first = false;
	ifdata->rx_packet = NULL;

	iface->nexthop = csp_kiss_tx;

	csp_iflist_add(iface);

	return CSP_ERR_NONE;
}
