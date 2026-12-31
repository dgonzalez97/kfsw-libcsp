#include "csp_if_can_pbuf.h"

#include <string.h>

#include <csp/csp_buffer.h>
#include <csp/csp_error.h>
#include <csp/arch/csp_time.h>
#include <csp/interfaces/csp_if_can.h>
#include <csp/csp_iflist.h>
#include <csp/csp_debug.h>

#include "../csp_buffer_private.h"

/* Buffer element timeout in ms */
#define PBUF_TIMEOUT_MS 1000

#ifndef CSP_CAN_PBUF_MAX
#define CSP_CAN_PBUF_MAX 8
#endif

/* Partial packets must never reach the reserve, or local traffic starves */
_Static_assert(CSP_CAN_PBUF_MAX > 0 && CSP_CAN_PBUF_MAX + CSP_BUFFER_RESERVED_COUNT < CSP_BUFFER_COUNT,
			   "CSP_CAN_PBUF_MAX leaves no buffer for local traffic");

void csp_can_pbuf_free(csp_can_interface_data_t * ifdata, csp_packet_t * buffer, int buf_free, int * task_woken) {

	csp_packet_t * packet = ifdata->pbufs;
	csp_packet_t * prev = NULL;

	while (packet) {

		/* Perform cleanup in used pbufs */
		if (packet == buffer) {

			/* Erase from list prev->next = next */
			if (prev) {
				prev->next = packet->next;
			} else {
				ifdata->pbufs = packet->next;
			}

			if (buf_free) {
				if (task_woken == NULL) {
					csp_buffer_free(packet);
				} else {
					csp_buffer_free_isr(packet);
				}
			}
			return;
		}

		prev = packet;
		packet = packet->next;
	}

}

csp_packet_t * csp_can_pbuf_new(csp_can_interface_data_t * ifdata, uint32_t id, csp_id_t csp_id, int * task_woken) {

	/* Keep the shared library ABI. Reassembly uses only the CAN transport ID. */
	(void)csp_id;
	csp_can_pbuf_cleanup(ifdata, task_woken);

	uint32_t now = (task_woken) ? csp_get_ms_isr() : csp_get_ms();

	/* A sender that starts packets and never finishes them may hold only so many buffers */
	unsigned int held = 0;
	for (csp_packet_t * p = ifdata->pbufs; p != NULL; p = p->next) {
		held++;
	}
	if (held >= CSP_CAN_PBUF_MAX) {
		csp_dbg_can_errno = CSP_DBG_CAN_ERR_RX_OUT;
		return NULL;
	}

	/* Pool exhaustion is a drop for the caller to count, never a panic, whether or not the packet is for us */
	csp_packet_t * packet = (task_woken) ? csp_buffer_get_isr(0) : csp_buffer_get(0);

	if (packet == NULL) {
		csp_dbg_can_errno = CSP_DBG_CAN_ERR_RX_OUT;
		return packet;
	}

	packet->last_used = now;
	packet->cfpid = id;
	packet->remain = 0;

	/* Insert at beginning, because easy */
	packet->next = ifdata->pbufs;
	ifdata->pbufs = packet;

	return packet;
}

void csp_can_pbuf_cleanup(csp_can_interface_data_t * ifdata, int * task_woken) {

	uint32_t now = (task_woken) ? csp_get_ms_isr() : csp_get_ms();

	csp_packet_t * packet = ifdata->pbufs;
	csp_packet_t * prev = NULL;

	while (packet) {

		csp_packet_t * next = packet->next;

		/* Perform cleanup in used pbufs */
		if (now - packet->last_used > PBUF_TIMEOUT_MS) {

			/* Erase from list prev->next = next */
			if (prev) {
				prev->next = next;
			} else {
				ifdata->pbufs = next;
			}

			csp_dbg_can_errno = CSP_DBG_CAN_ERR_INCOMPLETE;

			if (task_woken == NULL) {
				csp_buffer_free(packet);
			} else {
				csp_buffer_free_isr(packet);
			}

			packet = next;
			continue;

		}

		prev = packet;
		packet = next;
	}

}

csp_packet_t * csp_can_pbuf_find(csp_can_interface_data_t * ifdata, uint32_t id, uint32_t mask, int * task_woken) {

	csp_packet_t * packet = ifdata->pbufs;
	while (packet) {

		if ((packet->cfpid & mask) == (id & mask)) {
			packet->last_used = (task_woken) ? csp_get_ms_isr() : csp_get_ms();
			return packet;
		}
		packet = packet->next;
	}

	return NULL;

}
