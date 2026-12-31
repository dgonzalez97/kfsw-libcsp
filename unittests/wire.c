#include <check.h>
#include <string.h>

#include "../include/csp/csp.h"
#include "../include/csp/csp_id.h"
#include "../include/csp/interfaces/csp_if_can.h"
#include "../include/csp/interfaces/csp_if_kiss.h"
#include "../src/csp_buffer_private.h"
#include "../src/csp_qfifo.h"

typedef struct {
	unsigned int frame_count;
	uint32_t first_id;
	uint8_t first_dlc;
	uint8_t first_data[8];
} can_capture_t;

static int capture_can_frame(void * driver_data, uint32_t id, const uint8_t * data, uint8_t dlc,
				 const csp_packet_t * packet) {
	can_capture_t * capture = driver_data;
	(void)packet;

	if (capture->frame_count == 0) {
		capture->first_id = id;
		capture->first_dlc = dlc;
		memcpy(capture->first_data, data, dlc);
	}
	capture->frame_count++;

	return CSP_ERR_NONE;
}

START_TEST(test_csp_v2_header_golden_vector)
{
	static const uint8_t expected_header[] = {0x80, 0x07, 0x00, 0x60, 0xf3, 0xc1};

	csp_conf.version = 2;
	csp_init();

	csp_packet_t * packet = csp_buffer_get(0);
	ck_assert_ptr_nonnull(packet);

	packet->id.pri = 2;
	packet->id.dst = 7;
	packet->id.src = 24;
	packet->id.dport = 15;
	packet->id.sport = 15;
	packet->id.flags = 1;
	csp_id_prepend(packet);

	ck_assert_int_eq(packet->frame_length, sizeof(expected_header));
	ck_assert_mem_eq(packet->frame_begin, expected_header, sizeof(expected_header));
	csp_buffer_free(packet);

	csp_id_t id = csp_id_extract(expected_header);
	ck_assert_int_eq(id.pri, 2);
	ck_assert_int_eq(id.dst, 7);
	ck_assert_int_eq(id.src, 24);
	ck_assert_int_eq(id.dport, 15);
	ck_assert_int_eq(id.sport, 15);
	ck_assert_int_eq(id.flags, 1);
}
END_TEST

START_TEST(test_cfp2_can_golden_vector)
{
	static const uint8_t payload[] = {0x11, 0x22, 0x33, 0x44, 0x55};
	static const uint8_t expected_extension[] = {0x00, 0x60, 0xf3, 0xc1};
	static const uint8_t expected_frame[] = {
		0x00, 0x60, 0xf3, 0xc1, 0x11, 0x22, 0x33, 0x44,
	};
	can_capture_t capture = {0};
	csp_can_interface_data_t ifdata = {
		.tx_func = capture_can_frame,
	};
	csp_iface_t iface = {
		.addr = 24,
		.name = "CAN-test",
		.interface_data = &ifdata,
		.driver_data = &capture,
	};

	csp_conf.version = 2;
	csp_init();
	ck_assert_int_eq(csp_can_add_interface(&iface), CSP_ERR_NONE);
	atomic_store(&ifdata.cfp_packet_counter, 1);

	csp_packet_t * packet = csp_buffer_get(0);
	ck_assert_ptr_nonnull(packet);

	packet->id.pri = 2;
	packet->id.dst = 7;
	packet->id.src = 24;
	packet->id.dport = 15;
	packet->id.sport = 15;
	packet->id.flags = 1;
	packet->length = sizeof(payload);
	memcpy(packet->data, payload, sizeof(payload));

	ck_assert_int_eq(iface.nexthop(&iface, CSP_NO_VIA_ADDRESS, packet, 0), CSP_ERR_NONE);
	ck_assert_int_eq(csp_can_remove_interface(&iface), CSP_ERR_NONE);

	ck_assert_int_eq(capture.frame_count, 2);
	ck_assert_int_eq(capture.first_id, 0x1000ec22);
	ck_assert_int_eq(capture.first_dlc, sizeof(expected_frame));
	ck_assert_mem_eq(capture.first_data, expected_extension, sizeof(expected_extension));
	ck_assert_mem_eq(capture.first_data, expected_frame, sizeof(expected_frame));
}
END_TEST

typedef struct {
	uint8_t bytes[2 * (CSP_BUFFER_SIZE + CSP_PACKET_PADDING_BYTES) + 3];
	size_t length;
} kiss_capture_t;

static int capture_kiss(void * driver, const uint8_t * data, size_t length) {
	kiss_capture_t * capture = driver;
	ck_assert_uint_le(capture->length + length, sizeof(capture->bytes));
	memcpy(capture->bytes + capture->length, data, length);
	capture->length += length;
	return CSP_ERR_NONE;
}

static void kiss_frame(csp_iface_t * iface, kiss_capture_t * capture, size_t length) {
	csp_packet_t * packet = csp_buffer_get(0);
	ck_assert_ptr_nonnull(packet);
	packet->id = (csp_id_t){.src = 19, .dst = 16, .dport = 9, .sport = 20};
	packet->length = length;
	for (size_t i = 0; i < length; i++) packet->data[i] = i % 2 ? 0xdb : 0xc0;
	capture->length = 0;
	ck_assert_int_eq(csp_kiss_tx(iface, CSP_NO_VIA_ADDRESS, packet, 1), CSP_ERR_NONE);
}

static int reject_kiss(void * driver, const uint8_t * data, size_t length) {
	(void)data;
	*(size_t *)driver += length;
	return CSP_ERR_TX;
}

START_TEST(test_kiss_oversized_tx_never_starts) {
	size_t attempted = 0;
	csp_kiss_interface_data_t ifdata = {.tx_func = reject_kiss};
	csp_iface_t iface = {.name = "KISS-test", .interface_data = &ifdata, .driver_data = &attempted};
	csp_init();
	csp_packet_t * packet = csp_buffer_get(0);
	ck_assert_ptr_nonnull(packet);
	/* A driver that rejects the first write also prevents any payload access. */
	packet->length = CSP_BUFFER_SIZE + 1;
	ck_assert_int_eq(csp_kiss_tx(&iface, CSP_NO_VIA_ADDRESS, packet, 1), CSP_ERR_INVAL);
	ck_assert_uint_eq(attempted, 0);
#if CSP_ENABLE_KISS_CRC
	packet->length = CSP_BUFFER_SIZE - 3;
	ck_assert_int_eq(csp_kiss_tx(&iface, CSP_NO_VIA_ADDRESS, packet, 1), CSP_ERR_TX);
	ck_assert_uint_eq(attempted, 0);
#endif
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT - 1);
	csp_buffer_free(packet);
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT);
}
END_TEST

static void kiss_allocation_recovery(int version, void * woken) {
	kiss_capture_t capture = {0};
	csp_kiss_interface_data_t ifdata = {.tx_func = capture_kiss};
	csp_iface_t iface = {.name = "KISS-test", .interface_data = &ifdata, .driver_data = &capture};
	csp_packet_t * held[CSP_BUFFER_COUNT];
	csp_conf.version = version;
	csp_init();
	ck_assert_int_eq(csp_kiss_add_interface(&iface), CSP_ERR_NONE);
	kiss_frame(&iface, &capture, 32);
	for (unsigned int i = 0; i < CSP_BUFFER_COUNT - CSP_BUFFER_RESERVED_COUNT; i++) {
		held[i] = csp_buffer_get(0);
		ck_assert_ptr_nonnull(held[i]);
	}
	csp_kiss_rx(&iface, capture.bytes, 2, woken);
	ck_assert_int_eq(ifdata.rx_mode, KISS_MODE_SKIP_FRAME);
	ck_assert_ptr_null(ifdata.rx_packet);
	ck_assert_int_eq(iface.drop, 1);
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_RESERVED_COUNT);
	csp_kiss_rx(&iface, capture.bytes + 2, capture.length - 2, woken);
	ck_assert_int_eq(ifdata.rx_mode, KISS_MODE_NOT_STARTED);
	for (unsigned int i = CSP_BUFFER_COUNT - CSP_BUFFER_RESERVED_COUNT; i < CSP_BUFFER_COUNT; i++) {
		held[i] = csp_buffer_get_always();
	}
	csp_kiss_rx(&iface, capture.bytes, capture.length, woken);
	ck_assert_int_eq(iface.drop, 2);
	ck_assert_int_eq(csp_buffer_remaining(), 0);
	for (unsigned int i = 0; i < CSP_BUFFER_COUNT; i++) csp_buffer_free(held[i]);
	/* Reuse the delimiter that ended the dropped frame. */
	for (size_t i = 1; i < capture.length; i++) csp_kiss_rx(&iface, capture.bytes + i, 1, woken);
	csp_qfifo_t input;
	ck_assert_int_eq(csp_qfifo_read(&input), CSP_ERR_NONE);
	ck_assert_ptr_eq(input.iface, &iface);
	ck_assert_int_eq(input.packet->id.src, 19);
	ck_assert_int_eq(input.packet->id.dst, 16);
	ck_assert_int_eq(input.packet->length, 32);
	for (size_t i = 0; i < input.packet->length; i++) {
		ck_assert_int_eq(input.packet->data[i], i % 2 ? 0xdb : 0xc0);
	}
	csp_buffer_free(input.packet);
	ck_assert_ptr_null(ifdata.rx_packet);
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT);
}

START_TEST(test_kiss_task_and_isr_exhaustion_recovery) {
	int woken = 0;
	for (int version = 1; version <= 2; version++) {
		kiss_allocation_recovery(version, NULL);
		kiss_allocation_recovery(version, &woken);
	}
}
END_TEST

START_TEST(test_kiss_exact_capacity_and_malformed_recovery) {
	for (int version = 1; version <= 2; version++) {
		kiss_capture_t capture = {0};
		csp_kiss_interface_data_t ifdata = {.tx_func = capture_kiss};
		csp_iface_t iface = {.name = "KISS-test", .interface_data = &ifdata, .driver_data = &capture};
		csp_conf.version = version;
		csp_init();
		ck_assert_int_eq(csp_kiss_add_interface(&iface), CSP_ERR_NONE);
		size_t length = CSP_BUFFER_SIZE - (CSP_ENABLE_KISS_CRC ? 4 : 0);
		kiss_frame(&iface, &capture, length);
		csp_kiss_rx(&iface, capture.bytes, capture.length, NULL);
		csp_qfifo_t input;
		ck_assert_int_eq(csp_qfifo_read(&input), CSP_ERR_NONE);
		ck_assert_int_eq(input.packet->length, length);
		csp_buffer_free(input.packet);
		static const uint8_t short_frame[] = {0xc0, 0x00, 0x11, 0xc0};
		csp_kiss_rx(&iface, short_frame, sizeof(short_frame), NULL);
		ck_assert_int_eq(iface.frame, 1);
		ck_assert_ptr_nonnull(ifdata.rx_packet);
		csp_kiss_rx(&iface, capture.bytes, capture.length, NULL);
		ck_assert_int_eq(csp_qfifo_read(&input), CSP_ERR_NONE);
		ck_assert_int_eq(input.packet->length, length);
		csp_buffer_free(input.packet);
		ck_assert_ptr_null(ifdata.rx_packet);
		ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT);
	}
}
END_TEST

static void expect_kiss_payload(csp_iface_t * iface, size_t length) {
	csp_qfifo_t input;
	ck_assert_int_eq(csp_qfifo_read(&input), CSP_ERR_NONE);
	ck_assert_ptr_eq(input.iface, iface);
	ck_assert_ptr_nonnull(input.packet);
	ck_assert_uint_eq(input.packet->length, length);
	ck_assert_uint_eq(input.packet->id.dst, 16);
	for (size_t i = 0; i < length; i++) {
		ck_assert_int_eq(input.packet->data[i], i % 2 ? 0xdb : 0xc0);
	}
	csp_buffer_free(input.packet);
}

START_TEST(test_kiss_shared_delimiter) {
	static const uint8_t cut[] = {0xc0, 0x00, 0x11, 0xdb, 0xc0};
	int woken = 0;
	for (int version = 1; version <= 2; version++) {
		kiss_capture_t a, b;
		csp_kiss_interface_data_t ifdata = {.tx_func = capture_kiss};
		csp_iface_t iface = {.name = "KISS-test", .interface_data = &ifdata, .driver_data = &a};
		csp_conf.version = version;
		csp_init();
		ck_assert_int_eq(csp_kiss_add_interface(&iface), CSP_ERR_NONE);
		kiss_frame(&iface, &a, 7);
		iface.driver_data = &b;
		kiss_frame(&iface, &b, 13);

		/* The closing FEND also introduces the next command. */
		csp_kiss_rx(&iface, cut, sizeof(cut), &woken);
		ck_assert_int_eq(iface.frame, 1);
		csp_kiss_rx(&iface, a.bytes + 1, a.length - 1, &woken);
		csp_kiss_rx(&iface, b.bytes + 1, b.length - 1, &woken);
		ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT - 2);
		expect_kiss_payload(&iface, 7);
		expect_kiss_payload(&iface, 13);
		ck_assert_ptr_null(ifdata.rx_packet);
		ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT);
		ck_assert_int_eq(iface.frame, 1);
	}
}
END_TEST

START_TEST(test_kiss_invalid_escape_and_non_data_commands) {
	kiss_capture_t capture;
	csp_kiss_interface_data_t ifdata = {.tx_func = capture_kiss};
	csp_iface_t iface = {.name = "KISS-test", .interface_data = &ifdata, .driver_data = &capture};
	csp_init();
	ck_assert_int_eq(csp_kiss_add_interface(&iface), CSP_ERR_NONE);
	kiss_frame(&iface, &capture, 11);

	/* Discarding just the escape would leave an otherwise valid frame. */
	static const uint8_t bad_escape[] = {0xc0, 0x00, 0xdb, 0x01};
	csp_kiss_rx(&iface, bad_escape, sizeof(bad_escape), NULL);
	csp_kiss_rx(&iface, capture.bytes + 2, capture.length - 2, NULL);
	ck_assert_int_eq(iface.frame, 1);
	static const uint8_t commands[] = {0x0e, 0x10};
	for (size_t i = 0; i < sizeof(commands); i++) {
		csp_kiss_rx(&iface, commands + i, 1, NULL);
		csp_kiss_rx(&iface, capture.bytes + 2, capture.length - 2, NULL);
	}
	csp_kiss_rx(&iface, capture.bytes + 1, capture.length - 1, NULL);
	expect_kiss_payload(&iface, 11);
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT);
}
END_TEST

START_TEST(test_kiss_rx_burst_preserves_reserve_and_drains) {
	kiss_capture_t capture = {0};
	csp_kiss_interface_data_t ifdata = {.tx_func = capture_kiss};
	csp_iface_t iface = {.name = "KISS-test", .interface_data = &ifdata, .driver_data = &capture};
	csp_init();
	ck_assert_int_eq(csp_kiss_add_interface(&iface), CSP_ERR_NONE);
	kiss_frame(&iface, &capture, 16);
	unsigned int queued = CSP_BUFFER_COUNT - CSP_BUFFER_RESERVED_COUNT;
	if (queued > CSP_QFIFO_LEN) queued = CSP_QFIFO_LEN;
	for (unsigned int i = 0; i < queued; i++) {
		csp_kiss_rx(&iface, capture.bytes, capture.length, NULL);
	}
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT - queued);
	csp_kiss_rx(&iface, capture.bytes, capture.length, NULL);
	if (queued == CSP_BUFFER_COUNT - CSP_BUFFER_RESERVED_COUNT) {
		ck_assert_int_eq(iface.drop, 1);
	} else {
		ck_assert_int_eq(iface.tx_error, 1);
	}
	csp_qfifo_t input;
	for (unsigned int i = 0; i < queued; i++) {
		ck_assert_int_eq(csp_qfifo_read(&input), CSP_ERR_NONE);
		ck_assert_ptr_nonnull(input.packet);
		csp_buffer_free(input.packet);
	}
	ck_assert_ptr_null(ifdata.rx_packet);
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT);
	csp_kiss_rx(&iface, capture.bytes, capture.length, NULL);
	ck_assert_int_eq(csp_qfifo_read(&input), CSP_ERR_NONE);
	csp_buffer_free(input.packet);
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT);
}
END_TEST

START_TEST(test_kiss_router_fifo_saturation_preserves_ownership) {
	kiss_capture_t capture = {0};
	csp_kiss_interface_data_t ifdata = {.tx_func = capture_kiss};
	csp_iface_t iface = {.name = "KISS-test", .interface_data = &ifdata, .driver_data = &capture};
	csp_init();
	ck_assert_int_eq(csp_kiss_add_interface(&iface), CSP_ERR_NONE);
	kiss_frame(&iface, &capture, 16);
	for (unsigned int i = 0; i < CSP_QFIFO_LEN; i++) csp_qfifo_wake_up();
	int woken = 0;
	csp_kiss_rx(&iface, capture.bytes, capture.length, NULL);
	csp_kiss_rx(&iface, capture.bytes, capture.length, &woken);
	ck_assert_int_eq(iface.tx_error, 2);
	ck_assert_ptr_null(ifdata.rx_packet);
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT);
	csp_qfifo_t input;
	for (unsigned int i = 0; i < CSP_QFIFO_LEN; i++) {
		ck_assert_int_eq(csp_qfifo_read(&input), CSP_ERR_NONE);
		ck_assert_ptr_null(input.packet);
	}
	csp_kiss_rx(&iface, capture.bytes, capture.length, NULL);
	ck_assert_int_eq(csp_qfifo_read(&input), CSP_ERR_NONE);
	ck_assert_ptr_nonnull(input.packet);
	csp_buffer_free(input.packet);
	ck_assert_int_eq(csp_buffer_remaining(), CSP_BUFFER_COUNT);
}
END_TEST

Suite * wire_suite(void) {
	Suite * s = suite_create("Wire format");
	TCase * tc = tcase_create("golden vectors");

	tcase_add_test(tc, test_csp_v2_header_golden_vector);
	tcase_add_test(tc, test_cfp2_can_golden_vector);
	tcase_add_test(tc, test_kiss_task_and_isr_exhaustion_recovery);
	tcase_add_test(tc, test_kiss_exact_capacity_and_malformed_recovery);
	tcase_add_test(tc, test_kiss_router_fifo_saturation_preserves_ownership);
	tcase_add_test(tc, test_kiss_rx_burst_preserves_reserve_and_drains);
	tcase_add_test(tc, test_kiss_oversized_tx_never_starts);
	tcase_add_test(tc, test_kiss_shared_delimiter);
	tcase_add_test(tc, test_kiss_invalid_escape_and_non_data_commands);
	suite_add_tcase(s, tc);

	return s;
}
