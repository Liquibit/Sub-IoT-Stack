/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Serial modem interface on an emulated UART. The test plays the host, which sends damaged and
 * incomplete frames, noise and more than the device can hold: the device must keep answering.
 * The device echoes ALP frames from a task of their own, as the ALP layer sends its responses.
 */

#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/ztest.h>

#include "bootstrap.h"
#include "errors.h"
#include "modem_interface.h"
#include "scheduler.h"

#include "copy_lock.h"

#define HEADER_SIZE      7U
#define MAX_PAYLOAD_SIZE UINT8_MAX
#define MAX_FRAME_SIZE   (HEADER_SIZE + MAX_PAYLOAD_SIZE)

/* The device handles a received frame right away */
#define PROMPT        K_MSEC(50)
/* It gives up an incomplete frame after a silence of 1 to 2 s, and allows shorter pauses */
#define SILENCE_MAX   K_MSEC(2050)
#define PAUSE_ALLOWED K_MSEC(950)

struct payload {
	uint8_t size;
	uint8_t data[MAX_PAYLOAD_SIZE];
};

static const struct device *const uart_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_sub_iot_uart));

static K_SEM_DEFINE(stack_ready, 0, 1);
static K_SEM_DEFINE(stack_blocked, 0, 1);
static K_SEM_DEFINE(stack_release, 0, 1);

/* Payloads to echo, in the order of reception */
K_MSGQ_DEFINE(echo_queue, sizeof(struct payload), 32, 1);

static uint8_t frame_counter;

/* Frames the host sends while the device handles a command */
static uint8_t next_frames[2 * MAX_FRAME_SIZE];
static size_t next_frames_size;

static void echo_task(void *arg)
{
	static struct payload echo;

	ARG_UNUSED(arg);

	if (k_msgq_get(&echo_queue, &echo, K_NO_WAIT) != 0) {
		return;
	}

	(void)sched_post_task(&echo_task);
	(void)modem_interface_transfer_bytes(echo.data, echo.size, SERIAL_MESSAGE_TYPE_ALP_DATA);
}

static void alp_handler(fifo_t *bytes)
{
	static struct payload received;

	received.size = fifo_get_size(bytes);
	(void)fifo_pop(bytes, received.data, received.size);

	if (next_frames_size > 0U) {
		(void)uart_emul_put_rx_data(uart_dev, next_frames, next_frames_size);
		next_frames_size = 0U;
		/* The emulated interrupt runs on a work queue */
		k_sleep(K_TICKS(1));
	}

	(void)k_msgq_put(&echo_queue, &received, K_NO_WAIT);
	(void)sched_post_task(&echo_task);
}

static void block_task(void *arg)
{
	ARG_UNUSED(arg);

	k_sem_give(&stack_blocked);
	(void)k_sem_take(&stack_release, K_FOREVER);
}

/* Called on the Sub-IoT work queue */
void bootstrap(void *arg)
{
	ARG_UNUSED(arg);

	(void)sched_register_task(&echo_task);
	(void)sched_register_task(&block_task);
	modem_interface_register_handler(&alp_handler, SERIAL_MESSAGE_TYPE_ALP_DATA);
	modem_interface_init(0U, 115200U, 0U, 0U);

	k_sem_give(&stack_ready);
}

/* Runs a task on the work queue of the stack, as long as an EEPROM write or a transmission does */
static void stack_block(void)
{
	zassert_equal(sched_post_task(&block_task), SUCCESS);
	zassert_ok(k_sem_take(&stack_blocked, K_SECONDS(1)));
}

static void send(const uint8_t *data, size_t size)
{
	zassert_equal(uart_emul_put_rx_data(uart_dev, data, size), size);
}

static size_t make_frame(uint8_t *frame, uint8_t type, const uint8_t *payload, uint8_t size)
{
	frame_counter++;
	frame[0] = 0xc0;
	frame[1] = 0x00;
	frame[2] = frame_counter;
	frame[3] = type;
	frame[4] = size;
	sys_put_be16(crc16_itu_t(0xffff, payload, size), &frame[5]);
	memcpy(&frame[HEADER_SIZE], payload, size);

	return HEADER_SIZE + size;
}

/* ALP frame whose payload is filled with one value */
static size_t make_alp_frame(uint8_t *frame, uint8_t fill, uint8_t size)
{
	uint8_t payload[MAX_PAYLOAD_SIZE];

	memset(payload, fill, size);

	return make_frame(frame, SERIAL_MESSAGE_TYPE_ALP_DATA, payload, size);
}

static void send_alp_frame(uint8_t fill, uint8_t size)
{
	uint8_t frame[MAX_FRAME_SIZE];

	send(frame, make_alp_frame(frame, fill, size));
}

/* Reads one frame of the device and checks its header and CRC */
static int read_frame(uint8_t *type, struct payload *payload)
{
	uint8_t header[HEADER_SIZE];

	if (uart_emul_get_tx_data(uart_dev, header, sizeof(header)) != sizeof(header)) {
		return -EAGAIN;
	}

	zassert_equal(header[0], 0xc0);
	zassert_equal(header[1], 0x00);
	*type = header[3];
	payload->size = header[4];
	zassert_equal(uart_emul_get_tx_data(uart_dev, payload->data, payload->size), payload->size);
	zassert_equal(crc16_itu_t(0xffff, payload->data, payload->size), sys_get_be16(&header[5]));

	return 0;
}

static void expect_echo(uint8_t fill, uint8_t size)
{
	struct payload payload;
	uint8_t type;

	zassert_ok(read_frame(&type, &payload), "No echo of %02x", fill);
	zassert_equal(type, SERIAL_MESSAGE_TYPE_ALP_DATA);
	zassert_equal(payload.size, size);
	for (size_t i = 0; i < size; i++) {
		zassert_equal(payload.data[i], fill);
	}
}

static void expect_nothing(void)
{
	struct payload payload;
	uint8_t type;

	zassert_equal(read_frame(&type, &payload), -EAGAIN, "Unexpected frame");
}

static void *serial_setup(void)
{
	struct payload payload;
	uint8_t type;

	zassert_ok(k_sem_take(&stack_ready, K_SECONDS(10)));
	k_sleep(PROMPT);

	zassert_ok(read_frame(&type, &payload));
	zassert_equal(type, SERIAL_MESSAGE_TYPE_REBOOTED);
	zassert_equal(payload.size, 1);

	return NULL;
}

/* Whatever a test sent, the device answers the next request */
static void serial_after(void *fixture)
{
	static const uint8_t request[] = {0x01};
	uint8_t frame[MAX_FRAME_SIZE];
	struct payload payload;
	uint8_t type;

	ARG_UNUSED(fixture);

	k_sem_give(&stack_release);
	k_sleep(SILENCE_MAX);
	k_sem_reset(&stack_release);
	(void)uart_emul_flush_tx_data(uart_dev);

	send(frame, make_frame(frame, SERIAL_MESSAGE_TYPE_PING_REQUEST, request, sizeof(request)));
	k_sleep(PROMPT);
	zassert_ok(read_frame(&type, &payload), "No ping response");
	zassert_equal(type, SERIAL_MESSAGE_TYPE_PING_RESPONSE);
	expect_nothing();
}

ZTEST(sub_iot_serial, test_payload_sizes)
{
	static const uint8_t sizes[] = {0, 1, 248, 249, 254, 255};

	ARRAY_FOR_EACH(sizes, i) {
		send_alp_frame(0x11, sizes[i]);
		k_sleep(PROMPT);
		expect_echo(0x11, sizes[i]);
	}
}

/* A UART without FIFO loses a byte of the next command while the interrupts are locked for long */
ZTEST(sub_iot_serial, test_interrupts_during_copy)
{
	copy_lock_reset();
	send_alp_frame(0x12, MAX_PAYLOAD_SIZE);
	k_sleep(PROMPT);
	expect_echo(0x12, MAX_PAYLOAD_SIZE);

	zassert_equal(copy_lock_longest(false), MAX_PAYLOAD_SIZE);
	zassert_true(copy_lock_longest(true) <= HEADER_SIZE, "%zu bytes copied with a lock",
		     copy_lock_longest(true));
}

/* The answers together do not fit in the device: it answers one command after the other */
ZTEST(sub_iot_serial, test_answers_larger_than_fifo)
{
	size_t size = make_alp_frame(next_frames, 0x02, 120);

	size += make_alp_frame(&next_frames[size], 0x03, 120);
	next_frames_size = size;
	send_alp_frame(0x01, 255);
	k_sleep(PROMPT);

	expect_echo(0x01, 255);
	expect_echo(0x02, 120);
	expect_echo(0x03, 120);
}

ZTEST(sub_iot_serial, test_pause_in_frame)
{
	uint8_t frame[MAX_FRAME_SIZE];
	size_t size = make_alp_frame(frame, 0x22, 20);

	/* Before, in and after the header */
	send(frame, 1);
	k_sleep(PAUSE_ALLOWED);
	send(&frame[1], 4);
	k_sleep(PAUSE_ALLOWED);
	send(&frame[5], 10);
	k_sleep(PAUSE_ALLOWED);
	send(&frame[15], size - 15);
	k_sleep(PROMPT);

	expect_echo(0x22, 20);
}

/* A host that waits for the answer to its next command gets it */
ZTEST(sub_iot_serial, test_truncated_frame)
{
	uint8_t frame[MAX_FRAME_SIZE];
	size_t size = make_alp_frame(frame, 0x33, 100);

	/* Every part of the header and of the payload */
	for (size_t sent = 1; sent < size; sent++) {
		send(frame, sent);
		k_sleep(SILENCE_MAX);
		send_alp_frame(0x34, 10);
		k_sleep(PROMPT);
		expect_echo(0x34, 10);
		expect_nothing();
	}
}

/* The next command follows at once: it is not lost with the frame, wherever that one ends */
ZTEST(sub_iot_serial, test_frame_behind_truncated_frame)
{
	uint8_t frame[MAX_FRAME_SIZE];
	size_t size = make_alp_frame(frame, 0x43, 100);

	for (size_t sent = 1; sent < size; sent++) {
		send(frame, sent);
		send_alp_frame(0x44, 10);
		k_sleep(SILENCE_MAX);
		expect_echo(0x44, 10);
		expect_nothing();
	}
}

/* All of them are given up after a single silence */
ZTEST(sub_iot_serial, test_many_incomplete_frames)
{
	uint8_t bytes[120];

	for (size_t i = 0; i < sizeof(bytes); i += 6) {
		memcpy(&bytes[i], (const uint8_t[]){0xc0, 0x00, 0x01, 0x01, 0xff, 0x55}, 6);
	}
	send(bytes, sizeof(bytes));
	send_alp_frame(0x55, 10);
	k_sleep(SILENCE_MAX);

	expect_echo(0x55, 10);
}

/* No frame has this message type: do not wait for its payload */
ZTEST(sub_iot_serial, test_unknown_message_type)
{
	send((const uint8_t[]){0xc0, 0x00, 0x01, 0x00, 0xff, 0x12, 0x34}, HEADER_SIZE);
	send((const uint8_t[]){0xc0, 0x00, 0x01, 0x06, 0xff, 0x12, 0x34}, HEADER_SIZE);
	send_alp_frame(0x66, 10);
	k_sleep(PROMPT);

	expect_echo(0x66, 10);
}

ZTEST(sub_iot_serial, test_corrupted_frame)
{
	uint8_t frame[MAX_FRAME_SIZE];
	size_t size = make_alp_frame(frame, 0x77, 50);

	frame[20] ^= 0x01;
	send(frame, size);
	send_alp_frame(0x78, 10);
	k_sleep(PROMPT);

	expect_echo(0x78, 10);
	expect_nothing();
}

/* The device keeps the first commands, and the others are lost without stopping it */
ZTEST(sub_iot_serial, test_receive_buffer_full)
{
	stack_block();
	for (size_t i = 0; i < 10; i++) {
		send_alp_frame(0x80 + i, 93);
	}
	k_sleep(PROMPT);
	k_sem_give(&stack_release);
	k_sleep(PROMPT);

	expect_echo(0x80, 93);
	expect_echo(0x81, 93);
	expect_nothing();

	/* Without waiting for the rest of the third command */
	send_alp_frame(0x8f, 10);
	k_sleep(PROMPT);
	expect_echo(0x8f, 10);
}

/* Bytes are lost inside the second frame, for example while an interrupt handler took long */
ZTEST(sub_iot_serial, test_overrun)
{
	uint8_t frame[MAX_FRAME_SIZE];
	size_t size;

	stack_block();
	send_alp_frame(0x91, 10);
	size = make_alp_frame(frame, 0x92, 50);
	send(frame, 20);
	k_sleep(PROMPT);
	uart_emul_set_errors(uart_dev, UART_ERROR_OVERRUN);
	send(&frame[30], size - 30);
	send_alp_frame(0x93, 10);
	k_sleep(PROMPT);
	k_sem_give(&stack_release);
	k_sleep(PROMPT);

	expect_echo(0x91, 10);
	expect_echo(0x93, 10);
	expect_nothing();
}

/* An open line or a wrong baud rate */
ZTEST(sub_iot_serial, test_noise)
{
	static const uint8_t frame_bytes[] = {0xc0, 0x00, 0x01};
	uint8_t noise[64];

	for (size_t round = 0; round < 200; round++) {
		sys_rand_get(noise, sizeof(noise));
		/* Make parts of frames likely */
		for (size_t i = 0; i < sizeof(noise); i++) {
			if ((noise[i] & 0x03) != 0) {
				noise[i] = frame_bytes[(noise[i] >> 2) % sizeof(frame_bytes)];
			}
		}
		if ((round % 20) == 0) {
			uart_emul_set_errors(uart_dev, UART_ERROR_OVERRUN);
		}
		send(noise, sizeof(noise));
		k_sleep(K_MSEC(noise[0] % 8));
	}
	k_sleep(SILENCE_MAX);
	(void)uart_emul_flush_tx_data(uart_dev);

	send_alp_frame(0xa1, 10);
	k_sleep(PROMPT);
	expect_echo(0xa1, 10);
}

ZTEST_SUITE(sub_iot_serial, NULL, serial_setup, NULL, serial_after, NULL);
