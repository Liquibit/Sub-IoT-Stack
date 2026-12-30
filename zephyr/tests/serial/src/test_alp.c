/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ALP commands over the serial modem interface, on an emulated UART. The test plays the host, and
 * the interface to the other devices: every command which requests a response must get its end.
 */

#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/ztest.h>

#include "alp_layer.h"
#include "bootstrap.h"
#include "d7ap_fs.h"
#include "errors.h"
#include "modem_interface.h"
#include "phy.h"
#include "scheduler.h"

#include "copy_lock.h"

#define HEADER_SIZE      7U
#define MAX_PAYLOAD_SIZE UINT8_MAX
#define MAX_FRAME_SIZE   (HEADER_SIZE + MAX_PAYLOAD_SIZE)

/* The device handles a received frame right away */
#define PROMPT K_MSEC(50)

/* Interface of the test, with transactions as DASH7 */
#define NODE_ITF_ID     ALP_ITF_ID_BLE
#define UNKNOWN_ITF_ID  0x42
/* Interface status of a response from a node, as long as that of DASH7 */
#define NODE_STATUS_LEN 20U
/* Does not exist: the application answers a read of it */
#define APP_FILE_ID     0x60

#define REQUEST_TAG(tag)     (ALP_OP_REQUEST_TAG | BIT(7)), tag
#define END_OK(tag)          (ALP_OP_RESPONSE_TAG | BIT(7)), tag
#define END_ERROR(tag)       (ALP_OP_RESPONSE_TAG | BIT(7) | BIT(6)), tag
#define FORWARD_NODE         ALP_OP_FORWARD, NODE_ITF_ID
#define INTERFACE_STATUS     (ALP_OP_STATUS | BIT(6))
#define SERIAL_STATUS        INTERFACE_STATUS, ALP_ITF_ID_SERIAL, 0
#define READ_UID             ALP_OP_READ_FILE_DATA, D7A_FILE_UID_FILE_ID, 0, D7A_FILE_UID_SIZE
#define READ_UID_PROPERTIES  ALP_OP_READ_FILE_PROPERTIES, D7A_FILE_UID_FILE_ID
/* Lengths of 64 and more take two bytes */
#define LENGTH(len)          BIT(6), len
#define READ_APP(len)        ALP_OP_READ_FILE_DATA, APP_FILE_ID, 0, LENGTH(len)
#define RETURN_APP(len)      ALP_OP_RETURN_FILE_DATA, APP_FILE_ID, 0, LENGTH(len)
#define RETURN_APP_SIZE(len) (5U + (len))

struct payload {
	uint8_t size;
	uint8_t data[MAX_PAYLOAD_SIZE];
};

#define PAYLOAD(...)                                                                               \
	(&(const struct payload){.size = sizeof((const uint8_t[]){__VA_ARGS__}),                   \
				 .data = {__VA_ARGS__}})

static const struct device *const uart_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_sub_iot_uart));

static K_SEM_DEFINE(stack_ready, 0, 1);
static K_SEM_DEFINE(task_done, 0, 1);

/* Commands the device forwarded to the nodes */
static uint16_t trans_ids[8];
static size_t trans_count;

/* Response of the device to a request from a node */
static struct payload node_response;
static bool serial_was_busy;

/* Commands of the application of the device */
static uint8_t completed_tag;
static bool completed_success;
static size_t completed_count;

/* Data which is not requested, for the application of the device */
static size_t application_data_count;
static bool application_takes_data;
static bool application_waited;

static size_t wave_end_count;

static uint8_t frame_counter;

static error_t node_send(uint8_t *payload, uint8_t len, uint8_t expected_response_len,
			 uint16_t *trans_id, alp_interface_config_t *config)
{
	static uint16_t last_trans_id;

	ARG_UNUSED(expected_response_len);

	if (config == NULL) {
		node_response.size = len;
		memcpy(node_response.data, payload, len);
		serial_was_busy = !modem_interface_has_room(1U, UINT8_MAX / 2);
		return SUCCESS;
	}

	*trans_id = ++last_trans_id;
	if (trans_count < ARRAY_SIZE(trans_ids)) {
		trans_ids[trans_count++] = *trans_id;
	}

	return SUCCESS;
}

static void command_completed(uint8_t tag_id, bool success)
{
	completed_tag = tag_id;
	completed_success = success;
	completed_count++;
}

static void command_result(alp_command_t *command, alp_interface_status_t *status)
{
	ARG_UNUSED(status);

	application_data_count++;
	application_waited = modem_interface_has_room(1U, UINT8_MAX);
	if (application_takes_data) {
		/* As an application which parses it */
		zassert_equal(fifo_skip(&command->alp_command_fifo,
					fifo_get_size(&command->alp_command_fifo)),
			      SUCCESS);
	}
}

static alp_status_codes_t unhandled_read(const alp_interface_status_t *status,
					 alp_operand_file_data_request_t operand,
					 uint8_t *response)
{
	ARG_UNUSED(status);

	if (operand.file_offset.file_id != APP_FILE_ID) {
		return ALP_STATUS_FILE_ID_NOT_EXISTS;
	}

	memset(response, 0x5a, operand.requested_data_length);

	return ALP_STATUS_OK;
}

/* Runs a function on the work queue of the stack */
static void function_task(void *arg)
{
	void (*function)(void) = arg;

	function();
	k_sem_give(&task_done);
}

static void run_on_stack(void (*function)(void))
{
	zassert_equal(sched_post_task_prio(&function_task, MAX_PRIORITY, function), SUCCESS);
	zassert_ok(k_sem_take(&task_done, K_SECONDS(1)));
}

/* Called on the Sub-IoT work queue */
void bootstrap(void *arg)
{
	static alp_interface_t node_itf = {.itf_id = NODE_ITF_ID, .send_command = node_send};
	static alp_init_args_t init_args = {
		.alp_command_completed_cb = command_completed,
		.alp_command_result_cb = command_result,
		.alp_unhandled_read_action_cb = unhandled_read,
	};

	ARG_UNUSED(arg);

	(void)sched_register_task(&function_task);
	/* Data which is not requested goes to the host, as on a gateway */
	alp_layer_init(&init_args, true);
	alp_layer_register_interface(&node_itf);

	k_sem_give(&stack_ready);
}

static void send_frame(uint8_t type, const struct payload *payload)
{
	uint8_t frame[MAX_FRAME_SIZE] = {0xc0, 0x00, ++frame_counter, type, payload->size};
	size_t size = HEADER_SIZE + payload->size;

	sys_put_be16(crc16_itu_t(0xffff, payload->data, payload->size), &frame[5]);
	memcpy(&frame[HEADER_SIZE], payload->data, payload->size);
	zassert_equal(uart_emul_put_rx_data(uart_dev, frame, size), size);
	k_sleep(PROMPT);
}

static void send_command(const struct payload *command)
{
	send_frame(SERIAL_MESSAGE_TYPE_ALP_DATA, command);
}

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

static void expect_frame(uint8_t expected_type, const struct payload *expected)
{
	struct payload payload;
	uint8_t type;

	zassert_ok(read_frame(&type, &payload), "No answer");
	zassert_equal(type, expected_type);
	zassert_equal(payload.size, expected->size, "Answer of %u bytes", payload.size);
	zassert_mem_equal(payload.data, expected->data, expected->size);
}

static void expect_answer(const struct payload *expected)
{
	expect_frame(SERIAL_MESSAGE_TYPE_ALP_DATA, expected);
}

static void expect_nothing(void)
{
	struct payload payload;
	uint8_t type;

	zassert_equal(read_frame(&type, &payload), -EAGAIN, "Unexpected answer");
}

static alp_interface_status_t node_status(void)
{
	alp_interface_status_t status = {.itf_id = NODE_ITF_ID, .len = NODE_STATUS_LEN};

	memset(status.itf_status, 0x33, NODE_STATUS_LEN);

	return status;
}

/* Data of a file, filled with one value */
static void make_file_data(uint8_t *payload, uint8_t fill, uint8_t size)
{
	if (size > 0U) {
		memcpy(payload, (const uint8_t[]){RETURN_APP(size - RETURN_APP_SIZE(0U))},
		       RETURN_APP_SIZE(0U));
		memset(&payload[RETURN_APP_SIZE(0U)], fill, size - RETURN_APP_SIZE(0U));
	}
}

/* Response of a node to a forwarded command */
static void receive_response(size_t command, uint8_t fill, uint8_t size)
{
	alp_interface_status_t status = node_status();
	uint8_t payload[MAX_PAYLOAD_SIZE];

	make_file_data(payload, fill, size);
	alp_layer_received_response(trans_ids[command], payload, size, &status);
}

static void complete_forward(size_t command)
{
	alp_interface_status_t status = {.itf_id = NODE_ITF_ID};
	error_t error = SUCCESS;

	alp_layer_forwarded_command_completed(trans_ids[command], &error, &status, true);
}

/* The host gets the response of the node, with one interface status */
static void expect_response(uint8_t tag, uint8_t fill, uint8_t size)
{
	alp_interface_status_t status = node_status();
	struct payload expected = {.size = 2U + size + 3U + NODE_STATUS_LEN,
				   .data = {ALP_OP_RESPONSE_TAG, tag}};

	make_file_data(&expected.data[2], fill, size);
	expected.data[2U + size] = INTERFACE_STATUS;
	memcpy(&expected.data[3U + size], &status, 2U + NODE_STATUS_LEN);
	expect_answer(&expected);
}

/* The host gets the data a node sends without a request */
static void expect_data(uint8_t fill, uint8_t size)
{
	alp_interface_status_t status = node_status();
	struct payload expected = {.size = size + 3U + NODE_STATUS_LEN};

	make_file_data(expected.data, fill, size);
	expected.data[size] = INTERFACE_STATUS;
	memcpy(&expected.data[size + 1U], &status, 2U + NODE_STATUS_LEN);
	expect_answer(&expected);
}

static void expect_end(uint8_t tag)
{
	expect_answer(PAYLOAD(END_OK(tag), INTERFACE_STATUS, NODE_ITF_ID, 0));
}

/* Task functions of the Sub-IoT thread */

static uint8_t response_size;

static void respond_and_complete(void)
{
	receive_response(0U, 0x11, response_size);
	complete_forward(0U);
}

static void respond_twice_and_complete(void)
{
	receive_response(0U, 0x21, 200);
	receive_response(1U, 0x22, 200);
	complete_forward(0U);
	complete_forward(1U);
}

static void fill_serial(void)
{
	uint8_t data[MAX_PAYLOAD_SIZE] = {0};

	zassert_equal(modem_interface_transfer_bytes(data, sizeof(data),
						     SERIAL_MESSAGE_TYPE_LOGGING),
		      SUCCESS);
}

static void complete_with_full_serial(void)
{
	fill_serial();
	complete_forward(0U);
}

static bool request_accepted;

static void receive_request(alp_itf_id_t itf_id, const struct payload *request)
{
	alp_interface_status_t status = node_status();
	alp_command_t *command = alp_layer_command_alloc(false, false);

	zassert_not_null(command);
	command->origin_itf_id = itf_id;
	command->respond_when_completed = true;
	zassert_true(alp_append_interface_status(command, &status));
	zassert_equal(fifo_put(&command->alp_command_fifo, (uint8_t *)request->data, request->size),
		      SUCCESS);
	request_accepted = alp_layer_process(command);
}

static void node_request_with_full_serial(void)
{
	fill_serial();
	receive_request(ALP_ITF_ID_SERIAL, PAYLOAD(REQUEST_TAG(4)));
	receive_request(NODE_ITF_ID, PAYLOAD(READ_UID));
}

static void receive_data(uint8_t fill, uint8_t size)
{
	alp_interface_status_t status = node_status();
	alp_command_t *command = alp_layer_command_alloc(false, false);
	uint8_t payload[MAX_PAYLOAD_SIZE];

	make_file_data(payload, fill, size);
	zassert_not_null(command);
	command->origin_itf_id = NODE_ITF_ID;
	zassert_true(alp_append_interface_status(command, &status));
	zassert_equal(fifo_put(&command->alp_command_fifo, payload, size), SUCCESS);
	(void)alp_layer_process(command);
}

/* The second data fits in the FIFO behind the answer to the host, the first does not */
static void receive_data_during_answer(void)
{
	receive_request(ALP_ITF_ID_SERIAL, PAYLOAD(REQUEST_TAG(4), READ_APP(140)));
	receive_data(0x51, 150);
	receive_data(0x52, 70);
}

#define MAX_WAITING (CONFIG_SUB_IOT_ALP_MAX_ACTIVE_COMMAND_COUNT - 1)

static bool are_commands_taken;

/* As much data as the device has commands for, while the FIFO is full */
static void receive_data_with_full_serial(void)
{
	fill_serial();
	for (uint8_t i = 0U; i < MAX_WAITING; i++) {
		receive_data(i, 200);
	}
}

static void try_command(void)
{
	alp_command_t *command = alp_layer_command_alloc(false, false);

	are_commands_taken = (command == NULL);
	if (command != NULL) {
		(void)alp_layer_command_free(command);
	}
}

static void wave_ended(packet_t *packet)
{
	ARG_UNUSED(packet);

	wave_end_count++;
}

#define WAVE_SECONDS 3

static void start_continuous_wave(void)
{
	static phy_tx_config_t config = {
		.channel_id.channel_header.ch_coding = PHY_CODING_CW,
		.channel_id.channel_header.ch_class = PHY_CLASS_LO_RATE,
		.channel_id.channel_header.ch_freq_band = PHY_BAND_868,
		.syncword_class = PHY_SYNCWORD_CLASS1,
		.eirp = 10,
	};

	phy_continuous_tx(&config, WAVE_SECONDS, wave_ended);
}

static void receive_invalid_node_request(void)
{
	receive_request(NODE_ITF_ID,
			PAYLOAD(REQUEST_TAG(9), ALP_OP_FORWARD, UNKNOWN_ITF_ID, READ_UID));
}

static void take_commands(void)
{
	while (alp_layer_command_alloc(false, false) != NULL) {
	}
}

static uint8_t application_tag;

static void send_application_command(void)
{
	alp_interface_config_t config = {.itf_id = NODE_ITF_ID};
	alp_command_t *command = alp_layer_command_alloc(true, true);

	zassert_not_null(command);
	application_tag = command->tag_id;
	zassert_true(alp_append_forward_action(command, &config, 0));
	zassert_true(alp_append_read_file_data_action(command, D7A_FILE_UID_FILE_ID, 0,
						      D7A_FILE_UID_SIZE, true, false));
	(void)alp_layer_process(command);
}

static int free_commands;

static void count_commands(void)
{
	alp_command_t *taken[CONFIG_SUB_IOT_ALP_MAX_ACTIVE_COMMAND_COUNT];

	free_commands = 0;
	while ((free_commands < ARRAY_SIZE(taken)) &&
	       ((taken[free_commands] = alp_layer_command_alloc(false, false)) != NULL)) {
		free_commands++;
	}

	for (int i = 0; i < free_commands; i++) {
		(void)alp_layer_command_free(taken[i]);
	}
}

static void *alp_setup(void)
{
	struct payload payload;
	uint8_t type;

	zassert_ok(k_sem_take(&stack_ready, K_SECONDS(10)));
	k_sleep(PROMPT);
	zassert_ok(read_frame(&type, &payload));
	zassert_equal(type, SERIAL_MESSAGE_TYPE_REBOOTED);

	return NULL;
}

static void alp_before(void *fixture)
{
	ARG_UNUSED(fixture);

	trans_count = 0U;
	completed_count = 0U;
	node_response.size = 0U;
	serial_was_busy = false;
	application_data_count = 0U;
	application_takes_data = false;
	application_waited = false;
	wave_end_count = 0U;
}

/* Nothing is left of a test: all commands are free, except the one which is reserved */
static void alp_after(void *fixture)
{
	ARG_UNUSED(fixture);

	k_sleep(PROMPT);
	expect_nothing();
	run_on_stack(count_commands);
	zassert_equal(free_commands, CONFIG_SUB_IOT_ALP_MAX_ACTIVE_COMMAND_COUNT - 1);
}

/* The end of a command follows its response at once. Both only fit together up to 218 bytes. */
ZTEST(sub_iot_serial_alp, test_large_response)
{
	static const uint8_t sizes[] = {0, 10, 218, 219, 227, 230};

	ARRAY_FOR_EACH(sizes, i) {
		trans_count = 0U;
		send_command(PAYLOAD(REQUEST_TAG(i), FORWARD_NODE, READ_UID));
		zassert_equal(trans_count, 1U);
		response_size = sizes[i];
		run_on_stack(respond_and_complete);
		k_sleep(PROMPT);

		expect_response(i, 0x11, sizes[i]);
		expect_end(i);
		expect_nothing();
	}
}

/* The answers stay in order, also when a short one would fit before a long one */
ZTEST(sub_iot_serial_alp, test_large_responses_to_two_commands)
{
	send_command(PAYLOAD(REQUEST_TAG(1), FORWARD_NODE, READ_UID));
	send_command(PAYLOAD(REQUEST_TAG(2), FORWARD_NODE, READ_UID));
	zassert_equal(trans_count, 2U);
	run_on_stack(respond_twice_and_complete);
	k_sleep(PROMPT);

	expect_response(1, 0x21, 200);
	expect_response(2, 0x22, 200);
	expect_end(1);
	expect_end(2);
}

/* Other data, as that of a node which is forwarded, fills the FIFO when the command ends */
ZTEST(sub_iot_serial_alp, test_end_with_full_fifo)
{
	struct payload payload;
	uint8_t type;

	send_command(PAYLOAD(REQUEST_TAG(3), FORWARD_NODE, READ_UID));
	run_on_stack(complete_with_full_serial);
	k_sleep(PROMPT);

	zassert_ok(read_frame(&type, &payload));
	zassert_equal(type, SERIAL_MESSAGE_TYPE_LOGGING);
	expect_end(3);
}

/*
 * A node does not wait for its response until the data for the host is sent. The command of the
 * host before it does.
 */
ZTEST(sub_iot_serial_alp, test_node_request_with_full_fifo)
{
	struct payload payload;
	uint8_t type;

	run_on_stack(node_request_with_full_serial);
	k_sleep(PROMPT);

	zassert_equal(node_response.size, 4U + D7A_FILE_UID_SIZE);
	zassert_true(serial_was_busy, "Response after the serial data");
	zassert_ok(read_frame(&type, &payload));
	zassert_equal(type, SERIAL_MESSAGE_TYPE_LOGGING);
	expect_answer(PAYLOAD(END_OK(4)));
}

/*
 * The host gets all the data of the nodes, in order. The device processes it at once, only the copy
 * for the host waits, also when the application took the data meanwhile.
 */
ZTEST(sub_iot_serial_alp, test_node_data_during_answer)
{
	struct payload answer = {.size = RETURN_APP_SIZE(140) + 2U};

	make_file_data(answer.data, 0x5a, RETURN_APP_SIZE(140));
	memcpy(&answer.data[RETURN_APP_SIZE(140)], (const uint8_t[]){END_OK(4)}, 2);

	for (int i = 0; i < 2; i++) {
		application_takes_data = (i == 1);
		application_data_count = 0U;
		run_on_stack(receive_data_during_answer);
		k_sleep(PROMPT);

		zassert_equal(application_data_count, 2U);
		zassert_false(application_waited, "Data processed after the answer");
		expect_answer(&answer);
		expect_data(0x51, 150);
		expect_data(0x52, 70);
		expect_nothing();
	}
}

/* The copies for the host take all commands but the reserved one, until they are sent */
ZTEST(sub_iot_serial_alp, test_node_data_takes_all_commands)
{
	struct payload payload;
	uint8_t type;

	run_on_stack(receive_data_with_full_serial);
	run_on_stack(try_command);
	zassert_true(are_commands_taken);
	k_sleep(PROMPT);

	zassert_equal(application_data_count, MAX_WAITING);
	zassert_ok(read_frame(&type, &payload));
	zassert_equal(type, SERIAL_MESSAGE_TYPE_LOGGING);
	for (uint8_t i = 0U; i < MAX_WAITING; i++) {
		expect_data(i, 200);
	}
	send_command(PAYLOAD(REQUEST_TAG(1)));
	expect_answer(PAYLOAD(END_OK(1)));
}

/* The response to a read holds up to 248 bytes, and the end of the command */
ZTEST(sub_iot_serial_alp, test_read_sizes)
{
	for (uint8_t len = 240U; len != 0U; len++) {
		struct payload expected = {.size = RETURN_APP_SIZE(len) + 2U};

		send_command(PAYLOAD(REQUEST_TAG(len), READ_APP(len)));
		if (len <= 248U) {
			make_file_data(expected.data, 0x5a, RETURN_APP_SIZE(len));
			memcpy(&expected.data[RETURN_APP_SIZE(len)], (const uint8_t[]){END_OK(len)},
			       2);
			expect_answer(&expected);
		} else {
			expect_answer(PAYLOAD(END_ERROR(len)));
		}
		expect_nothing();
	}
}

/* The device does not know yet that it needs room for the tag */
ZTEST(sub_iot_serial_alp, test_read_before_tag_request)
{
	send_command(PAYLOAD(READ_APP(249), REQUEST_TAG(5)));
	expect_answer(PAYLOAD(END_ERROR(5)));
	send_command(PAYLOAD(READ_APP(250), REQUEST_TAG(6)));
	expect_answer(PAYLOAD(END_ERROR(6)));
}

/* The host gets what fits, in complete actions */
ZTEST(sub_iot_serial_alp, test_reads_too_long_together)
{
	struct payload expected = {.size = RETURN_APP_SIZE(240) + 2U};

	make_file_data(expected.data, 0x5a, RETURN_APP_SIZE(240));
	memcpy(&expected.data[RETURN_APP_SIZE(240)], (const uint8_t[]){END_ERROR(7)}, 2);

	send_command(PAYLOAD(REQUEST_TAG(7), READ_APP(240), READ_UID));
	expect_answer(&expected);
	send_command(PAYLOAD(REQUEST_TAG(7), READ_APP(240), READ_UID_PROPERTIES));
	expect_answer(&expected);
	/* The last one fits, but not together with the tag */
	send_command(PAYLOAD(REQUEST_TAG(7), READ_APP(240), ALP_OP_READ_FILE_DATA,
			     D7A_FILE_UID_FILE_ID, 0, 5));
	expect_answer(&expected);
}

/* Refused before or while it is processed, with the tag of the host */
ZTEST(sub_iot_serial_alp, test_invalid_command)
{
	/* Operation which does not exist */
	send_command(PAYLOAD(REQUEST_TAG(1), 0x3e, READ_UID));
	expect_answer(PAYLOAD(END_ERROR(1), SERIAL_STATUS));
	/* Forward to an interface which does not exist */
	send_command(PAYLOAD(REQUEST_TAG(2), ALP_OP_FORWARD, UNKNOWN_ITF_ID, READ_UID));
	expect_answer(PAYLOAD(END_ERROR(2), SERIAL_STATUS));
	/* Incomplete */
	send_command(PAYLOAD(REQUEST_TAG(3), ALP_OP_READ_FILE_DATA, D7A_FILE_UID_FILE_ID));
	expect_answer(PAYLOAD(END_ERROR(3), SERIAL_STATUS));
	/* The tag does not have to be the first action */
	send_command(PAYLOAD(READ_UID, REQUEST_TAG(4), 0x3e));
	expect_answer(PAYLOAD(END_ERROR(4), SERIAL_STATUS));
	/* Query with a mask, which is not supported */
	send_command(PAYLOAD(REQUEST_TAG(5), ALP_OP_BREAK_QUERY, 0x50, 1, 0xff,
			     D7A_FILE_UID_FILE_ID, 0));
	expect_answer(PAYLOAD(END_ERROR(5)));
}

/* A response to the device does not request one itself. The host gets the end with its own tag. */
ZTEST(sub_iot_serial_alp, test_tag_request_with_tag_response)
{
	send_command(PAYLOAD(REQUEST_TAG(5), END_OK(5)));
	expect_answer(PAYLOAD(END_ERROR(5)));
	send_command(PAYLOAD(REQUEST_TAG(5), END_OK(6)));
	expect_answer(PAYLOAD(END_ERROR(5)));
	send_command(PAYLOAD(REQUEST_TAG(7)));
	expect_answer(PAYLOAD(END_OK(7)));
}

/* The tag behind a forward is that of the other device */
ZTEST(sub_iot_serial_alp, test_invalid_command_with_two_tags)
{
	struct payload command = {
		.size = 253U,
		.data = {REQUEST_TAG(5), FORWARD_NODE, ALP_OP_REQUEST_TAG, 9,
			 ALP_OP_WRITE_FILE_DATA, APP_FILE_ID, 0, LENGTH(253U - 11U)},
	};

	send_command(PAYLOAD(REQUEST_TAG(5), FORWARD_NODE, REQUEST_TAG(9), 0x3e));
	expect_answer(PAYLOAD(END_ERROR(5), SERIAL_STATUS));
	send_command(PAYLOAD(REQUEST_TAG(6), ALP_OP_INDIRECT_FORWARD, D7A_FILE_UID_FILE_ID,
			     REQUEST_TAG(9), 0x3e));
	expect_answer(PAYLOAD(END_ERROR(6), SERIAL_STATUS));
	/* Too long */
	send_command(&command);
	expect_answer(PAYLOAD(END_ERROR(5)));
	/* The host itself does not request a response */
	send_command(PAYLOAD(FORWARD_NODE, REQUEST_TAG(9), 0x3e));
	expect_nothing();
	zassert_equal(trans_count, 0U);
}

/*
 * The host gets the data it sends itself back twice: as data which is not requested, and in the
 * answer. Only the answer is left when both do not fit in the FIFO together.
 */
ZTEST(sub_iot_serial_alp, test_file_data_with_tag_request)
{
	static const uint8_t lengths[] = {64, 115, 116, 200, 245};

	ARRAY_FOR_EACH(lengths, i) {
		uint8_t size = RETURN_APP_SIZE(lengths[i]);
		struct payload command = {.size = 2U + size, .data = {REQUEST_TAG(i)}};
		struct payload expected = {.size = size};

		make_file_data(&command.data[2], 0x44, size);
		make_file_data(expected.data, 0x44, size);
		send_command(&command);

		if (lengths[i] <= 115U) {
			memcpy(&expected.data[size], (const uint8_t[]){SERIAL_STATUS}, 3);
			expected.size += 3U;
			expect_answer(&expected);
		}

		memcpy(&expected.data[expected.size], (const uint8_t[]){END_OK(i)}, 2);
		expected.size += 2U;
		expect_answer(&expected);
		expect_nothing();
	}
}

/* Without a tag request there is only the copy */
ZTEST(sub_iot_serial_alp, test_file_data_without_tag_request)
{
	struct payload command = {.size = RETURN_APP_SIZE(247U)};
	struct payload expected = {.size = RETURN_APP_SIZE(247U) + 3U};

	make_file_data(command.data, 0x44, command.size);
	make_file_data(expected.data, 0x44, command.size);
	memcpy(&expected.data[command.size], (const uint8_t[]){SERIAL_STATUS}, 3);
	send_command(&command);
	expect_answer(&expected);
}

/* No response is requested, or it is not known with which tag */
ZTEST(sub_iot_serial_alp, test_invalid_command_without_tag)
{
	send_command(PAYLOAD(0x3e, REQUEST_TAG(1)));
	expect_nothing();
	send_command(PAYLOAD(READ_UID, 0x3e));
	expect_nothing();
	send_command(PAYLOAD(ALP_OP_REQUEST_TAG, 2, 0x3e));
	expect_nothing();
	send_command(PAYLOAD(ALP_OP_REQUEST_TAG | BIT(7)));
	expect_nothing();
}

/* The device needs 3 of the 255 bytes for the interface status */
ZTEST(sub_iot_serial_alp, test_command_too_long)
{
	for (uint8_t size = 251U; size != 0U; size++) {
		struct payload command = {
			.size = size,
			.data = {REQUEST_TAG(size), ALP_OP_WRITE_FILE_DATA, APP_FILE_ID, 0,
				 LENGTH(size - 7U)},
		};

		/* The write is refused as well, since the file does not exist */
		send_command(&command);
		expect_answer(PAYLOAD(END_ERROR(size)));
		expect_nothing();
	}
}

ZTEST(sub_iot_serial_alp, test_no_free_command)
{
	run_on_stack(take_commands);
	send_command(PAYLOAD(REQUEST_TAG(8), READ_UID));
	run_on_stack(alp_layer_free_commands);
	expect_answer(PAYLOAD(END_ERROR(8)));
}

/* Nothing changes for the nodes: they get no response to such a command */
ZTEST(sub_iot_serial_alp, test_invalid_node_request)
{
	run_on_stack(receive_invalid_node_request);
	k_sleep(PROMPT);
	zassert_false(request_accepted);
	zassert_equal(node_response.size, 0U);
}

/* A UART without FIFO loses a byte of the next command while the interrupts are locked for long */
ZTEST(sub_iot_serial_alp, test_interrupts_during_copy)
{
	struct payload command = {.size = 2U + RETURN_APP_SIZE(200U), .data = {REQUEST_TAG(8)}};
	struct payload answer;
	uint8_t type;

	make_file_data(&command.data[2], 0x44, RETURN_APP_SIZE(200U));
	copy_lock_reset();
	send_command(&command);

	zassert_ok(read_frame(&type, &answer), "No answer");
	zassert_true(copy_lock_longest(false) >= command.size);
	zassert_true(copy_lock_longest(true) <= HEADER_SIZE, "%zu bytes copied with a lock",
		     copy_lock_longest(true));
}

/* The host starts again, the application of the device does not know about it */
ZTEST(sub_iot_serial_alp, test_ping)
{
	send_command(PAYLOAD(REQUEST_TAG(9), FORWARD_NODE, READ_UID));
	run_on_stack(send_application_command);
	k_sleep(PROMPT);
	zassert_equal(trans_count, 2U);
	zassert_equal(completed_count, 0U);

	send_frame(SERIAL_MESSAGE_TYPE_PING_REQUEST, PAYLOAD(0x01));
	expect_frame(SERIAL_MESSAGE_TYPE_PING_RESPONSE, PAYLOAD(0x02));
	zassert_equal(completed_count, 1U, "Command of the application not completed");
	zassert_equal(completed_tag, application_tag);
	zassert_false(completed_success);

	/* The host does not expect the end of its command anymore */
	response_size = 10U;
	run_on_stack(respond_and_complete);
	k_sleep(PROMPT);
	expect_nothing();
}

/* The radio driver blocks the stack for a second at a time: the whole answer comes in between */
ZTEST(sub_iot_serial_alp, test_read_during_continuous_wave)
{
	struct payload answer = {.size = RETURN_APP_SIZE(200) + 2U};

	make_file_data(answer.data, 0x5a, RETURN_APP_SIZE(200));
	memcpy(&answer.data[RETURN_APP_SIZE(200)], (const uint8_t[]){END_OK(9)}, 2);

	run_on_stack(start_continuous_wave);
	k_sleep(K_MSEC(100));
	send_command(PAYLOAD(REQUEST_TAG(9), READ_APP(200)));
	expect_nothing();
	k_sleep(K_SECONDS(1));
	expect_answer(&answer);

	/* The wave goes on for the time that was asked for */
	k_sleep(K_MSEC(WAVE_SECONDS * MSEC_PER_SEC - 1200));
	zassert_equal(wave_end_count, 0U);
	k_sleep(K_MSEC(200));
	zassert_equal(wave_end_count, 1U);
}

ZTEST_SUITE(sub_iot_serial_alp, NULL, alp_setup, alp_before, alp_after, NULL);
