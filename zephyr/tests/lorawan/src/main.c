/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ALP over the LoRaWAN interface of Sub-IoT, on the emulated Zephyr LoRaWAN
 * stack: joins succeed, uplinks are reported to the test and the test
 * injects downlinks.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/lorawan/emul.h>
#include <zephyr/ztest.h>
#include <zephyr/ztest_error_hook.h>

#include "alp.h"
#include "alp_layer.h"
#include "bootstrap.h"
#include "d7ap_fs.h"
#include "errors.h"
#include "lorawan_stack.h"
#include "scheduler.h"

#define UPLINK_PORT   2U
#define DOWNLINK_PORT 7U
#define DATA_FILE_ID  0x40U
#define TIMEOUT       K_SECONDS(5)

/* Control bits of the ALP operation byte */
#define ALP_CTRL_RESP BIT(6) /* Read file data: response requested */
#define ALP_CTRL_EOP  BIT(7) /* Tag request: respond when completed */
#define ALP_OP_MASK   0x3FU

#define DOWNLINK_TAG 0x5AU

/* Files of the action protocol test: a write of the watched file sends it */
#define ACTION_FILE_ID    0x42U
#define INTERFACE_FILE_ID 0x43U
#define WATCHED_FILE_ID   0x44U

/* Not the ID of an ALP interface */
#define UNKNOWN_ITF_ID 0x05U

/* Interface of this test, with an interface file: its ID and two bytes of configuration */
#define FAKE_ITF_ID            0x04U
#define FAKE_INTERFACE_FILE_ID 0x45U
#define FAKE_CONFIG_FILE_SIZE  3U

struct cmd_completion {
	uint8_t tag_id;
	bool success;
};

struct uplink_msg {
	uint8_t port;
	uint8_t len;
	uint8_t data[64];
};

struct stack_call {
	int (*fn)(void *arg);
	void *arg;
	int result;
};

K_MSGQ_DEFINE(completions, sizeof(struct cmd_completion), 8, 4);
K_MSGQ_DEFINE(uplinks, sizeof(struct uplink_msg), 4, 4);
static K_SEM_DEFINE(stack_ready, 0, 1);
static K_SEM_DEFINE(call_done, 0, 1);

static alp_init_args_t alp_init_args;
static alp_interface_status_t last_itf_status;

static void command_completed(uint8_t tag_id, bool success)
{
	struct cmd_completion completion = {
		.tag_id = tag_id,
		.success = success,
	};

	(void)k_msgq_put(&completions, &completion, K_NO_WAIT);
}

static void command_result(alp_command_t *command, alp_interface_status_t *origin_itf_status)
{
	ARG_UNUSED(command);

	if (origin_itf_status != NULL) {
		last_itf_status = *origin_itf_status;
	}
}

static const uint8_t read_uid_command[] = {
	ALP_OP_REQUEST_TAG | ALP_CTRL_EOP,
	DOWNLINK_TAG,
	ALP_OP_READ_FILE_DATA | ALP_CTRL_RESP,
	D7A_FILE_UID_FILE_ID,
	0,
	D7A_FILE_UID_SIZE,
};

/* Answer the next uplink with a downlink, in its receive window */
static bool downlink_on_uplink;

/* Keep the next uplink in progress until uplink_release is given */
static bool hold_uplink;
static K_SEM_DEFINE(uplink_release, 0, 1);

/* Called by the emulated LoRaWAN stack, on the work queue of the interface */
static void uplink_sent(uint8_t port, uint8_t len, const uint8_t *data)
{
	struct uplink_msg uplink = {
		.port = port,
		.len = MIN(len, sizeof(uplink.data)),
	};

	memcpy(uplink.data, data, uplink.len);
	(void)k_msgq_put(&uplinks, &uplink, K_NO_WAIT);

	if (hold_uplink) {
		hold_uplink = false;
		(void)k_sem_take(&uplink_release, K_FOREVER);
	}

	if (downlink_on_uplink) {
		downlink_on_uplink = false;
		lorawan_emul_send_downlink(DOWNLINK_PORT, false, -80, 10, sizeof(read_uid_command),
					   read_uid_command);
	}
}

/* Result of the next uplinks */
static int uplink_result;

int __real_lorawan_send(uint8_t port, uint8_t *data, uint8_t len, enum lorawan_message_type type);
int __wrap_lorawan_send(uint8_t port, uint8_t *data, uint8_t len, enum lorawan_message_type type);

int __wrap_lorawan_send(uint8_t port, uint8_t *data, uint8_t len, enum lorawan_message_type type)
{
	int err = __real_lorawan_send(port, data, len, type);

	return (uplink_result != 0) ? uplink_result : err;
}

static void stack_call_task(void *arg)
{
	struct stack_call *call = arg;

	call->result = call->fn(call->arg);
	k_sem_give(&call_done);
}

/*
 * Run a function on the Sub-IoT thread, which owns the stack. A failed assertion ends the thread
 * it is on: the function returns its result instead.
 */
static void run_on_stack(int (*fn)(void *arg), void *arg)
{
	static struct stack_call call;
	int err;

	call.fn = fn;
	call.arg = arg;
	k_sem_reset(&call_done);
	zassert_equal(sched_post_task_prio(&stack_call_task, MAX_PRIORITY, &call), SUCCESS);

	err = k_sem_take(&call_done, TIMEOUT);
	if (err != 0) {
		(void)sched_cancel_task(&stack_call_task);
	}
	zassert_ok(err, "Stack call timed out");
	zassert_ok(call.result, "Stack call failed (%d)", call.result);
}

void bootstrap(void *arg)
{
	ARG_UNUSED(arg);

	d7ap_fs_init();

	alp_init_args.alp_command_completed_cb = command_completed;
	alp_init_args.alp_command_result_cb = command_result;
	alp_layer_init(&alp_init_args, false);

	(void)sched_register_task(&stack_call_task);
	k_sem_give(&stack_ready);
}

static const uint8_t payload[] = {0xDE, 0xAD, 0xBE, 0xEF};

/* Request an acknowledgement for the uplinks */
static bool confirmed;

/* Forward a return file data action to the LoRaWAN interface, the tag is stored in arg */
static int forward_file_data(void *arg)
{
	alp_interface_config_lorawan_otaa_t config = {
		.itf_id = ALP_ITF_ID_LORAWAN_OTAA,
		.lorawan_session_config_otaa.request_ack = confirmed,
		.lorawan_session_config_otaa.adr_enabled = false,
		.lorawan_session_config_otaa.application_port = UPLINK_PORT,
		.lorawan_session_config_otaa.data_rate = 0,
	};
	alp_command_t *command = alp_layer_command_alloc(true, true);
	uint8_t *tag_id = arg;

	if (command == NULL) {
		return -ENOMEM;
	}

	if (!alp_append_forward_action(command, (alp_interface_config_t *)&config,
				       sizeof(config.lorawan_session_config_otaa)) ||
	    !alp_append_return_file_data_action(command, DATA_FILE_ID, 0, sizeof(payload),
						(uint8_t *)payload)) {
		alp_layer_command_free(command);
		return -ENOSPC;
	}

	*tag_id = command->tag_id;
	(void)alp_layer_process(command);

	return 0;
}

static struct cmd_completion wait_completion(void)
{
	struct cmd_completion completion;

	zassert_ok(k_msgq_get(&completions, &completion, TIMEOUT), "Command not completed");

	return completion;
}

static void check_no_uplink(void)
{
	struct uplink_msg uplink;

	zassert_not_equal(k_msgq_get(&uplinks, &uplink, K_MSEC(100)), 0, "Unexpected uplink");
}

/* The first command forwarded to the interface joins the network but is not sent */
static void join_network(void)
{
	struct cmd_completion completion;
	uint8_t tag_id;
	lorawan_session_result_t *result = (lorawan_session_result_t *)last_itf_status.itf_status;

	run_on_stack(forward_file_data, &tag_id);

	completion = wait_completion();
	zassert_equal(completion.tag_id, tag_id);
	zassert_false(completion.success, "Command reported as sent while joining");
	zassert_equal(last_itf_status.itf_id, ALP_ITF_ID_LORAWAN_OTAA);
	zassert_equal(result->error_state, LORAWAN_STACK_JOINED);
	zassert_equal(result->attempts, 0U);
	check_no_uplink();
}

static void send_and_check_uplink(void)
{
	lorawan_session_result_t *result = (lorawan_session_result_t *)last_itf_status.itf_status;
	struct cmd_completion completion;
	struct uplink_msg uplink;
	uint8_t tag_id;

	run_on_stack(forward_file_data, &tag_id);

	zassert_ok(k_msgq_get(&uplinks, &uplink, TIMEOUT), "No uplink");
	zassert_equal(uplink.port, UPLINK_PORT);
	/* Return file data action: operation, file ID, offset, length and data */
	zassert_equal(uplink.len, 4U + sizeof(payload));
	zassert_equal(uplink.data[0], ALP_OP_RETURN_FILE_DATA);
	zassert_equal(uplink.data[1], DATA_FILE_ID);
	zassert_equal(uplink.data[2], 0U);
	zassert_equal(uplink.data[3], sizeof(payload));
	zassert_mem_equal(&uplink.data[4], payload, sizeof(payload));

	completion = wait_completion();
	zassert_equal(completion.tag_id, tag_id);
	zassert_true(completion.success, "Uplink not reported as sent");
	zassert_equal(result->error_state, LORAWAN_STACK_ERROR_OK);
	/* As the LoRaWAN stack of Sub-IoT, only count the transmissions of confirmed uplinks */
	zassert_equal(result->attempts, 0U);
}

ZTEST(sub_iot_lorawan, test_uplink)
{
	send_and_check_uplink();
	send_and_check_uplink();
}

static int forward_twice(void *arg)
{
	uint8_t *tag_ids = arg;
	int err = forward_file_data(&tag_ids[0]);

	return (err != 0) ? err : forward_file_data(&tag_ids[1]);
}

/* A command forwarded during an uplink is refused, and the uplink is still reported */
ZTEST(sub_iot_lorawan, test_command_during_uplink)
{
	struct cmd_completion completion;
	uint8_t tag_ids[2];

	run_on_stack(forward_twice, tag_ids);

	completion = wait_completion();
	zassert_equal(completion.tag_id, tag_ids[1]);
	zassert_false(completion.success, "Command reported as sent during an uplink");

	completion = wait_completion();
	zassert_equal(completion.tag_id, tag_ids[0]);
	zassert_true(completion.success, "Uplink not reported as sent");
}

/* A downlink forwarding to an interface which is not built in is ignored */
ZTEST(sub_iot_lorawan, test_unknown_interface)
{
	static const uint8_t forward_command[] = {
		ALP_OP_FORWARD,
		UNKNOWN_ITF_ID,
		ALP_OP_READ_FILE_DATA,
		D7A_FILE_UID_FILE_ID,
		0,
		D7A_FILE_UID_SIZE,
	};

	lorawan_emul_send_downlink(DOWNLINK_PORT, false, -80, 10, sizeof(forward_command),
				   forward_command);
	k_sleep(K_MSEC(100));
	send_and_check_uplink();
}

static int create_action_files(void *arg)
{
	static const uint8_t action[] = {ALP_OP_READ_FILE_DATA | ALP_CTRL_RESP, WATCHED_FILE_ID, 0,
					 sizeof(payload)};
	static const uint8_t interface[] = {ALP_ITF_ID_LORAWAN_OTAA, 0, UPLINK_PORT, 0};
	d7ap_fs_file_header_t header = {
		.file_permissions = {
			.user_read = true,
			.user_write = true,
		},
		.file_properties.storage_class = FS_STORAGE_PERMANENT,
	};
	int err;

	ARG_UNUSED(arg);

	header.length = sizeof(action);
	header.allocated_length = sizeof(action);
	err = d7ap_fs_init_file(ACTION_FILE_ID, &header, action);
	if (err != 0) {
		return err;
	}

	header.length = sizeof(interface);
	header.allocated_length = sizeof(interface);
	err = d7ap_fs_init_file(INTERFACE_FILE_ID, &header, interface);
	if (err != 0) {
		return err;
	}

	header.length = sizeof(payload);
	header.allocated_length = sizeof(payload);
	header.file_properties.action_protocol_enabled = true;
	header.file_properties.action_condition = D7A_ACT_COND_WRITE;
	header.action_file_id = ACTION_FILE_ID;
	header.interface_file_id = INTERFACE_FILE_ID;

	return d7ap_fs_init_file(WATCHED_FILE_ID, &header, NULL);
}

static int write_watched_file(void *arg)
{
	ARG_UNUSED(arg);

	return d7ap_fs_write_file(WATCHED_FILE_ID, 0, payload, sizeof(payload), ROOT_AUTH);
}

/* D7A action protocol: writing a file sends it to the interface of its interface file */
ZTEST(sub_iot_lorawan, test_action_protocol)
{
	struct uplink_msg uplink;

	run_on_stack(create_action_files, NULL);
	run_on_stack(write_watched_file, NULL);

	zassert_ok(k_msgq_get(&uplinks, &uplink, TIMEOUT), "No uplink");
	zassert_equal(uplink.port, UPLINK_PORT);
	zassert_equal(uplink.len, 4U + sizeof(payload));
	zassert_equal(uplink.data[0], ALP_OP_RETURN_FILE_DATA);
	zassert_equal(uplink.data[1], WATCHED_FILE_ID);
	zassert_equal(uplink.data[3], sizeof(payload));
	zassert_mem_equal(&uplink.data[4], payload, sizeof(payload));

	/* Let the stack process the end of the transmission */
	k_sleep(K_MSEC(100));
}

static int read_uid(void *arg)
{
	uint32_t length = D7A_FILE_UID_SIZE;

	return d7ap_fs_read_file(D7A_FILE_UID_FILE_ID, 0, arg, &length, ROOT_AUTH);
}

/* Check the response to read_uid_command */
static void check_uid_response(void)
{
	uint8_t uid[D7A_FILE_UID_SIZE];
	struct uplink_msg uplink;

	run_on_stack(read_uid, uid);

	/*
	 * The response is sent on the port of the downlink: return file data
	 * action with the UID, followed by the tag response action.
	 */
	zassert_ok(k_msgq_get(&uplinks, &uplink, TIMEOUT), "No response");
	zassert_equal(uplink.port, DOWNLINK_PORT);
	zassert_equal(uplink.len, 4U + D7A_FILE_UID_SIZE + 2U);
	zassert_equal(uplink.data[0], ALP_OP_RETURN_FILE_DATA);
	zassert_equal(uplink.data[1], D7A_FILE_UID_FILE_ID);
	zassert_equal(uplink.data[2], 0U);
	zassert_equal(uplink.data[3], D7A_FILE_UID_SIZE);
	zassert_mem_equal(&uplink.data[4], uid, sizeof(uid));
	zassert_equal(uplink.data[12] & ALP_OP_MASK, ALP_OP_RESPONSE_TAG);
	zassert_equal(uplink.data[13], DOWNLINK_TAG);

	/* Let the stack process the end of the transmission */
	k_sleep(K_MSEC(100));
	check_no_uplink();
}

/*
 * A downlink is executed as an ALP command. As LoRaWAN has no request-response
 * exchange, the command requests the response with a tag request.
 */
ZTEST(sub_iot_lorawan, test_downlink_response)
{
	lorawan_emul_send_downlink(DOWNLINK_PORT, false, -80, 10, sizeof(read_uid_command),
				   read_uid_command);
	check_uid_response();
}

/*
 * In Class A, the downlink comes in a receive window of an uplink: it is answered once that
 * uplink is reported sent.
 */
ZTEST(sub_iot_lorawan, test_downlink_in_receive_window)
{
	downlink_on_uplink = true;
	send_and_check_uplink();
	check_uid_response();
}

static int write_keys(void *arg)
{
	return d7ap_fs_write_file(USER_FILE_LORAWAN_KEYS_FILE_ID, 0, arg,
				  USER_FILE_LORAWAN_KEYS_SIZE, ROOT_AUTH);
}

ZTEST(sub_iot_lorawan, test_rejoin_on_key_change)
{
	uint8_t keys[USER_FILE_LORAWAN_KEYS_SIZE];

	for (size_t i = 0; i < sizeof(keys); i++) {
		keys[i] = (uint8_t)(0xA0U + i);
	}

	run_on_stack(write_keys, keys);

	join_network();
	send_and_check_uplink();
}

static void send_failing_uplinks(unsigned int count)
{
	lorawan_session_result_t *result = (lorawan_session_result_t *)last_itf_status.itf_status;
	struct uplink_msg uplink;
	uint8_t tag_id;

	uplink_result = -ETIMEDOUT;
	for (unsigned int i = 0; i < count; i++) {
		run_on_stack(forward_file_data, &tag_id);
		zassert_ok(k_msgq_get(&uplinks, &uplink, TIMEOUT), "No uplink %u", i);
		zassert_false(wait_completion().success);
		zassert_equal(result->error_state, LORAWAN_STACK_ERROR_NACK);
	}
	uplink_result = 0;
}

/* A network server which lost the session acknowledges nothing until the device joins again */
ZTEST(sub_iot_lorawan, test_rejoin_without_acknowledgements)
{
	struct uplink_msg uplink;
	uint8_t tag_id;

	/* Uplinks without acknowledgement tell nothing */
	send_failing_uplinks(CONFIG_SUB_IOT_LORAWAN_REJOIN_UPLINKS + 1U);
	send_and_check_uplink();

	/* An acknowledged uplink starts the count again */
	confirmed = true;
	send_failing_uplinks(CONFIG_SUB_IOT_LORAWAN_REJOIN_UPLINKS - 1U);
	run_on_stack(forward_file_data, &tag_id);
	zassert_ok(k_msgq_get(&uplinks, &uplink, TIMEOUT), "No uplink");
	zassert_true(wait_completion().success);

	send_failing_uplinks(CONFIG_SUB_IOT_LORAWAN_REJOIN_UPLINKS);
	join_network();
	confirmed = false;
	send_and_check_uplink();
}

static int control_interface(void *arg)
{
	return d7ap_fs_write_file(USER_FILE_ALP_CTRL_FILE_ID, 0, arg, USER_FILE_ALP_CTRL_SIZE,
				  ROOT_AUTH);
}

/*
 * The LoRaWAN stack cannot be stopped. A command forwarded after the interface was restarted
 * during an uplink joins once the uplink ends, and its result is not taken for the one of the
 * uplink.
 */
ZTEST(sub_iot_lorawan, test_restart_during_uplink)
{
	uint8_t stop[USER_FILE_ALP_CTRL_SIZE] = {ITF_STOP, ALP_ITF_ID_LORAWAN_OTAA};
	uint8_t start[USER_FILE_ALP_CTRL_SIZE] = {ITF_START, ALP_ITF_ID_LORAWAN_OTAA};
	lorawan_session_result_t *result = (lorawan_session_result_t *)last_itf_status.itf_status;
	struct cmd_completion completion;
	struct uplink_msg uplink;
	uint8_t tag_ids[2];

	hold_uplink = true;
	run_on_stack(forward_file_data, &tag_ids[0]);
	zassert_ok(k_msgq_get(&uplinks, &uplink, TIMEOUT), "No uplink");

	run_on_stack(control_interface, stop);
	completion = wait_completion();
	zassert_equal(completion.tag_id, tag_ids[0]);
	zassert_false(completion.success, "Command of a stopped interface reported as sent");

	run_on_stack(control_interface, start);
	run_on_stack(forward_file_data, &tag_ids[1]);
	zassert_not_equal(k_msgq_get(&completions, &completion, K_MSEC(100)), 0,
			  "Command completed during the previous uplink");

	k_sem_give(&uplink_release);
	completion = wait_completion();
	zassert_equal(completion.tag_id, tag_ids[1]);
	zassert_equal(result->error_state, LORAWAN_STACK_JOINED);

	send_and_check_uplink();
}

/* An interface of which the start fails until told otherwise */
static int fake_init_result;
static int fake_init_count;
static int fake_send_count;
static bool fake_running;
static uint8_t fake_config[2];

static error_t fake_init(void)
{
	fake_init_count++;
	fake_running = (fake_init_result == 0);

	return fake_init_result;
}

static void fake_deinit(void)
{
	fake_running = false;
}

static error_t fake_send(uint8_t *data, uint8_t len, uint8_t expected_response_len,
			 uint16_t *trans_id, alp_interface_config_t *config)
{
	ARG_UNUSED(data);
	ARG_UNUSED(len);
	ARG_UNUSED(expected_response_len);

	/* Nothing to wait for: the command completes when it is sent */
	*trans_id = 0;
	fake_send_count++;
	if (config != NULL) {
		memcpy(fake_config, config->itf_config, sizeof(fake_config));
	}

	return 0;
}

static alp_interface_t fake_interface = {
	.itf_id = FAKE_ITF_ID,
	.itf_cfg_len = sizeof(fake_config),
	.init = fake_init,
	.deinit = fake_deinit,
	.send_command = fake_send,
	.unique = true,
};

static int register_fake_interface(void *arg)
{
	ARG_UNUSED(arg);
	alp_layer_register_interface(&fake_interface);

	return 0;
}

/* Process an ALP command of the application */
struct raw_command {
	const uint8_t *data;
	uint8_t len;
	bool with_tag;
	uint8_t tag_id;
};

static int process_raw_command(void *arg)
{
	struct raw_command *raw = arg;
	alp_command_t *command = alp_layer_command_alloc(raw->with_tag, true);

	if (command == NULL) {
		return -ENOMEM;
	}

	raw->tag_id = command->tag_id;
	if (fifo_put(&command->alp_command_fifo, (uint8_t *)raw->data, raw->len) != SUCCESS) {
		alp_layer_command_free(command);
		return -ENOSPC;
	}

	(void)alp_layer_process(command);

	return 0;
}

static void check_command_fails(const uint8_t *data, uint8_t len)
{
	struct raw_command raw = {.data = data, .len = len, .with_tag = true};
	struct cmd_completion completion;

	run_on_stack(process_raw_command, &raw);
	completion = wait_completion();
	zassert_equal(completion.tag_id, raw.tag_id);
	zassert_false(completion.success);
}

/* The application is told about a command which fails before it is forwarded, it may wait for it */
ZTEST(sub_iot_lorawan, test_invalid_command_completes)
{
	/* More data announced than present */
	static const uint8_t truncated[] = {ALP_OP_WRITE_FILE_DATA, DATA_FILE_ID, 0, 10, 1};
	/* Forward to the configuration in a file which does not exist */
	static const uint8_t no_file[] = {ALP_OP_INDIRECT_FORWARD, 0xEEU, ALP_OP_READ_FILE_DATA,
					  D7A_FILE_UID_FILE_ID, 0, 1};

	check_command_fails(truncated, sizeof(truncated));
	check_command_fails(no_file, sizeof(no_file));
	send_and_check_uplink();
}

static int write_control_action(void *arg)
{
	return d7ap_fs_write_file(USER_FILE_ALP_CTRL_FILE_ID, 0, arg, 1, ROOT_AUTH);
}

static int read_control_file(void *arg)
{
	uint32_t length = USER_FILE_ALP_CTRL_SIZE;

	return d7ap_fs_read_file(USER_FILE_ALP_CTRL_FILE_ID, 0, arg, &length, ROOT_AUTH);
}

/* A failed start is not final: the next command starts the interface */
ZTEST(sub_iot_lorawan, test_interface_start_failure)
{
	static const uint8_t forward[] = {ALP_OP_FORWARD, FAKE_ITF_ID, 1, 2, ALP_OP_READ_FILE_DATA,
					  D7A_FILE_UID_FILE_ID, 0, 1};
	struct raw_command raw = {.data = forward, .len = sizeof(forward)};
	uint8_t start[USER_FILE_ALP_CTRL_SIZE] = {ITF_START, FAKE_ITF_ID};
	uint8_t control[USER_FILE_ALP_CTRL_SIZE];
	struct cmd_completion completion;

	fake_init_result = -EIO;
	fake_init_count = 0;
	fake_send_count = 0;

	/* Selected by the control file, as at boot */
	run_on_stack(control_interface, start);
	zassert_equal(fake_init_count, 1);

	/* Nothing is sent over an interface which did not start */
	check_command_fails(forward, sizeof(forward));
	zassert_equal(fake_init_count, 2);
	zassert_equal(fake_send_count, 0);

	fake_init_result = 0;
	run_on_stack(process_raw_command, &raw);
	completion = wait_completion();
	zassert_true(completion.success);
	zassert_equal(fake_init_count, 3);
	zassert_equal(fake_send_count, 1);
	zassert_true(fake_running);
	run_on_stack(read_control_file, control);
	zassert_mem_equal(control, start, sizeof(control));

	join_network();
	zassert_false(fake_running);
	send_and_check_uplink();
}

static int restart_interface(void *arg)
{
	ARG_UNUSED(arg);
	alp_layer_restart_interface();

	return 0;
}

/* A restart does not write the control file, and leaves an interface alone which was stopped */
ZTEST(sub_iot_lorawan, test_interface_restart)
{
	uint8_t start[USER_FILE_ALP_CTRL_SIZE] = {ITF_START, FAKE_ITF_ID};
	uint8_t stop = ITF_STOP;
	uint8_t control[USER_FILE_ALP_CTRL_SIZE];

	fake_init_result = 0;
	fake_init_count = 0;
	run_on_stack(control_interface, start);
	run_on_stack(restart_interface, NULL);
	zassert_equal(fake_init_count, 2);
	zassert_true(fake_running);

	run_on_stack(write_control_action, &stop);
	zassert_false(fake_running);
	run_on_stack(restart_interface, NULL);
	zassert_false(fake_running);
	zassert_equal(fake_init_count, 2);
	run_on_stack(read_control_file, control);
	zassert_equal(control[0], ITF_STOP);

	/* An interface which does not exist does not stop the one which runs */
	run_on_stack(control_interface, start);
	start[1] = UNKNOWN_ITF_ID;
	run_on_stack(control_interface, start);
	zassert_true(fake_running);

	join_network();
}

static int create_fake_interface_file(void *arg)
{
	d7ap_fs_file_header_t header = {
		.file_permissions = {.user_read = true, .user_write = true},
		.file_properties.storage_class = FS_STORAGE_PERMANENT,
		.length = FAKE_CONFIG_FILE_SIZE,
		.allocated_length = FAKE_CONFIG_FILE_SIZE,
	};

	return d7ap_fs_init_file(FAKE_INTERFACE_FILE_ID, &header, arg);
}

static int write_fake_interface_file(void *arg)
{
	return d7ap_fs_write_file(FAKE_INTERFACE_FILE_ID, 0, arg, FAKE_CONFIG_FILE_SIZE, ROOT_AUTH);
}

/* A change of an interface file is used by the next indirect forward, also of its interface */
ZTEST(sub_iot_lorawan, test_interface_file_change)
{
	static const uint8_t forward[] = {ALP_OP_INDIRECT_FORWARD, FAKE_INTERFACE_FILE_ID,
					  ALP_OP_READ_FILE_DATA, D7A_FILE_UID_FILE_ID, 0, 1};
	struct raw_command raw = {.data = forward, .len = sizeof(forward)};
	uint8_t config[FAKE_CONFIG_FILE_SIZE] = {UNKNOWN_ITF_ID, 1, 2};

	fake_init_result = 0;
	fake_send_count = 0;
	run_on_stack(create_fake_interface_file, config);
	check_command_fails(forward, sizeof(forward));

	config[0] = FAKE_ITF_ID;
	run_on_stack(write_fake_interface_file, config);
	run_on_stack(process_raw_command, &raw);
	zassert_true(wait_completion().success);
	zassert_equal(fake_send_count, 1);
	zassert_mem_equal(fake_config, &config[1], sizeof(fake_config));

	config[1] = 3;
	run_on_stack(write_fake_interface_file, config);
	run_on_stack(process_raw_command, &raw);
	zassert_true(wait_completion().success);
	zassert_mem_equal(fake_config, &config[1], sizeof(fake_config));

	join_network();
}

static void *lorawan_setup(void)
{
	zassert_ok(k_sem_take(&stack_ready, K_SECONDS(10)), "Stack not started");
	lorawan_emul_register_uplink_callback(uplink_sent);
	run_on_stack(register_fake_interface, NULL);

	join_network();

	return NULL;
}

static void lorawan_before(void *fixture)
{
	ARG_UNUSED(fixture);

	k_msgq_purge(&completions);
	k_msgq_purge(&uplinks);
}

ZTEST_SUITE(sub_iot_lorawan, NULL, lorawan_setup, lorawan_before, NULL, NULL);

/* ztest only accepts a fault of the thread that announced it */
static int expect_fault(void *arg)
{
	*(k_tid_t *)arg = k_current_get();
	ztest_set_fault_valid(true);

	return 0;
}

/* Last suite: an uplink that never ends blocks all others, so the device restarts */
ZTEST(sub_iot_stuck, test_restart_during_endless_uplink)
{
	struct uplink_msg uplink;
	k_tid_t stack_thread;
	uint8_t tag_id;

	k_msgq_purge(&uplinks);
	hold_uplink = true;
	run_on_stack(forward_file_data, &tag_id);
	zassert_ok(k_msgq_get(&uplinks, &uplink, TIMEOUT), "No uplink");

	k_sleep(K_MINUTES(CONFIG_SUB_IOT_LORAWAN_REQUEST_TIMEOUT - 1));
	run_on_stack(expect_fault, &stack_thread);
	k_sleep(K_SECONDS(62));
	/* The assertion has stopped the stack, which is a restart in a device */
	zassert_equal(k_thread_join(stack_thread, K_NO_WAIT), 0, "Still running");
}

ZTEST_SUITE(sub_iot_stuck, NULL, NULL, NULL, NULL, NULL);
