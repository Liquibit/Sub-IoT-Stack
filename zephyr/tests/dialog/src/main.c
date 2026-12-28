/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The DASH7 stack on the emulated SX1276, with the test as the peer device: it puts raw frames
 * on air and checks the frames the stack sends. After each dialog, with valid or invalid frames,
 * the device must answer a read of its UID file. A failed assertion of the stack ends the program.
 */

#include <string.h>

#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/lora/sx127x_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>
#include <zephyr/ztest_error_hook.h>

#include "alp_layer.h"
#include "bootstrap.h"
#include "crc.h"
#include "d7ap.h"
#include "d7ap_fs.h"
#include "errors.h"
#include "pn9.h"
#include "scheduler.h"

/* Low rate channel 32 of the 868 MHz band, PN9 coding */
#define CHANNEL_HEADER 0x30U
#define CHANNEL_INDEX  32U
#define FREQ_HZ        863812500U
#define BITRATE        9600U

#define CRC_LEN   2U
#define FRAME_MAX 256U

/* Access profile 0, subprofile 0: the device scans all the time */
#define ACCESS_CLASS 0x01U
/* Access profile 1 of the default files: a background scan every 768 ticks */
#define SCAN_ACCESS_CLASS 0x11U
#define EIRP_DBM     10

/* Control fields of the data link layer, the network layer and the transport layer */
#define DLL_CTRL(id_type) (((id_type) << 6) | (EIRP_DBM + 32))
#define NWL_ORIGIN_VOID   BIT(7)
#define NWL_HOP           BIT(6)
#define NWL_ORIGIN_UID    (ID_TYPE_UID << 4)
#define TRP_START         BIT(7)
#define TRP_TL            BIT(5)
#define TRP_ACK           BIT(3)

/* Compressed times, in ticks of 1/1024 s */
#define TC_2S    0x7FU
#define TL_8S    0x9FU
#define TL_120MS 0x3FU

/* Longer than a response period, shorter than a listen period */
#define FRAME_INTERVAL K_MSEC(2100)
/* The ALP layer gives up on a command forwarded over an interface without transactions */
#define TAG_TIMEOUT    K_SECONDS(91)
/* The ALP layer restarts the device when no command was freed for this time */
#define STUCK_TIMEOUT  K_SECONDS(181)
/* Longer than any dialog */
#define DIALOG_TIMEOUT K_SECONDS(10)

#define PEER_UID   0xAB, 0xAB, 0xAB, 0xAB, 0xAB, 0xAB, 0xAB, 0xAB
/* From the device ID in prj.conf */
#define DEVICE_UID 0x00, 0x00, 0x00, 0x00, 0x12, 0x34, 0x56, 0x78

/* Position of the dialog and transaction IDs in a frame to any device, with the length byte */
#define DIALOG_OFFSET 14U

/* Frame without its length byte and CRC */
struct frame_body {
	const uint8_t *data;
	size_t len;
};

#define FRAME(...) {(const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__})}

/* Request to any device and response, from the transport layer header on */
#define REQUEST_NWL(nwl_ctrl, ...)                                                                 \
	FRAME(ACCESS_CLASS, DLL_CTRL(ID_TYPE_NOID), NWL_ORIGIN_UID | (nwl_ctrl), ACCESS_CLASS,     \
	      PEER_UID, __VA_ARGS__)
#define REQUEST(...) REQUEST_NWL(0U, __VA_ARGS__)

/* Request with response which starts a dialog, with its ALP command */
#define COMMAND(...) REQUEST(TRP_START | TRP_ACK, 5, 0, TC_2S, __VA_ARGS__)
#define RESPONSE(...)                                                                              \
	FRAME(ACCESS_CLASS, DLL_CTRL(ID_TYPE_NOID), NWL_ORIGIN_UID, ACCESS_CLASS, DEVICE_UID,      \
	      __VA_ARGS__)

#define FILE_DATA_ID 0x40U
#define FORWARD_D7AP(resp_mode)                                                                    \
	ALP_OP_FORWARD, ALP_ITF_ID_D7ASP, resp_mode, 0, ID_TYPE_NOID << 4, ACCESS_CLASS
#define FORWARD_SILENT ALP_OP_FORWARD, SILENT_ITF_ID
#define REQUEST_TAG(tag) (ALP_OP_REQUEST_TAG | BIT(7)), tag
#define READ_UID     ALP_OP_READ_FILE_DATA, D7A_FILE_UID_FILE_ID, 0, D7A_FILE_UID_SIZE
#define RETURN_UID   ALP_OP_RETURN_FILE_DATA, D7A_FILE_UID_FILE_ID, 0, D7A_FILE_UID_SIZE, DEVICE_UID
#define RETURN_DATA  ALP_OP_RETURN_FILE_DATA, FILE_DATA_ID, 0, 1, 7
#define READ_PROFILE(index, len) ALP_OP_READ_FILE_DATA, D7A_FILE_ACCESS_PROFILE_ID + (index), 0, len

/* Create a file, its length is given as 4 bytes, most significant byte first */
#define CREATE_FILE(id, ...) ALP_OP_CREATE_FILE, id, 0x3F, 0x03, 0xFF, 0xFF, 0, 0, 0, 4, __VA_ARGS__
#define READ_BYTE(id)        ALP_OP_READ_FILE_DATA, id, 0, 1

/* Interface status action */
#define ALP_INTERFACE_STATUS (ALP_OP_STATUS | BIT(6))
/* Interface of the test, without transactions: it takes the commands and never answers */
#define SILENT_ITF_ID        ALP_ITF_ID_BLE
/* Not the ID of an ALP interface */
#define UNKNOWN_ITF_ID       0x42

/* Payload of 245 bytes, more than a packet holds */
static const uint8_t long_frame[252] = {
	ACCESS_CLASS, DLL_CTRL(ID_TYPE_NOID), NWL_ORIGIN_VOID, TRP_START | TRP_ACK, 5, 0, TC_2S,
};

/* Frames sent to the device, each with the response, if any */
struct dialog_case {
	const char *name;
	struct frame_exchange {
		struct frame_body request;
		struct frame_body response;
	} exchanges[2];
};

static const struct dialog_case dialogs[] = {
	{"listen_period_same_dialog",
	 {{REQUEST(TRP_START | TRP_TL, 5, 0, TL_8S, RETURN_DATA)},
	  {REQUEST(TRP_ACK, 5, 1, TC_2S, READ_UID), RESPONSE(TRP_ACK, 5, 1, RETURN_UID)}}},
	{"listen_period_other_dialog",
	 {{REQUEST(TRP_START | TRP_TL, 5, 0, TL_8S, RETURN_DATA)},
	  {REQUEST(TRP_START | TRP_ACK, 6, 0, TC_2S, READ_UID)}}},
	{"second_request",
	 {{REQUEST(TRP_START | TRP_TL | TRP_ACK, 5, 0, TL_8S, TC_2S, READ_UID),
	   RESPONSE(TRP_TL | TRP_ACK, 5, 0, TL_8S, RETURN_UID)},
	  {REQUEST(TRP_ACK, 5, 1, TC_2S, READ_UID), RESPONSE(TRP_ACK, 5, 1, RETURN_UID)}}},
	{"aes_ctr_too_short",
	 {{FRAME(ACCESS_CLASS, DLL_CTRL(ID_TYPE_NOID), NWL_ORIGIN_VOID | AES_CTR)}}},
	{"aes_cbc_mac_too_short",
	 {{FRAME(ACCESS_CLASS, DLL_CTRL(ID_TYPE_NOID), NWL_ORIGIN_VOID | AES_CBC_MAC_128, 0)}}},
	{"payload_too_long", {{{long_frame, sizeof(long_frame)}}}},
	{"hop", {{REQUEST_NWL(NWL_HOP, TRP_START | TRP_ACK, 5, 0, TC_2S, READ_UID)}}},
	{"undefined_security",
	 {{REQUEST_NWL(AES_CCM_32 + 1, TRP_START | TRP_ACK, 5, 0, TC_2S, READ_UID)}}},
	{"interface_status",
	 {{COMMAND(ALP_INTERFACE_STATUS, UNKNOWN_ITF_ID, 0, READ_UID),
	   RESPONSE(TRP_ACK, 5, 0, RETURN_UID)}}},
	/* Refused before it is processed: the acknowledgment has no payload */
	{"invalid_command",
	 {{COMMAND(ALP_OP_FORWARD, UNKNOWN_ITF_ID, READ_UID), RESPONSE(TRP_ACK, 5, 0)}}},
	{"forward_preferred_unicast",
	 {{REQUEST(TRP_START, 5, 0, ALP_OP_FORWARD, ALP_ITF_ID_D7ASP, SESSION_RESP_MODE_PREFERRED,
		   0, ID_TYPE_UID << 4, ACCESS_CLASS, PEER_UID, RETURN_DATA)}}},
	{"forward_undefined_security",
	 {{REQUEST(TRP_START, 5, 0, ALP_OP_FORWARD, ALP_ITF_ID_D7ASP, SESSION_RESP_MODE_NO, 0,
		   (ID_TYPE_NOID << 4) | (AES_CCM_32 + 1), ACCESS_CLASS, RETURN_DATA)}}},
	/* 4 x 62 bytes: more than the payload of a packet */
	{"response_payload_too_long",
	 {{COMMAND(READ_PROFILE(0, 58), READ_PROFILE(1, 58), READ_PROFILE(2, 58),
		   READ_PROFILE(3, 58))}}},
	/* 239 bytes: fits in a packet, but not in a frame with its headers */
	{"response_frame_too_long",
	 {{COMMAND(READ_PROFILE(0, 56), READ_PROFILE(1, 56), READ_PROFILE(2, 56),
		   READ_PROFILE(3, 55))}}},
	/*
	 * A file is not created when its length overflows the size of the storage, or the size of
	 * its header and data: then the same file can still be created
	 */
	{"create_file_length_overflow",
	 {{REQUEST(TRP_START, 5, 0, CREATE_FILE(0x42, 0xFF, 0xFF, 0xFC, 0x00))},
	  {COMMAND(CREATE_FILE(0x42, 0, 0, 0, 4), READ_BYTE(0x42)),
	   RESPONSE(TRP_ACK, 5, 0, ALP_OP_RETURN_FILE_DATA, 0x42, 0, 1, 0)}}},
	{"create_file_header_overflow",
	 {{REQUEST(TRP_START, 5, 0, CREATE_FILE(0x43, 0xFF, 0xFF, 0xFF, 0xF8))},
	  {COMMAND(CREATE_FILE(0x43, 0, 0, 0, 4), READ_BYTE(0x43)),
	   RESPONSE(TRP_ACK, 5, 0, ALP_OP_RETURN_FILE_DATA, 0x43, 0, 1, 0)}}},
};

/* Frame with its length byte and CRC, not whitened */
struct air_frame {
	size_t len;
	uint8_t data[FRAME_MAX];
};

K_MSGQ_DEFINE(sent_frames, sizeof(struct air_frame), 4, 8);
K_MSGQ_DEFINE(completions, sizeof(bool), 8, 1);
static K_SEM_DEFINE(stack_ready, 0, 1);
static k_tid_t stack_thread;

static const struct emul *const radio_emul = EMUL_DT_GET(DT_ALIAS(lora0));
/* Preamble and sync word */
static const uint8_t air_header[] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x0B, 0x67};

static void command_completed(uint8_t tag_id, bool success)
{
	ARG_UNUSED(tag_id);

	(void)k_msgq_put(&completions, &success, K_NO_WAIT);
}

/* Options of the own requests, next to the response mode and the security method */
#define OWN_REQUEST_NLS(method) ((method) << 8)
#define OWN_REQUEST_UNTAGGED    BIT(16)

/*
 * Task of the Sub-IoT thread, which owns the stack: send a return file data action to any device,
 * the argument holds the response mode and the options. Without a free command, nothing is sent and the test fails.
 */
static void own_request_task(void *arg)
{
	uint32_t option = POINTER_TO_UINT(arg);
	alp_interface_config_d7ap_t config = {
		.itf_id = ALP_ITF_ID_D7ASP,
		.d7ap_session_config.qos.qos_resp_mode = option & 0xffU,
		.d7ap_session_config.addressee.ctrl.id_type = ID_TYPE_NOID,
		.d7ap_session_config.addressee.ctrl.nls_method = (option >> 8) & 0xffU,
		.d7ap_session_config.addressee.access_class = ACCESS_CLASS,
	};
	alp_command_t *command = alp_layer_command_alloc((option & OWN_REQUEST_UNTAGGED) == 0U, true);
	uint8_t data = 7;

	if (command != NULL) {
		(void)alp_append_forward_action(command, (alp_interface_config_t *)&config,
						sizeof(config.d7ap_session_config));
		(void)alp_append_return_file_data_action(command, FILE_DATA_ID, 0, 1, &data);
		(void)alp_layer_process(command);
	}
}

static void send_own_request(uint32_t option)
{
	zassert_equal(sched_post_task_prio(&own_request_task, MAX_PRIORITY,
					   UINT_TO_POINTER(option)),
		      SUCCESS);
}

/* Task of the Sub-IoT thread: set the access class the device scans with */
static void access_class_task(void *arg)
{
	(void)d7ap_fs_write_dll_conf_active_access_class((uint8_t)POINTER_TO_UINT(arg));
}

static void set_access_class(uint8_t access_class)
{
	zassert_equal(sched_post_task_prio(&access_class_task, MAX_PRIORITY,
					   UINT_TO_POINTER(access_class)),
		      SUCCESS);
}

/* Task of the Sub-IoT thread: take all ALP commands, or free them */
static void take_commands_task(void *arg)
{
	alp_layer_free_commands();
	if (arg != NULL) {
		while (alp_layer_command_alloc(false, false) != NULL) {
		}
	}
}

/* Task of the Sub-IoT thread: take the ALP commands which are free */
static void take_free_commands_task(void *arg)
{
	ARG_UNUSED(arg);

	while (alp_layer_command_alloc(false, false) != NULL) {
	}
}

static void take_commands(bool take)
{
	zassert_equal(sched_post_task_prio(&take_commands_task, MAX_PRIORITY,
					   UINT_TO_POINTER(take ? 1U : 0U)),
		      SUCCESS);
	k_msleep(10);
}

/* Task of the Sub-IoT thread: count the ALP commands the application can use */
static void count_commands_task(void *arg)
{
	alp_command_t *taken[CONFIG_SUB_IOT_ALP_MAX_ACTIVE_COMMAND_COUNT];
	int count = 0;

	while ((count < ARRAY_SIZE(taken)) &&
	       ((taken[count] = alp_layer_command_alloc(false, false)) != NULL)) {
		count++;
	}

	*(int *)arg = count;
	while (count > 0) {
		(void)alp_layer_command_free(taken[--count]);
	}
}

/* No command stays in use, one is reserved to process the others */
static void check_commands_free(void)
{
	static int count;

	count = -1;
	zassert_equal(sched_post_task_prio(&count_commands_task, MAX_PRIORITY, &count), SUCCESS);
	k_msleep(10);
	zassert_equal(count, CONFIG_SUB_IOT_ALP_MAX_ACTIVE_COMMAND_COUNT - 1,
		      "Only %d commands are free", count);
}

/* Task of the Sub-IoT thread: write the action and the interface to the control file */
static void control_itf_task(void *arg)
{
	uint32_t value = POINTER_TO_UINT(arg);
	uint8_t data[USER_FILE_ALP_CTRL_SIZE] = {value >> 8, value & 0xffU};

	(void)d7ap_fs_write_file(USER_FILE_ALP_CTRL_FILE_ID, 0, data, sizeof(data), ROOT_AUTH);
}

static void control_itf(itf_ctrl_action_t action, uint8_t itf_id)
{
	zassert_equal(sched_post_task_prio(&control_itf_task, MAX_PRIORITY,
					   UINT_TO_POINTER((action << 8) | itf_id)),
		      SUCCESS);
	k_msleep(10);
}

/* Task of the Sub-IoT thread: read the frame counter of the network security from its file */
static void read_frame_counter_task(void *arg)
{
	dae_nwl_security_t security = {0};

	(void)d7ap_fs_read_nwl_security(&security);
	*(uint32_t *)arg = security.frame_counter;
}

/* Task of the Sub-IoT thread: ztest only accepts a fault of the thread that announced it */
static void expect_fault_task(void *arg)
{
	ARG_UNUSED(arg);

	ztest_set_fault_valid(true);
}

/* Task of the Sub-IoT thread: use up the frame counter of the network security, or reset it */
static void frame_counter_task(void *arg)
{
	dae_nwl_security_t security = {0};

	(void)d7ap_fs_read_nwl_security(&security);
	security.frame_counter = POINTER_TO_UINT(arg);
	(void)d7ap_fs_write_nwl_security(&security);
}

/* The stack reads the counter when it starts */
static void set_frame_counter(uint32_t counter)
{
	control_itf(ITF_STOP, ALP_ITF_ID_D7ASP);
	zassert_equal(sched_post_task_prio(&frame_counter_task, MAX_PRIORITY,
					   UINT_TO_POINTER(counter)),
		      SUCCESS);
	k_msleep(10);
	control_itf(ITF_START, ALP_ITF_ID_D7ASP);
}

static error_t silent_send(uint8_t *payload, uint8_t len, uint8_t expected_response_len,
			   uint16_t *trans_id, alp_interface_config_t *config)
{
	ARG_UNUSED(payload);
	ARG_UNUSED(len);
	ARG_UNUSED(expected_response_len);
	ARG_UNUSED(trans_id);
	ARG_UNUSED(config);

	return SUCCESS;
}

void bootstrap(void *arg)
{
	static alp_interface_t silent_itf = {.itf_id = SILENT_ITF_ID, .send_command = silent_send};
	static alp_init_args_t init_args = {.alp_command_completed_cb = command_completed};
	dae_access_profile_t profile;

	ARG_UNUSED(arg);

	stack_thread = k_current_get();
	d7ap_fs_init();
	(void)d7ap_fs_read_access_class(0, &profile);
	profile.channel_header_raw = CHANNEL_HEADER;
	profile.subbands[0].channel_index_start = CHANNEL_INDEX;
	profile.subbands[0].channel_index_end = CHANNEL_INDEX;
	profile.subbands[0].eirp = EIRP_DBM;
	(void)d7ap_fs_write_access_class(0, &profile);
	(void)d7ap_fs_write_dll_conf_active_access_class(ACCESS_CLASS);

	alp_layer_init(&init_args, false);
	(void)sched_register_task(&own_request_task);
	(void)sched_register_task(&access_class_task);
	(void)sched_register_task(&take_commands_task);
	(void)sched_register_task(&take_free_commands_task);
	(void)sched_register_task(&count_commands_task);
	(void)sched_register_task(&control_itf_task);
	(void)sched_register_task(&frame_counter_task);
	(void)sched_register_task(&read_frame_counter_task);
	(void)sched_register_task(&expect_fault_task);
	alp_layer_register_interface(&silent_itf);
	k_sem_give(&stack_ready);
}

/* Collect a transmission of the device, called by the radio emulator */
static void radio_sent(const struct emul *target, uint32_t freq_hz, uint32_t bitrate,
		       const uint8_t *data, size_t len, bool end, void *user_data)
{
	static uint8_t air[sizeof(air_header) + FRAME_MAX + 16U];
	static size_t air_len;
	struct air_frame frame = {0};

	ARG_UNUSED(target);
	ARG_UNUSED(user_data);

	len = MIN(len, sizeof(air) - air_len);
	memcpy(&air[air_len], data, len);
	air_len += len;
	if (!end) {
		return;
	}

	/* A transmission which is not a frame on the channel is reported with length 0 */
	if ((freq_hz == FREQ_HZ) && (bitrate == BITRATE) && (air_len > sizeof(air_header)) &&
	    (memcmp(air, air_header, sizeof(air_header)) == 0)) {
		frame.len = MIN(air_len - sizeof(air_header), sizeof(frame.data));
		memcpy(frame.data, &air[sizeof(air_header)], frame.len);
		pn9_encode(frame.data, frame.len);
	}

	air_len = 0U;
	(void)k_msgq_put(&sent_frames, &frame, K_NO_WAIT);
}

static struct air_frame make_frame(const uint8_t *body, size_t len)
{
	struct air_frame frame = {.len = 1U + len + CRC_LEN};

	frame.data[0] = frame.len - 1U;
	memcpy(&frame.data[1], body, len);
	sys_put_be16(crc_calculate(frame.data, 1U + len), &frame.data[1U + len]);

	return frame;
}

/* Send a frame to the device and wait for its end */
static void send_frame(const uint8_t *body, size_t body_len)
{
	struct air_frame frame = make_frame(body, body_len);
	uint8_t air[sizeof(air_header) + FRAME_MAX];
	size_t len = sizeof(air_header) + frame.len;

	memcpy(air, air_header, sizeof(air_header));
	pn9_encode(frame.data, frame.len);
	memcpy(&air[sizeof(air_header)], frame.data, frame.len);

	zassert_ok(sx127x_emul_air_receive(radio_emul, 1U, FREQ_HZ, BITRATE, air, len, -60));
	k_sleep(K_USEC((len * BITS_PER_BYTE * USEC_PER_SEC) / BITRATE));
}

static void check_silence(k_timeout_t duration)
{
	k_sleep(duration);
	zassert_equal(k_msgq_num_used_get(&sent_frames), 0U, "Unexpected transmission");
}

/* Send a request and check that the device sends the response, and nothing else */
static void do_exchange(const struct frame_exchange *exchange)
{
	struct air_frame expected;
	struct air_frame frame;

	send_frame(exchange->request.data, exchange->request.len);
	if (exchange->response.len > 0U) {
		expected = make_frame(exchange->response.data, exchange->response.len);
		zassert_ok(k_msgq_get(&sent_frames, &frame, FRAME_INTERVAL), "No response");
		zassert_equal(frame.len, expected.len, "Response of %zu bytes", frame.len);
		zassert_mem_equal(frame.data, expected.data, expected.len);
	}

	check_silence(FRAME_INTERVAL);
}

/* Once the dialogs have ended, the device answers a valid request */
static void check_alive(void)
{
	const struct frame_exchange read_uid = {
		REQUEST(TRP_START | TRP_ACK, 0x99, 0, TC_2S, READ_UID),
		RESPONSE(TRP_ACK, 0x99, 0, RETURN_UID),
	};

	check_silence(DIALOG_TIMEOUT);
	do_exchange(&read_uid);
}

static const char *dialog_name(size_t index, const void *value)
{
	ARG_UNUSED(index);

	return ((const struct dialog_case *)value)->name;
}

ZTEST_P(sub_iot_dialog, test_received_frames)
{
	const struct dialog_case *dialog = ZTEST_GET_PARAM_PTR(struct dialog_case);

	ARRAY_FOR_EACH(dialog->exchanges, i) {
		if (dialog->exchanges[i].request.len > 0U) {
			do_exchange(&dialog->exchanges[i]);
		}
	}

	check_alive();
}

static const struct ztest_param_values dialog_values = {
	.values = dialogs,
	.count = ARRAY_SIZE(dialogs),
	.elem_size = sizeof(dialogs[0]),
	.name_cb = dialog_name,
};

ZTEST_INSTANTIATE_TEST_SUITE_P(frames, sub_iot_dialog, test_received_frames, dialog_values);

static struct air_frame wait_own_request(void)
{
	static const uint8_t payload[] = {RETURN_DATA};
	struct air_frame frame;

	zassert_ok(k_msgq_get(&sent_frames, &frame, DIALOG_TIMEOUT), "Request not sent");
	zassert_true(frame.len > (DIALOG_OFFSET + sizeof(payload) + CRC_LEN));
	zassert_mem_equal(&frame.data[frame.len - CRC_LEN - sizeof(payload)], payload,
			  sizeof(payload));

	return frame;
}

static void check_completed(void)
{
	bool success;

	zassert_ok(k_msgq_get(&completions, &success, DIALOG_TIMEOUT), "Request not completed");
	zassert_true(success, "Request failed");
}

/* A response which starts a new dialog completes the request, and its packet is not lost */
ZTEST(sub_iot_dialog, test_responses_extending_dialog)
{
	uint8_t body[] = {
		ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID, ACCESS_CLASS,
		PEER_UID, TRP_START | TRP_TL | TRP_ACK, 0, 0, TL_120MS,
	};
	struct air_frame request;

	for (unsigned int i = 0U; i < (CONFIG_SUB_IOT_D7AP_PACKET_QUEUE_SIZE + 2U); i++) {
		send_own_request(SESSION_RESP_MODE_ANY);
		request = wait_own_request();
		/* Dialog and transaction ID of the request */
		memcpy(&body[sizeof(body) - 3U], &request.data[DIALOG_OFFSET], 2U);
		k_sleep(K_MSEC(5));
		send_frame(body, sizeof(body));
		check_completed();
		check_silence(FRAME_INTERVAL);
	}

	check_alive();
}

/* A request queued during a dialog, and one after it, are sent */
ZTEST(sub_iot_dialog, test_own_request_during_dialog)
{
	const struct frame_exchange listen = {
		REQUEST(TRP_START | TRP_TL, 5, 0, TL_8S, RETURN_DATA)};

	do_exchange(&listen);
	send_own_request(SESSION_RESP_MODE_NO);
	/* The dialog goes on */
	check_silence(K_SECONDS(1));
	(void)wait_own_request();
	check_completed();

	send_own_request(SESSION_RESP_MODE_NO);
	(void)wait_own_request();
	check_completed();
	check_alive();
}

/*
 * A request received while all ALP commands are in use is dropped. It is not acknowledged, so
 * that the requester does not take it as processed, and the same request is answered later.
 */
ZTEST(sub_iot_dialog, test_request_without_free_command)
{
	const struct frame_exchange dropped = {COMMAND(RETURN_DATA)};
	const struct frame_exchange retried = {COMMAND(RETURN_DATA), RESPONSE(TRP_ACK, 5, 0)};

	take_commands(true);
	do_exchange(&dropped);
	take_commands(false);
	check_silence(DIALOG_TIMEOUT);

	do_exchange(&retried);
	check_alive();
}

/* Commands which are forwarded for another device, more often than there are ALP commands */
static const struct forward_case {
	const char *name;
	struct frame_body request;
} forwards[] = {
	/* The answer comes after the dialog of the request: it cannot be sent */
	{"d7ap_read_with_ack", COMMAND(FORWARD_D7AP(SESSION_RESP_MODE_NO), READ_UID)},
	{"d7ap_data_with_ack", COMMAND(FORWARD_D7AP(SESSION_RESP_MODE_NO), RETURN_DATA)},
	{"d7ap_read_without_ack",
	 REQUEST(TRP_START, 5, 0, FORWARD_D7AP(SESSION_RESP_MODE_NO), READ_UID)},
	{"d7ap_tag", COMMAND(FORWARD_D7AP(SESSION_RESP_MODE_NO), REQUEST_TAG(1), RETURN_DATA)},
	{"d7ap_refused", COMMAND(ALP_OP_FORWARD, ALP_ITF_ID_D7ASP, SESSION_RESP_MODE_NO, 0,
				 (ID_TYPE_NOID << 4) | (AES_CCM_32 + 1), ACCESS_CLASS, READ_UID)},
	{"without_transactions", COMMAND(FORWARD_SILENT, READ_UID)},
	{"without_transactions_tag", COMMAND(FORWARD_SILENT, REQUEST_TAG(1), READ_UID)},
};

static const char *forward_name(size_t index, const void *value)
{
	ARG_UNUSED(index);

	return ((const struct forward_case *)value)->name;
}

ZTEST_P(sub_iot_dialog, test_repeated_forward)
{
	const struct forward_case *forward = ZTEST_GET_PARAM_PTR(struct forward_case);
	uint8_t body[64];

	zassert_true(forward->request.len <= sizeof(body));
	memcpy(body, forward->request.data, forward->request.len);
	for (unsigned int i = 0U; i < (2U * CONFIG_SUB_IOT_ALP_MAX_ACTIVE_COMMAND_COUNT); i++) {
		/* Another dialog each time */
		body[DIALOG_OFFSET - 1U] = 0x20U + i;
		send_frame(body, forward->request.len);
		k_sleep(DIALOG_TIMEOUT);
	}

	k_msgq_purge(&sent_frames);
	check_commands_free();
	check_alive();
}

static const struct ztest_param_values forward_values = {
	.values = forwards,
	.count = ARRAY_SIZE(forwards),
	.elem_size = sizeof(forwards[0]),
	.name_cb = forward_name,
};

ZTEST_INSTANTIATE_TEST_SUITE_P(forwards, sub_iot_dialog, test_repeated_forward, forward_values);

/* The other side can answer with the tag later, but the device does not wait for it forever */
ZTEST(sub_iot_dialog, test_forward_waiting_for_tag)
{
	uint8_t body[] = {ACCESS_CLASS, DLL_CTRL(ID_TYPE_NOID), NWL_ORIGIN_UID, ACCESS_CLASS,
			  PEER_UID, TRP_START, 5, 0, REQUEST_TAG(1), FORWARD_SILENT, READ_UID};
	const struct frame_exchange dropped = {COMMAND(READ_UID)};

	for (unsigned int i = 0U; i < (CONFIG_SUB_IOT_ALP_MAX_ACTIVE_COMMAND_COUNT - 1U); i++) {
		body[DIALOG_OFFSET - 1U] = 0x20U + i;
		send_frame(body, sizeof(body));
		k_msleep(50);
	}

	do_exchange(&dropped);
	k_sleep(TAG_TIMEOUT);
	check_alive();
	check_commands_free();
}

/* Two requests with the same tag, of which the second one is refused */
ZTEST(sub_iot_dialog, test_refused_request_with_same_tag)
{
	bool success;

	for (unsigned int i = 0U; i < CONFIG_SUB_IOT_ALP_MAX_ACTIVE_COMMAND_COUNT; i++) {
		send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNTAGGED);
		k_msleep(1);
		send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNTAGGED |
				 OWN_REQUEST_NLS(AES_CCM_32 + 1));
		zassert_ok(k_msgq_get(&completions, &success, DIALOG_TIMEOUT));
		zassert_false(success, "The refused request is not reported first");
		(void)wait_own_request();
		check_completed();
	}

	check_commands_free();
	check_alive();
}

/* The result of a request does not depend on a free command */
ZTEST(sub_iot_dialog, test_completion_without_free_command)
{
	send_own_request(SESSION_RESP_MODE_NO);
	k_msleep(1);
	/* Take the others, the one of the request stays in use */
	zassert_equal(sched_post_task_prio(&take_free_commands_task, MAX_PRIORITY, NULL), SUCCESS);
	(void)wait_own_request();
	check_completed();
	take_commands(false);
	check_alive();
}

/* A request of which no counter is left for the encryption fails, and later ones are sent */
ZTEST(sub_iot_dialog, test_frame_counter_used_up)
{
	bool success;

	set_frame_counter(UINT32_MAX);
	for (unsigned int i = 0U; i < (CONFIG_SUB_IOT_D7AP_PACKET_QUEUE_SIZE + 1U); i++) {
		send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_NLS(AES_CTR));
		zassert_ok(k_msgq_get(&completions, &success, DIALOG_TIMEOUT),
			   "Request not completed");
		zassert_false(success, "Request sent without a frame counter");
	}

	set_frame_counter(0U);
	check_silence(FRAME_INTERVAL);
	send_own_request(SESSION_RESP_MODE_NO);
	(void)wait_own_request();
	check_completed();
	check_alive();
	check_commands_free();
}

static uint32_t stored_frame_counter(void)
{
	uint32_t counter = 0U;

	zassert_equal(sched_post_task_prio(&read_frame_counter_task, MAX_PRIORITY, &counter),
		      SUCCESS);
	k_msleep(10);

	return counter;
}

static void send_encrypted_request(void)
{
	struct air_frame frame;

	send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_NLS(AES_CTR));
	zassert_ok(k_msgq_get(&sent_frames, &frame, DIALOG_TIMEOUT), "No request sent");
	check_completed();
}

/* No frame counter is used twice: the file is ahead of the one in use, also after a restart */
ZTEST(sub_iot_dialog, test_frame_counter_kept)
{
	const uint32_t start = 0x01020304U;
	uint32_t stored;

	set_frame_counter(start);
	send_encrypted_request();
	stored = stored_frame_counter();
	zassert_true(stored > start, "Counter 0x%08x stored after 0x%08x", stored, start);

	/* Not written again for each frame */
	send_encrypted_request();
	zassert_equal(stored_frame_counter(), stored);

	control_itf(ITF_STOP, ALP_ITF_ID_D7ASP);
	control_itf(ITF_START, ALP_ITF_ID_D7ASP);
	send_encrypted_request();
	zassert_true(stored_frame_counter() > stored, "Counters used again after a restart");

	set_frame_counter(0U);
	check_alive();
	check_commands_free();
}

/* Requests in progress fail when the interface stops, whatever interface the file mentions */
ZTEST(sub_iot_dialog, test_interface_stop)
{
	const struct frame_exchange listen = {
		REQUEST(TRP_START | TRP_TL, 5, 0, TL_8S, RETURN_DATA)};
	bool success;

	for (unsigned int i = 0U; i < CONFIG_SUB_IOT_ALP_MAX_ACTIVE_COMMAND_COUNT; i++) {
		/* The request waits for the end of the dialog */
		do_exchange(&listen);
		send_own_request(SESSION_RESP_MODE_NO);
		k_msleep(10);
		control_itf(ITF_STOP, UNKNOWN_ITF_ID);
		zassert_ok(k_msgq_get(&completions, &success, K_MSEC(100)));
		zassert_false(success, "Request sent by a stopped interface");
		control_itf(ITF_START, ALP_ITF_ID_D7ASP);
	}

	check_commands_free();
	check_alive();
}

/*
 * Requests of one dialog, of which the first ones are not answered: afterwards the device still
 * has the packets to send a request and to receive its response
 */
ZTEST(sub_iot_dialog, test_unanswered_requests_in_dialog)
{
	uint8_t body[] = {ACCESS_CLASS, DLL_CTRL(ID_TYPE_NOID), NWL_ORIGIN_UID, ACCESS_CLASS,
			  PEER_UID, TRP_START | TRP_TL | TRP_ACK, 5, 0, TL_8S, TC_2S, RETURN_DATA};
	uint8_t response[] = {ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID,
			      ACCESS_CLASS, PEER_UID, TRP_ACK, 0, 0};
	struct air_frame request;

	take_commands(true);
	for (unsigned int i = 0U; i < (CONFIG_SUB_IOT_D7AP_PACKET_QUEUE_SIZE + 2U); i++) {
		body[DIALOG_OFFSET] = i;
		send_frame(body, sizeof(body));
		check_silence(FRAME_INTERVAL);
	}

	take_commands(false);
	check_silence(DIALOG_TIMEOUT);

	send_own_request(SESSION_RESP_MODE_ANY);
	request = wait_own_request();
	memcpy(&response[sizeof(response) - 2U], &request.data[DIALOG_OFFSET], 2U);
	k_sleep(K_MSEC(5));
	send_frame(response, sizeof(response));
	check_completed();
	check_alive();
}

static void check_asleep(void)
{
	/* Long before the next scan */
	k_msleep(20);
	zassert_equal(sx127x_emul_get_mode(radio_emul), SX127X_EMUL_MODE_SLEEP);
}

/* The radio sleeps until the next background scan, also after a transmission or a failed CCA */
ZTEST(sub_iot_dialog, test_sleep_between_scans)
{
	static uint8_t carrier[800];
	bool success;

	/* After the continuous scan */
	set_access_class(SCAN_ACCESS_CLASS);
	check_asleep();

	send_own_request(SESSION_RESP_MODE_NO);
	(void)wait_own_request();
	check_completed();
	check_asleep();

	/* The channel is busy for about 660 ms, without a sync word */
	memset(carrier, 0xff, sizeof(carrier));
	zassert_ok(sx127x_emul_air_receive(radio_emul, 1U, FREQ_HZ, BITRATE, carrier,
					   sizeof(carrier), -60));
	send_own_request(SESSION_RESP_MODE_NO);
	zassert_ok(k_msgq_get(&completions, &success, K_MSEC(600)), "Request not completed");
	zassert_false(success, "Request sent on a busy channel");
	check_asleep();

	set_access_class(ACCESS_CLASS);
	check_alive();
}

static void *dialog_setup(void)
{
	zassert_ok(k_sem_take(&stack_ready, K_SECONDS(10)), "Stack not started");
	sx127x_emul_set_tx_callback(radio_emul, radio_sent, NULL);
	/* Let the scan start */
	k_sleep(K_SECONDS(1));

	return NULL;
}

static void dialog_before(void *fixture)
{
	ARG_UNUSED(fixture);

	k_msgq_purge(&sent_frames);
	k_msgq_purge(&completions);
}

static void dialog_after(void *fixture)
{
	ARG_UNUSED(fixture);

	/* In case a test failed without free commands, or with the other access class */
	(void)sched_post_task_prio(&take_commands_task, MAX_PRIORITY, NULL);
	(void)sched_post_task_prio(&access_class_task, MAX_PRIORITY, UINT_TO_POINTER(ACCESS_CLASS));
	k_msleep(10);
}

ZTEST_SUITE(sub_iot_dialog, NULL, dialog_setup, dialog_before, dialog_after, NULL);

/*
 * Last suite: a device of which no command is ever freed again does not answer, so it restarts.
 * Requests alone do not get it there within the timeout.
 */
ZTEST(sub_iot_stuck, test_restart_without_free_commands)
{
	const struct frame_exchange dropped = {COMMAND(READ_UID)};

	take_commands(true);
	do_exchange(&dropped);
	k_sleep(K_SECONDS(150));
	do_exchange(&dropped);

	k_sleep(STUCK_TIMEOUT);
	zassert_equal(sched_post_task_prio(&expect_fault_task, MAX_PRIORITY, NULL), SUCCESS);
	k_msleep(10);
	send_frame(dropped.request.data, dropped.request.len);
	k_sleep(FRAME_INTERVAL);
	/* The assertion has stopped the stack, which is a restart in a device */
	zassert_equal(k_thread_join(stack_thread, K_NO_WAIT), 0, "Still running");
}

ZTEST_SUITE(sub_iot_stuck, NULL, NULL, NULL, NULL, NULL);
