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
#define READ_UID     ALP_OP_READ_FILE_DATA, D7A_FILE_UID_FILE_ID, 0, D7A_FILE_UID_SIZE
#define RETURN_UID   ALP_OP_RETURN_FILE_DATA, D7A_FILE_UID_FILE_ID, 0, D7A_FILE_UID_SIZE, DEVICE_UID
#define RETURN_DATA  ALP_OP_RETURN_FILE_DATA, FILE_DATA_ID, 0, 1, 7
#define READ_PROFILE(index, len) ALP_OP_READ_FILE_DATA, D7A_FILE_ACCESS_PROFILE_ID + (index), 0, len

/* Create a file, its length is given as 4 bytes, most significant byte first */
#define CREATE_FILE(id, ...) ALP_OP_CREATE_FILE, id, 0x3F, 0x03, 0xFF, 0xFF, 0, 0, 0, 4, __VA_ARGS__
#define READ_BYTE(id)        ALP_OP_READ_FILE_DATA, id, 0, 1

/* Interface status action */
#define ALP_INTERFACE_STATUS (ALP_OP_STATUS | BIT(6))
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

static const struct emul *const radio_emul = EMUL_DT_GET(DT_ALIAS(lora0));
/* Preamble and sync word */
static const uint8_t air_header[] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x0B, 0x67};

static void command_completed(uint8_t tag_id, bool success)
{
	ARG_UNUSED(tag_id);

	(void)k_msgq_put(&completions, &success, K_NO_WAIT);
}

/*
 * Task of the Sub-IoT thread, which owns the stack: send a return file data action to any device,
 * the argument is the response mode. Without a free command, nothing is sent and the test fails.
 */
static void own_request_task(void *arg)
{
	alp_interface_config_d7ap_t config = {
		.itf_id = ALP_ITF_ID_D7ASP,
		.d7ap_session_config.qos.qos_resp_mode = POINTER_TO_UINT(arg),
		.d7ap_session_config.addressee.ctrl.id_type = ID_TYPE_NOID,
		.d7ap_session_config.addressee.access_class = ACCESS_CLASS,
	};
	alp_command_t *command = alp_layer_command_alloc(true, true);
	uint8_t data = 7;

	if (command != NULL) {
		(void)alp_append_forward_action(command, (alp_interface_config_t *)&config,
						sizeof(config.d7ap_session_config));
		(void)alp_append_return_file_data_action(command, FILE_DATA_ID, 0, 1, &data);
		(void)alp_layer_process(command);
	}
}

static void send_own_request(d7ap_session_resp_mode_t mode)
{
	zassert_equal(sched_post_task_prio(&own_request_task, MAX_PRIORITY, UINT_TO_POINTER(mode)),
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

static void take_commands(bool take)
{
	zassert_equal(sched_post_task_prio(&take_commands_task, MAX_PRIORITY,
					   UINT_TO_POINTER(take ? 1U : 0U)),
		      SUCCESS);
	k_msleep(10);
}

void bootstrap(void *arg)
{
	static alp_init_args_t init_args = {.alp_command_completed_cb = command_completed};
	dae_access_profile_t profile;

	ARG_UNUSED(arg);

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
