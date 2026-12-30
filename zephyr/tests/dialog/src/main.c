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
#include <zephyr/drivers/lora.h>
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
#include "packet_queue.h"
#include "phy.h"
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
#define TRP_TE            BIT(4)
#define TRP_ACK           BIT(3)

/* Compressed times, in ticks of 1/1024 s */
#define TC_2S    0x7FU
#define TL_8S    0x9FU
#define TL_120MS 0x3FU
#define TL_31S   0xBFU
/* 40 s: a response period of LoRa, which does not fit in 16 bits with a sign */
#define TC_40S   0xCAU
/* 8 minutes, more than Sub-IoT devices ask for: the device goes on after 64 s */
#define CT_MAX   0xFFU
#define PERIOD_LIMIT K_SECONDS(65)

/* Longer than a response period, shorter than a listen period */
#define FRAME_INTERVAL K_MSEC(2100)
/* An own request which waits for the end of a dialog fails after 128 s */
#define SEND_DEADLINE_MS   128000
/* Time between the frames of a peer which keeps its dialog going, shorter than TL_8S */
#define EXTEND_INTERVAL_MS 5000
/* The ALP layer gives up on a command forwarded over an interface without transactions */
#define TAG_TIMEOUT    K_SECONDS(91)
/* The ALP layer restarts the device when no command was freed for this time */
#define STUCK_TIMEOUT  K_SECONDS(181)
/* Dormant timeout of a request, also its compressed value */
#define DORMANT_TIMEOUT_S 4
/* Longer than any dialog */
#define DIALOG_TIMEOUT K_SECONDS(10)

#define PEER_UID   0xAB, 0xAB, 0xAB, 0xAB, 0xAB, 0xAB, 0xAB, 0xAB
/* From the device ID in prj.conf */
#define DEVICE_UID 0x00, 0x00, 0x00, 0x00, 0x12, 0x34, 0x56, 0x78

/* Position of the dialog and transaction IDs in a frame to any device, with the length byte */
#define DIALOG_OFFSET 14U
/* Frame counter in an encrypted frame to any device, after the key counter */
#define FRAME_COUNTER_OFFSET 14U
/* The dialog ID in a frame to one device, after its UID */
#define UNICAST_DIALOG_OFFSET (DIALOG_OFFSET + D7A_FILE_UID_SIZE)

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

/*
 * A read of the UID file, and a write of this number of zeros to it, which is refused. An ALP
 * command holds 223 of them, together with the 23 bytes of the interface status. A packet holds
 * more.
 */
#define LONG_COMMAND(data_len)                                                                     \
	{(const uint8_t[25 + (data_len)]){ACCESS_CLASS, DLL_CTRL(ID_TYPE_NOID), NWL_ORIGIN_UID,    \
					  ACCESS_CLASS, PEER_UID, TRP_START | TRP_ACK, 5, 0,       \
					  TC_2S, READ_UID, ALP_OP_WRITE_FILE_DATA,                 \
					  D7A_FILE_UID_FILE_ID, 0, BIT(6), data_len},              \
	 25 + (data_len)}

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
	{"longest_command", {{LONG_COMMAND(223), RESPONSE(TRP_ACK, 5, 0, RETURN_UID)}}},
	/* Dropped, so not acknowledged */
	{"command_too_long", {{LONG_COMMAND(224)}}},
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
	/* Not answered: the requester only listens after more than a minute */
	{"execution_delay_too_long",
	 {{REQUEST(TRP_START | TRP_TE | TRP_ACK, 5, 0, CT_MAX, TC_2S, READ_UID)}}},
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
/* To the peer device only */
#define OWN_REQUEST_UNICAST     BIT(17)
/* Not sent before another dialog with the peer or the longest timeout */
#define OWN_REQUEST_DORMANT     BIT(18)
/* The same with a timeout of DORMANT_TIMEOUT_S */
#define OWN_REQUEST_DORMANT_SHORT BIT(19)
/* To another access class than ACCESS_CLASS */
#define OWN_REQUEST_CLASS(access_class) ((uint32_t)(access_class) << 24)

/*
 * Task of the Sub-IoT thread, which owns the stack: send a return file data action to any device,
 * the argument holds the response mode and the options. Without a free command, nothing is sent and
 * the test fails.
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
	const uint8_t peer_uid[] = {PEER_UID};
	uint8_t data = 7;

	if ((option & OWN_REQUEST_UNICAST) != 0U) {
		config.d7ap_session_config.addressee.ctrl.id_type = ID_TYPE_UID;
		memcpy(config.d7ap_session_config.addressee.id, peer_uid, sizeof(peer_uid));
	}

	if ((option & OWN_REQUEST_DORMANT) != 0U) {
		config.d7ap_session_config.dormant_timeout = CT_MAX;
	}

	if ((option & OWN_REQUEST_DORMANT_SHORT) != 0U) {
		config.d7ap_session_config.dormant_timeout = DORMANT_TIMEOUT_S;
	}

	if ((option >> 24) != 0U) {
		config.d7ap_session_config.addressee.access_class = option >> 24;
	}

	if (command != NULL) {
		(void)alp_append_forward_action(command, (alp_interface_config_t *)&config,
						sizeof(config.d7ap_session_config));
		(void)alp_append_return_file_data_action(command, FILE_DATA_ID, 0, 1, &data);
		(void)alp_layer_process(command);
	}
}

/* Task of the Sub-IoT thread: keep it busy for some milliseconds */
static void busy_task(void *arg)
{
	k_msleep(POINTER_TO_INT(arg));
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

/*
 * Task of the Sub-IoT thread: set how the noise floor is computed. The stack reads it when it
 * starts.
 */
static void nf_ctrl_task(void *arg)
{
	uint8_t nf_ctrl = (uint8_t)POINTER_TO_UINT(arg);

	(void)d7ap_fs_write_file(D7A_FILE_DLL_CONF_FILE_ID, D7A_FILE_DLL_CONF_NF_CTRL_OFFSET,
				 &nf_ctrl, sizeof(nf_ctrl), ROOT_AUTH);
}

static void set_nf_ctrl(uint8_t nf_ctrl)
{
	control_itf(ITF_STOP, ALP_ITF_ID_D7ASP);
	zassert_equal(sched_post_task_prio(&nf_ctrl_task, MAX_PRIORITY, UINT_TO_POINTER(nf_ctrl)),
		      SUCCESS);
	k_msleep(10);
	control_itf(ITF_START, ALP_ITF_ID_D7ASP);
}

/* Task of the Sub-IoT thread: set the channel of access profile 0 */
static void channel_task(void *arg)
{
	dae_access_profile_t profile;

	(void)d7ap_fs_read_access_class(0, &profile);
	profile.subbands[0].channel_index_start = POINTER_TO_UINT(arg);
	profile.subbands[0].channel_index_end = POINTER_TO_UINT(arg);
	(void)d7ap_fs_write_access_class(0, &profile);
}

/* Task of the Sub-IoT thread: set the channel class of access profile 1, which has a scan period */
static void scan_class_task(void *arg)
{
	dae_access_profile_t profile;

	(void)d7ap_fs_read_access_class(1, &profile);
	profile.channel_header.ch_class = (phy_channel_class_t)POINTER_TO_UINT(arg);
	(void)d7ap_fs_write_access_class(1, &profile);
}

/* Task of the Sub-IoT thread: read the noise floor of the channels that were scanned */
static void read_noise_floor_task(void *arg)
{
	uint32_t len = PHY_STATUS_MAX_CHANNELS * D7A_FILE_PHY_STATUS_CHANNEL_SIZE;

	(void)d7ap_fs_read_file(D7A_FILE_PHY_STATUS_FILE_ID, D7A_FILE_PHY_STATUS_MINIMUM_SIZE, arg,
				&len, ROOT_AUTH);
}

/* Task of the Sub-IoT thread: a request which expects a response that it does not ask for */
static void contradictory_request_task(void *arg)
{
	d7ap_session_config_t config = {
		.qos.qos_resp_mode = SESSION_RESP_MODE_NO,
		.addressee.ctrl.id_type = ID_TYPE_NOID,
		.addressee.access_class = ACCESS_CLASS,
	};
	uint8_t payload[] = {READ_UID};

	*(error_t *)arg = d7ap_send(0, &config, payload, sizeof(payload), 12, NULL);
}

/* Task of the Sub-IoT thread: the response of the application to the request in progress */
static void application_response_task(void *arg)
{
	uint8_t payload[] = {RETURN_DATA};

	*(error_t *)arg = d7ap_send(0, NULL, payload, sizeof(payload), 0, NULL);
}

/* Number of receptions the radio does not start */
static int rx_failures;
/* Number of transmissions the physical layer refuses */
static int tx_failures;
/* Number of frames the network layer refuses */
static int nwl_failures;
/* Have the radio report a received frame when a transmission starts */
static bool rx_before_tx;
static phy_rx_packet_callback_t rx_callback;
/* The channel class of the last continuous reception */
static phy_channel_class_t rx_class;

error_t __real_phy_start_rx(channel_id_t *channel, syncword_class_t syncword_class,
			    phy_rx_packet_callback_t rx_cb);
error_t __wrap_phy_start_rx(channel_id_t *channel, syncword_class_t syncword_class,
			    phy_rx_packet_callback_t rx_cb);
int __real_lora_radio_recv_async(const struct device *dev, lora_recv_cb cb, void *user_data);
int __wrap_lora_radio_recv_async(const struct device *dev, lora_recv_cb cb, void *user_data);
error_t __real_d7anp_tx_foreground_frame(packet_t *packet, bool should_include_origin_template);
error_t __wrap_d7anp_tx_foreground_frame(packet_t *packet, bool should_include_origin_template);
error_t __real_phy_send_packet(hw_radio_packet_t *packet, phy_tx_config_t *config,
			       phy_tx_packet_callback_t tx_callback);
error_t __wrap_phy_send_packet(hw_radio_packet_t *packet, phy_tx_config_t *config,
			       phy_tx_packet_callback_t tx_callback);

error_t __wrap_phy_start_rx(channel_id_t *channel, syncword_class_t syncword_class,
			    phy_rx_packet_callback_t rx_cb)
{
	rx_callback = rx_cb;
	rx_class = channel->channel_header.ch_class;

	return __real_phy_start_rx(channel, syncword_class, rx_cb);
}

int __wrap_lora_radio_recv_async(const struct device *dev, lora_recv_cb cb, void *user_data)
{
	if ((cb != NULL) && (rx_failures > 0)) {
		rx_failures--;
		return -EIO;
	}

	return __real_lora_radio_recv_async(dev, cb, user_data);
}

error_t __wrap_d7anp_tx_foreground_frame(packet_t *packet, bool should_include_origin_template)
{
	if (nwl_failures > 0) {
		nwl_failures--;
		return EPERM;
	}

	return __real_d7anp_tx_foreground_frame(packet, should_include_origin_template);
}

static struct air_frame make_frame(const uint8_t *body, size_t len);

error_t __wrap_phy_send_packet(hw_radio_packet_t *packet, phy_tx_config_t *config,
			       phy_tx_packet_callback_t tx_callback)
{
	const uint8_t body[] = {ACCESS_CLASS, DLL_CTRL(ID_TYPE_NOID), NWL_ORIGIN_UID, ACCESS_CLASS,
				PEER_UID, TRP_START | TRP_ACK, 0x55, 0, TC_2S, READ_UID};
	struct air_frame frame;
	packet_t *received;

	if (rx_before_tx) {
		rx_before_tx = false;
		frame = make_frame(body, sizeof(body));
		received = packet_queue_alloc_packet();
		memcpy(received->hw_radio_packet.data, frame.data, frame.len);
		received->hw_radio_packet.length = frame.len;
		received->phy_config.rx.channel_id = config->channel_id;
		received->phy_config.rx.syncword_class = PHY_SYNCWORD_CLASS1;
		received->hw_radio_packet.rx_meta.crc_status = HW_CRC_UNAVAILABLE;
		received->hw_radio_packet.rx_meta.timestamp = timer_get_counter_value();
		rx_callback(received);
	}

	if (tx_failures > 0) {
		tx_failures--;
		return FAIL;
	}

	return __real_phy_send_packet(packet, config, tx_callback);
}

#ifdef CONFIG_SUB_IOT_D7AP_ENGINEERING_MODE
/* Task of the Sub-IoT thread: write the mode and its timeout to the engineering mode file */
static void engineering_mode_task(void *arg)
{
	uint32_t value = POINTER_TO_UINT(arg);
	uint8_t data[D7A_FILE_ENGINEERING_MODE_SIZE] = {
		value >> 8, 0, value & 0xffU, CHANNEL_HEADER, 0, CHANNEL_INDEX, EIRP_DBM,
	};

	(void)d7ap_fs_write_file(D7A_FILE_ENGINEERING_MODE_FILE_ID, 0, data, sizeof(data),
				 ROOT_AUTH);
}
#endif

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
	(void)sched_register_task(&busy_task);
	(void)sched_register_task(&access_class_task);
	(void)sched_register_task(&take_commands_task);
	(void)sched_register_task(&take_free_commands_task);
	(void)sched_register_task(&count_commands_task);
	(void)sched_register_task(&control_itf_task);
	(void)sched_register_task(&frame_counter_task);
	(void)sched_register_task(&read_frame_counter_task);
	(void)sched_register_task(&expect_fault_task);
	(void)sched_register_task(&nf_ctrl_task);
	(void)sched_register_task(&channel_task);
	(void)sched_register_task(&scan_class_task);
	(void)sched_register_task(&read_noise_floor_task);
	(void)sched_register_task(&contradictory_request_task);
	(void)sched_register_task(&application_response_task);
#ifdef CONFIG_SUB_IOT_D7AP_ENGINEERING_MODE
	(void)sched_register_task(&engineering_mode_task);
#endif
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

/* Return the frame counter, which follows the address of the sender and the key counter */
static uint32_t send_encrypted_request(void)
{
	struct air_frame frame;

	send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_NLS(AES_CTR));
	zassert_ok(k_msgq_get(&sent_frames, &frame, DIALOG_TIMEOUT), "No request sent");
	check_completed();

	return sys_get_be32(&frame.data[FRAME_COUNTER_OFFSET]);
}

/* No frame counter is used twice: the file is ahead of the one in use, also after a restart */
ZTEST(sub_iot_dialog, test_frame_counter_kept)
{
	const uint32_t start = 0x01020304U;
	uint32_t stored;

	set_frame_counter(start);
	zassert_equal(send_encrypted_request(), start);
	stored = stored_frame_counter();
	zassert_true(stored > start, "Counter 0x%08x stored after 0x%08x", stored, start);

	/* Not written again for each frame */
	zassert_equal(send_encrypted_request(), start + 1U);
	zassert_equal(stored_frame_counter(), stored);

	/* Also not when only the interface restarts, as when an application changes interface */
	control_itf(ITF_STOP, ALP_ITF_ID_D7ASP);
	control_itf(ITF_START, ALP_ITF_ID_D7ASP);
	zassert_equal(send_encrypted_request(), start + 2U, "Counter lost or used again");
	zassert_equal(stored_frame_counter(), stored);

	/* A restart of the device starts at the counter in the file, as does another file */
	set_frame_counter(stored + 1U);
	zassert_equal(send_encrypted_request(), stored + 1U);
	zassert_true(stored_frame_counter() > (stored + 1U), "Counters used again after a restart");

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

static void check_result(bool expected)
{
	bool success;

	zassert_ok(k_msgq_get(&completions, &success, DIALOG_TIMEOUT), "Request not completed");
	zassert_equal(success, expected, "Request %s", success ? "completed" : "failed");
}

/*
 * Acknowledge a request, as the peer device. The offset is the one of its dialog ID, which comes
 * after the access class of the device and its UID.
 */
static void acknowledge(const struct air_frame *request, size_t offset)
{
	uint8_t body[] = {ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID,
			  ACCESS_CLASS, PEER_UID, TRP_ACK, 0, 0};

	body[0] = request->data[offset - 2U - D7A_FILE_UID_SIZE];
	memcpy(&body[sizeof(body) - 2U], &request->data[offset], 2U);
	send_frame(body, sizeof(body));
}

/* In the same session */
static void send_two_requests(uint32_t option)
{
	send_own_request(option);
	k_msleep(1);
	send_own_request(option);
}

/* Whether a request is for one device */
static bool is_unicast(const struct air_frame *request)
{
	return ((request->data[2] >> 6) == ID_TYPE_UID);
}

/* The radio fails to start the continuous reception: the device goes on once it works again */
ZTEST(sub_iot_dialog, test_reception_not_started)
{
	set_access_class(SCAN_ACCESS_CLASS);
	k_msleep(10);
	rx_failures = 3;
	set_access_class(ACCESS_CLASS);
	k_sleep(K_SECONDS(5));
	zassert_equal(rx_failures, 0, "Reception not tried again");
	check_alive();
}

/* A request the radio does not send fails, and later ones are sent */
ZTEST(sub_iot_dialog, test_transmission_not_started)
{
	const struct frame_exchange not_answered = {COMMAND(READ_UID)};

	tx_failures = 1;
	send_own_request(SESSION_RESP_MODE_NO);
	check_result(false);
	check_silence(FRAME_INTERVAL);

	send_own_request(SESSION_RESP_MODE_NO);
	(void)wait_own_request();
	check_completed();

	/* A response */
	tx_failures = 1;
	do_exchange(&not_answered);
	check_alive();
}

/* A frame which was received just before the device transmits */
ZTEST(sub_iot_dialog, test_reception_before_transmission)
{
	for (unsigned int i = 0U; i < (CONFIG_SUB_IOT_D7AP_PACKET_QUEUE_SIZE + 1U); i++) {
		rx_before_tx = true;
		send_own_request(SESSION_RESP_MODE_NO);
		(void)wait_own_request();
		check_completed();
		zassert_false(rx_before_tx);
	}

	check_alive();
}

/* An access class which selects no subprofile: the device does not listen, but goes on */
ZTEST(sub_iot_dialog, test_access_class_without_subprofile)
{
	set_access_class(SCAN_ACCESS_CLASS & 0xF0U);
	control_itf(ITF_STOP, ALP_ITF_ID_D7ASP);
	control_itf(ITF_START, ALP_ITF_ID_D7ASP);
	check_asleep();

	send_own_request(SESSION_RESP_MODE_NO);
	(void)wait_own_request();
	check_completed();

	set_access_class(ACCESS_CLASS);
	check_alive();
}

/* There is no access profile 15: the device goes on listening, and cannot send to it */
ZTEST(sub_iot_dialog, test_access_class_without_profile)
{
	set_access_class(0xF1U);
	check_alive();

	for (unsigned int i = 0U; i < (CONFIG_SUB_IOT_D7AP_PACKET_QUEUE_SIZE + 1U); i++) {
		send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_CLASS(0xF1U));
		check_result(false);
	}

	set_access_class(ACCESS_CLASS);
	check_alive();
	check_commands_free();
}

/* Methods which are not implemented, for the transmission and the scan */
ZTEST(sub_iot_dialog, test_unknown_noise_floor_method)
{
	static const uint8_t nf_ctrl[] = {0x11, 0xFF};

	ARRAY_FOR_EACH(nf_ctrl, i) {
		set_nf_ctrl(nf_ctrl[i]);
		set_access_class(SCAN_ACCESS_CLASS);
		check_silence(K_SECONDS(2));
		send_own_request(SESSION_RESP_MODE_NO);
		(void)wait_own_request();
		check_completed();
		set_access_class(ACCESS_CLASS);
		check_alive();
	}

	set_nf_ctrl(0U);
	check_alive();
}

/* More channels than the device remembers the noise floor of */
ZTEST(sub_iot_dialog, test_noise_floor_of_many_channels)
{
	struct air_frame frame;

	set_nf_ctrl((D7ADLL_MEDIAN_OF_THREE << 4) | D7ADLL_MEDIAN_OF_THREE);
	for (unsigned int i = 0U; i <= 12U; i++) {
		zassert_equal(sched_post_task_prio(&channel_task, MAX_PRIORITY,
						   UINT_TO_POINTER(CHANNEL_INDEX + (4U * i))),
			      SUCCESS);
		k_msleep(10);
		send_own_request(SESSION_RESP_MODE_NO);
		zassert_ok(k_msgq_get(&sent_frames, &frame, DIALOG_TIMEOUT), "Request not sent");
		check_completed();
	}

	zassert_equal(sched_post_task_prio(&channel_task, MAX_PRIORITY,
					   UINT_TO_POINTER(CHANNEL_INDEX)),
		      SUCCESS);
	k_msleep(10);
	set_nf_ctrl(0U);
	check_alive();
}

/* Scans which fail before they measure do not change the noise floor */
ZTEST(sub_iot_dialog, test_noise_floor_without_measurement)
{
	static uint8_t before[PHY_STATUS_MAX_CHANNELS * D7A_FILE_PHY_STATUS_CHANNEL_SIZE];
	static uint8_t after[sizeof(before)];

	set_nf_ctrl((D7ADLL_MEDIAN_OF_THREE << 4) | D7ADLL_MEDIAN_OF_THREE);
	set_access_class(SCAN_ACCESS_CLASS);
	/* The scan period is 0.75 s, the median needs three measurements */
	k_sleep(K_SECONDS(4));
	zassert_equal(sched_post_task_prio(&read_noise_floor_task, MAX_PRIORITY, before), SUCCESS);
	k_msleep(10);

	rx_failures = 4;
	k_sleep(K_SECONDS(4));
	zassert_equal(rx_failures, 0, "No scan failed");
	zassert_equal(sched_post_task_prio(&read_noise_floor_task, MAX_PRIORITY, after), SUCCESS);
	k_msleep(10);
	zassert_mem_equal(after, before, sizeof(before));

	set_access_class(ACCESS_CLASS);
	set_nf_ctrl(0U);
	check_alive();
}

/* There is no background scan with LoRa: the device listens all the time instead of never */
ZTEST(sub_iot_dialog, test_scan_period_with_lora)
{
	zassert_equal(sched_post_task_prio(&scan_class_task, MAX_PRIORITY,
					   UINT_TO_POINTER(PHY_CLASS_LORA)),
		      SUCCESS);
	k_msleep(10);
	set_access_class(SCAN_ACCESS_CLASS);
	k_msleep(20);
	zassert_equal(rx_class, PHY_CLASS_LORA);
	zassert_not_equal(sx127x_emul_get_mode(radio_emul), SX127X_EMUL_MODE_SLEEP);

	zassert_equal(sched_post_task_prio(&scan_class_task, MAX_PRIORITY,
					   UINT_TO_POINTER(PHY_CLASS_LO_RATE)),
		      SUCCESS);
	k_msleep(10);
	set_access_class(ACCESS_CLASS);
	check_alive();
}

/*
 * Two requests to one device in a session: the second one is sent once the first one is answered,
 * and the end of the response period of the first one does not end the second one
 */
ZTEST(sub_iot_dialog, test_unicast_requests_in_session)
{
	struct air_frame request;
	unsigned int answered = 0U;
	bool success;

	/* Up to an answer which comes at the very end of the response period, or too late */
	for (unsigned int delay_ms = 1U; delay_ms < 200U; delay_ms += 4U) {
		send_two_requests(SESSION_RESP_MODE_ANY | OWN_REQUEST_UNICAST);
		request = wait_own_request();
		zassert_true(is_unicast(&request));
		k_msleep(delay_ms);
		acknowledge(&request, UNICAST_DIALOG_OFFSET);
		request = wait_own_request();
		k_msleep(2);
		acknowledge(&request, UNICAST_DIALOG_OFFSET);
		k_sleep(FRAME_INTERVAL);
		/* The first one may have failed, the second one was answered in time */
		zassert_equal(k_msgq_num_used_get(&completions), 2U);
		(void)k_msgq_get(&completions, &success, K_NO_WAIT);
		answered += success ? 1U : 0U;
		(void)k_msgq_get(&completions, &success, K_NO_WAIT);
		zassert_true(success, "Request failed after %u ms", delay_ms);
		k_msgq_purge(&sent_frames);
	}

	zassert_between_inclusive(answered, 10U, 49U);
	check_alive();
	check_commands_free();
}

/* The radio sleeps after a second request which is not answered, or not sent */
ZTEST(sub_iot_dialog, test_sleep_after_failed_session)
{
	struct air_frame request;

	set_access_class(SCAN_ACCESS_CLASS);
	for (int failures = 0; failures <= 1; failures++) {
		send_two_requests(SESSION_RESP_MODE_ANY | OWN_REQUEST_UNICAST);
		request = wait_own_request();
		tx_failures = failures;
		k_msleep(2);
		acknowledge(&request, UNICAST_DIALOG_OFFSET);
		k_sleep(FRAME_INTERVAL);
		zassert_equal(k_msgq_num_used_get(&completions), 2U);
		k_msgq_purge(&completions);
		k_msgq_purge(&sent_frames);
		check_asleep();
	}

	set_access_class(ACCESS_CLASS);
	check_alive();
}

/* A request without response during a listen period of the peer, after which the radio sleeps */
ZTEST(sub_iot_dialog, test_sleep_after_request_in_listen_period)
{
	uint8_t body[] = {
		SCAN_ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID, ACCESS_CLASS,
		PEER_UID, TRP_START | TRP_TL | TRP_ACK, 0, 0, TL_8S,
	};
	struct air_frame request;

	set_access_class(SCAN_ACCESS_CLASS);
	send_own_request(SESSION_RESP_MODE_ANY);
	request = wait_own_request();
	memcpy(&body[sizeof(body) - 3U], &request.data[DIALOG_OFFSET], 2U);
	k_msleep(5);
	send_frame(body, sizeof(body));
	check_completed();

	send_own_request(SESSION_RESP_MODE_NO);
	(void)wait_own_request();
	check_completed();
	check_asleep();

	set_access_class(ACCESS_CLASS);
	check_alive();
}

/*
 * The peer announces a request in its response: an own request waits for it, and is sent after that
 * dialog, or at the end of the listen period when nothing comes.
 */
ZTEST(sub_iot_dialog, test_own_request_after_announced_request)
{
	uint8_t announcement[] = {
		ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID, ACCESS_CLASS,
		PEER_UID, TRP_START | TRP_TL | TRP_ACK, 0, 0, TL_8S,
	};
	const struct frame_exchange announced = {
		REQUEST(TRP_START | TRP_ACK, 6, 0, TC_2S, READ_UID),
		RESPONSE(TRP_ACK, 6, 0, RETURN_UID)};
	struct air_frame response = make_frame(announced.response.data, announced.response.len);
	struct air_frame request;
	struct air_frame frame;

	for (int i = 0; i < 2; i++) {
		send_own_request(SESSION_RESP_MODE_ANY);
		request = wait_own_request();
		memcpy(&announcement[sizeof(announcement) - 3U], &request.data[DIALOG_OFFSET], 2U);
		k_msleep(5);
		send_frame(announcement, sizeof(announcement));
		check_completed();

		send_own_request(SESSION_RESP_MODE_NO);
		check_silence(FRAME_INTERVAL);
		if (i == 0) {
			send_frame(announced.request.data, announced.request.len);
			zassert_ok(k_msgq_get(&sent_frames, &frame, FRAME_INTERVAL), "No response");
			zassert_mem_equal(frame.data, response.data, response.len);
		}
		(void)wait_own_request();
		check_completed();
	}

	check_alive();
	check_commands_free();
}

/* The response comes at a random time in the response period */
ZTEST(sub_iot_dialog, test_long_response_period)
{
	const struct frame_exchange *exchange;
	const struct frame_exchange exchanges[] = {
		{REQUEST(TRP_START | TRP_ACK, 5, 0, TC_40S, READ_UID),
		 RESPONSE(TRP_ACK, 5, 0, RETURN_UID)},
		{REQUEST(TRP_START | TRP_ACK, 5, 0, CT_MAX, READ_UID),
		 RESPONSE(TRP_ACK, 5, 0, RETURN_UID)},
	};
	struct air_frame expected;
	struct air_frame frame;

	ARRAY_FOR_EACH(exchanges, i) {
		exchange = &exchanges[i];
		send_frame(exchange->request.data, exchange->request.len);
		expected = make_frame(exchange->response.data, exchange->response.len);
		zassert_ok(k_msgq_get(&sent_frames, &frame, PERIOD_LIMIT), "No response");
		zassert_mem_equal(frame.data, expected.data, expected.len);
		k_sleep(PERIOD_LIMIT);
		check_alive();
	}
}

/* An own request waits for the end of the dialog, but not for as long as the peer asks */
ZTEST(sub_iot_dialog, test_long_listen_period)
{
	const struct frame_exchange listen = {
		REQUEST(TRP_START | TRP_TL, 5, 0, CT_MAX, RETURN_DATA)};
	struct air_frame frame;

	do_exchange(&listen);
	send_own_request(SESSION_RESP_MODE_NO);
	zassert_ok(k_msgq_get(&sent_frames, &frame, PERIOD_LIMIT), "Request not sent");
	check_completed();
	check_alive();
}

/* A response to no request of the dialog is ignored */
ZTEST(sub_iot_dialog, test_foreign_response)
{
	struct air_frame foreign;

	send_own_request(SESSION_RESP_MODE_ANY | OWN_REQUEST_UNICAST);
	foreign = wait_own_request();
	foreign.data[UNICAST_DIALOG_OFFSET + 1U] = 0xFF;
	k_msleep(1);
	acknowledge(&foreign, UNICAST_DIALOG_OFFSET);
	check_result(false);
	check_alive();
	check_commands_free();
}

/* A request of the peer triggers the dormant session: its requests are sent in the same dialog */
static void check_dormant_requests(int count)
{
	static const uint8_t body[] = {
		ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID, ACCESS_CLASS,
		PEER_UID, TRP_START | TRP_ACK, 5, 0, TC_2S, RETURN_DATA,
	};
	struct air_frame frame;

	/* Nothing was sent or completed before */
	check_silence(DIALOG_TIMEOUT);
	zassert_equal(k_msgq_num_used_get(&completions), 0U, "Request completed too early");

	send_frame(body, sizeof(body));
	zassert_ok(k_msgq_get(&sent_frames, &frame, FRAME_INTERVAL), "No response");
	zassert_equal(frame.data[UNICAST_DIALOG_OFFSET - 1U], TRP_START | TRP_TL | TRP_ACK);
	for (int i = 0; i < count; i++) {
		frame = wait_own_request();
		zassert_true(is_unicast(&frame));
	}

	for (int i = 0; i < count; i++) {
		check_completed();
	}
}

/*
 * A request to another device fails and leaves the dormant session alone: its device may only
 * listen after its own message
 */
ZTEST(sub_iot_dialog, test_request_during_dormant_session)
{
	struct air_frame request;

	send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNICAST | OWN_REQUEST_DORMANT);
	check_silence(FRAME_INTERVAL);
	send_own_request(SESSION_RESP_MODE_NO);
	check_result(false);
	check_dormant_requests(1);

	/* The session has ended */
	send_own_request(SESSION_RESP_MODE_NO);
	request = wait_own_request();
	zassert_false(is_unicast(&request));
	check_completed();
	check_alive();
	check_commands_free();
}

/* A request to the same device waits with the dormant one, also without a dormant timeout */
ZTEST(sub_iot_dialog, test_request_joining_dormant_session)
{
	send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNICAST | OWN_REQUEST_DORMANT);
	check_silence(FRAME_INTERVAL);
	send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNICAST);
	check_dormant_requests(2);

	/* A session has room for two: the third request fails, the others stay dormant */
	send_two_requests(SESSION_RESP_MODE_NO | OWN_REQUEST_UNICAST | OWN_REQUEST_DORMANT);
	check_silence(FRAME_INTERVAL);
	send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNICAST);
	check_result(false);
	check_dormant_requests(2);

	/* Without a request of the peer, both are sent at the dormant timeout */
	send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNICAST | OWN_REQUEST_DORMANT_SHORT);
	k_msleep(10);
	send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNICAST);
	check_silence(K_MSEC((DORMANT_TIMEOUT_S * MSEC_PER_SEC) - 100));
	(void)wait_own_request();
	(void)wait_own_request();
	check_completed();
	check_completed();
	check_alive();
	check_commands_free();
}

/* The response to a request of the peer announces the dormant request, which follows at once */
ZTEST(sub_iot_dialog, test_dormant_session_triggered)
{
	static const uint8_t body[] = {
		ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID, ACCESS_CLASS,
		PEER_UID, TRP_START | TRP_ACK, 5, 0, TC_2S, RETURN_DATA,
	};
	struct air_frame request;
	struct air_frame response;

	send_own_request(SESSION_RESP_MODE_ANY | OWN_REQUEST_UNICAST | OWN_REQUEST_DORMANT);
	check_silence(DIALOG_TIMEOUT);

	send_frame(body, sizeof(body));
	zassert_ok(k_msgq_get(&sent_frames, &response, FRAME_INTERVAL), "No response");
	zassert_equal(response.data[UNICAST_DIALOG_OFFSET - 1U], TRP_START | TRP_TL | TRP_ACK);
	zassert_equal(response.data[UNICAST_DIALOG_OFFSET], 5);
	zassert_ok(k_msgq_get(&sent_frames, &request, K_MSEC(200)), "Request not sent");
	zassert_true(is_unicast(&request));
	k_msleep(5);
	acknowledge(&request, UNICAST_DIALOG_OFFSET);
	check_completed();
	check_alive();
	check_commands_free();
}

/* The same when the dormant timeout passes just before the request of the peer is processed */
ZTEST(sub_iot_dialog, test_dormant_session_triggered_at_timeout)
{
	static const uint8_t with_ack[] = {
		ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID, ACCESS_CLASS,
		PEER_UID, TRP_START | TRP_TL | TRP_ACK, 5, 0, TL_8S, TC_2S, RETURN_DATA,
	};
	static const uint8_t without_ack[] = {
		ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID, ACCESS_CLASS,
		PEER_UID, TRP_START | TRP_TL, 5, 0, TL_120MS, RETURN_DATA,
	};
	const struct frame_body bodies[] = {
		{with_ack, sizeof(with_ack)},
		{without_ack, sizeof(without_ack)},
	};
	struct air_frame request;
	struct air_frame response;
	int64_t timeout;

	ARRAY_FOR_EACH(bodies, i) {
		timeout = k_uptime_get() + (DORMANT_TIMEOUT_S * MSEC_PER_SEC);
		send_own_request(SESSION_RESP_MODE_ANY | OWN_REQUEST_UNICAST |
				 OWN_REQUEST_DORMANT_SHORT);

		/* The frame takes more than 30 ms: the timeout passes before its end */
		k_sleep(K_TIMEOUT_ABS_MS(timeout - 20));
		zassert_equal(k_msgq_num_used_get(&sent_frames), 0U, "Request sent too early");
		zassert_equal(sched_post_task_prio(&busy_task, MAX_PRIORITY, INT_TO_POINTER(60)),
			      SUCCESS);
		send_frame(bodies[i].data, bodies[i].len);
		zassert_true(k_uptime_get() > (timeout + 2), "Frame ended before the timeout");

		if (i == 0U) {
			zassert_ok(k_msgq_get(&sent_frames, &response, FRAME_INTERVAL),
				   "No response");
			zassert_equal(response.data[UNICAST_DIALOG_OFFSET - 1U],
				      TRP_START | TRP_TL | TRP_ACK);
		}

		request = wait_own_request();
		zassert_true(is_unicast(&request));
		k_msleep(5);
		acknowledge(&request, UNICAST_DIALOG_OFFSET);
		check_completed();
		check_alive();
	}

	check_commands_free();
}

/* Have the peer keep its dialog going for some time, without a request to respond to */
static void extend_dialog(uint8_t trp_ctrl, int duration_ms)
{
	const struct frame_body start = REQUEST(TRP_START | TRP_TL, 5, 0, TL_8S, RETURN_DATA);
	uint8_t body[64];

	memcpy(body, start.data, start.len);
	body[DIALOG_OFFSET - 2U] = TRP_TL | trp_ctrl;
	for (int i = 0; i < (duration_ms / EXTEND_INTERVAL_MS); i++) {
		send_frame(body, start.len);
		check_silence(K_MSEC(EXTEND_INTERVAL_MS));
		body[DIALOG_OFFSET - 2U] = TRP_TL;
	}
}

/* An own request fails when the peer keeps its dialog going, and the dialog is not disturbed */
ZTEST(sub_iot_dialog, test_own_request_during_endless_dialog)
{
	const struct frame_exchange last = {REQUEST(TRP_ACK, 5, 9, TC_2S, READ_UID),
					    RESPONSE(TRP_ACK, 5, 9, RETURN_UID)};
	const struct air_frame expected = make_frame(last.response.data, last.response.len);
	struct air_frame frame;

	extend_dialog(TRP_START, EXTEND_INTERVAL_MS);
	send_own_request(SESSION_RESP_MODE_NO);
	extend_dialog(0U, SEND_DEADLINE_MS - 5000);
	zassert_equal(k_msgq_num_used_get(&completions), 0U, "Request completed too early");
	extend_dialog(0U, 3 * EXTEND_INTERVAL_MS);
	zassert_equal(k_msgq_num_used_get(&completions), 1U, "Request not completed");
	check_result(false);

	/* Without the start flag, only a device which is still in the dialog responds */
	send_own_request(SESSION_RESP_MODE_NO);
	k_msleep(10);
	send_frame(last.request.data, last.request.len);
	zassert_ok(k_msgq_get(&sent_frames, &frame, FRAME_INTERVAL), "No response");
	zassert_equal(frame.len, expected.len);
	zassert_mem_equal(frame.data, expected.data, expected.len);

	/* The dialog ends with the response, and the next request is sent */
	(void)wait_own_request();
	check_completed();
	check_alive();
	check_commands_free();
}

/* The same for a dormant session which is to be sent, because of its timeout or of the peer */
ZTEST(sub_iot_dialog, test_dormant_session_during_endless_dialog)
{
	static const uint8_t trigger[] = {
		ACCESS_CLASS, DLL_CTRL(ID_TYPE_UID), DEVICE_UID, NWL_ORIGIN_UID, ACCESS_CLASS,
		PEER_UID, TRP_TL, 5, 0, TL_8S, RETURN_DATA,
	};

	for (int i = 0; i < 2; i++) {
		send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNICAST |
				 ((i == 0) ? OWN_REQUEST_DORMANT_SHORT : OWN_REQUEST_DORMANT));
		k_msleep(10);
		/* The short timeout passes during this */
		extend_dialog(TRP_START, EXTEND_INTERVAL_MS);
		if (i == 0) {
			send_own_request(SESSION_RESP_MODE_NO | OWN_REQUEST_UNICAST);
		} else {
			send_frame(trigger, sizeof(trigger));
		}

		extend_dialog(0U, SEND_DEADLINE_MS - 5000);
		zassert_equal(k_msgq_num_used_get(&completions), 0U, "Request completed too early");
		extend_dialog(0U, 3 * EXTEND_INTERVAL_MS);
		zassert_equal(k_msgq_num_used_get(&completions), (i == 0) ? 2U : 1U,
			      "Request not completed");
		check_result(false);
		k_msgq_purge(&completions);
		check_alive();
	}

	check_commands_free();
}

/* The deadline is for the first request only: the session goes on after it once that was sent */
ZTEST(sub_iot_dialog, test_session_after_send_deadline)
{
	struct air_frame request;

	extend_dialog(TRP_START, EXTEND_INTERVAL_MS);
	send_two_requests(SESSION_RESP_MODE_ANY);
	/* The dialog ends at most 3 s later, and the response period takes longer than the rest */
	extend_dialog(0U, SEND_DEADLINE_MS - 5000);
	(void)wait_own_request();
	request = wait_own_request();
	k_msleep(1000);
	zassert_equal(k_msgq_num_used_get(&completions), 0U, "Requests completed too early");
	acknowledge(&request, DIALOG_OFFSET);
	check_result(false);
	check_result(true);
	check_alive();
	check_commands_free();
}

/* The application can still respond to the peer when the deadline of an own request passes */
ZTEST(sub_iot_dialog, test_send_deadline_while_waiting_for_application)
{
	const struct frame_exchange last = {
		REQUEST(TRP_ACK, 5, 1, TL_8S, FORWARD_SILENT, READ_UID),
		RESPONSE(TRP_ACK, 5, 1, RETURN_DATA)};
	const struct frame_exchange listen = {
		REQUEST(TRP_TL | TRP_ACK, 5, 1, TL_31S, TL_8S, FORWARD_SILENT, READ_UID),
		RESPONSE(TRP_TL | TRP_ACK, 5, 1, TL_31S, RETURN_DATA)};
	const struct frame_exchange next = {REQUEST(TRP_ACK, 5, 2, TC_2S, READ_UID),
					    RESPONSE(TRP_ACK, 5, 2, RETURN_UID)};
	const struct frame_exchange *exchange;
	struct air_frame expected;
	struct air_frame frame;
	static error_t err;

	for (int i = 0; i < 2; i++) {
		exchange = (i == 0) ? &last : &listen;
		extend_dialog(TRP_START, EXTEND_INTERVAL_MS);
		send_own_request(SESSION_RESP_MODE_NO);
		/* The deadline passes in the response period of the next request */
		extend_dialog(0U, SEND_DEADLINE_MS - 3000);
		send_frame(exchange->request.data, exchange->request.len);
		check_silence(K_SECONDS(4));
		zassert_equal(k_msgq_num_used_get(&completions), 0U, "Request completed too early");

		err = FAIL;
		zassert_equal(sched_post_task_prio(&application_response_task, MAX_PRIORITY, &err),
			      SUCCESS);
		zassert_ok(k_msgq_get(&sent_frames, &frame, DIALOG_TIMEOUT), "No response");
		zassert_equal(err, SUCCESS, "Response refused");
		expected = make_frame(exchange->response.data, exchange->response.len);
		zassert_equal(frame.len, expected.len);
		zassert_mem_equal(frame.data, expected.data, expected.len);

		if (i == 0) {
			/* The dialog ends with the response: the request can be sent after all */
			(void)wait_own_request();
			check_completed();
		} else {
			/* The dialog goes on */
			k_msleep(10);
			zassert_equal(k_msgq_num_used_get(&completions), 1U, "Not completed");
			check_result(false);
			/* After the response period */
			k_sleep(DIALOG_TIMEOUT);
			do_exchange(&next);
		}

		check_alive();
	}

	check_commands_free();
}

/* A response which the network layer refuses ends the transaction, and not the last one */
ZTEST(sub_iot_dialog, test_response_refused)
{
	const struct frame_exchange exchanges[] = {
		{COMMAND(RETURN_DATA)},
		{COMMAND(READ_UID)},
		{REQUEST(TRP_START | TRP_TL | TRP_ACK, 5, 0, TL_8S, TC_2S, RETURN_DATA)},
		{REQUEST(TRP_START | TRP_TL | TRP_ACK, 5, 0, TL_8S, TC_2S, READ_UID)},
	};

	ARRAY_FOR_EACH(exchanges, i) {
		nwl_failures = 1;
		do_exchange(&exchanges[i]);
		zassert_equal(nwl_failures, 0, "Response %zu not refused", i);
		check_alive();
	}

	check_commands_free();
}

/* The device starts to scan while the application still has to answer, and gets other requests */
ZTEST(sub_iot_dialog, test_request_while_waiting_for_application)
{
	const struct frame_exchange forward = {
		REQUEST(TRP_START | TRP_ACK, 5, 0, TL_8S, FORWARD_SILENT, READ_UID)};
	const struct frame_exchange dropped = {COMMAND(READ_UID)};

	send_frame(forward.request.data, forward.request.len);
	k_msleep(50);
	set_access_class(SCAN_ACCESS_CLASS);
	k_msleep(10);
	set_access_class(ACCESS_CLASS);
	k_msleep(10);
	do_exchange(&dropped);
	check_alive();
}

/* The device stops while the application still has to answer */
ZTEST(sub_iot_dialog, test_interface_stop_while_waiting_for_application)
{
	const struct frame_exchange forward = {
		REQUEST(TRP_START | TRP_ACK, 5, 0, TL_8S, FORWARD_SILENT, READ_UID)};
	const struct frame_exchange not_acknowledged = {REQUEST(TRP_START, 6, 0, RETURN_DATA)};

	for (unsigned int i = 0U; i < (CONFIG_SUB_IOT_D7AP_PACKET_QUEUE_SIZE + 1U); i++) {
		send_frame(forward.request.data, forward.request.len);
		k_msleep(50);
		control_itf(ITF_STOP, ALP_ITF_ID_D7ASP);
		control_itf(ITF_START, ALP_ITF_ID_D7ASP);
		k_msleep(50);
		do_exchange(&not_acknowledged);
	}

	check_alive();
}

/* When the preferred gateway does not answer anymore, the next request is for all of them */
ZTEST(sub_iot_dialog, test_preferred_gateway_lost)
{
	struct air_frame request;

	send_own_request(SESSION_RESP_MODE_PREFERRED);
	request = wait_own_request();
	zassert_false(is_unicast(&request));
	k_msleep(5);
	acknowledge(&request, DIALOG_OFFSET);
	check_completed();
	k_sleep(FRAME_INTERVAL);

	send_two_requests(SESSION_RESP_MODE_PREFERRED);
	request = wait_own_request();
	zassert_true(is_unicast(&request), "The preferred gateway is not used");
	request = wait_own_request();
	zassert_false(is_unicast(&request), "Sent to the gateway which did not answer");
	k_msleep(5);
	acknowledge(&request, DIALOG_OFFSET);
	k_sleep(DIALOG_TIMEOUT);

	/* The gateway which answered is the preferred one again */
	send_own_request(SESSION_RESP_MODE_PREFERRED);
	request = wait_own_request();
	zassert_true(is_unicast(&request), "The preferred gateway is not used");
	k_msleep(5);
	acknowledge(&request, UNICAST_DIALOG_OFFSET);
	k_sleep(FRAME_INTERVAL);

	check_alive();
	check_commands_free();
}

/* Refused, instead of an assertion */
ZTEST(sub_iot_dialog, test_contradictory_request)
{
	static error_t err;

	err = SUCCESS;
	zassert_equal(sched_post_task_prio(&contradictory_request_task, MAX_PRIORITY, &err),
		      SUCCESS);
	k_msleep(10);
	zassert_equal(err, EINVAL);
	check_alive();
}

#ifdef CONFIG_SUB_IOT_D7AP_ENGINEERING_MODE
static void set_engineering_mode(engineering_mode_t mode, uint8_t timeout)
{
	zassert_equal(sched_post_task_prio(&engineering_mode_task, MAX_PRIORITY,
					   UINT_TO_POINTER((mode << 8) | timeout)),
		      SUCCESS);
}

/* The device answers again after each mode with an end */
ZTEST(sub_iot_dialog, test_engineering_mode_end)
{
	static const struct {
		engineering_mode_t mode;
		uint8_t timeout;
	} modes[] = {
		{EM_CONTINUOUS_TX, 1}, {EM_TRANSIENT_TX, 1}, {EM_PER_TX, 0}, {EM_PER_TX, 1},
		{EM_CONTINUOUS_STANDBY, 1},
	};

	ARRAY_FOR_EACH(modes, i) {
		TC_PRINT("Mode %d\n", modes[i].mode);
		set_engineering_mode(modes[i].mode, modes[i].timeout);
		k_sleep(K_SECONDS(10));
		k_msgq_purge(&sent_frames);
		check_alive();
	}
}

/* The device counts the packets of the test, and ignores other frames */
ZTEST(sub_iot_dialog, test_engineering_mode_reception)
{
	static const uint8_t packet_5[] = {5, 0, 0, 1, 2, 3, 4};
	static const uint8_t packet_3[] = {3, 0, 0, 1, 2, 3, 4};
	const struct frame_exchange other = {COMMAND(READ_UID)};

	set_engineering_mode(EM_PER_RX, 0U);
	k_msleep(100);
	/* Only a length and a CRC, the same packet twice, and an earlier one */
	send_frame(packet_5, 0U);
	send_frame(packet_5, sizeof(packet_5));
	send_frame(packet_5, sizeof(packet_5));
	send_frame(packet_3, sizeof(packet_3));
	send_frame(long_frame, sizeof(long_frame));
	do_exchange(&other);

	/* One packet, which ends the mode */
	set_engineering_mode(EM_PER_TX, 0U);
	k_sleep(FRAME_INTERVAL);
	k_msgq_purge(&sent_frames);
	check_alive();
}

/* A mode starts while a request is sent, or waits for its response: the request still ends */
ZTEST(sub_iot_dialog, test_engineering_mode_during_request)
{
	bool success;

	for (unsigned int delay_ms = 440U; delay_ms < 500U; delay_ms += 6U) {
		set_engineering_mode(EM_PER_TX, 0U);
		k_msleep(delay_ms);
		send_own_request(SESSION_RESP_MODE_ANY);
		zassert_ok(k_msgq_get(&completions, &success, DIALOG_TIMEOUT),
			   "Request not completed after %u ms", delay_ms);
		k_sleep(FRAME_INTERVAL);
	}

	k_msgq_purge(&sent_frames);
	check_alive();
}
#endif /* CONFIG_SUB_IOT_D7AP_ENGINEERING_MODE */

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
	rx_failures = 0;
	tx_failures = 0;
	nwl_failures = 0;
	rx_before_tx = false;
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
