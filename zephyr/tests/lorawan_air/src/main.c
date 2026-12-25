/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ALP over the LoRaWAN interface of Sub-IoT, on the native LoRaWAN stack and the emulated
 * SX1276. The test plays the gateway and the network server: it receives the LoRa packets the
 * device puts on air, and answers in its receive windows. Its frames and keys follow the
 * LoRaWAN 1.0.x specification, and share no code with the LoRaWAN stack.
 */

#include <errno.h>
#include <string.h>

#include <psa/crypto.h>

#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/lora/sx127x_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#include "alp.h"
#include "alp_layer.h"
#include "bootstrap.h"
#include "d7ap_fs.h"
#include "errors.h"
#include "lorawan_stack.h"
#include "scheduler.h"

#define UPLINK_PORT   2U
#define DOWNLINK_PORT 7U

/* Longer than a join attempt, or a transmission of an uplink, and the delay to the next one */
#define TIMEOUT K_SECONDS(60)

/* Longer than all the attempts of a join or of an uplink that is not answered */
#define IDLE_TIME K_SECONDS(60)

/* LoRaWAN frames */
#define EUI_SIZE         8U
#define KEY_SIZE         16U
#define BLOCK_SIZE       16U
#define MIC_SIZE         4U
#define FHDR_SIZE        7U /* Without FOpts */
#define JOIN_REQ_SIZE    23U
#define JOIN_ACCEPT_SIZE 17U /* Without CFList */
#define CFLIST_SIZE      16U
#define MAX_PAYLOAD_SIZE 64U

#define MHDR_JOIN_REQUEST     0x00U
#define MHDR_JOIN_ACCEPT      0x20U
#define MHDR_UNCONFIRMED_UP   0x40U
#define MHDR_UNCONFIRMED_DOWN 0x60U
#define MHDR_CONFIRMED_UP     0x80U

#define FCTRL_ACK BIT(5)
#define FCTRL_ADR BIT(7)

#define DIR_UP   0U
#define DIR_DOWN 1U

/* Network parameters, sent to the device in the Join-Accept */
#define NET_ID              0x000013U
#define DEV_ADDR            0x26011F3CU
#define RECEIVE_DELAY1_S    2U
#define JOIN_ACCEPT_DELAY_S 5U

/* EU868 */
#define DEFAULT_CHANNEL_COUNT 3U
#define RX2_FREQ_HZ           869525000U
#define MAX_SPREADING_FACTOR  12U

#define GATEWAY_ID       1U
#define GATEWAY_RSSI_DBM -80

/* Sync word of the public LoRaWAN networks */
#define PUBLIC_SYNC_WORD 0x34U

struct cmd_completion {
	uint8_t tag_id;
	bool success;
};

struct stack_call {
	int (*fn)(void *arg);
	void *arg;
	int result;
};

enum rx_window {
	RX1,
	RX2,
};

/* LoRa packet sent by the device */
struct air_frame {
	int64_t end_ticks;
	uint32_t freq_hz;
	struct sx127x_emul_lora_params params;
	uint8_t len;
	uint8_t data[UINT8_MAX];
};

/* Content of a data uplink */
struct data_uplink {
	struct air_frame frame;
	uint8_t mhdr;
	uint8_t fctrl;
	uint16_t fcnt;
	uint8_t port;
	uint8_t len;
	uint8_t payload[MAX_PAYLOAD_SIZE];
};

K_MSGQ_DEFINE(completions, sizeof(struct cmd_completion), 8, 4);
K_MSGQ_DEFINE(air_frames, sizeof(struct air_frame), 4, 8);
static K_SEM_DEFINE(stack_ready, 0, 1);
static K_SEM_DEFINE(call_done, 0, 1);

static const struct emul *const radio_emul = EMUL_DT_GET(DT_ALIAS(lora0));

static alp_init_args_t alp_init_args;
static alp_interface_status_t last_itf_status;

/*
 * LoRaWAN keys file: join EUI, most significant byte first, and AppKey. The first byte of each
 * changes for each test, which makes the device join again.
 */
static uint8_t keys_file[USER_FILE_LORAWAN_KEYS_SIZE] = {
	0x00, 0xB3, 0xD5, 0x7E, 0xD0, 0x01, 0x23, 0x45, 0x00, 0x7E, 0x15, 0x16,
	0x28, 0xAE, 0xD2, 0xA6, 0xAB, 0xF7, 0x97, 0x67, 0x43, 0x89, 0xCF, 0x4F,
};
static const uint8_t *const join_eui = keys_file;
static const uint8_t *const app_key = &keys_file[EUI_SIZE];

/* Session of the device on the network server */
static uint8_t nwk_skey[KEY_SIZE];
static uint8_t app_skey[KEY_SIZE];
static uint16_t fcnt_down;
static uint8_t rx1_dr_offset;
static uint8_t rx2_data_rate;
static size_t channel_count;

/* The AppNonce never repeats for a device */
static uint32_t app_nonce = 0xA1B2C3U;

/* Default channels of EU868, then those the CFList of a Join-Accept adds */
static const uint32_t channels_hz[] = {
	868100000U, 868300000U, 868500000U, 867100000U,
	867300000U, 867500000U, 867700000U, 867900000U,
};

/* Data of the forwarded command: more than an AES block, to check the block counter */
static const uint8_t file_data[] = {
	0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
	0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10,
};

/* The same command as in FRMPayload: return file data, file 0x40, offset 0, 20 bytes */
static const uint8_t file_data_alp[] = {
	0x20, 0x40, 0x00, 0x14, 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03, 0x04,
	0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10,
};

/* The LoRaWAN stack reports that no payload fits */
static bool no_room;

void __real_lorawan_get_payload_sizes(uint8_t *max_next_payload_size, uint8_t *max_payload_size);

void __wrap_lorawan_get_payload_sizes(uint8_t *max_next_payload_size, uint8_t *max_payload_size)
{
	__real_lorawan_get_payload_sizes(max_next_payload_size, max_payload_size);
	if (no_room) {
		*max_next_payload_size = 0U;
		*max_payload_size = 0U;
	}
}

/* Device side: ALP commands on the Sub-IoT stack */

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

static int read_uid(void *arg)
{
	uint32_t length = D7A_FILE_UID_SIZE;

	return d7ap_fs_read_file(D7A_FILE_UID_FILE_ID, 0, arg, &length, ROOT_AUTH);
}

static int write_keys(void *arg)
{
	ARG_UNUSED(arg);

	return d7ap_fs_write_file(USER_FILE_LORAWAN_KEYS_FILE_ID, 0, keys_file, sizeof(keys_file),
				  ROOT_AUTH);
}

struct forward_call {
	lorawan_session_config_otaa_t config;
	const uint8_t *data;
	uint8_t size;
	uint8_t tag_id;
};

static int forward_file_data(void *arg)
{
	struct forward_call *call = arg;
	alp_interface_config_lorawan_otaa_t config = {
		.itf_id = ALP_ITF_ID_LORAWAN_OTAA,
		.lorawan_session_config_otaa = call->config,
	};
	alp_command_t *command = alp_layer_command_alloc(true, true);

	if (command == NULL) {
		return -ENOMEM;
	}

	if (!alp_append_forward_action(command, (alp_interface_config_t *)&config,
				       sizeof(config.lorawan_session_config_otaa)) ||
	    !alp_append_return_file_data_action(command, 0x40, 0, call->size,
						(uint8_t *)call->data)) {
		alp_layer_command_free(command);
		return -ENOSPC;
	}

	/* check_completion() needs the status of this command */
	memset(&last_itf_status, 0, sizeof(last_itf_status));
	call->tag_id = command->tag_id;
	(void)alp_layer_process(command);

	return 0;
}

/* Forward file data to the LoRaWAN interface, return the tag of the command */
static uint8_t forward_data(const uint8_t *data, uint8_t size, uint8_t data_rate, bool request_ack,
			    bool adr_enabled)
{
	struct forward_call call = {
		.data = data,
		.size = size,
		.config.request_ack = request_ack,
		.config.adr_enabled = adr_enabled,
		.config.application_port = UPLINK_PORT,
		.config.data_rate = data_rate,
	};

	run_on_stack(forward_file_data, &call);

	return call.tag_id;
}

static uint8_t forward(uint8_t data_rate, bool request_ack, bool adr_enabled)
{
	return forward_data(file_data, sizeof(file_data), data_rate, request_ack, adr_enabled);
}

static void check_completion(uint8_t tag_id, bool success, lorawan_stack_status_t status,
			     uint8_t attempts)
{
	const lorawan_session_result_t *result =
		(const lorawan_session_result_t *)last_itf_status.itf_status;
	struct cmd_completion completion;

	zassert_ok(k_msgq_get(&completions, &completion, TIMEOUT), "Command not completed");
	zassert_equal(completion.tag_id, tag_id);
	zassert_equal(completion.success, success);
	zassert_equal(last_itf_status.itf_id, ALP_ITF_ID_LORAWAN_OTAA);
	zassert_equal(result->error_state, status, "Status %u", result->error_state);
	zassert_equal(result->attempts, attempts, "%u attempts", result->attempts);
}

/* Network side: cryptography of the LoRaWAN specification */

static psa_key_id_t import_key(const uint8_t *key, psa_key_usage_t usage, psa_algorithm_t alg)
{
	psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
	psa_key_id_t id = PSA_KEY_ID_NULL;

	psa_set_key_type(&attr, PSA_KEY_TYPE_AES);
	psa_set_key_bits(&attr, 128);
	psa_set_key_usage_flags(&attr, usage);
	psa_set_key_algorithm(&attr, alg);
	zassert_equal(psa_import_key(&attr, key, KEY_SIZE, &id), PSA_SUCCESS);

	return id;
}

static void aes_encrypt(const uint8_t *key, const uint8_t *in, uint8_t *out)
{
	psa_key_id_t id = import_key(key, PSA_KEY_USAGE_ENCRYPT, PSA_ALG_ECB_NO_PADDING);
	size_t len;

	zassert_equal(psa_cipher_encrypt(id, PSA_ALG_ECB_NO_PADDING, in, BLOCK_SIZE, out,
					 BLOCK_SIZE, &len),
		      PSA_SUCCESS);
	zassert_equal(psa_destroy_key(id), PSA_SUCCESS);
}

static void aes_decrypt(const uint8_t *key, const uint8_t *in, uint8_t *out)
{
	psa_key_id_t id = import_key(key, PSA_KEY_USAGE_DECRYPT, PSA_ALG_ECB_NO_PADDING);
	size_t len;

	zassert_equal(psa_cipher_decrypt(id, PSA_ALG_ECB_NO_PADDING, in, BLOCK_SIZE, out,
					 BLOCK_SIZE, &len),
		      PSA_SUCCESS);
	zassert_equal(psa_destroy_key(id), PSA_SUCCESS);
}

/* The MIC is the first 4 bytes of the AES-CMAC */
static void compute_mic(const uint8_t *key, const uint8_t *msg, size_t msg_len, uint8_t *mic)
{
	psa_key_id_t id = import_key(key, PSA_KEY_USAGE_SIGN_MESSAGE, PSA_ALG_CMAC);
	uint8_t cmac[BLOCK_SIZE];
	size_t len;

	zassert_equal(psa_mac_compute(id, PSA_ALG_CMAC, msg, msg_len, cmac, sizeof(cmac), &len),
		      PSA_SUCCESS);
	zassert_equal(psa_destroy_key(id), PSA_SUCCESS);
	memcpy(mic, cmac, MIC_SIZE);
}

/* Fields common to the blocks A and B0, from the type to the frame counter */
static void data_block(uint8_t *block, uint8_t type, uint8_t dir, uint16_t fcnt)
{
	memset(block, 0, BLOCK_SIZE);
	block[0] = type;
	block[5] = dir;
	sys_put_le32(DEV_ADDR, &block[6]);
	sys_put_le32(fcnt, &block[10]);
}

static void compute_data_mic(uint8_t dir, uint16_t fcnt, const uint8_t *msg, size_t len,
			     uint8_t *mic)
{
	uint8_t input[BLOCK_SIZE + UINT8_MAX];

	data_block(input, 0x49, dir, fcnt);
	input[15] = (uint8_t)len;
	memcpy(&input[BLOCK_SIZE], msg, len);
	compute_mic(nwk_skey, input, BLOCK_SIZE + len, mic);
}

/* Encryption and decryption of the FRMPayload of an application port */
static void crypt_payload(uint8_t dir, uint16_t fcnt, uint8_t *payload, size_t len)
{
	uint8_t a[BLOCK_SIZE];
	uint8_t s[BLOCK_SIZE];

	data_block(a, 0x01, dir, fcnt);
	for (size_t i = 0; i < len; i++) {
		if ((i % BLOCK_SIZE) == 0U) {
			a[15]++;
			aes_encrypt(app_skey, a, s);
		}
		payload[i] ^= s[i % BLOCK_SIZE];
	}
}

/* Network side: gateway */

/* Called by the emulator when the device starts to send a packet */
static void device_transmits(const struct emul *target, uint32_t freq_hz,
			     const struct sx127x_emul_lora_params *params, const uint8_t *data,
			     size_t len, void *user_data)
{
	static struct air_frame frame;

	ARG_UNUSED(target);
	ARG_UNUSED(user_data);

	frame.end_ticks =
		k_uptime_ticks() + k_ns_to_ticks_ceil64(sx127x_emul_lora_airtime_ns(params, len));
	frame.freq_hz = freq_hz;
	frame.params = *params;
	frame.len = (uint8_t)len;
	memcpy(frame.data, data, len);
	(void)k_msgq_put(&air_frames, &frame, K_NO_WAIT);
}

/* Index in channels_hz, or its size if the frequency is not there */
static size_t find_channel(uint32_t freq_hz)
{
	size_t i;

	for (i = 0U; i < ARRAY_SIZE(channels_hz); i++) {
		if (IN_RANGE(freq_hz, channels_hz[i] - 100U, channels_hz[i] + 100U)) {
			break;
		}
	}

	return i;
}

/* Wait for a packet of the device, and check that a LoRaWAN gateway receives it */
static void receive_frame(struct air_frame *frame)
{
	zassert_ok(k_msgq_get(&air_frames, frame, TIMEOUT), "Nothing sent");

	zassert_true(find_channel(frame->freq_hz) < channel_count, "Sent at %u Hz", frame->freq_hz);
	zassert_equal(frame->params.bandwidth_hz, 125000U);
	zassert_equal(frame->params.coding_rate, 1U);
	zassert_equal(frame->params.sync_word, PUBLIC_SYNC_WORD);
	zassert_equal(frame->params.preamble_len, 8U);
	zassert_equal(frame->params.low_data_rate_optimize, frame->params.spreading_factor >= 11U);
	zassert_true(frame->params.crc);
	zassert_false(frame->params.implicit_header);
	zassert_false(frame->params.iq_inverted);
}

/* EU868 data rates DR0 to DR5 are SF12 to SF7, at 125 kHz */
static void check_data_rate(const struct air_frame *frame, uint8_t data_rate)
{
	zassert_equal(frame->params.spreading_factor, MAX_SPREADING_FACTOR - data_rate,
		      "SF%u at DR%u", frame->params.spreading_factor, data_rate);
}

static void check_nothing_sent(k_timeout_t timeout)
{
	struct air_frame frame;

	zassert_not_equal(k_msgq_get(&air_frames, &frame, timeout), 0, "Unexpected packet");
}

/*
 * Send a packet in a receive window. RX1 opens a delay after the end of the uplink, on its channel
 * and at its data rate less an offset. RX2 opens one second later, on a channel of its own.
 */
static void send_in_window(const struct air_frame *uplink, enum rx_window window, uint32_t delay_s,
			   const uint8_t *data, size_t len)
{
	struct sx127x_emul_lora_params params = uplink->params;
	uint32_t freq_hz = uplink->freq_hz;

	if (window == RX1) {
		params.spreading_factor =
			MIN(params.spreading_factor + rx1_dr_offset, MAX_SPREADING_FACTOR);
	} else {
		params.spreading_factor = MAX_SPREADING_FACTOR - rx2_data_rate;
		freq_hz = RX2_FREQ_HZ;
		delay_s++;
	}
	params.low_data_rate_optimize = params.spreading_factor >= 11U;
	params.iq_inverted = true;
	params.crc = false;

	k_sleep(K_TIMEOUT_ABS_TICKS(uplink->end_ticks + k_sec_to_ticks_ceil64(delay_s)));
	zassert_ok(sx127x_emul_air_receive_lora(radio_emul, GATEWAY_ID, freq_hz, &params, data, len,
						GATEWAY_RSSI_DBM));
}

/* Network side: network server */

/* Receive a Join-Request, and return its DevNonce */
static uint16_t receive_join_request(struct air_frame *frame)
{
	uint8_t uid[D7A_FILE_UID_SIZE];
	uint8_t eui[EUI_SIZE];
	uint8_t mic[MIC_SIZE];

	run_on_stack(read_uid, uid);

	receive_frame(frame);
	/*
	 * The configured data rate is not the one of the join. The native LoRaWAN stack always uses
	 * DR0, the LoRaWAN stack of Sub-IoT changes it from one EU868 request to the next.
	 */
	check_data_rate(frame, 0U);
	zassert_equal(frame->len, JOIN_REQ_SIZE);
	zassert_equal(frame->data[0], MHDR_JOIN_REQUEST);

	/* The files hold the EUIs most significant byte first, they are sent in reverse order */
	sys_memcpy_swap(eui, join_eui, EUI_SIZE);
	zassert_mem_equal(&frame->data[1], eui, EUI_SIZE, "Wrong JoinEUI");
	sys_memcpy_swap(eui, uid, EUI_SIZE);
	zassert_true(memcmp(eui, uid, EUI_SIZE) != 0, "UID with no byte order");
	zassert_mem_equal(&frame->data[9], eui, EUI_SIZE, "Wrong DevEUI");

	compute_mic(app_key, frame->data, JOIN_REQ_SIZE - MIC_SIZE, mic);
	zassert_mem_equal(&frame->data[JOIN_REQ_SIZE - MIC_SIZE], mic, MIC_SIZE, "Wrong MIC");

	return sys_get_le16(&frame->data[17]);
}

/*
 * Answer a Join-Request, and derive the session keys. The settings are the RX1 data rate offset
 * and the RX2 data rate of the session, and whether a CFList adds channels.
 */
static void send_join_accept(const struct air_frame *request, uint16_t dev_nonce, uint8_t dr_offset,
			     uint8_t rx2_dr, bool cflist)
{
	size_t len = JOIN_ACCEPT_SIZE + (cflist ? CFLIST_SIZE : 0U);
	uint8_t plain[JOIN_ACCEPT_SIZE + CFLIST_SIZE] = {MHDR_JOIN_ACCEPT};
	uint8_t accept[JOIN_ACCEPT_SIZE + CFLIST_SIZE] = {MHDR_JOIN_ACCEPT};
	uint8_t block[BLOCK_SIZE] = {0};

	app_nonce++;
	sys_put_le24(app_nonce, &plain[1]);
	sys_put_le24(NET_ID, &plain[4]);
	sys_put_le32(DEV_ADDR, &plain[7]);
	plain[11] = (uint8_t)((dr_offset << 4) | rx2_dr);
	plain[12] = RECEIVE_DELAY1_S;
	if (cflist) {
		/* Frequencies in units of 100 Hz, the last byte is the type of the list: 0 */
		for (size_t i = DEFAULT_CHANNEL_COUNT; i < ARRAY_SIZE(channels_hz); i++) {
			sys_put_le24(channels_hz[i] / 100U,
				     &plain[13U + (3U * (i - DEFAULT_CHANNEL_COUNT))]);
		}
	}
	compute_mic(app_key, plain, len - MIC_SIZE, &plain[len - MIC_SIZE]);

	/* Encrypted with the AES decryption: the device only needs the encryption */
	for (size_t i = 1U; i < len; i += BLOCK_SIZE) {
		aes_decrypt(app_key, &plain[i], &accept[i]);
	}

	block[0] = 0x01;
	sys_put_le24(app_nonce, &block[1]);
	sys_put_le24(NET_ID, &block[4]);
	sys_put_le16(dev_nonce, &block[7]);
	aes_encrypt(app_key, block, nwk_skey);
	block[0] = 0x02;
	aes_encrypt(app_key, block, app_skey);

	send_in_window(request, RX1, JOIN_ACCEPT_DELAY_S, accept, len);

	fcnt_down = 0U;
	rx1_dr_offset = dr_offset;
	rx2_data_rate = rx2_dr;
	channel_count = cflist ? ARRAY_SIZE(channels_hz) : DEFAULT_CHANNEL_COUNT;
}

/* Receive a data uplink with a payload and no MAC command, and decrypt it */
static void receive_uplink(struct data_uplink *uplink)
{
	const uint8_t *data = uplink->frame.data;
	uint8_t mic[MIC_SIZE];
	size_t msg_len;

	receive_frame(&uplink->frame);
	zassert_true(uplink->frame.len > 1U + FHDR_SIZE + 1U + MIC_SIZE, "No payload");
	msg_len = uplink->frame.len - MIC_SIZE;

	uplink->mhdr = data[0];
	zassert_equal(sys_get_le32(&data[1]), DEV_ADDR);
	uplink->fctrl = data[5];
	zassert_equal(uplink->fctrl & BIT_MASK(4), 0U, "Unexpected FOpts");
	uplink->fcnt = sys_get_le16(&data[6]);
	uplink->port = data[8];
	uplink->len = (uint8_t)(msg_len - 9U);
	zassert_true(uplink->len <= sizeof(uplink->payload));

	compute_data_mic(DIR_UP, uplink->fcnt, data, msg_len, mic);
	zassert_mem_equal(&data[msg_len], mic, MIC_SIZE, "Wrong MIC");

	memcpy(uplink->payload, &data[9], uplink->len);
	crypt_payload(DIR_UP, uplink->fcnt, uplink->payload, uplink->len);
}

/* Receive the uplink of forward() */
static void receive_file_data(struct data_uplink *uplink, uint8_t mhdr, uint8_t fctrl,
			      uint16_t fcnt)
{
	receive_uplink(uplink);
	zassert_equal(uplink->mhdr, mhdr, "MHDR 0x%02x", uplink->mhdr);
	zassert_equal(uplink->fctrl, fctrl, "FCtrl 0x%02x", uplink->fctrl);
	zassert_equal(uplink->fcnt, fcnt, "FCnt %u", uplink->fcnt);
	zassert_equal(uplink->port, UPLINK_PORT);
	zassert_equal(uplink->len, sizeof(file_data_alp));
	zassert_mem_equal(uplink->payload, file_data_alp, sizeof(file_data_alp));
}

/* Send an unconfirmed downlink, without FPort and FRMPayload if payload is NULL */
static void send_downlink(const struct air_frame *uplink, enum rx_window window, uint8_t fctrl,
			  uint8_t port, const uint8_t *payload, size_t len)
{
	uint8_t frame[1U + FHDR_SIZE + 1U + MAX_PAYLOAD_SIZE + MIC_SIZE];
	size_t msg_len = 1U + FHDR_SIZE;

	frame[0] = MHDR_UNCONFIRMED_DOWN;
	sys_put_le32(DEV_ADDR, &frame[1]);
	frame[5] = fctrl;
	sys_put_le16(fcnt_down, &frame[6]);
	if (payload != NULL) {
		zassert_true(len <= MAX_PAYLOAD_SIZE);
		frame[8] = port;
		memcpy(&frame[9], payload, len);
		crypt_payload(DIR_DOWN, fcnt_down, &frame[9], len);
		msg_len += 1U + len;
	}
	compute_data_mic(DIR_DOWN, fcnt_down, frame, msg_len, &frame[msg_len]);
	fcnt_down++;

	send_in_window(uplink, window, RECEIVE_DELAY1_S, frame, msg_len + MIC_SIZE);
}

static void send_ack(const struct air_frame *uplink, enum rx_window window)
{
	send_downlink(uplink, window, FCTRL_ACK, 0U, NULL, 0U);
}

/* The first command forwarded to the interface joins the network but is not sent */
static void join_network(uint8_t data_rate, bool adr_enabled)
{
	uint8_t tag_id = forward(data_rate, false, adr_enabled);
	struct air_frame request;
	uint16_t dev_nonce;

	dev_nonce = receive_join_request(&request);
	send_join_accept(&request, dev_nonce, 0U, 0U, false);
	check_completion(tag_id, false, LORAWAN_STACK_JOINED, 0U);
}

ZTEST(sub_iot_lorawan_air, test_join)
{
	uint8_t tag_id = forward(0U, false, false);
	struct cmd_completion completion;
	struct air_frame request;
	uint16_t first_nonce;
	uint16_t dev_nonce;

	first_nonce = receive_join_request(&request);

	/*
	 * A network server ignores a DevNonce it knows. The nonces are random, and two of them are
	 * equal once in 65536 times: the entropy source of native_sim has a fixed seed, so either
	 * all the runs of a build pass or none does.
	 */
	dev_nonce = receive_join_request(&request);
	zassert_not_equal(dev_nonce, first_nonce, "DevNonce used twice");
	zassert_not_equal(k_msgq_get(&completions, &completion, K_NO_WAIT), 0,
			  "Command completed while joining");

	send_join_accept(&request, dev_nonce, 0U, 0U, false);
	check_completion(tag_id, false, LORAWAN_STACK_JOINED, 0U);
	check_nothing_sent(K_SECONDS(30));
}

/* RX1 data rate offset, RX2 data rate and channels of the Join-Accept */
ZTEST(sub_iot_lorawan_air, test_join_settings)
{
	static struct data_uplink uplink;
	uint8_t tag_id = forward(5U, false, false);
	size_t added_channel_count = 0U;
	struct air_frame request;
	uint16_t dev_nonce;

	dev_nonce = receive_join_request(&request);
	send_join_accept(&request, dev_nonce, 1U, 3U, true);
	check_completion(tag_id, false, LORAWAN_STACK_JOINED, 0U);

	/* The channels are random: 16 uplinks on the 3 default ones out of 8 are very unlikely */
	for (uint16_t fcnt = 0U; fcnt < 16U; fcnt++) {
		tag_id = forward(5U, true, false);
		receive_file_data(&uplink, MHDR_CONFIRMED_UP, 0U, fcnt);
		check_data_rate(&uplink.frame, 5U);
		if (find_channel(uplink.frame.freq_hz) >= DEFAULT_CHANNEL_COUNT) {
			added_channel_count++;
		}
		send_ack(&uplink.frame, ((fcnt % 2U) == 0U) ? RX1 : RX2);
		check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 1U);
	}

	zassert_true(added_channel_count > 0U, "Channels of the CFList not used");
}

/*
 * RX2 is not used after DR0 and DR1, nor for the Join-Accept: the RX1 window of the native LoRaWAN
 * stack lasts as long as the longest packet, and at these data rates RX2 opens too late.
 */
ZTEST(sub_iot_lorawan_air, test_confirmed_uplink)
{
	static const struct {
		uint8_t data_rate;
		enum rx_window window;
	} rounds[] = {
		{0U, RX1},
		{5U, RX1},
		{5U, RX2},
		{2U, RX2},
	};
	static struct data_uplink uplink;

	join_network(0U, false);

	for (uint16_t fcnt = 0U; fcnt < ARRAY_SIZE(rounds); fcnt++) {
		uint8_t tag_id = forward(rounds[fcnt].data_rate, true, false);

		receive_file_data(&uplink, MHDR_CONFIRMED_UP, 0U, fcnt);
		check_data_rate(&uplink.frame, rounds[fcnt].data_rate);
		send_ack(&uplink.frame, rounds[fcnt].window);
		check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 1U);
	}

	check_nothing_sent(K_SECONDS(30));
}

/* A downlink is executed as an ALP command, its tag request asks for a response */
ZTEST(sub_iot_lorawan_air, test_downlink_response)
{
	/* Tag request 0x5A with EOP, read file data with response: UID file, offset 0, 8 bytes */
	static const uint8_t read_uid_alp[] = {0xB4, 0x5A, 0x41, 0x00, 0x00, 0x08};
	/* Return file data: UID file, offset 0, 8 bytes; tag response 0x5A with EOP */
	uint8_t response[] = {0x20, 0x00, 0x00, 0x08, 0, 0, 0, 0, 0, 0, 0, 0, 0xA3, 0x5A};
	static struct data_uplink uplink;
	uint8_t tag_id;

	run_on_stack(read_uid, &response[4]);
	join_network(5U, false);

	tag_id = forward(5U, false, false);
	receive_file_data(&uplink, MHDR_UNCONFIRMED_UP, 0U, 0U);
	send_downlink(&uplink.frame, RX1, 0U, DOWNLINK_PORT, read_uid_alp, sizeof(read_uid_alp));
	check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 0U);

	receive_uplink(&uplink);
	zassert_equal(uplink.mhdr, MHDR_UNCONFIRMED_UP);
	zassert_equal(uplink.fctrl, 0U);
	zassert_equal(uplink.fcnt, 1U);
	zassert_equal(uplink.port, DOWNLINK_PORT);
	zassert_equal(uplink.len, sizeof(response));
	zassert_mem_equal(uplink.payload, response, sizeof(response));

	check_nothing_sent(K_SECONDS(30));
}

ZTEST(sub_iot_lorawan_air, test_no_ack)
{
	static struct data_uplink uplink;
	static struct air_frame first;
	uint8_t tag_id;

	join_network(5U, false);

	tag_id = forward(5U, true, false);
	for (uint8_t i = 0U; i < CONFIG_SUB_IOT_LORAWAN_CONF_MSG_TRIES; i++) {
		receive_file_data(&uplink, MHDR_CONFIRMED_UP, 0U, 0U);
		if (i == 0U) {
			first = uplink.frame;
		}
		/* LoRaMac-node lowers the data rate at each odd transmission from the third on */
		check_data_rate(&uplink.frame, 5U);
		zassert_equal(uplink.frame.len, first.len);
		zassert_mem_equal(uplink.frame.data, first.data, first.len, "Not the same frame");
	}
	check_completion(tag_id, false, LORAWAN_STACK_ERROR_NACK,
			 CONFIG_SUB_IOT_LORAWAN_CONF_MSG_TRIES);
	check_nothing_sent(K_SECONDS(30));

	/* The next uplink is a new frame */
	tag_id = forward(5U, true, false);
	receive_file_data(&uplink, MHDR_CONFIRMED_UP, 0U, 1U);
	send_ack(&uplink.frame, RX1);
	check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 1U);
}

/* The device stops repeating an uplink when it is acknowledged */
ZTEST(sub_iot_lorawan_air, test_ack_of_repetition)
{
	static struct data_uplink uplink;
	uint8_t tag_id;

	join_network(5U, false);

	tag_id = forward(5U, true, false);
	receive_file_data(&uplink, MHDR_CONFIRMED_UP, 0U, 0U);
	receive_file_data(&uplink, MHDR_CONFIRMED_UP, 0U, 0U);
	send_ack(&uplink.frame, RX1);

	/*
	 * The number of transmissions of an acknowledged uplink is not in the Zephyr LoRaWAN API:
	 * 1 is reported, where the LoRaWAN stack of Sub-IoT reports 2.
	 */
	check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 1U);
	check_nothing_sent(K_SECONDS(30));

	tag_id = forward(5U, true, false);
	receive_file_data(&uplink, MHDR_CONFIRMED_UP, 0U, 1U);
	send_ack(&uplink.frame, RX1);
	check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 1U);
}

ZTEST(sub_iot_lorawan_air, test_datarate)
{
	static struct data_uplink uplink;

	join_network(5U, false);

	for (uint8_t i = 0U; i <= 5U; i++) {
		uint8_t data_rate = 5U - i;
		uint8_t tag_id = forward(data_rate, false, false);

		receive_file_data(&uplink, MHDR_UNCONFIRMED_UP, 0U, i);
		check_data_rate(&uplink.frame, data_rate);
		check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 0U);
	}
}

/* An uplink of 52 bytes: one too many for data rate 0 of EU868, but not for data rate 3 */
ZTEST(sub_iot_lorawan_air, test_too_long)
{
	static const uint8_t data[48];
	static struct data_uplink uplink;
	uint8_t tag_id;

	join_network(5U, false);

	tag_id = forward_data(data, sizeof(data), 0U, true, false);
	check_completion(tag_id, false, LORAWAN_STACK_ERROR_TX_NOT_POSSIBLE, 1U);
	check_nothing_sent(K_SECONDS(30));

	/* It did not use a frame counter */
	tag_id = forward_data(data, sizeof(data), 3U, false, false);
	receive_uplink(&uplink);
	zassert_equal(uplink.fcnt, 0U);
	zassert_equal(uplink.len, sizeof(data) + 4U);
	check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 0U);
}

/*
 * The maximum size the LoRaWAN stack reports decides, also when it is 0: the interface does not
 * hand it the uplink, for which LoRaMac-node would send an empty frame.
 */
ZTEST(sub_iot_lorawan_air, test_no_room)
{
	static struct data_uplink uplink;
	uint8_t tag_id;

	join_network(5U, false);

	no_room = true;
	tag_id = forward(5U, false, false);
	check_completion(tag_id, false, LORAWAN_STACK_ERROR_TX_NOT_POSSIBLE, 1U);
	check_nothing_sent(K_SECONDS(30));

	no_room = false;
	tag_id = forward(5U, false, false);
	receive_file_data(&uplink, MHDR_UNCONFIRMED_UP, 0U, 0U);
	check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 0U);
}

/*
 * With adaptive data rate, the data rate configured for the join is the one of the uplinks
 * until the network selects another one.
 */
ZTEST(sub_iot_lorawan_air, test_adr)
{
	static struct data_uplink uplink;
	uint8_t tag_id;

	join_network(3U, true);

	tag_id = forward(5U, false, true);
	receive_file_data(&uplink, MHDR_UNCONFIRMED_UP, FCTRL_ADR, 0U);
	check_data_rate(&uplink.frame, 3U);
	check_completion(tag_id, true, LORAWAN_STACK_ERROR_OK, 0U);
}

static void *lorawan_air_setup(void)
{
	zassert_ok(k_sem_take(&stack_ready, TIMEOUT), "Stack not started");
	zassert_equal(psa_crypto_init(), PSA_SUCCESS);
	sx127x_emul_set_lora_tx_callback(radio_emul, device_transmits, NULL);

	return NULL;
}

/* New keys: the device is not joined when a test starts */
static void lorawan_air_before(void *fixture)
{
	ARG_UNUSED(fixture);

	/* A failed test can leave a request in progress */
	k_sleep(IDLE_TIME);

	keys_file[0]++;
	keys_file[EUI_SIZE]++;
	run_on_stack(write_keys, NULL);

	no_room = false;
	rx1_dr_offset = 0U;
	rx2_data_rate = 0U;
	channel_count = DEFAULT_CHANNEL_COUNT;

	k_msgq_purge(&completions);
	k_msgq_purge(&air_frames);
}

ZTEST_SUITE(sub_iot_lorawan_air, NULL, lorawan_air_setup, lorawan_air_before, NULL, NULL);
