/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Sub-IoT LoRaWAN stack API (lorawan_stack.h) on top of the Zephyr LoRaWAN
 * subsystem, used by the ALP LoRaWAN interface of Sub-IoT.
 *
 * The join and send requests of the Zephyr LoRaWAN API block until they
 * complete, so they run on a dedicated work queue. Their results, and the
 * received downlinks, are handed back to the Sub-IoT work queue as scheduler
 * tasks: the state below is only used by the Sub-IoT work queue, except for
 * the request parameters. The payload, the port and the keys do not change
 * while a request is in progress. The data rate settings can, when the
 * interface is stopped or started again: the result of that request is then
 * dropped, and the next request applies them again.
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/lorawan/lorawan.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include "d7ap_fs.h"
#include "errors.h"
#include "lorawan_stack.h"
#include "scheduler.h"
#include "timer.h"

#include "sub_iot_platform.h"

LOG_MODULE_DECLARE(sub_iot, CONFIG_SUB_IOT_LOG_LEVEL);

/* Largest uplink, as in the LoRaWAN stack of Sub-IoT */
#define LORAWAN_MAX_PAYLOAD_SIZE 222U

/* Largest application payload of a LoRaWAN frame, in a LoRa packet of 255 bytes */
#define LORAWAN_MAX_DOWNLINK_SIZE 242U

#define JOIN_EUI_SIZE 8U
#define APP_KEY_SIZE  16U

/* Ports of the LoRaWAN application layer packages, which Zephyr implements as services */
#define PORT_REMOTE_MULTICAST 200U
#define PORT_FRAG_TRANSPORT   201U
#define PORT_CLOCK_SYNC       202U

#define JOIN_RETRY_INTERVAL                                                                        \
	((timer_tick_t)CONFIG_SUB_IOT_LORAWAN_JOIN_RETRY_INTERVAL * TIMER_TICKS_PER_SEC)

#define REQUEST_TIMEOUT                                                                            \
	((timer_tick_t)CONFIG_SUB_IOT_LORAWAN_REQUEST_TIMEOUT * TIMER_TICKS_PER_SEC * 60U)

enum lorawan_join_state {
	JOIN_STATE_NOT_JOINED,
	JOIN_STATE_JOINING,
	JOIN_STATE_JOINED,
	JOIN_STATE_FAILED,
};

static K_THREAD_STACK_DEFINE(lorawan_wq_stack, CONFIG_SUB_IOT_LORAWAN_WORKQUEUE_STACK_SIZE);
static struct k_work_q lorawan_wq;

static lorawan_rx_callback_t rx_callback;
static lorawan_tx_completed_callback_t tx_callback;
static lorawan_status_callback_t status_callback;

static bool wq_started;
static bool lorawan_started;
static bool inited;
static enum lorawan_join_state join_state;
/* Confirmed uplinks without acknowledgement in a row */
static uint8_t unacked_uplinks;
static bool join_in_progress;
static bool keys_changed;
static bool transmitting;
/* The request in progress was started before the interface was stopped: its result is dropped */
static bool request_stale;
static uint8_t join_trials;

/* Request parameters, read by the work queue while a request is in progress */
static uint8_t dev_eui[D7A_FILE_UID_SIZE];
static uint8_t join_eui[JOIN_EUI_SIZE];
static uint8_t app_key[APP_KEY_SIZE];
static uint8_t datarate;
static bool adr_enabled;
static uint8_t tx_buf[LORAWAN_MAX_PAYLOAD_SIZE];
static uint8_t tx_len;
static uint8_t tx_port;
static bool tx_confirmed;

/* Request results, written by the work queue */
static int join_result;
static int tx_result;

/* Downlink handed over to the Sub-IoT work queue */
static atomic_t rx_busy;
/* Received during the uplink in progress: delivered once the uplink is reported */
static bool rx_deferred;
static uint8_t rx_buf[LORAWAN_MAX_DOWNLINK_SIZE];
static lorawan_AppData_t rx_data = {
	.Buff = rx_buf,
};

static void join_task(void *arg);
static void join_done_task(void *arg);
static void keys_modified(uint8_t file_id);
static void send_done_task(void *arg);
static void rx_task(void *arg);

/* As the LoRaWAN stack of Sub-IoT, raise a data rate too low for the region to its minimum */
static int set_datarate(uint8_t dr)
{
	int err;

	dr = MAX(dr, CONFIG_SUB_IOT_LORAWAN_MIN_DATARATE);
	err = lorawan_set_datarate((enum lorawan_datarate)dr);
	if (err != 0) {
		LOG_WRN("Data rate %u not supported (%d)", dr, err);
	}

	return err;
}

static void join_work_handler(struct k_work *work)
{
	struct lorawan_join_config config = {
		.mode = LORAWAN_ACT_OTAA,
		.dev_eui = dev_eui,
		.otaa.join_eui = join_eui,
		.otaa.nwk_key = app_key,
		.otaa.app_key = app_key,
		/*
		 * A new one for each request, as the network server ignores a request with a
		 * known one. Not used when the LoRaWAN stack stores the next one.
		 */
		.otaa.dev_nonce = sys_rand16_get(),
	};

	ARG_UNUSED(work);

	/* With adaptive data rate, it is the data rate until the network selects another one */
	lorawan_enable_adr(false);
	(void)set_datarate(datarate);
	lorawan_enable_adr(adr_enabled);

	join_result = lorawan_join(&config);

	if ((join_result == 0) && adr_enabled && (CONFIG_SUB_IOT_LORAWAN_MIN_DATARATE > 0)) {
		/* The join can leave the device at the lowest data rate of the region */
		lorawan_enable_adr(false);
		(void)set_datarate(datarate);
		lorawan_enable_adr(true);
	}

	(void)sched_post_task(&join_done_task);
}

static void send_work_handler(struct k_work *work)
{
	uint8_t next_size;
	uint8_t max_size;

	ARG_UNUSED(work);

	lorawan_enable_adr(adr_enabled);
	if (!adr_enabled && (set_datarate(datarate) != 0)) {
		tx_result = -ENOTSUP;
		(void)sched_post_task(&send_done_task);
		return;
	}

	/*
	 * An uplink too long for the data rate is not sent, as with Sub-IoT: LoRaMac-node
	 * would send an empty frame instead. The sizes of the LoRaWAN emulator do not
	 * follow the data rate.
	 */
	lorawan_get_payload_sizes(&next_size, &max_size);
	if (!IS_ENABLED(CONFIG_LORAWAN_EMUL) && (tx_len > max_size)) {
		tx_result = -EMSGSIZE;
		(void)sched_post_task(&send_done_task);
		return;
	}

	/*
	 * When only the pending MAC commands leave no room for the uplink, LoRaMac-node sends
	 * them in an empty frame: once, as the tries are set for the uplink itself only
	 */
	if (tx_confirmed && (tx_len <= next_size)) {
		(void)lorawan_set_conf_msg_tries(CONFIG_SUB_IOT_LORAWAN_CONF_MSG_TRIES);
	}

	tx_result = lorawan_send(tx_port, tx_buf, tx_len,
				 tx_confirmed ? LORAWAN_MSG_CONFIRMED : LORAWAN_MSG_UNCONFIRMED);

	if (tx_confirmed) {
		/* The LoRaMac-node backend also applies it to the unconfirmed uplinks */
		(void)lorawan_set_conf_msg_tries(1U);
	}

	(void)sched_post_task(&send_done_task);
}

static K_WORK_DEFINE(join_work, join_work_handler);
static K_WORK_DEFINE(send_work, send_work_handler);

/*
 * The Zephyr LoRaWAN API waits for the end of a request without a limit, and cannot abort it: when
 * the radio does not report the end of a transmission, no other request is ever possible
 */
static void request_timeout_task(void *arg)
{
	ARG_UNUSED(arg);

	LOG_ERR("LoRaWAN request without an end");
	sub_iot_restart();
}

static int submit_request(struct k_work *work)
{
	int ret = k_work_submit_to_queue(&lorawan_wq, work);

	if (ret >= 0) {
		(void)timer_post_task_delay(&request_timeout_task, REQUEST_TIMEOUT);
	}

	return ret;
}

/* As with Sub-IoT, ALP commands are accepted on any port, except those of an enabled service */
static bool port_of_service(uint8_t port)
{
	switch (port) {
	case PORT_REMOTE_MULTICAST:
		return IS_ENABLED(CONFIG_LORAWAN_REMOTE_MULTICAST);
	case PORT_FRAG_TRANSPORT:
		return IS_ENABLED(CONFIG_LORAWAN_FRAG_TRANSPORT);
	case PORT_CLOCK_SYNC:
		return IS_ENABLED(CONFIG_LORAWAN_APP_CLOCK_SYNC);
	default:
		return false;
	}
}

static void downlink_callback(uint8_t port, uint8_t flags, int16_t rssi, int8_t snr, uint8_t len,
			      const uint8_t *data)
{
	ARG_UNUSED(flags);
	ARG_UNUSED(rssi);
	ARG_UNUSED(snr);

	/* Port 0 carries MAC commands only, an empty frame no ALP command */
	if ((port == 0U) || (len == 0U) || (data == NULL) || port_of_service(port)) {
		return;
	}

	if (!atomic_cas(&rx_busy, 0, 1)) {
		LOG_WRN("Downlink on port %u dropped, previous one in progress", port);
		return;
	}

	rx_data.Port = port;
	rx_data.BuffSize = MIN(len, sizeof(rx_buf));
	memcpy(rx_buf, data, rx_data.BuffSize);
	(void)sched_post_task(&rx_task);
}

static struct lorawan_downlink_cb downlink_cb = {
	.port = LW_RECV_PORT_ANY,
	.cb = downlink_callback,
};

static void rx_task(void *arg)
{
	ARG_UNUSED(arg);

	/*
	 * In Class A, a downlink comes in a receive window of an uplink, before the uplink
	 * request returns. The ALP layer gets the end of the uplink first, as from the
	 * Sub-IoT LoRaWAN stack: a response to the downlink could not be sent before.
	 */
	if (transmitting) {
		rx_deferred = true;
		return;
	}

	if (inited && (rx_callback != NULL)) {
		rx_callback(&rx_data);
	}

	atomic_set(&rx_busy, 0);
}

static void report_status(lorawan_stack_status_t status, uint8_t attempt)
{
	if (status_callback != NULL) {
		status_callback(status, attempt);
	}
}

static void join_task(void *arg)
{
	ARG_UNUSED(arg);

	/* A stale request delays the join until it completes */
	if (!inited || request_stale || (join_state != JOIN_STATE_JOINING)) {
		return;
	}

	join_trials++;
	if (join_trials > 1U) {
		LOG_DBG("Join attempt %u", join_trials);
		report_status(LORAWAN_STACK_RETRY_TRANSMISSION, join_trials);
	}

	join_in_progress = true;
	if (submit_request(&join_work) < 0) {
		join_in_progress = false;
		join_state = JOIN_STATE_FAILED;
		report_status(LORAWAN_STACK_JOIN_FAILED, join_trials);
	}
}

static void stale_request_done(void)
{
	request_stale = false;
	join_in_progress = false;
	transmitting = false;
	rx_deferred = false;
	atomic_set(&rx_busy, 0);

	if (inited) {
		/*
		 * The interface was started again: use its keys, and join if a command
		 * waits for it
		 */
		keys_modified(USER_FILE_LORAWAN_KEYS_FILE_ID);
		(void)sched_post_task(&join_task);
	}
}

static void join_done_task(void *arg)
{
	ARG_UNUSED(arg);

	timer_cancel_task(&request_timeout_task);

	if (request_stale) {
		stale_request_done();
		return;
	}

	join_in_progress = false;
	if (!inited || (join_state != JOIN_STATE_JOINING)) {
		return;
	}

	if (keys_changed) {
		/* The join used the previous keys: it has to start again */
		LOG_INF("LoRaWAN keys changed while joining");
		join_state = JOIN_STATE_NOT_JOINED;
		keys_modified(USER_FILE_LORAWAN_KEYS_FILE_ID);
		report_status(LORAWAN_STACK_JOIN_FAILED, join_trials);
		return;
	}

	if (join_result == 0) {
		LOG_INF("LoRaWAN network joined");
		join_state = JOIN_STATE_JOINED;
		unacked_uplinks = 0U;
		/* As with Sub-IoT, only a join in progress or failed counts the attempts */
		report_status(LORAWAN_STACK_JOINED, 0U);
		return;
	}

	LOG_DBG("Join failed (%d)", join_result);
	if (join_trials >= CONFIG_SUB_IOT_LORAWAN_JOIN_TRIALS) {
		LOG_WRN("LoRaWAN join failed after %u attempts", join_trials);
		join_state = JOIN_STATE_FAILED;
		report_status(LORAWAN_STACK_JOIN_FAILED, join_trials);
		return;
	}

	(void)timer_post_task_delay(&join_task, JOIN_RETRY_INTERVAL);
}

static void send_done_task(void *arg)
{
	lorawan_stack_status_t status;
	/* The number of transmissions of an acknowledged uplink is not in the Zephyr API */
	uint8_t attempts = 1U;

	ARG_UNUSED(arg);

	timer_cancel_task(&request_timeout_task);

	if (request_stale) {
		stale_request_done();
		return;
	}

	transmitting = false;

	switch (tx_result) {
	case 0:
		status = LORAWAN_STACK_ERROR_OK;
		attempts = tx_confirmed ? 1U : 0U;
		if (tx_confirmed) {
			unacked_uplinks = 0U;
		}
		break;
	case -EMSGSIZE:
		/* Too long for the data rate */
		status = LORAWAN_STACK_ERROR_TX_NOT_POSSIBLE;
		break;
	case -EAGAIN:
		/* An empty frame was sent, to make room for it after pending MAC commands */
		status = LORAWAN_STACK_ALREADY_TRANSMITTING;
		break;
	case -EBUSY:
	case -ECONNREFUSED:
	case -ENOENT:
	case -ENOTCONN:
	case -ENOTSUP:
		/* Not sent: busy, duty cycle, no channel for the data rate, or no such data rate */
		status = LORAWAN_STACK_ERROR_UNKNOWN;
		break;
	default:
		status = LORAWAN_STACK_ERROR_NACK;
		attempts = tx_confirmed ? CONFIG_SUB_IOT_LORAWAN_CONF_MSG_TRIES : 0U;
		if (tx_confirmed && (join_state == JOIN_STATE_JOINED) &&
		    (++unacked_uplinks >= CONFIG_SUB_IOT_LORAWAN_REJOIN_UPLINKS)) {
			/* The network may have lost the session: the next uplink joins again */
			LOG_WRN("%u uplinks not acknowledged, joining again", unacked_uplinks);
			unacked_uplinks = 0U;
			join_state = JOIN_STATE_NOT_JOINED;
		}
		break;
	}

	if (tx_result != 0) {
		LOG_DBG("Send failed (%d)", tx_result);
	}

	if (tx_callback != NULL) {
		tx_callback(status, attempts);
	}

	if (rx_deferred) {
		rx_deferred = false;
		(void)sched_post_task(&rx_task);
	}
}

static void keys_modified(uint8_t file_id)
{
	uint8_t keys[USER_FILE_LORAWAN_KEYS_SIZE];
	uint32_t length = sizeof(keys);

	ARG_UNUSED(file_id);

	if (!join_in_progress) {
		keys_changed = false;
	}

	if ((d7ap_fs_read_file(USER_FILE_LORAWAN_KEYS_FILE_ID, 0, keys, &length, ROOT_AUTH) != 0) ||
	    (length != sizeof(keys))) {
		LOG_ERR("Cannot read the LoRaWAN keys file");
		return;
	}

	if ((memcmp(join_eui, keys, JOIN_EUI_SIZE) == 0) &&
	    (memcmp(app_key, &keys[JOIN_EUI_SIZE], APP_KEY_SIZE) == 0)) {
		return;
	}

	if (join_in_progress) {
		/* The request in progress uses the keys: replace them when it completes */
		keys_changed = true;
		return;
	}

	memcpy(join_eui, keys, JOIN_EUI_SIZE);
	memcpy(app_key, &keys[JOIN_EUI_SIZE], APP_KEY_SIZE);

	/* A pending join attempt uses the new keys, a joined device joins again */
	if (join_state != JOIN_STATE_JOINING) {
		join_state = JOIN_STATE_NOT_JOINED;
	}
}

error_t lorawan_stack_init_otaa(void)
{
	uint32_t length = sizeof(dev_eui);
	int err;

	if (inited) {
		return SUCCESS;
	}

	if (!wq_started) {
		static const struct k_work_queue_config wq_config = {
			.name = "sub_iot_lorawan",
		};

		k_work_queue_start(&lorawan_wq, lorawan_wq_stack,
				   K_THREAD_STACK_SIZEOF(lorawan_wq_stack),
				   CONFIG_SUB_IOT_LORAWAN_WORKQUEUE_PRIORITY, &wq_config);

		(void)sched_register_task(&join_task);
		(void)sched_register_task(&join_done_task);
		(void)sched_register_task(&send_done_task);
		(void)sched_register_task(&rx_task);
		(void)sched_register_task(&request_timeout_task);
		wq_started = true;
	}

	if (!lorawan_started) {
		err = lorawan_start();
		/*
		 * With the native backend, the application can start it first, to select the
		 * channels. The LoRaMac-node backend starts again, with its default settings.
		 */
		if ((err != 0) && (err != -EALREADY)) {
			LOG_ERR("LoRaWAN start failed (%d)", err);
			return -FAIL;
		}

		lorawan_register_downlink_callback(&downlink_cb);
		lorawan_started = true;
	}

	if ((d7ap_fs_read_file(D7A_FILE_UID_FILE_ID, 0, dev_eui, &length, ROOT_AUTH) != 0) ||
	    (length != sizeof(dev_eui))) {
		LOG_ERR("Cannot read the device EUI");
		return -FAIL;
	}

	join_state = JOIN_STATE_NOT_JOINED;
	keys_changed = false;
	keys_modified(USER_FILE_LORAWAN_KEYS_FILE_ID);
	(void)d7ap_fs_register_file_modified_callback(USER_FILE_LORAWAN_KEYS_FILE_ID,
						      &keys_modified);

	inited = true;

	return SUCCESS;
}

void lorawan_stack_deinit(void)
{
	if (!inited) {
		return;
	}

	/*
	 * The Zephyr LoRaWAN stack cannot be stopped: a request in progress
	 * completes, but its result is no longer reported.
	 */
	inited = false;
	request_stale = join_in_progress || transmitting;
	(void)d7ap_fs_unregister_file_modified_callback(USER_FILE_LORAWAN_KEYS_FILE_ID);
	timer_cancel_task(&join_task);
	join_state = JOIN_STATE_NOT_JOINED;
	adr_enabled = false;
}

bool lorawan_stack_join(void)
{
	if (!inited) {
		return false;
	}

	if ((join_state == JOIN_STATE_JOINING) || (join_state == JOIN_STATE_JOINED)) {
		return true;
	}

	join_state = JOIN_STATE_JOINING;
	join_trials = 0U;

	return sched_post_task(&join_task) == SUCCESS;
}

lorawan_stack_status_t lorawan_otaa_is_joined(lorawan_session_config_otaa_t *config)
{
	if (!inited) {
		return LORAWAN_STACK_ERROR_NOT_INITED;
	}

	if (join_state == JOIN_STATE_JOINING) {
		return LORAWAN_STACK_ALREADY_JOINING;
	}

	/*
	 * The ALP interface completes a transmission with its latest
	 * transaction: no join can start before the transmission completes.
	 */
	if (transmitting && !request_stale) {
		return LORAWAN_STACK_ALREADY_TRANSMITTING;
	}

	/* Applied by the work queue before the next request */
	datarate = config->data_rate;
	adr_enabled = config->adr_enabled;

	if (join_state == JOIN_STATE_JOINED) {
		return LORAWAN_STACK_ERROR_OK;
	}

	(void)lorawan_stack_join();

	return LORAWAN_STACK_ERROR_NOT_JOINED;
}

void lorawan_register_cbs(lorawan_rx_callback_t lorawan_rx_cb,
			  lorawan_tx_completed_callback_t lorawan_tx_cb,
			  lorawan_status_callback_t lorawan_status_cb)
{
	rx_callback = lorawan_rx_cb;
	tx_callback = lorawan_tx_cb;
	status_callback = lorawan_status_cb;
}

lorawan_stack_status_t lorawan_stack_send(uint8_t *payload, uint8_t length, uint8_t app_port,
					  bool request_ack)
{
	if (!inited) {
		return LORAWAN_STACK_ERROR_NOT_INITED;
	}

	if (join_state != JOIN_STATE_JOINED) {
		return LORAWAN_STACK_ERROR_NOT_JOINED;
	}

	if (transmitting) {
		return LORAWAN_STACK_ALREADY_TRANSMITTING;
	}

	if ((length > sizeof(tx_buf)) || (app_port == 0U)) {
		return LORAWAN_STACK_ERROR_TX_NOT_POSSIBLE;
	}

	memcpy(tx_buf, payload, length);
	tx_len = length;
	tx_port = app_port;
	tx_confirmed = request_ack;
	transmitting = true;

	if (submit_request(&send_work) < 0) {
		transmitting = false;
		return LORAWAN_STACK_ERROR_UNKNOWN;
	}

	return LORAWAN_STACK_ERROR_OK;
}

uint16_t lorawan_get_duty_cycle_delay(void)
{
	/*
	 * Not in the Zephyr API: the native backend delays the requests itself, the
	 * LoRaMac-node backend refuses them.
	 */
	return 0U;
}
