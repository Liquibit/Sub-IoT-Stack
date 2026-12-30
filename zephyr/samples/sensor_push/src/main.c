/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Sensor periodically pushing a measurement as an unsolicited ALP return file
 * data action, and waiting for its acknowledgment: by the DASH7 gateways in
 * range, or by the LoRaWAN network server when the LoRaWAN interface is
 * enabled. The measurement is the die temperature when a die_temp0 sensor is
 * available, and a counter otherwise.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include "alp_layer.h"
#include "bootstrap.h"
#include "d7ap_fs.h"
#include "scheduler.h"
#include "timer.h"

#ifdef CONFIG_SUB_IOT_LORAWAN
#include <string.h>

#include "lorawan_stack.h"
#else
#include "d7ap.h"
#endif

LOG_MODULE_REGISTER(sensor_push, LOG_LEVEL_INF);

/* First user file, the data is pushed without being stored in the file system */
#define SENSOR_FILE_ID   0x40
#define SENSOR_FILE_SIZE 2

#ifdef CONFIG_SUB_IOT_LORAWAN
/* LoRaWAN application port of the measurements */
#define LORAWAN_PORT 2

/* A push completes well within this time, also one that joins the network with many attempts */
#define PUSH_TIMEOUT_S 1800

/* Keys of the device in the network server, the device EUI is the UID of the device */
#define LORAWAN_JOIN_EUI {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}
#define LORAWAN_APP_KEY                                                                            \
	{0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,                                           \
	 0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C}
#else
/* Access class 0x01 of the default file system is a continuous foreground scan */
#define GATEWAY_ACCESS_CLASS 0x01

/* A push completes well within this time */
#define PUSH_TIMEOUT_S 120
#endif

#define ITF_NAME (IS_ENABLED(CONFIG_SUB_IOT_LORAWAN) ? "LoRaWAN" : "DASH7")

#define PUSH_INTERVAL_TICKS (CONFIG_SAMPLE_SENSOR_PUSH_INTERVAL * TIMER_TICKS_PER_SEC)
#define PUSH_TIMEOUT_TICKS  (PUSH_TIMEOUT_S * TIMER_TICKS_PER_SEC)

static int16_t read_measurement(void)
{
	static int16_t counter;

#if DT_NODE_HAS_STATUS_OKAY(DT_ALIAS(die_temp0))
	const struct device *const sensor = DEVICE_DT_GET(DT_ALIAS(die_temp0));
	struct sensor_value value;

	if (device_is_ready(sensor) && (sensor_sample_fetch(sensor) == 0) &&
	    (sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &value) == 0)) {
		/* In tenths of a degree Celsius */
		return (int16_t)((value.val1 * 10) + (value.val2 / 100000));
	}
#endif

	return counter++;
}

static void push_measurement(void *arg)
{
#ifdef CONFIG_SUB_IOT_LORAWAN
	static alp_interface_config_lorawan_otaa_t itf_config = {
		.itf_id = ALP_ITF_ID_LORAWAN_OTAA,
		.lorawan_session_config_otaa.request_ack = true,
		/* Not supported by the native LoRaWAN stack */
		.lorawan_session_config_otaa.adr_enabled =
			IS_ENABLED(CONFIG_LORA_MODULE_BACKEND_LORAMAC_NODE),
		/* The most robust data rate */
		.lorawan_session_config_otaa.data_rate = 0,
		.lorawan_session_config_otaa.application_port = LORAWAN_PORT,
	};
#else
	static alp_interface_config_d7ap_t itf_config = {
		.itf_id = ALP_ITF_ID_D7ASP,
		.d7ap_session_config.qos.qos_resp_mode = SESSION_RESP_MODE_PREFERRED,
		.d7ap_session_config.qos.qos_retry_mode = SESSION_RETRY_MODE_NO,
		.d7ap_session_config.dormant_timeout = 0,
		.d7ap_session_config.addressee.ctrl.nls_method = AES_NONE,
		.d7ap_session_config.addressee.ctrl.id_type = ID_TYPE_NOID,
		.d7ap_session_config.addressee.access_class = GATEWAY_ACCESS_CLASS,
	};
#endif
	uint8_t data[SENSOR_FILE_SIZE];
	int16_t measurement = read_measurement();
	alp_command_t *command;

	ARG_UNUSED(arg);

	/*
	 * The end of this push schedules the next one sooner, see command_completed(). The sensor
	 * must not stop for ever should that end get lost.
	 */
	(void)timer_post_task_delay(&push_measurement, PUSH_INTERVAL_TICKS + PUSH_TIMEOUT_TICKS);

	sys_put_be16((uint16_t)measurement, data);

	/* Freed by the ALP layer when the command completes */
	command = alp_layer_command_alloc(false, false);
	if (command == NULL) {
		LOG_ERR("No ALP command available, retrying later");
		(void)timer_post_task_delay(&push_measurement, PUSH_INTERVAL_TICKS);
		return;
	}

	/* The command buffer is large enough for both actions */
	(void)alp_append_forward_action(command, (alp_interface_config_t *)&itf_config,
					sizeof(itf_config));
	(void)alp_append_return_file_data_action(command, SENSOR_FILE_ID, 0, SENSOR_FILE_SIZE,
						 data);

	LOG_INF("Pushing measurement %d", measurement);
	/* The result tells whether a response is expected, which is not the case for a push */
	(void)alp_layer_process(command);
}

static void command_completed(uint8_t tag_id, bool success)
{
	if (success) {
		LOG_INF("Push with tag %u acknowledged", tag_id);
	} else {
		LOG_WRN("Push with tag %u not acknowledged", tag_id);
	}

	(void)timer_post_task_delay(&push_measurement, PUSH_INTERVAL_TICKS);
}

static void command_result(alp_command_t *command, alp_interface_status_t *origin_itf_status)
{
#ifdef CONFIG_SUB_IOT_LORAWAN
	if ((origin_itf_status != NULL) && (origin_itf_status->itf_id == ALP_ITF_ID_LORAWAN_OTAA) &&
	    (origin_itf_status->len > 0U)) {
		lorawan_session_result_t *result =
			(lorawan_session_result_t *)origin_itf_status->itf_status;

		if (result->error_state == LORAWAN_STACK_JOINED) {
			LOG_INF("Network joined, the next push is sent");
		} else {
			LOG_INF("LoRaWAN status %u", result->error_state);
		}
	}
#else
	if ((origin_itf_status != NULL) && (origin_itf_status->itf_id == ALP_ITF_ID_D7ASP) &&
	    (origin_itf_status->len > 0U)) {
		d7ap_session_result_t *result =
			(d7ap_session_result_t *)origin_itf_status->itf_status;

		LOG_INF("Response with link budget %u dB", result->link_budget);
		LOG_HEXDUMP_INF(result->addressee.id,
				d7ap_addressee_id_length(result->addressee.ctrl.id_type), "from");
	}
#endif

	fifo_skip(&command->alp_command_fifo, fifo_get_size(&command->alp_command_fifo));
}

#ifdef CONFIG_SUB_IOT_LORAWAN
/* Store the keys in the LoRaWAN keys file, which the LoRaWAN interface reads */
static void provision_lorawan_keys(void)
{
	static const uint8_t join_eui[] = LORAWAN_JOIN_EUI;
	static const uint8_t app_key[] = LORAWAN_APP_KEY;
	uint8_t keys[USER_FILE_LORAWAN_KEYS_SIZE];
	uint8_t stored[USER_FILE_LORAWAN_KEYS_SIZE];
	uint8_t dev_eui[D7A_FILE_UID_SIZE];
	uint32_t length = sizeof(dev_eui);

	BUILD_ASSERT(sizeof(join_eui) + sizeof(app_key) == sizeof(keys));
	memcpy(keys, join_eui, sizeof(join_eui));
	memcpy(&keys[sizeof(join_eui)], app_key, sizeof(app_key));

	if (d7ap_fs_read_file(D7A_FILE_UID_FILE_ID, 0, dev_eui, &length, ROOT_AUTH) == 0) {
		LOG_HEXDUMP_INF(dev_eui, sizeof(dev_eui), "Device EUI");
	}

	/* Write only when needed, the file may be in EEPROM */
	length = sizeof(stored);
	if ((d7ap_fs_read_file(USER_FILE_LORAWAN_KEYS_FILE_ID, 0, stored, &length, ROOT_AUTH) ==
	     0) &&
	    (memcmp(stored, keys, sizeof(keys)) == 0)) {
		return;
	}

	if (d7ap_fs_write_file(USER_FILE_LORAWAN_KEYS_FILE_ID, 0, keys, sizeof(keys), ROOT_AUTH) !=
	    0) {
		LOG_ERR("Cannot store the LoRaWAN keys");
	}
}
#endif

/* Called on the Sub-IoT work queue once the storage of the file system is ready */
void bootstrap(void *arg)
{
	static alp_init_args_t alp_init_args = {
		.alp_command_completed_cb = command_completed,
		.alp_command_result_cb = command_result,
	};

	ARG_UNUSED(arg);

	alp_layer_init(&alp_init_args, false);

#ifdef CONFIG_SUB_IOT_LORAWAN
	provision_lorawan_keys();
#endif

	(void)sched_register_task(&push_measurement);
	(void)timer_post_task_delay(&push_measurement, TIMER_TICKS_PER_SEC);

	LOG_INF("%s sensor ready", ITF_NAME);
}
