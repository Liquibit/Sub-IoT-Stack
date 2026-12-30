/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * DASH7 gateway: listens continuously for DASH7 traffic and forwards every
 * received ALP command to the host over the serial modem interface. The
 * host can also send ALP commands to the gateway. The led0 LED, when
 * present, blinks for every received command.
 */

#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#include "alp_layer.h"
#include "bootstrap.h"
#include "d7ap_fs.h"
#include "scheduler.h"
#include "timer.h"

LOG_MODULE_REGISTER(gateway, LOG_LEVEL_INF);

/* The received commands are forwarded to the host over the serial modem interface */
BUILD_ASSERT(IS_ENABLED(CONFIG_SUB_IOT_ALP_SERIAL_INTERFACE),
	     "The gateway needs the zephyr,sub-iot-uart chosen node for the modem interface");

/* Access class 0x01 of the default file system is a continuous foreground scan */
#define GATEWAY_ACCESS_CLASS 0x01

#define BLINK_TIME_MS 200

#if DT_NODE_HAS_STATUS_OKAY(DT_ALIAS(led0))
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#else
static const struct gpio_dt_spec led;
#endif

static bool led_ready;

static void led_blink_off(void *arg)
{
	ARG_UNUSED(arg);

	(void)gpio_pin_set_dt(&led, 0);
}

static void command_received(alp_command_t *command, alp_interface_status_t *origin_itf_status)
{
	ARG_UNUSED(command);

	LOG_INF("Command received from interface 0x%02x",
		(origin_itf_status != NULL) ? origin_itf_status->itf_id : 0xff);

	if (led_ready) {
		(void)gpio_pin_set_dt(&led, 1);
		(void)timer_post_task_delay(&led_blink_off,
					    BLINK_TIME_MS * TIMER_TICKS_PER_SEC / MSEC_PER_SEC);
	}
}

/* Called on the Sub-IoT work queue once the storage of the file system is ready */
void bootstrap(void *arg)
{
	static alp_init_args_t alp_init_args = {
		.alp_command_result_cb = command_received,
	};

	ARG_UNUSED(arg);

	if ((led.port != NULL) && gpio_is_ready_dt(&led) &&
	    (gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE) == 0)) {
		(void)sched_register_task(&led_blink_off);
		led_ready = true;
	}

	/* Commands received over the air are forwarded to the host */
	alp_layer_init(&alp_init_args, true);

	d7ap_fs_write_dll_conf_active_access_class(GATEWAY_ACCESS_CLASS);

	LOG_INF("DASH7 gateway ready");
}
