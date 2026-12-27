/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * DASH7 modem: a host controls the stack with ALP commands over the serial
 * modem interface.
 */

#include <stdbool.h>

#include <zephyr/logging/log.h>

#include "alp_layer.h"
#include "bootstrap.h"
#include "d7ap_fs.h"

LOG_MODULE_REGISTER(modem, LOG_LEVEL_INF);

BUILD_ASSERT(IS_ENABLED(CONFIG_SUB_IOT_ALP_SERIAL_INTERFACE),
	     "The modem needs the zephyr,sub-iot-uart chosen node for the modem interface");

/* Called on the Sub-IoT work queue once the storage of the file system is ready */
void bootstrap(void *arg)
{
	uint8_t uid[D7A_FILE_UID_SIZE];

	ARG_UNUSED(arg);

	/* Requests that are not handled by the modem are forwarded to the host */
	alp_layer_init(NULL, true);

	d7ap_fs_read_uid(uid);
	LOG_INF("DASH7 modem ready, UID %02x%02x%02x%02x%02x%02x%02x%02x", uid[0], uid[1], uid[2],
		uid[3], uid[4], uid[5], uid[6], uid[7]);
}
