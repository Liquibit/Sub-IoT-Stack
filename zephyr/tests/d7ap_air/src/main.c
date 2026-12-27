/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * DASH7 device controlled with ALP commands over the serial modem interface, as the modem
 * sample. How it scans the channel and codes its frames are command line options, as the files
 * that hold them cannot be written over the serial interface.
 */

#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <cmdline.h>
#include <posix_native_task.h>

#include "alp_layer.h"
#include "bootstrap.h"
#include "d7ap_fs.h"

LOG_MODULE_REGISTER(node, LOG_LEVEL_INF);

/* The access profiles of the default file system the test uses */
#define ACCESS_PROFILE_COUNT 3U

/* One subprofile of the access profile that does not scan */
#define ACCESS_CLASS_NO_SCAN 0x21U

/* Low rate channels of the 868 MHz band coded with FEC, as in the default file system */
#define CHANNEL_HEADER_FEC 0x32U

static uint32_t access_class = ACCESS_CLASS_NO_SCAN;
static uint32_t channel_header = CHANNEL_HEADER_FEC;

/* Called on the Sub-IoT work queue once the storage of the file system is ready */
void bootstrap(void *arg)
{
	uint8_t header = (uint8_t)channel_header;

	ARG_UNUSED(arg);

	/* Data received from the other device is forwarded to the host */
	alp_layer_init(NULL, true);

	for (uint8_t i = 0U; i < ACCESS_PROFILE_COUNT; i++) {
		if (d7ap_fs_write_file(D7A_FILE_ACCESS_PROFILE_ID + i, 0, &header, sizeof(header),
				       ROOT_AUTH) != 0) {
			LOG_ERR("Access profile %u not written", i);
			return;
		}
	}

	if (d7ap_fs_write_dll_conf_active_access_class((uint8_t)access_class) != 0) {
		LOG_ERR("Access class not written");
		return;
	}

	LOG_INF("DASH7 node ready");
}

static void add_options(void)
{
	static struct args_struct_t options[] = {
		{
			.option = "access-class",
			.name = "class",
			.type = 'u',
			.dest = &access_class,
			.descript = "Access class of the device: how it scans (default 0x21, "
				    "not at all)",
		},
		{
			.option = "channel-header",
			.name = "header",
			.type = 'u',
			.dest = &channel_header,
			.descript = "Channel header of the access profiles: band, rate and coding "
				    "(default 0x32)",
		},
		ARG_TABLE_ENDMARKER,
	};

	native_add_command_line_opts(options);
}

NATIVE_TASK(add_options, PRE_BOOT_1, 10);
