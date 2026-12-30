/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Start of the stack with an erased storage: the tests then use the block devices without it */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "bootstrap.h"

#include "storage.h"

struct image default_image;

static K_SEM_DEFINE(stack_ready, 0, 1);

/* Called on the Sub-IoT work queue once the file system storage is initialized */
void bootstrap(void *arg)
{
	ARG_UNUSED(arg);

	memcpy(default_image.metadata, d7ap_fs_metadata, sizeof(default_image.metadata));
	memcpy(default_image.files, d7ap_files_data, sizeof(default_image.files));
	k_sem_give(&stack_ready);
}

static bool stack_wait_ready(const void *state)
{
	static bool ready;

	ARG_UNUSED(state);

	if (!ready) {
		zassert_ok(k_sem_take(&stack_ready, K_SECONDS(10)), "Sub-IoT stack not started");
		ready = true;
	}

	return true;
}

ZTEST_SUITE(sub_iot_storage, stack_wait_ready, NULL, NULL, NULL, NULL);
