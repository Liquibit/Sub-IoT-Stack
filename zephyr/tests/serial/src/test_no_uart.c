/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Serial modem interface on a UART that does not work: the device must not restart for ever, since
 * it can still be reached over the air.
 */

#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "bootstrap.h"
#include "errors.h"
#include "modem_interface.h"
#include "scheduler.h"

static K_SEM_DEFINE(stack_ready, 0, 1);
static K_SEM_DEFINE(task_ran, 0, 1);

static void task(void *arg)
{
	ARG_UNUSED(arg);

	k_sem_give(&task_ran);
}

/* Called on the Sub-IoT work queue */
void bootstrap(void *arg)
{
	ARG_UNUSED(arg);

	(void)sched_register_task(&task);
	modem_interface_init(0U, 115200U, 0U, 0U);

	k_sem_give(&stack_ready);
}

ZTEST(sub_iot_serial_no_uart, test_stack_runs)
{
	uint8_t data[] = {0x01};
	error_t err;

	zassert_false(device_is_ready(DEVICE_DT_GET(DT_CHOSEN(zephyr_sub_iot_uart))));
	zassert_ok(k_sem_take(&stack_ready, K_SECONDS(1)), "Stack not started");

	err = modem_interface_transfer_bytes(data, sizeof(data), SERIAL_MESSAGE_TYPE_ALP_DATA);
	zassert_not_equal(err, SUCCESS, "Error not reported");

	/* The tasks of the stack still run */
	k_sleep(K_MSEC(100));
	zassert_equal(sched_post_task(&task), SUCCESS);
	zassert_ok(k_sem_take(&task_ran, K_SECONDS(1)));
}

ZTEST_SUITE(sub_iot_serial_no_uart, NULL, NULL, NULL, NULL, NULL);
