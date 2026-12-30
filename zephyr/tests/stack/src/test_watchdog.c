/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the watchdog of the stack (platform/sub_iot.c), with a watchdog that only notes when it
 * is fed: it is fed as long as both the stack work queue and the system work queue run.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "hwwatchdog.h"

#include "common.h"
#include "sub_iot_platform.h"

#define TIMEOUT_MS (CONFIG_SUB_IOT_WATCHDOG_TIMEOUT * MSEC_PER_SEC)

static int64_t last_fed;
/* Longest time between two feeds since it was cleared */
static int64_t longest_gap;
static uint32_t window_ms;
static bool started_before_stack;

static int wdt_test_setup(const struct device *dev, uint8_t options)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(options);

	started_before_stack = (stack_thread == NULL);

	/* As a watchdog that runs already when its driver finds an error: it must be fed as well */
	return -ENODEV;
}

static int wdt_test_disable(const struct device *dev)
{
	ARG_UNUSED(dev);

	return -EPERM;
}

static int wdt_test_install_timeout(const struct device *dev, const struct wdt_timeout_cfg *cfg)
{
	ARG_UNUSED(dev);

	window_ms = cfg->window.max;

	return 0;
}

static int wdt_test_feed(const struct device *dev, int channel_id)
{
	int64_t now = k_uptime_get();

	ARG_UNUSED(dev);
	ARG_UNUSED(channel_id);

	longest_gap = MAX(longest_gap, now - last_fed);
	last_fed = now;

	return 0;
}

static DEVICE_API(wdt, wdt_test_api) = {
	.setup = wdt_test_setup,
	.disable = wdt_test_disable,
	.install_timeout = wdt_test_install_timeout,
	.feed = wdt_test_feed,
};

DEVICE_DT_DEFINE(DT_ALIAS(watchdog0), NULL, NULL, NULL, NULL, POST_KERNEL,
		 CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &wdt_test_api);

/* Work item that blocks a queue, as a task that waits for something that never comes */
static K_SEM_DEFINE(unblock_sem, 0, 1);
/* Whether it feeds the watchdog meanwhile, as an operation that takes long does */
static bool feed;

static void block_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	while (k_sem_take(&unblock_sem, K_MSEC(100)) != 0) {
		if (feed) {
			hw_watchdog_feed();
		}
	}
}

static K_WORK_DEFINE(block_work, block_handler);

/* Time without a feed while a queue is blocked for some timeouts */
static int64_t gap_while_blocked(struct k_work_q *queue)
{
	struct k_work_sync sync;
	int64_t gap;

	(void)k_work_submit_to_queue(queue, &block_work);
	k_msleep(5 * TIMEOUT_MS);
	gap = k_uptime_get() - last_fed;

	k_sem_give(&unblock_sem);
	(void)k_work_flush(&block_work, &sync);
	/* The queue goes on, and so do the feeds */
	k_msleep(TIMEOUT_MS);
	zassert_true((k_uptime_get() - last_fed) < TIMEOUT_MS, "Not fed after the queue goes on");

	return gap;
}

ZTEST(sub_iot_watchdog, test_fed_while_idle)
{
	zassert_true(started_before_stack, "Started after the stack");
	zassert_equal(window_ms, TIMEOUT_MS);

	longest_gap = 0;
	k_msleep(10 * TIMEOUT_MS);
	zassert_true(longest_gap > 0, "Not fed");
	zassert_true(longest_gap < TIMEOUT_MS, "Not fed for %lld ms", longest_gap);
}

ZTEST(sub_iot_watchdog, test_stack_blocked)
{
	int64_t gap = gap_while_blocked(&sub_iot_work_q);

	zassert_true(gap > (4 * TIMEOUT_MS), "Fed %lld ms ago", gap);
}

/* A long operation of the stack feeds the watchdog itself */
ZTEST(sub_iot_watchdog, test_stack_busy)
{
	int64_t gap;

	feed = true;
	gap = gap_while_blocked(&sub_iot_work_q);
	zassert_true(gap < TIMEOUT_MS, "Not fed for %lld ms", gap);
}

/* The LoRa driver no longer handles the radio then, while the stack finds nothing to do */
ZTEST(sub_iot_watchdog, test_system_work_queue_blocked)
{
	int64_t gap = gap_while_blocked(&k_sys_work_q);

	zassert_true(gap > (4 * TIMEOUT_MS), "Fed %lld ms ago", gap);
}

static void feed_task_on_stack(void *arg)
{
	ARG_UNUSED(arg);

	hw_watchdog_feed();
}

/* The stack feeds the watchdog in its dialogs too: that does not hide the other queue */
ZTEST(sub_iot_watchdog, test_system_work_queue_blocked_stack_active)
{
	(void)k_work_submit(&block_work);
	for (int i = 0; i < 50; i++) {
		k_msleep(TIMEOUT_MS / 10);
		zassert_ok(run_on_stack(feed_task_on_stack, NULL));
	}

	zassert_true((k_uptime_get() - last_fed) > (3 * TIMEOUT_MS), "Fed %lld ms ago",
		     k_uptime_get() - last_fed);
	k_sem_give(&unblock_sem);
	k_msleep(TIMEOUT_MS);
	zassert_true((k_uptime_get() - last_fed) < TIMEOUT_MS);
}

static void *watchdog_setup(void)
{
	zassert_ok(stack_wait_ready(), "Stack not started");

	return NULL;
}

static void watchdog_before(void *fixture)
{
	ARG_UNUSED(fixture);

	feed = false;
}

ZTEST_SUITE(sub_iot_watchdog, NULL, watchdog_setup, watchdog_before, NULL, NULL);
