/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Start of the Sub-IoT stack on its work queue, and the system services the
 * stack uses: atomic sections, CRC, random numbers, device identity, reset,
 * watchdog and assertion failures.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/reboot.h>

#include "bootstrap.h"
#include "crc.h"
#include "hwatomic.h"
#include "hwsystem.h"
#include "hwwatchdog.h"
#include "random.h"

#include "sub_iot_platform.h"

LOG_MODULE_REGISTER(sub_iot, CONFIG_SUB_IOT_LOG_LEVEL);

/*
 * Version information stored in the D7A firmware version file. The stack declares these names
 * (version.h) and every Sub-IoT platform defines them.
 */
const char _APP_NAME[] = CONFIG_SUB_IOT_APP_NAME "\0\0\0\0\0";
const char _GIT_SHA1[] = SUB_IOT_GIT_SHA1 "\0\0\0\0\0\0\0";

/*
 * Atomic sections nest. Each section locks interrupts and keeps its key on a
 * stack, which the matching end_atomic() pops. Interrupts are thus restored in
 * order, also when a thread is preempted inside a section, for example while
 * it waits for a driver.
 */
#define ATOMIC_MAX_DEPTH 8

static unsigned int atomic_depth;
static unsigned int atomic_keys[ATOMIC_MAX_DEPTH];

void start_atomic(void)
{
	unsigned int key = irq_lock();

	__ASSERT(atomic_depth < ATOMIC_MAX_DEPTH, "Atomic sections nested too deep");
	atomic_keys[atomic_depth] = key;
	atomic_depth++;
}

void end_atomic(void)
{
	__ASSERT_NO_MSG(atomic_depth > 0U);

	atomic_depth--;
	irq_unlock(atomic_keys[atomic_depth]);
}

/* CRC-16/CCITT-FALSE of the D7A frames */
uint16_t crc_calculate(uint8_t *data, uint8_t length)
{
	return crc16_itu_t(0xffff, data, length);
}

uint32_t get_rnd(void)
{
	return sys_rand32_get();
}

void set_rng_seed(unsigned int seed)
{
	/* The random numbers come from the entropy source */
	ARG_UNUSED(seed);
}

uint64_t hw_get_unique_id(void)
{
	uint8_t id[sizeof(uint64_t)] = {0};
	ssize_t len = hwinfo_get_device_id(id, sizeof(id));

	if (len <= 0) {
		LOG_WRN("No device ID available (%d)", (int)len);
		return 0U;
	}

	/* Right-align shorter identifiers so they map to the low bytes of the UID */
	if ((size_t)len < sizeof(id)) {
		memmove(&id[sizeof(id) - len], id, len);
		memset(id, 0, sizeof(id) - len);
	}

	if (IS_ENABLED(CONFIG_SOC_FAMILY_STM32) && ((size_t)len == sizeof(id))) {
		/*
		 * The device ID starts with the words 2 and 1 of the 96-bit unique
		 * ID. The bare-metal Sub-IoT STM32 platforms use word 1 as the most
		 * significant half of the UID: keep the same UID, which is the
		 * address of the device in the DASH7 network.
		 */
		return ((uint64_t)sys_get_be32(&id[4]) << 32) | sys_get_be32(&id[0]);
	}

	return sys_get_be64(id);
}

void hw_busy_wait(int16_t microseconds)
{
	if (microseconds > 0) {
		k_busy_wait((uint32_t)microseconds);
	}
}

void hw_reset(void)
{
	sys_reboot(SYS_REBOOT_COLD);
}

static system_reboot_reason_t reboot_reason = REBOOT_REASON_NOT_IMPLEMENTED;

system_reboot_reason_t hw_system_reboot_reason(void)
{
	return reboot_reason;
}

/*
 * Called once at start-up. The reset cause flags are sticky: unless the
 * application handles them, they are cleared once read, so that the next boot
 * reports its own cause only.
 */
void hw_system_save_reboot_reason(void)
{
	uint32_t cause;

	if (hwinfo_get_reset_cause(&cause) != 0) {
		reboot_reason = REBOOT_REASON_NOT_IMPLEMENTED;
		return;
	}

	/* In the order of the Sub-IoT STM32 platforms: a power-on reset also sets the pin flag */
	if ((cause & RESET_WATCHDOG) != 0U) {
		reboot_reason = REBOOT_REASON_WDT;
	} else if ((cause & RESET_SOFTWARE) != 0U) {
		reboot_reason = REBOOT_REASON_SOFTWARE_REBOOT;
	} else if ((cause & (RESET_POR | RESET_BROWNOUT)) != 0U) {
		reboot_reason = REBOOT_REASON_POR;
	} else if ((cause & RESET_PIN) != 0U) {
		reboot_reason = REBOOT_REASON_RESET_PIN;
	} else {
		reboot_reason = REBOOT_REASON_OTHER;
	}

	if (IS_ENABLED(CONFIG_SUB_IOT_CLEAR_RESET_CAUSE)) {
		(void)hwinfo_clear_reset_cause();
	}
}

void sub_iot_assert_failed(const char *file, int line, const char *expression)
{
	LOG_ERR("Assertion failed: %s, %s:%d", expression, file, line);
	sub_iot_restart();
}

void sub_iot_restart(void)
{
	/* Print the messages still in the log buffer, which tell why, before they are lost */
	LOG_PANIC();

	if (IS_ENABLED(CONFIG_SUB_IOT_ASSERT_REBOOT)) {
		hw_reset();
	}

	k_panic();
}

#ifdef CONFIG_SUB_IOT_WATCHDOG

/*
 * The watchdog with alias watchdog0 resets the system when one of the two work queues the stack
 * needs stops for the whole timeout. Twice per timeout, a work item of the system work queue, on
 * which the LoRa driver handles the radio, has the stack work queue feed the watchdog.
 *
 * An operation that blocks the stack work queue for long feeds the watchdog itself, with
 * hw_watchdog_feed(). That does not hide a system work queue that stopped: the watchdog is no
 * longer fed then.
 */
#define WDT_TIMEOUT_MS  (CONFIG_SUB_IOT_WATCHDOG_TIMEOUT * MSEC_PER_SEC)
#define WDT_FEED_PERIOD K_MSEC(WDT_TIMEOUT_MS / 2)

static const struct device *const wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));
static int wdt_channel = -1;
/* Uptime at which the system work queue last ran the work item below, in milliseconds */
static uint32_t wdt_sys_work_q_ran;

static void wdt_check_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(wdt_check_work, wdt_check_handler);

static void wdt_feed_handler(struct k_work *work);
static K_WORK_DEFINE(wdt_feed_work, wdt_feed_handler);

void hw_watchdog_feed(void)
{
	if ((wdt_channel < 0) || ((k_uptime_get_32() - wdt_sys_work_q_ran) > WDT_TIMEOUT_MS)) {
		return;
	}

	(void)wdt_feed(wdt, wdt_channel);
}

static void wdt_feed_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	hw_watchdog_feed();
}

static void wdt_check_handler(struct k_work *work)
{
	wdt_sys_work_q_ran = k_uptime_get_32();
	(void)k_work_submit_to_queue(&sub_iot_work_q, &wdt_feed_work);
	(void)k_work_schedule(k_work_delayable_from_work(work), WDT_FEED_PERIOD);
}

static void wdt_start(void)
{
	const struct wdt_timeout_cfg config = {
		.window.max = WDT_TIMEOUT_MS,
		.flags = WDT_FLAG_RESET_SOC,
	};
	int err;

	if (!device_is_ready(wdt)) {
		LOG_ERR("Watchdog not ready");
		return;
	}

	/* Without a watchdog, the device still works: better than one that keeps restarting */
	wdt_channel = wdt_install_timeout(wdt, &config);
	if (wdt_channel < 0) {
		LOG_ERR("Watchdog timeout not installed (%d)", wdt_channel);
		return;
	}

	/* The watchdog may run after an error too, and must be fed then */
	err = wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG);
	if (err == -ENOTSUP) {
		/* Some watchdogs cannot pause, which only matters to a debugger */
		err = wdt_setup(wdt, 0U);
	}

	if (err != 0) {
		LOG_ERR("Watchdog setup failed (%d)", err);
	}

	wdt_sys_work_q_ran = k_uptime_get_32();
	(void)k_work_schedule(&wdt_check_work, K_NO_WAIT);
}

uint8_t hw_watchdog_get_timeout(void)
{
	return CONFIG_SUB_IOT_WATCHDOG_TIMEOUT;
}

#else /* CONFIG_SUB_IOT_WATCHDOG */

void hw_watchdog_feed(void)
{
}

uint8_t hw_watchdog_get_timeout(void)
{
	return 0;
}

static void wdt_start(void)
{
}

#endif /* CONFIG_SUB_IOT_WATCHDOG */

/* Runs first on the work queue: prepares the file system and starts the application */
static void stack_start_handler(struct k_work *work)
{
	int err;

	ARG_UNUSED(work);

	err = sub_iot_storage_init();
	if (err != 0) {
		/* Nothing works without the file system. The error may be gone after a restart. */
		LOG_ERR("File system storage initialization failed (%d)", err);
		sub_iot_restart();
		return;
	}

	/* Application entry point, which initializes the stack layers it uses */
	bootstrap(NULL);
}

static K_WORK_DEFINE(stack_start_work, stack_start_handler);

static int sub_iot_init(void)
{
	hw_system_save_reboot_reason();
	/* First, so that the watchdog also covers the start of the stack */
	wdt_start();
	sub_iot_work_q_start();
	(void)k_work_submit_to_queue(&sub_iot_work_q, &stack_start_work);

	return 0;
}

SYS_INIT(sub_iot_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
