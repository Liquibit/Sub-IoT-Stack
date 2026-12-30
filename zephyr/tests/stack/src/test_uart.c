/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * UART HAL of the serial modem interface: received bytes and errors, in the order the frame
 * parser needs them, and no low power state while the UART receives.
 */

#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>
#include <zephyr/ztest.h>

#include "errors.h"
#include "hwuart.h"

/* Recorded instead of a byte for an overrun */
#define OVERRUN 0x100U

static const struct device *const uart_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_sub_iot_uart));

static uart_handle_t *uart;
static uint16_t events[8];
static size_t event_count;

/* Power management hooks of the SoC */
void pm_state_set(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(state);
	ARG_UNUSED(substate_id);

	k_cpu_idle();
}

void pm_state_exit_post_ops(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(state);
	ARG_UNUSED(substate_id);
}

static void add_event(uint16_t event)
{
	if (event_count < ARRAY_SIZE(events)) {
		events[event_count] = event;
	}
	event_count++;
}

static void rx_handler(uint8_t byte)
{
	add_event(byte);
}

static void error_handler(uart_error_t error)
{
	add_event((error == UART_OVERRUN_ERROR) ? OVERRUN : UINT16_MAX);
}

static void receive(const uint8_t *data, size_t size)
{
	zassert_equal(uart_emul_put_rx_data(uart_dev, data, size), size);
	/* The emulated interrupt runs on a work queue */
	k_msleep(10);
}

static void uart_before(void *fixture)
{
	ARG_UNUSED(fixture);

	event_count = 0U;
	uart = uart_init(0U, 115200U, 0U);
	zassert_not_null(uart);
	uart_set_rx_interrupt_callback(uart, rx_handler);
	uart_set_error_callback(uart, error_handler);
	zassert_true(uart_enable(uart));
	zassert_equal(uart_rx_interrupt_enable(uart), SUCCESS);
}

static void uart_after(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)uart_disable(uart);
	uart_rx_interrupt_disable(uart);
}

ZTEST(sub_iot_uart, test_receive)
{
	receive((const uint8_t[]){0xc0, 0x00}, 2);

	zassert_equal(event_count, 2);
	zassert_equal(events[0], 0xc0);
	zassert_equal(events[1], 0x00);
}

/* The parser drops what it holds on an overrun, so it has to come before the next byte */
ZTEST(sub_iot_uart, test_overrun_before_byte)
{
	uart_emul_set_errors(uart_dev, UART_ERROR_OVERRUN);
	receive((const uint8_t[]){0xc0}, 1);

	zassert_equal(event_count, 2);
	zassert_equal(events[0], OVERRUN);
	zassert_equal(events[1], 0xc0);
}

ZTEST(sub_iot_uart, test_disabled)
{
	zassert_true(uart_disable(uart));
	uart_rx_interrupt_disable(uart);
	receive((const uint8_t[]){0xc0}, 1);
	zassert_equal(event_count, 0);

	/* Received once enabled again */
	zassert_true(uart_enable(uart));
	zassert_equal(uart_rx_interrupt_enable(uart), SUCCESS);
	k_msleep(10);
	zassert_equal(event_count, 1);
	zassert_equal(events[0], 0xc0);
}

static bool low_power_allowed(void)
{
	return !pm_policy_state_lock_is_active(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
}

/* The host can send at any time, and its first bytes would be lost while the system wakes */
ZTEST(sub_iot_uart, test_no_low_power_state)
{
	zassert_false(low_power_allowed());

	/* As the modem interface does: both calls stop the reception */
	zassert_true(uart_disable(uart));
	uart_rx_interrupt_disable(uart);
	zassert_true(low_power_allowed());

	/* Enabled twice, disabled once */
	zassert_equal(uart_rx_interrupt_enable(uart), SUCCESS);
	zassert_equal(uart_rx_interrupt_enable(uart), SUCCESS);
	zassert_false(low_power_allowed());
	uart_rx_interrupt_disable(uart);
	zassert_true(low_power_allowed());
}

ZTEST_SUITE(sub_iot_uart, NULL, NULL, uart_before, uart_after, NULL);
