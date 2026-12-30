/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * UART HAL (hwuart.h) used by the Sub-IoT serial modem interface. The modem
 * interface uses the UART selected by the zephyr,sub-iot-uart chosen node.
 * Received bytes are passed one by one to the registered handler from the
 * UART interrupt.
 *
 * The host can send at any time, and most UARTs lose the first bytes when the
 * system has to leave a low power state to receive them, so no such state is
 * entered while the UART receives.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/policy.h>

#include "errors.h"
#include "hwuart.h"

LOG_MODULE_DECLARE(sub_iot, CONFIG_SUB_IOT_LOG_LEVEL);

struct uart_handle {
	const struct device *dev;
	uart_rx_inthandler_t rx_handler;
	uart_error_handler_t error_handler;
	bool enabled;
	bool receiving;
};

static struct uart_handle modem_uart = {
	.dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_sub_iot_uart)),
};

static uart_error_t map_error(int errors)
{
	if ((errors & UART_ERROR_OVERRUN) != 0) {
		return UART_OVERRUN_ERROR;
	}
	if ((errors & UART_ERROR_FRAMING) != 0) {
		return UART_FRAMING_ERROR;
	}
	if ((errors & UART_ERROR_PARITY) != 0) {
		return UART_PARITY_ERROR;
	}

	return UART_NOISE_ERROR;
}

static void uart_isr(const struct device *dev, void *user_data)
{
	struct uart_handle *uart = user_data;
	uint8_t byte;
	int errors;

	uart_irq_update(dev);

	/*
	 * Report an overrun before the bytes that follow it: the parser does not wait for the rest
	 * of the frame it interrupted. Reading a byte can also clear it. On some UARTs, clearing an
	 * error drops the byte it came with: the CRC of the frame then fails.
	 */
	errors = uart_err_check(dev);
	if ((errors > 0) && (uart->error_handler != NULL)) {
		uart->error_handler(map_error(errors));
	}

	while (uart_irq_rx_ready(dev) > 0) {
		while (uart_fifo_read(dev, &byte, 1) == 1) {
			if (uart->rx_handler != NULL) {
				uart->rx_handler(byte);
			}
		}
	}
}

static void set_receiving(struct uart_handle *uart, bool receiving)
{
	if (uart->receiving == receiving) {
		return;
	}

	uart->receiving = receiving;
	if (receiving) {
		pm_policy_state_all_lock_get();
	} else {
		pm_policy_state_all_lock_put();
	}
}

uart_handle_t *uart_init(uint8_t port_idx, uint32_t baudrate, uint8_t pins)
{
	struct uart_config config;

	ARG_UNUSED(pins);

	if (port_idx != 0U) {
		return NULL;
	}

	if (!device_is_ready(modem_uart.dev)) {
		LOG_ERR("Modem interface UART not ready");
		return NULL;
	}

	/* Apply the requested baud rate when the driver supports run-time configuration */
	if ((uart_config_get(modem_uart.dev, &config) == 0) && (config.baudrate != baudrate)) {
		uint32_t current = config.baudrate;
		int err;

		config.baudrate = baudrate;
		err = uart_configure(modem_uart.dev, &config);
		if (err != 0) {
			/* Not fatal: a USB serial port, for example, has no use for it */
			LOG_WRN("Modem interface UART stays at %u baud (%d)", current, err);
		}
	}

	uart_irq_rx_disable(modem_uart.dev);
	uart_irq_tx_disable(modem_uart.dev);
	if (uart_irq_callback_user_data_set(modem_uart.dev, uart_isr, &modem_uart) != 0) {
		LOG_ERR("Modem interface UART cannot receive with interrupts");
		return NULL;
	}

	return &modem_uart;
}

uart_handle_t *uart_get_handle(uint8_t port_idx)
{
	return (port_idx == 0U) ? &modem_uart : NULL;
}

bool uart_is_enabled(uart_handle_t *uart)
{
	return uart->enabled;
}

bool uart_enable(uart_handle_t *uart)
{
	uart->enabled = true;

	return true;
}

bool uart_disable(uart_handle_t *uart)
{
	uart_irq_rx_disable(uart->dev);
	set_receiving(uart, false);
	uart->enabled = false;

	return true;
}

bool uart_get_rx_port_state(uart_handle_t *uart)
{
	/* Only used with the modem interface lines, which are not supported */
	ARG_UNUSED(uart);

	return true;
}

void uart_pull_down_rx(uart_handle_t *uart)
{
	ARG_UNUSED(uart);
}

void uart_send_byte(uart_handle_t *uart, uint8_t data)
{
	uart_poll_out(uart->dev, data);
}

void uart_send_bytes(uart_handle_t *uart, void const *data, size_t length)
{
	const uint8_t *bytes = data;

	for (size_t i = 0; i < length; i++) {
		uart_poll_out(uart->dev, bytes[i]);
	}
}

void uart_send_string(uart_handle_t *uart, const char *string)
{
	while (*string != '\0') {
		uart_poll_out(uart->dev, *string);
		string++;
	}
}

error_t uart_rx_interrupt_enable(uart_handle_t *uart)
{
	set_receiving(uart, true);
	uart_irq_rx_enable(uart->dev);
	uart_irq_err_enable(uart->dev);

	return SUCCESS;
}

void uart_rx_interrupt_disable(uart_handle_t *uart)
{
	uart_irq_rx_disable(uart->dev);
	uart_irq_err_disable(uart->dev);
	set_receiving(uart, false);
}

void uart_set_rx_interrupt_callback(uart_handle_t *uart, uart_rx_inthandler_t rx_handler)
{
	uart->rx_handler = rx_handler;
}

void uart_set_error_callback(uart_handle_t *uart, uart_error_handler_t error_handler)
{
	uart->error_handler = error_handler;
}
