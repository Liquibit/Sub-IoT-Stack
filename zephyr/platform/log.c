/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Forwards the Sub-IoT log functions (log.h) to the logging subsystem */

#include <stdarg.h>

#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include "log.h"

LOG_MODULE_DECLARE(sub_iot, CONFIG_SUB_IOT_LOG_LEVEL);

#define LOG_LINE_SIZE 128

static const char *layer_name(log_stack_layer_t layer)
{
	switch (layer) {
	case LOG_STACK_PHY:
		return "phy";
	case LOG_STACK_DLL:
		return "dll";
	case LOG_STACK_MAC:
		return "mac";
	case LOG_STACK_NWL:
		return "nwl";
	case LOG_STACK_TRANS:
		return "trans";
	case LOG_STACK_SESSION:
		return "session";
	case LOG_STACK_D7AP:
		return "d7ap";
	case LOG_STACK_ALP:
		return "alp";
	case LOG_STACK_FWK:
		return "fwk";
	case LOG_STACK_EM:
		return "em";
	default:
		return "?";
	}
}

void log_counter_reset(void)
{
}

void log_print_string(const char *format, ...)
{
	char line[LOG_LINE_SIZE];
	va_list args;

	va_start(args, format);
	vsnprintk(line, sizeof(line), format, args);
	va_end(args);

	LOG_INF("%s", line);
}

void log_print_stack_string(log_stack_layer_t type, const char *format, ...)
{
	char line[LOG_LINE_SIZE];
	va_list args;

	va_start(args, format);
	vsnprintk(line, sizeof(line), format, args);
	va_end(args);

	LOG_INF("%s: %s", layer_name(type), line);
}

void log_print_data(uint8_t *message, uint32_t length)
{
	LOG_HEXDUMP_INF(message, length, "data");
}

void log_print_error_string(const char *format, ...)
{
	char line[LOG_LINE_SIZE];
	va_list args;

	va_start(args, format);
	vsnprintk(line, sizeof(line), format, args);
	va_end(args);

	LOG_ERR("%s", line);
}
