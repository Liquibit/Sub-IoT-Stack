/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Sub-IoT modules built in the Zephyr integration. */

#ifndef SUB_IOT_ZEPHYR_CONFIG_MODULES_DEFS_H_
#define SUB_IOT_ZEPHYR_CONFIG_MODULES_DEFS_H_

#include <zephyr/autoconf.h>

#define MODULE_ALP
#define MODULE_D7AP_FS

#ifdef CONFIG_SUB_IOT_D7AP
#define MODULE_D7AP
#endif

#ifdef CONFIG_SUB_IOT_LORAWAN
#define MODULE_LORAWAN
#endif

#endif /* SUB_IOT_ZEPHYR_CONFIG_MODULES_DEFS_H_ */
