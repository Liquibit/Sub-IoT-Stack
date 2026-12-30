/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Sub-IoT D7AP file system module settings, derived from Kconfig. */

#ifndef SUB_IOT_ZEPHYR_CONFIG_MODULE_D7AP_FS_DEFS_H_
#define SUB_IOT_ZEPHYR_CONFIG_MODULE_D7AP_FS_DEFS_H_

#include <zephyr/autoconf.h>

#define MODULE_D7AP_FS_USE_DEFAULT_SYSTEMFILES
#define MODULE_D7AP_FS_FILE_SIZE_MAX CONFIG_SUB_IOT_FS_FILE_SIZE_MAX

#ifdef CONFIG_SUB_IOT_FS_DISABLE_PERMISSIONS
#define MODULE_D7AP_FS_DISABLE_PERMISSIONS
#endif
#ifdef CONFIG_SUB_IOT_LOG_FS
#define MODULE_D7AP_FS_LOG_ENABLED
#endif

#endif /* SUB_IOT_ZEPHYR_CONFIG_MODULE_D7AP_FS_DEFS_H_ */
