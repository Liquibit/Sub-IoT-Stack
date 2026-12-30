/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Sub-IoT framework settings, derived from Kconfig. Replaces the header the
 * Sub-IoT CMake build generates: boolean settings are defined without a value
 * when enabled and left undefined otherwise.
 */

#ifndef SUB_IOT_ZEPHYR_CONFIG_FRAMEWORK_DEFS_H_
#define SUB_IOT_ZEPHYR_CONFIG_FRAMEWORK_DEFS_H_

#include <zephyr/autoconf.h>

#define FRAMEWORK_SCHEDULER_MAX_TASKS        CONFIG_SUB_IOT_SCHEDULER_MAX_TASKS
#define FRAMEWORK_TIMER_RESOLUTION           1MS
#define FRAMEWORK_FS_TRUSTED_NODE_TABLE_SIZE CONFIG_SUB_IOT_FS_TRUSTED_NODE_TABLE_SIZE
#define FRAMEWORK_FS_BLOCKDEVICES_COUNT      3
#define FRAMEWORK_FS_FILE_COUNT              CONFIG_SUB_IOT_FS_FILE_COUNT
#define FRAMEWORK_FS_USER_FILE_COUNT         CONFIG_SUB_IOT_FS_USER_FILE_COUNT
#define FRAMEWORK_FS_PERMANENT_STORAGE_SIZE  CONFIG_SUB_IOT_FS_PERMANENT_STORAGE_SIZE
#define FRAMEWORK_FS_VOLATILE_STORAGE_SIZE   CONFIG_SUB_IOT_FS_VOLATILE_STORAGE_SIZE

/*
 * Failed assertions of the stack are logged before the device restarts, see sub_iot.c. With
 * FRAMEWORK_DEBUG_ASSERT_REBOOT, it would restart without a trace.
 */
#define FRAMEWORK_DEBUG_ASSERT_HANDLER sub_iot_assert_failed

#ifdef CONFIG_SUB_IOT_LOG
#define FRAMEWORK_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_ALP
#define FRAMEWORK_ALP_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_MODEM_INTERFACE
#define FRAMEWORK_MODEM_INTERFACE_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_AES
#define FRAMEWORK_AES_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_FS
#define FRAMEWORK_FS_LOG_ENABLED
#endif

#endif /* SUB_IOT_ZEPHYR_CONFIG_FRAMEWORK_DEFS_H_ */
