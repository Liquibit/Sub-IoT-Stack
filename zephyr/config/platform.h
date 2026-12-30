/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Sub-IoT platform interface for Zephyr: the block devices of the file
 * system.
 */

#ifndef SUB_IOT_ZEPHYR_CONFIG_PLATFORM_H_
#define SUB_IOT_ZEPHYR_CONFIG_PLATFORM_H_

#include "platform_defs.h"
#include "hwblockdevice.h"

extern blockdevice_t *const metadata_blockdevice;
extern blockdevice_t *const persistent_files_blockdevice;
extern blockdevice_t *const volatile_blockdevice;

#define PLATFORM_METADATA_BLOCKDEVICE  metadata_blockdevice
#define PLATFORM_PERMANENT_BLOCKDEVICE persistent_files_blockdevice
#define PLATFORM_VOLATILE_BLOCKDEVICE  volatile_blockdevice

#endif /* SUB_IOT_ZEPHYR_CONFIG_PLATFORM_H_ */
