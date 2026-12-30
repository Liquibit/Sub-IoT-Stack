/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Internals of the Sub-IoT platform layer used by the tests, to be kept in sync with
 * platform/storage.c and the generated default file system image (d7ap_fs_data.c).
 */

#ifndef SUB_IOT_ZEPHYR_TESTS_STORAGE_SRC_STORAGE_H_
#define SUB_IOT_ZEPHYR_TESTS_STORAGE_SRC_STORAGE_H_

#include <stdint.h>

#include "framework_defs.h"
#include "fs.h"
#include "platform.h"
#include "sub_iot_platform.h"

/* Default file system image, defined in d7ap_fs_data.c */
extern uint8_t d7ap_fs_metadata[4 + 4 + (256 * 9)];
extern uint8_t d7ap_files_data[FRAMEWORK_FS_PERMANENT_STORAGE_SIZE];

struct image {
	uint8_t metadata[sizeof(d7ap_fs_metadata)];
	uint8_t files[sizeof(d7ap_files_data)];
};

/* The default image as the firmware holds it at boot */
extern struct image default_image;

#endif /* SUB_IOT_ZEPHYR_TESTS_STORAGE_SRC_STORAGE_H_ */
