/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Internals of the Sub-IoT platform layer used by the tests of the EEPROM back end of the file
 * system. They mirror platform/storage.c and the generated default file system image
 * (d7ap_fs_data.c), and must be kept in sync with them:
 * - sub_iot_storage_init(), called again to simulate a reboot;
 * - the default image, compared with the EEPROM content;
 * - the image header at the end of the EEPROM, corrupted to simulate an image created from other
 *   default files.
 */

#ifndef SUB_IOT_ZEPHYR_TESTS_STACK_SRC_STORAGE_INTERNAL_H_
#define SUB_IOT_ZEPHYR_TESTS_STACK_SRC_STORAGE_INTERNAL_H_

#include <stdint.h>

#include "framework_defs.h"
#include "sub_iot_platform.h"

/* Default file system image, defined in d7ap_fs_data.c */
extern uint8_t d7ap_fs_metadata[4 + 4 + (256 * 9)];
extern uint8_t d7ap_files_data[FRAMEWORK_FS_PERMANENT_STORAGE_SIZE];

/* Layout of the file system in the EEPROM */
#define STORAGE_FS_OFFSET    CONFIG_SUB_IOT_FS_EEPROM_OFFSET
#define STORAGE_FILES_OFFSET (STORAGE_FS_OFFSET + sizeof(d7ap_fs_metadata))
#define STORAGE_IMAGE_MAGIC  0x53494653U

/* Image header: magic, then CRC-32 of the default metadata and permanent files */
struct storage_image_header {
	uint32_t magic;
	uint32_t crc;
};

#endif /* SUB_IOT_ZEPHYR_TESTS_STACK_SRC_STORAGE_INTERNAL_H_ */
