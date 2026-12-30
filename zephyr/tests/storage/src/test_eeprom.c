/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Damage and errors of the EEPROM back end, on an EEPROM in RAM that can fail. See tests/stack for
 * the other tests of this back end.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/eeprom.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#include "hwsystem.h"

#include "storage.h"

#define EEPROM_NODE DT_CHOSEN(zephyr_sub_iot_eeprom)

static uint8_t eeprom_data[DT_PROP(EEPROM_NODE, size)];
static int eeprom_write_count;
/* The power is cut in the middle of the last one of these writes, 0: no power cut */
static int eeprom_writes_left;
/* Reads and writes that fail from now on */
static int eeprom_failures;

static bool eeprom_fails(void)
{
	if (eeprom_failures == 0) {
		return false;
	}
	eeprom_failures--;

	return true;
}

static int test_eeprom_read(const struct device *dev, off_t offset, void *data, size_t len)
{
	ARG_UNUSED(dev);

	if (eeprom_fails()) {
		return -EIO;
	}
	memcpy(data, &eeprom_data[offset], len);

	return 0;
}

static int test_eeprom_write(const struct device *dev, off_t offset, const void *data, size_t len)
{
	ARG_UNUSED(dev);

	if (eeprom_fails()) {
		return -EIO;
	}
	if (eeprom_writes_left < 0) {
		return -EIO;
	}
	if (eeprom_writes_left == 1) {
		eeprom_writes_left = -1;
		memcpy(&eeprom_data[offset], data, len / 2U);
		return -EIO;
	}
	if (eeprom_writes_left > 1) {
		eeprom_writes_left--;
	}
	memcpy(&eeprom_data[offset], data, len);
	eeprom_write_count++;

	return 0;
}

static size_t test_eeprom_size(const struct device *dev)
{
	ARG_UNUSED(dev);

	return sizeof(eeprom_data);
}

static DEVICE_API(eeprom, test_eeprom_api) = {
	.read = test_eeprom_read,
	.write = test_eeprom_write,
	.size = test_eeprom_size,
};

DEVICE_DT_DEFINE(EEPROM_NODE, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_EEPROM_INIT_PRIORITY,
		 &test_eeprom_api);

static const struct device *const eeprom = DEVICE_DT_GET(EEPROM_NODE);

/* Each write can damage the EEPROM when the supply drops: what does not change is not written */
ZTEST(sub_iot_storage, test_unchanged_not_written)
{
	uint8_t data[40];

	zassert_ok(sub_iot_storage_init());
	eeprom_write_count = 0;
	zassert_ok(sub_iot_storage_init());
	zassert_equal(eeprom_write_count, 0, "Written at an unchanged start");

	zassert_ok(blockdevice_read(persistent_files_blockdevice, data, 100, sizeof(data)));
	zassert_ok(blockdevice_program(persistent_files_blockdevice, data, 100, sizeof(data)));
	zassert_equal(eeprom_write_count, 0, "Unchanged data written");

	data[39] ^= 0x5aU;
	zassert_ok(blockdevice_program(persistent_files_blockdevice, data, 100, sizeof(data)));
	zassert_equal(eeprom_write_count, 1);
	zassert_equal(eeprom_data[CONFIG_SUB_IOT_FS_EEPROM_OFFSET + sizeof(d7ap_fs_metadata) + 139],
		      data[39]);
}

/*
 * The first start is interrupted at each write. The stack does not repair a UID which is partly
 * written, so it must be complete once the header says that the EEPROM holds a file system.
 */
ZTEST(sub_iot_storage, test_uid_complete)
{
	uint8_t uid[sizeof(uint64_t)];
	uint8_t buf[sizeof(uid)];
	bool complete = false;

	sys_put_be64(hw_get_unique_id(), uid);
	for (int writes = 1; !complete; writes++) {
		memset(eeprom_data, 0xff, sizeof(eeprom_data));
		eeprom_writes_left = writes;
		complete = (sub_iot_storage_init() == 0) && (eeprom_writes_left > 0);
		eeprom_writes_left = 0;

		zassert_ok(sub_iot_storage_init());
		zassert_ok(blockdevice_read(persistent_files_blockdevice, buf,
					    sizeof(d7ap_fs_file_header_t), sizeof(buf)));
		zassert_mem_equal(buf, uid, sizeof(uid), "Damaged after %d writes", writes);
	}
}

ZTEST(sub_iot_storage, test_damaged_magic_repaired)
{
	static const uint8_t damage[FS_FILE_HEADERS_ADDRESS] = {0x34, 0xff, 0xff, 0xff,
								0xff, 0xff, 0xff, 0xff};
	uint8_t buf[FS_FILE_HEADERS_ADDRESS];
	uint8_t value = default_image.files[100] ^ 0x5aU;

	zassert_ok(blockdevice_program(persistent_files_blockdevice, &value, 100, 1));
	zassert_ok(eeprom_write(eeprom, CONFIG_SUB_IOT_FS_EEPROM_OFFSET, damage, sizeof(damage)));

	zassert_ok(sub_iot_storage_init());

	zassert_ok(blockdevice_read(metadata_blockdevice, buf, 0, sizeof(buf)));
	zassert_mem_equal(buf, default_image.metadata, sizeof(buf), "Magic number not repaired");

	/* The files are kept */
	zassert_ok(blockdevice_read(persistent_files_blockdevice, buf, 100, 1));
	zassert_equal(buf[0], value, "Changed file lost");
}

/* An error that does not last has no effect. A lasting one leaves the device with default files. */
ZTEST(sub_iot_storage, test_eeprom_error)
{
	uint8_t value = default_image.files[100] ^ 0x5aU;
	uint8_t buf;

	zassert_ok(blockdevice_program(persistent_files_blockdevice, &value, 100, 1));

	eeprom_failures = 1;
	zassert_ok(sub_iot_storage_init());
	zassert_ok(blockdevice_read(persistent_files_blockdevice, &buf, 100, 1));
	zassert_equal(buf, value, "Changed file lost");

	/* After a power-on, the device restarts */
	zassert_equal(hw_system_reboot_reason(), REBOOT_REASON_POR);
	eeprom_failures = INT_MAX;
	zassert_not_equal(sub_iot_storage_init(), 0);

	/* After that restart, it does not restart for ever */
	(void)hwinfo_clear_reset_cause();
	hw_system_save_reboot_reason();
	zassert_not_equal(hw_system_reboot_reason(), REBOOT_REASON_POR);
	zassert_ok(sub_iot_storage_init(), "The stack would not start");
	zassert_ok(blockdevice_read(persistent_files_blockdevice, &buf, 100, 1));
	zassert_equal(buf, default_image.files[100]);
	zassert_not_equal(blockdevice_program(persistent_files_blockdevice, &value, 100, 1), 0,
			  "Error not reported");

	/* The stored files are back when the EEPROM works again */
	eeprom_failures = 0;
	zassert_ok(sub_iot_storage_init());
	zassert_ok(blockdevice_read(persistent_files_blockdevice, &buf, 100, 1));
	zassert_equal(buf, value, "Changed file lost");
}
