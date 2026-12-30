/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the EEPROM back end of the file system (platform/storage.c): provisioning of the
 * default file system image and persistence of the files across reboots.
 *
 * The test runs with an erased EEPROM at startup (--eeprom_in_ram). A reboot is simulated by
 * initializing the storage again, which provisions the EEPROM if needed, followed by
 * d7ap_fs_init(), which sets the UID and firmware version files as done at boot.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/eeprom.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/ztest.h>

#include "d7ap_fs.h"
#include "hwsystem.h"

#include "common.h"
#include "storage_internal.h"

#define ANTENNA_GAIN_FILE_ID USER_FILE_LORAWAN_ANTENNA_GAIN_FILE_ID

struct storage_ctx {
	int rc[8];
	bool header_valid[2];
	bool image_default;
	uint8_t value[2];
	uint8_t uid[D7A_FILE_UID_SIZE];
};

static const struct device *const eeprom = DEVICE_DT_GET(DT_CHOSEN(zephyr_sub_iot_eeprom));

static bool first_boot_header_valid;
static bool first_boot_image_default;
static struct storage_ctx ctx;

/* Content of the test file in the default image */
static uint8_t default_value;

static off_t header_offset(void)
{
	return eeprom_get_size(eeprom) - sizeof(struct storage_image_header);
}

static bool header_valid(void)
{
	struct storage_image_header header;
	uint32_t offset = STORAGE_FS_OFFSET;
	uint32_t crc = crc32_ieee((const uint8_t *)&offset, sizeof(offset));

	crc = crc32_ieee_update(crc, d7ap_fs_metadata, sizeof(d7ap_fs_metadata));
	crc = crc32_ieee_update(crc, d7ap_files_data, sizeof(d7ap_files_data));

	if (eeprom_read(eeprom, header_offset(), &header, sizeof(header)) != 0) {
		return false;
	}

	return (header.magic == STORAGE_IMAGE_MAGIC) && (header.crc == crc);
}

static bool eeprom_equals(off_t offset, const uint8_t *data, size_t len)
{
	uint8_t buf[64];

	for (size_t pos = 0; pos < len; pos += sizeof(buf)) {
		size_t chunk = MIN(sizeof(buf), len - pos);

		if ((eeprom_read(eeprom, offset + pos, buf, chunk) != 0) ||
		    (memcmp(buf, &data[pos], chunk) != 0)) {
			return false;
		}
	}

	return true;
}

/* EEPROM holds the default file system image with the UID, as written by the provisioning */
static bool image_default(void)
{
	/* The UID is in the first file */
	const size_t uid = sizeof(d7ap_fs_file_header_t);
	const size_t rest = uid + D7A_FILE_UID_SIZE;
	uint8_t uid_data[D7A_FILE_UID_SIZE];

	sys_put_be64(hw_get_unique_id(), uid_data);

	return eeprom_equals(STORAGE_FS_OFFSET, d7ap_fs_metadata, sizeof(d7ap_fs_metadata)) &&
	       eeprom_equals(STORAGE_FILES_OFFSET, d7ap_files_data, uid) &&
	       eeprom_equals(STORAGE_FILES_OFFSET + uid, uid_data, sizeof(uid_data)) &&
	       eeprom_equals(STORAGE_FILES_OFFSET + rest, &d7ap_files_data[rest],
			     sizeof(d7ap_files_data) - rest);
}

/* Blank EEPROM */
static int erase_image(void)
{
	uint8_t erased[64];
	size_t end = eeprom_get_size(eeprom);
	int err = 0;

	memset(erased, 0xff, sizeof(erased));
	for (size_t pos = STORAGE_FS_OFFSET; (pos < end) && (err == 0); pos += sizeof(erased)) {
		err = eeprom_write(eeprom, pos, erased, MIN(sizeof(erased), end - pos));
	}

	return err;
}

/* Image created from other default files, e.g. by an older firmware */
static int corrupt_header(void)
{
	struct storage_image_header header;
	int err = eeprom_read(eeprom, header_offset(), &header, sizeof(header));

	if (err == 0) {
		header.crc ^= 1U;
		err = eeprom_write(eeprom, header_offset(), &header, sizeof(header));
	}

	return err;
}

void storage_check_first_boot(void)
{
	first_boot_header_valid = header_valid();
	first_boot_image_default = image_default();
}

static int reboot(void)
{
	int err = sub_iot_storage_init();

	if (err == 0) {
		d7ap_fs_init();
	}

	return err;
}

static int read_value(uint8_t *value)
{
	uint32_t len = 1;

	return d7ap_fs_read_file(ANTENNA_GAIN_FILE_ID, 0, value, &len, ROOT_AUTH);
}

ZTEST(sub_iot_storage, test_first_boot_provisioning)
{
	zassert_true(device_is_ready(eeprom));
	zassert_true(first_boot_header_valid, "No valid image header after the first boot");
	zassert_true(first_boot_image_default, "Default image not written at the first boot");
}

static void persist_file(void *arg)
{
	ARG_UNUSED(arg);

	ctx.value[0] = default_value ^ 0x5a;
	ctx.rc[0] = d7ap_fs_write_file(ANTENNA_GAIN_FILE_ID, 0, &ctx.value[0], 1, ROOT_AUTH);
	ctx.rc[1] = reboot();
	ctx.rc[2] = read_value(&ctx.value[1]);
	ctx.rc[3] = d7ap_fs_write_file(ANTENNA_GAIN_FILE_ID, 0, &default_value, 1, ROOT_AUTH);
}

ZTEST(sub_iot_storage, test_file_survives_reboot)
{
	zassert_ok(run_on_stack(persist_file, NULL));

	zassert_equal(ctx.rc[0], 0, "Write failed (%d)", ctx.rc[0]);
	zassert_equal(ctx.rc[1], 0, "Storage initialization failed (%d)", ctx.rc[1]);
	zassert_equal(ctx.rc[2], 0, "Read after reboot failed (%d)", ctx.rc[2]);
	zassert_equal(ctx.value[1], ctx.value[0], "File content lost across a reboot");
	zassert_equal(ctx.rc[3], 0, "Restore failed (%d)", ctx.rc[3]);
}

static void reprovision(void *arg)
{
	bool erase = *(bool *)arg;
	uint8_t value = default_value ^ 0x5a;

	ctx.rc[0] = d7ap_fs_write_file(ANTENNA_GAIN_FILE_ID, 0, &value, 1, ROOT_AUTH);
	ctx.rc[1] = erase ? erase_image() : corrupt_header();
	ctx.header_valid[0] = header_valid();

	ctx.rc[2] = sub_iot_storage_init();
	ctx.header_valid[1] = header_valid();
	ctx.image_default = image_default();

	/* Complete the reboot */
	d7ap_fs_init();
	ctx.rc[3] = read_value(&ctx.value[0]);
	ctx.rc[4] = d7ap_fs_read_uid(ctx.uid);
}

static void check_reprovisioned(void)
{
	static const uint8_t blank_uid[D7A_FILE_UID_SIZE];

	zassert_equal(ctx.rc[0], 0, "Write failed (%d)", ctx.rc[0]);
	zassert_equal(ctx.rc[1], 0, "EEPROM access failed (%d)", ctx.rc[1]);
	zassert_false(ctx.header_valid[0], "Image header still valid");
	zassert_equal(ctx.rc[2], 0, "Storage initialization failed (%d)", ctx.rc[2]);
	zassert_true(ctx.header_valid[1], "Image header not rewritten");
	zassert_true(ctx.image_default, "Default image not written");
	zassert_equal(ctx.rc[3], 0, "Read after reboot failed (%d)", ctx.rc[3]);
	zassert_equal(ctx.value[0], default_value, "File not reset to its default content");

	zassert_equal(ctx.rc[4], 0, "UID read failed (%d)", ctx.rc[4]);
	zassert_true(memcmp(ctx.uid, blank_uid, sizeof(ctx.uid)) != 0, "UID not set");
}

ZTEST(sub_iot_storage, test_stale_image_reprovisioned)
{
	bool erase = false;

	zassert_ok(run_on_stack(reprovision, &erase));
	check_reprovisioned();
}

ZTEST(sub_iot_storage, test_erased_eeprom_reprovisioned)
{
	bool erase = true;

	zassert_ok(run_on_stack(reprovision, &erase));
	check_reprovisioned();
}

/* Start from the default image, whatever the tests that ran before wrote */
static void provision_default(void *arg)
{
	ARG_UNUSED(arg);

	ctx.rc[0] = corrupt_header();
	ctx.rc[1] = reboot();
	ctx.rc[2] = read_value(&default_value);
}

static void *storage_setup(void)
{
	zassert_ok(stack_wait_ready(), "Sub-IoT stack not started");

	memset(&ctx, 0, sizeof(ctx));
	zassert_ok(run_on_stack(provision_default, NULL));
	zassert_equal(ctx.rc[0], 0, "EEPROM access failed (%d)", ctx.rc[0]);
	zassert_equal(ctx.rc[1], 0, "Storage initialization failed (%d)", ctx.rc[1]);
	zassert_equal(ctx.rc[2], 0, "Read failed (%d)", ctx.rc[2]);

	return NULL;
}

static void storage_before(void *fixture)
{
	ARG_UNUSED(fixture);

	memset(&ctx, 0, sizeof(ctx));
}

ZTEST_SUITE(sub_iot_storage, NULL, storage_setup, storage_before, NULL, NULL);
