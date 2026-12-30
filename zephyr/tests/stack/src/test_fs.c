/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Tests of the D7AP file system on the block devices of the platform layer (platform/storage.c) */

#include <errno.h>
#include <string.h>

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "d7ap_fs.h"
#include "errors.h"

#include "common.h"

/* User file of the default file system writable by guests, one byte long */
#define ANTENNA_GAIN_FILE_ID USER_FILE_LORAWAN_ANTENNA_GAIN_FILE_ID

/* Files not defined in the default file system */
#define NEW_FILE_ID       0x45
#define UNDEFINED_FILE_ID 0x43

#define NEW_FILE_LENGTH           8
#define NEW_FILE_ALLOCATED_LENGTH 16

BUILD_ASSERT(NEW_FILE_ID < CONFIG_SUB_IOT_FS_FILE_COUNT, "File ID out of range");

struct fs_ctx {
	int rc[8];
	uint32_t len[4];
	uint8_t data[4][NEW_FILE_ALLOCATED_LENGTH];
	uint8_t uid[D7A_FILE_UID_SIZE];
	uint8_t firmware_version[D7A_FILE_FIRMWARE_VERSION_SIZE];
	d7ap_fs_file_header_t header;
	uint8_t access_class[3];
};

static struct fs_ctx ctx;

static const uint8_t new_file_data[NEW_FILE_LENGTH] = {0x10, 0x32, 0x54, 0x76,
						       0x98, 0xba, 0xdc, 0xfe};

/* Written at offset 4 of the new file */
static const uint8_t update_data[] = {0xca, 0xfe, 0xf0, 0x0d};

static void read_uid(void *arg)
{
	ARG_UNUSED(arg);

	ctx.rc[0] = d7ap_fs_read_uid(ctx.uid);
}

ZTEST(sub_iot_fs, test_uid_from_hwinfo)
{
	uint8_t expected[D7A_FILE_UID_SIZE] = {0};
	ssize_t len = hwinfo_get_device_id(expected, sizeof(expected));

	zassert_true(len > 0, "No device ID (%d)", (int)len);

	/* Shorter device IDs are the least significant bytes of the UID */
	if ((size_t)len < sizeof(expected)) {
		memmove(&expected[sizeof(expected) - len], expected, len);
		memset(expected, 0, sizeof(expected) - len);
	}

	zassert_ok(run_on_stack(read_uid, NULL));
	zassert_equal(ctx.rc[0], 0, "UID read failed (%d)", ctx.rc[0]);
	zassert_mem_equal(ctx.uid, expected, sizeof(expected));

	if (IS_ENABLED(CONFIG_ARCH_POSIX)) {
		/* Device ID set on the command line, see boards/native_sim.conf */
		static const uint8_t native_uid[] = {0, 0, 0, 0, 0x12, 0x34, 0x56, 0x78};

		zassert_mem_equal(ctx.uid, native_uid, sizeof(native_uid));
	}
}

static void read_firmware_version(void *arg)
{
	ARG_UNUSED(arg);

	ctx.len[0] = sizeof(ctx.firmware_version);
	ctx.rc[0] = d7ap_fs_read_file(D7A_FILE_FIRMWARE_VERSION_FILE_ID, 0, ctx.firmware_version,
				      &ctx.len[0], GUEST_AUTH);
}

ZTEST(sub_iot_fs, test_firmware_version_file)
{
	char app_name[D7A_FILE_FIRMWARE_VERSION_APP_NAME_SIZE] = {0};

	strncpy(app_name, CONFIG_SUB_IOT_APP_NAME, sizeof(app_name));

	zassert_ok(run_on_stack(read_firmware_version, NULL));
	zassert_equal(ctx.rc[0], 0, "Read failed (%d)", ctx.rc[0]);
	zassert_equal(ctx.len[0], D7A_FILE_FIRMWARE_VERSION_SIZE);

	/* D7AP version 1.1, then the application name */
	zassert_equal(ctx.firmware_version[0], 1);
	zassert_equal(ctx.firmware_version[1], 1);
	zassert_mem_equal(&ctx.firmware_version[4], app_name, sizeof(app_name));
}

static void access_system_file(void *arg)
{
	uint8_t access_class = 0x11;

	ARG_UNUSED(arg);

	ctx.access_class[0] = d7ap_fs_read_dll_conf_active_access_class();
	ctx.rc[0] = d7ap_fs_write_dll_conf_active_access_class(access_class);
	ctx.access_class[1] = d7ap_fs_read_dll_conf_active_access_class();

	/* Read only for guests */
	ctx.rc[1] = d7ap_fs_write_file(D7A_FILE_DLL_CONF_FILE_ID, 0, &ctx.access_class[0], 1,
				       GUEST_AUTH);
	ctx.len[0] = 1;
	ctx.rc[2] = d7ap_fs_read_file(D7A_FILE_DLL_CONF_FILE_ID, 0, &ctx.access_class[2],
				      &ctx.len[0], GUEST_AUTH);

	/* The key file is neither readable nor writable for guests */
	ctx.len[1] = sizeof(ctx.data[0]);
	ctx.rc[3] = d7ap_fs_read_file(D7A_FILE_NWL_SECURITY_KEY, 0, ctx.data[0], &ctx.len[1],
				      GUEST_AUTH);

	ctx.rc[4] = d7ap_fs_write_dll_conf_active_access_class(ctx.access_class[0]);
}

ZTEST(sub_iot_fs, test_system_file_read_write)
{
	zassert_ok(run_on_stack(access_system_file, NULL));

	zassert_equal(ctx.rc[0], 0, "Write failed (%d)", ctx.rc[0]);
	zassert_equal(ctx.access_class[1], 0x11, "Written value not read back");
	zassert_equal(ctx.rc[1], -EACCES, "Guest wrote a read-only file (%d)", ctx.rc[1]);
	zassert_equal(ctx.rc[2], 0, "Guest read failed (%d)", ctx.rc[2]);
	zassert_equal(ctx.access_class[2], 0x11, "Rejected write changed the file");
	zassert_equal(ctx.rc[3], -EACCES, "Guest read the key file (%d)", ctx.rc[3]);
	zassert_equal(ctx.rc[4], 0, "Restore failed (%d)", ctx.rc[4]);
}

static void access_user_file(void *arg)
{
	uint8_t value;

	ARG_UNUSED(arg);

	ctx.len[0] = sizeof(ctx.data[0]);
	ctx.rc[0] =
		d7ap_fs_read_file(ANTENNA_GAIN_FILE_ID, 0, ctx.data[0], &ctx.len[0], GUEST_AUTH);

	value = ctx.data[0][0] ^ 0xa5;
	ctx.rc[1] = d7ap_fs_write_file(ANTENNA_GAIN_FILE_ID, 0, &value, 1, GUEST_AUTH);
	ctx.len[1] = 1;
	ctx.rc[2] =
		d7ap_fs_read_file(ANTENNA_GAIN_FILE_ID, 0, ctx.data[1], &ctx.len[1], GUEST_AUTH);

	/* Writes past the end of the file are rejected */
	ctx.rc[3] = d7ap_fs_write_file(ANTENNA_GAIN_FILE_ID, 1, &value, 1, ROOT_AUTH);

	ctx.len[2] = 1;
	ctx.rc[4] = d7ap_fs_read_file(UNDEFINED_FILE_ID, 0, ctx.data[2], &ctx.len[2], ROOT_AUTH);

	ctx.rc[5] = d7ap_fs_write_file(ANTENNA_GAIN_FILE_ID, 0, ctx.data[0], 1, ROOT_AUTH);
}

ZTEST(sub_iot_fs, test_user_file_read_write)
{
	zassert_ok(run_on_stack(access_user_file, NULL));

	zassert_equal(ctx.rc[0], 0, "Read failed (%d)", ctx.rc[0]);
	zassert_equal(ctx.len[0], USER_FILE_LORAWAN_ANTENNA_GAIN_SIZE, "File length %u",
		      ctx.len[0]);
	zassert_equal(ctx.rc[1], 0, "Write failed (%d)", ctx.rc[1]);
	zassert_equal(ctx.rc[2], 0, "Read back failed (%d)", ctx.rc[2]);
	zassert_equal(ctx.data[1][0], ctx.data[0][0] ^ 0xa5, "Written value not read back");
	zassert_equal(ctx.rc[3], -EINVAL, "Write past the end accepted (%d)", ctx.rc[3]);
	zassert_equal(ctx.rc[4], -ENOENT, "Undefined file read (%d)", ctx.rc[4]);
	zassert_equal(ctx.rc[5], 0, "Restore failed (%d)", ctx.rc[5]);
}

static void create_file(void *arg)
{
	d7ap_fs_file_header_t header = {
		.action_file_id = 0xff,
		.interface_file_id = 0xff,
		.length = NEW_FILE_LENGTH,
		.allocated_length = NEW_FILE_ALLOCATED_LENGTH,
	};

	ARG_UNUSED(arg);

	header.file_permissions.guest_read = true;
	header.file_permissions.user_read = true;
	header.file_permissions.user_write = true;
	header.file_properties.storage_class = FS_STORAGE_PERMANENT;

	/*
	 * Files cannot be deleted: an earlier run of the test in the same boot may have created
	 * the file. Its initial content is then written again.
	 */
	ctx.rc[0] = d7ap_fs_read_file_header(NEW_FILE_ID, &ctx.header);
	if (ctx.rc[0] == -ENOENT) {
		ctx.rc[1] = d7ap_fs_init_file(NEW_FILE_ID, &header, new_file_data);
	} else {
		ctx.rc[1] = d7ap_fs_write_file(NEW_FILE_ID, 0, new_file_data, NEW_FILE_LENGTH,
					       ROOT_AUTH);
	}
	ctx.rc[2] = d7ap_fs_read_file_header(NEW_FILE_ID, &ctx.header);

	/* Reads are limited to the file length */
	ctx.len[0] = NEW_FILE_ALLOCATED_LENGTH;
	ctx.rc[3] = d7ap_fs_read_file(NEW_FILE_ID, 0, ctx.data[0], &ctx.len[0], GUEST_AUTH);

	ctx.rc[4] = d7ap_fs_write_file(NEW_FILE_ID, 4, update_data, sizeof(update_data), USER_AUTH);
	ctx.len[1] = NEW_FILE_LENGTH;
	ctx.rc[5] = d7ap_fs_read_file(NEW_FILE_ID, 0, ctx.data[1], &ctx.len[1], ROOT_AUTH);

	ctx.rc[6] =
		d7ap_fs_write_file(NEW_FILE_ID, 0, update_data, sizeof(update_data), GUEST_AUTH);
	ctx.rc[7] = d7ap_fs_init_file(NEW_FILE_ID, &header, NULL);
}

ZTEST(sub_iot_fs, test_init_file)
{
	zassert_ok(run_on_stack(create_file, NULL));

	zassert_true(ctx.rc[0] == -ENOENT || ctx.rc[0] == 0, "Header read failed (%d)", ctx.rc[0]);
	zassert_equal(ctx.rc[1], 0, "File creation failed (%d)", ctx.rc[1]);

	zassert_equal(ctx.rc[2], 0, "Header read failed (%d)", ctx.rc[2]);
	zassert_equal(ctx.header.length, NEW_FILE_LENGTH);
	zassert_equal(ctx.header.allocated_length, NEW_FILE_ALLOCATED_LENGTH);
	zassert_equal(ctx.header.file_properties.storage_class, FS_STORAGE_PERMANENT);
	zassert_true(ctx.header.file_permissions.guest_read);
	zassert_false(ctx.header.file_permissions.guest_write);

	zassert_equal(ctx.rc[3], 0, "Read failed (%d)", ctx.rc[3]);
	zassert_equal(ctx.len[0], NEW_FILE_LENGTH, "Read %u bytes", ctx.len[0]);
	zassert_mem_equal(ctx.data[0], new_file_data, NEW_FILE_LENGTH);

	zassert_equal(ctx.rc[4], 0, "Write failed (%d)", ctx.rc[4]);
	zassert_equal(ctx.rc[5], 0, "Read back failed (%d)", ctx.rc[5]);
	zassert_mem_equal(ctx.data[1], new_file_data, 4);
	zassert_mem_equal(&ctx.data[1][4], update_data, sizeof(update_data));

	zassert_equal(ctx.rc[6], -EACCES, "Guest wrote the file (%d)", ctx.rc[6]);
	zassert_equal(ctx.rc[7], -EEXIST, "File created twice (%d)", ctx.rc[7]);
}

static void *fs_setup(void)
{
	zassert_ok(stack_wait_ready(), "Sub-IoT stack not started");

	return NULL;
}

static void fs_before(void *fixture)
{
	ARG_UNUSED(fixture);

	memset(&ctx, 0, sizeof(ctx));
}

ZTEST_SUITE(sub_iot_fs, NULL, fs_setup, fs_before, NULL, NULL);
