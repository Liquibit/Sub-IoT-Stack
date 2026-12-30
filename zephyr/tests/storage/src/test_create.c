/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Creation and write of files on a storage that loses power or fails.
 *
 * The file system of the stack starts only once. The test builds its own copy of it, which can
 * start again, on block devices that write byte by byte as the EEPROM of an STM32L0 does.
 */

#include <errno.h>
#include <setjmp.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "storage.h"

#define fs_register_block_device test_fs_register_block_device
#define fs_get_address           test_fs_get_address
#define fs_init                  test_fs_init
#define fs_init_file             test_fs_init_file
#define fs_read_file             test_fs_read_file
#define fs_write_file            test_fs_write_file
#define fs_file_stat             test_fs_file_stat

#undef PLATFORM_METADATA_BLOCKDEVICE
#undef PLATFORM_PERMANENT_BLOCKDEVICE
#undef PLATFORM_VOLATILE_BLOCKDEVICE
#define PLATFORM_METADATA_BLOCKDEVICE  (&metadata_bd.base)
#define PLATFORM_PERMANENT_BLOCKDEVICE (&permanent_bd.base)
#define PLATFORM_VOLATILE_BLOCKDEVICE  (&volatile_bd.base)

struct test_bd {
	blockdevice_t base;
	uint8_t data[512 + (FRAMEWORK_FS_FILE_COUNT * 9)];
};

static struct {
	/* Bytes to write until the power is cut or a write fails, no limit when negative */
	int bytes_left;
	bool fail;
	jmp_buf power_cut;
} storage;

static error_t test_bd_init(blockdevice_t *bd)
{
	ARG_UNUSED(bd);

	return SUCCESS;
}

static error_t test_bd_read(blockdevice_t *bd, uint8_t *data, uint32_t addr, uint32_t size)
{
	struct test_bd *test_bd = CONTAINER_OF(bd, struct test_bd, base);

	memcpy(data, &test_bd->data[addr], size);

	return SUCCESS;
}

static error_t test_bd_program(blockdevice_t *bd, const uint8_t *data, uint32_t addr, uint32_t size)
{
	struct test_bd *test_bd = CONTAINER_OF(bd, struct test_bd, base);

	for (uint32_t i = 0; i < size; i++) {
		if (storage.bytes_left == 0) {
			if (storage.fail) {
				return -FAIL;
			}
			longjmp(storage.power_cut, 1);
		}
		if (storage.bytes_left > 0) {
			storage.bytes_left--;
		}
		test_bd->data[addr + i] = data[i];
	}

	return SUCCESS;
}

static blockdevice_driver_t test_bd_driver = {
	.init = test_bd_init,
	.read = test_bd_read,
	.program = test_bd_program,
	.write_block_size = UINT32_MAX,
};

static struct test_bd metadata_bd = {
	.base = {.driver = &test_bd_driver, .size = sizeof(metadata_bd.data)},
};
static struct test_bd permanent_bd = {
	.base = {.driver = &test_bd_driver, .size = sizeof(permanent_bd.data)},
};
static struct test_bd volatile_bd = {
	.base = {.driver = &test_bd_driver, .size = sizeof(volatile_bd.data)},
};

#include "fs.c"

#define FIRST_FILE  0x00
#define NEW_FILE    0x42
#define NEXT_FILE   0x43
#define LAST_FILE   0x44
#define FILE_LENGTH 30

static const uint8_t first_data[] = {0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7};
static uint8_t new_data[FILE_LENGTH];

static void restart(void)
{
	storage.bytes_left = -1;
	is_fs_init_completed = false;
	memset(bd_data_offset, 0, sizeof(bd_data_offset));
	fs_init();
}

/* An empty file system with one file */
static void format(void)
{
	static const uint8_t magic[] = FS_MAGIC_NUMBER;

	memset(metadata_bd.data, 0, sizeof(metadata_bd.data));
	memcpy(metadata_bd.data, magic, sizeof(magic));
	memset(permanent_bd.data, 0, sizeof(permanent_bd.data));
	for (size_t i = 0; i < sizeof(new_data); i++) {
		new_data[i] = 0x11U + i;
	}

	restart();
	zassert_ok(fs_init_file(FIRST_FILE, FS_BLOCKDEVICE_TYPE_PERMANENT, first_data,
				sizeof(first_data), sizeof(first_data)));
}

static int create(uint8_t file_id)
{
	return fs_init_file(file_id, FS_BLOCKDEVICE_TYPE_PERMANENT, new_data, sizeof(new_data),
			    sizeof(new_data));
}

static void check_file(uint8_t file_id, const uint8_t *data, size_t len, int step)
{
	uint8_t buf[FILE_LENGTH];

	zassert_ok(fs_read_file(file_id, 0, buf, len), "File 0x%02x lost at %d", file_id, step);
	zassert_mem_equal(buf, data, len, "File 0x%02x damaged at %d", file_id, step);
}

ZTEST(sub_iot_storage, test_create_interrupted)
{
	/* Changed between setjmp() and longjmp() */
	static int cut;
	static bool completed;

	completed = false;
	for (cut = 0; !completed; cut++) {
		format();

		if (setjmp(storage.power_cut) == 0) {
			storage.bytes_left = cut;
			zassert_ok(create(NEW_FILE));
			completed = true;
		}

		restart();
		if (fs_file_stat(NEW_FILE) == NULL) {
			zassert_ok(create(NEW_FILE), "Not created again after %d bytes", cut);
		}
		zassert_ok(create(NEXT_FILE));

		restart();
		check_file(FIRST_FILE, first_data, sizeof(first_data), cut);
		check_file(NEW_FILE, new_data, sizeof(new_data), cut);
		check_file(NEXT_FILE, new_data, sizeof(new_data), cut);
	}

	zassert_true(cut > FILE_LENGTH, "Not interrupted");
}

ZTEST(sub_iot_storage, test_create_failed)
{
	int left;
	int rc;

	storage.fail = true;
	for (left = 0;; left++) {
		format();
		storage.bytes_left = left;
		rc = create(NEW_FILE);
		storage.bytes_left = -1;
		if (rc == 0) {
			break;
		}

		zassert_is_null(fs_file_stat(NEW_FILE), "File exists after an error");
		zassert_ok(create(NEW_FILE));
		check_file(FIRST_FILE, first_data, sizeof(first_data), left);
		check_file(NEW_FILE, new_data, sizeof(new_data), left);
	}
	storage.fail = false;

	zassert_true(left >= FILE_LENGTH, "Errors not reported");
}

/*
 * A damaged file header does not affect the other files, also not when the file is created again.
 * The first byte is the index of the block device, the next ones are the length and the address.
 */
ZTEST(sub_iot_storage, test_damaged_header)
{
	uint8_t *header =
		&metadata_bd.data[FS_FILE_HEADERS_ADDRESS + (NEW_FILE * FS_FILE_HEADER_SIZE)];
	uint8_t old_data[FILE_LENGTH];

	for (size_t i = 0; i < FS_FILE_HEADER_SIZE; i++) {
		format();
		zassert_ok(create(NEW_FILE));
		memcpy(old_data, new_data, sizeof(old_data));
		zassert_ok(create(NEXT_FILE));
		header[i] = 0xff;

		restart();
		if (i == 0U) {
			zassert_is_null(fs_file_stat(NEW_FILE), "Damaged header used");
			new_data[0] ^= 0xffU;
			zassert_ok(create(NEW_FILE));
			check_file(NEW_FILE, new_data, sizeof(new_data), i);
		}
		zassert_ok(create(LAST_FILE), "No new files after damage at %zu", i);
		check_file(FIRST_FILE, first_data, sizeof(first_data), i);
		check_file(NEXT_FILE, old_data, sizeof(old_data), i);
	}
}

ZTEST(sub_iot_storage, test_write_failed)
{
	format();
	storage.fail = true;
	storage.bytes_left = 0;
	zassert_not_equal(fs_write_file(FIRST_FILE, 0, new_data, 1), 0, "Error not reported");
	storage.bytes_left = -1;
	storage.fail = false;
	zassert_ok(fs_write_file(FIRST_FILE, 0, new_data, 1));
}
