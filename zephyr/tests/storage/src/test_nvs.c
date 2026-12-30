/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the NVS back end of the file system on the flash simulator, whose callbacks cut the
 * power or fail at a chosen operation: the programming of 8 bytes, or the erase of a sector.
 *
 * A power cut jumps out of the code under test. A start puts the default image back in RAM and
 * initializes the storage.
 */

#include <setjmp.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash/flash_simulator.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/ztest.h>

#include "d7ap_fs.h"

#include "storage.h"

#define STORAGE_NODE   DT_CHOSEN(zephyr_sub_iot_storage_partition)
#define STORAGE_OFFSET PARTITION_NODE_OFFSET(STORAGE_NODE)
#define STORAGE_SIZE   DT_REG_SIZE(STORAGE_NODE)
#define SECTOR_SIZE    2048U
#define PROGRAM_SIZE   8U

/* Bytes of the permanent files that the tests change */
#define COUNTER_ADDR 1000U
#define FILE_ADDR    1300U
/* Header of a file that does not exist in the default image */
#define HEADER_ADDR  (FS_FILE_HEADERS_ADDRESS + (0x45U * FS_FILE_HEADER_SIZE))

/* What an interrupted operation leaves: nothing, half of it, or words that read as 0 */
enum tear {
	TEAR_NONE,
	TEAR_HALF,
	TEAR_ZERO,
	TEAR_COUNT,
};

static struct {
	/* Operations since flash_reset() */
	int count;
	/* Operation at which the power is cut, 0 for none */
	int cut_at;
	enum tear tear;
	/* First and last operation that fail, 0 for none */
	int fail_from;
	int fail_to;
	jmp_buf power_cut;
	uint8_t *memory;
} flash;

static const struct device *const flash_dev = DEVICE_DT_GET(DT_MTD_FROM_PARTITION(STORAGE_NODE));

static struct image image;

static void flash_reset(void)
{
	flash.count = 0;
	flash.cut_at = 0;
	flash.fail_from = 0;
	flash.fail_to = 0;
}

/* Returns whether the operation that starts fails. Does not return when the power is cut. */
static bool flash_operation(uint8_t *memory, const uint8_t *data, size_t size)
{
	flash.count++;

	if (flash.count == flash.cut_at) {
		if (flash.tear == TEAR_ZERO) {
			memset(memory, 0, size);
		} else if ((flash.tear == TEAR_HALF) && (data != NULL)) {
			/* The simulator gives the first byte only */
			memory[0] = *data;
		} else if (flash.tear == TEAR_HALF) {
			memset(memory, 0xff, size / 2U);
		}
		longjmp(flash.power_cut, 1);
	}

	return (flash.fail_from != 0) && (flash.count >= flash.fail_from) &&
	       (flash.count <= flash.fail_to);
}

static int flash_write_byte(const struct device *dev, off_t offset, uint8_t data)
{
	ARG_UNUSED(dev);

	if (((offset % PROGRAM_SIZE) == 0U) &&
	    flash_operation(&flash.memory[offset], &data, PROGRAM_SIZE)) {
		return -EIO;
	}

	return data;
}

static int flash_erase_unit(const struct device *dev, off_t offset)
{
	ARG_UNUSED(dev);

	if (flash_operation(&flash.memory[offset], NULL, SECTOR_SIZE)) {
		return -EIO;
	}
	memset(&flash.memory[offset], 0xff, SECTOR_SIZE);

	return 0;
}

static const struct flash_simulator_cb flash_callbacks = {
	.write_byte = flash_write_byte,
	.erase_unit = flash_erase_unit,
};

static uint8_t *partition(void)
{
	return &flash.memory[STORAGE_OFFSET];
}

static int start(const struct image *defaults)
{
	memcpy(d7ap_fs_metadata, defaults->metadata, sizeof(defaults->metadata));
	memcpy(d7ap_files_data, defaults->files, sizeof(defaults->files));

	return sub_iot_storage_init();
}

/* Start with the power cut at an operation. Returns false when it completed before that. */
static bool start_interrupted(const struct image *defaults, int cut_at)
{
	flash_reset();
	flash.cut_at = cut_at;
	if (setjmp(flash.power_cut) != 0) {
		flash_reset();
		return true;
	}

	zassert_ok(start(defaults));
	flash_reset();

	return false;
}

/* The files in RAM, which are what the stack reads */
static void image_get(struct image *files)
{
	zassert_ok(blockdevice_read(metadata_blockdevice, files->metadata, 0,
				    sizeof(files->metadata)));
	zassert_ok(blockdevice_read(persistent_files_blockdevice, files->files, 0,
				    sizeof(files->files)));
}

static bool image_is(const struct image *expected)
{
	image_get(&image);

	return memcmp(&image, expected, sizeof(image)) == 0;
}

static int counter_write(uint32_t value)
{
	return blockdevice_program(persistent_files_blockdevice, (const uint8_t *)&value,
				   COUNTER_ADDR, sizeof(value));
}

static uint32_t counter_read(void)
{
	uint32_t value = 0U;

	zassert_ok(blockdevice_read(persistent_files_blockdevice, (uint8_t *)&value, COUNTER_ADDR,
				    sizeof(value)));

	return value;
}

/* Change a file header, and a file that is in three blocks */
static void change_files(uint8_t seed)
{
	uint8_t data[70];

	memset(data, seed, sizeof(data));
	zassert_ok(
		blockdevice_program(metadata_blockdevice, data, HEADER_ADDR, FS_FILE_HEADER_SIZE));
	zassert_ok(
		blockdevice_program(persistent_files_blockdevice, data, FILE_ADDR, sizeof(data)));
}

/* The storage works: what is written is there after a restart */
static void check_usable(const struct image *defaults, int step)
{
	uint32_t value = counter_read() + 1000000U;

	zassert_ok(counter_write(value), "Write failed at %d", step);
	zassert_ok(start(defaults));
	zassert_equal(counter_read(), value, "Write lost at %d", step);
}

/* Erased flash */
static void storage_erase(void)
{
	size_t size;

	flash_reset();
	flash.memory = flash_simulator_get_memory(flash_dev, &size);
	flash_simulator_set_callbacks(flash_dev, &flash_callbacks);
	memset(partition(), 0xff, STORAGE_SIZE);
	zassert_ok(start(&default_image));
	zassert_true(image_is(&default_image));
}

ZTEST(sub_iot_storage, test_kept_over_restart)
{
	static struct image changed;

	storage_erase();
	change_files(0x5a);
	image_get(&changed);

	for (int i = 0; i < 3; i++) {
		zassert_ok(start(&default_image));
		zassert_true(image_is(&changed), "Files not kept");
	}

	/* Nothing is written when nothing changes */
	flash_reset();
	change_files(0x5a);
	zassert_equal(flash.count, 0, "Unchanged files written");
}

/*
 * The scan statistics are at the end of the DLL status file. The physical layer updates them often,
 * so a write of only them stays in RAM. A write of the whole file is stored.
 */
ZTEST(sub_iot_storage, test_scan_statistics_not_stored)
{
	uint8_t file[D7A_FILE_DLL_STATUS_SIZE];
	uint8_t data[D7A_FILE_DLL_STATUS_SIZE];
	uint8_t stats[4];
	uint32_t file_addr;
	uint32_t stats_addr;

	storage_erase();
	/* The storage finds the file with it. Only the first call does something. */
	fs_init();
	file_addr = fs_get_address(D7A_FILE_DLL_STATUS_FILE_ID) + sizeof(d7ap_fs_file_header_t);
	stats_addr = file_addr + sizeof(file) - sizeof(stats);

	flash_reset();
	for (uint8_t i = 1U; i <= 3U; i++) {
		memset(stats, i, sizeof(stats));
		zassert_ok(blockdevice_program(persistent_files_blockdevice, stats, stats_addr,
					       sizeof(stats)));
		zassert_ok(blockdevice_read(persistent_files_blockdevice, data, stats_addr,
					    sizeof(stats)));
		zassert_mem_equal(data, stats, sizeof(stats), "Statistics not read back");
	}
	zassert_equal(flash.count, 0, "Statistics written to flash");

	zassert_ok(start(&default_image));
	zassert_true(image_is(&default_image), "Statistics stored");

	for (size_t i = 0U; i < sizeof(file); i++) {
		file[i] = 0xa0U + i;
	}
	zassert_ok(blockdevice_program(persistent_files_blockdevice, file, file_addr,
				       sizeof(file)));
	zassert_ok(start(&default_image));
	zassert_ok(blockdevice_read(persistent_files_blockdevice, data, file_addr, sizeof(data)));
	zassert_mem_equal(data, file, sizeof(file), "Written file not stored");
}

ZTEST(sub_iot_storage, test_out_of_range)
{
	uint8_t data[2] = {0};
	uint32_t size = persistent_files_blockdevice->size;

	storage_erase();
	zassert_ok(blockdevice_program(persistent_files_blockdevice, data, size - 2U, 2));
	zassert_not_equal(blockdevice_program(persistent_files_blockdevice, data, size - 1U, 2), 0);
	zassert_not_equal(blockdevice_program(persistent_files_blockdevice, data, UINT32_MAX, 2),
			  0);
}

/* A firmware with other default files */
static const struct image *new_default_image(void)
{
	static struct image new_image;

	new_image = default_image;
	new_image.files[sizeof(new_image.files) - 1U] ^= 0xffU;
	new_image.files[FILE_ADDR] ^= 0xffU;

	return &new_image;
}

ZTEST(sub_iot_storage, test_changed_default_image)
{
	const struct image *new_image = new_default_image();

	storage_erase();
	change_files(0x5a);

	zassert_ok(start(new_image));
	zassert_true(image_is(new_image), "Files of another firmware used");
	check_usable(new_image, 0);

	zassert_ok(start(&default_image));
	zassert_true(image_is(&default_image), "Files of another firmware used");
}

ZTEST(sub_iot_storage, test_power_cut_new_firmware)
{
	static uint8_t flash_before[STORAGE_SIZE];
	static struct image changed;
	const struct image *new_image = new_default_image();
	bool interrupted = true;
	int cut;

	storage_erase();
	for (uint32_t i = 0U; i < 300U; i++) {
		zassert_ok(counter_write(i));
	}
	change_files(0x5a);
	image_get(&changed);
	memcpy(flash_before, partition(), STORAGE_SIZE);

	for (enum tear tear = TEAR_NONE; tear < TEAR_COUNT; tear++) {
		flash.tear = tear;
		interrupted = true;
		for (cut = 1; interrupted; cut++) {
			memcpy(partition(), flash_before, STORAGE_SIZE);
			interrupted = start_interrupted(new_image, cut);
			zassert_ok(start(new_image));
			zassert_true(image_is(new_image), "Mixed files at %d", cut);
			check_usable(new_image, cut);

			/* The boot loader brings the previous firmware back */
			memcpy(partition(), flash_before, STORAGE_SIZE);
			(void)start_interrupted(new_image, cut);
			zassert_ok(start(&default_image));
			zassert_true(image_is(&changed) || image_is(&default_image),
				     "Mixed files in the previous firmware at %d", cut);
			check_usable(&default_image, cut);
		}
		zassert_true(cut > 5, "Not interrupted");
	}
}

ZTEST(sub_iot_storage, test_power_cut_first_boot)
{
	bool interrupted;
	int cut;

	for (enum tear tear = TEAR_NONE; tear < TEAR_COUNT; tear++) {
		flash.tear = tear;
		interrupted = true;
		for (cut = 1; interrupted; cut++) {
			storage_erase();
			memset(partition(), 0xff, STORAGE_SIZE);
			interrupted = start_interrupted(&default_image, cut);
			zassert_ok(start(&default_image));
			zassert_true(image_is(&default_image));
			check_usable(&default_image, cut);
		}
		zassert_true(cut > 2, "Not interrupted");
	}
}

/* Writes that start a new sector and collect the oldest one, over and over */
#define FIRST_WRITES 300U
#define NEXT_WRITES  60U

static uint32_t written;

/* Returns false when all writes were done before the power cut */
static bool writes_interrupted(int cut_at)
{
	flash_reset();
	flash.cut_at = cut_at;
	written = FIRST_WRITES;
	if (setjmp(flash.power_cut) != 0) {
		flash_reset();
		return true;
	}

	while (written < (FIRST_WRITES + NEXT_WRITES)) {
		zassert_ok(counter_write(written + 1U));
		written++;
	}
	flash_reset();

	return false;
}

/* After a power cut: the last write is there or not, and nothing else changed */
static void check_writes(struct image *expected, int cut, int second_cut)
{
	uint32_t value = counter_read();

	zassert_true((value == written) || (value == (written + 1U)),
		     "Counter %u after %u writes, cut at %d and %d", value, written, cut,
		     second_cut);
	memcpy(&expected->files[COUNTER_ADDR], &value, sizeof(value));
	zassert_true(image_is(expected), "Files changed, cut at %d and %d", cut, second_cut);
}

static void prepare_writes(uint8_t *flash_before, struct image *expected)
{
	storage_erase();
	change_files(0x5a);
	for (uint32_t i = 1U; i <= FIRST_WRITES; i++) {
		zassert_ok(counter_write(i));
	}
	image_get(expected);
	memcpy(flash_before, partition(), STORAGE_SIZE);
}

ZTEST(sub_iot_storage, test_power_cut_write)
{
	static uint8_t flash_before[STORAGE_SIZE];
	static uint8_t flash_cut[STORAGE_SIZE];
	static struct image expected;
	bool interrupted;
	int cut;

	prepare_writes(flash_before, &expected);

	for (enum tear tear = TEAR_NONE; tear < TEAR_COUNT; tear++) {
		interrupted = true;
		for (cut = 1; interrupted; cut++) {
			memcpy(partition(), flash_before, STORAGE_SIZE);
			zassert_ok(start(&default_image));
			flash.tear = tear;
			interrupted = writes_interrupted(cut);
			memcpy(flash_cut, partition(), STORAGE_SIZE);

			zassert_ok(start(&default_image));
			check_writes(&expected, cut, 0);
			check_usable(&default_image, cut);

			/* The start after it is interrupted too */
			for (int second_cut = 1;; second_cut++) {
				memcpy(partition(), flash_cut, STORAGE_SIZE);
				if (!start_interrupted(&default_image, second_cut)) {
					break;
				}
				zassert_ok(start(&default_image));
				check_writes(&expected, cut, second_cut);
			}
		}
		zassert_true(cut > NEXT_WRITES, "Not interrupted");
	}
}

/* A single operation that fails while the start repairs an interrupted write: no file is lost */
ZTEST(sub_iot_storage, test_start_error)
{
	static uint8_t flash_before[STORAGE_SIZE];
	static uint8_t flash_cut[STORAGE_SIZE];
	static struct image expected;
	bool interrupted = true;
	int failures = 0;
	int operations;
	int cut;

	prepare_writes(flash_before, &expected);
	flash.tear = TEAR_NONE;

	for (cut = 1; interrupted; cut++) {
		memcpy(partition(), flash_before, STORAGE_SIZE);
		zassert_ok(start(&default_image));
		interrupted = writes_interrupted(cut);
		memcpy(flash_cut, partition(), STORAGE_SIZE);

		flash_reset();
		zassert_ok(start(&default_image));
		operations = flash.count;

		for (int fail = 1; fail <= operations; fail++) {
			memcpy(partition(), flash_cut, STORAGE_SIZE);
			flash_reset();
			flash.fail_from = fail;
			flash.fail_to = fail;
			zassert_ok(start(&default_image));
			flash_reset();
			check_writes(&expected, cut, fail);
			failures++;
		}
	}
	zassert_true(failures > 0, "Nothing to repair");
}

/* A single operation that fails is hidden: the write is done again */
ZTEST(sub_iot_storage, test_write_error)
{
	static uint8_t flash_before[STORAGE_SIZE];
	static struct image expected;
	uint32_t last = FIRST_WRITES + NEXT_WRITES;
	int operations;

	prepare_writes(flash_before, &expected);
	memcpy(&expected.files[COUNTER_ADDR], &last, sizeof(last));

	flash_reset();
	for (uint32_t i = FIRST_WRITES + 1U; i <= last; i++) {
		zassert_ok(counter_write(i));
	}
	operations = flash.count;

	for (int fail = 1; fail <= operations; fail++) {
		memcpy(partition(), flash_before, STORAGE_SIZE);
		zassert_ok(start(&default_image));
		flash_reset();
		flash.fail_from = fail;
		flash.fail_to = fail;
		for (uint32_t i = FIRST_WRITES + 1U; i <= last; i++) {
			zassert_ok(counter_write(i), "Write failed at %d", fail);
		}
		flash_reset();

		zassert_ok(start(&default_image));
		zassert_true(image_is(&expected), "Files lost at %d", fail);
	}
}

/* A flash that stops working is reported, and used again once it works */
ZTEST(sub_iot_storage, test_lasting_write_error)
{
	storage_erase();
	zassert_ok(counter_write(1U));

	flash_reset();
	flash.fail_from = 1;
	flash.fail_to = INT_MAX;
	for (int i = 0; i < 3; i++) {
		zassert_not_equal(counter_write(2U), 0, "Error not reported");
		zassert_equal(counter_read(), 1U, "File changed by a write that failed");
	}

	flash_reset();
	zassert_ok(counter_write(3U));
	zassert_ok(start(&default_image));
	zassert_equal(counter_read(), 3U);
}

/* Without a working flash, the device starts with the default files and keeps changes in RAM */
ZTEST(sub_iot_storage, test_dead_flash)
{
	storage_erase();
	memset(partition(), 0, STORAGE_SIZE);
	flash.fail_from = 1;
	flash.fail_to = INT_MAX;

	zassert_ok(start(&default_image), "The stack would not start");
	zassert_true(image_is(&default_image));
	zassert_ok(counter_write(7U));
	zassert_equal(counter_read(), 7U);
}

ZTEST(sub_iot_storage, test_damaged_partition)
{
	uint32_t noise = 1U;

	storage_erase();
	for (int i = 0; i < 200; i++) {
		change_files(i);
		/* All zeros, then noise in a growing part of the partition */
		for (size_t pos = 0; pos < STORAGE_SIZE; pos++) {
			noise = (noise * 1103515245U) + 12345U;
			if (i == 0) {
				partition()[pos] = 0U;
			} else if (((noise >> 8) % 200U) < (uint32_t)i) {
				partition()[pos] = (uint8_t)(noise >> 16);
			}
		}

		zassert_ok(start(&default_image));
		check_usable(&default_image, i);
	}
}

/* All blocks differ from the default image, and all are written several times */
ZTEST(sub_iot_storage, test_all_blocks_changed)
{
	static struct image changed;
	size_t metadata_size =
		FS_FILE_HEADERS_ADDRESS + (FRAMEWORK_FS_FILE_COUNT * FS_FILE_HEADER_SIZE);

	storage_erase();
	for (uint8_t round = 1U; round <= 10U; round++) {
		image_get(&changed);
		for (size_t i = 0; i < metadata_size; i++) {
			changed.metadata[i] = default_image.metadata[i] ^ round;
		}
		for (size_t i = 0; i < sizeof(changed.files); i++) {
			changed.files[i] = default_image.files[i] ^ round;
		}
		zassert_ok(blockdevice_program(metadata_blockdevice, changed.metadata, 0,
					       metadata_size));
		zassert_ok(blockdevice_program(persistent_files_blockdevice, changed.files, 0,
					       sizeof(changed.files)));
		zassert_true(image_is(&changed));

		zassert_ok(start(&default_image));
		zassert_true(image_is(&changed), "Files lost in round %u", round);
	}
}
