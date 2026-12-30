/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Internal interfaces between the parts of the Sub-IoT platform layer */

#ifndef SUB_IOT_ZEPHYR_PLATFORM_SUB_IOT_PLATFORM_H_
#define SUB_IOT_ZEPHYR_PLATFORM_SUB_IOT_PLATFORM_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>

/**
 * @brief Work queue running the Sub-IoT stack.
 *
 * All stack tasks, timer events and radio events run on its thread.
 */
extern struct k_work_q sub_iot_work_q;

/** @brief Start the Sub-IoT work queue. */
void sub_iot_work_q_start(void);

/**
 * @brief Whether the stack has work queued: a posted task, or a timer event that expired.
 *
 * Call it on the work queue. Work it has queued runs before an item submitted next.
 */
bool sub_iot_sched_busy(void);

/**
 * @brief Restart the device after an error the stack cannot recover from.
 *
 * Log the reason first: the log is flushed before the restart. Without
 * CONFIG_SUB_IOT_ASSERT_REBOOT, this is a kernel panic instead, and only returns when that does,
 * as in a test.
 */
void sub_iot_restart(void);

/**
 * @brief Initialize the block devices of the file system.
 *
 * Writes the default file system to the EEPROM or the flash when needed. The watchdog runs already:
 * feed it with hw_watchdog_feed() while this takes long.
 *
 * @return 0 on success, negative errno code on failure.
 */
int sub_iot_storage_init(void);

/**
 * @brief Decode the first data byte of a FEC coded D7AP frame.
 *
 * Stateless, so the radio driver can call it while the stack decodes
 * another frame with the Sub-IoT FEC decoder.
 *
 * @param data First 4 bytes of the frame, de-whitened.
 *
 * @return The first data byte: the length of the frame.
 */
uint8_t sub_iot_phy_fec_first_byte(const uint8_t *data);

/**
 * @brief Codes a D7AP frame for the radio a few bytes at a time.
 *
 * Gives the same bytes as fec_encode(), with FEC coding, and pn9_encode() of
 * Sub-IoT, from the data as it is when they are read, so frames go out while
 * they are coded.
 */
struct sub_iot_phy_coder {
	const uint8_t *data;
	uint16_t len;
	/* Data bytes coded so far, the trellis terminator included */
	uint16_t pos;
	/* Data bytes to code, the trellis terminator included */
	uint16_t total;
	uint16_t pn9;
	uint8_t fec_state;
	bool fec;
	/* Coded bytes of the last two data bytes, with FEC coding */
	uint8_t group[4];
	uint8_t group_pos;
};

/**
 * @brief Start coding a frame.
 *
 * @param coder Coder.
 * @param data Frame, which must stay unchanged until it is coded.
 * @param len Number of bytes of the frame.
 * @param fec Code it with FEC, as well as whitening it.
 */
void sub_iot_phy_coder_init(struct sub_iot_phy_coder *coder, const uint8_t *data, uint16_t len,
			    bool fec);

/**
 * @brief Get the next coded bytes of a frame.
 *
 * @param coder Coder.
 * @param out Where to write them.
 * @param size Most bytes to write.
 *
 * @return Number of bytes written, less than @p size once the frame is coded.
 */
size_t sub_iot_phy_coder_read(struct sub_iot_phy_coder *coder, uint8_t *out, size_t size);

#endif /* SUB_IOT_ZEPHYR_PLATFORM_SUB_IOT_PLATFORM_H_ */
