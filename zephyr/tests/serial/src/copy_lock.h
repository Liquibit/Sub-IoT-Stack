/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SUB_IOT_ZEPHYR_TESTS_SERIAL_SRC_COPY_LOCK_H_
#define SUB_IOT_ZEPHYR_TESTS_SERIAL_SRC_COPY_LOCK_H_

#include <stdbool.h>
#include <stddef.h>

/** @brief Forget the copies until now. */
void copy_lock_reset(void);

/**
 * @brief Get the longest copy to or from a FIFO.
 *
 * @param irq_locked Whether to get the longest one made with the interrupts locked, or not.
 *
 * @return Number of bytes.
 */
size_t copy_lock_longest(bool irq_locked);

#endif /* SUB_IOT_ZEPHYR_TESTS_SERIAL_SRC_COPY_LOCK_H_ */
