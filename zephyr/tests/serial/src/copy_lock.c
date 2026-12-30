/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Notes the length of the copies to and from the FIFOs of the stack. A UART without FIFO loses a
 * byte when its interrupt waits for the copy of a whole frame, so the stack may only copy a few
 * bytes with the interrupts locked. The emulated UART does not lose bytes this way.
 */

#include <zephyr/irq.h>
#include <zephyr/sys/util.h>

#include "fifo.h"

#include "copy_lock.h"

static size_t longest[2];

error_t __real_fifo_put(fifo_t *fifo, uint8_t *data, uint16_t len);
error_t __real_fifo_pop(fifo_t *fifo, uint8_t *buffer, uint16_t len);
error_t __real_fifo_peek(fifo_t *fifo, uint8_t *buffer, uint16_t offset, uint16_t len);

void copy_lock_reset(void)
{
	longest[false] = 0U;
	longest[true] = 0U;
}

size_t copy_lock_longest(bool irq_locked)
{
	return longest[irq_locked];
}

static void note_copy(uint16_t len)
{
	unsigned int key = irq_lock();
	bool locked = !arch_irq_unlocked(key);

	longest[locked] = MAX(longest[locked], len);
	irq_unlock(key);
}

error_t __wrap_fifo_put(fifo_t *fifo, uint8_t *data, uint16_t len)
{
	note_copy(len);

	return __real_fifo_put(fifo, data, len);
}

error_t __wrap_fifo_pop(fifo_t *fifo, uint8_t *buffer, uint16_t len)
{
	note_copy(len);

	return __real_fifo_pop(fifo, buffer, len);
}

error_t __wrap_fifo_peek(fifo_t *fifo, uint8_t *buffer, uint16_t offset, uint16_t len)
{
	note_copy(len);

	return __real_fifo_peek(fifo, buffer, offset, len);
}
