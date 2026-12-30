/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Tests of the Sub-IoT atomic sections (platform/sub_iot.c) */

#include <string.h>

#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/ztest.h>

#include "hwatomic.h"

#include "common.h"

struct atomic_ctx {
	bool irq_locked[5];
	atomic_val_t isr_count[3];
};

static struct atomic_ctx ctx;
static atomic_t isr_count;

static void isr_timer_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);

	atomic_inc(&isr_count);
}

static K_TIMER_DEFINE(isr_timer, isr_timer_handler, NULL);

static bool irq_locked(void)
{
	unsigned int key = irq_lock();
	bool locked = !arch_irq_unlocked(key);

	irq_unlock(key);

	return locked;
}

static void nested_sections(void *arg)
{
	ARG_UNUSED(arg);

	ctx.irq_locked[0] = irq_locked();

	start_atomic();
	ctx.irq_locked[1] = irq_locked();

	start_atomic();
	ctx.irq_locked[2] = irq_locked();

	/* The timer expires, at the latest two kernel ticks later, while interrupts are locked */
	k_timer_start(&isr_timer, K_TICKS(1), K_NO_WAIT);
	k_busy_wait(k_ticks_to_us_ceil32(3));
	ctx.isr_count[0] = atomic_get(&isr_count);

	end_atomic();
	ctx.irq_locked[3] = irq_locked();
	k_busy_wait(k_ticks_to_us_ceil32(1));
	ctx.isr_count[1] = atomic_get(&isr_count);

	/* The pending interrupt is served when the outermost section ends */
	end_atomic();
	ctx.irq_locked[4] = irq_locked();
	ctx.isr_count[2] = atomic_get(&isr_count);
}

ZTEST(sub_iot_atomic, test_nested_sections)
{
	static const bool expected[] = {false, true, true, true, false};

	zassert_ok(run_on_stack(nested_sections, NULL));

	ARRAY_FOR_EACH(expected, i) {
		zassert_equal(ctx.irq_locked[i], expected[i], "Interrupts %slocked at step %zu",
			      ctx.irq_locked[i] ? "" : "not ", i);
	}

	zassert_equal(ctx.isr_count[0], 0, "Interrupt served in an atomic section");
	zassert_equal(ctx.isr_count[1], 0, "Interrupt served in an outer atomic section");
	zassert_equal(ctx.isr_count[2], 1, "Interrupt not served after the atomic section");
}

ZTEST(sub_iot_atomic, test_not_in_atomic_in_thread)
{
	/* No atomic section is left open by the idle work queue */
	zassert_false(irq_locked());
}

static void *atomic_setup(void)
{
	zassert_ok(stack_wait_ready(), "Sub-IoT stack not started");

	return NULL;
}

static void atomic_before(void *fixture)
{
	ARG_UNUSED(fixture);

	memset(&ctx, 0, sizeof(ctx));
	atomic_set(&isr_count, 0);
}

static void atomic_after(void *fixture)
{
	ARG_UNUSED(fixture);

	k_timer_stop(&isr_timer);
}

ZTEST_SUITE(sub_iot_atomic, NULL, atomic_setup, atomic_before, atomic_after, NULL);
