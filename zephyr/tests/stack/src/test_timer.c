/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Tests of the Zephyr implementation of the Sub-IoT timer component (platform/scheduler.c) */

#include <errno.h>
#include <string.h>

#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "errors.h"
#include "scheduler.h"
#include "timer.h"

#include "common.h"

/*
 * Maximum delay, in timer ticks, between the fire time of an event and the run of its task.
 * Events fire on the first kernel tick at which the counter reached their fire time, so they
 * are late by less than one kernel tick. On hardware, allow for the interrupt latency.
 */
#define FIRE_TOLERANCE                                                                             \
	(((TIMER_TICKS_PER_SEC - 1) / CONFIG_SYS_CLOCK_TICKS_PER_SEC) +                            \
	 (IS_ENABLED(CONFIG_ARCH_POSIX) ? 0 : 1))

struct timer_ctx {
	timer_tick_t now;
	int rc[TEST_TASK_COUNT + 1];
	bool timer_scheduled[3];
	bool sched_scheduled;
};

static struct timer_ctx ctx;

static void assert_fired_at(size_t index, unsigned int task, timer_tick_t fire_time)
{
	const struct task_record *rec = records_get(index);
	int32_t late = (int32_t)(rec->ran_at - fire_time);

	zassert_equal(rec->index, task, "Record %zu: task %u ran instead of task %u", index,
		      rec->index, task);
	zassert_equal(rec->thread, stack_thread, "Task %u did not run on the work queue", task);
	zassert_true(late >= 0, "Task %u ran %d ticks early", task, -late);
	zassert_true(late <= FIRE_TOLERANCE, "Task %u ran %d ticks late", task, late);
}

static void post_now(void *arg)
{
	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();
	ctx.rc[0] = timer_post_task_prio(test_task(0), 0, DEFAULT_PRIORITY, 0, &ctx);
	ctx.timer_scheduled[0] = timer_is_task_scheduled(test_task(0));
	ctx.sched_scheduled = sched_is_scheduled(test_task(0));
}

ZTEST(sub_iot_timer, test_fire_time_zero_posts_immediately)
{
	zassert_ok(run_on_stack(post_now, NULL));

	zassert_equal(ctx.rc[0], SUCCESS);
	zassert_false(ctx.timer_scheduled[0], "Task with fire time 0 uses a timer event");
	zassert_true(ctx.sched_scheduled, "Task with fire time 0 not posted to the scheduler");

	zassert_ok(records_wait(1, K_MSEC(100)));
	assert_fired_at(0, 0, ctx.now);
	zassert_equal_ptr(records_get(0)->arg, &ctx, "Task argument not passed");
}

static void post_unordered(void *arg)
{
	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();
	ctx.rc[0] = timer_post_task_prio(test_task(2), ctx.now + 30, DEFAULT_PRIORITY, 0, NULL);
	ctx.rc[1] = timer_post_task_prio(test_task(0), ctx.now + 10, DEFAULT_PRIORITY, 0, NULL);
	ctx.rc[2] = timer_post_task_prio(test_task(1), ctx.now + 20, DEFAULT_PRIORITY, 0, NULL);
	for (unsigned int i = 0; i < 3; i++) {
		ctx.timer_scheduled[i] = timer_is_task_scheduled(test_task(i));
	}
}

ZTEST(sub_iot_timer, test_events_fire_in_time_order)
{
	zassert_ok(run_on_stack(post_unordered, NULL));

	for (unsigned int i = 0; i < 3; i++) {
		zassert_equal(ctx.rc[i], SUCCESS, "Post %u failed (%d)", i, ctx.rc[i]);
		zassert_true(ctx.timer_scheduled[i], "Task %u not scheduled", i);
	}

	zassert_ok(records_wait(3, K_MSEC(500)));
	assert_fired_at(0, 0, ctx.now + 10);
	assert_fired_at(1, 1, ctx.now + 20);
	assert_fired_at(2, 2, ctx.now + 30);
}

static void post_and_update(void *arg)
{
	timer_tick_t delay = *(timer_tick_t *)arg;

	ctx.now = timer_get_counter_value();
	ctx.rc[0] = timer_post_task_prio(test_task(0), ctx.now + 40, 3, 0, NULL);
	ctx.rc[1] = timer_post_task_prio(test_task(0), ctx.now + delay, 3, 0, NULL);
}

ZTEST(sub_iot_timer, test_update_pending_event)
{
	timer_tick_t delays[] = {10, 80};

	ARRAY_FOR_EACH(delays, i) {
		zassert_ok(records_reset());
		zassert_ok(run_on_stack(post_and_update, &delays[i]));
		zassert_equal(ctx.rc[0], SUCCESS);
		zassert_equal(ctx.rc[1], SUCCESS, "Update with the same priority failed (%d)",
			      ctx.rc[1]);

		zassert_ok(records_wait(1, K_MSEC(500)));
		assert_fired_at(0, 0, ctx.now + delays[i]);

		/* The update replaced the event: the task does not run a second time */
		k_msleep(150);
		zassert_equal(records_count(), 1, "Task ran %zu times", records_count());
	}
}

static void post_other_priority(void *arg)
{
	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();
	ctx.rc[0] = timer_post_task_prio(test_task(0), ctx.now + 60, DEFAULT_PRIORITY, 0, NULL);
	ctx.rc[1] = timer_post_task_prio(test_task(0), ctx.now + 20, MAX_PRIORITY, 0, NULL);
	ctx.rc[2] = timer_post_task_prio(test_task(1), ctx.now + 20, MIN_PRIORITY + 1, 0, NULL);
	ctx.timer_scheduled[1] = timer_is_task_scheduled(test_task(1));
}

ZTEST(sub_iot_timer, test_update_with_other_priority_fails)
{
	zassert_ok(run_on_stack(post_other_priority, NULL));

	zassert_equal(ctx.rc[0], SUCCESS);
	zassert_equal(ctx.rc[1], EALREADY, "Expected EALREADY, got %d", ctx.rc[1]);
	zassert_equal(ctx.rc[2], EINVAL, "Expected EINVAL for an invalid priority, got %d",
		      ctx.rc[2]);
	zassert_false(ctx.timer_scheduled[1]);

	/* The pending event is left unchanged */
	zassert_ok(records_wait(1, K_MSEC(500)));
	assert_fired_at(0, 0, ctx.now + 60);
	k_msleep(50);
	zassert_equal(records_count(), 1);
}

static void unregistered_task(void *arg)
{
	ARG_UNUSED(arg);
}

static void post_all_events(void *arg)
{
	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();

	for (size_t i = 0; i < TEST_TASK_COUNT; i++) {
		ctx.rc[i] = timer_post_task_prio(test_task(i), ctx.now + 1000 + i, DEFAULT_PRIORITY,
						 0, NULL);
	}

	ctx.rc[TEST_TASK_COUNT] =
		timer_post_task_prio(&unregistered_task, ctx.now + 1000, DEFAULT_PRIORITY, 0, NULL);
}

ZTEST(sub_iot_timer, test_event_per_task)
{
	/* Each registered task can have an event pending, there is no separate event table */
	zassert_ok(run_on_stack(post_all_events, NULL));

	for (size_t i = 0; i < TEST_TASK_COUNT; i++) {
		zassert_equal(ctx.rc[i], SUCCESS, "Event %zu not accepted (%d)", i, ctx.rc[i]);
	}

	zassert_equal(ctx.rc[TEST_TASK_COUNT], EINVAL,
		      "Expected EINVAL for an unregistered task, got %d", ctx.rc[TEST_TASK_COUNT]);
}

static void post_periodic(void *arg)
{
	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();
	ctx.rc[0] = timer_post_task_prio(test_task(0), ctx.now + 20, DEFAULT_PRIORITY, 50, NULL);
}

static void cancel_periodic(void *arg)
{
	ARG_UNUSED(arg);

	ctx.timer_scheduled[0] = timer_is_task_scheduled(test_task(0));
	ctx.rc[1] = timer_cancel_task(test_task(0));
	ctx.timer_scheduled[1] = timer_is_task_scheduled(test_task(0));
}

ZTEST(sub_iot_timer, test_periodic_event)
{
	zassert_ok(run_on_stack(post_periodic, NULL));
	zassert_equal(ctx.rc[0], SUCCESS);

	/* The event is re-armed one period after it fired */
	zassert_ok(records_wait(3, K_MSEC(500)));
	assert_fired_at(0, 0, ctx.now + 20);
	assert_fired_at(1, 0, records_get(0)->ran_at + 50);
	assert_fired_at(2, 0, records_get(1)->ran_at + 50);

	zassert_ok(run_on_stack(cancel_periodic, NULL));
	zassert_true(ctx.timer_scheduled[0], "Periodic event not re-armed");
	zassert_equal(ctx.rc[1], SUCCESS);
	zassert_false(ctx.timer_scheduled[1]);

	k_msleep(200);
	zassert_equal(records_count(), 3, "Cancelled periodic task ran again");
}

static void post_and_cancel(void *arg)
{
	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();
	ctx.rc[0] = timer_post_task_prio(test_task(0), ctx.now + 50, DEFAULT_PRIORITY, 0, NULL);
	ctx.timer_scheduled[0] = timer_is_task_scheduled(test_task(0));
	ctx.timer_scheduled[1] = timer_is_task_scheduled(test_task(1));
	ctx.rc[1] = timer_cancel_task(test_task(0));
	ctx.timer_scheduled[2] = timer_is_task_scheduled(test_task(0));
	ctx.rc[2] = timer_cancel_task(test_task(0));
}

ZTEST(sub_iot_timer, test_cancel_task)
{
	zassert_ok(run_on_stack(post_and_cancel, NULL));

	zassert_equal(ctx.rc[0], SUCCESS);
	zassert_true(ctx.timer_scheduled[0]);
	zassert_false(ctx.timer_scheduled[1], "Task never posted is reported scheduled");
	zassert_equal(ctx.rc[1], SUCCESS);
	zassert_false(ctx.timer_scheduled[2], "Cancelled task still scheduled");
	zassert_equal(ctx.rc[2], EALREADY, "Expected EALREADY, got %d", ctx.rc[2]);

	k_msleep(150);
	zassert_equal(records_count(), 0, "Cancelled task ran");
}

static void post_in_past(void *arg)
{
	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();
	ctx.rc[0] = timer_post_task_prio(test_task(1), ctx.now + 20, DEFAULT_PRIORITY, 0, NULL);
	ctx.rc[1] = timer_post_task_prio(test_task(0), ctx.now - 10, DEFAULT_PRIORITY, 0, NULL);
}

ZTEST(sub_iot_timer, test_fire_time_in_past)
{
	zassert_ok(run_on_stack(post_in_past, NULL));
	zassert_equal(ctx.rc[0], SUCCESS);
	zassert_equal(ctx.rc[1], SUCCESS);

	/* An event slightly in the past is due now, not after a counter wrap-around */
	zassert_ok(records_wait(2, K_MSEC(500)));
	assert_fired_at(0, 0, ctx.now);
	assert_fired_at(1, 1, ctx.now + 20);
}

static void isr_post_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);

	ctx.sched_scheduled = k_is_in_isr();
	ctx.now = timer_get_counter_value();
	ctx.rc[0] = timer_post_task_prio(test_task(0), ctx.now + 40, DEFAULT_PRIORITY, 0, NULL);
	ctx.rc[1] = timer_post_task_prio(test_task(1), ctx.now + 20, DEFAULT_PRIORITY, 0, NULL);
	ctx.rc[2] = timer_post_task_prio(test_task(2), ctx.now + 10, DEFAULT_PRIORITY, 0, NULL);
	ctx.rc[3] = timer_cancel_task(test_task(2));
	ctx.rc[4] = timer_post_task_prio(test_task(3), ctx.now, DEFAULT_PRIORITY, 0, NULL);
}

static K_TIMER_DEFINE(isr_post_timer, isr_post_handler, NULL);

ZTEST(sub_iot_timer, test_post_and_cancel_from_isr)
{
	/* The event pending when the interrupt handler runs is not the first one afterwards */
	ctx.rc[5] = timer_post_task_delay(test_task(4), 200);
	k_timer_start(&isr_post_timer, K_MSEC(5), K_NO_WAIT);

	zassert_ok(records_wait(4, K_MSEC(500)));
	zassert_true(ctx.sched_scheduled, "Timer handler not run in interrupt context");
	for (unsigned int i = 0; i < 6; i++) {
		zassert_equal(ctx.rc[i], SUCCESS, "Call %u failed (%d)", i, ctx.rc[i]);
	}

	assert_fired_at(0, 3, ctx.now);
	assert_fired_at(1, 1, ctx.now + 20);
	assert_fired_at(2, 0, ctx.now + 40);
	zassert_equal(records_get(3)->index, 4);

	k_msleep(50);
	zassert_equal(records_count(), 4, "Cancelled task ran");
}

/*
 * Interrupt that comes while timer_arm() calculates the timeout of the first timer event, just
 * before it reads the uptime. It changes the timer events, so the calculated timeout is wrong.
 */
static irq_offload_routine_t arm_isr;
static bool arm_irq_locked;

int64_t __real_z_impl_k_uptime_ticks(void);
int64_t __wrap_z_impl_k_uptime_ticks(void);

int64_t __wrap_z_impl_k_uptime_ticks(void)
{
	irq_offload_routine_t isr = arm_isr;

	if ((isr != NULL) && !k_is_in_isr() && (k_current_get() == stack_thread)) {
		unsigned int key = irq_lock();

		arm_isr = NULL;
		arm_irq_locked = !arch_irq_unlocked(key);
		irq_unlock(key);

		/* With the interrupts locked, it would come later */
		if (!arm_irq_locked) {
			irq_offload(isr, NULL);
		}
	}

	return __real_z_impl_k_uptime_ticks();
}

static void arm_isr_post(const void *arg)
{
	ARG_UNUSED(arg);

	ctx.rc[2] = timer_post_task_prio(test_task(2), ctx.now + 20, DEFAULT_PRIORITY, 0, NULL);
}

static void post_interrupted(void *arg)
{
	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();
	arm_isr = arm_isr_post;
	ctx.rc[0] = timer_post_task_prio(test_task(0), ctx.now + 100, DEFAULT_PRIORITY, 0, NULL);
	ctx.rc[1] = (arm_isr == NULL) ? SUCCESS : FAIL;
}

static void cancel_interrupted(void *arg)
{
	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();
	(void)timer_post_task_prio(test_task(1), ctx.now + 10, DEFAULT_PRIORITY, 0, NULL);
	(void)timer_post_task_prio(test_task(0), ctx.now + 100, DEFAULT_PRIORITY, 0, NULL);
	arm_isr = arm_isr_post;
	ctx.rc[0] = timer_cancel_task(test_task(1));
	ctx.rc[1] = (arm_isr == NULL) ? SUCCESS : FAIL;
}

/*
 * The first timer event determines the timeout, also when an interrupt handler posts it while the
 * timeout of a later one is calculated. The interrupts must not be locked during the calculation:
 * a UART without FIFO loses a byte when its interrupt waits too long.
 */
ZTEST(sub_iot_timer, test_post_from_isr_during_arm)
{
	void (*const calls[])(void *arg) = {post_interrupted, cancel_interrupted};

	ARRAY_FOR_EACH(calls, i) {
		zassert_ok(records_reset());
		zassert_ok(run_on_stack(calls[i], NULL));

		zassert_equal(ctx.rc[0], SUCCESS);
		zassert_equal(ctx.rc[1], SUCCESS, "No timeout calculated in call %zu", i);
		zassert_false(arm_irq_locked, "Interrupts locked in call %zu", i);
		zassert_equal(ctx.rc[2], SUCCESS);

		zassert_ok(records_wait(2, K_MSEC(500)));
		assert_fired_at(0, 2, ctx.now + 20);
		assert_fired_at(1, 0, ctx.now + 100);
	}
}

static void post_until_wrap(void *arg)
{
	timer_event event = {.f = test_task(1), .priority = DEFAULT_PRIORITY};

	ARG_UNUSED(arg);

	ctx.now = timer_get_counter_value();
	ctx.rc[0] = timer_post_task_prio_delay(test_task(0), 0U - ctx.now, DEFAULT_PRIORITY);
	event.next_event = 0U - timer_get_counter_value();
	ctx.rc[1] = timer_add_event(&event);
	ctx.timer_scheduled[0] = timer_is_task_scheduled(test_task(0));
	ctx.timer_scheduled[1] = timer_is_task_scheduled(test_task(1));
}

/* A delay that ends when the counter wraps around to 0, the fire time that means now */
ZTEST(sub_iot_timer, test_delay_until_wrap_around)
{
	int64_t start = k_uptime_ticks();
	uint64_t near_wrap = ((uint64_t)(UINT32_MAX - 50U) * CONFIG_SYS_CLOCK_TICKS_PER_SEC) /
			     TIMER_TICKS_PER_SEC;
	int err;
	int wait_err;

	sys_clock_tick_set(near_wrap);
	err = run_on_stack(post_until_wrap, NULL);
	wait_err = records_wait(2, K_MSEC(500));
	/* Back to the uptime of the other tests */
	sys_clock_tick_set((uint64_t)start + ((uint64_t)k_uptime_ticks() - near_wrap));

	zassert_ok(err);
	zassert_ok(wait_err);
	zassert_true(ctx.now > UINT32_MAX - 60U, "Counter at %u", ctx.now);
	for (unsigned int i = 0; i < 2; i++) {
		zassert_equal(ctx.rc[i], SUCCESS);
		zassert_true(ctx.timer_scheduled[i], "Delay %u ended at once", i);
		assert_fired_at(i, i, 1);
	}
}

ZTEST(sub_iot_timer, test_counter_rate)
{
	int64_t uptime_start;
	int64_t uptime_end;
	timer_tick_t start;
	timer_tick_t end;
	int64_t expected;
	int64_t elapsed;

	uptime_start = k_uptime_ticks();
	start = timer_get_counter_value();
	k_msleep(1000);
	end = timer_get_counter_value();
	uptime_end = k_uptime_ticks();

	elapsed = timer_calculate_difference(start, end);
	expected = ((uptime_end - uptime_start) * TIMER_TICKS_PER_SEC) /
		   CONFIG_SYS_CLOCK_TICKS_PER_SEC;

	zassert_equal(TIMER_TICKS_PER_SEC, 1024);
	zassert_within(elapsed, expected, 2, "Counter advanced %lld ticks, uptime %lld",
		       (long long)elapsed, (long long)expected);
	zassert_within(elapsed, 1024, 12, "Counter advanced %lld ticks in one second",
		       (long long)elapsed);
}

ZTEST(sub_iot_timer, test_calculate_difference)
{
	timer_tick_t now;
	timer_tick_t diff;

	zassert_equal(timer_calculate_difference(0, 0), 0);
	zassert_equal(timer_calculate_difference(100, 1124), 1024);
	zassert_equal(timer_calculate_difference(UINT32_MAX - 15, 16), 32,
		      "Difference across the counter wrap-around");
	zassert_equal(timer_calculate_difference(UINT32_MAX, 0), 1);

	now = timer_get_counter_value();
	diff = timer_get_current_time_difference(now - 100);
	zassert_true((diff >= 100) && (diff <= 101), "Current time difference %u", diff);
}

static void *timer_setup(void)
{
	zassert_ok(stack_wait_ready(), "Sub-IoT stack not started");

	return NULL;
}

static void timer_before(void *fixture)
{
	ARG_UNUSED(fixture);

	arm_isr = NULL;
	memset(&ctx, 0, sizeof(ctx));
	zassert_ok(records_reset(), "Stack thread not responding");
}

static void timer_after(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)records_reset();
}

ZTEST_SUITE(sub_iot_timer, NULL, timer_setup, timer_before, timer_after, NULL);
