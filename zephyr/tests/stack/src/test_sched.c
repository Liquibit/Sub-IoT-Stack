/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Tests of the Sub-IoT scheduler on its Zephyr work queue (platform/scheduler.c) */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/ztest.h>

#include "errors.h"
#include "scheduler.h"

#include "common.h"

/* Work queue defined by the Sub-IoT platform layer to run the stack */
extern struct k_work_q sub_iot_work_q;

#define POST_COUNT 4

/*
 * Busy thread with a lower priority than the stack and test threads. It never sleeps, so it
 * must be preemptible for the test thread to run again.
 */
#define SPIN_PRIORITY  MAX(MAX(CONFIG_SUB_IOT_WORKQ_PRIORITY, CONFIG_ZTEST_THREAD_PRIORITY) + 1, 0)
#define SPIN_PERIOD_US 100
#define SPIN_TIME_MS   100

BUILD_ASSERT(SPIN_PRIORITY < CONFIG_NUM_PREEMPT_PRIORITIES,
	     "No preemptible priority below the Sub-IoT and test threads");

/* Priorities of the posted tasks, the task index is the position in the array */
static const uint8_t post_priorities[POST_COUNT] = {MIN_PRIORITY, 3, MAX_PRIORITY, 5};

/* Tasks in the order they run: the highest priority first */
static const unsigned int priority_order[POST_COUNT] = {2, 1, 3, 0};

static int post_rc[POST_COUNT];
static bool post_in_isr;

static void post_tasks(void)
{
	for (size_t i = 0; i < POST_COUNT; i++) {
		post_rc[i] = sched_post_task_prio(test_task(i), post_priorities[i], NULL);
	}
}

static void assert_run_by_priority(void)
{
	zassert_ok(records_wait(POST_COUNT, K_MSEC(500)), "Only %zu tasks ran", records_count());

	for (size_t i = 0; i < POST_COUNT; i++) {
		const struct task_record *rec = records_get(i);

		zassert_equal(post_rc[i], SUCCESS, "Post of task %zu failed (%d)", i, post_rc[i]);
		zassert_equal(rec->index, priority_order[i], "Task %u ran at position %zu",
			      rec->index, i);
		zassert_equal(rec->thread, stack_thread, "Task %u ran on thread %p", rec->index,
			      rec->thread);
	}
}

static void post_timer_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);

	post_in_isr = k_is_in_isr();
	post_tasks();
}

static K_TIMER_DEFINE(post_timer, post_timer_handler, NULL);

ZTEST(sub_iot_sched, test_stack_thread)
{
	k_tid_t tid = k_work_queue_thread_get(&sub_iot_work_q);

	zassert_not_null(stack_thread);
	zassert_equal(stack_thread, tid, "bootstrap() did not run on the Sub-IoT work queue");
	zassert_equal(k_thread_priority_get(tid), CONFIG_SUB_IOT_WORKQ_PRIORITY);
}

ZTEST(sub_iot_sched, test_post_from_isr)
{
	k_timer_start(&post_timer, K_MSEC(5), K_NO_WAIT);

	assert_run_by_priority();
	zassert_true(post_in_isr, "Timer handler not run in interrupt context");
}

ZTEST(sub_iot_sched, test_post_from_thread)
{
	/* The test thread has a higher priority: all tasks are posted before the work queue runs */
	post_tasks();

	assert_run_by_priority();
}

static void post_from_task(void *arg)
{
	ARG_UNUSED(arg);

	post_tasks();
}

ZTEST(sub_iot_sched, test_post_from_task)
{
	zassert_ok(run_on_stack(post_from_task, NULL));

	assert_run_by_priority();
}

ZTEST(sub_iot_sched, test_same_priority_fifo)
{
	static const unsigned int order[] = {3, 0, 2, 1};

	ARRAY_FOR_EACH(order, i) {
		zassert_equal(sched_post_task_prio(test_task(order[i]), 4, NULL), SUCCESS);
	}

	/* A task can be pending only once */
	zassert_equal(sched_post_task_prio(test_task(order[0]), 4, NULL), -EALREADY);
	zassert_equal(sched_post_task_prio(test_task(order[0]), MIN_PRIORITY + 1, NULL), -ESIZE);

	zassert_ok(records_wait(ARRAY_SIZE(order), K_MSEC(500)));
	ARRAY_FOR_EACH(order, i) {
		zassert_equal(records_get(i)->index, order[i],
			      "Tasks of the same priority reordered");
	}

	k_msleep(20);
	zassert_equal(records_count(), ARRAY_SIZE(order));
}

static void post_mixed_priorities(void *arg)
{
	ARG_UNUSED(arg);

	zassert_equal(sched_post_task_prio(test_task(0), MIN_PRIORITY, NULL), SUCCESS);
	zassert_equal(sched_post_task_prio(test_task(1), MIN_PRIORITY, NULL), SUCCESS);
	zassert_equal(sched_post_task_prio(test_task(2), 3, NULL), SUCCESS);
	zassert_equal(sched_post_task_prio(test_task(3), MAX_PRIORITY, NULL), SUCCESS);
}

/* Tasks run by priority, the highest first, as with the Sub-IoT scheduler */
ZTEST(sub_iot_sched, test_priority_order)
{
	static const unsigned int order[] = {3, 2, 0, 1};

	zassert_ok(run_on_stack(post_mixed_priorities, NULL));

	zassert_ok(records_wait(ARRAY_SIZE(order), K_MSEC(500)));
	ARRAY_FOR_EACH(order, i) {
		zassert_equal(records_get(i)->index, order[i], "Task %u ran at %zu",
			      records_get(i)->index, i);
	}
}

static void unregistered_task(void *arg)
{
	ARG_UNUSED(arg);
}

ZTEST(sub_iot_sched, test_post_errors)
{
	zassert_equal(sched_post_task_prio(test_task(0), MIN_PRIORITY + 1, NULL), -ESIZE);
	zassert_equal(sched_cancel_task(test_task(0)), -EALREADY);
	zassert_equal(sched_post_task(&unregistered_task), -EINVAL);
	zassert_equal(sched_cancel_task(&unregistered_task), -EINVAL);
	zassert_equal(sched_register_task(test_task(0)), -EALREADY);
	zassert_false(sched_is_scheduled(test_task(0)));
}

static struct {
	error_t post[2];
	bool scheduled;
	error_t cancel;
	bool scheduled_after_cancel;
	task_t current;
} cancel_results;

static void post_and_cancel(void *arg)
{
	ARG_UNUSED(arg);

	/* Posted from a task: the work queue runs none of them before the cancel */
	cancel_results.post[0] = sched_post_task(test_task(0));
	cancel_results.post[1] =
		sched_post_task_prio(test_task(1), MIN_PRIORITY, UINT_TO_POINTER(7));
	cancel_results.scheduled = sched_is_scheduled(test_task(0));
	cancel_results.cancel = sched_cancel_task(test_task(0));
	cancel_results.scheduled_after_cancel = sched_is_scheduled(test_task(0));
	cancel_results.current = sched_get_current_task();
}

ZTEST(sub_iot_sched, test_cancel)
{
	zassert_ok(run_on_stack(post_and_cancel, NULL));

	zassert_equal(cancel_results.post[0], SUCCESS);
	zassert_equal(cancel_results.post[1], SUCCESS);
	zassert_true(cancel_results.scheduled);
	zassert_equal(cancel_results.cancel, SUCCESS);
	zassert_false(cancel_results.scheduled_after_cancel);
	zassert_not_null(cancel_results.current, "No current task while a task runs");
	zassert_is_null(sched_get_current_task(), "Current task outside of the work queue");

	zassert_ok(records_wait(1, K_MSEC(500)));
	k_msleep(20);
	zassert_equal(records_count(), 1, "Cancelled task ran");
	zassert_equal(records_get(0)->index, 1);
	zassert_equal(records_get(0)->arg, UINT_TO_POINTER(7), "Task run with argument %p",
		      records_get(0)->arg);
}

/* A cancelled task leaves the list of the priority it was posted with, and only that task does */
ZTEST(sub_iot_sched, test_cancel_in_list)
{
	static const unsigned int order[] = {1, 0, 3};

	for (unsigned int i = 0; i < 4; i++) {
		zassert_equal(sched_post_task_prio(test_task(i), 4, NULL), SUCCESS);
	}
	zassert_equal(sched_cancel_task(test_task(1)), SUCCESS);
	zassert_equal(sched_cancel_task(test_task(2)), SUCCESS);
	zassert_equal(sched_cancel_task(test_task(2)), -EALREADY);

	/* With another priority than before */
	zassert_equal(sched_post_task_prio(test_task(1), 3, NULL), SUCCESS);

	zassert_ok(records_wait(ARRAY_SIZE(order), K_MSEC(500)));
	k_msleep(20);
	zassert_equal(records_count(), ARRAY_SIZE(order), "Cancelled task ran");
	ARRAY_FOR_EACH(order, i) {
		zassert_equal(records_get(i)->index, order[i], "Task %u ran at %zu",
			      records_get(i)->index, i);
	}
}

static void *multiple_args[4];
static size_t multiple_count;

static void multiple_task(void *arg)
{
	if (multiple_count < ARRAY_SIZE(multiple_args)) {
		multiple_args[multiple_count] = arg;
	}
	multiple_count++;
}

/* A task registered several times runs once for each argument it is posted with */
ZTEST(sub_iot_sched, test_multiple_instances)
{
	for (unsigned int i = 0; i < 3; i++) {
		zassert_equal(sched_register_task_allow_multiple(&multiple_task, i > 0), SUCCESS);
	}
	zassert_equal(sched_register_task(&multiple_task), -EALREADY);

	multiple_count = 0;
	for (unsigned int i = 1; i <= 3; i++) {
		zassert_equal(sched_post_task_prio(&multiple_task, 4, UINT_TO_POINTER(i)), SUCCESS);
	}
	zassert_equal(sched_post_task_prio(&multiple_task, 4, UINT_TO_POINTER(3)), -EALREADY);
	zassert_equal(sched_post_task_prio(&multiple_task, 4, UINT_TO_POINTER(4)), -ENOMEM);

	zassert_equal(sched_cancel_task_with_arg(&multiple_task, UINT_TO_POINTER(4)), -EALREADY);
	zassert_equal(sched_cancel_task_with_arg(&multiple_task, UINT_TO_POINTER(2)), SUCCESS);
	zassert_false(sched_is_scheduled_with_arg(&multiple_task, UINT_TO_POINTER(2)));
	zassert_true(sched_is_scheduled_with_arg(&multiple_task, UINT_TO_POINTER(3)));

	/* The instance of the cancelled run is free again */
	zassert_equal(sched_post_task_prio(&multiple_task, 4, UINT_TO_POINTER(4)), SUCCESS);

	k_msleep(20);
	zassert_equal(multiple_count, 3, "Task ran %zu times", multiple_count);
	zassert_equal(multiple_args[0], UINT_TO_POINTER(1));
	zassert_equal(multiple_args[1], UINT_TO_POINTER(3));
	zassert_equal(multiple_args[2], UINT_TO_POINTER(4));
}

static atomic_t spin_count;
static atomic_t spin_stop;
static K_THREAD_STACK_DEFINE(spin_stack, 512);
static struct k_thread spin_thread;

static void spin(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (atomic_get(&spin_stop) == 0) {
		k_busy_wait(SPIN_PERIOD_US);
		atomic_inc(&spin_count);
	}
}

ZTEST(sub_iot_sched, test_idle_scheduler_yields_cpu)
{
	char state[32];
	atomic_val_t count;

	atomic_set(&spin_count, 0);
	atomic_set(&spin_stop, 0);

	/* A thread with a lower priority than the work queue, that never sleeps */
	k_thread_create(&spin_thread, spin_stack, K_THREAD_STACK_SIZEOF(spin_stack), spin, NULL,
			NULL, NULL, SPIN_PRIORITY, 0, K_NO_WAIT);

	k_msleep(SPIN_TIME_MS);

	/* The idle work queue waits for a task to be posted */
	zassert_not_null(strstr(k_thread_state_str(k_work_queue_thread_get(&sub_iot_work_q), state,
						   sizeof(state)),
				"pending"),
			 "Idle Sub-IoT work queue is %s", state);

	/* The lower priority thread got (nearly) all the CPU time */
	count = atomic_get(&spin_count);
	zassert_true(count >= (SPIN_TIME_MS * USEC_PER_MSEC / SPIN_PERIOD_US) / 2,
		     "Lower priority thread starved: %ld iterations", (long)count);

	/* A posted task preempts the lower priority thread */
	zassert_equal(sched_post_task(test_task(0)), SUCCESS);
	zassert_ok(records_wait(1, K_MSEC(10)), "Posted task did not run");
	zassert_equal(records_get(0)->thread, stack_thread);

	atomic_set(&spin_stop, 1);
	zassert_ok(k_thread_join(&spin_thread, K_SECONDS(1)));
}

static void *sched_setup(void)
{
	zassert_ok(stack_wait_ready(), "Sub-IoT stack not started");

	return NULL;
}

static void sched_before(void *fixture)
{
	ARG_UNUSED(fixture);

	memset(post_rc, 0xff, sizeof(post_rc));
	post_in_isr = false;
	zassert_ok(records_reset(), "Stack thread not responding");
}

static void sched_after(void *fixture)
{
	ARG_UNUSED(fixture);

	k_timer_stop(&post_timer);
	atomic_set(&spin_stop, 1);
	(void)records_reset();
}

ZTEST_SUITE(sub_iot_sched, NULL, sched_setup, sched_before, sched_after, NULL);
