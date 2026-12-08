/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Test infrastructure: the application bootstrap run by the Sub-IoT work queue, calls from
 * the test thread to the work queue and test tasks recording their execution.
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include "bootstrap.h"
#include "d7ap_fs.h"
#include "errors.h"
#include "scheduler.h"
#include "timer.h"

#include "common.h"

#define RECORDS_MAX 16

k_tid_t stack_thread;

static K_SEM_DEFINE(stack_ready, 0, 1);
static K_SEM_DEFINE(call_done, 0, 1);
static K_SEM_DEFINE(record_sem, 0, K_SEM_MAX_LIMIT);

static struct task_record records[RECORDS_MAX];
static atomic_t record_count;

struct stack_call {
	void (*fn)(void *arg);
	void *arg;
};

static void record(unsigned int index, void *arg)
{
	atomic_val_t count = atomic_get(&record_count);

	if (count < RECORDS_MAX) {
		records[count] = (struct task_record){
			.index = index,
			.arg = arg,
			.ran_at = timer_get_counter_value(),
			.thread = k_current_get(),
		};
		atomic_inc(&record_count);
	}

	k_sem_give(&record_sem);
}

#define TEST_TASK_DEFINE(i, _)                                                                     \
	static void test_task_##i(void *arg)                                                       \
	{                                                                                          \
		record(i, arg);                                                                    \
	}

LISTIFY(TEST_TASK_COUNT, TEST_TASK_DEFINE, ())

#define TEST_TASK_REF(i, _) test_task_##i

static const task_t test_tasks[] = {LISTIFY(TEST_TASK_COUNT, TEST_TASK_REF, (,))};

task_t test_task(unsigned int index)
{
	__ASSERT_NO_MSG(index < ARRAY_SIZE(test_tasks));

	return test_tasks[index];
}

static void stack_call_task(void *arg)
{
	struct stack_call *call = arg;

	call->fn(call->arg);
	k_sem_give(&call_done);
}

int run_on_stack(void (*fn)(void *arg), void *arg)
{
	/* Static: a call that timed out may still be running on the stack thread */
	static struct stack_call call;
	int err;

	k_sem_reset(&call_done);
	call.fn = fn;
	call.arg = arg;

	err = sched_post_task_prio(&stack_call_task, MAX_PRIORITY, &call);
	if (err != SUCCESS) {
		return -EBUSY;
	}

	err = k_sem_take(&call_done, K_SECONDS(5));
	if (err != 0) {
		(void)sched_cancel_task(&stack_call_task);
	}

	return err;
}

int stack_wait_ready(void)
{
	int err = k_sem_take(&stack_ready, K_SECONDS(10));

	if (err == 0) {
		/* Keep the semaphore available for the next suite */
		k_sem_give(&stack_ready);
	}

	return err;
}

static void cancel_test_tasks(void *arg)
{
	ARG_UNUSED(arg);

	for (size_t i = 0; i < ARRAY_SIZE(test_tasks); i++) {
		(void)timer_cancel_task(test_tasks[i]);
		(void)sched_cancel_task(test_tasks[i]);
	}
}

int records_reset(void)
{
	int err = run_on_stack(cancel_test_tasks, NULL);

	atomic_set(&record_count, 0);
	k_sem_reset(&record_sem);

	return err;
}

int records_wait(size_t count, k_timeout_t timeout)
{
	k_timepoint_t end = sys_timepoint_calc(timeout);

	while ((size_t)atomic_get(&record_count) < count) {
		if (k_sem_take(&record_sem, sys_timepoint_timeout(end)) != 0) {
			return -EAGAIN;
		}
	}

	return 0;
}

size_t records_count(void)
{
	return (size_t)atomic_get(&record_count);
}

const struct task_record *records_get(size_t index)
{
	__ASSERT_NO_MSG(index < records_count());

	return &records[index];
}

/* Called on the Sub-IoT work queue once the file system storage is initialized */
void bootstrap(void *arg)
{
	ARG_UNUSED(arg);

	stack_thread = k_current_get();

#ifdef CONFIG_SUB_IOT_FS_STORAGE_EEPROM
	storage_check_first_boot();
#endif

	d7ap_fs_init();

	(void)sched_register_task(&stack_call_task);
	for (size_t i = 0; i < ARRAY_SIZE(test_tasks); i++) {
		(void)sched_register_task(test_tasks[i]);
	}

	k_sem_give(&stack_ready);
}
