/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Sub-IoT task scheduler (scheduler.h) and timer (timer.h) on a Zephyr work
 * queue.
 *
 * The whole stack runs on the thread of the Sub-IoT work queue, one task at a
 * time. A task is either posted, to run as soon as the queue gets to it, or has
 * a timer event, which posts it when it expires, or both. Posted tasks wait in
 * a list per priority, and a work item runs the first one of the highest
 * priority each time the queue gets to it, so the other work items of the
 * queue run in between, as the Sub-IoT scheduler does. A delayable work item
 * expires at the fire time of the first pending timer event and posts the
 * tasks of the expired events. A task thus only takes a list node and its
 * timer event state, whatever the number of registered tasks.
 *
 * The timer counter runs at 1024 ticks per second and is derived from the
 * kernel uptime.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/slist.h>
#include <zephyr/sys/util.h>

#include "errors.h"
#include "scheduler.h"
#include "timer.h"

#include "sub_iot_platform.h"

LOG_MODULE_DECLARE(sub_iot, CONFIG_SUB_IOT_LOG_LEVEL);

BUILD_ASSERT(TIMER_TICKS_PER_SEC == 1024, "Only the D7A time unit of 1/1024 s is supported");

/* Emit the external definitions of the inline functions of timer.h */
extern inline error_t timer_post_task(task_t task, timer_tick_t fire_time);
extern inline error_t timer_post_task_prio_delay(task_t task, timer_tick_t delay, uint8_t priority);
extern inline error_t timer_post_task_delay(task_t task, timer_tick_t delay);

#define PRIORITY_COUNT (MIN_PRIORITY + 1)

struct sub_iot_task {
	/* Node in the list of posted tasks of its priority */
	sys_snode_t node;
	task_t fn;
	/* Argument of the posted run */
	void *arg;
	/* Argument the timer event posts the task with */
	void *timer_arg;
	timer_tick_t fire_time;
	/* Period of a periodic timer event, 0 for a single shot */
	timer_tick_t period;
	uint8_t timer_priority: 3;
	/* Registered with sched_register_task_allow_multiple(), see find_posted() */
	uint8_t multiple: 1;
	uint8_t posted: 1;
	uint8_t timer_pending: 1;
};

BUILD_ASSERT(MIN_PRIORITY < BIT(3), "Priorities do not fit in the task state");

K_THREAD_STACK_DEFINE(sub_iot_work_q_stack, CONFIG_SUB_IOT_WORKQ_STACK_SIZE);
struct k_work_q sub_iot_work_q;

static void run_handler(struct k_work *work);
static void timer_handler(struct k_work *work);

static K_WORK_DEFINE(run_work, run_handler);
static K_WORK_DELAYABLE_DEFINE(timer_work, timer_handler);

static struct sub_iot_task tasks[CONFIG_SUB_IOT_SCHEDULER_MAX_TASKS];
static size_t task_count;
/* Posted tasks per priority, the highest first, in the order they run. Zeroed lists are empty. */
static sys_slist_t run_lists[PRIORITY_COUNT];
static struct sub_iot_task *current_task;
static struct k_spinlock lock;

static uint64_t counter_from_ticks(int64_t ticks)
{
	return ((uint64_t)ticks * TIMER_TICKS_PER_SEC) / CONFIG_SYS_CLOCK_TICKS_PER_SEC;
}

timer_tick_t timer_get_counter_value(void)
{
	return (timer_tick_t)counter_from_ticks(k_uptime_ticks());
}

/* Timeout of a work item that must run when the counter reaches fire_time */
static k_timeout_t timeout_at(timer_tick_t fire_time)
{
	int64_t ticks = k_uptime_ticks();
	uint64_t now = counter_from_ticks(ticks);
	/* Signed difference: fire times in the past are due now, across wrap-around */
	int32_t delay = (int32_t)(fire_time - (timer_tick_t)now);
	uint64_t fire_ticks;

	if (delay <= 0) {
		return K_NO_WAIT;
	}

	/* First kernel tick at which the counter reaches the fire time */
	fire_ticks = DIV_ROUND_UP((now + (uint32_t)delay) * CONFIG_SYS_CLOCK_TICKS_PER_SEC,
				  TIMER_TICKS_PER_SEC);

#ifdef CONFIG_TIMEOUT_64BIT
	/* A relative timeout would be rounded up by one more tick */
	return K_TIMEOUT_ABS_TICKS((k_ticks_t)fire_ticks);
#else
	return K_TICKS((k_ticks_t)(fire_ticks - (uint64_t)ticks));
#endif
}

/*
 * Pending timer event that expires first, and expired already if due is set.
 * Must be called with the lock held.
 */
static struct sub_iot_task *first_timer(timer_tick_t now, bool due)
{
	struct sub_iot_task *first = NULL;

	for (size_t i = 0; i < task_count; i++) {
		struct sub_iot_task *task = &tasks[i];

		if (!task->timer_pending) {
			continue;
		}

		if (due && ((int32_t)(now - task->fire_time) < 0)) {
			continue;
		}

		if ((first == NULL) || ((int32_t)(task->fire_time - first->fire_time) < 0)) {
			first = task;
		}
	}

	return first;
}

/* Schedule the timer work item for the first timer event. Must be called with the lock held. */
static void timer_arm(void)
{
	struct sub_iot_task *first = first_timer(0U, false);

	if (first != NULL) {
		(void)k_work_reschedule_for_queue(&sub_iot_work_q, &timer_work,
						  timeout_at(first->fire_time));
	} else {
		(void)k_work_cancel_delayable(&timer_work);
	}
}

/*
 * Append a task to the posted tasks of its priority. Must be called with the lock held; the run
 * work is submitted once it is released, with run_kick(), so that the work queue thread can
 * preempt the caller.
 */
static void task_post(struct sub_iot_task *task, uint8_t priority, void *arg)
{
	task->posted = true;
	task->arg = arg;
	sys_slist_append(&run_lists[priority], &task->node);
}

static void run_kick(void)
{
	(void)k_work_submit_to_queue(&sub_iot_work_q, &run_work);
}

/* Posted task to run next. Must be called with the lock held. */
static sys_snode_t *run_next(bool take)
{
	for (size_t prio = 0; prio < ARRAY_SIZE(run_lists); prio++) {
		if (!sys_slist_is_empty(&run_lists[prio])) {
			return take ? sys_slist_get(&run_lists[prio])
				    : sys_slist_peek_head(&run_lists[prio]);
		}
	}

	return NULL;
}

/* Runs the first posted task of the highest priority */
static void run_handler(struct k_work *work)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	sys_snode_t *node = run_next(true);
	struct sub_iot_task *task;
	void *arg;

	if (node == NULL) {
		k_spin_unlock(&lock, key);
		return;
	}

	task = CONTAINER_OF(node, struct sub_iot_task, node);
	task->posted = false;
	arg = task->arg;

	/* Let the other work items of the queue run before the next task */
	if (run_next(false) != NULL) {
		(void)k_work_submit_to_queue(&sub_iot_work_q, work);
	}

	k_spin_unlock(&lock, key);

	current_task = task;
	task->fn(arg);
	current_task = NULL;
}

/* Posts the tasks of the expired timer events, the first expired first */
static void timer_handler(struct k_work *work)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	timer_tick_t now = timer_get_counter_value();
	struct sub_iot_task *task;

	ARG_UNUSED(work);

	for (task = first_timer(now, true); task != NULL; task = first_timer(now, true)) {
		/* An event expiring while the task is posted does not post it again */
		if (!task->posted) {
			task_post(task, task->timer_priority, task->timer_arg);
		}

		if (task->period > 0U) {
			task->fire_time = now + task->period;
		} else {
			task->timer_pending = false;
		}
	}

	timer_arm();
	k_spin_unlock(&lock, key);

	run_kick();
}

/* Must be called with the lock held */
static struct sub_iot_task *find_task(task_t fn)
{
	for (size_t i = 0; i < task_count; i++) {
		if (tasks[i].fn == fn) {
			return &tasks[i];
		}
	}

	return NULL;
}

/*
 * Instance of a task registered several times that is posted with an argument.
 * A task registered once is posted with any argument. Must be called with the
 * lock held.
 */
static struct sub_iot_task *find_posted(task_t fn, void *arg)
{
	for (size_t i = 0; i < task_count; i++) {
		if ((tasks[i].fn == fn) && tasks[i].posted &&
		    (!tasks[i].multiple || (tasks[i].arg == arg))) {
			return &tasks[i];
		}
	}

	return NULL;
}

error_t sched_register_task_allow_multiple(task_t fn, bool allow)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	struct sub_iot_task *task = find_task(fn);
	error_t err = SUCCESS;

	if ((task != NULL) && !allow) {
		err = -EALREADY;
	} else if (task_count == ARRAY_SIZE(tasks)) {
		LOG_ERR("Too many tasks, increase CONFIG_SUB_IOT_SCHEDULER_MAX_TASKS");
		err = -ENOMEM;
	} else {
		task = &tasks[task_count];
		task->fn = fn;
		task->multiple = allow;
		task_count++;

		/* Earlier instances of the task now also match on the argument */
		for (size_t i = 0; i < task_count; i++) {
			if (tasks[i].fn == fn) {
				tasks[i].multiple = allow;
			}
		}
	}

	k_spin_unlock(&lock, key);

	return err;
}

error_t sched_post_task_prio(task_t fn, uint8_t priority, void *arg)
{
	k_spinlock_key_t key;
	struct sub_iot_task *task = NULL;
	error_t err = SUCCESS;

	if (priority > MIN_PRIORITY) {
		return -ESIZE;
	}

	key = k_spin_lock(&lock);

	if (find_task(fn) == NULL) {
		err = -EINVAL;
	} else if (find_posted(fn, arg) != NULL) {
		err = -EALREADY;
	} else {
		/* First instance of the task that is not posted */
		for (size_t i = 0; i < task_count; i++) {
			if ((tasks[i].fn == fn) && !tasks[i].posted) {
				task = &tasks[i];
				break;
			}
		}

		if (task == NULL) {
			err = -ENOMEM;
		} else {
			task_post(task, priority, arg);
		}
	}

	k_spin_unlock(&lock, key);

	if (err == SUCCESS) {
		run_kick();
	}

	return err;
}

error_t sched_cancel_task_with_arg(task_t fn, void *arg)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	struct sub_iot_task *task;
	error_t err = SUCCESS;

	if (find_task(fn) == NULL) {
		err = -EINVAL;
	} else {
		task = find_posted(fn, arg);
		if (task == NULL) {
			err = -EALREADY;
		} else {
			task->posted = false;
			for (size_t prio = 0; prio < ARRAY_SIZE(run_lists); prio++) {
				if (sys_slist_find_and_remove(&run_lists[prio], &task->node)) {
					break;
				}
			}
		}
	}

	k_spin_unlock(&lock, key);

	return err;
}

bool sched_is_scheduled_with_arg(task_t fn, void *arg)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool posted = (find_posted(fn, arg) != NULL);

	k_spin_unlock(&lock, key);

	return posted;
}

/*
 * Task running on the work queue, when called from it or from an interrupt handler preempting
 * it. A thread preempting the work queue gets no task, as it does not run one.
 */
task_t sched_get_current_task(void)
{
	struct sub_iot_task *task = current_task;

	if ((task == NULL) || (k_current_get() != k_work_queue_thread_get(&sub_iot_work_q))) {
		return NULL;
	}

	return task->fn;
}

error_t timer_init_event(timer_event *event, task_t callback)
{
	error_t err;

	event->f = callback;
	event->arg = NULL;
	event->priority = MAX_PRIORITY;
	event->period = 0;

	err = sched_register_task(callback);

	/* Several events may share a task */
	return (err == -EALREADY) ? SUCCESS : err;
}

error_t timer_post_task_prio(task_t fn, timer_tick_t fire_time, uint8_t priority,
			     timer_tick_t period, void *arg)
{
	k_spinlock_key_t key;
	struct sub_iot_task *task;
	error_t err = SUCCESS;

	if (priority > MIN_PRIORITY) {
		return EINVAL;
	}

	if (fire_time == 0U) {
		return sched_post_task_prio(fn, priority, arg);
	}

	key = k_spin_lock(&lock);

	task = find_task(fn);
	if (task == NULL) {
		err = EINVAL;
	} else if (task->timer_pending) {
		/* Only the timing of a pending event can be updated */
		if (task->timer_priority == priority) {
			task->fire_time = fire_time;
			task->period = period;
			timer_arm();
		} else {
			err = EALREADY;
		}
	} else {
		task->timer_pending = true;
		task->fire_time = fire_time;
		task->period = period;
		task->timer_priority = priority;
		task->timer_arg = arg;
		timer_arm();
	}

	k_spin_unlock(&lock, key);

	return err;
}

error_t timer_add_event(timer_event *event)
{
	return timer_post_task_prio(event->f, timer_get_counter_value() + event->next_event,
				    event->priority, event->period, event->arg);
}

error_t timer_cancel_task(task_t fn)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	struct sub_iot_task *task = find_task(fn);
	error_t err = EALREADY;

	if ((task != NULL) && task->timer_pending) {
		task->timer_pending = false;
		timer_arm();
		err = SUCCESS;
	}

	k_spin_unlock(&lock, key);

	return err;
}

void timer_cancel_event(timer_event *event)
{
	(void)timer_cancel_task(event->f);
	(void)sched_cancel_task(event->f);
}

bool timer_is_task_scheduled(task_t fn)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	struct sub_iot_task *task = find_task(fn);
	bool pending = (task != NULL) && task->timer_pending;

	k_spin_unlock(&lock, key);

	return pending;
}

timer_tick_t timer_calculate_difference(timer_tick_t start_time, timer_tick_t stop_time)
{
	/* Unsigned arithmetic handles the wrap-around of the counter */
	return stop_time - start_time;
}

timer_tick_t timer_get_current_time_difference(timer_tick_t start_time)
{
	return timer_calculate_difference(start_time, timer_get_counter_value());
}

bool sub_iot_sched_busy(void)
{
	/* Posting a task or expiring a timer event queues one of these */
	return ((k_work_busy_get(&run_work) & K_WORK_QUEUED) != 0) ||
	       ((k_work_delayable_busy_get(&timer_work) & K_WORK_QUEUED) != 0);
}

void sub_iot_work_q_start(void)
{
	static const struct k_work_queue_config config = {
		.name = "sub_iot",
	};

	k_work_queue_start(&sub_iot_work_q, sub_iot_work_q_stack,
			   K_THREAD_STACK_SIZEOF(sub_iot_work_q_stack),
			   CONFIG_SUB_IOT_WORKQ_PRIORITY, &config);
}
