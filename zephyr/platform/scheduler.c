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
 * Interrupts must not stay locked for long: a UART without FIFO loses a byte when
 * its interrupt has to wait for the time of one byte, 87 us at 115200 baud. The
 * lock is therefore never held while the table of tasks is searched, a fire time
 * is converted or the kernel timeout is changed.
 *
 * The timer counter runs at 1024 ticks per second and is derived from the
 * kernel uptime.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/div64.h>
#include <zephyr/sys/slist.h>
#include <zephyr/sys/util.h>

#include "debug.h"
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
	/* Priority of the posted run, the list the task is in */
	uint8_t priority: 3;
	uint8_t posted: 1;
	uint8_t timer_pending: 1;
	/* Registered with sched_register_task_allow_multiple(), see find_posted() */
	bool multiple;
	/* Index of the next instance of a task registered several times, 0 for the last one */
	uint8_t next_instance;
};

BUILD_ASSERT(MIN_PRIORITY < BIT(3), "Priorities do not fit in the task state");
BUILD_ASSERT(CONFIG_SUB_IOT_SCHEDULER_MAX_TASKS <= UINT8_MAX,
	     "Task indexes do not fit in the task state");

K_THREAD_STACK_DEFINE(sub_iot_work_q_stack, CONFIG_SUB_IOT_WORKQ_STACK_SIZE);
struct k_work_q sub_iot_work_q;

static void run_handler(struct k_work *work);
static void timer_handler(struct k_work *work);

static K_WORK_DEFINE(run_work, run_handler);
static K_WORK_DELAYABLE_DEFINE(timer_work, timer_handler);

/* Tasks are only added, and their function does not change: find_task() needs no lock */
static struct sub_iot_task tasks[CONFIG_SUB_IOT_SCHEDULER_MAX_TASKS];
static size_t task_count;
/* Posted tasks per priority, the highest first, in the order they run. Zeroed lists are empty. */
static sys_slist_t run_lists[PRIORITY_COUNT];
static struct sub_iot_task *current_task;
static struct k_spinlock lock;
/* Incremented with the lock held when a timer event changes, see timer_arm() */
static atomic_t timer_changes;

static uint64_t counter_from_ticks(int64_t ticks)
{
	return sys_div64_u32_const((uint64_t)ticks * TIMER_TICKS_PER_SEC,
				   CONFIG_SYS_CLOCK_TICKS_PER_SEC);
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
 * Called without the lock: the result only holds if timer_changes is still the
 * same afterwards.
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

/*
 * Schedule the timer work item for the first timer event. Must be called after
 * each change of a timer event, without the lock.
 *
 * Another thread cannot run meanwhile. An interrupt handler can change a timer
 * event and schedule the work item itself, for an earlier time than the one found
 * here before: start again in that case.
 */
static void timer_arm(void)
{
	bool in_isr = k_is_in_isr();
	struct sub_iot_task *first;
	atomic_val_t changes;
	k_timeout_t timeout;

	if (!in_isr) {
		k_sched_lock();
	}

	do {
		changes = atomic_get(&timer_changes);
		first = first_timer(0U, false);
		timeout = (first != NULL) ? timeout_at(first->fire_time) : K_FOREVER;

		/*
		 * Stop the timeout first: the kernel would do both with interrupts locked, and
		 * each can program its clock. The work item is not cancelled, as it could not
		 * be submitted again until its handler, which can be the caller, returns.
		 */
		(void)k_work_reschedule_for_queue(&sub_iot_work_q, &timer_work, K_FOREVER);
		if (first != NULL) {
			(void)k_work_reschedule_for_queue(&sub_iot_work_q, &timer_work, timeout);
		}
	} while (atomic_get(&timer_changes) != changes);

	if (!in_isr) {
		k_sched_unlock();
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
	task->priority = priority;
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
	timer_tick_t now = timer_get_counter_value();
	struct sub_iot_task *task;
	k_spinlock_key_t key;
	atomic_val_t changes;

	ARG_UNUSED(work);

	while (true) {
		changes = atomic_get(&timer_changes);
		task = first_timer(now, true);
		if (task == NULL) {
			break;
		}

		key = k_spin_lock(&lock);

		/* Search again if the event was changed or cancelled meanwhile */
		if (atomic_get(&timer_changes) == changes) {
			/* An event expiring while the task is posted does not post it again */
			if (!task->posted) {
				task_post(task, task->timer_priority, task->timer_arg);
			}

			if (task->period > 0U) {
				task->fire_time = now + task->period;
			} else {
				task->timer_pending = false;
			}
			atomic_inc(&timer_changes);
		}

		k_spin_unlock(&lock, key);
	}

	timer_arm();
	run_kick();
}

/* First instance of a task */
static struct sub_iot_task *find_task(task_t fn)
{
	for (size_t i = 0; i < task_count; i++) {
		if (tasks[i].fn == fn) {
			return &tasks[i];
		}
	}

	return NULL;
}

static struct sub_iot_task *next_instance(const struct sub_iot_task *task)
{
	return (task->next_instance != 0U) ? &tasks[task->next_instance] : NULL;
}

/*
 * Instance of a task registered several times that is posted with an argument,
 * from its first instance. A task registered once is posted with any argument.
 * Must be called with the lock held.
 */
static struct sub_iot_task *find_posted(struct sub_iot_task *task, void *arg)
{
	for (; task != NULL; task = next_instance(task)) {
		if (task->posted && (!task->multiple || (task->arg == arg))) {
			return task;
		}
	}

	return NULL;
}

error_t sched_register_task_allow_multiple(task_t fn, bool allow)
{
	struct sub_iot_task *task;
	error_t err = SUCCESS;
	k_spinlock_key_t key;
	size_t count;

	while (true) {
		count = task_count;
		task = find_task(fn);
		if ((task != NULL) && !allow) {
			return -EALREADY;
		}

		key = k_spin_lock(&lock);
		if (task_count == count) {
			break;
		}

		/* A task was registered meanwhile, it can be the same one */
		k_spin_unlock(&lock, key);
	}

	if (count == ARRAY_SIZE(tasks)) {
		err = -ENOMEM;
	} else {
		tasks[count].fn = fn;
		tasks[count].multiple = allow;

		/* Earlier instances of the task now also match on the argument */
		while (task != NULL) {
			task->multiple = true;
			if (task->next_instance == 0U) {
				task->next_instance = (uint8_t)count;
				break;
			}
			task = next_instance(task);
		}

		task_count++;
	}

	k_spin_unlock(&lock, key);

	if (err != SUCCESS) {
		LOG_ERR("Too many tasks, increase CONFIG_SUB_IOT_SCHEDULER_MAX_TASKS");
	}

	/* As scheduler.h says: no caller expects it, and the stack needs each task */
	assert(err != -ENOMEM);

	return err;
}

error_t sched_post_task_prio(task_t fn, uint8_t priority, void *arg)
{
	k_spinlock_key_t key;
	struct sub_iot_task *task;
	error_t err = SUCCESS;

	if (priority > MIN_PRIORITY) {
		return -ESIZE;
	}

	task = find_task(fn);
	if (task == NULL) {
		return -EINVAL;
	}

	key = k_spin_lock(&lock);

	if (find_posted(task, arg) != NULL) {
		err = -EALREADY;
	} else {
		/* First instance of the task that is not posted */
		while ((task != NULL) && task->posted) {
			task = next_instance(task);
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
	struct sub_iot_task *task = find_task(fn);
	error_t err = SUCCESS;
	k_spinlock_key_t key;

	if (task == NULL) {
		return -EINVAL;
	}

	key = k_spin_lock(&lock);

	task = find_posted(task, arg);
	if (task == NULL) {
		err = -EALREADY;
	} else {
		task->posted = false;
		(void)sys_slist_find_and_remove(&run_lists[task->priority], &task->node);
	}

	k_spin_unlock(&lock, key);

	return err;
}

bool sched_is_scheduled_with_arg(task_t fn, void *arg)
{
	struct sub_iot_task *task = find_task(fn);
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool posted = (find_posted(task, arg) != NULL);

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

	task = find_task(fn);
	if (task == NULL) {
		return EINVAL;
	}

	key = k_spin_lock(&lock);

	/* Only the timing of a pending event can be updated */
	if (task->timer_pending && (task->timer_priority != priority)) {
		err = EALREADY;
	} else {
		if (!task->timer_pending) {
			task->timer_pending = true;
			task->timer_priority = priority;
			task->timer_arg = arg;
		}
		task->fire_time = fire_time;
		task->period = period;
		atomic_inc(&timer_changes);
	}

	k_spin_unlock(&lock, key);

	if (err == SUCCESS) {
		timer_arm();
	}

	return err;
}

error_t timer_add_event(timer_event *event)
{
	timer_tick_t fire_time = timer_get_counter_value() + event->next_event;

	/* A fire time of 0 means now, but the counter also gets there when it wraps around */
	if ((fire_time == 0U) && (event->next_event != 0U)) {
		fire_time = 1U;
	}

	return timer_post_task_prio(event->f, fire_time, event->priority, event->period,
				    event->arg);
}

error_t timer_cancel_task(task_t fn)
{
	struct sub_iot_task *task = find_task(fn);
	error_t err = EALREADY;
	k_spinlock_key_t key;

	if (task == NULL) {
		return EALREADY;
	}

	key = k_spin_lock(&lock);

	if (task->timer_pending) {
		task->timer_pending = false;
		atomic_inc(&timer_changes);
		err = SUCCESS;
	}

	k_spin_unlock(&lock, key);

	if (err == SUCCESS) {
		timer_arm();
	}

	return err;
}

void timer_cancel_event(timer_event *event)
{
	(void)timer_cancel_task(event->f);
	(void)sched_cancel_task(event->f);
}

bool timer_is_task_scheduled(task_t fn)
{
	struct sub_iot_task *task = find_task(fn);

	return (task != NULL) && task->timer_pending;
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
