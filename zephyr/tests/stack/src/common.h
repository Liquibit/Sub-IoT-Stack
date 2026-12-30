/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SUB_IOT_ZEPHYR_TESTS_STACK_SRC_COMMON_H_
#define SUB_IOT_ZEPHYR_TESTS_STACK_SRC_COMMON_H_

#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>

#include "scheduler.h"
#include "timer.h"

/* Number of test tasks, see test_task() */
#define TEST_TASK_COUNT 16

/* Execution of a test task, recorded by the task itself */
struct task_record {
	/* Index of the task, see test_task() */
	unsigned int index;
	/* Argument the task was called with */
	void *arg;
	/* Counter value when the task ran */
	timer_tick_t ran_at;
	/* Thread the task ran on */
	k_tid_t thread;
};

/* Thread running the Sub-IoT scheduler, set by bootstrap() */
extern k_tid_t stack_thread;

/**
 * @brief Wait until the stack thread ran bootstrap().
 *
 * @return 0 on success, -EAGAIN on timeout.
 */
int stack_wait_ready(void);

/**
 * @brief Run a function on the Sub-IoT stack thread and wait for its completion.
 *
 * The Sub-IoT API is not thread safe, so the tests call it from a scheduler task. The
 * function must not use the ztest assertions, which abort the calling thread: it stores
 * its results in @p arg and the test checks them afterwards.
 *
 * @param fn Function to run.
 * @param arg Argument of @p fn.
 *
 * @return 0 on success, negative errno code if the function could not be run.
 */
int run_on_stack(void (*fn)(void *arg), void *arg);

/**
 * @brief Get a test task.
 *
 * Test tasks are registered with the scheduler. When run, they record their execution.
 *
 * @param index Index of the task, lower than TEST_TASK_COUNT.
 *
 * @return The task.
 */
task_t test_task(unsigned int index);

/**
 * @brief Cancel the pending test tasks and clear the task records.
 *
 * Must be called from the test thread.
 *
 * @return 0 on success, negative errno code if the stack thread does not respond.
 */
int records_reset(void);

/**
 * @brief Wait until a number of test task executions were recorded.
 *
 * @param count Number of records to wait for.
 * @param timeout Maximum time to wait.
 *
 * @return 0 on success, -EAGAIN on timeout.
 */
int records_wait(size_t count, k_timeout_t timeout);

/** @brief Get the number of recorded test task executions. */
size_t records_count(void);

/** @brief Get a test task execution record, in order of execution. */
const struct task_record *records_get(size_t index);

/**
 * @brief Check the EEPROM content written at boot.
 *
 * Called by bootstrap() before the D7AP file system is initialized, when the EEPROM back
 * end is used. See test_storage.c.
 */
void storage_check_first_boot(void);

#endif /* SUB_IOT_ZEPHYR_TESTS_STACK_SRC_COMMON_H_ */
