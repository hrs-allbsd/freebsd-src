/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <atf-c.h>
#include <dlfcn.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>

#include "ukern_taskqueue.h"

static bool fail_create;

int
pthread_create(pthread_t *thread, const pthread_attr_t *attr,
    void *(*start)(void *), void *arg)
{
	int (*create)(pthread_t *, const pthread_attr_t *, void *(*)(void *),
	    void *);

	if (fail_create)
		return (EAGAIN);
	create = dlsym(RTLD_NEXT, "pthread_create");
	ATF_REQUIRE(create != NULL);
	return (create(thread, attr, start, arg));
}

struct calls {
	int count;
	int order[3];
	int pending[3];
};

struct record {
	struct calls *calls;
	int id;
};

static void
record_call(void *arg, int pending)
{
	struct record *record = arg;
	struct calls *calls = record->calls;
	int index;

	index = calls->count++;
	if (index < 3) {
		calls->order[index] = record->id;
		calls->pending[index] = pending;
	}
}

ATF_TC_WITHOUT_HEAD(priority_and_pending);
ATF_TC_BODY(priority_and_pending, tc __unused)
{
	struct taskqueue *queue;
	struct task low, high, peer;
	struct calls calls = {0};
	struct record records[] = {{&calls, 0}, {&calls, 1}, {&calls, 2}};

	queue = taskqueue_create("test", 0, taskqueue_thread_enqueue, &queue);
	ATF_REQUIRE(queue != NULL);
	TASK_INIT(&low, 0, record_call, &records[0]);
	TASK_INIT(&high, 1, record_call, &records[1]);
	TASK_INIT(&peer, 1, record_call, &records[2]);
	ATF_REQUIRE_EQ(0, taskqueue_enqueue(queue, &low));
	ATF_REQUIRE_EQ(0, taskqueue_enqueue(queue, &high));
	ATF_REQUIRE_EQ(0, taskqueue_enqueue(queue, &peer));
	for (unsigned int i = 0; i < UINT16_MAX; i++)
		ATF_REQUIRE_EQ(0, taskqueue_enqueue(queue, &high));

	ATF_REQUIRE_EQ(0, taskqueue_start_threads(&queue, 1, 0, "test"));
	taskqueue_free(queue);
	ATF_CHECK_EQ(3, calls.count);
	ATF_CHECK_EQ(1, calls.order[0]);
	ATF_CHECK_EQ(2, calls.order[1]);
	ATF_CHECK_EQ(0, calls.order[2]);
	ATF_CHECK_EQ(UINT16_MAX, calls.pending[0]);
	ATF_CHECK_EQ(1, calls.pending[1]);
	ATF_CHECK_EQ(1, calls.pending[2]);
}

struct gate {
	pthread_mutex_t lock;
	pthread_cond_t changed;
	bool release;
	int runs;
	int pending[2];
};

static void
gated_call(void *arg, int pending)
{
	struct gate *gate = arg;
	int index;

	pthread_mutex_lock(&gate->lock);
	index = gate->runs++;
	if (index < 2)
		gate->pending[index] = pending;
	pthread_cond_signal(&gate->changed);
	while (index == 0 && !gate->release)
		pthread_cond_wait(&gate->changed, &gate->lock);
	pthread_mutex_unlock(&gate->lock);
}

ATF_TC_WITHOUT_HEAD(reenqueue_running);
ATF_TC_BODY(reenqueue_running, tc __unused)
{
	struct taskqueue *queue;
	struct task task;
	struct gate gate = {
		.lock = PTHREAD_MUTEX_INITIALIZER,
		.changed = PTHREAD_COND_INITIALIZER,
	};

	queue = taskqueue_create("test", 0, taskqueue_thread_enqueue, &queue);
	ATF_REQUIRE(queue != NULL);
	TASK_INIT(&task, 0, gated_call, &gate);
	ATF_REQUIRE_EQ(0, taskqueue_start_threads(&queue, 1, 0, "test"));
	ATF_REQUIRE_EQ(0, taskqueue_enqueue(queue, &task));
	pthread_mutex_lock(&gate.lock);
	while (gate.runs == 0)
		pthread_cond_wait(&gate.changed, &gate.lock);
	ATF_REQUIRE_EQ(0, taskqueue_enqueue(queue, &task));
	ATF_REQUIRE_EQ(0, taskqueue_enqueue(queue, &task));
	gate.release = true;
	pthread_cond_signal(&gate.changed);
	pthread_mutex_unlock(&gate.lock);

	taskqueue_free(queue);
	ATF_CHECK_EQ(2, gate.runs);
	ATF_CHECK_EQ(1, gate.pending[0]);
	ATF_CHECK_EQ(2, gate.pending[1]);
	pthread_cond_destroy(&gate.changed);
	pthread_mutex_destroy(&gate.lock);
}

ATF_TC_WITHOUT_HEAD(start_failure);
ATF_TC_BODY(start_failure, tc __unused)
{
	struct taskqueue *queue;
	struct task task;
	struct calls calls = {0};
	struct record record = {&calls, 0};

	queue = taskqueue_create("test", 0, taskqueue_thread_enqueue, &queue);
	ATF_REQUIRE(queue != NULL);
	TASK_INIT(&task, 0, record_call, &record);
	ATF_REQUIRE_EQ(0, taskqueue_enqueue(queue, &task));
	ATF_CHECK_EQ(EINVAL, taskqueue_start_threads(&queue, 0, 0, "test"));
	ATF_CHECK_EQ(EOPNOTSUPP, taskqueue_start_threads(&queue, 2, 0, "test"));
	fail_create = true;
	ATF_CHECK_EQ(EAGAIN, taskqueue_start_threads(&queue, 1, 0, "test"));
	fail_create = false;
	taskqueue_free(queue);
	ATF_CHECK_EQ(0, calls.count);
	ATF_CHECK_EQ(0, task.ta_pending);
}

ATF_TP_ADD_TCS(tp)
{

	ATF_TP_ADD_TC(tp, priority_and_pending);
	ATF_TP_ADD_TC(tp, reenqueue_running);
	ATF_TP_ADD_TC(tp, start_failure);
	return (atf_no_error());
}
