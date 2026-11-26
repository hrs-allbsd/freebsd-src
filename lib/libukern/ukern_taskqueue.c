/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <pthread_np.h>

#include "ukern_compat.h"
#include "ukern_taskqueue.h"

struct taskqueue {
	pthread_mutex_t lock;
	pthread_cond_t ready;
	pthread_t thread;
	STAILQ_HEAD(, task) tasks;
	void *context;
	char name[MAXCOMLEN + 1];
	bool started;
	bool stopping;
};

struct taskqueue *
taskqueue_create(const char *name, int flags, taskqueue_enqueue_fn enqueue,
    void *context)
{
	struct taskqueue *queue;
	int error;

	if (enqueue != taskqueue_thread_enqueue) {
		errno = EOPNOTSUPP;
		return (NULL);
	}
	queue = ukern_alloc(sizeof(*queue), flags | M_ZERO);
	if (queue == NULL)
		return (NULL);
	error = pthread_mutex_init(&queue->lock, NULL);
	if (error == 0) {
		error = pthread_cond_init(&queue->ready, NULL);
		if (error != 0)
			pthread_mutex_destroy(&queue->lock);
	}
	if (error != 0) {
		ukern_free(queue);
		errno = error;
		return (NULL);
	}
	STAILQ_INIT(&queue->tasks);
	queue->context = context;
	strlcpy(queue->name, name, sizeof(queue->name));
	return (queue);
}

static void *
taskqueue_worker(void *arg)
{
	struct taskqueue *queue = arg;
	struct task *task;
	int pending;

	pthread_mutex_lock(&queue->lock);
	pthread_set_name_np(pthread_self(), queue->name);
	for (;;) {
		while (STAILQ_EMPTY(&queue->tasks) && !queue->stopping)
			pthread_cond_wait(&queue->ready, &queue->lock);
		task = STAILQ_FIRST(&queue->tasks);
		if (task == NULL)
			break;
		STAILQ_REMOVE_HEAD(&queue->tasks, ta_link);
		pending = task->ta_pending;
		task->ta_pending = 0;
		pthread_mutex_unlock(&queue->lock);
		task->ta_func(task->ta_context, pending);
		pthread_mutex_lock(&queue->lock);
	}
	pthread_mutex_unlock(&queue->lock);
	return (NULL);
}

int
taskqueue_start_threads(struct taskqueue **queuep, int count, int pri __unused,
    const char *name, ...)
{
	struct taskqueue *queue;
	va_list ap;
	int error;

	if (count <= 0)
		return (EINVAL);
	if (count != 1)
		return (EOPNOTSUPP);
	queue = *queuep;
	pthread_mutex_lock(&queue->lock);
	if (queue->started || queue->stopping) {
		pthread_mutex_unlock(&queue->lock);
		return (EBUSY);
	}
	va_start(ap, name);
	vsnprintf(queue->name, sizeof(queue->name), name, ap);
	va_end(ap);
	error = pthread_create(&queue->thread, NULL, taskqueue_worker, queue);
	queue->started = error == 0;
	pthread_mutex_unlock(&queue->lock);
	return (error);
}

void
taskqueue_thread_enqueue(void *context)
{
	struct taskqueue *queue = *(struct taskqueue **)context;

	pthread_mutex_lock(&queue->lock);
	pthread_cond_signal(&queue->ready);
	pthread_mutex_unlock(&queue->lock);
}

int
taskqueue_enqueue(struct taskqueue *queue, struct task *task)
{
	struct task *prev, *next;

	pthread_mutex_lock(&queue->lock);
	if (queue->stopping) {
		pthread_mutex_unlock(&queue->lock);
		return (ENXIO);
	}
	if (task->ta_pending != 0) {
		if (task->ta_pending < UINT16_MAX)
			task->ta_pending++;
		pthread_mutex_unlock(&queue->lock);
		return (0);
	}

	prev = NULL;
	STAILQ_FOREACH(next, &queue->tasks, ta_link) {
		if (next->ta_priority < task->ta_priority)
			break;
		prev = next;
	}
	if (prev == NULL)
		STAILQ_INSERT_HEAD(&queue->tasks, task, ta_link);
	else
		STAILQ_INSERT_AFTER(&queue->tasks, prev, task, ta_link);
	task->ta_pending = 1;
	pthread_mutex_unlock(&queue->lock);
	taskqueue_thread_enqueue(queue->context);
	return (0);
}

void
taskqueue_free(struct taskqueue *queue)
{

	pthread_mutex_lock(&queue->lock);
	queue->stopping = true;
	pthread_cond_signal(&queue->ready);
	pthread_mutex_unlock(&queue->lock);
	if (queue->started)
		pthread_join(queue->thread, NULL);
	else {
		struct task *task;

		while ((task = STAILQ_FIRST(&queue->tasks)) != NULL) {
			STAILQ_REMOVE_HEAD(&queue->tasks, ta_link);
			task->ta_pending = 0;
		}
	}
	pthread_cond_destroy(&queue->ready);
	pthread_mutex_destroy(&queue->lock);
	ukern_free(queue);
}
