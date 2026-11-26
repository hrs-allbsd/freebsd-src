/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _UKERN_TASKQUEUE_H_
#define	_UKERN_TASKQUEUE_H_

#include <sys/cdefs.h>
#include <sys/queue.h>
#include <stdint.h>

typedef void task_fn_t(void *, int);
typedef void (*taskqueue_enqueue_fn)(void *);

struct task {
	STAILQ_ENTRY(task) ta_link;
	uint16_t ta_pending;
	uint8_t ta_priority;
	task_fn_t *ta_func;
	void *ta_context;
};

#define	TASK_INIT(task, priority, func, context) do {	\
	(task)->ta_pending = 0;				\
	(task)->ta_priority = (priority);		\
	(task)->ta_func = (func);			\
	(task)->ta_context = (context);			\
} while (0)

struct taskqueue;
/* Dedicated queues use taskqueue_thread_enqueue and one worker. */
struct taskqueue *taskqueue_create(const char *, int,
    taskqueue_enqueue_fn, void *);
void	taskqueue_thread_enqueue(void *);
int	taskqueue_start_threads(struct taskqueue **, int, int, const char *, ...)
	    __printflike(4, 5);
int	taskqueue_enqueue(struct taskqueue *, struct task *);
/* The caller must quiesce producers before freeing the queue. */
void	taskqueue_free(struct taskqueue *);

#endif
