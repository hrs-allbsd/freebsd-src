/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include "ugeom_compat.h"

static struct mtx topology_lock = { PTHREAD_MUTEX_INITIALIZER };
static _Thread_local bool topology_owned;

bool
ugeom_topology_owned(void)
{
	return (topology_owned);
}

void
ugeom_topology_lock(void)
{
	assert(!topology_owned);
	ukern_mtx_lock(&topology_lock);
	topology_owned = true;
}

void
ugeom_topology_unlock(void)
{
	assert(topology_owned);
	topology_owned = false;
	ukern_mtx_unlock(&topology_lock);
}

int
ugeom_topology_sleep(const void *channel, int ticks)
{
	int error;

	assert(topology_owned);
	topology_owned = false;
	error = ukern_sleep(channel, &topology_lock, 0, ticks);
	topology_owned = true;
	return (error);
}

static struct mtx bio_lock = { PTHREAD_MUTEX_INITIALIZER };

void
biodone(struct bio *bp)
{
	if (bp->bio_done != NULL && bp->bio_done != biodone) {
		bp->bio_done(bp);
		return;
	}
	ukern_mtx_lock(&bio_lock);
	bp->bio_flags |= BIO_DONE;
	ukern_wakeup(bp);
	ukern_mtx_unlock(&bio_lock);
}

int
biowait(struct bio *bp, const char *msg __unused)
{
	int error;

	ukern_mtx_lock(&bio_lock);
	while ((bp->bio_flags & BIO_DONE) == 0)
		ukern_sleep(bp, &bio_lock, 0, 0);
	error = bp->bio_error;
	ukern_mtx_unlock(&bio_lock);
	return (error);
}
