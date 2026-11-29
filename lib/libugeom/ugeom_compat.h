/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _UGEOM_COMPAT_H_
#define	_UGEOM_COMPAT_H_

#include "ukern_compat.h"
#include "ukern_taskqueue.h"

#include <sys/sys/bio.h>

struct g_bioq;
struct gctl_req;

extern struct mtx g_eventlock;
extern struct g_bioq g_bio_run_down;
extern struct g_bioq g_bio_run_up;
int	g_ctl_request(struct gctl_req *, int);

#define	M_GEOM			NULL
#define	gctl_error		ugeom_gctl_error
#define	gctl_msg		ugeom_gctl_msg
#define	gctl_post_messages	ugeom_gctl_post_messages
#define	gctl_get_param		ugeom_gctl_get_param

bool	ugeom_topology_owned(void);
void	ugeom_topology_lock(void);
void	ugeom_topology_unlock(void);
int	ugeom_topology_sleep(const void *, int);

#define	g_topology_lock()		ugeom_topology_lock()
#define	g_topology_unlock()		ugeom_topology_unlock()
#define	g_topology_locked()		ugeom_topology_owned()
#define	g_topology_assert()		assert(ugeom_topology_owned())
#define	g_topology_assert_not()	assert(!ugeom_topology_owned())
#define	g_topology_sleep(chan, timo)	ugeom_topology_sleep((chan), (timo))

bool	ugeom_stopping(void);
bool	ugeom_is_worker(void);
int	ugeom_start_modules(bool);
int	ugeom_stop_modules(void);

#endif
