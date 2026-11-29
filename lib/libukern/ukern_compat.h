/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _UKERN_COMPAT_H_
#define	_UKERN_COMPAT_H_

#include <sys/param.h>
#include <sys/priority.h>
#include <sys/time.h>
#include <sys/endian.h>
#include <sys/sys/kobj.h>
#include <sys/sbuf.h>
#include <sys/sys/devicestat.h>

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <limits.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <uuid.h>

struct mtx {
	pthread_mutex_t mutex;
};

struct sx {
	struct mtx lock;
	pthread_t owner;
};

/* The userland method table is immutable after the object is created. */
#undef KOBJOPLOOKUP
#define KOBJOPLOOKUP(obj, op) ((op##_t *)kobj_lookup_method(	\
    (obj)->ops->cls, NULL, &op##_desc)->func)

struct malloc_type;

#define	MALLOC_DECLARE(type)	extern struct malloc_type *type
#define	MALLOC_DEFINE(type, shortdesc, longdesc) \
	struct malloc_type *type __unused

#define	KASSERT(test, message)	assert(test)
#define	MPASS(test)		assert(test)
#define	M_WAITOK		0x01
#define	M_NOWAIT		0x02
#define	M_ZERO			0x04
#define	MTX_DEF			0
#define	MA_OWNED		0
#define	EJUSTRETURN		(-2)
#define	ENOIOCTL		ENOTTY
#define	panic			ukern_panic
void	ukern_panic(const char *, ...) __dead2 __printflike(1, 2);
#define	__diagused
#define	__read_mostly
#define	MODULE_DEPEND(...)
#define	MODULE_VERSION(...)
#define	arc4rand(buf, len, reseed)	arc4random_buf((buf), (len))

#define	cold			0
#define	bootverbose		0
#define	maxphys			(1024 * 1024)
#define	SDT_PROVIDER_DEFINE(...)
#define	SDT_PROVIDER_DECLARE(...)
#define	SDT_PROBE_DEFINE2(...)
#define	SDT_PROBE_DEFINE3(...)
#define	SDT_PROBE2(...)
#define	SDT_PROBE3(...)
#define FEATURE(...)
#define CTASSERT(test) _Static_assert(test, #test)
#define	SYSCTL_DECL(...)
/* Accept a leading static without emitting a sysctl registration. */
#define	SYSCTL_NODE(parent, nbr, name, ...) \
	void ukern_sysctl##parent##_##name(void) __unused
#define	SYSCTL_INT(...)
#define	SYSCTL_BOOL(...)
#define	SYSCTL_PROC(...)
#define	SYSCTL_ULONG(...)
#define	SYSCTL_UINT(...)
#define	SYSCTL_STRING(...)
#define	TUNABLE_INT(...)
#define	TUNABLE_STR(...)
#define	TUNABLE_ULONG_FETCH(...)
#define	bitcount32(x) __builtin_popcount(x)
#define	CTR0(...)
#define	CTR1(...)
#define	CTR2(...)
#define	CTR3(...)
#define	CTR4(...)
#define	TSWAIT(...)
#define	TSUNWAIT(...)
#define	TSHOLD(...)
#define	TSRELEASE(...)
/* Kernel scheduler operations have no userland equivalent here. */
#define	thread_lock(td)		((void)0)
#define	sched_prio(td, prio)	((void)0)
#define	thread_unlock(td)	((void)0)
#define	THREAD_NO_SLEEPING()
#define	THREAD_SLEEPING_OK()

void	*ukern_alloc(size_t, int);
#define	malloc(size, type, flags)	ukern_alloc((size), (flags))
#define	free(ptr, type)		ukern_free(ptr)
void	ukern_free(void *);

void	ukern_mtx_init(struct mtx *);
void	ukern_mtx_destroy(struct mtx *);
void	ukern_mtx_lock(struct mtx *);
void	ukern_mtx_unlock(struct mtx *);
int	ukern_sleep(const void *, struct mtx *, int, int);
void	ukern_wakeup(const void *);

#define	mtx_init(m, name, type, flags)	ukern_mtx_init(m)
#define	mtx_destroy(m)		ukern_mtx_destroy(m)
#define	mtx_lock(m)		ukern_mtx_lock(m)
#define	mtx_unlock(m)		ukern_mtx_unlock(m)
#define	mtx_assert(m, how)	((void)0)
#define	msleep(c, m, flags, name, t)	ukern_sleep((c), (m), (flags), (t))
#define	wakeup(c)		ukern_wakeup(c)
#define	SX_XLOCKED		true
#define	SX_UNLOCKED		false
#define	SX_LOCKED		true
#define	SA_LOCKED		true
#define	SA_XLOCKED		true
#define	sx_init(s, name)		ukern_mtx_init(&(s)->lock)
#define	sx_destroy(s)		ukern_mtx_destroy(&(s)->lock)
#define	sx_xlock(s)		ukern_sx_lock(s)
#define	sx_slock(s)		ukern_sx_lock(s)
#define	sx_sunlock(s)		ukern_sx_unlock(s)
#define	sx_xunlock(s)		ukern_sx_unlock(s)
#define	sx_xlocked(s)		ukern_sx_owned(s)
#define	sx_assert(s, own)	assert(ukern_sx_owned(s) == (own))
void	ukern_sx_lock(struct sx *);
void	ukern_sx_unlock(struct sx *);
bool	ukern_sx_owned(struct sx *);

typedef bool boolean_t;
typedef uint64_t uoff_t;
#define TRUE true
#define FALSE false
#define atomic_add_int(p, n) ((void)__atomic_fetch_add((p), (n), __ATOMIC_SEQ_CST))
#define atomic_fetchadd_int(p, n) __atomic_fetch_add((p), (n), __ATOMIC_SEQ_CST)
#define atomic_load_acq_int(p) __atomic_load_n((p), __ATOMIC_ACQUIRE)

#define atomic_add_long(p, n) ((void)__atomic_fetch_add((p), (n), __ATOMIC_SEQ_CST))
#define atomic_fetchadd_long(p, n) __atomic_fetch_add((p), (n), __ATOMIC_SEQ_CST)
#define atomic_testandset_long(p, n) \
    ((__atomic_fetch_or((p), 1UL << (n), __ATOMIC_SEQ_CST) >> (n)) & 1)
#define atomic_testandclear_long(p, n) \
    ((__atomic_fetch_and((p), ~(1UL << (n)), __ATOMIC_SEQ_CST) >> (n)) & 1)

#define rwlock		sx
#define rw_init		sx_init
#define rw_destroy	sx_destroy
#define rw_rlock	sx_slock
#define rw_runlock	sx_sunlock
#define rw_wlock	sx_xlock
#define rw_wunlock	sx_xunlock
#define rw_assert	sx_assert
#define RA_WLOCKED	SX_XLOCKED

typedef struct ukern_zone *uma_zone_t;
uma_zone_t ukern_zone_create(size_t);
void *ukern_zone_alloc(uma_zone_t, int);
void ukern_zone_free(uma_zone_t, void *);
void uma_zone_set_max(uma_zone_t, size_t);
void uma_zdestroy(uma_zone_t);
#define	uma_zcreate(name, size, ...)	ukern_zone_create(size)
#define	uma_zalloc(zone, flags)	ukern_zone_alloc((zone), (flags))
#define	uma_zfree(zone, ptr)	ukern_zone_free((zone), (ptr))

struct devstat *devstat_new_entry(const void *, int, uint32_t,
    devstat_support_flags, devstat_type_flags, devstat_priority);
void	devstat_remove_entry(struct devstat *);

#define	sbuf_nl_terminate	ukern_sbuf_nl_terminate
int	ukern_sbuf_nl_terminate(struct sbuf *);
#define	sbuf_printf_drain	ukern_printf_drain
int	ukern_printf_drain(void *, const char *, int);

#define	hz			1000
#define	time_uptime		ukern_uptime()
#define	root_mount_hold(name)	NULL
#define	root_mount_rel(token)	((void)(token))
#define	KFAIL_POINT_ERROR(...)
time_t	ukern_uptime(void);

struct uuid *kern_uuidgen(struct uuid *, size_t);
int	parse_uuid(const char *, struct uuid *);
int	snprintf_uuid(char *, size_t, struct uuid *);
int	sbuf_printf_uuid(struct sbuf *, struct uuid *);
void	be_uuid_dec(const void *, struct uuid *);
void	be_uuid_enc(void *, const struct uuid *);
void	le_uuid_dec(const void *, struct uuid *);
void	le_uuid_enc(void *, const struct uuid *);

#endif
