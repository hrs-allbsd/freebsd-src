/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <err.h>

#include "ukern_compat.h"

#undef malloc
#undef free

struct ukern_waiter {
	struct ukern_waiter *next;
	const void *channel;
	pthread_cond_t cv;
};

static pthread_mutex_t sleep_lock = PTHREAD_MUTEX_INITIALIZER;
static struct ukern_waiter *waiters;

void *
ukern_alloc(size_t size, int flags)
{
	void *ptr;

	ptr = (flags & M_ZERO) != 0 ? calloc(1, size) : malloc(size);
	if (ptr == NULL && (flags & M_WAITOK) != 0)
		err(1, "Kernel compatibility allocation");
	return (ptr);
}

void
ukern_free(void *ptr)
{
	free(ptr);
}

void
ukern_mtx_init(struct mtx *m)
{
	int error;

	error = pthread_mutex_init(&m->mutex, NULL);
	if (error != 0)
		errc(1, error, "Kernel compatibility mutex initialization");
}

void
ukern_mtx_destroy(struct mtx *m)
{
	pthread_mutex_destroy(&m->mutex);
}

void
ukern_mtx_lock(struct mtx *m)
{
	pthread_mutex_lock(&m->mutex);
}

void
ukern_mtx_unlock(struct mtx *m)
{
	pthread_mutex_unlock(&m->mutex);
}

int
ukern_sleep(const void *channel, struct mtx *m, int flags, int ticks)
{
	struct timespec deadline;
	struct ukern_waiter waiter, **link;
	int error;

	waiter.channel = channel;
	error = pthread_cond_init(&waiter.cv, NULL);
	if (error != 0)
		errc(1, error, "Kernel compatibility condition initialization");
	pthread_mutex_lock(&sleep_lock);
	waiter.next = waiters;
	waiters = &waiter;
	ukern_mtx_unlock(m);
	if (ticks == 0) {
		error = pthread_cond_wait(&waiter.cv, &sleep_lock);
	} else {
		clock_gettime(CLOCK_REALTIME, &deadline);
		deadline.tv_nsec += (long)ticks * 1000000;
		deadline.tv_sec += deadline.tv_nsec / 1000000000L;
		deadline.tv_nsec %= 1000000000L;
		error = pthread_cond_timedwait(&waiter.cv, &sleep_lock,
		    &deadline);
	}
	for (link = &waiters; *link != &waiter; link = &(*link)->next)
		continue;
	*link = waiter.next;
	pthread_mutex_unlock(&sleep_lock);
	pthread_cond_destroy(&waiter.cv);
	if ((flags & PDROP) == 0)
		ukern_mtx_lock(m);
	return (error);
}

void
ukern_wakeup(const void *channel)
{
	struct ukern_waiter *waiter;

	pthread_mutex_lock(&sleep_lock);
	for (waiter = waiters; waiter != NULL; waiter = waiter->next)
		if (waiter->channel == channel)
			pthread_cond_signal(&waiter->cv);
	pthread_mutex_unlock(&sleep_lock);
}

int
ukern_sbuf_nl_terminate(struct sbuf *sb)
{
	ssize_t len;

	len = sbuf_len(sb);
	if (len > 0 && sb->s_buf[len - 1] == '\n')
		return (0);
	return (sbuf_putc(sb, '\n'));
}

int
ukern_printf_drain(void *arg __unused, const char *data, int len)
{
	return (fwrite(data, 1, len, stderr));
}

kobj_t
kobj_create(kobj_class_t cls, struct malloc_type *type __unused, int flags)
{
	kobj_t obj;

	obj = ukern_alloc(cls->size, flags | M_ZERO);
	if (obj == NULL)
		return (NULL);
	if (cls->ops == NULL) {
		cls->ops = ukern_alloc(sizeof(*cls->ops), M_WAITOK | M_ZERO);
		cls->ops->cls = cls;
	}
	cls->refs++;
	obj->ops = cls->ops;
	return (obj);
}

void
kobj_delete(kobj_t obj, struct malloc_type *type __unused)
{
	kobj_class_t cls;

	cls = obj->ops->cls;
	if (--cls->refs == 0) {
		free(cls->ops);
		cls->ops = NULL;
	}
	free(obj);
}

kobj_method_t *
kobj_lookup_method(kobj_class_t cls, kobj_method_t **cache __unused,
    kobjop_desc_t desc)
{
	const kobj_class_t *base;
	kobj_method_t *method;

	for (method = cls->methods; method->desc != NULL; method++)
		if (method->desc == desc)
			return (method);
	if (cls->baseclasses != NULL) {
		for (base = cls->baseclasses; *base != NULL; base++) {
			method = kobj_lookup_method(*base, NULL, desc);
			if (method != &desc->deflt)
				return (method);
		}
	}
	return (&desc->deflt);
}

int
kobj_error_method(void)
{
	return (ENXIO);
}

struct uuid *
kern_uuidgen(struct uuid *id, size_t count)
{
	if (uuidgen(id, count) != 0)
		err(1, "uuidgen");
	return (id);
}

int
parse_uuid(const char *str, struct uuid *id)
{
	uint32_t status;

	uuid_from_string(str, id, &status);
	return (status == uuid_s_ok ? 0 : EINVAL);
}

int
snprintf_uuid(char *buffer, size_t size, struct uuid *id)
{
	return (snprintf(buffer, size,
	    "%08x-%04x-%04x-%02x%02x-%02x%02x%02x%02x%02x%02x",
	    id->time_low, id->time_mid, id->time_hi_and_version,
	    id->clock_seq_hi_and_reserved, id->clock_seq_low, id->node[0],
	    id->node[1], id->node[2], id->node[3], id->node[4], id->node[5]));
}

int
sbuf_printf_uuid(struct sbuf *sb, struct uuid *id)
{
	char buf[37];

	snprintf_uuid(buf, sizeof(buf), id);
	return (sbuf_cat(sb, buf));
}

void
be_uuid_dec(const void *buffer, struct uuid *id)
{
	const uint8_t *p = buffer;

	id->time_low = be32dec(p);
	id->time_mid = be16dec(p + 4);
	id->time_hi_and_version = be16dec(p + 6);
	id->clock_seq_hi_and_reserved = p[8];
	id->clock_seq_low = p[9];
	memcpy(id->node, p + 10, sizeof(id->node));
}

void
be_uuid_enc(void *buffer, const struct uuid *id)
{
	uint8_t *p = buffer;

	be32enc(p, id->time_low);
	be16enc(p + 4, id->time_mid);
	be16enc(p + 6, id->time_hi_and_version);
	p[8] = id->clock_seq_hi_and_reserved;
	p[9] = id->clock_seq_low;
	memcpy(p + 10, id->node, sizeof(id->node));
}

void
le_uuid_dec(const void *buffer, struct uuid *id)
{
	const uint8_t *p = buffer;

	id->time_low = le32dec(p);
	id->time_mid = le16dec(p + 4);
	id->time_hi_and_version = le16dec(p + 6);
	id->clock_seq_hi_and_reserved = p[8];
	id->clock_seq_low = p[9];
	memcpy(id->node, p + 10, sizeof(id->node));
}

void
le_uuid_enc(void *buffer, const struct uuid *id)
{
	uint8_t *p = buffer;

	le32enc(p, id->time_low);
	le16enc(p + 4, id->time_mid);
	le16enc(p + 6, id->time_hi_and_version);
	p[8] = id->clock_seq_hi_and_reserved;
	p[9] = id->clock_seq_low;
	memcpy(p + 10, id->node, sizeof(id->node));
}


void
ukern_panic(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vwarnx(fmt, ap);
	va_end(ap);
	abort();
}

time_t
ukern_uptime(void)
{
	struct timespec now;

	clock_gettime(CLOCK_MONOTONIC, &now);
	return (now.tv_sec);
}

struct ukern_zone {
	size_t size;
	size_t limit;
	size_t inuse;
	pthread_mutex_t lock;
};

uma_zone_t
ukern_zone_create(size_t size)
{
	uma_zone_t zone;

	zone = ukern_alloc(sizeof(*zone), M_WAITOK | M_ZERO);
	zone->size = size;
	pthread_mutex_init(&zone->lock, NULL);
	return (zone);
}

void
uma_zone_set_max(uma_zone_t zone, size_t limit)
{
	pthread_mutex_lock(&zone->lock);
	zone->limit = limit;
	pthread_mutex_unlock(&zone->lock);
}

void *
ukern_zone_alloc(uma_zone_t zone, int flags)
{
	void *ptr;

	pthread_mutex_lock(&zone->lock);
	if (zone->limit != 0 && zone->inuse >= zone->limit) {
		pthread_mutex_unlock(&zone->lock);
		return (NULL);
	}
	zone->inuse++;
	pthread_mutex_unlock(&zone->lock);
	ptr = ukern_alloc(zone->size, flags);
	if (ptr == NULL) {
		pthread_mutex_lock(&zone->lock);
		zone->inuse--;
		pthread_mutex_unlock(&zone->lock);
	}
	return (ptr);
}

void
ukern_zone_free(uma_zone_t zone, void *ptr)
{
	free(ptr);
	pthread_mutex_lock(&zone->lock);
	assert(zone->inuse > 0);
	zone->inuse--;
	pthread_mutex_unlock(&zone->lock);
}

void
uma_zdestroy(uma_zone_t zone)
{
	assert(zone->inuse == 0);
	pthread_mutex_destroy(&zone->lock);
	free(zone);
}

void
ukern_sx_lock(struct sx *sx)
{
	ukern_mtx_lock(&sx->lock);
	sx->owner = pthread_self();
}

void
ukern_sx_unlock(struct sx *sx)
{
	assert(pthread_equal(sx->owner, pthread_self()));
	ukern_mtx_unlock(&sx->lock);
}

bool
ukern_sx_owned(struct sx *sx)
{
	return (pthread_equal(sx->owner, pthread_self()));
}

struct devstat *
devstat_new_entry(const void *dev_name __unused, int unit_number __unused,
    uint32_t block_size __unused, devstat_support_flags flags __unused,
    devstat_type_flags device_type __unused,
    devstat_priority priority __unused)
{
	/* Userland has no kernel device statistics registry. */
	return (NULL);
}

void
devstat_remove_entry(struct devstat *ds __unused)
{
}
