/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/disk.h>
#include <sys/file.h>
#include <sys/stat.h>

#include <err.h>
#include <stdatomic.h>
#include <unistd.h>

#include "ugeom_compat.h"
#include "ugeom.h"

#include <geom/geom.h>
#include <geom/geom_ctl.h>
#include <geom/geom_disk.h>
#include <geom/geom_int.h>

#undef free

static struct {
	int fd;
	bool writable;
	bool device;
	bool standalone_ebr;
	off_t size;
	off_t stripesize;
	off_t stripeoffset;
	unsigned int sectorsize;
	unsigned int fwheads;
	unsigned int fwsectors;
	struct g_geom *root;
} disk = { .fd = -1 };

static pthread_t threads[3];
static atomic_bool stopping;
static atomic_bool dirty;
static bool started;
int g_debugflags, g_notaste, g_shutdown;
struct mtx g_eventlock;
struct g_bioq g_bio_run_down, g_bio_run_up;

static int
ugeom_flush(bool force)
{
	int result;
	bool pending;

	pending = atomic_exchange(&dirty, false);
	if (!force && !pending)
		return (0);
	do {
		result = disk.device ? ioctl(disk.fd, DIOCGFLUSH) :
		    fsync(disk.fd);
	} while (result < 0 && errno == EINTR);
	if (result < 0) {
		if (pending)
			atomic_store(&dirty, true);
		return (errno);
	}
	return (0);
}

static int
ugeom_access(struct g_provider *pp __unused, int dr __unused, int dw,
    int de __unused)
{
	return (dw > 0 && !disk.writable ? EROFS : 0);
}

static int
ugeom_grow(off_t size)
{
	struct stat st;
	int error;

	if (size < disk.size)
		return (EINVAL);
	if (size == disk.size)
		return (0);
	if (fstat(disk.fd, &st) == -1)
		return (errno);
	if (size > st.st_size) {
		do {
			error = ftruncate(disk.fd, size);
		} while (error == -1 && errno == EINTR);
		if (error == -1)
			return (errno);
		atomic_store(&dirty, true);
	}
	disk.size = size;
	return (0);
}

static void
ugeom_start(struct bio *bp)
{
	off_t offset;
	size_t left;
	ssize_t n;
	int error;

	error = 0;
	switch (bp->bio_cmd) {
	case BIO_READ:
	case BIO_WRITE:
		while (bp->bio_completed < bp->bio_length) {
			offset = bp->bio_offset + bp->bio_completed;
			left = bp->bio_length - bp->bio_completed;
			if (bp->bio_cmd == BIO_READ)
				n = pread(disk.fd, bp->bio_data +
				    bp->bio_completed, left, offset);
			else
				n = pwrite(disk.fd, bp->bio_data +
				    bp->bio_completed, left, offset);
			if (n < 0 && errno == EINTR)
				continue;
			if (n <= 0) {
				error = n < 0 ? errno : EIO;
				break;
			}
			if (bp->bio_cmd == BIO_WRITE)
				atomic_store(&dirty, true);
			bp->bio_completed += n;
		}
		break;
	case BIO_FLUSH:
		error = ugeom_flush(true);
		break;
	case BIO_RESIZE:
		error = ugeom_grow(bp->bio_offset);
		if (error == 0) {
			g_resize_provider_bio(bp);
			return;
		}
		break;
	case BIO_GETATTR:
		if (g_handleattr_int(bp, "GEOM::candelete", 0) ||
		    g_handleattr_int(bp, "PART::standalone_ebr",
		    disk.standalone_ebr) ||
		    (disk.fwheads != 0 &&
		    (g_handleattr_int(bp, "GEOM::fwheads", disk.fwheads) ||
		    g_handleattr_int(bp, "GEOM::fwsectors", disk.fwsectors))))
			return;
		/* FALLTHROUGH */
	default:
		error = EOPNOTSUPP;
		break;
	}
	g_io_deliver(bp, error);
}

static struct g_class root_class = {
	.name = G_DISK_CLASS_NAME,
	.version = G_VERSION,
	.start = ugeom_start,
	.access = ugeom_access,
};

static void
client_orphan(struct g_consumer *cp)
{

	/* A synchronous request still owns the access and attachment. */
	cp->flags |= G_CF_ORPHAN;
}

static struct g_class client_class = {
	.name = "UGEOM_CLIENT",
	.version = G_VERSION,
	.orphan = client_orphan,
};

static void
attach_root(void *arg __unused, int flag)
{
	struct g_provider *pp;

	assert(flag != EV_CANCEL);
	disk.root = g_new_geom(&root_class, "disk0");
	pp = g_new_providerf(disk.root, "disk0");
	pp->mediasize = disk.size;
	pp->sectorsize = disk.sectorsize;
	pp->stripesize = disk.stripesize;
	pp->stripeoffset = disk.stripeoffset;
	if (disk.writable && !disk.device)
		pp->flags |= G_PF_CANRESIZE;
	g_error_provider(pp, 0);
}

static void
stop_taste(void *arg __unused, int flag)
{
	assert(flag != EV_CANCEL);
	g_shutdown = 1;
}

static void
detach_root(void *arg __unused, int flag)
{
	assert(flag != EV_CANCEL);
	if (disk.root != NULL)
		g_wither_geom(disk.root, ENXIO);
}

static void *
event_worker(void *arg __unused)
{
	g_run_events();
	return (NULL);
}

static void *
down_worker(void *arg __unused)
{
	g_io_schedule_down(NULL);
	return (NULL);
}

static void *
up_worker(void *arg __unused)
{
	g_io_schedule_up(NULL);
	return (NULL);
}

void
g_init(void)
{
	static void *(*const workers[])(void *) = {
		event_worker, down_worker, up_worker
	};
	int error;
	size_t i;

	g_event_init();
	g_io_init();
	for (i = 0; i < nitems(workers); i++) {
		error = pthread_create(&threads[i], NULL, workers[i], NULL);
		if (error != 0)
			errc(1, error, "GEOM worker");
	}
}

bool
ugeom_is_worker(void)
{
	pthread_t self;

	self = pthread_self();
	for (size_t i = 0; i < nitems(threads); i++) {
		if (pthread_equal(self, threads[i]))
			return (true);
	}
	return (false);
}

bool
ugeom_stopping(void)
{
	return (atomic_load(&stopping));
}

int
ugeom_open(const char *path, bool writable, unsigned int sectorsize)
{

	return (ugeom_open_flags(path, writable, sectorsize, 0));
}

int
ugeom_open_flags(const char *path, bool writable, unsigned int sectorsize,
    unsigned int flags)
{
	const struct ugeom_open_options options = {
		.sectorsize = sectorsize,
		.flags = flags,
	};

	return (ugeom_open_with_options(path, writable, &options));
}

int
ugeom_open_with_options(const char *path, bool writable,
    const struct ugeom_open_options *options)
{
	struct stat st;
	unsigned int physical_sectorsize;
	bool fixed_geometry;
	int error, fd, flags;

	if (path == NULL || options == NULL ||
	    (options->flags & ~(UGEOM_OPEN_EBR | UGEOM_OPEN_PHYSECTORSIZE)) != 0 ||
	    options->fwheads > 255 || options->fwsectors > 63)
		return (EINVAL);
	physical_sectorsize = 0;
	if ((options->flags & UGEOM_OPEN_PHYSECTORSIZE) != 0) {
		physical_sectorsize = options->physical_sectorsize;
		if (physical_sectorsize < 512 || !powerof2(physical_sectorsize))
			return (EINVAL);
	}
	fixed_geometry = options->fwheads != 0 || options->fwsectors != 0;
	if (started)
		return (EBUSY);
	fd = open(path, (writable ? O_RDWR : O_RDONLY) | O_CLOEXEC |
	    O_NONBLOCK);
	if (fd < 0)
		return (errno);
	if (fstat(fd, &st) == -1)
		goto fail_errno;
	disk.stripesize = disk.stripeoffset = 0;
	disk.device = S_ISCHR(st.st_mode);
	if (S_ISREG(st.st_mode)) {
		if (flock(fd, (writable ? LOCK_EX : LOCK_SH) | LOCK_NB) == -1)
			goto fail_errno;
		disk.size = st.st_size;
		disk.sectorsize = options->sectorsize != 0 ?
		    options->sectorsize : 512;
		if (physical_sectorsize != 0 && physical_sectorsize < disk.sectorsize)
			goto invalid;
		disk.stripesize = physical_sectorsize;
	} else if (disk.device) {
		if (fixed_geometry || options->flags != 0)
			goto invalid;
		if (ioctl(fd, DIOCGMEDIASIZE, &disk.size) == -1 ||
		    ioctl(fd, DIOCGSECTORSIZE, &disk.sectorsize) == -1)
			goto fail_errno;
		(void)ioctl(fd, DIOCGSTRIPESIZE, &disk.stripesize);
		(void)ioctl(fd, DIOCGSTRIPEOFFSET, &disk.stripeoffset);
		if (options->sectorsize != 0 &&
		    options->sectorsize != disk.sectorsize)
			goto invalid;
	} else {
		goto invalid;
	}
	if (disk.sectorsize < 512 || disk.sectorsize > 4096 ||
	    !powerof2(disk.sectorsize) || disk.size <= 0 ||
	    disk.size % disk.sectorsize != 0)
		goto invalid;
	/*
	 * Disk character devices use GEOM's synchronous physio path.
	 * They can reject the FIONBIO ioctl issued by F_SETFL.
	 */
	if (!disk.device) {
		flags = fcntl(fd, F_GETFL);
		if (flags < 0 ||
		    fcntl(fd, F_SETFL, flags & ~O_NONBLOCK) < 0)
			goto fail_errno;
	}

	disk.fd = fd;
	disk.writable = writable;
	disk.standalone_ebr = (options->flags & UGEOM_OPEN_EBR) != 0;
	disk.fwheads = fixed_geometry ? MAX(1U, options->fwheads) : 0;
	disk.fwsectors = fixed_geometry ? MAX(1U, options->fwsectors) : 0;
	started = true;
	error = g_modevent(NULL, MOD_LOAD, &root_class);
	if (error == 0)
		error = g_modevent(NULL, MOD_LOAD, &client_class);
	if (error == 0)
		error = ugeom_start_modules(writable);
	if (error == 0)
		error = g_waitfor_event(attach_root, NULL, M_WAITOK, NULL);
	if (error != 0)
		(void)ugeom_close();
	else
		g_waitidle(NULL);
	return (error);

invalid:
	error = EINVAL;
	goto fail;
fail_errno:
	error = errno;
fail:
	close(fd);
	return (error);
}

bool
ugeom_active(void)
{
	return (disk.fd >= 0);
}

static void
ugeom_event_wakeup(void)
{
	mtx_lock(&g_eventlock);
	wakeup(&g_wait_event);
	mtx_unlock(&g_eventlock);
}

static void
ugeom_io_wakeup(void)
{
	mtx_lock(&g_bio_run_down.bio_queue_lock);
	wakeup(&g_wait_down);
	mtx_unlock(&g_bio_run_down.bio_queue_lock);
	mtx_lock(&g_bio_run_up.bio_queue_lock);
	wakeup(&g_wait_up);
	mtx_unlock(&g_bio_run_up.bio_queue_lock);
}

int
ugeom_close(void)
{
	int error, detach_error, flush_error;
	size_t i;

	if (!ugeom_active())
		return (0);
	error = g_waitfor_event(stop_taste, NULL, M_WAITOK, NULL);
	detach_error = ugeom_stop_modules();
	if (error == 0)
		error = detach_error;
	detach_error = g_waitfor_event(detach_root, NULL, M_WAITOK, NULL);
	if (error == 0)
		error = detach_error;
	atomic_store(&stopping, true);
	ugeom_event_wakeup();
	ugeom_io_wakeup();
	for (i = 0; i < nitems(threads); i++)
		pthread_join(threads[i], NULL);
	assert(LIST_EMPTY(&root_class.geom));
	flush_error = disk.writable ? ugeom_flush(false) : 0;
	if (error == 0)
		error = flush_error;
	if (close(disk.fd) == -1 && error == 0)
		error = errno;
	disk.fd = -1;
	return (error);
}

char *
ugeom_getxml(void)
{
	struct sbuf *sb;
	char *xml;
	int error;

	if (!ugeom_active()) {
		errno = ENXIO;
		return (NULL);
	}
	sb = sbuf_new_auto();
	if (sb == NULL)
		return (NULL);
	error = g_waitfor_event(g_confxml, sb, M_WAITOK, NULL);
	if (error == 0)
		error = sbuf_error(sb);
	xml = error == 0 ? strdup(sbuf_data(sb)) : NULL;
	sbuf_delete(sb);
	if (error != 0)
		errno = error;
	return (xml);
}

static int
ugeom_ctl_request(struct gctl_req *req, bool writable)
{
	int error;

	error = g_ctl_request(req, FREAD | (writable ? FWRITE : 0));
	return (error != 0 ? error : req->nerror);
}

int
ugeom_issue(struct gctl_req *req)
{
	struct gctl_req_arg *arg;
	struct sbuf *sb;
	u_int i;
	int error, flush_error;

	if (!ugeom_active())
		return (ENXIO);
	if (req == NULL || req->arg == NULL || req->error == NULL ||
	    req->version != GCTL_VERSION || req->narg == 0 ||
	    req->narg > GEOM_CTL_ARG_MAX || req->lerror < 2)
		return (EINVAL);
	req->error[0] = '\0';
	for (i = 0; i < req->narg; i++) {
		arg = &req->arg[i];
		if (arg->name == NULL || arg->value == NULL || arg->len <= 0 ||
		    (arg->flag & GCTL_PARAM_RW) == 0 ||
		    (arg->flag & ~(GCTL_PARAM_RW | GCTL_PARAM_ASCII)) != 0 ||
		    ((arg->flag & (GCTL_PARAM_RD | GCTL_PARAM_ASCII)) ==
		    (GCTL_PARAM_RD | GCTL_PARAM_ASCII) &&
		    ((const char *)arg->value)[arg->len - 1] != '\0'))
			return (EINVAL);
	}
	sb = sbuf_new_auto();
	if (sb == NULL)
		return (ENOMEM);
	for (i = 0; i < req->narg; i++) {
		arg = &req->arg[i];
		arg->kvalue = ukern_alloc(arg->len, M_WAITOK | M_ZERO);
		if ((arg->flag & GCTL_PARAM_RD) != 0)
			memcpy(arg->kvalue, arg->value, arg->len);
	}
	req->serror = sb;
	req->nerror = 0;
	error = ugeom_ctl_request(req, disk.writable);
	g_waitidle(NULL);
	if (sbuf_done(sb))
		strlcpy(req->error, sbuf_data(sb), req->lerror);
	for (i = 0; i < req->narg; i++) {
		arg = &req->arg[i];
		if ((arg->flag & GCTL_PARAM_CHANGED) != 0)
			memcpy(arg->value, arg->kvalue, arg->len);
		arg->flag &= ~GCTL_PARAM_CHANGED;
		free(arg->kvalue);
		arg->kvalue = NULL;
	}
	req->serror = NULL;
	sbuf_delete(sb);
	if (disk.writable) {
		flush_error = ugeom_flush(false);
		if (error == 0 && flush_error != 0) {
			snprintf(req->error, req->lerror, "GEOM flush: %s",
			    strerror(flush_error));
			error = flush_error;
		}
	}
	return (error);
}

struct provider_request {
	const char *name;
	off_t offset;
	size_t length;
	struct g_consumer *consumer;
	struct ugeom_provider_info info;
	bool write;
	int error;
};

static struct g_provider *
lookup_provider(struct provider_request *req, int flag)
{
	struct g_provider *pp;

	assert(flag != EV_CANCEL);
	pp = g_provider_by_name(req->name);
	if (pp == NULL)
		req->error = ENOENT;
	else if (pp->error != 0) {
		req->error = pp->error;
		pp = NULL;
	}
	return (pp);
}

static void
provider_info(void *arg, int flag)
{
	struct provider_request *req = arg;
	struct g_provider *pp;

	pp = lookup_provider(req, flag);
	if (pp != NULL) {
		req->info.mediasize = pp->mediasize;
		req->info.sectorsize = pp->sectorsize;
		req->info.stripesize = pp->stripesize;
		req->info.stripeoffset = pp->stripeoffset;
	}
}

int
ugeom_info(const char *provider, off_t *mediasize, unsigned int *sectorsize)
{
	struct ugeom_provider_info info;
	int error;

	if (!ugeom_active())
		return (ENXIO);
	if (mediasize == NULL || sectorsize == NULL)
		return (EINVAL);
	error = ugeom_get_provider_info(provider, &info);
	if (error == 0) {
		*mediasize = info.mediasize;
		*sectorsize = info.sectorsize;
	}
	return (error);
}

int
ugeom_get_provider_info(const char *provider, struct ugeom_provider_info *info)
{
	struct provider_request req = { .name = provider };
	int error;

	if (!ugeom_active())
		return (ENXIO);
	if (provider == NULL || info == NULL)
		return (EINVAL);
	error = g_waitfor_event(provider_info, &req, M_WAITOK, NULL);
	if (error == 0)
		error = req.error;
	if (error == 0)
		*info = req.info;
	return (error);
}

static void
provider_open(void *arg, int flag)
{
	struct provider_request *req = arg;
	struct g_provider *pp;
	struct g_consumer *cp;
	struct g_geom *gp;

	pp = lookup_provider(req, flag);
	if (pp == NULL)
		return;
	if (pp->sectorsize == 0 || req->offset < 0 ||
	    req->offset > pp->mediasize ||
	    req->length > (uintmax_t)(pp->mediasize - req->offset) ||
	    req->offset % pp->sectorsize != 0 ||
	    req->length % pp->sectorsize != 0) {
		req->error = EINVAL;
		return;
	}
	gp = g_new_geom(&client_class, "io");
	cp = g_new_consumer(gp);
	req->error = g_attach(cp, pp);
	if (req->error == 0) {
		req->error = g_access(cp, !req->write, req->write, 0);
		if (req->error == 0) {
			req->consumer = cp;
			return;
		}
		g_detach(cp);
	}
	g_destroy_consumer(cp);
	g_destroy_geom(gp);
}

static void
provider_close(void *arg, int flag)
{
	struct provider_request *req = arg;
	struct g_consumer *cp;
	struct g_geom *gp;

	assert(flag != EV_CANCEL);
	cp = req->consumer;
	gp = cp->geom;
	g_access(cp, -!req->write, -req->write, 0);
	g_detach(cp);
	g_destroy_consumer(cp);
	g_destroy_geom(gp);
}

static int
ugeom_provider_io(const char *provider, off_t offset, void *data, size_t length,
    bool write)
{
	struct provider_request req = {
		.name = provider,
		.offset = offset,
		.length = length,
		.write = write,
	};
	char *buf;
	size_t count;
	int error, close_error;

	if (!ugeom_active())
		return (ENXIO);
	if (provider == NULL || (data == NULL && length != 0))
		return (EINVAL);
	if (write && !disk.writable)
		return (EROFS);
	error = g_waitfor_event(provider_open, &req, M_WAITOK, NULL);
	if (error != 0 || req.error != 0)
		return (error != 0 ? error : req.error);

	/* BIO_RESIZE completes on the event thread. */
	for (size_t pos = 0; pos < length; pos += count) {
		count = MIN(length - pos, maxphys);
		if (write)
			error = g_write_data(req.consumer, offset + pos,
			    (char *)data + pos, count);
		else {
			buf = g_read_data(req.consumer, offset + pos, count,
			    &error);
			if (buf != NULL) {
				memcpy((char *)data + pos, buf, count);
				free(buf);
			}
		}
		if (error != 0)
			break;
	}
	close_error = g_waitfor_event(provider_close, &req, M_WAITOK, NULL);
	if (error == 0)
		error = close_error;
	g_waitidle(NULL);
	if (error == 0 && write && length != 0)
		error = ugeom_flush(false);
	return (error);
}

int
ugeom_can_write(const char *provider)
{

	return (ugeom_provider_io(provider, 0, NULL, 0, true));
}

int
ugeom_read(const char *provider, off_t offset, void *data, size_t length)
{
	return (length == 0 ? EINVAL :
	    ugeom_provider_io(provider, offset, data, length, false));
}

int
ugeom_write(const char *provider, off_t offset, const void *data, size_t length)
{
	return (length == 0 ? EINVAL : ugeom_provider_io(provider, offset,
	    __DECONST(void *, data), length, true));
}
