/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifdef _KERNEL
#include <sys/param.h>
#include <sys/bio.h>
#include <sys/endian.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/systm.h>
#include <sys/taskqueue.h>
#include <sys/uuid.h>
#else
#include <ugeom_compat.h>
#endif

#include <geom/geom.h>
#include <geom/geom_ctl.h>

#include "g_vdisk.h"

#include "g_vdisk_image.h"
#include "g_vdisk_create.h"

struct g_vdisk_softc {
	struct vdisk_image	image;
	bool			writable;
	bool			detaching;
	uint64_t		resize_size;
	struct mtx		lock;
	struct bio_queue_head	bios;
	struct taskqueue	*queue;
	struct task		task;
};

static const char vdisk_suffix[][sizeof("vdisk")] = {
	[VDISK_VHDF] = "vhd",
	[VDISK_VHD] = "vhd",
	[VDISK_QCOW] = "qcow",
	[VDISK_QCOW2] = "qcow2",
	[VDISK_VHDX] = "vhdx",
	[VDISK_VMDK] = "vmdk",
	[VDISK_VMDKS] = "vmdk",
};

bool
g_vdisk_range(uint64_t offset, uint64_t length, uint64_t size)
{

	return (offset <= size && length <= size - offset);
}

/*
 * Metadata offsets need not be sector-aligned.  Keep each backing BIO
 * aligned and bounded independently of untrusted format metadata.
 */
int
g_vdisk_pread(const struct vdisk_image *image, uint64_t offset, void *dst,
    size_t length)
{
	uint8_t *buf, *p;
	uint64_t start;
	size_t skip, count;
	int error;

	g_topology_assert_not();
	if (!g_vdisk_range(offset, length, image->backing_size))
		return (EINVAL);
	for (p = dst; length != 0; p += count, offset += count,
	    length -= count) {
		start = rounddown2(offset, VDISK_BACKING_SECTOR);
		skip = offset - start;
		count = MIN(length, 65536 - skip);
		buf = g_read_data(image->consumer, start,
		    roundup2(skip + count, VDISK_BACKING_SECTOR), &error);
		if (buf == NULL)
			return (error);
		memcpy(p, buf + skip, count);
		g_free(buf);
	}
	return (0);
}

int
g_vdisk_grow(struct vdisk_image *image, uint64_t size)
{
	struct g_consumer *cp;
	struct g_vdisk_softc *sc;
	int error;

	cp = image->consumer;
	sc = cp->geom->softc;
	g_topology_lock();
	if (cp->provider->mediasize != image->backing_size ||
	    (cp->geom->flags & G_GEOM_WITHER) != 0) {
		g_topology_unlock();
		return (ENXIO);
	}
	sc->resize_size = size;
	g_topology_unlock();
	error = g_io_resize(cp, size);
	g_topology_lock();
	if (error == 0) {
		image->backing_size = size;
		if (cp->provider->mediasize != size ||
		    (cp->geom->flags & G_GEOM_WITHER) != 0)
			error = ENXIO;
	} else {
		sc->resize_size = 0;
	}
	g_topology_unlock();
	return (error);
}

int
g_vdisk_zero(const struct vdisk_image *image, uint64_t off, uint64_t len)
{
	void *zero;
	size_t count;
	int error;

	zero = g_malloc(65536, M_WAITOK | M_ZERO);
	error = 0;
	for (; len != 0; off += count, len -= count) {
		count = MIN(len, 65536);
		error = g_write_data(image->consumer, off, zero, count);
		if (error != 0)
			break;
	}
	g_free(zero);
	return (error);
}

int
g_vdisk_update(const struct vdisk_image *image, uint64_t off,
    const void *data, size_t len)
{
	uint8_t sector[VDISK_BACKING_SECTOR];
	uint64_t start;
	int error;

	start = rounddown2(off, sizeof(sector));
	KASSERT(len <= sizeof(sector) - (off - start),
	    ("VDISK metadata update crosses a sector"));
	error = g_vdisk_pread(image, start, sector, sizeof(sector));
	if (error != 0)
		return (error);
	memcpy(sector + off - start, data, len);
	return (g_write_data(image->consumer, start, sector, sizeof(sector)));
}

/*
 * Allocate an aligned extent at the end of the backing provider.
 * Do not assume that space newly exposed by a provider is already zeroed.
 */
int
g_vdisk_append(struct vdisk_image *image, uint64_t align, uint64_t len,
    uint64_t maxoff, uint64_t *off)
{
	int error;

	*off = roundup2(image->backing_size, align);
	if (*off > maxoff || !g_vdisk_range(*off, len, INT64_MAX))
		return (EFBIG);
	error = g_vdisk_grow(image, *off + len);
	if (error != 0)
		return (error);
	return (g_vdisk_zero(image, *off, len));
}

static int
g_vdisk_image_open(struct vdisk_image *image)
{
	uint8_t header[VDISK_BACKING_SECTOR];
	int error;

	image->sectorsize = VDISK_BACKING_SECTOR;
	/* A fixed VHD can begin with arbitrary guest data. */
	error = g_vdisk_open_vhd(image);
	if (error != ENOENT)
		return (error);
	error = g_vdisk_pread(image, 0, header, sizeof(header));
	if (error != 0)
		return (error);
	if (be32dec(header) == 0x514649fb)
		return (g_vdisk_open_qcow(image, header));
	if (memcmp(header, "vhdxfile", 8) == 0)
		return (g_vdisk_open_vhdx(image));
	if (memcmp(header, "KDMV", 4) == 0)
		return (g_vdisk_open_vmdk(image, header));
	return (EINVAL);
}

static int
g_vdisk_image_read(const struct vdisk_image *image, uint64_t off, void *dst,
    size_t len, size_t *completed)
{
	struct vdisk_extent extent = {0};
	int error;

	switch (image->format) {
	case VDISK_VHD:
		error = g_vdisk_map_vhd(image, off, &extent);
		break;
	case VDISK_QCOW:
	case VDISK_QCOW2:
		error = g_vdisk_map_qcow(image, off, &extent);
		break;
	case VDISK_VHDX:
		error = g_vdisk_map_vhdx(image, off, &extent);
		break;
	case VDISK_VMDK:
		error = g_vdisk_map_vmdk(image, off, &extent);
		break;
	case VDISK_VMDKS:
		return (g_vdisk_read_vmdks(image, off, dst, len, completed));
	default:
		return (EOPNOTSUPP);
	}
	if (error != 0)
		return (error);
	len = MIN(len, extent.length);
	if (extent.zero)
		memset(dst, 0, len);
	else
		error = g_vdisk_pread(image, extent.offset, dst, len);
	if (error == 0)
		*completed = len;
	return (error);
}

static int
g_vdisk_image_write(struct vdisk_image *image, uint64_t off, void *src,
    size_t len, size_t *completed)
{

	switch (image->format) {
	case VDISK_VHD:
		return (g_vdisk_write_vhd(image, off, src, len, completed));
	case VDISK_QCOW:
	case VDISK_QCOW2:
		return (g_vdisk_write_qcow(image, off, src, len, completed));
	case VDISK_VHDX:
		return (g_vdisk_write_vhdx(image, off, src, len, completed));
	case VDISK_VMDK:
		return (g_vdisk_write_vmdk(image, off, src, len, completed));
	default:
		return (EOPNOTSUPP);
	}
}

static void
g_vdisk_worker(void *arg, int pending __unused)
{
	struct g_vdisk_softc *sc;
	struct bio *bp;
	size_t count;
	int error;

	sc = arg;
	for (;;) {
		mtx_lock(&sc->lock);
		bp = bioq_takefirst(&sc->bios);
		mtx_unlock(&sc->lock);
		if (bp == NULL)
			return;
		error = 0;
		if (bp->bio_cmd == BIO_FLUSH)
			error = g_io_flush(sc->image.consumer);
		while (bp->bio_completed < bp->bio_length) {
			if (bp->bio_cmd == BIO_WRITE)
				error = g_vdisk_image_write(&sc->image,
				    bp->bio_offset + bp->bio_completed,
				    bp->bio_data + bp->bio_completed,
				    bp->bio_length - bp->bio_completed, &count);
			else
				error = g_vdisk_image_read(&sc->image,
				    bp->bio_offset + bp->bio_completed,
				    bp->bio_data + bp->bio_completed,
				    bp->bio_length - bp->bio_completed, &count);
			if (error != 0)
				break;
			bp->bio_completed += count;
		}
		if (error != 0 && sc->image.format == VDISK_VMDK &&
		    (bp->bio_cmd == BIO_WRITE || bp->bio_cmd == BIO_FLUSH))
			sc->image.u.vmdk.failed = true;
		g_io_deliver(bp, error);
	}
}

static int
g_vdisk_create_worker(struct g_vdisk_softc *sc, const char *name)
{
	int error;

	mtx_init(&sc->lock, "vdisk bio", NULL, MTX_DEF);
	bioq_init(&sc->bios);
	TASK_INIT(&sc->task, 0, g_vdisk_worker, sc);
	sc->queue = taskqueue_create("vdisk", M_WAITOK, taskqueue_thread_enqueue,
	    &sc->queue);
	if (sc->queue == NULL) {
		mtx_destroy(&sc->lock);
		return (ENOMEM);
	}
	error = taskqueue_start_threads(&sc->queue, 1, PI_DISK, "g_vdisk %s",
	    name);
	if (error != 0) {
		taskqueue_free(sc->queue);
		sc->queue = NULL;
		mtx_destroy(&sc->lock);
	}
	return (error);
}

static void
g_vdisk_free(struct g_vdisk_softc *sc)
{

	if (sc->queue != NULL) {
		taskqueue_free(sc->queue);
		mtx_destroy(&sc->lock);
	}
	g_free(sc);
}

static void
g_vdisk_providergone(struct g_provider *pp)
{

	g_vdisk_free(pp->geom->softc);
	pp->geom->softc = NULL;
}

static int
g_vdisk_access(struct g_provider *pp, int dr, int dw, int de)
{
	const struct g_vdisk_softc *sc;
	struct g_consumer *cp;

	sc = pp->geom->softc;
	if (sc->detaching && (dr > 0 || dw > 0 || de > 0))
		return (EBUSY);
	if (dw > 0 && !sc->writable)
		return (EROFS);
	cp = LIST_FIRST(&pp->geom->consumer);

	/* Exclude competing writes to the backing provider. */
	if (pp->acr == 0 && pp->acw == 0 && pp->ace == 0)
		de++;
	else if (pp->acr + dr == 0 && pp->acw + dw == 0 && pp->ace + de == 0)
		de--;
	/* Dynamic writes also read the backing metadata. */
	if (sc->queue != NULL)
		dr += dw;
	return (g_access(cp, dr, dw, de));
}

static void
g_vdisk_start(struct bio *bp)
{
	struct g_vdisk_softc *sc;
	struct bio *cbp;
	struct g_consumer *cp;
	struct g_provider *pp;

	pp = bp->bio_to;
	sc = pp->geom->softc;
	switch (bp->bio_cmd) {
	case BIO_WRITE:
		if (!sc->writable) {
			g_io_deliver(bp, EROFS);
			return;
		}
		/* FALLTHROUGH */
	case BIO_READ:
		if (bp->bio_offset < 0 || bp->bio_offset > pp->mediasize ||
		    bp->bio_length > pp->mediasize - bp->bio_offset) {
			g_io_deliver(bp, EIO);
			return;
		}
		break;
	case BIO_FLUSH:
		if (!sc->writable) {
			g_io_deliver(bp, EOPNOTSUPP);
			return;
		}
		break;
	case BIO_DELETE:
		g_io_deliver(bp, sc->writable ? EOPNOTSUPP : EROFS);
		return;
	case BIO_GETATTR:
		if (g_handleattr_int(bp, "GEOM::candelete", 0))
			return;
		/* FALLTHROUGH */
	default:
		g_io_deliver(bp, EOPNOTSUPP);
		return;
	}

	if (sc->queue != NULL) {
		mtx_lock(&sc->lock);
		bioq_insert_tail(&sc->bios, bp);
		taskqueue_enqueue(sc->queue, &sc->task);
		mtx_unlock(&sc->lock);
		return;
	}

	cp = LIST_FIRST(&pp->geom->consumer);
	cbp = g_clone_bio(bp);
	if (cbp == NULL) {
		g_io_deliver(bp, ENOMEM);
		return;
	}
	if (bp->bio_cmd == BIO_FLUSH)
		cbp->bio_offset = cp->provider->mediasize;
	cbp->bio_done = g_std_done;
	g_io_request(cbp, cp);
}

static void
g_vdisk_orphan(struct g_consumer *cp)
{
	struct g_vdisk_softc *sc;

	sc = cp->geom->softc;
	if (sc != NULL && sc->detaching) {
		cp->flags |= G_CF_ORPHAN;
		return;
	}
	g_wither_geom(cp->geom, ENXIO);
}

static void
g_vdisk_spoiled(struct g_consumer *cp)
{
	struct g_vdisk_softc *sc;

	sc = cp->geom->softc;
	if (sc != NULL && sc->detaching) {
		cp->flags |= G_CF_ORPHAN;
		return;
	}
	g_std_spoiled(cp);
}

static void
g_vdisk_resize(struct g_consumer *cp)
{
	struct g_vdisk_softc *sc;
	uint64_t size;

	sc = cp->geom->softc;
	if (sc != NULL && sc->writable && sc->queue != NULL) {
		size = cp->provider->mediasize;
		if (size == sc->resize_size) {
			sc->resize_size = 0;
			return;
		}
		/* The worker may have submitted its next growth already. */
		if (size == sc->image.backing_size)
			return;
	}
	g_vdisk_orphan(cp);
}

static int
g_vdisk_destroy(struct gctl_req *req __unused, struct g_class *mp __unused,
    struct g_geom *gp)
{
	struct g_consumer *cp;
	struct g_provider *pp;
	struct g_vdisk_softc *sc;
	int error;

	g_topology_assert();
	sc = gp->softc;
	pp = LIST_FIRST(&gp->provider);
	if ((gp->flags & G_GEOM_IN_ACCESS) != 0 ||
	    (sc != NULL && sc->detaching) ||
	    (pp != NULL && (pp->acr != 0 || pp->acw != 0 || pp->ace != 0)))
		return (EBUSY);
	if (sc != NULL && sc->image.format == VDISK_VMDK &&
	    sc->image.u.vmdk.started_write && !sc->image.u.vmdk.failed) {
		cp = sc->image.consumer;
		sc->detaching = true;
		error = g_access(cp, 1, 1, 1);
		if (error == 0) {
			if ((cp->flags & G_CF_ORPHAN) == 0) {
				g_topology_unlock();
				error = g_vdisk_finish_vmdk(&sc->image);
				g_topology_lock();
			}
			g_access(cp, -1, -1, -1);
		}
		sc->detaching = false;
		if ((cp->flags & G_CF_ORPHAN) != 0) {
			g_wither_geom(gp, ENXIO);
			return (ENXIO);
		}
		if (error != 0)
			return (error);
	}
	g_wither_geom(gp, ENXIO);
	return (0);
}

enum g_vdisk_access_mode {
	VDISK_ACCESS_READONLY,
	VDISK_ACCESS_WRITE,
	VDISK_ACCESS_AUTO,
};

static int
g_vdisk_attach(struct g_class *mp, struct g_provider *backing,
    enum g_vdisk_access_mode mode, u_int sectorsize, uint32_t testmode_version)
{
	struct g_consumer *cp;
	struct g_geom *gp;
	struct g_provider *pp;
	struct g_vdisk_softc *sc;
	off_t mediasize;
	bool canwrite;
	int dw, error;

	g_topology_assert();
	mediasize = backing->mediasize;
	if (backing->sectorsize != VDISK_BACKING_SECTOR ||
	    mediasize < 2 * VDISK_BACKING_SECTOR ||
	    mediasize % VDISK_BACKING_SECTOR != 0)
		return (EINVAL);
	LIST_FOREACH(gp, &mp->geom, geom) {
		cp = LIST_FIRST(&gp->consumer);
		if (cp != NULL && cp->provider == backing)
			return (EBUSY);
	}

	/* Publish the name only after the format is known. */
	gp = g_new_geomf(mp, "%s.vdisk", backing->name);
	sc = g_malloc(sizeof(*sc), M_WAITOK | M_ZERO);
	cp = g_new_consumer(gp);
	error = g_attach(cp, backing);
	if (error != 0)
		goto fail;
	error = g_access(cp, 1, 0, 1);
	if (error != 0)
		goto fail;
	g_topology_unlock();
	sc->image.consumer = cp;
	sc->image.backing_size = mediasize;
	error = g_vdisk_image_open(&sc->image);
	if (error == 0 && sectorsize != 0) {
		if (sc->image.format != VDISK_QCOW &&
		    sc->image.format != VDISK_QCOW2)
			error = EOPNOTSUPP;
		else if (sc->image.size % sectorsize != 0)
			error = EINVAL;
		else
			sc->image.sectorsize = sectorsize;
	}
	if (error == 0 && testmode_version != 0) {
		switch (sc->image.format) {
		case VDISK_VHDX:
			if (testmode_version < G_VDISK_VERSION_VHDX_ATTACH_TESTMODE)
				error = EOPNOTSUPP;
			break;
		case VDISK_VMDK:
			break;
		default:
			error = EOPNOTSUPP;
			break;
		}
		sc->image.testmode = error == 0;
	}
	if (error == 0 && sc->image.format != VDISK_VHDF)
		error = g_vdisk_create_worker(sc, backing->name);
	g_topology_lock();
	canwrite = sc->image.format == VDISK_VHDF ||
	    ((backing->flags & G_PF_CANRESIZE) != 0 &&
	    (sc->image.format == VDISK_VHD ||
	    ((sc->image.format == VDISK_QCOW ||
	    sc->image.format == VDISK_QCOW2) && sc->image.u.qcow.writable) ||
	    (sc->image.format == VDISK_VHDX && sc->image.u.vhdx.writable) ||
	    (sc->image.format == VDISK_VMDK && sc->image.u.vmdk.writable)));
	dw = 0;
	/* Check write access for test mode and legacy explicit requests. */
	if (error == 0 && mode == VDISK_ACCESS_WRITE && !canwrite)
		error = EOPNOTSUPP;
	if (error == 0 && mode == VDISK_ACCESS_WRITE) {
		error = g_access(cp, 0, 1, 0);
		if (error == 0)
			dw = 1;
	}
	if ((gp->flags & G_GEOM_WITHER) != 0 || backing->error != 0 ||
	    backing->mediasize != mediasize)
		error = ENXIO;
	g_access(cp, -1, -dw, -1);
	if (error != 0)
		goto fail;

	/*
	 * Change the geom's name before publication so class commands can
	 * address it by the exported provider name.
	 */
	strlcpy(gp->name + strlen(backing->name) + 1,
	    vdisk_suffix[sc->image.format], sizeof(vdisk_suffix[0]));
	if (g_provider_by_name(gp->name) != NULL) {
		error = EEXIST;
		goto fail;
	}
	sc->writable = mode != VDISK_ACCESS_READONLY && canwrite;
	gp->softc = sc;
	pp = g_new_providerf(gp, "%s", gp->name);
	pp->mediasize = sc->image.size;
	pp->sectorsize = sc->image.sectorsize;
	if (sc->image.format == VDISK_VHDF) {
		pp->stripesize = backing->stripesize;
		pp->stripeoffset = backing->stripeoffset;
	} else if (sc->image.format == VDISK_VHDX) {
		pp->stripesize = sc->image.u.vhdx.physical_sectorsize;
	}
	g_error_provider(pp, 0);
	return (0);
fail:
	g_vdisk_free(sc);
	g_wither_geom(gp, ENXIO);
	return (error);
}

static int
g_vdisk_check_blank(struct g_consumer *cp, uint64_t backing_size)
{
	uint8_t *buf, *zero;
	uint64_t offset;
	size_t count;
	int error = 0;

	zero = g_malloc(65536, M_WAITOK | M_ZERO);
	for (offset = 0; offset < backing_size; offset += count) {
		count = MIN(backing_size - offset, 65536);
		buf = g_read_data(cp, offset, count, &error);
		if (buf == NULL)
			break;
		if (memcmp(buf, zero, count) != 0)
			error = EEXIST;
		g_free(buf);
		if (error != 0)
			break;
	}
	g_free(zero);
	return (error);
}

static int
g_vdisk_create(struct g_class *mp, struct g_provider *backing, uint64_t size,
    enum vdisk_format format, uint64_t backing_size, uint32_t logical,
    uint32_t physical, unsigned int heads, unsigned int track,
    const intmax_t *timestamp, const struct uuid *uuid, bool testmode)
{
	struct g_consumer *cp;
	struct g_geom *gp;
	int error;

	g_topology_assert();
	gp = g_new_geomf(mp, "%s.vdisk-create", backing->name);
	cp = g_new_consumer(gp);
	error = g_attach(cp, backing);
	if (error == 0) {
		error = g_access(cp, 1, 1, 1);
		if (error == 0) {
			g_topology_unlock();
			error = g_vdisk_check_blank(cp, backing_size);
			if (error == 0) {
				if (format == VDISK_QCOW || format == VDISK_QCOW2)
					error = g_vdisk_create_qcow(cp, size,
					    format == VDISK_QCOW2);
				else if (format == VDISK_VHDX)
					error = g_vdisk_create_vhdx(cp, size,
					    logical, physical, testmode);
				else if (format == VDISK_VMDK)
					error = g_vdisk_create_vmdk(cp, size,
					    heads, track, testmode);
				else
					error = g_vdisk_create_vhd(cp, size,
					    format == VDISK_VHD, heads, track,
					    timestamp, uuid, testmode);
			}
			g_topology_lock();
			g_access(cp, -1, -1, -1);
		}
		g_detach(cp);
	}
	g_destroy_consumer(cp);
	g_destroy_geom(gp);
	return (error);
}

static void
g_vdisk_ctl(struct gctl_req *req, struct g_class *mp, const char *verb)
{
	struct g_geom *gp;
	struct g_provider *pp;
	struct uuid uuid, nil_uuid = { 0 };
	const int *nargs, *writable, *testmode;
	const char *format, *uuid_text;
	const intmax_t *size, *sectorsize, *physsectorsize, *timestamp;
	const intmax_t *heads, *track;
	intmax_t logical, physical;
	const uint32_t *version;
	uint32_t testmode_version;
	enum g_vdisk_access_mode mode;
	uint64_t backing_size;
	enum vdisk_format create_format;
	int error, len, logical_len, physical_len, timestamp_len;
	int heads_len, track_len;

	g_topology_assert();
	version = gctl_get_paraml(req, "version", sizeof(*version));
	if (version == NULL || *version > G_VDISK_VERSION) {
		gctl_error(req, "Userland and kernel VDISK versions differ.");
		return;
	}
	nargs = gctl_get_paraml(req, "nargs", sizeof(*nargs));
	if (nargs == NULL || *nargs != 1) {
		gctl_error(req, "Specify one provider.");
		return;
	}
	if (strcmp(verb, "attach") == 0) {
		mode = VDISK_ACCESS_READONLY;
		if (*version >= G_VDISK_VERSION_AUTO)
			mode = VDISK_ACCESS_AUTO;
		else if (*version == G_VDISK_VERSION_WRITEOPT) {
			writable = gctl_get_paraml(req, "writable",
			    sizeof(*writable));
			if (writable == NULL)
				return;
			if (*writable != 0)
				mode = VDISK_ACCESS_WRITE;
		}
		sectorsize = gctl_get_param(req, "sectorsize", &len);
		if (sectorsize != NULL && (*version < G_VDISK_VERSION_SECTORSIZE ||
		    len != sizeof(*sectorsize) ||
		    (*sectorsize != 512 && *sectorsize != 4096))) {
			gctl_error(req, "Specify a logical sector size of 512 or 4096.");
			return;
		}
		testmode = gctl_get_param(req, "testmode", &len);
		if (testmode != NULL && (len != sizeof(*testmode) ||
		    (*testmode != 0 && (*testmode != 1 ||
		    *version < G_VDISK_VERSION_VMDK_ATTACH_TESTMODE)))) {
			gctl_error(req, "Invalid attach test mode.");
			return;
		}
		if (testmode != NULL && *testmode != 0)
			mode = VDISK_ACCESS_WRITE;
		pp = gctl_get_provider(req, "arg0");
		if (pp == NULL)
			return;
		error = g_vdisk_attach(mp, pp, mode,
		    sectorsize != NULL ? *sectorsize : 0,
		    testmode != NULL && *testmode != 0 ? *version : 0);
		if (error != 0)
			gctl_error(req, "Cannot attach virtual disk image (error %d).",
			    error);
	} else if (strcmp(verb, "create") == 0) {
		format = gctl_get_asciiparam(req, "format");
		size = gctl_get_paraml(req, "size", sizeof(*size));
		if (format == NULL || size == NULL)
			return;
		if (!g_vdisk_create_format(format, &create_format)) {
			gctl_error(req, "Unsupported create format: %s.", format);
			return;
		}
		if (*size <= 0 || *size > (intmax_t)G_VDISK_CREATE_MAX_SIZE ||
		    *size % VDISK_BACKING_SECTOR != 0) {
			gctl_error(req, "Invalid virtual disk capacity.");
			return;
		}
		sectorsize = gctl_get_param(req, "sectorsize", &logical_len);
		physsectorsize = gctl_get_param(req, "physsectorsize", &physical_len);
		if ((sectorsize != NULL || physsectorsize != NULL) &&
		    (*version < G_VDISK_VERSION_VHDX_SECTORS ||
		    create_format != VDISK_VHDX)) {
			gctl_error(req, "Sector size options require VHDX creation.");
			return;
		}
		if ((sectorsize != NULL && logical_len != sizeof(*sectorsize)) ||
		    (physsectorsize != NULL && physical_len != sizeof(*physsectorsize))) {
			gctl_error(req, "Invalid VHDX sector size parameters.");
			return;
		}
		logical = sectorsize != NULL ? *sectorsize : VDISK_BACKING_SECTOR;
		physical = physsectorsize != NULL ? *physsectorsize : logical;
		if (!g_vdisk_vhdx_sectors(logical, physical)) {
			gctl_error(req, "Use 512 or 4096 bytes for VHDX sector sizes "
			    "with physical at least logical.");
			return;
		}
		if (*size % logical != 0) {
			gctl_error(req, "Virtual disk capacity must be a multiple "
			    "of the logical sector size.");
			return;
		}
		heads = gctl_get_param(req, "heads", &heads_len);
		track = gctl_get_param(req, "track", &track_len);
		if ((heads != NULL || track != NULL) &&
		    (*version < G_VDISK_VERSION_CHS ||
		    !g_vdisk_create_has_chs(create_format))) {
			gctl_error(req, "CHS options require VHD or VMDK creation.");
			return;
		}
		if ((heads != NULL && (heads_len != sizeof(*heads) ||
		    *heads < 1 || *heads > 255)) ||
		    (track != NULL && (track_len != sizeof(*track) ||
		    *track < 1 || *track > 63))) {
			gctl_error(req, "Use 1 to 255 heads and 1 to 63 sectors.");
			return;
		}
		testmode = gctl_get_param(req, "testmode", &len);
		if (testmode != NULL) {
			if (len != sizeof(*testmode) ||
			    (*testmode != 0 && *testmode != 1)) {
				gctl_error(req, "Invalid test mode parameter.");
				return;
			}
			testmode_version = g_vdisk_create_testmode_version(create_format);
			if (*testmode != 0 && testmode_version == 0) {
				gctl_error(req, "Test mode requires VHD, VHDX, "
				    "or VMDK creation.");
				return;
			}
			if (*testmode != 0 && *version < testmode_version) {
				gctl_error(req, "Control version does not support "
				    "test mode for this format.");
				return;
			}
		}
		timestamp = gctl_get_param(req, "timestamp", &timestamp_len);
		uuid_text = gctl_get_param(req, "uuid", &len);
		if ((timestamp != NULL || uuid_text != NULL) &&
		    (*version < G_VDISK_VERSION_VHD_METADATA ||
		    (create_format != VDISK_VHD && create_format != VDISK_VHDF))) {
			gctl_error(req, "Timestamp and UUID require VHD creation.");
			return;
		}
		if (timestamp != NULL && (timestamp_len != sizeof(*timestamp) ||
		    *timestamp < VHD_EPOCH || *timestamp - VHD_EPOCH > UINT32_MAX)) {
			gctl_error(req, "Timestamp is outside the VHD range.");
			return;
		}
		if (uuid_text != NULL && (len != 37 ||
		    strnlen(uuid_text, len) != 36 ||
		    parse_uuid(uuid_text, &uuid) != 0 ||
		    memcmp(&uuid, &nil_uuid, sizeof(uuid)) == 0)) {
			gctl_error(req, "Specify a non-zero UUID.");
			return;
		}
		pp = gctl_get_provider(req, "arg0");
		if (pp == NULL)
			return;
		/*
		 * Creation runs on the event thread. Only direct file backings
		 * can complete these writes without a nested BIO_RESIZE.
		 */
		if ((pp->flags & G_PF_CANRESIZE) == 0 ||
#ifdef _KERNEL
		    strcmp(pp->geom->class->name, "MD") != 0) {
#else
		    strcmp(pp->geom->class->name, "DISK") != 0) {
#endif
			gctl_error(req, "Creation requires a direct file backing.");
			return;
		}
		backing_size = g_vdisk_create_size(*size, create_format, logical);
		if (pp->sectorsize != VDISK_BACKING_SECTOR ||
		    pp->mediasize != (off_t)backing_size) {
			gctl_error(req, "Backing provider needs 512-byte sectors and "
			    "%ju bytes.", (uintmax_t)backing_size);
			return;
		}
		error = g_vdisk_create(mp, pp, *size, create_format, backing_size,
		    logical, physical, heads != NULL ? *heads : 0,
		    track != NULL ? *track : 0, timestamp,
		    uuid_text != NULL ? &uuid : NULL,
		    testmode != NULL && *testmode != 0);
		if (error == EEXIST)
			gctl_error(req, "Backing provider is not zero-filled.");
		else if (error != 0)
			gctl_error(req, "Cannot create virtual disk (error %d).", error);
	} else if (strcmp(verb, "detach") == 0) {
		gp = gctl_get_geom(req, mp, "arg0");
		if (gp == NULL)
			return;
		error = g_vdisk_destroy(req, mp, gp);
		if (error == EBUSY)
			gctl_error(req, "Cannot detach an open VDISK provider.");
		else if (error != 0)
			gctl_error(req, "Cannot detach virtual disk image (error %d).",
			    error);
	} else {
		gctl_error(req, "Unknown verb.");
	}
}

static struct g_class g_vdisk_class = {
	.name = G_VDISK_CLASS_NAME,
	.version = G_VERSION,
	.ctlreq = g_vdisk_ctl,
	.destroy_geom = g_vdisk_destroy,
	.start = g_vdisk_start,
	.access = g_vdisk_access,
	.orphan = g_vdisk_orphan,
	.spoiled = g_vdisk_spoiled,
	.resize = g_vdisk_resize,
	.providergone = g_vdisk_providergone,
};

DECLARE_GEOM_CLASS(g_vdisk_class, g_vdisk);
MODULE_VERSION(geom_vdisk, 0);
MODULE_DEPEND(g_vdisk, zlib, 1, 1, 1);
