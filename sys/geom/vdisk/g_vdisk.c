/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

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

#include <geom/geom.h>
#include <geom/geom_ctl.h>

#include "g_vdisk.h"

#include "g_vdisk_image.h"

struct g_vdisk_softc {
	struct vdisk_image	image;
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
		while (bp->bio_completed < bp->bio_length) {
			error = g_vdisk_image_read(&sc->image,
			    bp->bio_offset + bp->bio_completed,
			    bp->bio_data + bp->bio_completed,
			    bp->bio_length - bp->bio_completed, &count);
			if (error != 0)
				break;
			bp->bio_completed += count;
		}
		g_io_deliver(bp, error);
	}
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
	struct g_consumer *cp;

	if (dw > 0)
		return (EROFS);
	cp = LIST_FIRST(&pp->geom->consumer);

	/* Exclude writes to the backing provider while the image is open. */
	if (pp->acr == 0 && pp->ace == 0)
		de++;
	else if (pp->acr + dr == 0 && pp->ace + de == 0)
		de--;
	return (g_access(cp, dr, 0, de));
}

static void
g_vdisk_start(struct bio *bp)
{
	struct g_vdisk_softc *sc;
	struct bio *cbp;
	struct g_provider *pp;

	pp = bp->bio_to;
	switch (bp->bio_cmd) {
	case BIO_READ:
		if (bp->bio_offset < 0 || bp->bio_offset > pp->mediasize ||
		    bp->bio_length > pp->mediasize - bp->bio_offset) {
			g_io_deliver(bp, EIO);
			return;
		}
		sc = pp->geom->softc;
		if (sc->queue != NULL) {
			mtx_lock(&sc->lock);
			bioq_insert_tail(&sc->bios, bp);
			mtx_unlock(&sc->lock);
			taskqueue_enqueue(sc->queue, &sc->task);
			return;
		}
		cbp = g_clone_bio(bp);
		if (cbp == NULL) {
			g_io_deliver(bp, ENOMEM);
			return;
		}
		cbp->bio_done = g_std_done;
		g_io_request(cbp, LIST_FIRST(&pp->geom->consumer));
		return;
	case BIO_WRITE:
	case BIO_DELETE:
		g_io_deliver(bp, EROFS);
		return;
	case BIO_GETATTR:
		if (g_handleattr_int(bp, "GEOM::candelete", 0))
			return;
		break;
	}
	g_io_deliver(bp, EOPNOTSUPP);
}

static void
g_vdisk_orphan(struct g_consumer *cp)
{

	g_wither_geom(cp->geom, ENXIO);
}

static int
g_vdisk_destroy(struct gctl_req *req __unused, struct g_class *mp __unused,
    struct g_geom *gp)
{
	struct g_provider *pp;

	g_topology_assert();
	pp = LIST_FIRST(&gp->provider);
	if (pp != NULL && (pp->acr != 0 || pp->acw != 0 || pp->ace != 0))
		return (EBUSY);
	g_wither_geom(gp, ENXIO);
	return (0);
}

static int
g_vdisk_attach(struct g_class *mp, struct g_provider *backing)
{
	struct g_consumer *cp;
	struct g_geom *gp;
	struct g_provider *pp;
	struct g_vdisk_softc *sc;
	off_t mediasize;
	int error;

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
	if (error == 0 && sc->image.format != VDISK_VHDF) {
		mtx_init(&sc->lock, "vdisk bio", NULL, MTX_DEF);
		bioq_init(&sc->bios);
		TASK_INIT(&sc->task, 0, g_vdisk_worker, sc);
		sc->queue = taskqueue_create("vdisk", M_WAITOK,
		    taskqueue_thread_enqueue, &sc->queue);
		error = taskqueue_start_threads(&sc->queue, 1, PI_DISK,
		    "g_vdisk %s", backing->name);
	}
	g_topology_lock();
	if ((gp->flags & G_GEOM_WITHER) != 0 || backing->error != 0 ||
	    backing->mediasize != mediasize)
		error = ENXIO;
	g_access(cp, -1, 0, -1);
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
	gp->softc = sc;
	pp = g_new_providerf(gp, "%s", gp->name);
	pp->mediasize = sc->image.size;
	pp->sectorsize = sc->image.sectorsize;
	if (sc->image.format == VDISK_VHDF) {
		pp->stripesize = backing->stripesize;
		pp->stripeoffset = backing->stripeoffset;
	}
	g_error_provider(pp, 0);
	return (0);
fail:
	g_vdisk_free(sc);
	g_wither_geom(gp, ENXIO);
	return (error);
}

static void
g_vdisk_ctl(struct gctl_req *req, struct g_class *mp, const char *verb)
{
	struct g_geom *gp;
	struct g_provider *pp;
	const int *nargs;
	const uint32_t *version;
	int error;

	g_topology_assert();
	version = gctl_get_paraml(req, "version", sizeof(*version));
	if (version == NULL || *version != G_VDISK_VERSION) {
		gctl_error(req, "Userland and kernel VDISK versions differ.");
		return;
	}
	nargs = gctl_get_paraml(req, "nargs", sizeof(*nargs));
	if (nargs == NULL || *nargs != 1) {
		gctl_error(req, "Specify one provider.");
		return;
	}
	if (strcmp(verb, "attach") == 0) {
		pp = gctl_get_provider(req, "arg0");
		if (pp == NULL)
			return;
		error = g_vdisk_attach(mp, pp);
		if (error != 0)
			gctl_error(req, "Cannot attach virtual disk image (error %d).",
			    error);
	} else if (strcmp(verb, "detach") == 0) {
		gp = gctl_get_geom(req, mp, "arg0");
		if (gp == NULL)
			return;
		error = g_vdisk_destroy(req, mp, gp);
		if (error != 0)
			gctl_error(req, "Cannot detach an open VDISK provider.");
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
	.spoiled = g_std_spoiled,
	.resize = g_vdisk_orphan,
	.providergone = g_vdisk_providergone,
};

DECLARE_GEOM_CLASS(g_vdisk_class, g_vdisk);
MODULE_VERSION(geom_vdisk, 0);
MODULE_DEPEND(g_vdisk, zlib, 1, 1, 1);
