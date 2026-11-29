/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifdef _KERNEL
#include <sys/param.h>
#include <sys/endian.h>
#include <sys/malloc.h>
#include <sys/systm.h>
#else
#include <ugeom_compat.h>
#endif

#include <geom/geom.h>

#include "g_vdisk_image.h"
#include "g_vdisk_create.h"

#define	QCOW_COPIED		(1ULL << 63)
#define	QCOW1_COMPRESSED	(1ULL << 63)
#define	QCOW2_COMPRESSED	(1ULL << 62)
#define	QCOW2_OFFSET_MASK	0x00fffffffffffe00ULL
#define	QCOW2_ZERO		1

int
g_vdisk_create_qcow(struct g_consumer *cp, uint64_t size, bool v2)
{
	struct qcow_layout layout;
	uint8_t *buf;
	int error;

	layout = qcow_create_layout(size, v2);
	buf = g_malloc(layout.cluster, M_WAITOK | M_ZERO);
	if (v2) {
		be64enc(buf, layout.ref_block);
		error = g_write_data(cp, layout.ref_table, buf, layout.cluster);
		if (error != 0)
			goto out;
		memset(buf, 0, layout.cluster);
		for (uint64_t i = 0; i < layout.size / layout.cluster; i++)
			be16enc(buf + i * 2, 1);
		error = g_write_data(cp, layout.ref_block, buf, layout.cluster);
		if (error != 0)
			goto out;
		error = g_io_flush(cp);
		if (error != 0)
			goto out;
		memset(buf, 0, layout.cluster);
	}
	qcow_encode_header(buf, v2 ? QCOW_VERSION_2 : QCOW_VERSION_1,
	    layout.cluster_bits, size, layout.l1_entries, layout.cluster,
	    layout.ref_table, layout.ref_clusters);
	error = g_write_data(cp, 0, buf, layout.cluster);
	if (error == 0)
		error = g_io_flush(cp);
out:
	g_free(buf);
	return (error);
}

int
g_vdisk_open_qcow(struct vdisk_image *image, const uint8_t *hdr)
{
	uint64_t entries, ref_bytes;
	uint32_t version, cluster_bits, l2_bits;

	version = be32dec(hdr + 4);
	if (be64dec(hdr + 8) != 0 || be32dec(hdr + 16) != 0)
		return (EOPNOTSUPP);
	image->size = be64dec(hdr + 24);
	if (image->size == 0 || image->size > INT64_MAX ||
	    image->size % VDISK_BACKING_SECTOR != 0)
		return (EINVAL);
	switch (version) {
	case 1:
		if (be32dec(hdr + 36) != 0)
			return (EOPNOTSUPP);
		image->format = VDISK_QCOW;
		cluster_bits = hdr[32];
		l2_bits = hdr[33];
		break;
	case 2:
	case 3:
		if (be32dec(hdr + 32) != 0 ||
		    (version == 3 && (be64dec(hdr + 72) != 0 ||
		    be32dec(hdr + 100) < 104)))
			return (EOPNOTSUPP);
		image->format = VDISK_QCOW2;
		cluster_bits = be32dec(hdr + 20);
		if (cluster_bits < 9)
			return (EINVAL);
		l2_bits = cluster_bits - 3;
		break;
	default:
		return (EOPNOTSUPP);
	}
	if (cluster_bits < 9 || cluster_bits > 21 ||
	    l2_bits == 0 || l2_bits > 18)
		return (EINVAL);
	image->u.qcow.cluster_size = 1U << cluster_bits;
	image->u.qcow.l2_entries = 1U << l2_bits;
	image->u.qcow.l1 = be64dec(hdr + 40);
	entries = howmany(image->size, 1ULL << (cluster_bits + l2_bits));
	if (version != 1 && be32dec(hdr + 36) < entries)
		return (EINVAL);
	if (image->u.qcow.l1 < (version == 1 ? 48 : VDISK_BACKING_SECTOR) ||
	    image->u.qcow.l1 % 8 != 0 ||
	    !g_vdisk_range(image->u.qcow.l1, entries * 8, image->backing_size))
		return (EINVAL);

	if (version == 1) {
		image->u.qcow.writable = true;
		return (0);
	}
	image->u.qcow.ref_table = be64dec(hdr + 48);
	ref_bytes = (uint64_t)be32dec(hdr + 56) * image->u.qcow.cluster_size;
	image->u.qcow.ref_entries = ref_bytes / 8;
	image->u.qcow.writable = ref_bytes != 0 && be32dec(hdr + 60) == 0 &&
	    image->u.qcow.ref_table >= image->u.qcow.cluster_size &&
	    image->u.qcow.ref_table % image->u.qcow.cluster_size == 0 &&
	    image->u.qcow.l1 % image->u.qcow.cluster_size == 0 &&
	    g_vdisk_range(image->u.qcow.ref_table, ref_bytes,
	    image->backing_size) && (version == 2 ||
	    (be64dec(hdr + 80) == 0 && be64dec(hdr + 88) == 0 &&
	    be32dec(hdr + 96) == 4));
	return (0);
}

int
g_vdisk_map_qcow(const struct vdisk_image *image, uint64_t off,
    struct vdisk_extent *extent)
{
	uint8_t buf[8];
	uint64_t cluster, entry;
	uint32_t within, count;
	bool v2;
	int error;

	v2 = image->format == VDISK_QCOW2;
	count = image->u.qcow.l2_entries;
	cluster = off / image->u.qcow.cluster_size;
	within = off % image->u.qcow.cluster_size;
	extent->length = image->u.qcow.cluster_size - within;
	error = g_vdisk_pread(image, image->u.qcow.l1 + cluster / count * 8,
	    buf, sizeof(buf));
	if (error != 0)
		return (error);
	entry = be64dec(buf);
	if (v2 && (entry & ~(QCOW_COPIED | QCOW2_OFFSET_MASK)) != 0)
		return (EINVAL);
	if (v2)
		entry &= QCOW2_OFFSET_MASK;
	if (entry == 0) {
		extent->zero = true;
		return (0);
	}
	if (entry % 8 != 0 || !g_vdisk_range(entry, (uint64_t)count * 8,
	    image->backing_size))
		return (EINVAL);

	error = g_vdisk_pread(image, entry + cluster % count * 8, buf,
	    sizeof(buf));
	if (error != 0)
		return (error);
	entry = be64dec(buf);
	if ((entry & (v2 ? QCOW2_COMPRESSED : QCOW1_COMPRESSED)) != 0)
		return (EOPNOTSUPP);
	if (v2) {
		if ((entry & ~(QCOW_COPIED | QCOW2_OFFSET_MASK | QCOW2_ZERO)) != 0)
			return (EINVAL);
		if ((entry & QCOW2_ZERO) != 0) {
			extent->zero = true;
			return (0);
		}
		entry &= QCOW2_OFFSET_MASK;
	}
	if (entry == 0) {
		extent->zero = true;
		return (0);
	}
	if (entry % VDISK_BACKING_SECTOR != 0 ||
	    !g_vdisk_range(entry, image->u.qcow.cluster_size, image->backing_size))
		return (EINVAL);
	extent->offset = entry + within;
	return (0);
}

static int
qcow_read_entry(const struct vdisk_image *image, uint64_t off, uint64_t *entry)
{
	uint8_t buf[8];
	int error;

	error = g_vdisk_pread(image, off, buf, sizeof(buf));
	if (error == 0)
		*entry = be64dec(buf);
	return (error);
}

static int
qcow_write_entry(const struct vdisk_image *image, uint64_t off, uint64_t entry)
{
	uint8_t buf[8];

	be64enc(buf, entry);
	return (g_vdisk_update(image, off, buf, sizeof(buf)));
}

/* Locate the 16-bit refcount for a cluster in a writable QCOW2 image. */
static int
qcow_ref_offset(const struct vdisk_image *image, uint64_t off,
    uint64_t *table, uint64_t *block, uint64_t *index)
{
	uint64_t cluster, entries, slot;
	int error;

	entries = image->u.qcow.cluster_size / 2;
	cluster = off / image->u.qcow.cluster_size;
	slot = cluster / entries;
	if (slot >= image->u.qcow.ref_entries)
		return (ENOSPC);
	*table = image->u.qcow.ref_table + slot * 8;
	*index = cluster % entries * 2;
	error = qcow_read_entry(image, *table, block);
	if (error != 0)
		return (error);
	if (*block != 0 && (*block < image->u.qcow.cluster_size ||
	    *block % image->u.qcow.cluster_size != 0 ||
	    !g_vdisk_range(*block, image->u.qcow.cluster_size,
	    image->backing_size)))
		return (EINVAL);
	return (0);
}

static int
qcow_ref_exclusive(const struct vdisk_image *image, uint64_t off)
{
	uint8_t buf[2];
	uint64_t table, block, index;
	int error;

	error = qcow_ref_offset(image, off, &table, &block, &index);
	if (error != 0)
		return (error);
	if (block == 0)
		return (EINVAL);
	error = g_vdisk_pread(image, block + index, buf, sizeof(buf));
	if (error != 0)
		return (error);
	return (be16dec(buf) == 1 ? 0 : EOPNOTSUPP);
}

static int
qcow_alloc(struct vdisk_image *image, uint64_t len, uint64_t *off)
{
	uint8_t count[2] = {0, 1};
	uint64_t next, table, block, index, cluster;
	int error;

	cluster = image->u.qcow.cluster_size;
	if (image->format == VDISK_QCOW)
		return (g_vdisk_append(image, cluster, len, INT64_MAX, off));

	next = roundup2(image->backing_size, cluster);
	error = qcow_ref_offset(image, next, &table, &block, &index);
	if (error != 0)
		return (error);
	if (block == 0) {
		/* The new refcount block accounts for its own cluster. */
		error = g_vdisk_append(image, cluster, cluster, QCOW2_OFFSET_MASK,
		    &block);
		if (error != 0)
			return (error);
		error = g_vdisk_update(image, block + index, count, sizeof(count));
		if (error != 0)
			return (error);
		error = g_io_flush(image->consumer);
		if (error != 0)
			return (error);
		error = qcow_write_entry(image, table, block);
		if (error != 0)
			return (error);
		next = image->backing_size;
		error = qcow_ref_offset(image, next, &table, &block, &index);
		if (error != 0)
			return (error);
		if (block == 0)
			return (ENOSPC);
	}
	error = g_vdisk_append(image, cluster, cluster, QCOW2_OFFSET_MASK, off);
	if (error != 0)
		return (error);
	return (g_vdisk_update(image, block + index, count, sizeof(count)));
}

static bool
qcow_is_zero(const uint8_t *src, size_t len)
{

	for (size_t i = 0; i < len; i++) {
		if (src[i] != 0)
			return (false);
	}
	return (true);
}

int
g_vdisk_write_qcow(struct vdisk_image *image, uint64_t off, void *src,
    size_t len, size_t *completed)
{
	uint64_t l1, l2, entry, base, cluster, index, within, mask;
	bool v2, publish;
	int error;

	v2 = image->format == VDISK_QCOW2;
	cluster = image->u.qcow.cluster_size;
	within = off % cluster;
	index = off / cluster;
	len = MIN(len, MIN(cluster - within, 65536));
	l1 = image->u.qcow.l1 + index / image->u.qcow.l2_entries * 8;
	error = qcow_read_entry(image, l1, &entry);
	if (error != 0)
		return (error);
	mask = v2 ? QCOW2_OFFSET_MASK : UINT64_MAX;
	if (v2 && (entry & ~(mask | QCOW_COPIED)) != 0)
		return (EINVAL);
	l2 = entry & mask;
	if (l2 == 0) {
		if (qcow_is_zero(src, len))
			goto done;
		error = qcow_alloc(image, roundup2(
		    (uint64_t)image->u.qcow.l2_entries * 8,
		    VDISK_BACKING_SECTOR), &l2);
		if (error != 0)
			return (error);
		error = g_io_flush(image->consumer);
		if (error != 0)
			return (error);
		error = qcow_write_entry(image, l1, l2 | (v2 ? QCOW_COPIED : 0));
		if (error != 0)
			return (error);
	} else {
		if (l2 % (v2 ? cluster : 8) != 0 ||
		    !g_vdisk_range(l2, (uint64_t)image->u.qcow.l2_entries * 8,
		    image->backing_size))
			return (EINVAL);
		if (v2) {
			error = qcow_ref_exclusive(image, l2);
			if (error != 0)
				return (error);
		}
	}
	l2 += index % image->u.qcow.l2_entries * 8;
	error = qcow_read_entry(image, l2, &entry);
	if (error != 0)
		return (error);
	if ((entry & (v2 ? QCOW2_COMPRESSED : QCOW1_COMPRESSED)) != 0)
		return (EOPNOTSUPP);
	if (v2 && (entry & ~(mask | QCOW_COPIED | QCOW2_ZERO)) != 0)
		return (EINVAL);
	base = entry & mask;
	publish = base == 0 || (v2 && (entry & QCOW2_ZERO) != 0);
	if (base == 0) {
		if (qcow_is_zero(src, len))
			goto done;
		error = qcow_alloc(image, cluster, &base);
		if (error != 0)
			return (error);
	} else {
		if (base % (v2 ? cluster : VDISK_BACKING_SECTOR) != 0 ||
		    !g_vdisk_range(base, cluster, image->backing_size))
			return (EINVAL);
		if (v2) {
			error = qcow_ref_exclusive(image, base);
			if (error != 0)
				return (error);
			if (publish) {
				error = g_vdisk_zero(image, base, cluster);
				if (error != 0)
					return (error);
			}
		}
	}
	error = g_write_data(image->consumer, base + within, src, len);
	if (error != 0)
		return (error);
	if (publish) {
		error = g_io_flush(image->consumer);
		if (error != 0)
			return (error);
		error = qcow_write_entry(image, l2, base | (v2 ? QCOW_COPIED : 0));
		if (error != 0)
			return (error);
	}
done:
	*completed = len;
	return (0);
}
