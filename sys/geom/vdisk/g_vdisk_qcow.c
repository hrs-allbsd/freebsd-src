/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/param.h>
#include <sys/endian.h>
#include <sys/systm.h>

#include "g_vdisk_image.h"

#define	QCOW_COPIED		(1ULL << 63)
#define	QCOW1_COMPRESSED	(1ULL << 63)
#define	QCOW2_COMPRESSED	(1ULL << 62)
#define	QCOW2_OFFSET_MASK	0x00fffffffffffe00ULL
#define	QCOW2_ZERO		1

int
g_vdisk_open_qcow(struct vdisk_image *image, const uint8_t *hdr)
{
	uint64_t entries;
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
	if (image->u.qcow.l1 < VDISK_BACKING_SECTOR ||
	    image->u.qcow.l1 % 8 != 0 ||
	    !g_vdisk_range(image->u.qcow.l1, entries * 8, image->backing_size))
		return (EINVAL);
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
