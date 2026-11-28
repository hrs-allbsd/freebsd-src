/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/param.h>
#include <sys/endian.h>
#include <sys/malloc.h>
#include <sys/systm.h>

#include <contrib/zlib/zlib.h>
#include <dev/zlib/zcalloc.h>
#include <geom/geom.h>

#include "g_vdisk_image.h"

#define	VMDK_SECTOR	VDISK_BACKING_SECTOR
#define	VMDK_STREAM_FLAGS	0x30000
#define	VMDK_STREAM_GRAIN	65536U
#define	VMDK_GRAIN_MARKER	12

static int
vmdk_descriptor(const struct vdisk_image *image, const uint8_t *hdr,
    bool stream)
{
	char *buf, *line, *next;
	uint64_t offset, sectors;
	size_t length;
	bool independent, monolithic;
	int error;

	offset = le64dec(hdr + 28);
	sectors = le64dec(hdr + 36);
	if (offset == 0 || offset >= image->backing_size / VMDK_SECTOR ||
	    sectors == 0 || sectors > 128)
		return (EOPNOTSUPP);
	length = sectors * VMDK_SECTOR;
	buf = g_malloc(length + 1, M_WAITOK);
	error = g_vdisk_pread(image, offset * VMDK_SECTOR, buf, length);
	if (error != 0)
		goto out;
	buf[length] = '\0';
	independent = monolithic = false;
	next = buf;
	while ((line = strsep(&next, "\r\n")) != NULL) {
		if (strcmp(line, "parentCID=ffffffff") == 0)
			independent = true;
		if (strcmp(line, stream ? "createType=\"streamOptimized\"" :
		    "createType=\"monolithicSparse\"") == 0)
			monolithic = true;
	}
	if (!independent || !monolithic)
		error = EOPNOTSUPP;
out:
	g_free(buf);
	return (error);
}

int
g_vdisk_open_vmdk(struct vdisk_image *image, const uint8_t *hdr)
{
	uint8_t footer[VMDK_SECTOR];
	uint64_t sectors, grain, gd, entries, overhead;
	uint32_t flags, version;
	bool stream;
	int error;

	flags = le32dec(hdr + 8);
	version = le32dec(hdr + 4);
	stream = (flags & VMDK_STREAM_FLAGS) == VMDK_STREAM_FLAGS;
	if ((!stream && (version != 1 || (flags & ~3U) != 0 ||
	    le16dec(hdr + 77) != 0)) ||
	    (stream && (version != 3 ||
	    (flags & ~(VMDK_STREAM_FLAGS | 1U)) != 0 ||
	    le16dec(hdr + 77) != 1)))
		return (EOPNOTSUPP);
	sectors = le64dec(hdr + 12);
	grain = le64dec(hdr + 20);
	overhead = le64dec(hdr + 64);
	image->u.vmdk.gt_entries = le32dec(hdr + 44);
	if (sectors == 0 || sectors > INT64_MAX / VMDK_SECTOR ||
	    grain == 0 || grain > UINT32_MAX / VMDK_SECTOR ||
	    !powerof2(grain) || image->u.vmdk.gt_entries == 0 ||
	    overhead == 0 || overhead > image->backing_size / VMDK_SECTOR)
		return (EINVAL);

	error = vmdk_descriptor(image, hdr, stream);
	if (error != 0)
		return (error);
	image->u.vmdk.data_end = image->backing_size;
	gd = le64dec(hdr + 56);
	if (stream) {
		if (grain != VMDK_STREAM_GRAIN / VMDK_SECTOR ||
		    gd != UINT64_MAX || image->backing_size < 4 * VMDK_SECTOR)
			return (EOPNOTSUPP);
		error = g_vdisk_pread(image, image->backing_size - 2 * VMDK_SECTOR,
		    footer, sizeof(footer));
		if (error != 0)
			return (error);
		if (memcmp(hdr, footer, 56) != 0 ||
		    memcmp(hdr + 64, footer + 64, 15) != 0)
			return (EINVAL);
		gd = le64dec(footer + 56);
		image->u.vmdk.data_end -= 3 * VMDK_SECTOR;
	}
	entries = howmany(howmany(sectors, grain), image->u.vmdk.gt_entries);
	if (gd == 0 || gd >= image->backing_size / VMDK_SECTOR ||
	    !g_vdisk_range(gd * VMDK_SECTOR, entries * 4,
	    image->u.vmdk.data_end))
		return (EINVAL);
	image->u.vmdk.gd = gd * VMDK_SECTOR;
	image->u.vmdk.data_start = overhead * VMDK_SECTOR;
	image->u.vmdk.grain_size = grain * VMDK_SECTOR;
	image->size = sectors * VMDK_SECTOR;
	image->format = stream ? VDISK_VMDKS : VDISK_VMDK;
	return (0);
}

static int
vmdk_grain(const struct vdisk_image *image, uint64_t grain, uint64_t *base)
{
	uint8_t buf[4];
	uint64_t table;
	uint32_t entries;
	int error;

	entries = image->u.vmdk.gt_entries;
	error = g_vdisk_pread(image, image->u.vmdk.gd + grain / entries * 4,
	    buf, sizeof(buf));
	if (error != 0)
		return (error);
	table = (uint64_t)le32dec(buf) * VMDK_SECTOR;
	if (table == 0) {
		*base = 0;
		return (0);
	}
	if (!g_vdisk_range(table, (uint64_t)entries * 4, image->u.vmdk.data_end))
		return (EINVAL);
	error = g_vdisk_pread(image, table + grain % entries * 4,
	    buf, sizeof(buf));
	if (error != 0)
		return (error);
	*base = (uint64_t)le32dec(buf) * VMDK_SECTOR;
	if (*base != 0 && *base < image->u.vmdk.data_start)
		return (EINVAL);
	return (0);
}

int
g_vdisk_map_vmdk(const struct vdisk_image *image, uint64_t off,
    struct vdisk_extent *extent)
{
	uint64_t base;
	uint32_t grain, within;
	int error;

	grain = image->u.vmdk.grain_size;
	within = off % grain;
	extent->length = grain - within;
	error = vmdk_grain(image, off / grain, &base);
	if (error != 0)
		return (error);
	extent->zero = base == 0;
	if (!extent->zero && !g_vdisk_range(base, grain, image->backing_size))
		return (EINVAL);
	extent->offset = base + within;
	return (0);
}

int
g_vdisk_read_vmdks(const struct vdisk_image *image, uint64_t off, void *dst,
    size_t len, size_t *completed)
{
	uint8_t marker[VMDK_GRAIN_MARKER];
	uint8_t *compressed, *data;
	uint64_t base, grain;
	uint32_t size, within;
	z_stream zs;
	int error;

	grain = off / VMDK_STREAM_GRAIN;
	within = off % VMDK_STREAM_GRAIN;
	len = MIN(len, VMDK_STREAM_GRAIN - within);
	error = vmdk_grain(image, grain, &base);
	if (error != 0)
		return (error);
	if (base == 0) {
		memset(dst, 0, len);
		*completed = len;
		return (0);
	}

	if (!g_vdisk_range(base, sizeof(marker), image->u.vmdk.data_end))
		return (EINVAL);
	error = g_vdisk_pread(image, base, marker, sizeof(marker));
	if (error != 0)
		return (error);
	size = le32dec(marker + 8);
	if (le64dec(marker) != grain * (VMDK_STREAM_GRAIN / VMDK_SECTOR) ||
	    size == 0 || size > compressBound(VMDK_STREAM_GRAIN) ||
	    !g_vdisk_range(base + sizeof(marker), size, image->u.vmdk.data_end))
		return (EINVAL);
	compressed = g_malloc(size, M_WAITOK);
	error = g_vdisk_pread(image, base + sizeof(marker), compressed, size);
	if (error == 0) {
		data = g_malloc(VMDK_STREAM_GRAIN, M_WAITOK);
		memset(&zs, 0, sizeof(zs));
		if (inflateInit(&zs) != Z_OK)
			error = ENOMEM;
		else {
			zs.next_in = compressed;
			zs.avail_in = size;
			zs.next_out = data;
			zs.avail_out = VMDK_STREAM_GRAIN;
			if (inflate(&zs, Z_FINISH) != Z_STREAM_END ||
			    zs.total_out != VMDK_STREAM_GRAIN || zs.avail_in != 0)
				error = EINVAL;
			inflateEnd(&zs);
		}
		if (error == 0) {
			memcpy(dst, data + within, len);
			*completed = len;
		}
		g_free(data);
	}
	g_free(compressed);
	return (error);
}
