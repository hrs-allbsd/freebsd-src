/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifdef _KERNEL
#include <sys/param.h>
#include <sys/endian.h>
#include <sys/malloc.h>
#include <sys/systm.h>

#include <contrib/zlib/zlib.h>
#include <dev/zlib/zcalloc.h>
#else
#include <ugeom_compat.h>
#include <zlib.h>
#endif

#include <geom/geom.h>

#include "g_vdisk_image.h"
#include "vmdk_format.h"

#define	VMDK_SECTOR	VDISK_BACKING_SECTOR
#define	VMDK_STREAM_FLAGS	0x30000
#define	VMDK_STREAM_GRAIN	65536U
#define	VMDK_GRAIN_MARKER	12
#define	VMDK_UNCLEAN		72

static int
vmdk_create_directory(struct g_consumer *cp, uint64_t directory,
    const struct vmdk_layout *layout)
{
	uint8_t buf[VMDK_SECTOR_SIZE];
	uint64_t first_table;
	uint32_t count, entry;
	int error;

	first_table = directory + layout->directory_sectors;
	for (entry = 0; entry < layout->tables; entry += count) {
		count = MIN(layout->tables - entry, sizeof(buf) / 4);
		memset(buf, 0, sizeof(buf));
		vmdk_encode_directory(buf, count,
		    first_table + (uint64_t)entry * VMDK_GT_SECTORS);
		error = g_write_data(cp, directory * VMDK_SECTOR_SIZE,
		    buf, sizeof(buf));
		if (error != 0)
			return (error);
		directory++;
	}
	return (0);
}

int
g_vdisk_create_vmdk(struct g_consumer *cp, uint64_t size, unsigned int heads,
    unsigned int track, bool testmode)
{
	struct vmdk_header hdr;
	struct vmdk_layout layout;
	char descriptor[VMDK_SECTOR_SIZE] = { 0 };
	uint64_t sectors;
	unsigned int cylinders;
	int error, length;

	sectors = size / VMDK_SECTOR_SIZE;
	layout = vmdk_create_layout(size);
	if (heads == 0)
		heads = VMDK_CHS_HEADS;
	if (track == 0)
		track = VMDK_CHS_TRACK;
	cylinders = vmdk_chs_cylinders(sectors, heads, track);
	length = snprintf(descriptor, sizeof(descriptor), vmdk_desc_fmt,
	    1, testmode ? 0 : arc4random(), "monolithicSparse",
	    (uintmax_t)sectors, "",
	    cylinders, heads, track, "");
	if (length < 0 || (size_t)length >= sizeof(descriptor))
		return (EINVAL);

	error = g_write_data(cp, VMDK_SECTOR_SIZE, descriptor,
	    sizeof(descriptor));
	if (error == 0)
		error = vmdk_create_directory(cp, layout.rgd, &layout);
	if (error == 0)
		error = vmdk_create_directory(cp, layout.gd, &layout);
	if (error == 0)
		error = g_io_flush(cp);
	if (error == 0) {
		vmdk_encode_sparse_header(&hdr, sectors, VMDK_CREATE_GRAIN, 1,
		    &layout);
		error = g_write_data(cp, 0, &hdr, sizeof(hdr));
	}
	if (error == 0)
		error = g_io_flush(cp);
	return (error);
}

static int
vmdk_descriptor(struct vdisk_image *image, const uint8_t *hdr,
    bool stream)
{
	char *buf, *line, *next, *end;
	uint64_t offset, sectors, capacity;
	size_t length;
	unsigned int extents;
	bool independent, monolithic, sparse;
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
	independent = monolithic = sparse = false;
	extents = 0;
	next = buf;
	while ((line = strsep(&next, "\r\n")) != NULL) {
		if (strcmp(line, "parentCID=ffffffff") == 0)
			independent = true;
		if (!stream && strncmp(line, "CID=", 4) == 0 &&
		    strlen(line + 4) == 8 &&
		    strspn(line + 4, "0123456789abcdefABCDEF") == 8) {
			image->u.vmdk.cid_offset = offset * VMDK_SECTOR +
			    (line + 4 - buf);
			image->u.vmdk.cid = strtouq(line + 4, NULL, 16);
		}
		if (strncmp(line, "RW ", 3) == 0 ||
		    strncmp(line, "RDONLY ", 7) == 0 ||
		    strncmp(line, "NOACCESS ", 9) == 0) {
			extents++;
			if (strncmp(line, "RW ", 3) == 0) {
				capacity = strtouq(line + 3, &end, 10);
				sparse = capacity == le64dec(hdr + 12) &&
				    strncmp(end, " SPARSE \"", 9) == 0;
			}
		}
		if (strcmp(line, stream ? "createType=\"streamOptimized\"" :
		    "createType=\"monolithicSparse\"") == 0)
			monolithic = true;
	}
	if (!independent || !monolithic)
		error = EOPNOTSUPP;
	image->u.vmdk.writable = !stream && hdr[VMDK_UNCLEAN] == 0 &&
	    extents == 1 &&
	    sparse && image->u.vmdk.cid_offset != 0 &&
	    image->u.vmdk.cid_offset % VMDK_SECTOR <= VMDK_SECTOR - 8;
out:
	g_free(buf);
	return (error);
}

int
g_vdisk_open_vmdk(struct vdisk_image *image, const uint8_t *hdr)
{
	uint8_t footer[VMDK_SECTOR];
	uint64_t sectors, grain, gd, rgd, entries, overhead;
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
	if (!stream) {
		if (!g_vdisk_range(image->u.vmdk.gd, entries * 4,
		    image->u.vmdk.data_start))
			image->u.vmdk.writable = false;
		if ((flags & 2) != 0) {
			rgd = le64dec(hdr + 48);
			if (rgd == 0 || rgd == gd || rgd >= overhead ||
			    !g_vdisk_range(rgd * VMDK_SECTOR, entries * 4,
			    image->u.vmdk.data_start) ||
			    (gd < rgd ? rgd - gd : gd - rgd) * VMDK_SECTOR <
			    entries * 4)
				image->u.vmdk.writable = false;
			else
				image->u.vmdk.rgd = rgd * VMDK_SECTOR;
		}
	}
	image->u.vmdk.grain_size = grain * VMDK_SECTOR;
	image->size = sectors * VMDK_SECTOR;
	image->format = stream ? VDISK_VMDKS : VDISK_VMDK;
	return (0);
}

static int
vmdk_get_offset(const struct vdisk_image *image, uint64_t off, uint64_t *value)
{
	uint8_t buf[4];
	int error;

	error = g_vdisk_pread(image, off, buf, sizeof(buf));
	if (error == 0)
		*value = (uint64_t)le32dec(buf) * VMDK_SECTOR;
	return (error);
}

static int
vmdk_grain(const struct vdisk_image *image, uint64_t grain, uint64_t *base)
{
	uint64_t table, end;
	uint32_t entries;
	int error;

	entries = image->u.vmdk.gt_entries;
	error = vmdk_get_offset(image, image->u.vmdk.gd + grain / entries * 4,
	    &table);
	if (error != 0)
		return (error);
	if (table == 0) {
		*base = 0;
		return (0);
	}
	end = image->format == VDISK_VMDKS ? image->u.vmdk.data_end :
	    image->backing_size;
	if (!g_vdisk_range(table, (uint64_t)entries * 4, end))
		return (EINVAL);
	error = vmdk_get_offset(image, table + grain % entries * 4, base);
	if (error != 0)
		return (error);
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

static int
vmdk_put_offset(const struct vdisk_image *image, uint64_t off, uint64_t value)
{
	uint8_t buf[4];

	le32enc(buf, value / VMDK_SECTOR);
	return (g_vdisk_update(image, off, buf, sizeof(buf)));
}

static int
vmdk_table(struct vdisk_image *image, uint64_t directory, uint64_t template,
    uint64_t *table)
{
	uint8_t *buf;
	uint64_t bytes, offset;
	size_t count;
	int error;

	error = vmdk_get_offset(image, directory, table);
	if (error != 0)
		return (error);
	bytes = roundup2((uint64_t)image->u.vmdk.gt_entries * 4, VMDK_SECTOR);
	if (*table != 0)
		return (g_vdisk_range(*table, bytes, image->backing_size) ? 0 :
		    EINVAL);

	error = g_vdisk_append(image, VMDK_SECTOR, bytes,
	    (uint64_t)UINT32_MAX * VMDK_SECTOR, table);
	if (error != 0)
		return (error);
	if (template != 0) {
		buf = g_malloc(65536, M_WAITOK);
		for (offset = 0; offset < bytes; offset += count) {
			count = MIN(bytes - offset, 65536);
			error = g_vdisk_pread(image, template + offset, buf, count);
			if (error == 0)
				error = g_write_data(image->consumer,
				    *table + offset, buf, count);
			if (error != 0)
				break;
		}
		g_free(buf);
		if (error != 0)
			return (error);
	}
	error = g_io_flush(image->consumer);
	if (error != 0)
		return (error);
	return (vmdk_put_offset(image, directory, *table));
}

static int
vmdk_set_unclean(const struct vdisk_image *image, uint8_t unclean)
{
	int error;

	error = g_vdisk_update(image, VMDK_UNCLEAN, &unclean, sizeof(unclean));
	if (error == 0)
		error = g_io_flush(image->consumer);
	return (error);
}

int
g_vdisk_finish_vmdk(struct vdisk_image *image)
{
	int error;

	error = g_io_flush(image->consumer);
	if (error != 0)
		return (error);
	error = vmdk_set_unclean(image, 0);
	if (error != 0)
		(void)vmdk_set_unclean(image, 1);
	return (error);
}

int
g_vdisk_write_vmdk(struct vdisk_image *image, uint64_t off, void *src,
    size_t len, size_t *completed)
{
	struct vdisk_extent extent;
	uint64_t base, grain, gd_index, gt_index, gt, rgt;
	size_t i;
	unsigned int cid;
	char text[9];
	int error;

	if (image->u.vmdk.failed)
		return (EIO);
	grain = image->u.vmdk.grain_size;
	error = g_vdisk_map_vmdk(image, off, &extent);
	if (error != 0)
		return (error);
	len = MIN(len, MIN(extent.length, 65536));
	if (extent.zero) {
		/* An unallocated grain already reads as zero. */
		for (i = 0; i < len; i++) {
			if (((const uint8_t *)src)[i] != 0)
				break;
		}
		if (i == len) {
			*completed = len;
			return (0);
		}
	}
	if (!image->u.vmdk.started_write) {
		error = vmdk_set_unclean(image, 1);
		if (error != 0)
			return (error);
		if (image->u.vmdk.testmode) {
			cid = image->u.vmdk.cid + 1;
			/* Skip the value reserved for a missing parent. */
			if (cid == UINT32_MAX)
				cid = 0;
		} else
			cid = arc4random();
		snprintf(text, sizeof(text), "%08x", cid);
		error = g_vdisk_update(image, image->u.vmdk.cid_offset, text, 8);
		if (error == 0)
			error = g_io_flush(image->consumer);
		if (error != 0)
			return (error);
		image->u.vmdk.started_write = true;
	}
	if (extent.zero) {
		gd_index = off / grain / image->u.vmdk.gt_entries * 4;
		gt_index = off / grain % image->u.vmdk.gt_entries * 4;
		error = vmdk_table(image, image->u.vmdk.gd + gd_index, 0, &gt);
		if (error != 0)
			return (error);
		rgt = 0;
		if (image->u.vmdk.rgd != 0) {
			error = vmdk_table(image, image->u.vmdk.rgd + gd_index,
			    gt, &rgt);
			if (error != 0)
				return (error);
			if (rgt == gt)
				return (EINVAL);
		}
		error = g_vdisk_append(image, grain, grain,
		    (uint64_t)UINT32_MAX * VMDK_SECTOR, &base);
		if (error != 0)
			return (error);
		extent.offset = base + off % grain;
	}
	error = g_write_data(image->consumer, extent.offset, src, len);
	if (error != 0)
		return (error);
	if (extent.zero) {
		error = g_io_flush(image->consumer);
		if (error != 0)
			return (error);
		if (rgt != 0) {
			error = vmdk_put_offset(image, rgt + gt_index, base);
			if (error != 0)
				return (error);
			error = g_io_flush(image->consumer);
			if (error != 0)
				return (error);
		}
		error = vmdk_put_offset(image, gt + gt_index, base);
		if (error != 0)
			return (error);
	}
	*completed = len;
	return (0);
}
