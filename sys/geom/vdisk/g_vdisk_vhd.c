/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifdef _KERNEL
#include <sys/param.h>
#include <sys/endian.h>
#include <sys/malloc.h>
#include <sys/systm.h>
#include <sys/time.h>
#include <sys/uuid.h>
#else
#include <time.h>
#include <ugeom_compat.h>
#endif

#include <geom/geom.h>

#include "g_vdisk_image.h"
#include "vhd_format.h"

static bool
vhd_valid_checksum(const uint8_t *buf, size_t len, size_t field)
{
	uint32_t sum;

	sum = 0;
	for (size_t i = 0; i < len; i++) {
		if (i < field || i >= field + 4)
			sum += buf[i];
	}
	return (be32dec(buf + field) == ~sum);
}

static int
vhd_create_bat(struct g_consumer *cp, uint64_t size)
{
	uint8_t header[VHD_HEADER_SIZE];
	uint8_t *unallocated;
	uint64_t offset, left;
	size_t count;
	int error;

	vhd_encode_dynamic_header(header, vhd_bat_entries(size));
	error = g_write_data(cp, VHD_SECTOR_SIZE, header, sizeof(header));
	if (error != 0)
		return (error);

	left = vhd_bat_size(vhd_bat_entries(size));
	count = MIN(left, 65536);
	unallocated = g_malloc(count, M_WAITOK);
	memset(unallocated, 0xff, count);
	for (offset = VHD_BAT_OFFSET; left != 0; left -= count,
	    offset += count) {
		count = MIN(left, 65536);
		error = g_write_data(cp, offset, unallocated, count);
		if (error != 0)
			break;
	}
	g_free(unallocated);
	return (error);
}

int
g_vdisk_create_vhd(struct g_consumer *cp, uint64_t size, bool dynamic,
    unsigned int heads, unsigned int sectors, const intmax_t *timestamp,
    const struct uuid *uuid, bool testmode)
{
	struct vhd_geom geom;
	uint8_t footer[VHD_SECTOR_SIZE], id[16];
	uint64_t backing_size;
	intmax_t now;
	int error;

	backing_size = vhd_initial_size(size, dynamic);

	if (uuid != NULL) {
		be_uuid_enc(id, uuid);
	} else {
		if (testmode) {
			memset(id, 0, sizeof(id));
			id[15] = 1;
		} else
			arc4random_buf(id, sizeof(id));
		id[6] = (id[6] & 0x0f) | 0x40;
		id[8] = (id[8] & 0x3f) | 0x80;
	}
	if (timestamp != NULL)
		now = *timestamp;
	else if (testmode)
		now = VHD_EPOCH + 0x01234567;
	else
#ifdef _KERNEL
		now = time_second;
#else
		now = time(NULL);
#endif
	vhd_default_geometry(MIN(size / VHD_SECTOR_SIZE,
	    UINT64_C(65535) * 16 * 255), &geom);
	if (heads != 0 || sectors != 0) {
		if (heads != 0)
			geom.heads = heads;
		if (sectors != 0)
			geom.sectors = sectors;
		geom.cylinders = MAX(1, MIN(UINT16_MAX, size / VHD_SECTOR_SIZE /
		    (geom.heads * geom.sectors)));
	}
	vhd_encode_footer(footer, size,
	    dynamic ? VHD_DISK_TYPE_DYNAMIC : VHD_DISK_TYPE_FIXED,
	    dynamic ? VHD_SECTOR_SIZE : UINT64_MAX, &geom, now - VHD_EPOCH,
	    0x76646973, id); /* vdis */
	if (dynamic) {
		error = vhd_create_bat(cp, size);
		if (error == 0)
			error = g_io_flush(cp);
		if (error == 0)
			error = g_write_data(cp, 0, footer, sizeof(footer));
		if (error != 0)
			return (error);
	}
	error = g_write_data(cp, backing_size - sizeof(footer), footer,
	    sizeof(footer));
	if (error == 0)
		error = g_io_flush(cp);
	return (error);
}

static int
vhd_open_dynamic(struct vdisk_image *image, uint64_t offset)
{
	uint8_t hdr[VHD_HEADER_SIZE];
	uint64_t bat, bat_size, end;
	uint32_t entries, block;
	int error;

	end = image->backing_size - VDISK_BACKING_SECTOR;
	if (offset < VDISK_BACKING_SECTOR ||
	    offset % VDISK_BACKING_SECTOR != 0 ||
	    !g_vdisk_range(offset, sizeof(hdr), end))
		return (EINVAL);
	error = g_vdisk_pread(image, offset, hdr, sizeof(hdr));
	if (error != 0)
		return (error);
	if (be64dec(hdr) != VHD_HEADER_COOKIE ||
	    be64dec(hdr + 8) != UINT64_MAX ||
	    be32dec(hdr + 24) != VHD_VERSION_1 ||
	    !vhd_valid_checksum(hdr, sizeof(hdr), 36))
		return (EINVAL);

	bat = be64dec(hdr + 16);
	entries = be32dec(hdr + 28);
	block = be32dec(hdr + 32);
	if (block < VDISK_BACKING_SECTOR || !powerof2(block) ||
	    howmany(image->size, block) > entries)
		return (EINVAL);
	bat_size = vhd_bat_size(entries);
	if (bat < offset + sizeof(hdr) || bat % VDISK_BACKING_SECTOR != 0 ||
	    !g_vdisk_range(bat, bat_size, end))
		return (EINVAL);
	image->format = VDISK_VHD;
	image->u.vhd.bat = bat;
	image->u.vhd.data_start = bat + bat_size;
	image->u.vhd.block_size = block;
	image->u.vhd.bitmap_size = roundup2(howmany(block /
	    VDISK_BACKING_SECTOR, 8), VDISK_BACKING_SECTOR);
	return (0);
}

int
g_vdisk_open_vhd(struct vdisk_image *image)
{
	uint8_t footer[VDISK_BACKING_SECTOR];
	uint64_t offset;
	uint32_t features;
	int error;

	error = g_vdisk_pread(image, image->backing_size - sizeof(footer),
	    footer, sizeof(footer));
	if (error != 0)
		return (error);
	if (memcmp(footer, "conectix", 8) != 0 ||
	    !vhd_valid_checksum(footer, sizeof(footer), 64)) {
		int tail_error;

		tail_error = memcmp(footer, "conectix", 8) == 0 ? EINVAL : ENOENT;
		/* Growth may have been interrupted before the footer moved. */
		error = g_vdisk_pread(image, 0, footer, sizeof(footer));
		if (error != 0)
			return (error);
		if (memcmp(footer, "conectix", 8) != 0 ||
		    be32dec(footer + 60) != VHD_DISK_TYPE_DYNAMIC ||
		    !vhd_valid_checksum(footer, sizeof(footer), 64))
			return (tail_error);
	}
	features = be32dec(footer + 8);
	if ((features & 2) == 0 || (features & ~3U) != 0 ||
	    be32dec(footer + 12) != VHD_VERSION_1)
		return (EOPNOTSUPP);

	image->size = be64dec(footer + 48);
	if (image->size == 0 || image->size > INT64_MAX ||
	    image->size % VDISK_BACKING_SECTOR != 0)
		return (EINVAL);
	offset = be64dec(footer + 16);
	switch (be32dec(footer + 60)) {
	case VHD_DISK_TYPE_FIXED:
		if (offset != UINT64_MAX ||
		    image->size != image->backing_size - sizeof(footer))
			return (EINVAL);
		image->format = VDISK_VHDF;
		return (0);
	case VHD_DISK_TYPE_DYNAMIC:
		memcpy(image->u.vhd.footer, footer, sizeof(footer));
		return (vhd_open_dynamic(image, offset));
	default:
		return (EOPNOTSUPP);
	}
}

static int
vhd_block_offset(const struct vdisk_image *image, uint64_t bat_offset,
    uint64_t *base)
{
	uint8_t entry[4];
	uint64_t length;
	int error;

	error = g_vdisk_pread(image, bat_offset, entry, sizeof(entry));
	if (error != 0)
		return (error);
	if (be32dec(entry) == UINT32_MAX) {
		*base = 0;
		return (0);
	}
	*base = (uint64_t)be32dec(entry) * VDISK_BACKING_SECTOR;
	length = (uint64_t)image->u.vhd.bitmap_size + image->u.vhd.block_size;
	if (*base < image->u.vhd.data_start || !g_vdisk_range(*base, length,
	    image->backing_size - VDISK_BACKING_SECTOR))
		return (EINVAL);
	return (0);
}

int
g_vdisk_map_vhd(const struct vdisk_image *image, uint64_t off,
    struct vdisk_extent *extent)
{
	uint8_t bitmap[VDISK_BACKING_SECTOR];
	uint64_t base;
	uint32_t block, within, sector, bit, run, limit;
	int error;

	block = image->u.vhd.block_size;
	within = off % block;
	extent->length = block - within;
	error = vhd_block_offset(image, image->u.vhd.bat + (off / block) * 4,
	    &base);
	if (error != 0)
		return (error);
	if (base == 0) {
		extent->zero = true;
		return (0);
	}
	sector = within / VDISK_BACKING_SECTOR;
	error = g_vdisk_pread(image, base + rounddown2(sector / 8,
	    VDISK_BACKING_SECTOR), bitmap, sizeof(bitmap));
	if (error != 0)
		return (error);
	bit = sector % (sizeof(bitmap) * 8);
	extent->zero = (bitmap[bit / 8] & (0x80 >> (bit % 8))) == 0;
	limit = MIN(block / VDISK_BACKING_SECTOR - sector,
	    sizeof(bitmap) * 8 - bit);
	for (run = 1; run < limit; run++) {
		uint32_t next = bit + run;

		if (((bitmap[next / 8] & (0x80 >> (next % 8))) == 0) !=
		    extent->zero)
			break;
	}
	extent->length = run * VDISK_BACKING_SECTOR -
	    within % VDISK_BACKING_SECTOR;
	extent->offset = base + image->u.vhd.bitmap_size + within;
	return (0);
}

/*
 * Move the trailing footer before reusing its sector as the block bitmap.
 * Publish the BAT entry only after the new block has been initialized.
 */
static int
vhd_alloc_block(struct vdisk_image *image, uint64_t bat_offset, uint64_t *base)
{
	struct g_consumer *cp;
	uint8_t bat[VDISK_BACKING_SECTOR], head[VDISK_BACKING_SECTOR];
	uint8_t *zero;
	uint64_t bat_sector, length, offset;
	size_t chunk;
	int error;

	cp = image->consumer;
	*base = image->backing_size - VDISK_BACKING_SECTOR;
	length = (uint64_t)image->u.vhd.bitmap_size + image->u.vhd.block_size;
	if (*base / VDISK_BACKING_SECTOR >= UINT32_MAX ||
	    length > INT64_MAX - image->backing_size)
		return (EFBIG);

	/* Keep a valid copy at offset zero across the extension. */
	error = g_vdisk_pread(image, 0, head, sizeof(head));
	if (error != 0)
		return (error);
	if (memcmp(head, image->u.vhd.footer, sizeof(head)) != 0) {
		error = g_write_data(cp, 0, image->u.vhd.footer, sizeof(head));
		if (error != 0)
			return (error);
		error = g_io_flush(cp);
		if (error != 0)
			return (error);
	}
	error = g_vdisk_grow(image, image->backing_size + length);
	if (error != 0)
		return (error);
	error = g_write_data(cp, *base + length, image->u.vhd.footer,
	    sizeof(image->u.vhd.footer));
	if (error != 0)
		return (error);
	error = g_io_flush(cp);
	if (error != 0)
		return (error);

	zero = g_malloc(65536, M_WAITOK | M_ZERO);
	for (offset = 0; offset < length; offset += chunk) {
		chunk = MIN(length - offset, 65536);
		error = g_write_data(cp, *base + offset, zero, chunk);
		if (error != 0)
			break;
	}
	g_free(zero);
	if (error != 0)
		return (error);
	error = g_io_flush(cp);
	if (error != 0)
		return (error);

	bat_sector = rounddown2(bat_offset, VDISK_BACKING_SECTOR);
	error = g_vdisk_pread(image, bat_sector, bat, sizeof(bat));
	if (error != 0)
		return (error);
	be32enc(bat + bat_offset - bat_sector, *base / VDISK_BACKING_SECTOR);
	return (g_write_data(cp, bat_sector, bat, sizeof(bat)));
}

int
g_vdisk_write_vhd(struct vdisk_image *image, uint64_t off, void *src,
    size_t len, size_t *completed)
{
	struct g_consumer *cp;
	uint8_t bitmap[VDISK_BACKING_SECTOR], mask;
	uint64_t base, bat_offset, bitmap_offset;
	uint32_t block, within, sector, bit;
	size_t i;
	bool changed;
	int error;

	cp = image->consumer;
	block = image->u.vhd.block_size;
	within = off % block;
	len = MIN(len, block - within);
	bat_offset = image->u.vhd.bat + (off / block) * 4;
	error = vhd_block_offset(image, bat_offset, &base);
	if (error != 0)
		return (error);
	if (base == 0) {
		/* An unallocated block already reads as zero. */
		for (i = 0; i < len; i++) {
			if (((const uint8_t *)src)[i] != 0)
				break;
		}
		if (i == len) {
			*completed = len;
			return (0);
		}
		error = vhd_alloc_block(image, bat_offset, &base);
		if (error != 0)
			return (error);
	}

	sector = within / VDISK_BACKING_SECTOR;
	bitmap_offset = base + rounddown2(sector / 8, sizeof(bitmap));
	bit = sector % (sizeof(bitmap) * 8);
	len = MIN(len, (sizeof(bitmap) * 8 - bit) * VDISK_BACKING_SECTOR);
	len = MIN(len, 65536);
	error = g_vdisk_pread(image, bitmap_offset, bitmap, sizeof(bitmap));
	if (error != 0)
		return (error);
	error = g_write_data(cp, base + image->u.vhd.bitmap_size + within,
	    src, len);
	if (error != 0)
		return (error);

	changed = false;
	for (size_t n = 0; n < len / VDISK_BACKING_SECTOR; n++, bit++) {
		mask = 0x80 >> (bit % 8);
		if ((bitmap[bit / 8] & mask) == 0) {
			bitmap[bit / 8] |= mask;
			changed = true;
		}
	}
	if (changed) {
		error = g_io_flush(cp);
		if (error != 0)
			return (error);
		error = g_write_data(cp, bitmap_offset, bitmap, sizeof(bitmap));
		if (error != 0)
			return (error);
	}
	*completed = len;
	return (0);
}
