/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/param.h>
#include <sys/endian.h>
#include <sys/systm.h>

#include "g_vdisk_image.h"

#define	VHD_VERSION_1	0x00010000
#define	VHD_FIXED	2
#define	VHD_DYNAMIC	3

static bool
vhd_checksum(const uint8_t *buf, size_t len, size_t field)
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
vhd_open_dynamic(struct vdisk_image *image, uint64_t offset)
{
	uint8_t hdr[1024];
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
	if (memcmp(hdr, "cxsparse", 8) != 0 ||
	    be64dec(hdr + 8) != UINT64_MAX ||
	    be32dec(hdr + 24) != VHD_VERSION_1 ||
	    !vhd_checksum(hdr, sizeof(hdr), 36))
		return (EINVAL);

	bat = be64dec(hdr + 16);
	entries = be32dec(hdr + 28);
	block = be32dec(hdr + 32);
	if (block < VDISK_BACKING_SECTOR || !powerof2(block) ||
	    howmany(image->size, block) > entries)
		return (EINVAL);
	bat_size = roundup2((uint64_t)entries * 4, VDISK_BACKING_SECTOR);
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
	if (memcmp(footer, "conectix", 8) != 0)
		return (ENOENT);
	if (!vhd_checksum(footer, sizeof(footer), 64))
		return (EINVAL);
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
	case VHD_FIXED:
		if (offset != UINT64_MAX ||
		    image->size != image->backing_size - sizeof(footer))
			return (EINVAL);
		image->format = VDISK_VHDF;
		return (0);
	case VHD_DYNAMIC:
		return (vhd_open_dynamic(image, offset));
	default:
		return (EOPNOTSUPP);
	}
}

int
g_vdisk_map_vhd(const struct vdisk_image *image, uint64_t off,
    struct vdisk_extent *extent)
{
	uint8_t bat[4], bitmap[VDISK_BACKING_SECTOR];
	uint64_t base, end;
	uint32_t block, within, sector, bit, run, limit;
	int error;

	block = image->u.vhd.block_size;
	within = off % block;
	extent->length = block - within;
	error = g_vdisk_pread(image, image->u.vhd.bat + (off / block) * 4,
	    bat, sizeof(bat));
	if (error != 0)
		return (error);
	if (be32dec(bat) == UINT32_MAX) {
		extent->zero = true;
		return (0);
	}

	base = (uint64_t)be32dec(bat) * VDISK_BACKING_SECTOR;
	end = image->backing_size - VDISK_BACKING_SECTOR;
	if (base < image->u.vhd.data_start || !g_vdisk_range(base,
	    (uint64_t)image->u.vhd.bitmap_size + block, end))
		return (EINVAL);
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
