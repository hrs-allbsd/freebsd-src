/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/param.h>
#include <sys/endian.h>
#include <sys/gsb_crc32.h>
#include <sys/malloc.h>
#include <sys/systm.h>

#include <geom/geom.h>

#include "g_vdisk_image.h"

#define	VHDX_K64	65536
#define	VHDX_M1		1048576
#define	VHDX_META_REQUIRED	4

/* GUIDs in their on-disk byte order. */
static const uint8_t vhdx_bat_id[16] =
    "\x66\x77\xc2\x2d\x23\xf6\x00\x42\x9d\x64\x11\x5e\x9b\xfd\x4a\x08";
static const uint8_t vhdx_metadata_id[16] =
    "\x06\xa2\x7c\x8b\x90\x47\x9a\x4b\xb8\xfe\x57\x5f\x05\x0f\x88\x6e";
static const uint8_t vhdx_parameters_id[16] =
    "\x37\x67\xa1\xca\x36\xfa\x43\x4d\xb3\xb6\x33\xf0\xaa\x44\xe7\x6b";
static const uint8_t vhdx_size_id[16] =
    "\x24\x42\xa5\x2f\x1b\xcd\x76\x48\xb2\x11\x5d\xbe\xd8\x3b\xf4\xb8";
static const uint8_t vhdx_disk_id[16] =
    "\xab\x12\xca\xbe\xe6\xb2\x23\x45\x93\xef\xc3\x09\xe0\x00\xc7\x46";
static const uint8_t vhdx_logical_id[16] =
    "\x1d\xbf\x41\x81\x6f\xa9\x09\x47\xba\x47\xf2\x33\xa8\xfa\xab\x5f";
static const uint8_t vhdx_physical_id[16] =
    "\xc7\x48\xa3\xcd\x5d\x44\x71\x44\x9c\xc9\xe9\x88\x52\x51\xc5\x56";

struct vhdx_region {
	uint64_t	offset;
	uint32_t	length;
};

static bool
vhdx_checksum(uint8_t *data, size_t length)
{
	uint32_t checksum;

	checksum = le32dec(data + 4);
	le32enc(data + 4, 0);
	return (checksum == ~calculate_crc32c(~0U, data, length));
}

static int
vhdx_header(const struct vdisk_image *image, uint8_t *buf, uint64_t *floor)
{
	static const uint8_t zero[16];
	uint64_t seq, best_seq, log_offset;
	uint32_t log_length;
	bool found, clean;
	int error;

	found = false;
	clean = false;
	best_seq = 0;
	for (unsigned i = 1; i <= 2; i++) {
		error = g_vdisk_pread(image, i * VHDX_K64, buf, 4096);
		if (error != 0)
			return (error);
		if (memcmp(buf, "head", 4) != 0 || !vhdx_checksum(buf, 4096))
			continue;
		seq = le64dec(buf + 8);
		if (found && seq <= best_seq)
			continue;
		found = true;
		best_seq = seq;
		log_length = le32dec(buf + 68);
		log_offset = le64dec(buf + 72);
		clean = memcmp(buf + 48, zero, sizeof(zero)) == 0 &&
		    le16dec(buf + 64) == 0 && le16dec(buf + 66) == 1 &&
		    log_offset % VHDX_M1 == 0 && log_length % VHDX_M1 == 0 &&
		    g_vdisk_range(log_offset, log_length, image->backing_size);
		if (clean)
			*floor = MAX((uint64_t)VHDX_M1, log_offset + log_length);
	}
	return (!found ? EINVAL : clean ? 0 : EOPNOTSUPP);
}

static int
vhdx_regions(const struct vdisk_image *image, uint8_t *buf,
    struct vhdx_region *metadata, struct vhdx_region *bat)
{
	struct vhdx_region *region;
	const uint8_t *entry;
	uint32_t count;
	int error;

	for (unsigned i = 3; i <= 4; i++) {
		error = g_vdisk_pread(image, i * VHDX_K64, buf, VHDX_K64);
		if (error != 0)
			return (error);
		if (memcmp(buf, "regi", 4) == 0 && vhdx_checksum(buf, VHDX_K64))
			break;
		if (i == 4)
			return (EINVAL);
	}
	count = le32dec(buf + 8);
	if (count > 2047)
		return (EINVAL);
	for (uint32_t i = 0; i < count; i++) {
		entry = buf + 16 + i * 32;
		if (memcmp(entry, vhdx_metadata_id, 16) == 0)
			region = metadata;
		else if (memcmp(entry, vhdx_bat_id, 16) == 0)
			region = bat;
		else {
			if ((le32dec(entry + 28) & 1) != 0)
				return (EOPNOTSUPP);
			continue;
		}
		if (region->length != 0)
			return (EINVAL);
		region->offset = le64dec(entry + 16);
		region->length = le32dec(entry + 24);
		if (region->offset < VHDX_M1 || region->offset % VHDX_M1 != 0 ||
		    region->length == 0 || region->length % VHDX_M1 != 0 ||
		    !g_vdisk_range(region->offset, region->length,
		    image->backing_size))
			return (EINVAL);
	}
	if (metadata->length == 0 || bat->length == 0 ||
	    (metadata->offset < bat->offset + bat->length &&
	    bat->offset < metadata->offset + metadata->length))
		return (EINVAL);
	return (0);
}

static int
vhdx_metadata(struct vdisk_image *image, uint8_t *buf,
    const struct vhdx_region *metadata)
{
	const uint8_t *entry;
	uint8_t value[8];
	uint32_t block, logical, offset, length;
	uint16_t count;
	uint64_t size;
	int error;

	error = g_vdisk_pread(image, metadata->offset, buf, VHDX_K64);
	if (error != 0)
		return (error);
	if (memcmp(buf, "metadata", 8) != 0)
		return (EINVAL);
	count = le16dec(buf + 10);
	if (count > 2047)
		return (EINVAL);
	block = logical = 0;
	size = 0;
	for (uint16_t i = 0; i < count; i++) {
		entry = buf + 32 + i * 32;
		offset = le32dec(entry + 16);
		length = le32dec(entry + 20);
		if (offset < VHDX_K64 ||
		    !g_vdisk_range(offset, length, metadata->length))
			return (EINVAL);
		if (memcmp(entry, vhdx_parameters_id, 16) == 0 ||
		    memcmp(entry, vhdx_size_id, 16) == 0 ||
		    memcmp(entry, vhdx_logical_id, 16) == 0) {
			if (length != (memcmp(entry, vhdx_logical_id, 16) == 0 ?
			    4U : 8U))
				return (EINVAL);
			error = g_vdisk_pread(image, metadata->offset + offset,
			    value, length);
			if (error != 0)
				return (error);
			if (memcmp(entry, vhdx_parameters_id, 16) == 0) {
				/* Parent locators and differencing are out of scope. */
				if ((le32dec(value + 4) & ~1U) != 0)
					return (EOPNOTSUPP);
				block = le32dec(value);
			} else if (memcmp(entry, vhdx_size_id, 16) == 0)
				size = le64dec(value);
			else
				logical = le32dec(value);
		} else if (memcmp(entry, vhdx_disk_id, 16) != 0 &&
		    memcmp(entry, vhdx_physical_id, 16) != 0 &&
		    (le32dec(entry + 24) & VHDX_META_REQUIRED) != 0)
			return (EOPNOTSUPP);
	}
	if ((logical != 512 && logical != 4096) ||
	    size == 0 || size > INT64_MAX || size % logical != 0 ||
	    block < VHDX_M1 || block > 256 * VHDX_M1 || !powerof2(block))
		return (EINVAL);
	image->sectorsize = logical;
	image->size = size;
	image->u.vhdx.block_size = block;
	image->u.vhdx.chunk_ratio = ((uint64_t)8 * VHDX_M1 * logical) / block;
	return (0);
}

int
g_vdisk_open_vhdx(struct vdisk_image *image)
{
	struct vhdx_region metadata = {0}, bat = {0};
	uint8_t *buf;
	uint64_t floor, blocks, entries;
	int error;

	buf = g_malloc(VHDX_K64, M_WAITOK);
	error = vhdx_header(image, buf, &floor);
	if (error == 0)
		error = vhdx_regions(image, buf, &metadata, &bat);
	if (error == 0)
		error = vhdx_metadata(image, buf, &metadata);
	g_free(buf);
	if (error != 0)
		return (error);

	blocks = howmany(image->size, image->u.vhdx.block_size);
	entries = blocks + (blocks - 1) / image->u.vhdx.chunk_ratio;
	if (entries > bat.length / 8)
		return (EINVAL);
	image->u.vhdx.bat = bat.offset;
	image->u.vhdx.data_start = MAX(floor, MAX(bat.offset + bat.length,
	    metadata.offset + metadata.length));
	image->format = VDISK_VHDX;
	return (0);
}

int
g_vdisk_map_vhdx(const struct vdisk_image *image, uint64_t off,
    struct vdisk_extent *extent)
{
	uint8_t buf[8];
	uint64_t block, index, entry, base;
	uint32_t within;
	int error;

	block = off / image->u.vhdx.block_size;
	within = off % image->u.vhdx.block_size;
	index = block + block / image->u.vhdx.chunk_ratio;
	extent->length = image->u.vhdx.block_size - within;
	error = g_vdisk_pread(image, image->u.vhdx.bat + index * 8, buf,
	    sizeof(buf));
	if (error != 0)
		return (error);
	entry = le64dec(buf);
	if ((entry & (VHDX_M1 - 8)) != 0)
		return (EINVAL);
	switch (entry & 7) {
	case 0: /* not present */
	case 1: /* undefined */
	case 2: /* zero */
	case 3: /* unmapped */
		extent->zero = true;
		return (0);
	case 6: /* fully present */
		base = rounddown2(entry, VHDX_M1);
		if (base < image->u.vhdx.data_start || !g_vdisk_range(base,
		    image->u.vhdx.block_size, image->backing_size))
			return (EINVAL);
		extent->offset = base + within;
		return (0);
	default:
		return (EOPNOTSUPP);
	}
}
