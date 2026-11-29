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

#include <sys/gsb_crc32.h>

#include <geom/geom.h>

#include "g_vdisk_image.h"
#include "vhdx_format.h"

#define	VHDX_LOG_SECTOR	4096
#define	VHDX_LOG_ENTRY	(2 * VHDX_LOG_SECTOR)

enum vhdx_write_guid {
	VHDX_FILE_WRITE_GUID = 1,
	VHDX_DATA_WRITE_GUID,
	VHDX_LOG_GUID,
};

static const uint8_t vhdx_zero_guid[16];

struct vhdx_region {
	uint64_t	offset;
	uint32_t	length;
};

static void
vhdx_create_guid(uint8_t *guid, uint8_t test_id)
{

	if (test_id != 0) {
		memset(guid, 0, 16);
		guid[15] = test_id;
	} else {
		arc4random_buf(guid, 16);
	}
	guid[7] = (guid[7] & 0x0f) | 0x40;
	guid[8] = (guid[8] & 0x3f) | 0x80;
}

int
g_vdisk_create_vhdx(struct g_consumer *cp, uint64_t size, uint32_t logical,
    uint32_t physical, bool testmode)
{
	uint8_t *buf;
	uint8_t data[VDISK_BACKING_SECTOR] = { 0 };
	uint8_t id[16], file_id[16], data_id[16];
	int error;

	/* Use distinct, fixed GUIDs for disk, file and data in test mode. */
	vhdx_create_guid(id, testmode ? 1 : 0);
	vhdx_create_guid(file_id, testmode ? 2 : 0);
	vhdx_create_guid(data_id, testmode ? 3 : 0);
	buf = g_malloc(VHDX_K64, M_WAITOK);
	vhdx_encode_metadata(buf, data, size, logical, physical, id);
	error = g_write_data(cp, VHDX_METADATA_OFFSET, buf, VHDX_K64);
	if (error == 0)
		error = g_write_data(cp, VHDX_METADATA_OFFSET + VHDX_K64,
		    data, sizeof(data));
	if (error != 0)
		goto out;

	vhdx_encode_regions(buf, vhdx_bat_size(size, logical), true);
	le32enc(buf + 4, ~calculate_crc32c(~0U, buf, VHDX_K64));
	for (unsigned i = 3; i <= 4 && error == 0; i++)
		error = g_write_data(cp, i * VHDX_K64, buf, VHDX_K64);

	for (unsigned i = 1; i <= 2 && error == 0; i++) {
		vhdx_encode_header(buf, i);
		memcpy(buf + 16, file_id, sizeof(file_id));
		memcpy(buf + 32, data_id, sizeof(data_id));
		le32enc(buf + 4, ~calculate_crc32c(~0U, buf, VHDX_HEADER_SIZE));
		error = g_write_data(cp, i * VHDX_K64, buf, VHDX_HEADER_SIZE);
	}
	if (error == 0)
		error = g_io_flush(cp);
	if (error == 0) {
		memset(buf, 0, VDISK_BACKING_SECTOR);
		memcpy(buf, "vhdxfile", 8);
		error = g_write_data(cp, 0, buf, VDISK_BACKING_SECTOR);
	}
	if (error == 0)
		error = g_io_flush(cp);
out:
	g_free(buf);
	return (error);
}

static bool
vhdx_checksum(uint8_t *data, size_t length)
{
	uint32_t checksum;

	checksum = le32dec(data + 4);
	le32enc(data + 4, 0);
	return (checksum == ~calculate_crc32c(~0U, data, length));
}

static int
vhdx_header(struct vdisk_image *image, uint8_t *buf)
{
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
		clean = le16dec(buf + 64) == 0 && le16dec(buf + 66) == 1 &&
		    log_offset % VHDX_M1 == 0 && log_length % VHDX_M1 == 0 &&
		    g_vdisk_range(log_offset, log_length, image->backing_size);
		if (clean) {
			image->u.vhdx.header_offset = i * VHDX_K64;
			image->u.vhdx.header_sequence = seq;
			image->u.vhdx.log_offset = log_offset;
			image->u.vhdx.log_length = log_length;
			memcpy(image->u.vhdx.log_guid, buf + 48,
			    sizeof(image->u.vhdx.log_guid));
		}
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
	uint32_t block, logical, offset, length, physical;
	uint16_t count;
	uint64_t size;
	bool sector_size;
	int error;

	error = g_vdisk_pread(image, metadata->offset, buf, VHDX_K64);
	if (error != 0)
		return (error);
	if (memcmp(buf, "metadata", 8) != 0)
		return (EINVAL);
	count = le16dec(buf + 10);
	if (count > 2047)
		return (EINVAL);
	block = logical = physical = 0;
	size = 0;
	for (uint16_t i = 0; i < count; i++) {
		entry = buf + 32 + i * 32;
		offset = le32dec(entry + 16);
		length = le32dec(entry + 20);
		if (offset < VHDX_K64 ||
		    !g_vdisk_range(offset, length, metadata->length))
			return (EINVAL);
		sector_size = memcmp(entry, vhdx_logical_id, 16) == 0 ||
		    memcmp(entry, vhdx_physical_id, 16) == 0;
		if (sector_size || memcmp(entry, vhdx_parameters_id, 16) == 0 ||
		    memcmp(entry, vhdx_size_id, 16) == 0) {
			if (length != (sector_size ? 4U : 8U))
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
			else if (memcmp(entry, vhdx_logical_id, 16) == 0)
				logical = le32dec(value);
			else
				physical = le32dec(value);
		} else if (memcmp(entry, vhdx_disk_id, 16) != 0 &&
		    (le32dec(entry + 24) & VHDX_META_REQUIRED) != 0)
			return (EOPNOTSUPP);
	}
	if ((logical != 512 && logical != 4096) ||
	    (physical != 512 && physical != 4096) ||
	    size == 0 || size > INT64_MAX || size % logical != 0 ||
	    block < VHDX_M1 || block > 256 * VHDX_M1 || !powerof2(block))
		return (EINVAL);
	image->sectorsize = logical;
	image->size = size;
	image->u.vhdx.block_size = block;
	image->u.vhdx.physical_sectorsize = physical;
	image->u.vhdx.chunk_ratio = ((uint64_t)8 * VHDX_M1 * logical) / block;
	return (0);
}

static bool
vhdx_log_overlaps(const struct vdisk_image *image, uint64_t off, uint64_t len)
{
	uint64_t log;

	log = image->u.vhdx.log_offset;
	return (image->u.vhdx.log_length != 0 &&
	    off < log + image->u.vhdx.log_length && log < off + len);
}

static bool
vhdx_log_current(const struct vdisk_image *image, const uint8_t *buf)
{

	return (memcmp(buf, "loge", 4) == 0 &&
	    memcmp(buf + 32, image->u.vhdx.log_guid, 16) == 0);
}

static bool
vhdx_log_sizes_valid(const struct vdisk_image *image, const uint8_t *buf)
{

	return (le64dec(buf + 48) <= image->backing_size &&
	    le64dec(buf + 56) <= image->backing_size);
}

/*
 * The first sector holds a complete entry with no descriptors.  The
 * second entry adds one BAT sector.  If the second entry was torn, the
 * first is still a complete sequence and the BAT needs no replay.
 */
static int
vhdx_read_log(struct vdisk_image *image, uint8_t *buf)
{
	uint8_t *data, *desc;
	uint64_t log, offset;
	int error;

	if (memcmp(image->u.vhdx.log_guid, vhdx_zero_guid, 16) == 0)
		return (0);
	if (!image->u.vhdx.writable)
		return (EOPNOTSUPP);
	log = image->u.vhdx.log_offset;
	error = g_vdisk_pread(image, log, buf, VHDX_LOG_SECTOR);
	if (error != 0)
		return (error);
	if (!vhdx_log_current(image, buf) ||
	    le32dec(buf + 8) != VHDX_LOG_SECTOR || le32dec(buf + 12) != 0 ||
	    le64dec(buf + 16) != 1 || le32dec(buf + 24) != 0 ||
	    le32dec(buf + 28) != 0 || !vhdx_log_sizes_valid(image, buf) ||
	    !vhdx_checksum(buf, VHDX_LOG_SECTOR))
		return (EOPNOTSUPP);

	for (uint64_t pos = 2 * VHDX_LOG_SECTOR;
	    pos < image->u.vhdx.log_length; pos += VHDX_LOG_SECTOR) {
		error = g_vdisk_pread(image, log + pos, buf, VDISK_BACKING_SECTOR);
		if (error != 0)
			return (error);
		if (vhdx_log_current(image, buf))
			return (EOPNOTSUPP);
	}
	error = g_vdisk_pread(image, log + VHDX_LOG_SECTOR, buf, VHDX_LOG_ENTRY);
	if (error != 0)
		return (error);
	if (!vhdx_log_current(image, buf))
		return (0);
	if (le32dec(buf + 8) != VHDX_LOG_ENTRY)
		return (EOPNOTSUPP);
	if (!vhdx_checksum(buf, VHDX_LOG_ENTRY))
		return (0);

	desc = buf + 64;
	data = buf + VHDX_LOG_SECTOR;
	offset = le64dec(desc + 16);
	if (le32dec(buf + 12) != 0 || le64dec(buf + 16) != 2 ||
	    le32dec(buf + 24) != 1 || le32dec(buf + 28) != 0 ||
	    !vhdx_log_sizes_valid(image, buf) ||
	    memcmp(desc, "desc", 4) != 0 || le64dec(desc + 24) != 2 ||
	    memcmp(data, "data", 4) != 0 || le32dec(data + 4) != 0 ||
	    le32dec(data + VHDX_LOG_SECTOR - 4) != 2 ||
	    offset % VHDX_LOG_SECTOR != 0 || offset < image->u.vhdx.bat ||
	    !g_vdisk_range(offset - image->u.vhdx.bat, VHDX_LOG_SECTOR,
	    image->u.vhdx.bat_length))
		return (EOPNOTSUPP);

	memcpy(image->u.vhdx.replay, desc + 8, 8);
	memcpy(image->u.vhdx.replay + 8, data + 8, VHDX_LOG_SECTOR - 12);
	memcpy(image->u.vhdx.replay + VHDX_LOG_SECTOR - 4, desc + 4, 4);
	image->u.vhdx.replay_offset = offset;
	return (0);
}

int
g_vdisk_open_vhdx(struct vdisk_image *image)
{
	struct vhdx_region metadata = {0}, bat = {0};
	uint8_t *buf;
	uint64_t blocks, entries;
	int error;

	buf = g_malloc(VHDX_K64, M_WAITOK);
	error = vhdx_header(image, buf);
	if (error == 0)
		error = vhdx_regions(image, buf, &metadata, &bat);
	if (error == 0)
		error = vhdx_metadata(image, buf, &metadata);
	if (error != 0)
		goto out;

	blocks = howmany(image->size, image->u.vhdx.block_size);
	entries = blocks + (blocks - 1) / image->u.vhdx.chunk_ratio;
	if (entries > bat.length / 8) {
		error = EINVAL;
		goto out;
	}
	image->u.vhdx.bat = bat.offset;
	image->u.vhdx.bat_length = bat.length;
	image->u.vhdx.data_start = MAX(bat.offset + bat.length,
	    metadata.offset + metadata.length);
	/* Use a log region disjoint from the header, BAT and metadata. */
	image->u.vhdx.writable = image->u.vhdx.log_length == VHDX_M1 &&
	    image->u.vhdx.log_offset >= VHDX_M1 &&
	    !vhdx_log_overlaps(image, bat.offset, bat.length) &&
	    !vhdx_log_overlaps(image, metadata.offset, metadata.length);
	error = vhdx_read_log(image, buf);
	if (error == 0)
		image->format = VDISK_VHDX;
out:
	g_free(buf);
	return (error);
}

static uint64_t
vhdx_bat_offset(const struct vdisk_image *image, uint64_t off)
{
	uint64_t block;

	block = off / image->u.vhdx.block_size;
	return (image->u.vhdx.bat +
	    (block + block / image->u.vhdx.chunk_ratio) * 8);
}

int
g_vdisk_map_vhdx(const struct vdisk_image *image, uint64_t off,
    struct vdisk_extent *extent)
{
	uint8_t buf[8];
	uint64_t bat, entry, base;
	uint32_t within;
	int error;

	if (image->u.vhdx.failed)
		return (EIO);
	within = off % image->u.vhdx.block_size;
	extent->length = image->u.vhdx.block_size - within;
	bat = vhdx_bat_offset(image, off);
	if (image->u.vhdx.replay_offset != 0 &&
	    rounddown2(bat, VHDX_LOG_SECTOR) == image->u.vhdx.replay_offset)
		entry = le64dec(image->u.vhdx.replay + bat % VHDX_LOG_SECTOR);
	else {
		error = g_vdisk_pread(image, bat, buf, sizeof(buf));
		if (error != 0)
			return (error);
		entry = le64dec(buf);
	}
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
		    image->u.vhdx.block_size, image->backing_size) ||
		    vhdx_log_overlaps(image, base, image->u.vhdx.block_size))
			return (EINVAL);
		extent->offset = base + within;
		return (0);
	default:
		return (EOPNOTSUPP);
	}
}

static void
vhdx_new_guid(const struct vdisk_image *image, uint8_t *guid,
    enum vhdx_write_guid kind)
{
	uint64_t seq;

	if (!image->testmode) {
		arc4rand(guid, 16, 0);
		guid[7] = (guid[7] & 0x0f) | 0x40;
		guid[8] = (guid[8] & 0x3f) | 0x80;
		return;
	}

	/* Encode the current header's sequence number and the GUID's role. */
	seq = image->u.vhdx.header_sequence;
	memset(guid, 0, 16);
	be32enc(guid, seq >> 32);
	be32enc(guid + 12, seq);
	guid[7] = 0x80;
	guid[8] = 0x80;
	guid[9] = kind;
}

static int
vhdx_update_header(struct vdisk_image *image, const uint8_t *guid,
    uint64_t log)
{
	uint8_t *buf;
	uint64_t pos, seq;
	int error;

	buf = g_malloc(VHDX_LOG_SECTOR, M_WAITOK);
	pos = image->u.vhdx.header_offset;
	error = g_vdisk_pread(image, pos, buf, VHDX_LOG_SECTOR);
	if (error != 0)
		goto out;
	seq = le64dec(buf + 8);
	if (seq == UINT64_MAX) {
		error = EFBIG;
		goto out;
	}
	if (!image->u.vhdx.started_write) {
		vhdx_new_guid(image, buf + 16, VHDX_FILE_WRITE_GUID);
		vhdx_new_guid(image, buf + 32, VHDX_DATA_WRITE_GUID);
	}
	memcpy(buf + 48, guid, 16);
	le64enc(buf + 72, log);
	le64enc(buf + 8, seq + 1);
	le32enc(buf + 4, 0);
	le32enc(buf + 4, ~calculate_crc32c(~0U, buf, VHDX_LOG_SECTOR));
	pos = 3 * VHDX_K64 - pos;
	error = g_write_data(image->consumer, pos, buf, VHDX_LOG_SECTOR);
	if (error == 0)
		error = g_io_flush(image->consumer);
	if (error == 0) {
		image->u.vhdx.header_offset = pos;
		image->u.vhdx.header_sequence = seq + 1;
		image->u.vhdx.started_write = true;
	}
out:
	g_free(buf);
	return (error);
}

static int
vhdx_begin_write(struct vdisk_image *image)
{
	uint64_t log;
	int error;

	log = image->u.vhdx.log_offset;
	error = vhdx_update_header(image, image->u.vhdx.log_guid, log);
	if (error != 0 ||
	    memcmp(image->u.vhdx.log_guid, vhdx_zero_guid, 16) == 0)
		return (error);
	if (image->u.vhdx.replay_offset != 0) {
		error = g_write_data(image->consumer, image->u.vhdx.replay_offset,
		    image->u.vhdx.replay, VHDX_LOG_SECTOR);
		if (error == 0)
			error = g_io_flush(image->consumer);
	}
	if (error == 0)
		error = vhdx_update_header(image, vhdx_zero_guid, log);
	if (error == 0) {
		image->u.vhdx.replay_offset = 0;
		memset(image->u.vhdx.log_guid, 0, 16);
	}
	return (error);
}

static void
vhdx_log_entry(const struct vdisk_image *image, uint8_t *buf, uint32_t len,
    uint64_t seq, uint32_t count, const uint8_t *guid)
{

	memcpy(buf, "loge", 4);
	le32enc(buf + 8, len);
	le64enc(buf + 16, seq);
	le32enc(buf + 24, count);
	memcpy(buf + 32, guid, 16);
	le64enc(buf + 48, image->backing_size);
	le64enc(buf + 56, image->backing_size);
}

static int
vhdx_commit_bat(struct vdisk_image *image, uint64_t bat, uint64_t base)
{
	uint8_t *buf, *data, *desc, *sector, guid[16];
	uint64_t log, offset;
	int error;

	if (image->u.vhdx.scratch_log_offset == 0) {
		error = g_vdisk_append(image, VHDX_M1, VHDX_M1, INT64_MAX,
		    &log);
		if (error != 0)
			return (error);
		image->u.vhdx.scratch_log_offset = log;
	}
	log = image->u.vhdx.scratch_log_offset;
	buf = g_malloc(VHDX_LOG_ENTRY + VHDX_LOG_SECTOR, M_WAITOK | M_ZERO);
	desc = buf + 64;
	data = buf + VHDX_LOG_SECTOR;
	sector = buf + VHDX_LOG_ENTRY;
	offset = rounddown2(bat, VHDX_LOG_SECTOR);
	error = g_vdisk_pread(image, offset, sector, VHDX_LOG_SECTOR);
	if (error != 0)
		goto out;
	le64enc(sector + bat - offset, base | 6);

	/*
	 * Initialize a no-op in an extent outside the current log.  Publish
	 * its GUID and location together so the log always has a recoverable
	 * sequence, even before the pending BAT sector reaches disk.
	 */
	vhdx_new_guid(image, guid, VHDX_LOG_GUID);
	vhdx_log_entry(image, buf, VHDX_LOG_SECTOR, 1, 0, guid);
	le32enc(buf + 4, ~calculate_crc32c(~0U, buf, VHDX_LOG_SECTOR));
	error = g_write_data(image->consumer, log, buf, VHDX_LOG_SECTOR);
	if (error == 0)
		error = g_io_flush(image->consumer);
	if (error == 0)
		error = vhdx_update_header(image, guid, log);
	if (error != 0)
		goto out;

	/* The new LogGuid is durable before writing the active log. */
	le32enc(buf + 4, 0);
	vhdx_log_entry(image, buf, VHDX_LOG_ENTRY, 2, 1, guid);
	memcpy(desc, "desc", 4);
	memcpy(desc + 4, sector + VHDX_LOG_SECTOR - 4, 4);
	memcpy(desc + 8, sector, 8);
	le64enc(desc + 16, offset);
	le64enc(desc + 24, 2);
	memcpy(data, "data", 4);
	memcpy(data + 8, sector + 8, VHDX_LOG_SECTOR - 12);
	le32enc(data + VHDX_LOG_SECTOR - 4, 2);
	le32enc(buf + 4, ~calculate_crc32c(~0U, buf, VHDX_LOG_ENTRY));

	error = g_write_data(image->consumer, log + VHDX_LOG_SECTOR, buf,
	    VHDX_LOG_ENTRY);
	if (error == 0)
		error = g_io_flush(image->consumer);
	if (error == 0)
		error = g_write_data(image->consumer, offset, sector,
		    VHDX_LOG_SECTOR);
	if (error == 0)
		error = g_io_flush(image->consumer);
	if (error == 0)
		error = vhdx_update_header(image, vhdx_zero_guid,
		    image->u.vhdx.log_offset);
out:
	g_free(buf);
	return (error);
}

int
g_vdisk_write_vhdx(struct vdisk_image *image, uint64_t off, void *src,
    size_t len, size_t *completed)
{
	struct vdisk_extent extent = {0};
	uint64_t base;
	size_t i;
	int error;

	error = g_vdisk_map_vhdx(image, off, &extent);
	if (error != 0)
		return (error);
	len = MIN(len, MIN(extent.length, 65536));
	if (extent.zero) {
		/* Skip allocation and logging if the extent already reads zero. */
		for (i = 0; i < len; i++) {
			if (((const uint8_t *)src)[i] != 0)
				break;
		}
		if (i == len) {
			*completed = len;
			return (0);
		}
	}
	if (!image->u.vhdx.started_write) {
		error = vhdx_begin_write(image);
		if (error != 0) {
			image->u.vhdx.failed = true;
			return (error);
		}
	}
	if (extent.zero) {
		error = g_vdisk_append(image, VHDX_M1,
		    image->u.vhdx.block_size, INT64_MAX, &base);
		if (error != 0)
			return (error);
		extent.offset = base + off % image->u.vhdx.block_size;
	}
	error = g_write_data(image->consumer, extent.offset, src, len);
	if (error != 0)
		return (error);
	if (extent.zero) {
		error = g_io_flush(image->consumer);
		if (error != 0)
			return (error);
		error = vhdx_commit_bat(image, vhdx_bat_offset(image, off), base);
		if (error != 0) {
			image->u.vhdx.failed = true;
			return (error);
		}
	}
	*completed = len;
	return (0);
}
