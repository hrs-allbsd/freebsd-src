/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _GEOM_VDISK_VHDX_FORMAT_H_
#define	_GEOM_VDISK_VHDX_FORMAT_H_

#define	VHDX_K64		65536
#define	VHDX_M1			1048576
#define	VHDX_BLOCK_SIZE		(16 * VHDX_M1)
#define	VHDX_HEADER_SIZE	4096
#define	VHDX_LOG_OFFSET		VHDX_M1
#define	VHDX_METADATA_OFFSET	(2 * VHDX_M1)
#define	VHDX_BAT_OFFSET		(3 * VHDX_M1)
#define	VHDX_META_REQUIRED	4
#define	VHDX_META_VIRTUAL_DISK	2

/* GUIDs in their on-disk byte order. */
static const uint8_t vhdx_bat_id[16] =
    {
	0x66, 0x77, 0xc2, 0x2d, 0x23, 0xf6, 0x00, 0x42,
	0x9d, 0x64, 0x11, 0x5e, 0x9b, 0xfd, 0x4a, 0x08
};
static const uint8_t vhdx_metadata_id[16] =
    {
	0x06, 0xa2, 0x7c, 0x8b, 0x90, 0x47, 0x9a, 0x4b,
	0xb8, 0xfe, 0x57, 0x5f, 0x05, 0x0f, 0x88, 0x6e
};
static const uint8_t vhdx_parameters_id[16] =
    {
	0x37, 0x67, 0xa1, 0xca, 0x36, 0xfa, 0x43, 0x4d,
	0xb3, 0xb6, 0x33, 0xf0, 0xaa, 0x44, 0xe7, 0x6b
};
static const uint8_t vhdx_size_id[16] =
    {
	0x24, 0x42, 0xa5, 0x2f, 0x1b, 0xcd, 0x76, 0x48,
	0xb2, 0x11, 0x5d, 0xbe, 0xd8, 0x3b, 0xf4, 0xb8
};
static const uint8_t vhdx_disk_id[16] =
    {
	0xab, 0x12, 0xca, 0xbe, 0xe6, 0xb2, 0x23, 0x45,
	0x93, 0xef, 0xc3, 0x09, 0xe0, 0x00, 0xc7, 0x46
};
static const uint8_t vhdx_logical_id[16] =
    {
	0x1d, 0xbf, 0x41, 0x81, 0x6f, 0xa9, 0x09, 0x47,
	0xba, 0x47, 0xf2, 0x33, 0xa8, 0xfa, 0xab, 0x5f
};
static const uint8_t vhdx_physical_id[16] =
    {
	0xc7, 0x48, 0xa3, 0xcd, 0x5d, 0x44, 0x71, 0x44,
	0x9c, 0xc9, 0xe9, 0x88, 0x52, 0x51, 0xc5, 0x56
};

static inline uint64_t
vhdx_bat_size(uint64_t size, uint32_t logical)
{
	uint64_t blocks, chunk_ratio, bytes;

	blocks = (size + VHDX_BLOCK_SIZE - 1) / VHDX_BLOCK_SIZE;
	chunk_ratio = (8ULL * VHDX_M1 * logical) / VHDX_BLOCK_SIZE;
	bytes = (blocks + (blocks - 1) / chunk_ratio) * 8;
	return ((bytes + VHDX_M1 - 1) & ~(uint64_t)(VHDX_M1 - 1));
}

static inline void
vhdx_encode_header(uint8_t *buf, uint64_t sequence)
{

	memset(buf, 0, VHDX_HEADER_SIZE);
	memcpy(buf, "head", 4);
	le64enc(buf + 8, sequence);
	le16enc(buf + 66, 1);
	le32enc(buf + 68, VHDX_M1);
	le64enc(buf + 72, VHDX_LOG_OFFSET);
}

static inline void
vhdx_encode_regions(uint8_t *buf, uint32_t bat_size, bool required)
{

	memset(buf, 0, VHDX_K64);
	memcpy(buf, "regi", 4);
	le32enc(buf + 8, 2);
	memcpy(buf + 16, vhdx_metadata_id, 16);
	le64enc(buf + 32, VHDX_METADATA_OFFSET);
	le32enc(buf + 40, VHDX_M1);
	le32enc(buf + 44, required);
	memcpy(buf + 48, vhdx_bat_id, 16);
	le64enc(buf + 64, VHDX_BAT_OFFSET);
	le32enc(buf + 72, bat_size);
	le32enc(buf + 76, required);
}

static inline void
vhdx_encode_metadata(uint8_t *table, uint8_t *data, uint64_t size,
    uint32_t logical, uint32_t physical, const uint8_t *id)
{
	static const struct {
		const uint8_t *id;
		uint32_t offset;
		uint32_t length;
	} items[] = {
		{ vhdx_parameters_id, 0, 8 },
		{ vhdx_size_id, 8, 8 },
		{ vhdx_disk_id, 16, 16 },
		{ vhdx_logical_id, 32, 4 },
		{ vhdx_physical_id, 36, 4 }
	};
	uint8_t *entry;

	memset(table, 0, VHDX_K64);
	memcpy(table, "metadata", 8);
	le16enc(table + 10, sizeof(items) / sizeof(items[0]));
	for (size_t i = 0; i < sizeof(items) / sizeof(items[0]); i++) {
		entry = table + 32 + i * 32;
		memcpy(entry, items[i].id, 16);
		le32enc(entry + 16, VHDX_K64 + items[i].offset);
		le32enc(entry + 20, items[i].length);
		le32enc(entry + 24, VHDX_META_REQUIRED |
		    (i == 0 ? 0 : VHDX_META_VIRTUAL_DISK));
	}
	le32enc(data, VHDX_BLOCK_SIZE);
	le32enc(data + 4, 0);
	le64enc(data + 8, size);
	memcpy(data + 16, id, 16);
	le32enc(data + 32, logical);
	le32enc(data + 36, physical);
}

#endif
