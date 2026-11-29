/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>
 * Copyright (c) 2014 Juniper Networks, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#ifndef _GEOM_VDISK_VMDK_FORMAT_H_
#define	_GEOM_VDISK_VMDK_FORMAT_H_

#define	VMDK_SECTOR_SIZE	512
#define	VMDK_STREAM_GRAIN_SIZE	65536

struct vmdk_header {
	uint32_t	magic;
#define	VMDK_MAGIC		0x564d444b
	uint32_t	version;
#define	VMDK_VERSION		1
#define	VMDK_VERSION_STREAM	3
	uint32_t	flags;
#define	VMDK_FLAGS_NL_TEST	(1 << 0)
#define	VMDK_FLAGS_RGT_USED	(1 << 1)
#define	VMDK_FLAGS_COMPRESSED	(1 << 16)
#define	VMDK_FLAGS_MARKERS	(1 << 17)
	uint64_t	capacity;
	uint64_t	grain_size;
	uint64_t	desc_offset;
	uint64_t	desc_size;
	uint32_t	ngtes;
#define	VMDK_NGTES		512
	uint64_t	rgd_offset;
	uint64_t	gd_offset;
#define	VMDK_GD_AT_END		0xffffffffffffffffULL
	uint64_t	overhead;
	uint8_t		unclean;
	uint32_t	nl_test;
#define	VMDK_NL_TEST		0x0a200d0a
	uint16_t	compress;
#define	VMDK_COMPRESS_NONE	0
#define	VMDK_COMPRESS_DEFLATE	1
	char		padding[433];
} __attribute__((__packed__));

static const char vmdk_desc_fmt[] =
    "# Disk DescriptorFile\n"
    "version=%d\n"
    "CID=%08x\n"
    "parentCID=ffffffff\n"
    "createType=\"%s\"\n"
    "# Extent description\n"
    "RW %ju SPARSE \"%s\"\n"
    "# The Disk Data Base\n"
    "#DDB\n"
    "ddb.adapterType = \"ide\"\n"
    "ddb.geometry.cylinders = \"%u\"\n"
    "ddb.geometry.heads = \"%u\"\n"
    "ddb.geometry.sectors = \"%u\"\n"
    "%s";

#define	VMDK_CREATE_GRAIN	(65536 / VMDK_SECTOR_SIZE)
#define	VMDK_GT_SECTORS		(VMDK_NGTES * 4 / VMDK_SECTOR_SIZE)
#define	VMDK_CHS_HEADS		16
#define	VMDK_CHS_TRACK		63

static inline unsigned int
vmdk_chs_cylinders(uint64_t sectors, unsigned int heads, unsigned int track)
{
	uint64_t cylinders;

	cylinders = sectors / (heads * track);
	if (cylinders == 0)
		return (1);
	if (cylinders > 16383)
		return (16383);
	return (cylinders);
}

struct vmdk_layout {
	uint64_t	gd;
	uint64_t	rgd;
	uint64_t	overhead;
	uint32_t	tables;
	uint32_t	directory_sectors;
};

static inline struct vmdk_layout
vmdk_sparse_layout(uint64_t grains, uint64_t grain_sectors,
    uint64_t descriptor_sectors)
{
	struct vmdk_layout layout;
	uint64_t metadata;

	layout.tables = (grains + VMDK_NGTES - 1) / VMDK_NGTES;
	layout.directory_sectors = (layout.tables * 4ULL +
	    VMDK_SECTOR_SIZE - 1) / VMDK_SECTOR_SIZE;
	metadata = layout.directory_sectors +
	    (uint64_t)layout.tables * VMDK_GT_SECTORS;
	layout.gd = 1 + descriptor_sectors;
	layout.rgd = layout.gd + metadata;
	layout.overhead = (layout.rgd + metadata + grain_sectors - 1) &
	    ~(grain_sectors - 1);
	return (layout);
}

static inline struct vmdk_layout
vmdk_create_layout(uint64_t size)
{
	uint64_t grain_bytes;

	grain_bytes = VMDK_CREATE_GRAIN * VMDK_SECTOR_SIZE;
	return (vmdk_sparse_layout((size + grain_bytes - 1) / grain_bytes,
	    VMDK_CREATE_GRAIN, 1));
}

static inline void
vmdk_encode_sparse_header(struct vmdk_header *hdr, uint64_t sectors,
    uint64_t grain, uint64_t descriptor_sectors,
    const struct vmdk_layout *layout)
{

	memset(hdr, 0, sizeof(*hdr));
	le32enc(&hdr->magic, VMDK_MAGIC);
	le32enc(&hdr->version, VMDK_VERSION);
	le32enc(&hdr->flags, VMDK_FLAGS_NL_TEST | VMDK_FLAGS_RGT_USED);
	le64enc(&hdr->capacity, sectors);
	le64enc(&hdr->grain_size, grain);
	le64enc(&hdr->desc_offset, 1);
	le64enc(&hdr->desc_size, descriptor_sectors);
	le32enc(&hdr->ngtes, VMDK_NGTES);
	le64enc(&hdr->gd_offset, layout->gd);
	le64enc(&hdr->rgd_offset, layout->rgd);
	le64enc(&hdr->overhead, layout->overhead);
	be32enc(&hdr->nl_test, VMDK_NL_TEST);
}

static inline void
vmdk_encode_directory(uint8_t *buf, size_t entries, uint64_t first_table)
{

	for (size_t i = 0; i < entries; i++)
		le32enc(buf + i * 4, first_table + i * VMDK_GT_SECTORS);
}

#endif /* _GEOM_VDISK_VMDK_FORMAT_H_ */
