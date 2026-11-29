/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>
 * Copyright (c) 2014, 2015 Marcel Moolenaar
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

#ifndef _GEOM_VDISK_VHD_FORMAT_H_
#define	_GEOM_VDISK_VHD_FORMAT_H_

#define	VHD_SECTOR_SIZE		512
#define	VHD_FOOTER_COOKIE	0x636f6e6563746978ULL
#define	VHD_HEADER_COOKIE	0x6378737061727365ULL
#define	VHD_HEADER_SIZE		(2 * VHD_SECTOR_SIZE)
#define	VHD_BLOCK_SIZE		(4096 * VHD_SECTOR_SIZE)
#define	VHD_BAT_OFFSET		(VHD_SECTOR_SIZE + VHD_HEADER_SIZE)
#define	VHD_VERSION_1		0x00010000
#define	VHD_DISK_TYPE_FIXED	2
#define	VHD_DISK_TYPE_DYNAMIC	3
#define	VHD_EPOCH		946684800

struct vhd_geom {
	uint16_t	cylinders;
	uint8_t		heads;
	uint8_t		sectors;
};

static inline uint32_t
vhd_checksum(const void *buf, size_t sz)
{
	const uint8_t *p = buf;
	uint32_t sum;
	size_t ofs;

	sum = 0;
	for (ofs = 0; ofs < sz; ofs++)
		sum += p[ofs];
	return (~sum);
}

static inline void
vhd_default_geometry(uint64_t imgsz, struct vhd_geom *geom)
{
	long cth;

	if (imgsz > 65536 * 16 * 255)
		imgsz = 65536 * 16 * 255;
	if (imgsz >= 65535 * 16 * 63) {
		geom->cylinders = imgsz / (16 * 255);
		geom->heads = 16;
		geom->sectors = 255;
		return;
	}
	geom->sectors = 17;
	cth = imgsz / 17;
	geom->heads = (cth + 1023) / 1024;
	if (geom->heads < 4)
		geom->heads = 4;
	if (cth >= (geom->heads * 1024) || geom->heads > 16) {
		geom->heads = 16;
		geom->sectors = 31;
		cth = imgsz / 31;
	}
	if (cth >= (geom->heads * 1024)) {
		geom->heads = 16;
		geom->sectors = 63;
		cth = imgsz / 63;
	}
	geom->cylinders = cth / geom->heads;
}

static inline void
vhd_encode_footer(uint8_t *footer, uint64_t size, uint32_t type,
    uint64_t data_offset, const struct vhd_geom *geom, uint32_t created,
    uint32_t creator, const uint8_t *id)
{

	memset(footer, 0, VHD_SECTOR_SIZE);
	be64enc(footer, VHD_FOOTER_COOKIE);
	be32enc(footer + 8, 2);
	be32enc(footer + 12, VHD_VERSION_1);
	be64enc(footer + 16, data_offset);
	be32enc(footer + 24, created);
	be32enc(footer + 28, creator);
	be32enc(footer + 32, 0x00020000);
	be32enc(footer + 36, 0x5769326b);	/* Wi2k */
	be64enc(footer + 40, size);
	be64enc(footer + 48, size);
	be16enc(footer + 56, geom->cylinders);
	footer[58] = geom->heads;
	footer[59] = geom->sectors;
	be32enc(footer + 60, type);
	memcpy(footer + 68, id, 16);
	be32enc(footer + 64, vhd_checksum(footer, VHD_SECTOR_SIZE));
}

static inline uint64_t
vhd_bat_entries(uint64_t size)
{

	return (size / VHD_BLOCK_SIZE + (size % VHD_BLOCK_SIZE != 0));
}

static inline uint64_t
vhd_bat_size(uint64_t entries)
{

	return ((entries * 4 + VHD_SECTOR_SIZE - 1) &
	    ~(uint64_t)(VHD_SECTOR_SIZE - 1));
}

static inline uint64_t
vhd_initial_size(uint64_t size, bool dynamic)
{

	if (dynamic)
		return (VHD_BAT_OFFSET + vhd_bat_size(vhd_bat_entries(size)) +
		    VHD_SECTOR_SIZE);
	return (size + VHD_SECTOR_SIZE);
}

static inline void
vhd_encode_dynamic_header(uint8_t *header, uint32_t entries)
{

	memset(header, 0, VHD_HEADER_SIZE);
	be64enc(header, VHD_HEADER_COOKIE);
	be64enc(header + 8, UINT64_MAX);
	be64enc(header + 16, VHD_BAT_OFFSET);
	be32enc(header + 24, VHD_VERSION_1);
	be32enc(header + 28, entries);
	be32enc(header + 32, VHD_BLOCK_SIZE);
	be32enc(header + 36, vhd_checksum(header, VHD_HEADER_SIZE));
}

#endif /* _GEOM_VDISK_VHD_FORMAT_H_ */
