/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _GEOM_VDISK_IMAGE_H_
#define	_GEOM_VDISK_IMAGE_H_

#define	VDISK_BACKING_SECTOR	512

enum vdisk_format {
	VDISK_VHDF,
	VDISK_VHD,
};

struct vdisk_image {
	struct g_consumer	*consumer;
	enum vdisk_format	format;
	uint64_t		backing_size;
	uint64_t		size;
	u_int			sectorsize;
	union {
		struct {
			uint64_t bat;
			uint64_t data_start;
			uint32_t block_size;
			uint32_t bitmap_size;
		} vhd;
	} u;
};

struct vdisk_extent {
	uint64_t	offset;
	size_t		length;
	bool		zero;
};

bool	g_vdisk_range(uint64_t, uint64_t, uint64_t);
int	g_vdisk_pread(const struct vdisk_image *, uint64_t, void *, size_t);
int	g_vdisk_open_vhd(struct vdisk_image *);
int	g_vdisk_map_vhd(const struct vdisk_image *, uint64_t,
	    struct vdisk_extent *);

#endif
