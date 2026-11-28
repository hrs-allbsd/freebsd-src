/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _GEOM_VDISK_IMAGE_H_
#define	_GEOM_VDISK_IMAGE_H_

#define	VDISK_BACKING_SECTOR	512

struct vdisk_image {
	struct g_consumer	*consumer;
	uint64_t		backing_size;
	uint64_t		size;
	u_int			sectorsize;
};

#endif
