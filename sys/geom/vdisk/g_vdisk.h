/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _GEOM_VDISK_H_
#define	_GEOM_VDISK_H_

#define	G_VDISK_VHDF_SECTOR	512
#define	G_VDISK_VHDF_MAX_SIZE	(2040ULL << 30)

#define	G_VDISK_CLASS_NAME	"VDISK"
#define	G_VDISK_VERSION		2
#define	G_VDISK_VERSION_WRITEOPT	1
#define	G_VDISK_VERSION_READONLY	0

#endif
