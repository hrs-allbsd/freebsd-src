/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _GEOM_VDISK_H_
#define	_GEOM_VDISK_H_

#define	G_VDISK_CREATE_MAX_SIZE	(2040ULL << 30)

#define	G_VDISK_CLASS_NAME	"VDISK"
#define	G_VDISK_VERSION		4
#define	G_VDISK_VERSION_SECTORSIZE 3
#define	G_VDISK_VERSION_AUTO	2
#define	G_VDISK_VERSION_WRITEOPT	1
#define	G_VDISK_VERSION_READONLY	0

enum vdisk_format {
	VDISK_VHDF,
	VDISK_VHD,
	VDISK_QCOW,
	VDISK_QCOW2,
	VDISK_VHDX,
	VDISK_VMDK,
	VDISK_VMDKS
};

#endif
