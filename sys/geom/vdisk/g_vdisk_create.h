/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _GEOM_VDISK_CREATE_H_
#define	_GEOM_VDISK_CREATE_H_

#include "g_vdisk.h"
#include "qcow_format.h"
#include "vhd_format.h"
#include "vhdx_format.h"
#include "vmdk_format.h"

struct qcow_layout {
	uint64_t	cluster;
	uint64_t	l1_entries;
	uint64_t	ref_table;
	uint64_t	ref_block;
	uint64_t	size;
	uint32_t	cluster_bits;
	uint32_t	ref_clusters;
};

static inline struct qcow_layout
qcow_create_layout(uint64_t size, bool v2)
{
	struct qcow_layout layout = { 0 };
	uint64_t capacity, blocks, previous, ref_clusters;

	layout.cluster_bits = v2 ? QCOW2_CLSTR_LOG2SZ : QCOW1_CLSTR_LOG2SZ;
	layout.cluster = UINT64_C(1) << layout.cluster_bits;
	capacity = layout.cluster * (layout.cluster / 8);
	layout.l1_entries = (size + capacity - 1) / capacity;
	layout.size = layout.cluster +
	    ((layout.l1_entries * 8 + layout.cluster - 1) &
	    ~(layout.cluster - 1));
	if (v2) {
		layout.ref_table = layout.size;
		capacity = layout.size / layout.cluster + layout.l1_entries +
		    (size + layout.cluster - 1) / layout.cluster;
		/* Include all data, L2 and refcount metadata at full allocation. */
		blocks = ref_clusters = 0;
		do {
			previous = blocks + ref_clusters;
			blocks = (capacity + previous + layout.cluster / 2 - 1) /
			    (layout.cluster / 2);
			ref_clusters = (blocks * 8 + layout.cluster - 1) /
			    layout.cluster;
		} while (previous != blocks + ref_clusters);
		layout.ref_clusters = ref_clusters;
		layout.ref_block = layout.ref_table +
		    ref_clusters * layout.cluster;
		layout.size = layout.ref_block + layout.cluster;
	}
	return (layout);
}

static inline bool
g_vdisk_create_format(const char *name, enum vdisk_format *format)
{

	if (strcmp(name, "vhdf") == 0)
		*format = VDISK_VHDF;
	else if (strcmp(name, "vhd") == 0)
		*format = VDISK_VHD;
	else if (strcmp(name, "qcow") == 0)
		*format = VDISK_QCOW;
	else if (strcmp(name, "qcow2") == 0)
		*format = VDISK_QCOW2;
	else if (strcmp(name, "vhdx") == 0)
		*format = VDISK_VHDX;
	else if (strcmp(name, "vmdk") == 0)
		*format = VDISK_VMDK;
	else
		return (false);
	return (true);
}

static inline bool
g_vdisk_create_has_chs(enum vdisk_format format)
{

	return (format == VDISK_VHDF || format == VDISK_VHD ||
	    format == VDISK_VMDK);
}

static inline uint32_t
g_vdisk_create_testmode_version(enum vdisk_format format)
{

	switch (format) {
	case VDISK_VHDF:
	case VDISK_VHD:
		return (G_VDISK_VERSION_VHD_TESTMODE);
	case VDISK_VHDX:
		return (G_VDISK_VERSION_VHDX_TESTMODE);
	case VDISK_VMDK:
		return (G_VDISK_VERSION_VMDK_TESTMODE);
	default:
		return (0);
	}
}

static inline bool
g_vdisk_vhdx_sectors(intmax_t logical, intmax_t physical)
{

	return ((logical == 512 || logical == 4096) &&
	    (physical == 512 || physical == 4096) && physical >= logical);
}

static inline uint64_t
g_vdisk_create_size(uint64_t size, enum vdisk_format format, uint32_t logical)
{

	if (format == VDISK_QCOW || format == VDISK_QCOW2)
		return (qcow_create_layout(size, format == VDISK_QCOW2).size);
	if (format == VDISK_VHDX)
		return (VHDX_BAT_OFFSET + vhdx_bat_size(size, logical));
	if (format == VDISK_VMDK)
		return (vmdk_create_layout(size).overhead * VMDK_SECTOR_SIZE);
	return (vhd_initial_size(size, format == VDISK_VHD));
}

#endif /* _GEOM_VDISK_CREATE_H_ */
