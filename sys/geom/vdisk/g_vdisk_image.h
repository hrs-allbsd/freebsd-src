/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _GEOM_VDISK_IMAGE_H_
#define	_GEOM_VDISK_IMAGE_H_

#include "g_vdisk.h"

#define	VDISK_BACKING_SECTOR	512

struct uuid;

struct vdisk_image {
	struct g_consumer	*consumer;
	enum vdisk_format	format;
	uint64_t		backing_size;
	uint64_t		size;
	u_int			sectorsize;
	bool			testmode;
	union {
		struct {
			uint64_t bat;
			uint64_t data_start;
			uint32_t block_size;
			uint32_t bitmap_size;
			uint8_t footer[VDISK_BACKING_SECTOR];
		} vhd;
		struct {
			uint64_t l1;
			uint64_t ref_table;
			uint64_t ref_entries;
			bool writable;
			uint32_t cluster_size;
			uint32_t l2_entries;
		} qcow;
		struct {
			uint64_t bat;
			uint64_t data_start;
			uint32_t block_size;
			uint32_t chunk_ratio;
			uint32_t physical_sectorsize;
			uint32_t log_length;
			uint64_t log_offset;
			uint64_t scratch_log_offset;
			uint64_t header_offset;
			uint64_t header_sequence;
			uint64_t bat_length;
			uint64_t replay_offset;
			uint8_t log_guid[16];
			uint8_t replay[4096];
			bool started_write;
			bool failed;
			bool writable;
		} vhdx;
		struct {
			uint64_t gd;
			uint64_t data_start;
			uint64_t data_end;
			uint32_t grain_size;
			uint32_t gt_entries;
			uint64_t rgd;
			uint64_t cid_offset;
			uint32_t cid;
			bool writable;
			bool started_write;
			bool failed;
		} vmdk;
	} u;
};

struct vdisk_extent {
	uint64_t	offset;
	size_t		length;
	bool		zero;
};

bool	g_vdisk_range(uint64_t, uint64_t, uint64_t);
int	g_vdisk_pread(const struct vdisk_image *, uint64_t, void *, size_t);
int	g_vdisk_grow(struct vdisk_image *, uint64_t);
int	g_vdisk_zero(const struct vdisk_image *, uint64_t, uint64_t);
int	g_vdisk_update(const struct vdisk_image *, uint64_t, const void *,
	    size_t);
int	g_vdisk_append(struct vdisk_image *, uint64_t, uint64_t, uint64_t,
	    uint64_t *);
int	g_vdisk_create_vhd(struct g_consumer *, uint64_t, bool, unsigned int,
	    unsigned int,
	    const intmax_t *, const struct uuid *, bool);
int	g_vdisk_open_vhd(struct vdisk_image *);
int	g_vdisk_write_vhd(struct vdisk_image *, uint64_t, void *, size_t,
	    size_t *);
int	g_vdisk_map_vhd(const struct vdisk_image *, uint64_t,
	    struct vdisk_extent *);
int	g_vdisk_create_qcow(struct g_consumer *, uint64_t, bool);
int	g_vdisk_open_qcow(struct vdisk_image *, const uint8_t *);
int	g_vdisk_write_qcow(struct vdisk_image *, uint64_t, void *, size_t,
	    size_t *);
int	g_vdisk_map_qcow(const struct vdisk_image *, uint64_t,
	    struct vdisk_extent *);
int	g_vdisk_create_vhdx(struct g_consumer *, uint64_t, uint32_t, uint32_t,
	    bool);
int	g_vdisk_open_vhdx(struct vdisk_image *);
int	g_vdisk_write_vhdx(struct vdisk_image *, uint64_t, void *, size_t,
	    size_t *);
int	g_vdisk_map_vhdx(const struct vdisk_image *, uint64_t,
	    struct vdisk_extent *);
int	g_vdisk_create_vmdk(struct g_consumer *, uint64_t, unsigned int,
	    unsigned int, bool);
int	g_vdisk_open_vmdk(struct vdisk_image *, const uint8_t *);
int	g_vdisk_write_vmdk(struct vdisk_image *, uint64_t, void *, size_t,
	    size_t *);
int	g_vdisk_finish_vmdk(struct vdisk_image *);
int	g_vdisk_map_vmdk(const struct vdisk_image *, uint64_t,
	    struct vdisk_extent *);
int	g_vdisk_read_vmdks(const struct vdisk_image *, uint64_t, void *,
	    size_t, size_t *);

#endif
