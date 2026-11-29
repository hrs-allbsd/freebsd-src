/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _GEOM_VDISK_VMDK_STREAM_H_
#define	_GEOM_VDISK_VMDK_STREAM_H_

#include <stdbool.h>

struct vmdk_stream_io {
	void	*arg;
	int	(*read)(void *, uint64_t, void *, size_t);
	int	(*write)(void *, const void *, size_t);
};

int	vmdk_stream_encode(const struct vmdk_stream_io *, uint64_t, uint64_t,
	    unsigned int, unsigned int, unsigned int, bool);

#endif
