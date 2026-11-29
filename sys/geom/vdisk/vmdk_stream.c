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

#include <sys/endian.h>

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zlib.h>

#include "vmdk_format.h"
#include "vmdk_stream.h"

/*
 * In a stream-optimized VMDK, each grain is preceded by a 12-byte marker
 * giving the grain's LBA and compressed size, and metadata (grain tables,
 * the grain directory, and the footer) is preceded by a sector-sized
 * marker giving the size of the metadata in sectors and its type.  A
 * sector of zeroes marks the end of the stream.
 */
#define	VMDK_GRAIN_MARKER_SIZE	12

struct vmdk_marker {
	uint64_t	val;
	uint32_t	size;
} __attribute__((__packed__));
_Static_assert(sizeof(struct vmdk_marker) == VMDK_GRAIN_MARKER_SIZE,
    "Wrong size for VMDK marker");

struct vmdk_metadata_marker {
	uint64_t	val;
	uint32_t	size;
	uint32_t	type;
#define	VMDK_MARKER_EOS		0
#define	VMDK_MARKER_GT		1
#define	VMDK_MARKER_GD		2
#define	VMDK_MARKER_FOOTER	3
	char		padding[496];
} __attribute__((__packed__));
_Static_assert(sizeof(struct vmdk_metadata_marker) == VMDK_SECTOR_SIZE,
    "Wrong size for VMDK marker");

static int
vmdk_stream_marker(const struct vmdk_stream_io *io, uint64_t val, uint32_t type)
{
	struct vmdk_metadata_marker m;

	memset(&m, 0, sizeof(m));
	le64enc(&m.val, val);
	le32enc(&m.type, type);
	return (io->write(io->arg, &m, sizeof(m)));
}

/*
 * Write out the grain table gt, preceded by a marker, starting at sector
 * *secp; record its location in the grain directory entry *gde, advance
 * *secp past it, and clear gt for reuse.
 */
static int
vmdk_stream_gt(const struct vmdk_stream_io *io, uint32_t *gt, uint32_t *gde,
    uint64_t *secp)
{
	size_t gtsz;
	int error;

	gtsz = VMDK_NGTES * sizeof(uint32_t);
	error = vmdk_stream_marker(io, gtsz / VMDK_SECTOR_SIZE,
	    VMDK_MARKER_GT);
	if (error)
		return (error);
	*secp += 1;

	/* Grain directory entries are 32-bit sector numbers. */
	if (*secp > UINT32_MAX)
		return (EFBIG);
	le32enc(gde, *secp);
	error = io->write(io->arg, gt, gtsz);
	if (error != 0)
		return (error);
	*secp += gtsz / VMDK_SECTOR_SIZE;
	memset(gt, 0, gtsz);
	return (0);
}

static int
vmdk_stream_iszero(const uint8_t *buf, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++) {
		if (buf[i] != 0)
			return (0);
	}
	return (1);
}

int
vmdk_stream_encode(const struct vmdk_stream_io *io, uint64_t bytes,
    uint64_t grainsz, unsigned int cylinders, unsigned int heads,
    unsigned int sectors, bool verbose)
{
	struct vmdk_header hdr;
	struct vmdk_marker ghead;
	uint32_t *gd, *gt;
	uint8_t *gbuf, *zbuf;
	char *buf, *desc;
	uint64_t gdofs, grain, imagesz, ngrains, ngts, overhead, sec;
	uint64_t offset;
	size_t available;
	size_t gdsz, gtsz, grainbytes, pos, len, zbufsz;
	uLongf zlen;
	int desc_len, error, gtused, n, zerror;

	if (bytes == 0 || bytes % VMDK_SECTOR_SIZE != 0)
		return (EINVAL);
	imagesz = bytes / VMDK_SECTOR_SIZE;
	grainbytes = grainsz * VMDK_SECTOR_SIZE;
	ngrains = imagesz / grainsz + (imagesz % grainsz != 0);
	ngts = (ngrains + VMDK_NGTES - 1) / VMDK_NGTES;
	gdsz = (ngts * sizeof(uint32_t) + VMDK_SECTOR_SIZE - 1) &
	    ~(VMDK_SECTOR_SIZE - 1);
	gtsz = VMDK_NGTES * sizeof(uint32_t);

	n = asprintf(&desc, vmdk_desc_fmt, 1 /*version*/, 0 /*CID*/,
	    "streamOptimized" /*type*/, (uintmax_t)imagesz /*size*/,
	    "" /*name*/, cylinders, heads,
	    sectors, "ddb.virtualHWVersion = \"4\"\n" /*extra*/);
	if (n == -1)
		return (ENOMEM);

	desc_len = (n + VMDK_SECTOR_SIZE - 1) & ~(VMDK_SECTOR_SIZE - 1);
	buf = realloc(desc, desc_len);
	if (buf == NULL) {
		free(desc);
		return (ENOMEM);
	}
	desc = buf;
	memset(desc + n, 0, desc_len - n);

	/* Grains start at the first grain boundary after the descriptor. */
	overhead = 1 + desc_len / VMDK_SECTOR_SIZE;
	overhead = (overhead + grainsz - 1) & ~(grainsz - 1);

	memset(&hdr, 0, sizeof(hdr));
	le32enc(&hdr.magic, VMDK_MAGIC);
	le32enc(&hdr.version, VMDK_VERSION_STREAM);
	le32enc(&hdr.flags, VMDK_FLAGS_NL_TEST | VMDK_FLAGS_COMPRESSED |
	    VMDK_FLAGS_MARKERS);
	le64enc(&hdr.capacity, imagesz);
	le64enc(&hdr.grain_size, grainsz);
	le64enc(&hdr.desc_offset, 1);
	le64enc(&hdr.desc_size, desc_len / VMDK_SECTOR_SIZE);
	le32enc(&hdr.ngtes, VMDK_NGTES);
	le64enc(&hdr.gd_offset, VMDK_GD_AT_END);
	le64enc(&hdr.overhead, overhead);
	be32enc(&hdr.nl_test, VMDK_NL_TEST);
	le16enc(&hdr.compress, VMDK_COMPRESS_DEFLATE);

	if (verbose)
		fprintf(stderr, "VMDK: overhead = %ju\n",
		    (uintmax_t)(overhead * VMDK_SECTOR_SIZE));

	gd = calloc(1, gdsz);
	gt = calloc(1, gtsz);
	gbuf = malloc(grainbytes);
	zbufsz = (VMDK_GRAIN_MARKER_SIZE + compressBound(grainbytes) +
	    VMDK_SECTOR_SIZE - 1) & ~(VMDK_SECTOR_SIZE - 1);
	zbuf = malloc(zbufsz);
	if (gd == NULL || gt == NULL || gbuf == NULL || zbuf == NULL) {
		error = ENOMEM;
		goto out;
	}

	/* Write the header and descriptor, and pad to the first grain. */
	error = io->write(io->arg, &hdr, sizeof(hdr));
	if (error == 0)
		error = io->write(io->arg, desc, desc_len);
	memset(gbuf, 0, grainbytes);
	if (error == 0)
		error = io->write(io->arg, gbuf,
		    (overhead - 1) * VMDK_SECTOR_SIZE - desc_len);
	if (error != 0)
		goto out;
	sec = overhead;

	gtused = 0;
	for (grain = 0; grain < ngrains; grain++) {
		/*
		 * If we're starting a new grain table, write out the
		 * previous one (but only if it has any entries).
		 */
		if (grain % VMDK_NGTES == 0 && gtused) {
			error = vmdk_stream_gt(io, gt,
			    gd + grain / VMDK_NGTES - 1, &sec);
			if (error)
				goto out;
			gtused = 0;
		}

		/* Skip grains which are entirely zero. */
		offset = grain * grainbytes;
		available = bytes - offset < grainbytes ?
		    bytes - offset : grainbytes;
		if (available != grainbytes)
			memset(gbuf + available, 0, grainbytes - available);
		error = io->read(io->arg, offset, gbuf, available);
		if (error != 0)
			goto out;
		if (vmdk_stream_iszero(gbuf, grainbytes))
			continue;

		/* Compress the grain, after space for the grain marker. */
		zlen = zbufsz - VMDK_GRAIN_MARKER_SIZE;
		zerror = compress2(zbuf + VMDK_GRAIN_MARKER_SIZE, &zlen,
		    gbuf, grainbytes, Z_DEFAULT_COMPRESSION);
		if (zerror != Z_OK) {
			error = (zerror == Z_MEM_ERROR) ? ENOMEM : EIO;
			goto out;
		}

		/* Fill in the marker, and pad to a sector boundary. */
		le64enc(&ghead.val, grain * grainsz);
		le32enc(&ghead.size, zlen);
		memcpy(&zbuf[0], &ghead, VMDK_GRAIN_MARKER_SIZE);
		pos = VMDK_GRAIN_MARKER_SIZE + zlen;
		len = (pos + VMDK_SECTOR_SIZE - 1) & ~(VMDK_SECTOR_SIZE - 1);
		memset(&zbuf[pos], 0, len - pos);

		/* Grain table entries are 32-bit sector numbers. */
		if (sec > UINT32_MAX) {
			error = EFBIG;
			goto out;
		}

		/* Record the grain's location and write it out. */
		le32enc(gt + grain % VMDK_NGTES, sec);
		error = io->write(io->arg, zbuf, len);
		if (error != 0)
			goto out;
		sec += len / VMDK_SECTOR_SIZE;
		gtused = 1;
	}

	/* Write out the final grain table, if it has any entries. */
	if (gtused) {
		error = vmdk_stream_gt(io, gt, gd + (ngrains - 1) / VMDK_NGTES,
		    &sec);
		if (error)
			goto out;
	}

	/* Write the grain directory. */
	error = vmdk_stream_marker(io, gdsz / VMDK_SECTOR_SIZE,
	    VMDK_MARKER_GD);
	if (error)
		goto out;
	gdofs = sec + 1;
	error = io->write(io->arg, gd, gdsz);
	if (error != 0)
		goto out;

	/* Write the footer: a copy of the header with the GD offset. */
	error = vmdk_stream_marker(io, 1, VMDK_MARKER_FOOTER);
	if (error)
		goto out;
	le64enc(&hdr.gd_offset, gdofs);
	error = io->write(io->arg, &hdr, VMDK_SECTOR_SIZE);
	if (error != 0)
		goto out;

	/* Write the end-of-stream marker. */
	error = vmdk_stream_marker(io, 0, VMDK_MARKER_EOS);
	if (error)
		goto out;

out:
	free(zbuf);
	free(gbuf);
	free(gt);
	free(gd);
	free(desc);
	return (error);
}
