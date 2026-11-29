/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _GEOM_VDISK_QCOW_FORMAT_H_
#define	_GEOM_VDISK_QCOW_FORMAT_H_

#define	QCOW1_CLSTR_LOG2SZ	12
#define	QCOW2_CLSTR_LOG2SZ	16
#define	QCOW_MAGIC		0x514649fb
#define	QCOW_VERSION_1		1
#define	QCOW_VERSION_2		2

static inline void
qcow_encode_header(uint8_t *header, uint32_t version, uint32_t cluster_bits,
    uint64_t size, uint32_t l1_entries, uint64_t l1, uint64_t ref_table,
    uint32_t ref_clusters)
{

	/* The caller supplies a zeroed cluster. */
	be32enc(header, QCOW_MAGIC);
	be32enc(header + 4, version);
	be64enc(header + 24, size);
	be64enc(header + 40, l1);
	if (version == QCOW_VERSION_1) {
		header[32] = cluster_bits;
		header[33] = cluster_bits - 3;
	} else {
		be32enc(header + 20, cluster_bits);
		be32enc(header + 36, l1_entries);
		be64enc(header + 48, ref_table);
		be32enc(header + 56, ref_clusters);
	}
}

#endif /* _GEOM_VDISK_QCOW_FORMAT_H_ */
