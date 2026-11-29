# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

UGEOM_SIMPLE_CLASSES=	concat flashmap label linux_lvm nop shsec union uzip vdisk zero zoned
UGEOM_CLASSES=	part ${UGEOM_SIMPLE_CLASSES}

.if defined(UGEOM_CLASS)
.if empty(UGEOM_SIMPLE_CLASSES:M${UGEOM_CLASS})
.error Unsupported class "${UGEOM_CLASS}"
.endif
UGEOM_NAME=	${UGEOM_CLASS:tu}
UGEOM_PATH=	${GEOM}/${UGEOM_CLASS}
UGEOM_SRCS=	g_${UGEOM_CLASS}.c
.if ${UGEOM_CLASS} == "flashmap"
UGEOM_PATH=	${GEOM}
UGEOM_SRCS=	geom_flashmap.c
.elif ${UGEOM_CLASS} == "label"
UGEOM_SRCS+=	g_label_disk_ident.c g_label_ext2fs.c g_label_flashmap.c \
		g_label_gpt.c g_label_iso9660.c g_label_msdosfs.c \
		g_label_ntfs.c g_label_ufs.c g_label_swaplinux.c
UGEOM_LIBADD=	ufs
.elif ${UGEOM_CLASS} == "uzip"
UGEOM_SRCS+=	g_uzip_zlib.c g_uzip_lzma.c g_uzip_zstd.c g_uzip_wrkthr.c
UGEOM_LIBADD=	z lzma zstd
.elif ${UGEOM_CLASS} == "vdisk"
UGEOM_SRCS+=	g_vdisk_vhd.c g_vdisk_qcow.c g_vdisk_vhdx.c g_vdisk_vmdk.c
UGEOM_LIBADD=	z
UGEOM_FLAGS=	UGEOM_MODULE_UNLOAD
.elif ${UGEOM_CLASS} == "zero"
UGEOM_FLAGS=	UGEOM_MODULE_UNLOAD
.endif
.endif
