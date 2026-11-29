# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

.include <src.opts.mk>

PACKAGE=	geom
NO_SHARED?=	NO
PROG=		ugeom
MAN=		ugeom.8
WARNS?=		2

GEOM=		${SRCTOP}/sys/geom
GEOM_CMD=	${SRCTOP}/sbin/geom
UGEOM=		${SRCTOP}/lib/libugeom
LIBGEOM=	${SRCTOP}/lib/libgeom

.include "${UGEOM}/geom-includes.mk"

.PATH: ${GEOM_CMD}/core ${GEOM_CMD}/misc ${SRCTOP}/lib/geom/part \
    ${SRCTOP}/lib/geom/nop ${LIBGEOM} ${GEOM}/vdisk

SRCS=		ugeom_main.c ugeom_stream.c geom.c subr.c geom_part.c geom_nop.c \
		geom_ctl.c geom_getxml.c geom_xml2tree.c vmdk_stream.c
CFLAGS+=	-DUGEOM_CLI -DSTATIC_GEOM_CLASSES -I${.CURDIR} -I${SRCTOP} \
		-I${GEOM_CMD} -I${GEOM_CMD}/core -I${LIBGEOM}
UGEOM_MODULE_DIR?= /lib/ugeom
CFLAGS+=	-DUGEOM_MODULE_DIR=\"${UGEOM_MODULE_DIR}\"
.if defined(LIBUGEOM)
LDADD_ugeom=	${LIBUGEOM}
LDFLAGS+=	-Wl,-rpath,${LIBUGEOM:H}
.endif
LIBADD=		bsdxml geom md pthread sbuf ugeom util xo z

HAS_TESTS=	yes
SUBDIR.${MK_TESTS}+= tests

.include <bsd.prog.mk>
