# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

PACKAGE=	geom
LIB=		ugeom
SHLIB_MAJOR=	1
SHLIBDIR?=	/lib
INCS=		ugeom.h ugeom_module.h
MK_PROFILE=	no
WARNS?=		2

GEOM=		${SRCTOP}/sys/geom

.include "${.CURDIR}/geom-includes.mk"

UKERN=		${SRCTOP}/lib/libukern
.if defined(LIBUKERN)
LDADD_ukern=	${LIBUKERN}
LDFLAGS+=	-Wl,-rpath,${LIBUKERN:H}
.endif
.PATH: ${GEOM} ${SRCTOP}/sys/kern

SRCS=		ugeom.c ugeom_compat.c ugeom_module.c geom_ctl.c geom_dump.c \
		geom_event.c geom_io.c geom_slice.c geom_subr.c subr_disk.c
CFLAGS+=	-Wno-sign-compare -Wno-missing-field-initializers
CFLAGS+=	-fPIC -DUSERMODE -I${.CURDIR} -I${UKERN} -I${SRCTOP} \
		-idirafter ${SRCTOP}/sys
LIBADD=		pthread sbuf ukern

.include <bsd.lib.mk>
